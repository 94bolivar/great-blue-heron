from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import count,product
from math import acos,cos,inf,pi,sin
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_lift import _renew
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_wire_size,_reversed
from heron_layout._route_search import Port,fillet
from heron_layout.geometry import point,tangent,length
from heron_layout.scene import add_splices

home=Path(__file__).parent
u=runpy.run_path(str(home/'final-join-6d6b.py')); q=u['q']
C='hv-nine'

def launch_candidates(r,plan,opts):
    C=plan.id
    a=_port(plan.a,r.surplus); radius,bend=_wire_size(r.scene.inputs,plan.spec.profile_id.value,C)
    live=replace(plan,radius=radius,bend=bend+1.e-6,profile=plan.spec.profile_id.value)
    existing=tuple(x for o in opts.values() for x in o.entries)
    axis=a.axis; v=(0.,0.,1.); h=cross(axis,v)
    o=a.point; stubs=Counter(); reasons=Counter(); rows=[]
    def legal(p,at_start=False):
        if bad:=r.hits_solid(live,p,complete=True,terminals=(plan.a,) if at_start else ()):
            return bad.blocker
        line=_Wire(C,radius,p)
        if hit:=r._wires_near(line,r.wires):
            return hit.blocker
        return None
    for extra in (.002,.25,.75,1.5,2.5,4.,6.,8.,10.,12.,15.):
        s=shifted(o,axis,a.relief+extra); stub=m.Straight(o,s)
        if why:=legal(stub,True):stubs[why]+=1;continue
        initial=[]
        for heading in range(0,360,2):
            d=unit(add(scale(v,cos(heading*pi/180)),scale(h,sin(heading*pi/180))))
            for phi in (90.,75.,60.,45.,30.,22.5,15.,10.):
                bendpart=m.Arc(shifted(s,d,live.bend),scale(d,-1.),axis,live.bend,phi*pi/180)
                if why:=legal(bendpart):
                    reasons[why]+=1;continue
                a1=point(bendpart,1.); u1=tangent(bendpart,1.)
                tail=m.Straight(a1,shifted(a1,u1,.05))
                if why:=legal(tail):reasons[why]+=1;continue
                initial.append((heading,phi,(stub,bendpart,tail)))
        if initial:rows.append((extra,initial))
    return live,rows,stubs,reasons


def near_lid(r,live,prefix,b,end,fixed):
    last=prefix[-1]; a=Port(last.b_mm,tangent(last,0.),.002)
    if dot(a.axis,(0.,0.,1.))<.99999 or dot(b.axis,(0.,0.,1.))<.99999:return
    entries=tuple(w for o in fixed.values() for w in o.entries)
    heights=(148.,145.,151.,143.6,154.,157.,160.,163.)
    streets=(100.,70.,35.,15.,-10.,-80.,-100.,-130.,-151.,-163.,-176.,-195.,125.,150.,175.,195.)
    ranks=(0.,-25.,25.,50.,-50.,75.,100.,-75.,-95.,-112.,-130.)
    seen=set()
    cache={}
    def clear(p,k,last):
        if p in cache:return cache[p]
        end_terms=(end,) if k==last else ()
        ok=(not r.hits_solid(live,p,complete=True,terminals=end_terms) and
            not any(r._pair(_Wire(C,live.radius,p),e) for e in entries))
        cache[p]=ok
        return ok
    for z in heights:
        if z-max(a.point[2]+a.relief,b.point[2]+b.relief) < live.bend:continue
        x1,y1,_=a.point; x2,y2,_=b.point
        l=(x1,y1,z); h=(x2,y2,z)
        simple=((),*(((x,y,z),) for x,y in product(streets,ranks)))
        wide=(((x,y1,z),(x,y2,z)) for x in streets)
        market=(((x,y1,z),(x,y,z),(xx,y,z),(xx,y2,z)) for x,y,xx in product(streets[:10],ranks[::2],streets[::3]) if x!=xx)
        for mids in __import__('itertools').chain(simple,wide,market):
            path=fillet((a.point,l,*mids,h,b.point),a,b,live.bend,r.turn)
            if not path or path in seen:continue
            seen.add(path)
            if not r.budget.spend():return
            if all(clear(p,k,len(path)-1) for k,p in enumerate(path)):
                yield (*prefix[:-1],m.Straight(last.a_mm,path[0].b_mm),*path[1:])
                return


def main(args):
    holds.require_clear(); at=perf_counter(); f=q['approved'](); raw=json.loads(args.input.read_bytes());
    cfg=m.RouteConfig(args.work,0,0,(5.5,4.625,3.875),26)
    defaults=json.loads(q['CHECKPOINT'].read_bytes())
    r,base,opts,serial=u['rep']['load_options'](f,{**defaults,**raw},cfg,args.seed)
    fixed={k:o for k,o in opts.items() if k in {*q['WG'],'bat-fuse'}}
    plan=r.plans[C]
    r._install_choice(fixed,base);r.bank_seed=r.rng.getrandbits(64)
    if not args.skip_bank:
        dest=[]; fail=r._grow_bank(C,dest,serial,args.work//2,4,field_only=False)
        print('cold exact join',len(dest),'work',r.budget.work,'diagnostic',fail,flush=True)
        if dest:
            save(args,f,r,base,opts,dest,at);return
    if raw.get('escape'):
        generator=runpy.run_path(str(home/'final-tilted-seeds.py'))['path_seeds']
        angles=tuple(generator(r,plan,fixed))
        angles=tuple(sorted(angles,key=lambda v:(-v[0],abs(270-v[1]),v[2])))[:args.launches]
        tube,R=_wire_size(r.scene.inputs,plan.spec.profile_id.value,C)
        live=replace(plan,radius=tube,bend=R+1.e-6,profile=plan.spec.profile_id.value)
        choices=[]
        entries=tuple(w for o in fixed.values() for w in o.entries)
        def clear(p):
            return not r.hits_solid(live,p,complete=True,terminals=()) and not any(r._pair(_Wire(C,tube,p),e) for e in entries)
        for angle,heading,distance,prefix in angles:
            start=point(prefix[-1],1.); here=tangent(prefix[-1],1.)
            for run in (.002,1.,2.,4.,8.,12.,18.,24.):
                x=shifted(start,here,run); lead=m.Straight(start,x)
                if not clear(lead):break
                for i,h in enumerate(((1.,0.,0.),(0.,-1.,0.),(0.,0.,1.),(0.,0.,-1.),(-1.,0.,0.),(0.,1.,0.))):
                    theta=acos(max(-1.,min(1.,dot(h,here))))
                    if not 1.e-5 < theta < pi/2+1.e-7:continue
                    normal=unit(sub(h,scale(here,dot(h,here))))
                    arc=m.Arc(shifted(x,normal,live.bend),scale(normal,-1.),here,live.bend,theta)
                    if not clear(arc):continue
                    for tail in (.05,3.,7.):
                        e=point(arc,1.); last=m.Straight(e,shifted(e,h,tail))
                        if clear(last):
                            choices.append((100+i,angle,(*prefix,lead,arc,last)))
                choices.append((heading,angle,(*prefix,lead)))
        launches=[(.002,choices)];stubs=reasons=Counter()
    else:
        live,launches,stubs,reasons=launch_candidates(r,plan,fixed)
    print('departure launch counts',[(d,len(k),sorted({round(y) for _,y,_ in k})) for d,k in launches],
          'mandatory straight refusals',stubs,'first Arc refusals',reasons.most_common(8),flush=True)
    if not launches:return
    r._install_choice(fixed,base)
    previous=q['decode'](m.Route,defaults['routes'][C]); site=q['decode'](m.SplicePlacement,defaults['splices']['splice:'+C]);
    exact=add_splices(r.scene,{site.id:site});r._use_scene(exact)
    # Keeping the original factory side preserves its stock and lead terminations.
    end_ref=previous.spans[0].b; end=exact.terminals[end_ref]; b=_port(end,r.surplus)
    entries=tuple(w for o in fixed.values() for w in o.entries)
    suffix=previous.spans[0].pieces
    anchors=[]
    for k in range(len(suffix)-1,-1,-1):
        if not isinstance(suffix[k],m.Straight) or length(suffix[k])<3.:continue
        if any(r.hits_solid(live,p,complete=True,terminals=(end,) if p is suffix[-1] else ())
               or any(r._pair(_Wire(C,live.radius,p),e) for e in entries) for p in suffix[k:]):break
        x=point(suffix[k],.25); heading=tangent(suffix[k],0.)
        anchors.append((Port(x,scale(heading,-1.),.002),m.Straight(x,suffix[k].b_mm),suffix[k+1:]))
    anchors=tuple(anchors[::-1][:7])+((b,None,()),)
    window=r.budget.limit-r.budget.order_work
    print('fixed crimp continuation',[(p.point,p.axis) for p,_,_ in anchors],'available work',window,flush=True)
    for advance,available in launches:
        ordered=sorted(available,key=lambda x:(-len(x[2]),-point(x[2][-1],1.)[2],-x[1],-length(x[2][-1]),x[0]))
        print('axial launches',sum(len(p)>3 for _,_,p in ordered),
              'best',[(i,a,point(p[-1],1.),tangent(p[-1],1.)) for i,a,p in ordered[:4]],flush=True)
        if args.roof:
            for heading,angle,prefix in ordered[::max(1,len(ordered)//35)]:
                if r.budget.order_work>=r.budget.limit-100:return
                for ps in near_lid(r,live,prefix,b,end,fixed):
                    route=replace(previous,spans=(replace(previous.spans[0],a=plan.a.ref,pieces=ps),previous.spans[1]))
                    opt=r._option(route,next(serial),site,exact)
                    if q['physical_routes'](r,base,fixed,{C:opt}) is None:
                        save(args,f,r,base,opts,[opt],at);return
                print('roof candidate',heading,angle,'work',r.budget.work,flush=True)
            if args.roof:return
        for (heading,angle,prefix),(target,neck,suffix) in product(ordered[::max(1,len(ordered)//26)],anchors):
            if r.budget.order_work>=r.budget.limit-100:return
            last=prefix[-1]; a=Port(last.b_mm,tangent(last,0.),.002)
            possible=replace(live,b=end)
            r.best,r.hits=None,{}
            stop=min(r.budget.limit,r.budget.order_work+max(450,window//32));r.graph_end=r.budget.probe_stop=stop
            try:
                pitch=(5.5,4.625,3.875)[(heading+int(angle))%3]
                result=(next(r.connections(possible,a,target,work_end=stop),()) if args.tree else
                        r._field_connection(possible,a,target,stop,pitch=pitch))
            finally:r.budget.probe_stop=None
            if result:
                ps=(*prefix[:-1],m.Straight(last.a_mm,result[0].b_mm),*result[1:])
                if neck is not None:
                    ps=(*ps[:-1],m.Straight(ps[-1].a_mm,neck.b_mm),*suffix)
                route=replace(previous,spans=(replace(previous.spans[0],a=plan.a.ref,pieces=ps),previous.spans[1]))
                opt=r._option(route,next(serial),site,exact)
                if q['physical_routes'](r,base,fixed,{C:opt}) is None:
                    save(args,f,r,base,opts,[opt],at);return
            if r.budget.order_work%5==0 or r.budget.order_work<12000:
                print('escape try',advance,heading,angle,'target',target.point,'blocking',r.best,'work',r.budget.work,flush=True)


def save(args,f,r,base,opts,found,at):
    for j,opt in enumerate(found):
        candidates={**opts,C:opt}; out=args.output.with_name(args.output.stem+f'-{j}.json');
        out.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:o.route for k,o in candidates.items()},
                                                'splices':{o.splice.id:o.splice for o in candidates.values() if o.splice}}))
        print('HV-NINE EXACT GROUP JOIN',out,'seconds',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('output',type=Path);a.add_argument('--work',type=int,default=65000)
    a.add_argument('--seed',type=int,default=31);a.add_argument('--skip-bank',action='store_true');a.add_argument('--tree',action='store_true')
    a.add_argument('--launches',type=int,default=16);a.add_argument('--roof',action='store_true');main(a.parse_args())
