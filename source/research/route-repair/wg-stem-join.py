from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import chain,islice,product
from math import cos,sin,pi
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port,direct,fillet
from heron_layout._route_stock import stock_slews
from heron_layout._route_unfused import analytic_paths
from heron_layout._route_guided import _diagnose
from heron_layout.geometry import point,length,tangent

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']

def new_geometry(pivot,axis,slide,spin):
    t=spin*pi/180; c,s=cos(t),sin(t)
    def rotate(v):return add(add(scale(v,c),scale(cross(axis,v),s)),scale(axis,dot(axis,v)*(1.-c)))
    def move(v):return shifted(add(pivot,rotate(sub(v,pivot))),axis,slide)
    def shape(p):
        if isinstance(p,m.Straight):return m.Straight(move(p.a_mm),move(p.b_mm))
        return m.Arc(move(p.centre_mm),rotate(p.radial0),rotate(p.tangent0),p.radius_mm,p.sweep_rad)
    return rotate,move,shape

def to_owner(option,owner):
    first,last=option.route.spans
    flip=first.a.instance_id!=owner
    def rev(span):return replace(span,a=span.b,b=span.a,pieces=tuple(_reversed(z) for z in reversed(span.pieces)))
    return (rev(last),rev(first),rev) if flip else (first,last,None)


def moves(cid,wide=False):
    if cid=='wg-input-return':
        if wide:return product((1.,2.,3.,4.,5.,6.,7.,8.,9.,10.,11.,12.,14.,16.,18.,0.),(0.,-3.,3.,-6.,6.,-9.,9.,-15.,15.,-22.,22.))
        return product((-1.,-2.,-3.,-.5,-4.,-4.75,0.),(0.,-3.,3.,-6.,6.,-9.,9.))
    if cid=='wg-output-return':
        return product((2.,3.,1.,4.,.5,5.,6.,8.),(0.,-1.,1.,-3.,3.,-5.,5.,-8.,8.))
    return product((4.,-4.,5.,-5.,3.,6.,-5.75,7.,8.,2.,.5), (0.,3.,-3.,6.,-6.,10.,-10.))


def main(a):
    holds.require_clear();t0=perf_counter();f=q['approved']();raw=json.loads(a.input.read_bytes());r,base,opts,serial,rows=pack['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),24)); cid=a.wire
    if cid not in q['WG']:raise ValueError('expected WG member')
    old=opts[cid]; front,tail,reverse=to_owner(old,'wg'); p=front.pieces[0]; axis=tangent(p,0.); pivot=p.a_mm
    repairs=set(a.relax.split(','))
    goal=set(a.goal.split(',')) & opts.keys()
    held={k:o for k,o in opts.items() if k!=cid and k not in repairs}; sites={o.splice.id:o.splice for o in held.values() if o.splice};
    original=pack['score'](r,opts,rows); best=original; keep=[]; cnt=0; fails=Counter()
    free_launches=()
    if a.launch:
        r._install_choice(held,base)
        f0=runpy.run_path(str(Path(__file__).with_name('hvnine-exact-join.py')))['launch_candidates']
        p0,rows,st,_=f0(r,r.plans[a.launch],held)
        free_launches=tuple((d,az,theta,tuple(_Wire(a.launch,p0.radius,p) for p in parts))
                            for d,items in rows[:5] for az,theta,parts in items if theta>=75. and az%12==0)
        print('WG STEM liveness target',a.launch,len(free_launches),st,flush=True)
        if not free_launches:return
    ordinal=moves(cid,a.wide)
    for slide,spin in islice(chain(((0.,0.),),ordinal),a.variants):
        if r.budget.order_work>=a.work-200:break
        if length(p)+slide+1.e-9<_port(r.scene.terminals[front.a],r.surplus).relief:continue
        r._install_choice(held,base)
        rotate,move,shape=new_geometry(pivot,axis,slide,spin)
        site=replace(old.splice,origin_mm=move(old.splice.origin_mm),basis=tuple(rotate(x) for x in old.splice.basis))
        world=q['add_splices'](base,{**sites,site.id:site});r._use_scene(world);r.best,r.hits=None,{}
        p0=replace(front,pieces=(m.Straight(pivot,move(p.b_mm)),*map(shape,front.pieces[1:])))
        if not r._splice_space((v for v in world.solids.values() if v.owner==site.id),cid):
            fails['barrel',r.best.blocker if r.best else 'unknown']+=1
            continue
        active=r.plans[cid]
        if reverse is not None:
            active=replace(active,a=active.b,b=active.a,leads=active.leads[::-1],reverse=False)
        live=r._splice_plans(active,p0,site.id)
        hit=r._static(live,p0.pieces) or next((h for p in p0.pieces if (h:=r._wires_near(_Wire(cid,live.radius,p),r.wires))),None)
        if hit:
            fails['factory lead',hit.blocker,hit.detail.split(';')[0]]+=1
            if a.variants<=12:print('factory lead refusal',cid,slide,spin,hit,flush=True)
            continue
        if any(r._pair(_Wire(cid,live.radius,p),other) for p in p0.pieces for k in goal for other in opts[k].entries):
            fails['protected departure',','.join(sorted(goal))]+=1
            continue
        if a.launch:
            fixed=tuple(_Wire(cid,live.radius,p) for p in p0.pieces)
            open_=tuple((d,az,t,pieces) for d,az,t,pieces in free_launches if not any(r._pair(x,y) for x,y in product(fixed,pieces)))
            if not open_:
                fails['blocked requested launch',a.launch]+=1
                continue
        c1=r._splice_plans(active,tail,site.id); number=0
        for e in (0,2,4,6):
            if e>=len(tail.pieces)-2:continue
            prefix=tuple(map(shape,tail.pieces[:e+1])); last=prefix[-1]
            if not isinstance(last,m.Straight):continue
            if any(r.hits_solid(c1,x,complete=True,terminals=(c1.a,) if k==0 else ()) or r._wires_near(_Wire(cid,c1.radius,x),r.wires)
                   for k,x in enumerate(prefix)):continue
            start=Port(last.b_mm,tangent(last,0.),.002)
            for k,u in enumerate(tail.pieces[e+1:e+12],e+1):
                if not isinstance(u,m.Straight) or length(u)<2.:continue
                target=Port(point(u,.65),scale(tangent(u,0.),-1.),.002)
                found=[]
                for seg in chain((fillet(x,start,target,c1.bend,r.turn) for x in islice(direct(start,target,c1.bend,r.turn),12)),
                                 islice(analytic_paths(start,target,c1.bend,r.turn,200.),28),islice(stock_slews(start,target,c1.bend,r.turn,200.),35)):
                    if not seg:continue
                    if not r.budget.spend():break
                    number+=1
                    if any(r.hits_solid(c1,x,complete=True,terminals=()) or r._wires_near(_Wire(cid,c1.radius,x),r.wires) for x in seg):continue
                    found.append(seg);break
                if not found and a.field:
                    stop=min(r.budget.limit,r.budget.order_work+250);r.graph_end=r.budget.probe_stop=stop
                    try:
                        if seg:=r._field_connection(c1,start,target,stop,pitch=4.6):found.append(seg)
                    finally:r.budget.probe_stop=None
                for seg in found:
                    if len(seg)<2 or not isinstance(seg[0],m.Straight) or not isinstance(seg[-1],m.Straight):continue
                    path=(*prefix[:-1],m.Straight(last.a_mm,seg[0].b_mm),*seg[1:-1],m.Straight(seg[-1].a_mm,u.b_mm),*tail.pieces[k+1:])
                    p1=replace(tail,pieces=path)
                    route=replace(old.route,spans=(reverse(p1),reverse(p0)) if reverse else (p0,p1)); opt=r._option(route,next(serial),site,world)
                    clean=_diagnose(r,{**held,cid:opt},base)
                    if any(cid in pack['guided']._members({**held,cid:opt},k,h.blocker) for k,h in clean):
                        r._install_choice(held,base);r._use_scene(world);continue
                    full={**opts,cid:opt}; residual=_diagnose(r,full,base); score=pack['score'](r,full,residual)
                    cnt+=1
                    wanted=bool(goal) and not any(cid in pack['guided']._members(full,k,hit.blocker) and
                                                     goal.intersection(pack['guided']._members(full,k,hit.blocker))
                                                     for k,hit in residual)
                    releases=bool(a.launch) and not residual and any(not any(r._pair(x,y) for x,y in product(opt.entries,pieces)) for d,az,t,pieces in open_)
                    if wanted or releases or score[:2]<best[:2] or score[:2]==best[:2] and score[2]<best[2]-1.e-7:
                        best=score; keep.append((full,residual)); print('WG STEM GAIN',cid,slide,spin,score,'work',r.budget.work,'elapsed',round(perf_counter()-t0,2),flush=True)
                        dest=a.input.with_name(a.input.stem+'-'+cid+'.json');dest.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:o.route for k,o in full.items()},'splices':{o.splice.id:o.splice for o in full.values() if o.splice}}))
                        pack['write'](f,r,base,full,residual,a.folder,f'certified WG stem and crimp retiming {cid}')
                        if wanted or releases or best[1]<=original[1]-2:return
                    r._install_choice(held,base);r._use_scene(world)
        print('WG STEM trial',cid,slide,spin,'connections',number,'proved variants',cnt,'best',best,'work',r.budget.work,'elapsed',round(perf_counter()-t0,2),flush=True)
    print('WG STEM done',cid,best,'scoped candidates',cnt,'work',r.budget.work,'blockers',fails.most_common(8),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('folder',type=Path);a.add_argument('wire');a.add_argument('--work',type=int,default=65000)
    a.add_argument('--relax',default='lvd-gnd,lvd-hv,switch-lvd');a.add_argument('--field',action='store_true');a.add_argument('--variants',type=int,default=44)
    a.add_argument('--goal',default='');a.add_argument('--launch',default='');a.add_argument('--wide',action='store_true');main(a.parse_args())
