from argparse import ArgumentParser
from dataclasses import replace
from itertools import chain,islice,product
from math import acos,cos,sin,pi,sqrt,dist
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port,direct,fillet
from heron_layout._route_unfused import analytic_paths
from heron_layout._route_stock import stock_slews
from heron_layout._route_guided import _diagnose
from heron_layout.geometry import point,length,tangent
from heron_layout.scene import build_scene,add_splices
from heron_layout.router import _Router

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']; refine=runpy.run_path(str(h/'wg-refine-6d6b.py'))
rigid=runpy.run_path(str(h/'wg-stem-join.py'))['new_geometry']
ids=('bat-lvd','lvd-hv','switch-lvd','lvd-gnd')

def shunt(a,b,aim,r):
    displacement=sub(b,a);long=dot(displacement,aim);d=sub(displacement,scale(aim,long));side=dist(d,(0.,0.,0.));
    if side<1.e-9:
        if long>1.e-7:return (m.Straight(a,b),)
        return ()
    if side>=2*r:return ()
    theta=acos(1-side/(2*r)); run=2*r*sin(theta)
    if long<run+.02:return ()
    crossdir=unit(d); sa=shifted(a,aim,(long-run)*.5); c1=m.Arc(shifted(sa,crossdir,r),scale(crossdir,-1.),aim,r,theta)
    x=point(c1,1.);rotation=tangent(c1,1.); away=add(scale(crossdir,-cos(theta)),scale(aim,sin(theta)))
    c2=m.Arc(shifted(x,away,r),scale(away,-1.),rotation,r,theta)
    return (m.Straight(a,sa),c1,c2,m.Straight(point(c2,1.),b))


def candidates(r,old,delta,extra=0,offset_angles=()):
    p=r.plans[old.id]; s=old.route.spans[0]; flip=s.a.instance_id!='lvd'; owner=p.b if p.b.ref.instance_id=='lvd' else p.a
    pieces=tuple(_reversed(x) for x in reversed(s.pieces)) if flip else s.pieces; axis=tangent(pieces[0],0.); base=pieces[0].a_mm
    assert not old.splice,old.id
    n=length(pieces[0]); R=p.bend+1.e-6
    def route(ps):
        return replace(old.route,spans=(replace(s,pieces=tuple(_reversed(x) for x in reversed(ps)) if flip else ps),))
    for slide in (0.,-.0005,.1,.25,.5,1.,2.,3.):
        start=shifted(add(pieces[0].b_mm,delta),axis,slide)
        if dist(start,owner.point_mm)+1.e-8<_port(owner,r.surplus).relief:continue
        for scale_angle in (*offset_angles,0.):
            theta=scale_angle*pi/180; normal=(0.,sin(theta),cos(theta))
            bend=m.Arc(shifted(start,normal,R),scale(normal,-1.),axis,R,pi/2)
            a=point(bend,1.); upper=(0.,0.,1.)
            prefix=(m.Straight(owner.point_mm,start),bend)
            if abs(theta)>1.e-7:
                transition=unit(sub(upper,scale(normal,dot(normal,upper))))
                follow=m.Arc(shifted(a,transition,R),scale(transition,-1.),normal,R,abs(theta))
                prefix=(*prefix,follow);a=point(follow,1.)
            for k,e in enumerate(pieces[2:21],2):
                if not isinstance(e,m.Straight) or dist(tangent(e,0.),upper)>1.e-8:continue
                result=shunt(a,point(e,.86),upper,R)
                if not result:continue
                yield route((*prefix,*result[:-1],m.Straight(result[-1].a_mm,e.b_mm),*pieces[k+1:]))
    for slide,angle in product((0.,.002,.12,.25,.5,-.05,-.2,-.4,.75,1.,1.5,2.,3.),(0.,*offset_angles)):
        _,moved,shape=rigid(base,axis,slide,angle)
        if n+slide+dot(sub(add(base,delta),owner.point_mm),axis)<owner.required_straight_mm+r.surplus-1.e-8:continue
        out=[]
        def displace(x):
            x=shape(x)
            if isinstance(x,m.Straight):return m.Straight(add(x.a_mm,delta),add(x.b_mm,delta))
            return replace(x,centre_mm=add(x.centre_mm,delta))
        parts=(m.Straight(owner.point_mm,add(moved(pieces[0].b_mm),delta)),*map(displace,pieces[1:]))
        for k,(new,old_line) in enumerate(zip(parts[2:21],pieces[2:21]),2):
            if not isinstance(old_line,m.Straight) or length(old_line)<5.:continue
            s0=point(new,.12); e0=point(old_line,.92); u=tangent(new,0.); v=tangent(old_line,0.)
            if dist(u,v)<1.e-8:
                result=shunt(s0,e0,v,R)
                if result:
                    ps=(*parts[:k],m.Straight(new.a_mm,result[0].b_mm),*result[1:-1],m.Straight(result[-1].a_mm,old_line.b_mm),*pieces[k+1:]);
                    yield route(ps)
                continue
            a=Port(s0,u,.002); b=Port(e0,scale(v,-1.),.002)
            for result in islice(chain((fillet(c,a,b,R,r.turn) for c in direct(a,b,R,r.turn)),analytic_paths(a,b,R,r.turn,100.),stock_slews(a,b,R,r.turn,100.)),10):
                if len(result)<2 or not isinstance(result[0],m.Straight) or not isinstance(result[-1],m.Straight):continue
                ps=(*parts[:k],m.Straight(new.a_mm,result[0].b_mm),*result[1:-1],m.Straight(result[-1].a_mm,old_line.b_mm),*pieces[k+1:]);
                yield route(ps)


def main(a):
    holds.require_clear();t0=perf_counter();f=q['approved']();raw=json.loads(a.input.read_bytes());cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),16)
    base_r,base,prior,serial,base_issues=pack['assess'](f,raw,cfg)
    best=pack['score'](base_r,prior,base_issues); counts={}
    motions=tuple(tuple(map(float,x.split(','))) for x in a.moves.split(';'))
    for du,dv in motions:
        p=refine['moved'](base.placement,(('lvd',du,dv),)); screen=refine['_screen'](f.inputs,p,rank=False)
        if screen.rejected:print('LVD exact pose rejected',du,dv,screen.issues[:1],flush=True);continue
        scene=build_scene(f.inputs,p,{})
        r=_Router(scene,cfg,a.seed);r.preflight();r.loop_shapes.update(base_r.loop_shapes);r.fanouts.update(base_r.fanouts);r.fixed=r._fixed_loops()
        sites={v.splice.id:v.splice for v in prior.values() if v.splice};world=add_splices(scene,sites); r._use_scene(world)
        opts={k:r._option(o.route,next(serial),o.splice,world) for k,o in prior.items()}
        updated={}; partial=[]; reasons={};
        for cid in a.order.split(','):
            locked={k:o for k,o in opts.items() if k not in ids or k in updated}
            r._install_choice(locked,scene);r._use_scene(world); stats=[]; chosen=None
            if (du,dv)==(0.,0.) and cid=='bat-lvd':updated[cid]=opts[cid];continue
            rays=(.25,-.25,.5,-.5,1.,-1.,2.,-2.,4.,-4.,6.,-6.,9.,-9.,14.,-14.,20.,-20.,30.,-30.,50.,-50.)
            for c in candidates(r,opts[cid],(du,dv,0.),offset_angles=rays):
                if not r.budget.spend():break
                opt=r._option(c,next(serial),None,world); trial={**locked,cid:opt}
                r._install_choice(trial,scene)
                p0=r.plans[cid]; route=opt.route
                hit=next(r._route_contacts(p0,route,r.wires,r.withdrawals),None)
                ps=route.spans[0].pieces if not p0.reverse else tuple(_reversed(z) for z in reversed(route.spans[0].pieces))
                if hit is None:hit=r._static(p0,ps)
                if hit is None:
                    chosen=opt;break
                stats.append(hit.blocker)
            reasons[cid]=(len(stats),max(set(stats),key=stats.count) if stats else None)
            if chosen:
                updated[cid]=chosen;opts[cid]=chosen
                if (du,dv)==(0.,0.):
                    problems=_diagnose(r,opts,scene);score=pack['score'](r,opts,problems)
                    if score<best:
                        best=score;pack['write'](f,r,scene,opts,problems,a.folder,f'exact C1 end repair of {cid}')
                        print('LVD EXACT POSE GAIN',du,dv,score,flush=True)
            else:
                partial.append(cid)
                if (du,dv)!=(0.,0.):break
            print('LVD exact pose lead',du,dv,cid,reasons[cid],'work',r.budget.work,flush=True)
        print('LVD exact pose summary',du,dv,tuple(updated),partial,reasons,'elapsed',round(perf_counter()-t0,2),flush=True)
        if not partial and set(ids)<=updated.keys():
            problems=_diagnose(r,opts,scene); score=pack['score'](r,opts,problems)
            if score<best:
                best=score;pack['write'](f,r,scene,opts,problems,a.folder,'screened LVD micro-pose and exact C1 end repairs')
                print('LVD EXACT POSE GAIN',du,dv,score,flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('folder',type=Path);a.add_argument('--work',type=int,default=36000);a.add_argument('--seed',type=int,default=31);a.add_argument('--order',default='switch-lvd,lvd-hv,lvd-gnd,bat-lvd');a.add_argument('--moves',default='0,0;0.25,0;0,0.25;0,0.5;0,0.75;0,-0.25');main(a.parse_args())
