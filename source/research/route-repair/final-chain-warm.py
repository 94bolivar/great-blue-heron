from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import product
from math import dist
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,scale,sub
from heron_layout._route_guided import _diagnose
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed,_wire_size
from heron_layout.geometry import length,point,tangent
from heron_layout.router import _Router
from heron_layout.scene import build_scene,add_splices

h=Path(__file__).parent
u=runpy.run_path(str(h/'final-join-6d6b.py'));q=u['q']; micro=runpy.run_path(str(h/'lvd-pose-exact-join.py'))
Z=(0.,0.,0.)

def moved(p,d):
    return m.Straight(add(p.a_mm,d),add(p.b_mm,d)) if isinstance(p,m.Straight) else replace(p,centre_mm=add(p.centre_mm,d))


def adjust_start(pieces,delta,bend,stop):
    if dist(delta,Z)<1.e-8:
        yield pieces
        return
    for k,p in enumerate(pieces[:stop]):
        if not isinstance(p,m.Straight) or length(p)<1.e-6:continue
        for lo,hi in ((.12,.95),(.25,.95),(.35,.93),(.5,.9),(.05,.97)):
            towards=tangent(p,0.); a=add(point(p,lo),delta); b=point(p,hi)
            s=micro['shunt'](a,b,towards,bend)
            if not s:
                continue
            first=m.Straight(add(p.a_mm,delta),s[0].b_mm); last=m.Straight(s[-1].a_mm,p.b_mm)
            if len(s)==1:
                if dist(sub(add(p.a_mm,delta),p.a_mm),scale(towards,sum(x*y for x,y in zip(delta,towards))))>1.e-8:continue
                yield (*map(lambda x:moved(x,delta),pieces[:k]),m.Straight(add(p.a_mm,delta),p.b_mm),*pieces[k+1:])
            else:
                yield (*map(lambda x:moved(x,delta),pieces[:k]),first,*s[1:-1],last,*pieces[k+1:])


def rejoin(ps,da,db,bend):
    if dist(da,db)<1.e-8:
        yield ps if dist(da,Z)<1.e-8 else tuple(moved(p,da) for p in ps)
        return
    for s in adjust_start(ps,da,bend,max(2,len(ps)//2) if dist(db,Z)>1.e-8 else min(len(ps),18)):
        if dist(db,Z)<1.e-8:
            yield s;continue
        rev=tuple(_reversed(p) for p in reversed(s))
        for candidate in adjust_start(rev,db,bend,max(2,len(ps)//2) if dist(da,Z)>1.e-8 else min(len(ps),18)):
            yield tuple(_reversed(p) for p in reversed(candidate))


def retarget(r,base,old,old_scene,plan):
    route=old.route; sp=old.splice; ends=plan.terminals[::-1] if plan.reverse else plan.terminals
    t0,t1=ends; spans=route.spans; d0=sub(t0.point_mm,point(spans[0].pieces[0],0.));d1=sub(t1.point_mm,point(spans[-1].pieces[-1],1.))
    if (spans[0].a,spans[-1].b)!=(t0.ref,t1.ref):return
    if dist(tangent(spans[0].pieces[0],0.),t0.outward_axis)>1.e-8 or dist(tangent(spans[-1].pieces[-1],1.),scale(t1.outward_axis,-1.))>1.e-8:return
    if plan.loops and (dist(d0,Z)>1.e-8 or dist(d1,Z)>1.e-8):return
    if sp is None:
        for ps in rejoin(spans[0].pieces,d0,d1,plan.bend+1.e-6):
            pcs=tuple(_reversed(p) for p in reversed(ps)) if plan.reverse else ps
            if r._static(plan,pcs) is None:
                yield replace(route,spans=(replace(spans[0],pieces=ps),)),None,r.scene
        return
    # The uncut factory side and its terminals move rigidly with a moved part.
    # The custom extension, with no factory stock cap, takes the offset.
    lead=plan.leads[::-1] if plan.reverse else plan.leads
    factory=0 if lead[0] is not None else 1
    delta=d0 if factory==0 else d1
    site=sp if dist(delta,Z)<1.e-8 else replace(sp,origin_mm=add(sp.origin_mm,delta))
    world=add_splices(base,{**r.splices,site.id:site});r._use_scene(world)
    if not r._splice_space((x for x in world.solids.values() if x.owner==site.id),plan.id):return
    ref=spans[factory]; ref=replace(ref,pieces=tuple(moved(p,delta) for p in ref.pieces)) if dist(delta,Z)>=1.e-8 else ref
    flexible=spans[1-factory];_,minimum=_wire_size(world.inputs,flexible.profile_id,plan.id)
    tail_deltas=(delta,d1) if factory==0 else (d0,delta)
    for ps in rejoin(flexible.pieces,*tail_deltas,minimum+1.e-6):
        fg=replace(flexible,pieces=ps)
        candidates=(ref,fg) if factory==0 else (fg,ref)
        a,b=(r._splice_plans(plan,x,site.id) for x in candidates)
        if not (r._static(a,candidates[0].pieces) or r._static(b,candidates[1].pieces) or r._splice_gap(a,b,*(x.pieces for x in candidates))):
            yield replace(route,spans=candidates),site,world


def main(a):
    holds.require_clear(); at=perf_counter(); f=q['approved'](); raw=json.loads(a.source.read_bytes()); cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),12)
    old,base,prior,serial,_=u['assess'](f,raw,cfg); placement=codec.decode(m.Placement,a.child.read_bytes()); scene=build_scene(f.inputs,placement,{})
    r=_Router(scene,cfg,a.seed);r.preflight();r.loop_shapes.update(old.loop_shapes);r.fanouts.update(old.fanouts);r.fixed=r._fixed_loops();r.bank_seed=r.rng.getrandbits(64)
    retained={};missing=sorted(r.plans.keys()-prior.keys()); status=Counter()
    ordered=tuple(sorted(prior,key=lambda k:(not u['snap']['endpoints_match'](r,prior[k].route),-r.plans[k].radius,k)))
    for cid in ordered:
        if cid in a.skip.split(','):missing.append(cid);continue
        r._install_choice(retained,scene);opt=prior[cid];candidate=None; r.best,r.hits=None,{}
        for route,splice,world in retarget(r,scene,opt,old.scene,r.plans[cid]):
            option=r._option(route,next(serial),splice,world)
            if next(r._route_contacts(r.plans[cid],route,r.wires,r.withdrawals,entries=option.entries),None) is None:
                candidate=option;break
        if candidate is None:
            missing.append(cid); status[r.best.blocker if r.best else 'new end or local shunt']+=1
        else:retained[cid]=candidate
    print('CHAIN WARM',len(retained),'missing',missing,'blockers',status.most_common(12),'seconds',round(perf_counter()-at,2),flush=True)
    def save():
        a.output.write_bytes(codec.canonical_bytes({'placement':placement,'routes':{k:o.route for k,o in retained.items()},'splices':{o.splice.id:o.splice for o in retained.values() if o.splice}}))
    save()
    for cid in [k for k in a.fill.split(',') if k in missing]:
        if r.budget.order_work>=r.budget.limit-200:break
        r._install_choice(retained,scene); bank=[]; refusal=r._grow_bank(cid,bank,serial,a.per_wire,1,field_only=False)
        if bank:retained[cid]=bank[0]; missing.remove(cid); save()
        print('CHAIN WARM fill',cid,len(bank),len(retained),refusal,'work',r.budget.work,'seconds',round(perf_counter()-at,2),flush=True)
    rows=_diagnose(r,retained,scene);print('CHAIN WARM exact current',u['score'](r,retained,rows),'missing',missing,flush=True)
    if len(retained)>=39:u['write'](f,r,scene,retained,rows,a.folder,'certified warm replay on coordinated pose')

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('child',type=Path);a.add_argument('output',type=Path);a.add_argument('folder',type=Path)
    a.add_argument('--seed',type=int,default=31);a.add_argument('--work',type=int,default=88000);a.add_argument('--per-wire',type=int,default=4800);a.add_argument('--skip',default='');a.add_argument('--fill',default='');main(a.parse_args())
