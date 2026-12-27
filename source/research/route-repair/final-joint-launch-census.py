from argparse import ArgumentParser
from collections import Counter
from collections.abc import Mapping
from dataclasses import replace
from functools import lru_cache
from hashlib import sha256
from itertools import count,islice,product
from math import acos,cos,pi,sin,dist
from pathlib import Path
from time import perf_counter
import json,pickle,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_motion import _Wire
from heron_layout._route_part_fan import _catalogue_banks,_incidence,_compatible,_make_choice,PartLaunch,_Candidate
from heron_layout._route_part_paths import _admit_member,_departure_trap,_PlacedFan
from heron_layout._route_plan import _port,_reversed,_wire_size
from heron_layout._route_search import Port
from heron_layout.geometry import bounds,length,point,tangent
from heron_layout.router import _Router
from heron_layout.scene import build_scene,add_splices

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']; variants=runpy.run_path(str(h/'final-wg-single-launch.py')); r0=runpy.run_path(str(h/'wg-stem-join.py'))
WG=frozenset(q['WG']); LVD=frozenset(('lvd-gnd','lvd-hv','switch-lvd','bat-lvd'))

def index_row(r,base,launch):
    trial=_admit_member(r,launch,base)
    if trial and all(r._wires_near(w,r.wires,area) is None for area,w in trial.wires):return trial
    return None


def lvd_starts(r,world,cid,quota):
    p=r.plans[cid]; i=next(j for j,t in enumerate(p.terminals) if t.ref.instance_id=='lvd'); terminal=p.terminals[i]; land=(p.spec.a_landing_id,p.spec.b_landing_id)[i]; p0=replace(p,a=terminal)
    start=_port(terminal,r.surplus); axis=start.axis; vert=(0.,0.,1.); other=cross(axis,vert);R=p.bend+1.e-6
    chosen={}; times=Counter()
    def clear(p,term=()):
        return not r.hits_solid(p0,p,complete=True,terminals=term) and not r._wires_near(_Wire(cid,p0.radius,p),r.wires)
    for run,theta,azimuth in product((.002,.1,.35,.75,1.5,3.,5.,8.),(90.,82.,74.,65.,55.,45.,38.,30.,24.),range(0,360,5)):
        base=shifted(start.point,axis,start.relief+run); nose=m.Straight(start.point,base)
        if not clear(nose,(terminal,)):break
        a=azimuth*pi/180; target=unit(add(scale(vert,cos(a)),scale(other,sin(a))))
        phi=theta*pi/180;
        bend=m.Arc(shifted(base,target,R),scale(target,-1.),axis,R,phi)
        if not clear(bend):continue
        tip=point(bend,1.); travel=tangent(bend,1.)
        for d in (10.,14.,22.,32.):
            reach=shifted(tip,travel,d); last=m.Straight(tip,reach)
            if not clear(last):continue
            k=(tuple(round(pos/2.5) for pos in reach),tuple(round(v*4) for v in travel))
            if k not in chosen:
                prefix=(nose,bend,last); end=Port(reach,travel,.002)
                start_w=PartLaunch(cid,land,world.placement.assignments[land],i,p.profile,p.profile,prefix,None,None,None,None,end)
                if trial:=index_row(r,world,start_w):chosen[k]=trial
            if len(chosen)>=quota:return tuple(chosen.values())
    return tuple(chosen.values())


def existing_start(r,world,old,new_plan):
    if old.splice is None:return None
    before,after,rev=r0['to_owner'](old,'wg'); w0=before.pieces[0]; new=next(t for t in new_plan.terminals if t.ref.instance_id=='wg')
    delta=sub(new.point_mm,w0.a_mm)
    _,move,shape=r0['new_geometry'](w0.a_mm,tangent(w0,0.),delta[0],0.)
    factory=tuple(map(shape,before.pieces)); part=replace(old.splice,origin_mm=move(old.splice.origin_mm))
    b0=shape(after.pieces[0]);
    if not isinstance(b0,m.Straight):return None
    side=new_plan.terminals.index(new);land=(new_plan.spec.a_landing_id,new_plan.spec.b_landing_id)[side]
    launch=PartLaunch(old.id,land,world.placement.assignments[land],side,before.profile_id,after.profile_id,factory,b0,part,before.b,after.a,
                      Port(b0.b_mm,tangent(b0,0.),.002))
    return index_row(r,world,launch)


def main(a):
    holds.require_clear(); begun=perf_counter(); f=q['approved'](); raw=json.loads(a.draft.read_bytes()); cfg=m.RouteConfig(a.work,0,0,(6.,5.,4.),12)
    old,base,current_opt,serial,_=pack['assess'](f,raw,cfg); placement=codec.decode(m.Placement,a.placement.read_bytes()); world=build_scene(f.inputs,placement,{}); r=_Router(world,cfg,a.seed);r.preflight();r.loop_shapes.update(old.loop_shapes);r.fanouts.update(old.fanouts);r.fixed=r._fixed_loops()
    ids=WG|LVD; affected=set()
    for cid,x in current_opt.items():
        if not pack['snap']['endpoints_match'](r,x.route):affected.add(cid)
    held={k:o for k,o in current_opt.items() if k not in ids|affected and k not in a.unpin.split(',')}
    r._install_choice(held,world)
    print('JOINT LAUNCH hard retained',len(held),'changed endpoints',sorted(affected),'temporarily unpinned',a.unpin,flush=True)
    occupied=r.scene; wg_by={k:{} for k in WG}; lvd_by={k:{} for k in LVD}
    for owner,bank in (('wg',wg_by),('lvd',lvd_by)):
        # Catalogue paths are candidates only: independently certify their real scene.
        ends=_incidence(f.inputs,owner); save=dict(r.permissions)
        try:
            for group in _catalogue_banks(r,f.inputs,owner,ends):
                for opts in group:
                    cid=opts.launch.conductor_id
                    if cid in bank and (admit:=index_row(r,occupied,opts.launch)):
                        bank[cid][opts.launch]=admit
        finally:r.permissions=save
        for cid in sorted(bank):
            if owner=='lvd':
                more=lvd_starts(r,occupied,cid,a.lvd)
            else:
                old_routes=(current_opt[cid],)
                for option in old_routes:
                    if candidate:=existing_start(r,occupied,option,r.plans[cid]):bank[cid][candidate.launch]=candidate
                more=q['vertical_starts'](r,occupied,owner,cid)
                if not a.fast:
                    more=(*more,*variants['rising_starts'](r,occupied,cid))
            for candidate in more:
                if all(r._wires_near(w,r.wires,b) is None for b,w in candidate.wires):bank[cid][candidate.launch]=candidate
            print('JOINT LAUNCH domain',owner,cid,len(bank[cid]),'seconds',round(perf_counter()-begun,2),flush=True)
            a.output.with_suffix('.banks.pickle').write_bytes(pickle.dumps((wg_by,lvd_by)))
    banks={**{k:tuple(v.values()) for k,v in wg_by.items()},**{k:tuple(v.values()) for k,v in lvd_by.items()}}
    r._use_scene(occupied); misses=Counter()
    @lru_cache(maxsize=500000)
    def ok(k,i,l,j):
        p,z=banks[k][i],banks[l][j]
        if not _compatible(r,p,z):
            misses[k,l,'shared geometry']+=1;return False
        if (bad:=_departure_trap(r,p,z) or _departure_trap(r,z,p)):
            misses[k,l,bad.blocker]+=1;return False
        return True
    def both(k,i,l,j):return ok(k,i,l,j) if k<l else ok(l,j,k,i)
    stack=[]; found=[]; visited=0
    def descend(dom):
        nonlocal visited
        visited+=1
        if not dom:
            found.append(tuple((cid,banks[cid][i]) for cid,i in stack));return
        if visited>=a.compatibility or len(found)>=a.count:return
        k,ss=min(dom.items(),key=lambda x:(len(x[1]),x[0]))
        for i in ss:
            d={}
            for l,items in dom.items():
                if l==k:continue
                avail=tuple(j for j in items if both(k,i,l,j))
                if not avail:break
                d[l]=avail
            else:
                stack.append((k,i));descend(d);stack.pop()
                if visited>=a.compatibility or len(found)>=a.count:return
    descend({k:tuple(range(len(v))) for k,v in banks.items()})
    data={'placement':placement,'solutions':found,'sizes':{k:len(v) for k,v in banks.items()},'comparisons':ok.cache_info().misses,'blockers':misses.most_common(25)}
    a.output.write_bytes(pickle.dumps(data));print('JOINT LAUNCH RESULT',len(found),'comparisons',ok.cache_info().misses,'visited',visited,'blockers',misses.most_common(8),'seconds',round(perf_counter()-begun,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('draft',type=Path);a.add_argument('placement',type=Path);a.add_argument('output',type=Path)
    a.add_argument('--seed',type=int,default=31);a.add_argument('--work',type=int,default=26000);a.add_argument('--lvd',type=int,default=84)
    a.add_argument('--compatibility',type=int,default=18000);a.add_argument('--count',type=int,default=15)
    a.add_argument('--unpin',default='usb-data,leg-data,strap-common,mast-spk-plus,mast-spk-minus')
    a.add_argument('--fast',action='store_true');main(a.parse_args())
