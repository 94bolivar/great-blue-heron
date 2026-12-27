from argparse import ArgumentParser
from collections import Counter
from itertools import chain,count,islice
from math import cos,pi,sin
from pathlib import Path
from time import perf_counter
import json,runpy

from heron_layout import codec,holds,model as m
from heron_layout.geometry import bounds,length,point,tangent
from heron_layout._route_clearance import add,cross,scale,shifted,unit
from heron_layout._route_lift import _local,_renew
from heron_layout._route_motion import _Hit
from heron_layout._route_part_fan import _Candidate
from heron_layout._route_plan import _reversed
from heron_layout._route_search import Port,direct,fillet
from heron_layout._route_stock import stock_slews
from heron_layout._route_unfused import analytic_paths

root=Path(__file__).parent
refine=runpy.run_path(str(root/'wg-refine-6d6b.py')); q=refine['q']


def tilted(r,old,limit,owner='wg',angles=(.25,-.25,.50,-.5,1.,-1.,1.5,-1.5,2.,-2.,3.,-3.,5.,-5.)):
    plan=r.plans[old.id]; route=old.route
    forward=route.spans[0].a.instance_id==owner
    n=0 if forward else len(route.spans)-1
    world=route.spans[n].pieces
    pieces=world if forward else tuple(_reversed(p) for p in reversed(world))
    first=next((j for j,p in enumerate(pieces) if isinstance(p,m.Arc)),None)
    if first is None:return
    old_arc=pieces[first]; a0=point(old_arc,0.)
    h=old_arc.tangent0; d=scale(old_arc.radial0,-1.); sideways=cross(h,d)
    ends=tuple(j for j,p in enumerate(pieces) if first<j<first+9 and isinstance(p,m.Straight))
    for amount in angles:
        a=amount*pi/180; direction=unit(add(scale(d,cos(a)),scale(sideways,sin(a))))
        bend=m.Arc(shifted(a0,direction,old_arc.radius_mm),scale(direction,-1.),h,old_arc.radius_mm,old_arc.sweep_rad)
        start=Port(point(bend,1.),tangent(bend,1.),.002)
        for j in ends:
            p=pieces[j]; end=Port(p.b_mm,scale(tangent(p,0.),-1.),.002)
            cap=sum(map(length,pieces[first+1:j+1]))+8.
            straight=(fillet(v,start,end,bend.radius_mm,r.turn) for v in islice(direct(start,end,bend.radius_mm,r.turn),12))
            paths=chain(straight,islice(analytic_paths(start,end,bend.radius_mm,r.turn,cap),16),
                        islice(stock_slews(start,end,bend.radius_mm,r.turn,cap),28))
            for path in paths:
                if r.budget.order_work>=limit or not r.budget.spend():return
                if not path or length(path[0])<=.001 or length(path[-1])<=.001:continue
                prefix=(bend,*path)
                if forward: a,b,change=first,j,prefix
                else: a,b,change=len(world)-1-j,len(world)-1-first,tuple(_reversed(p) for p in reversed(prefix))
                if adjusted:=_renew(r,plan,route,old.splice,n,a,b,change):
                    yield adjusted


def patch(args):
    holds.require_clear()
    at=perf_counter(); f=q['approved'](); snap=json.loads(q['CHECKPOINT'].read_bytes()); rows=json.loads(args.bank.read_bytes())['quartets']; serial=count()
    proofs={}; failures=Counter();seen=set(); outcome=Counter()
    for j,row in enumerate(rows[:args.variants]):
        p=q['decode'](m.Placement,row['placement'])
        r,base,pin=q['setup'](f.inputs,p,snap,m.RouteConfig(args.work,0,0,(6.,5.,4.),24))
        splices={k:q['decode'](m.SplicePlacement,v) for k,v in row['splices'].items()}
        world=q['add_splices'](base,splices); options={}
        for cid,value in row['routes'].items():
            options[cid]=r._option(q['decode'](m.Route,value),next(serial),splices.get(f'splice:{cid}'),world)
        cid='wg-output-return'; old=options[cid]; plan=r.plans[cid]
        exits=refine['route_exits'](r,r.plans['hv-nine']); held={k:o for k,o in options.items() if k!=cid}
        # The full route variant is retained only after its sampled/geometry
        # departure obstruction has gone and HV-nine has an actual legal path.
        def cut(o):
            return refine['return_cut'](r,exits,_Candidate(None,tuple((bounds(w.piece),w) for w in o.entries),o.hardware))
        blocked=cut(old)
        if not blocked:
            outcome['already possible by screen']+=1; continue
        _,where,upper=blocked
        key=old.route,old.splice,tuple((k,o.route,o.splice) for k,o in sorted(held.items()))
        if key in seen:continue
        seen.add(key)
        r._install_choice({**pin,**held},base); r._use_scene(world)
        hit=_Hit('hv-nine','WG outlet covers the required HV-nine departure disk',where,upper)
        candidates=[]
        for fine in (False,True):
            stop=min(r.budget.limit,r.budget.order_work+(1100 if fine else 250))
            r.graph_end=r.budget.probe_stop=stop
            try:
                for wire in _local(r,old,hit,stop,fine=fine):
                    o=r._option(wire,next(serial),old.splice,world)
                    if cut(o) is None:
                        candidates.append(o)
                        if len(candidates)>=args.probe:break
            finally:r.budget.probe_stop=None
            if len(candidates)>=args.probe:break
        if not candidates:
            limit=min(r.budget.limit,r.budget.order_work+1700)
            for wire in tilted(r,old,limit):
                o=r._option(wire,next(serial),old.splice,world)
                if cut(o) is None:
                    candidates.append(o)
                    if len(candidates)>=args.probe:break
        for candidate in candidates:
            four={**held,cid:candidate}
            if miss:=q['physical_routes'](r,base,pin,four):
                failures[miss[:2]]+=1;continue
            outcome['clear quartet leaves departure open']+=1
            r._install_choice({**pin,**four},base)
            r.bank_seed=r.rng.getrandbits(64)
            tail=[]
            bad=r._grow_bank('hv-nine',tail,serial,args.hv_work,1,field_only=False)
            if not tail:
                failures['hv-nine',bad.blocker_ids[0] if bad and bad.blocker_ids else 'no path']+=1
                continue
            joint={**four,'hv-nine':tail[0]}
            if miss:=q['physical_routes'](r,base,pin,joint):
                failures[miss[:2]]+=1;continue
            sig=tuple((o.route,o.splice) for _,o in sorted(joint.items()))
            if sig not in proofs:
                proofs[sig]=(p,joint)
                q['write_proofs'](args.output,proofs.values(),base,failures,round(perf_counter()-at,2))
                print('FIVE CERTIFIED',j,len(proofs),'work',r.budget.work,'elapsed',round(perf_counter()-at,2),flush=True)
            if len(proofs)>=args.count:break
        print('outlet trial',j,'open submillimetre candidates',len(candidates),'proved sets',len(proofs),
              'cumulative',dict(outcome),'blockers',failures.most_common(6),'elapsed',round(perf_counter()-at,2),flush=True)
        if len(proofs)>=args.count:break
    q['write_proofs'](args.output,proofs.values(),base,failures,round(perf_counter()-at,2))
    print('WG-plus-HV-nine done','certified',len(proofs),'elapsed',round(perf_counter()-at,2),flush=True)


if __name__=='__main__':
    p=ArgumentParser();p.add_argument('bank',type=Path);p.add_argument('output',type=Path);p.add_argument('--probe',type=int,default=3)
    p.add_argument('--variants',type=int,default=12)
    p.add_argument('--work',type=int,default=14000);p.add_argument('--hv-work',type=int,default=2200);p.add_argument('--count',type=int,default=12)
    patch(p.parse_args())
