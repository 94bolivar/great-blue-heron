from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from itertools import product
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout.geometry import bounds
from heron_layout.router import _Router
from heron_layout.scene import build_scene

h=Path(__file__).parent
r=runpy.run_path(str(h/'wg-refine-6d6b.py'));q=r['q']

def centre(box):return tuple((a+b)*.5 for a,b in zip(box.lo_mm,box.hi_mm))

def flip(f,placement,at):
    pose=placement.poses['lvd']
    key='lvd:body'; old=centre(bounds(build_scene(f,placement,{}).solids[key]));
    test=replace(placement,poses={**placement.poses,'lvd':replace(pose,turn=(pose.turn+2)%4)})
    c=centre(bounds(build_scene(f,test,{}).solids[key]));
    centred=replace(test,poses={**test.poses,'lvd':replace(test.poses['lvd'],u_mm=pose.u_mm+old[0]-c[0],v_mm=pose.v_mm+old[1]-c[1])})
    print('FLIP mount translation',at,pose,centred.poses['lvd'],'body',old,'raw rotated centre',c,flush=True)
    return centred


def moved_assignments(inp,p):
    land='lvd-hv-b'; original=p.assignments[land]; choices=inp.schedule.landings[land].choices.value
    occupied={x.terminal_id:k for k,x in p.assignments.items() if k!=land and x.slot==original.slot and inp.schedule.landings[k].instance_id=='hv'}
    yield (),p
    for a in sorted(choices,key=lambda x:(x.terminal_id,x.exit_option_id,x.slot)):
        if a==original:continue
        other=occupied.get(a.terminal_id)
        if other is None:
            yield ((land,a),),replace(p,assignments={**p.assignments,land:a});continue
        possibilities=[b for b in inp.schedule.landings[other].choices.value if b.terminal_id==original.terminal_id and b.slot==original.slot]
        for b in sorted(possibilities,key=lambda x:x.exit_option_id):
            yield ((land,a),(other,b)),replace(p,assignments={**p.assignments,land:a,other:b})


def run(a):
    holds.require_clear();start=perf_counter(); f=q['approved'](); inp=f.inputs; raw=json.loads(a.source.read_bytes());p=q['decode'](m.Placement,raw['placement']);
    if a.chain==0:p=r['moved'](p,(('hv',-3.,0.),('five',-3.,0.)))
    base=flip(inp,p,a.chain); cfg=m.RouteConfig(100,0,0,(6.,5.,4.),6)
    order=(lambda v:(v[0],abs(v[1]),v[1])) if a.west_first else (lambda v:(abs(v[0])+abs(v[1]),abs(v[0]),v))
    poses=sorted(product((u*.5 for u in range(-16,7)),(v*.5 for v in range(-4,7))),key=order)
    screened=[]; denied=[]; names=Counter();
    for u,v in poses:
        child=r['moved'](base,(('lvd',u,v),)); candidates=tuple(moved_assignments(inp,child)) if a.landings else (((),child),)
        for j,(change,variant) in enumerate(candidates):
            screen=r['_screen'](inp,variant,rank=False)
            if screen.rejected:
                names.update((i.code,i.subject_ids) for i in screen.issues);denied.append((u,v,change,screen.issues))
                # A pose-only body or tool refusal unaffected by the HV lugs
                # cannot be cured by retrying the landing permutations.
                if j==0 and a.landings and any(not any(k.startswith('hv:stud-') or k in ('lvd-hv','hv-wg','hv-nine','hv-five') for k in i.subject_ids) for i in screen.issues):
                    break
                continue
            try:_Router(build_scene(inp,variant,{}),cfg,13).preflight()
            except r['_Refusal'] as problem:
                denied.append((u,v,change,(problem.failure,)));names['preflight',problem.failure.blocker_ids]+=1;continue
            key=sha256(codec.canonical_bytes(variant)).hexdigest()[:16]; path=h/f'final-flipped-lvd-{key}.json';path.write_bytes(codec.canonical_bytes(variant));screened.append((u,v,change,key));
            print('FLIP SCREENED',a.chain,u,v,change,key,'seconds',round(perf_counter()-start,2),flush=True)
            if len(screened)>=a.count:break
        if len(screened)>=a.count:break
    a.output.write_bytes(codec.canonical_bytes({'chain':a.chain,'admitted':screened,'rejected':denied,'frequent':names.most_common(25)}));
    print('FLIP CENSUS',a.chain,'admitted',len(screened),'refused',len(denied),'blockers',names.most_common(9),'seconds',round(perf_counter()-start,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('output',type=Path);a.add_argument('--chain',type=int,choices=(0,3),default=3)
    a.add_argument('--count',type=int,default=20);a.add_argument('--landings',action='store_true');a.add_argument('--west-first',action='store_true');run(a.parse_args())
