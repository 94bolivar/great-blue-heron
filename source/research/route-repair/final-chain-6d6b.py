from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import product
from pathlib import Path
from hashlib import sha256
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout.router import _Router
from heron_layout.scene import build_scene

home=Path(__file__).parent
pack=runpy.run_path(str(home/'final-join-6d6b.py'));q=pack['q']; comp=runpy.run_path(str(home/'lvd-window-join.py')); refine=comp['refine']
chain=('lvd','hv','five')


def run(a):
    holds.require_clear(); begin=perf_counter(); f=q['approved'](); raw=json.loads(a.source.read_bytes()); cfg=m.RouteConfig(300,0,0,(6.,5.,4.),12)
    initial,base,opts,_,_=pack['assess'](f,raw,cfg)
    setup={k:comp['prep'](initial,opts,k) for k in ('lvd-gnd','lvd-hv','switch-lvd')}
    paths=[]; denied=[]; names=Counter(); outcomes=[]
    def variants():
        for d,e,b in product((1.,2.,3.,4.,6.,8.),(0.,.25,-.25,.5,-.5),(0.,-1.,-2.)):
            if a.span!=bool(e) and (a.span or e):continue
            if d<a.minimum:continue
            if a.landings and b:continue
            steps=tuple((k,d,e) for k in chain)+((('branch-block',b,0.),) if b else ())
            root=refine['moved'](base.placement,steps)
            yield steps,root
            if not a.landings:continue
            plan=initial.plans['five-output-return']
            landing=next(k for k in (plan.spec.a_landing_id,plan.spec.b_landing_id) if f.inputs.schedule.landings[k].instance_id=='gnd')
            allowed=f.inputs.schedule.landings[landing].choices.value
            present=root.assignments[landing]
            used={(x.terminal_id,x.slot) for k,x in root.assignments.items()
                  if f.inputs.schedule.landings[k].instance_id=='gnd' and k!=landing}
            for new in sorted(allowed,key=lambda x:(x.terminal_id,x.exit_option_id,x.slot)):
                if new==present or (new.terminal_id,new.slot) in used:continue
                yield (*steps,('assignment',landing,(new.terminal_id,new.exit_option_id,new.slot))),replace(root,assignments={**root.assignments,landing:new})
    for steps,child in variants():
        gate=refine['_screen'](f.inputs,child,rank=False)
        if gate.rejected:
            names.update((w.code,w.subject_ids) for w in gate.issues)
            denied.append((steps,gate.issues))
            continue
        scene=build_scene(f.inputs,child,{})
        try:_Router(scene,cfg,a.seed).preflight()
        except refine['_Refusal'] as why:
            denied.append((steps,(why.failure,)))
            names['native route preflight',why.failure.blocker_ids]+=1
            continue
        key=sha256(codec.canonical_bytes(child)).hexdigest()[:16]
        out=home/f'chain-child-{key}.json';out.write_bytes(codec.canonical_bytes(child))
        paths.append((steps,key,child));print('CHAIN SCREEN',key,steps,'seconds',round(perf_counter()-begin,2),flush=True)
    screen=a.output.with_suffix('.screen.json');screen.write_bytes(codec.canonical_bytes({'clean':paths,'rejected':denied,'blockers':names.most_common(16)}))
    print('CHAIN CENSUS',len(paths),'rejected',len(denied),'reasons',names.most_common(12),'seconds',round(perf_counter()-begin,2),flush=True)
    unique={}
    for facts,key,child in sorted(paths,key=lambda v:-v[0][0][1])[:a.disk_limit]:
        _,d,e=facts[0]
        if (d,e) in unique:cert=unique[d,e]
        else:
            cert={cid:comp['union'](p,term,cloud,d,e,a.step) for cid,(p,src,term,cloud) in setup.items()}
            unique[d,e]=cert
        outcomes.append((key,facts,cert))
        a.output.write_bytes(codec.canonical_bytes(outcomes))
        print('CHAIN DISKS',key,tuple((k,round(v[0],5),round(v[1],4)) for k,v in cert.items()),'steps',facts,'seconds',round(perf_counter()-begin,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('output',type=Path);a.add_argument('--seed',type=int,default=31)
    a.add_argument('--step',type=float,default=.095);a.add_argument('--span',action='store_true');a.add_argument('--landings',action='store_true')
    a.add_argument('--minimum',type=float,default=1.);a.add_argument('--disk-limit',type=int,default=25);run(a.parse_args())
