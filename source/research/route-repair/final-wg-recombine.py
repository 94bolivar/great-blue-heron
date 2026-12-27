from argparse import ArgumentParser
from collections import Counter
from itertools import combinations,count,product
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import box_far
from heron_layout._route_hardware import _separated
from heron_layout._route_guided import _diagnose
from heron_layout._route_negotiation import _Congestion
from heron_layout.geometry import bounds
from heron_layout.scene import add_splices

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py')); q=pack['q']; replay=pack['snap']

def pair_hardware(r,a,b):
    nominal=r.rules.limits['body_nominal_gap_mm'].value; inflated=r.rules.limits['body_inflated_gap_mm'].value
    return all(box_far(x,y,max(nominal,inflated)) or
               _separated(v,w,inflated=False,clearance=nominal) and _separated(v,w,clearance=inflated)
               for x,v in a.hardware for y,w in b.hardware if v.kind==w.kind=='body')

def main(a):
    holds.require_clear(); at=perf_counter(); f=q['approved'](); raw=json.loads(a.input.read_bytes()); r,base,prior,serial,current=pack['assess'](f,raw,m.RouteConfig(3000,0,0,(6.,5.,4.),24));
    WG=tuple(a.wires.split(',')); fixed={k:o for k,o in prior.items() if k not in WG}; known={k:{} for k in WG}
    for k in WG:
        o=prior[k]; known[k][o.route,o.splice]=o
    banks=[json.loads(a.bank.read_bytes())['quartets']]
    for source in ('c0-13-round10-lift.json','c0-13-round10-input.json','final-v075-43-wire.json'):
        banks.append((json.loads((h/source).read_bytes()),))
    for extra in sorted(h.glob('final-complete-new-*.json')):
        banks.append((json.loads(extra.read_bytes()),))
    for rows in banks:
        for draft in rows:
            for k in WG:
                if k not in draft['routes']:continue
                path=q['decode'](m.Route,draft['routes'][k]); siteid=f'splice:{k}'
                b=draft['splices'].get(siteid); splice=q['decode'](m.SplicePlacement,b) if b is not None else None
                if not replay['endpoints_match'](r,path):path=replay['axial_retarget'](r,path)
                if path is not None and (path,splice) not in known[k]:
                    world=add_splices(base,{siteid:splice}) if splice else base
                    known[k][path,splice]=r._option(path,next(serial),splice,world)
    choices={k:[] for k in WG}; refused=Counter(); r._install_choice(fixed,base)
    for cid in WG:
        for option in known[cid].values():
            v=option.splice
            fixed_splices={o.splice.id:o.splice for o in fixed.values() if o.splice}
            world=add_splices(base,{**fixed_splices,v.id:v}) if v else r.scene
            r._use_scene(world)
            violations=tuple(hit for area,body in option.hardware if (hit:=r._splice_obstacle(body,area)))
            if violations:
                refused.update((cid,x.blocker,x.detail) for x in violations);continue
            if q['physical_routes'](r,base,{}, {cid:option}):continue
            choices[cid].append(option)
    print('RECOMBINE viable', {k:(len(known[k]),len(v)) for k,v in choices.items()}, 'rejections',refused.most_common(12),'elapsed',round(perf_counter()-at,2),flush=True)
    # Keep an old failing route available while we repair the other components.
    for k,c in choices.items():
        if not c:c.append(prior[k])
    price=_Congestion(r,{})
    rivals={o.serial:tuple(k for k,z in fixed.items() if price.overlaps(o,z) or not pair_hardware(r,o,z)) for c in choices.values() for o in c}
    def cost(group):
        moved=[(x.id,y.id) for x,y in combinations(group,2) if price.overlaps(x,y) or not pair_hardware(r,x,y)]
        owner_list=tuple((o.id,k) for o in group for k in rivals[o.serial])+tuple(moved)
        return len(owner_list),len({k for z in owner_list for k in z}),sum(o.cost for o in group),tuple(o.serial for o in group)
    group=[()]
    for cid in sorted(WG,key=lambda k:len(choices[k])):
        group=sorted((g+(o,) for g,o in product(group,choices[cid])),key=cost)[:96]
    best=pack['score'](r,prior,current)
    for picked in group[:a.count]:
        new={**fixed,**{o.id:o for o in picked}}; issues=_diagnose(r,new,base);s=pack['score'](r,new,issues)
        if s<best:
            best=s; print('RECOMBINE GAIN',s,'rough',cost(picked),'elapsed',round(perf_counter()-at,2),flush=True)
            pack['write'](f,r,base,new,issues,a.folder,'recombined exact WG bank with updated splice geometry proof')
            a.output.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:o.route for k,o in new.items()},'splices':{o.splice.id:o.splice for o in new.values() if o.splice}}))
    print('RECOMBINE done',best,'elapsed',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('bank',type=Path);a.add_argument('output',type=Path);a.add_argument('folder',type=Path)
    a.add_argument('--count',type=int,default=22);a.add_argument('--wires',default='wg-block,wg-input-return,hv-wg');main(a.parse_args())
