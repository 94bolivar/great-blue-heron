from argparse import ArgumentParser
from collections import Counter
from itertools import islice
from pathlib import Path
from random import Random
from time import perf_counter
import json,pickle,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_guided import _diagnose,_members
from heron_layout._route_part_paths import _PlacedFan
from heron_layout._route_part_fan import PartChoice
from heron_layout.geometry import bounds
from heron_layout.router import _Router
from heron_layout.scene import add_splices

root=Path(__file__).parent
u=runpy.run_path(str(root/'final-join-6d6b.py'));q=u['q']; wg=frozenset(q['WG']); lvd=frozenset(('bat-lvd','lvd-gnd','lvd-hv','switch-lvd'))

def save(a,r,world,opts):
    a.native.write_bytes(codec.canonical_bytes({'placement':world.placement,'routes':{k:o.route for k,o in opts.items()},'splices':{o.splice.id:o.splice for o in opts.values() if o.splice}}))


def main(a):
    holds.require_clear(); time=perf_counter(); f=q['approved'](); bank=pickle.loads(a.bank.read_bytes()); raw=json.loads(a.warm.read_bytes()); cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),18)
    witness,base,retained,serial,problems=u['assess'](f,raw,cfg)
    if bank['placement']!=base.placement:raise ValueError('launches are not bound to the warm placement')
    status=Counter(); random=Random(a.seed); peak=0; order0=('wg-block','hv-wg','wg-input-return','wg-output-return','lvd-gnd','lvd-hv','switch-lvd','bat-lvd'); core=frozenset(a.release.split(','))
    for j,item in enumerate(bank['solutions'][:a.groups]):
        p=dict(item); partial={}; claimed={}
        for owner,cids in (('wg',wg),('lvd',lvd)):
            rows=tuple(p[c] for c in sorted(cids)); launch=tuple(x.launch for x in rows)
            areas=tuple(area for row in rows for area,_ in (*row.wires,*row.hardware))
            footprint=m.Box(tuple(min(v.lo_mm[k] for v in areas) for k in range(3)),tuple(max(v.hi_mm[k] for v in areas) for k in range(3)))
            c=PartChoice(launch,(),(),footprint); partial[owner]=_PlacedFan(owner,c,rows,witness._fan_reach(c))
        for n in range(a.orders):
            r=_Router(base,cfg,a.seed+100*j+n);r.preflight();r.loop_shapes.update(witness.loop_shapes);r.fanouts.update(witness.fanouts);r.fixed=r._fixed_loops();r.bank_seed=r.rng.getrandbits(64)
            # In later passes permit moving exactly the named thin wires. The
            # 35-wire proof is kept so they can be restored if a launch fits.
            held=dict(retained)
            if n%2:held={k:o for k,o in held.items() if k not in core}
            r._install_choice(held,base); r._fan_apply(partial,r.scene)
            marks=[]
            for cid in p:
                row=p[cid]
                for x,y in row.wires:
                    if h:=r._wires_near(y,r.wires,x):marks.append((cid,h.blocker));break
            if marks:
                status.update(marks); print('CONTINUATION blocked prefixes',j,n,marks,flush=True);continue
            if n<=1: seq=order0
            else:seq=tuple(random.sample(order0,len(order0)))
            r.routes={k:o.route for k,o in held.items()};r.reindex()
            for cid in seq:
                r.best,r.hits=None,{}
                stop=min(r.budget.limit,r.budget.order_work+a.per_wire);r.graph_end=r.budget.probe_stop=stop
                proposals=r._fan_continuations(r.plans[cid],stop,field_only=False)
                try: found=next(proposals,None)
                finally:proposals.close();r.budget.probe_stop=None
                if found:
                    route,site,world=found; held[cid]=r._option(route,next(serial),site,world)
                    r.routes[cid]=route;r.reindex()
                else:status[cid,r.best.blocker if r.best else 'no bounded field connection']+=1
            exact=_diagnose(r,held,base); certified=u['largest_joint'](r,held,exact,base); valid=len(certified)
            print('CONTINUATION scope',j,n,'coverage',len(held),'joint',valid,'score',u['score'](r,held,exact),'remaining',sorted(r.plans.keys()-held.keys()),'work',r.budget.work,'t',round(perf_counter()-time,2),flush=True)
            if valid>peak:
                peak=valid;save(a,r,base,held)
                if peak>=39:u['write'](f,r,base,held,exact,a.folder,f'coordinated pose, joined WG-LVD continuation {j}/{n}',certified)
                if peak==len(r.plans):return
    print('CONTINUATION done joint',peak,'blockers',status.most_common(16),'seconds',round(perf_counter()-time,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('bank',type=Path);a.add_argument('warm',type=Path);a.add_argument('native',type=Path);a.add_argument('folder',type=Path)
    a.add_argument('--work',type=int,default=48000);a.add_argument('--per-wire',type=int,default=3400);a.add_argument('--groups',type=int,default=12);a.add_argument('--orders',type=int,default=5);a.add_argument('--seed',type=int,default=31);a.add_argument('--release',default='usb-data,leg-data,strap-common,mast-spk-plus,mast-spk-minus');main(a.parse_args())
