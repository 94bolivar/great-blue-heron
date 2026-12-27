from argparse import ArgumentParser
from collections import Counter
from itertools import count
from pathlib import Path
from time import perf_counter
import json,runpy

from heron_layout import codec,holds,model as m
from heron_layout._route_guided import _guided_wire,_splice_pose
from heron_layout._route_plan import _Refusal
from heron_layout.scene import add_splices

util=runpy.run_path(str(Path(__file__).with_name('wg-complete.py')))


def prove(args):
    holds.require_clear()
    at=perf_counter(); snap=json.loads(util['CHECKPOINT'].read_bytes())
    i=util['approved']().inputs; p=util['decode'](m.Placement,snap['placement'])
    r,base,pinned=util['setup'](i,p,snap,m.RouteConfig(1000,0,0,(6.,5.,4.),8))
    serial=count(); failures=Counter(); banks={k:[] for k in util['WG']}; proof={}; seen=set()
    for line in args.source.read_bytes().splitlines():
        draft=json.loads(line)
        if util['decode'](m.Placement,draft['placement'])!=p:
            raise m.SchemaError('scoped continuation changed the 6d6b placement')
        rows=draft['routes']; q={}
        r._install_choice(pinned,base)
        splices={cid:_splice_pose(cid,data['splice']) for cid,data in rows.items() if data.get('splice') is not None}
        r._use_scene(add_splices(base,{v.id:v for v in splices.values()}) if splices else base)
        for cid,data in sorted(rows.items()):
            if cid not in banks:
                continue
            try:
                route,site=_guided_wire(r,r.plans[cid],data,splices.get(cid))
            except (_Refusal,m.SchemaError) as e:
                failures[cid,str(e)]+=1
                continue
            q[cid]=r._option(route,next(serial),site,r.scene if site else None)
        for cid,o in q.items():
            if (key:=(o.route,o.splice)) in seen:
                continue
            seen.add(key)
            if hit:=util['physical_routes'](r,base,pinned,{cid:o}):
                failures[hit[:2]]+=1
            else:
                banks[cid].append(o)
        if set(q)==set(banks):
            util['joint'](r,base,pinned,{cid:[o] for cid,o in q.items()},proof,failures,args.count)
        if len(proof)>=args.count:
            break
    util['joint'](r,base,pinned,banks,proof,failures,args.count)
    elapsed=round(perf_counter()-at,2)
    util['write_proofs'](args.output,proof.values(),base,failures,elapsed)
    print('native WG guide bank',{k:len(v) for k,v in banks.items()},'certified quartets',len(proof),'time',elapsed,
          'misses',failures.most_common(10),flush=True)


if __name__=='__main__':
    parser=ArgumentParser(); parser.add_argument('source',type=Path); parser.add_argument('output',type=Path)
    parser.add_argument('--count',type=int,default=40)
    prove(parser.parse_args())
