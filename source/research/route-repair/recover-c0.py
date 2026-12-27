from dataclasses import replace
from itertools import count
from pathlib import Path
from os import environ
import json

from heron_layout import codec, holds, model as m
from heron_layout.catalogue import load_inputs, require_freeze
from heron_layout._route_negotiation import _severity
from heron_layout.router import _Router
from heron_layout.scene import build_scene, add_splices


class Replay(_Router):
    def __init__(self, *args, prior, target):
        super().__init__(*args)
        self.prior, self.target, self.score = prior, target, None

    def _initial_banks(self, order, serial, share):
        saved, shapes = self.prior
        self.loop_shapes.clear()
        for cid, row in shapes.items():
            self.loop_shapes[cid] = tuple(codec.decode(m.Arc if 'radius_mm' in p else m.Straight,codec.canonical_bytes(p)) for p in row)
        self.fixed = self._fixed_loops()
        base = self.scene
        banks = {}
        for cid in order:
            bank = banks[cid] = []
            for old,pose in saved[cid]:
                route = codec.decode(m.Route,codec.canonical_bytes(old))
                splice = None if pose is None else codec.decode(m.SplicePlacement,codec.canonical_bytes(pose))
                world = base if splice is None else add_splices(base,{splice.id:splice})
                bank.append(self._option(route,next(serial),splice,world))
        self.budget.order_work = self.budget.work = 24122
        return banks,{}

    def _nonoverlap(self, chosen, edges, locked):
        current=(len(edges),sum(map(len,edges.values())),sum(_severity(h) for hs in edges.values() for _,h in hs))
        if self.score is None or current < self.score:
            self.score=current
            pending=self.target.with_suffix('.next')
            pending.write_bytes(codec.canonical_bytes({'placement':self.scene.placement,
                 'routes':{cid:o.route for cid,o in chosen.items()},'splices':{o.splice.id:o.splice for o in chosen.values() if o.splice is not None},
                 'loop_shapes':self.loop_shapes,'guide_pairs':len(edges),'work':self.budget.work,'round':len(self.rounds)}))
            pending.replace(self.target)
            print('checkpoint',len(self.rounds),len(chosen),current,self.budget.work,flush=True)
        return super()._nonoverlap(chosen,edges,locked)


if __name__ == '__main__':
    holds.require_clear()
    tmp=Path(environ['TEMP'])
    source=tmp/'heron-anneal/r32-adaptive-field/first-improvement/9e1c-wall-6d6b738ff0fe30ea.json'
    p=codec.decode(m.Placement,source.read_bytes())
    i=load_inputs(Path('data'))
    d=codec.approval_payload_sha256(i.schema_version,(i.catalogue_sha256,i.schedule_sha256,i.rules_sha256))
    f=require_freeze(replace(i,approval=replace(i.approval,frozen=True,payload_sha256=d)))
    prior=json.loads((tmp/'heron-long/c0-6d6b/out/isolated-paths.json').read_bytes())
    cfg=m.RouteConfig(500_000,0,9,(22.,13.,8.),16)
    bench=Replay(build_scene(f.inputs,p,{}),cfg,31,prior=prior,target=tmp/'routerbuilder-r33/c0-replay-best.json')
    result=bench._feasible()
    print('recovery final',bench.score,bench.rounds,result.failure,flush=True)
