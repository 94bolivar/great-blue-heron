from argparse import ArgumentParser
from dataclasses import replace
from itertools import count
from math import dist
from pathlib import Path
from time import perf_counter
import json

from heron_layout import codec, holds, model as m
from heron_layout.catalogue import load_inputs, require_freeze
from heron_layout import _route_guided as guided
from heron_layout._route_isolation import _binding
from heron_layout._route_plan import _reversed
from heron_layout._route_search import EPS
from heron_layout.router import _Router
from heron_layout.scene import build_scene, add_splices


def load_options(frozen, raw, config, seed):
    placement=codec.decode(m.Placement,codec.canonical_bytes(raw['placement']))
    base=build_scene(frozen.inputs,placement,{})
    r=_Router(base,config,seed)
    r.preflight()
    r.loop_shapes.update((cid,tuple(codec.decode(m.Arc if p['tag']=='arc' else m.Straight,codec.canonical_bytes(p)) for p in row))
                         for cid,row in raw['loop_shapes'].items())
    splices={kid:codec.decode(m.SplicePlacement,codec.canonical_bytes(v)) for kid,v in raw['splices'].items()}
    r._use_scene(add_splices(base,splices) if splices else base)
    options={}; serial=count()
    for cid,value in sorted(raw['routes'].items()):
        route=codec.decode(m.Route,codec.canonical_bytes(value)); splice=splices.get(f'splice:{cid}')
        proof=_binding(r,cid,route,splice)
        if proof is None:
            raise m.SchemaError(f'{cid}: does not bind to saved loop shape, placement, or splice')
        options[cid]=r._option(proof,next(serial),splice,r.scene)
        if route.loop_witnesses:
            p=r.plans[cid]; w=route.loop_witnesses[0]; pieces=route.spans[0].pieces
            index=w.payout_straight_index
            if p.reverse:
                pieces=tuple(_reversed(q) for q in reversed(pieces))
                index=len(pieces)-1-index
            portal,_=r._loop_space(p,p.loops[0])
            leg=pieces[index]
            tail=(m.Straight(portal.centre,leg.b_mm),) if dist(portal.centre,leg.b_mm)>EPS else ()
            r.fanouts[cid]=(*tail,*pieces[index+1:])
    r.fixed=r._fixed_loops()
    return r,base,options,serial


def main(args):
    holds.require_clear()
    raw=json.loads(args.candidate.read_bytes()); at=perf_counter()
    i=load_inputs(Path('data'))
    digest=codec.approval_payload_sha256(i.schema_version,(i.catalogue_sha256,i.schedule_sha256,i.rules_sha256))
    assert digest=='7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168',digest
    frozen=require_freeze(replace(i,approval=replace(i.approval,frozen=True,payload_sha256=digest)))
    cfg=m.RouteConfig(args.work,0,args.rounds,(6.,5.,4.),24)
    saved=guided._diagnose; best=None; attempts=0
    def track(r,options,base):
        nonlocal best,attempts
        rows=saved(r,options,base); attempts+=1; score=guided._score(options,rows)
        if best is None or score<best:
            best=score
            witness=tuple(guided._issue(cid,hit) for cid,hit in rows)
            pending=args.report.with_suffix('.next')
            pending.write_bytes(codec.canonical_bytes({'kind':'unpublished-repair-candidate','placement':base.placement,
                  'routes':{cid:o.route for cid,o in options.items()},'splices':{o.splice.id:o.splice for o in options.values() if o.splice is not None},
                  'loop_shapes':r.loop_shapes,'score':score,'work':r.budget.work,'violations':witness}))
            pending.replace(args.report)
            print('lift score',score,'work',r.budget.work,'after',attempts,'elapsed',round(perf_counter()-at,2),flush=True)
        return rows
    guided._diagnose=track
    if raw.get('schema')=='guided-joint/1':
        result=guided.certify_guided(frozen,raw,cfg,args.seed)
    else:
        r,base,options,serial=load_options(frozen,raw,cfg,args.seed)
        if set(options)!=set(r.plans):
            raise m.SchemaError('benchmark requires all scheduled conductors')
        result=guided._certify_options(r,base,options,serial)
    print('lift done',best,'work',result.result.work,'full geometry clear',result.result.failure is None,
          'repairs',result.repairs,'total evaluations',attempts,'elapsed',round(perf_counter()-at,2),flush=True)


if __name__=='__main__':
    ap=ArgumentParser(); ap.add_argument('candidate',type=Path); ap.add_argument('report',type=Path)
    ap.add_argument('--work',type=int,default=18000); ap.add_argument('--rounds',type=int,default=8); ap.add_argument('--seed',type=int,default=31)
    main(ap.parse_args())
