from argparse import ArgumentParser
from dataclasses import replace
from itertools import count
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout import _route_guided as guide
from heron_layout.scene import build_scene,add_splices
from heron_layout.router import _Router

root=Path(__file__).parent
pack=runpy.run_path(str(root/'final-join-6d6b.py')); q=pack['q']


def read_guide(frozen,raw,cfg,seed):
    base=build_scene(frozen.inputs,guide._decode(m.Placement,raw['placement']),{})
    r=_Router(base,cfg,seed);r.preflight(); serial=count()
    splices={}
    for cid,v in sorted(raw['routes'].items()):
        if v.get('splice'):
            site=guide._splice_pose(cid,v['splice']);splices[site.id]=site
    r._use_scene(add_splices(base,splices) if splices else base)
    options={}
    for cid,v in sorted(raw['routes'].items()):
        try:
            route,site=guide._guided_wire(r,r.plans[cid],v,splices.get(f'splice:{cid}'))
            options[cid]=r._option(route,next(serial),site,r.scene)
        except (KeyError,OverflowError,m.SchemaError,guide._Refusal) as exc:
            print('guided route refused',cid,str(exc),flush=True)
    r.fixed=r._fixed_loops()
    return r,base,options,serial


def run(args):
    holds.require_clear(); begin=perf_counter(); frozen=q['approved'](); raw=json.loads(args.draft.read_bytes()); cfg=m.RouteConfig(args.work,0,args.rounds,(6.,5.,4.),24)
    get=read_guide if raw.get('schema')=='guided-joint/1' else lambda f,raw,c,seed:pack['assess'](f,raw,c)[:4]
    r,base,options,serial=get(frozen,raw,cfg,args.seed)
    r.pinned.update(('bat-fuse',*q['WG'],*args.pins.split(',')))
    if args.merge:
        # Restore exact native pinned paths (which never depend on JS's re-encoding).
        reference=json.loads(args.merge.read_bytes()); rn,bn,extra,_=pack['assess'](frozen,reference,replace(cfg,max_ripups=0))[:4]
        if base.placement!=bn.placement:raise ValueError('cannot merge different placements')
        for k,o in extra.items():
            if k in r.pinned or k not in options:
                options[k]=r._option(o.route,next(serial),o.splice,rn.scene)
    saved=guide._diagnose; best=None
    def save_native(x,b,chosen,rows):
        nonlocal best
        now=pack['score'](x,chosen,rows)
        if best is not None and best<=now:return
        best=now
        data={'placement':b.placement,'routes':{k:o.route for k,o in chosen.items()},'splices':{o.splice.id:o.splice for o in chosen.values() if o.splice}}
        out=args.draft.with_suffix('.improved-native.json')
        out.write_bytes(codec.canonical_bytes(data))
        print('exact replay',args.draft.name,'score',best,'work',x.budget.work,'s',round(perf_counter()-begin,2),flush=True)
        if not rows and len(chosen)==len(x.plans):
            pack['write'](frozen,x,b,chosen,rows,args.folder,args.draft.name,sorted(chosen))
        elif best[1]<=args.publish_at or not (args.folder/'joint.json').exists():
            try:
                lock=args.folder/('.writer')
                args.folder.mkdir(parents=True,exist_ok=True)
                lock.mkdir()
            except FileExistsError:return
            try:pack['write'](frozen,x,b,chosen,rows,args.folder,args.draft.name)
            finally:lock.rmdir()
    def observe(x,chosen,b):
        rows=saved(x,chosen,b)
        save_native(x,b,chosen,rows)
        # The saver certifies a subset; restore the solver's active world before returning.
        x._install_choice(chosen,b)
        return rows
    rows=saved(r,options,base);save_native(r,base,options,rows)
    if args.rounds and rows and len(options)>=args.minimum:
        guide._diagnose=observe
        try: outcome=guide._certify_options(r,base,options,serial)
        finally:guide._diagnose=saved
        print('lifted exact',args.draft.name,'score',best,'failure',outcome.result.failure,'work',outcome.result.work,'elapsed',round(perf_counter()-begin,2),flush=True)
    else:print('finished exact replay',args.draft.name,'score',best,'elapsed',round(perf_counter()-begin,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('draft',type=Path);a.add_argument('folder',type=Path);a.add_argument('--merge',type=Path)
    a.add_argument('--rounds',type=int,default=8);a.add_argument('--work',type=int,default=36000);a.add_argument('--seed',type=int,default=31)
    a.add_argument('--pins',default='hv-nine')
    a.add_argument('--minimum',type=int,default=41);a.add_argument('--publish-at',type=int,default=9);run(a.parse_args())
