from argparse import ArgumentParser
from dataclasses import replace
from pathlib import Path
from functools import lru_cache
from time import perf_counter
import json,runpy

from heron_layout import codec,holds,model as m
from heron_layout import _route_guided as guided
from heron_layout._route_negotiation import _severity

root=Path(__file__).parent
snap=runpy.run_path(str(root/'wg-pin-replay.py')); q=snap['bank_util']; rep=snap['repair_util']
WG=q['WG']

def put(directory,name,value):
    p=directory/name; tmp=p.with_suffix(p.suffix+'.staging'); tmp.write_bytes(codec.canonical_bytes(value)); tmp.replace(p)

def assess(f,raw,cfg):
    defaults=json.loads(q['CHECKPOINT'].read_bytes())
    r,base,opts,serial=rep['load_options'](f,{**defaults,**raw},cfg,31)
    rows=guided._diagnose(r,opts,base)
    return r,base,opts,serial,rows

def score(r,opts,rows):
    return len(r.plans.keys()-opts.keys()),*guided._score(opts,rows)

def findings(opts,rows):
    for cid,hit in rows:
        yield {'wire':cid,'other_wire':hit.blocker if hit.blocker in opts else None,'blocker':hit.blocker,
               'additional_blockers':hit.others,'point_mm':hit.where,'margin_upper_mm':hit.upper,'detail':hit.detail}

def largest_joint(r,opts,rows,base):
    names=frozenset(opts)
    known=tuple(rows)
    @lru_cache(None)
    def prune(remaining):
        edges=[]
        for cid,h in known:
            owners=guided._members(opts,cid,h.blocker)
            if not owners:
                owners=(cid,)
            if all(k in remaining for k in owners):
                edges.append(owners)
        if not edges:
            return remaining
        use={k:sum(k in group for group in edges) for k in remaining}
        edge=min(edges,key=lambda g:(len(g),-sum(use[k] for k in g),g))
        return max((prune(remaining-{k}) for k in edge),key=lambda g:(len(g),tuple(sorted(g))))
    available=prune(names)
    # Diagnose is itself only a proposal here: rerun every retained tube and payout.
    while available:
        residual=guided._diagnose(r,{k:opts[k] for k in sorted(available)},base)
        if not residual:
            return sorted(available)
        known=(*known,*residual);prune.cache_clear();available=prune(names)
    return []


def write(f,r,base,opts,rows,folder,source,certified=None):
    folder.mkdir(parents=True,exist_ok=True)
    if certified is None:
        certified=largest_joint(r,opts,rows,base)
    missing=sorted(r.plans.keys()-opts.keys())
    measured=score(r,opts,rows)
    payload={'certificate_revision':'splice-motion-d6a-v1','score':measured,'route_count':len(opts),'missing':missing,'jointly_certified':certified,
             'violations':tuple(findings(opts,rows)),'source':source,
             'complete_and_jointly_certified':not missing and len(certified)==len(r.plans) and not rows}
    content={'routes':{k:v.route for k,v in opts.items()},'splices':{v.splice.id:v.splice for v in opts.values() if v.splice}}
    if (folder/'joint.json').exists():
        old=json.loads((folder/'joint.json').read_bytes())
        if old.get('certificate_revision')==payload['certificate_revision'] and (-len(old['jointly_certified']),*old['score'])<=(-len(certified),*measured):
            print('not replacing a stronger saved snapshot',old['score'],measured,flush=True);return False
    # Historical and current views are each a single atomic source of truth.
    put(folder,'snapshot.json',{'placement':base.placement,**content,'joint':payload})
    put(folder,'placement.json',base.placement);put(folder,'routes.json',content);put(folder,'joint.json',payload)
    print('SAVED',source,'score',measured,'bound',len(opts),'jointly certified',len(certified),'missing',missing,flush=True)
    for w in rows:
        print('witness',w,flush=True)
    return True

def run(args):
    holds.require_clear(); t0=perf_counter(); f=q['approved']()
    cfg=m.RouteConfig(20000,0,0,(6.,5.,4.),12)
    raw=json.loads(args.draft.read_bytes()); r,base,opts,serial,rows=assess(f,raw,cfg)
    if not rows and len(opts)==len(r.plans):
        trial=guided._certify_options(r,base,opts,serial)
        certificates=sorted(opts) if trial.result.failure is None and not trial.violations else []
        write(f,r,base,opts,rows,args.folder,args.source,certificates)
    else:
        write(f,r,base,opts,rows,args.folder,args.source)
    print('elapsed',round(perf_counter()-t0,3),flush=True)

if __name__=='__main__':
    p=ArgumentParser();p.add_argument('draft',type=Path);p.add_argument('folder',type=Path);p.add_argument('source');run(p.parse_args())
