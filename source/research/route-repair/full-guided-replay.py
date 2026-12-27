"""Run the full native guided proof against the approved R33 payload."""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import perf_counter
import json
import re

from heron_layout import codec, holds, model as m
from heron_layout.catalogue import load_inputs, require_freeze
from heron_layout._route_guided import certify_guided


def measure(witnesses, routes):
    splice_owners = {v['splice']['id']:k for k,v in routes.items() if v.get('splice')}
    pairs, negative, counts, nonpair, motion = set(), set(), Counter(), [], []
    bounds = []
    for v in witnesses:
        a = v['conductor_id']; b = v['blocker_ids'][0] if v['blocker_ids'] else ''; detail = v['detail']
        mate = b if b in routes else next((k for sid,k in splice_owners.items() if b == sid or b.startswith(sid+':')), None)
        pair = tuple(sorted((a,mate))) if mate is not None and a is not None and mate != a else None
        if pair:
            pairs.add(pair)
        else:
            nonpair.append(v)
        if 'withdraw' in detail or 'payout' in detail or 'wire stroke' in detail:
            counts['withdrawal'] += 1
            motion.append(v)
        elif 'splice bod' in detail and ('no certified separation' in detail or 'barrel overlap' in detail):
            counts['barrel/barrel' if mate else 'barrel/fixed'] += 1
        elif 'splice body or reserve against wire' in detail:
            counts['barrel/wire'] += 1
        elif 'wire tube against' in detail:
            counts['wire/barrel' if mate else 'wire/fixed'] += 1
        elif any(word in detail for word in ('wire tube overlap','wire tube gap','nonlocal self')):
            counts['tube/tube'] += 1
        else:
            counts['other'] += 1
        if (n := re.search(r'clearance upper bound ([+\-\de.E]+) mm',detail)) and (mm := float(n[1])) < 0.:
            bounds.append((mm,a,b,v['position_mm']))
            if pair:
                negative.add(pair)
    return pairs,negative,counts,nonpair,motion,sorted(bounds)


def run(path,out,expected,baseline):
    holds.require_clear()
    at = perf_counter()
    raw = path.read_bytes()
    source_hash = sha256(raw).hexdigest()
    if expected is not None and source_hash != expected:
        raise ValueError(f'{path}: actual SHA-256 {source_hash} does not match {expected}')
    draft = json.loads(raw)
    inp = load_inputs(Path('data'))
    digest = codec.approval_payload_sha256(inp.schema_version,(inp.catalogue_sha256,inp.schedule_sha256,inp.rules_sha256))
    if digest != '7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168':
        raise m.SchemaError(f'expected R33 payload; got {digest}')
    approved = require_freeze(replace(inp,approval=replace(inp.approval,frozen=True,payload_sha256=digest)))
    r = certify_guided(approved,draft,m.RouteConfig(85000,0,0,(6.,5.,4.),24),12)
    violations = [json.loads(codec.canonical_bytes(v)) for v in r.violations]
    pairs,negative,kinds,nonpair,motion,bounds = measure(violations,draft['routes'])
    delta = {}
    if baseline is not None:
        b = json.loads(baseline.read_bytes())
        old = measure(b['violations'], draft['routes'])[0]
        delta = {'previous_pairs':len(old),'cleared':len(old-pairs),'introduced':len(pairs-old)}
    proof_started = r.result.failure is None or (bool(violations) and
                    all(v['detail'].endswith('; guided candidate after bounded local repair') for v in violations))
    summary = {'input_sha256':source_hash,'approval_payload_sha256':digest,'scheduled':len(inp.schedule.conductors),
               'encoded':len(draft['routes']),'full_joint_proof_reached':proof_started,
               'certified':len(r.result.routes),'native_pairs':len(pairs),'negative_bound_pairs':len(negative),
               'witness_count':len(violations),'witness_classes':dict(kinds),'nonpair':nonpair,'withdrawal':motion,
               'deepest_five':bounds[:5],'delta':delta,'seconds':round(perf_counter()-at,2)}
    pending = out.with_suffix(out.suffix+'.next')
    pending.write_bytes(codec.canonical_bytes({'placement':r.placement,'result':r.result,'violations':r.violations,
                                              'repairs':r.repairs,'summary':summary}))
    pending.replace(out)
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('candidate',type=Path)
    ap.add_argument('report',type=Path)
    ap.add_argument('--sha256')
    ap.add_argument('--baseline',type=Path)
    args = ap.parse_args()
    run(args.candidate,args.report,args.sha256,args.baseline)
