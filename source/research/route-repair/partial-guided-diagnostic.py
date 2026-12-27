"""Replay an unpublished candidate; never create a RouteResult or a layout."""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from itertools import count
from pathlib import Path
from time import perf_counter
import json

from heron_layout import codec, holds, model as m
from heron_layout.catalogue import load_inputs, require_freeze
from heron_layout._route_guided import _decode, _diagnose, _guided_wire, _issue, _object, _splice_pose
from heron_layout._route_plan import _Refusal
from heron_layout.router import _Router, _check_config, _routing_inputs
from heron_layout.scene import add_splices, build_scene


def diagnose(path, expected_sha256):
    holds.require_clear()
    start = perf_counter()
    encoded = path.read_bytes()
    source_sha256 = sha256(encoded).hexdigest()
    if expected_sha256 and source_sha256 != expected_sha256:
        raise ValueError(f'{path}: candidate hash {source_sha256} does not match {expected_sha256}')
    draft = _object(json.loads(encoded))
    if draft['schema'] != 'guided-joint/1':
        raise m.SchemaError('expected guided-joint/1')
    raw = load_inputs(Path('data'))
    digest = codec.approval_payload_sha256(raw.schema_version, (raw.catalogue_sha256, raw.schedule_sha256, raw.rules_sha256))
    if digest != '7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168':
        raise m.SchemaError(f'expected R33 input payload, got {digest}')
    approved = require_freeze(replace(raw, approval=replace(raw.approval, frozen=True, payload_sha256=digest)))
    inputs = _routing_inputs(approved)
    if any(c.role.value is None for c in inputs.schedule.conductors.values()):
        raise m.SchemaError('schedule has an unresolved conductor role')
    config = m.RouteConfig(85000, 0, 0, (6., 5., 4.), 24)
    _check_config(config)
    routes = _object(draft['routes'])
    scheduled = inputs.schedule.conductors.keys()
    if extra := sorted(routes.keys() - scheduled):
        raise m.SchemaError(f'unknown scheduled conductor(s) {extra}')
    missing = sorted(scheduled - routes.keys())
    guide_issues = {issue['wire']:issue['reason'] for issue in draft.get('issues', ())}
    base = build_scene(inputs, _decode(m.Placement, draft['placement']), {})
    r = _Router(base, config, 12)
    r.preflight()
    splices, rejected, options = {}, {}, {}
    for cid, value in sorted(routes.items()):
        try:
            if (pose := _object(value).get('splice')) is not None:
                splice = _splice_pose(cid, pose)
                if splice.part_id not in (r.plans[cid].spec.splice_part_ids.value or ()):
                    raise m.SchemaError('guided splice part is not scheduled for this conductor')
                splices[splice.id] = splice
        except (KeyError, OverflowError, m.SchemaError) as error:
            rejected[cid] = str(error)
    r._use_scene(add_splices(base, splices) if splices else base)
    serial = count()
    for cid, record in sorted(routes.items()):
        if cid in rejected:
            continue
        try:
            route, splice = _guided_wire(r, r.plans[cid], record, splices.get(f'splice:{cid}'))
            options[cid] = r._option(route, next(serial), splice, r.scene)
        except _Refusal as error:
            rejected[cid] = error.failure
        except (KeyError, OverflowError, m.SchemaError) as error:
            rejected[cid] = str(error)
    r.fixed = r._fixed_loops()
    native = _diagnose(r, options, base)
    splice_owners = {o.splice.id:cid for cid,o in options.items() if o.splice is not None}
    pairs, solitary, negative = {}, [], set()
    for cid, hit in native:
        other = hit.blocker if hit.blocker in options else next((owner for key, owner in splice_owners.items()
                      if hit.blocker == key or hit.blocker.startswith(key + ':')), None)
        witness = _issue(cid, hit)
        if other is None or other == cid:
            solitary.append(witness)
            continue
        key = tuple(sorted((cid, other)))
        pairs.setdefault(key, []).append(witness)
        if 'clearance upper bound -' in witness.detail:
            negative.add(key)
    return {'kind':'native-partial-diagnostic-only', 'publishable':False, 'complete_coverage':len(options)==len(scheduled),
            'source_sha256':source_sha256, 'approval_payload_sha256':digest, 'scheduled':len(scheduled),
            'emitted':len(routes), 'bound':len(options), 'omitted':{cid:guide_issues.get(cid, 'not emitted') for cid in missing},
            'emitted_but_unbound':rejected, 'pair_count':len(pairs), 'negative_bound_pair_count':len(negative),
            'witness_count':len(native), 'pairs':[{'conductors':key,'witnesses':hits} for key,hits in sorted(pairs.items())],
            'other_witnesses':solitary, 'seconds':round(perf_counter()-start,2)}


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('candidate',type=Path)
    parser.add_argument('report',type=Path)
    parser.add_argument('--sha256')
    args = parser.parse_args()
    report = diagnose(args.candidate,args.sha256)
    pending = args.report.with_suffix(args.report.suffix+'.next')
    pending.write_bytes(codec.canonical_bytes(report))
    pending.replace(args.report)
    print(codec.canonical_bytes({k:v for k,v in report.items() if k not in ('pairs','other_witnesses')}).decode())
