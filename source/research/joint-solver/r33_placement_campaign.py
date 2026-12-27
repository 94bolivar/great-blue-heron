"""Qualify R33 placements and autonomous Node route banks with exact native replays."""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import errno
from hashlib import sha256
from importlib import import_module
from itertools import chain
import json
import math
import multiprocessing as mp
from multiprocessing.connection import wait
import os
from pathlib import Path
import pickle
import shutil
import signal
import subprocess
from time import monotonic
from typing import TYPE_CHECKING, TextIO

if TYPE_CHECKING:
    from heron_layout import _engine, model as m, router

ROOT = Path(__file__).resolve().parent
PAYLOAD = '7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168'
ORIENTATIONS = ('X_NEG', 'X_POS', 'Y_NEG', 'Y_POS')
MOVES = WIRE_MOVES = 4000
REROUTES = 200
MIN_BOUND = 42
FUSE_WIRE = 'hv-five'
WG_WIRES = ('hv-wg', 'wg-block', 'wg-input-return', 'wg-output-return')
STRONG_WIRES = frozenset((FUSE_WIRE, *WG_WIRES))
MAX_SECONDS = 35 * 60
MAX_LANES = 5
# Worker request IDs cross the JSON protocol as JavaScript numbers.
INDEX_LIMIT = 1 << 53
DEFAULT_SEED = 330033


@dataclass(frozen=True)
class Plan:
    directory: Path
    began: float
    deadline: float
    lanes: int
    seed: int
    first: int
    end: int
    imports: tuple[Path, ...]

    @property
    def prepared(self) -> Path:
        return self.directory / 'prepared.pickle'

    def expired(self) -> bool:
        return monotonic() >= self.deadline


def seconds(since: float) -> float:
    return round(monotonic() - since, 6)


def json_line(value: object) -> str:
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def write_json(path: Path, value: object) -> None:
    path.write_text(json_line(value) + '\n', encoding='utf-8', newline='\n')


def emit(log: TextIO, event: str, **fields: object) -> None:
    print(json_line(dict(event=event, **fields)), file=log, flush=True)


def template_path(up: str) -> Path:
    return ROOT / f'campaign-r33-v2-{up}.json'


def load_problem(expected: dict[str, str] | None = None, *, conductors: set[str] | None = None
                 ) -> tuple[_engine.Problem, dict[str, str]]:
    from heron_layout import _engine, codec

    templates = []
    barrels = {}
    for up in ORIENTATIONS:
        path = template_path(up)
        payload = path.read_bytes()
        digest = sha256(payload).hexdigest()
        if expected is not None:
            if digest != expected[up]:
                raise ValueError(f'{path}: v2 template changed since setup')
        else:
            barrel_path = ROOT / f'joint-r33-barrel-{up}.json'
            barrel = barrel_path.read_bytes()
            barrels[up] = sha256(barrel).hexdigest()
            base = json.loads(barrel)
            value = json.loads(payload)
            guide, field = base['guide'], base['field']
            if (base['version'] != 1 or guide['up'] != up or field['up'] != up
                    or set(guide['byWire']) != conductors or base['initialRules'] != []
                    or any(part['access'] is not None or part['accessShape'] is not None
                           for variants in field['splices'] for part in variants)):
                raise ValueError(f'{barrel_path}: not an exact R33 barrel template for {up}')
            if (value['guide'].pop('requireWgFan', None) is not True
                    or value['guide'].pop('admissionV2', None) is not True or value != base):
                raise ValueError(f'{path}: expected only the requireWgFan and admissionV2 overlay on {barrel_path.name}')
        templates.append(_engine.Template(up, digest, payload))
    manifest = codec.canonical_bytes(tuple((t.orientation, t.sha256) for t in templates))
    return _engine.Problem(sha256(manifest).hexdigest(), tuple(templates)), barrels


def prepare(plan: Plan) -> None:
    from heron_layout import _engine, codec, search
    from probe import frozen

    began = monotonic()
    data = frozen(ROOT / 'data')
    inputs = data.inputs
    conductors = set(inputs.schedule.conductors)
    if inputs.approval.payload_sha256 != PAYLOAD or len(conductors) != 43:
        raise ValueError(f'expected frozen R33 ({PAYLOAD}) and 43 conductors; got '
                         f'{inputs.approval.payload_sha256}, {len(conductors)} conductors')
    identity = codec.run_identity(data)
    packed, barrels = load_problem(conductors=conductors)
    _engine.prime(data, packed)
    try:
        config = search.bind_config(data, search.default_config(plan.seed, inputs.rules.id))
    finally:
        _engine.close()
    (generator,) = config.generators
    if (generator.parameters['moves'], generator.parameters['wire_moves']) != (MOVES, WIRE_MOVES):
        raise ValueError('expected generator budgets moves=4000 and wire_moves=4000')
    templates = {t.orientation: t.sha256 for t in packed.templates}
    sources = (Path(__file__).name, 'judge.py', 'probe.py', 'heron_layout/_engine.py',
               'heron_layout/engine/worker.mjs', 'heron_layout/engine/ab-search.mjs',
               'r33-wide-score.py', 'r33-native/partial-guided-diagnostic.py',
               'r33-native/heron_layout/_route_guided.py')
    hashes = dict(approval_payload_sha256=PAYLOAD, identity=asdict(identity),
                  problem_sha256=packed.sha256, templates=templates, barrel_templates=barrels,
                  search_config_sha256=sha256(codec.canonical_bytes(config)).hexdigest(),
                  scratch_sources={name: sha256((ROOT / name).read_bytes()).hexdigest() for name in sources})
    with plan.prepared.open('wb') as stream:
        pickle.dump((data, config, identity, hashes), stream, protocol=pickle.HIGHEST_PROTOCOL)
    write_json(plan.directory / 'setup.json', dict(hashes=hashes, conductors=sorted(conductors),
               campaign_seed=str(plan.seed), first_index=plan.first, end_index=plan.end, lanes=plan.lanes,
               generator=generator.generator, generator_version=generator.version,
               parameters=dict(generator.parameters), negotiated_reroute_budget=REROUTES,
               imports=[dict(index=INDEX_LIMIT - 1 - ordinal, source=path.relative_to(ROOT).as_posix(),
                             placement_sha256=path.parent.name) for ordinal, path in enumerate(plan.imports)],
               seconds_limit=plan.deadline - plan.began, prepare_seconds=seconds(began)))
    print(f'CAMPAIGN_READY {plan.directory}', flush=True)


def selected_wg_clear(native: router._Router, world: m.Scene, index: int) -> bool:
    from heron_layout._route_part_fan import choices, transformed
    from heron_layout._route_part_paths import _admit_member, _compatible

    variants = choices(world.inputs, 'wg')
    if not 0 <= index < len(variants):
        return False
    group = transformed(variants[index], world.frames['wg'])
    if sorted(w.conductor_id for w in group.launches) != list(WG_WIRES):
        return False
    admitted = []
    for launch in group.launches:
        row = _admit_member(native, launch, world)
        if row is None or any(not _compatible(native, row, previous) for previous in admitted):
            return False
        admitted.append(row)
    return True


def read_authority(path: Path) -> tuple[m.Placement, bytes, dict]:
    from heron_layout import codec, model as m

    payload = path.read_bytes()
    digest = sha256(payload).hexdigest()
    placement = codec.decode(m.Placement, payload)
    if (digest != path.parent.name or payload != codec.encode_placement(placement)
            or placement.up_side not in ORIENTATIONS):
        raise ValueError(f'{path}: authority must be canonical and named by its placement SHA-256')
    source = dict(path=path.relative_to(ROOT).as_posix(), sha256=digest)
    admission = path.with_name('admission.json')
    if admission.is_file():
        raw = admission.read_bytes()
        prior = json.loads(raw)
        if (prior['placement_sha256'] != digest or prior['orientation'] != placement.up_side
                or prior['hashes']['approval_payload_sha256'] != PAYLOAD):
            raise ValueError(f'{admission}: previous placement authority does not bind to frozen R33')
        source.update(admission_sha256=sha256(raw).hexdigest(), old_index=prior['index'], old_seed=prior['seed'])
    return placement, payload, source


def exact_checks(inputs: m.Inputs, placement: m.Placement, judge_placement, index: int,
                 log: TextIO) -> tuple[router._Router, dict[str, float]] | str:
    from heron_layout import model as m, router, scene
    from heron_layout._route_plan import _Refusal
    from heron_layout._search_screen import _screen

    began = monotonic()
    screened = _screen(inputs, placement, rank=False, collect=True)
    screen_s = seconds(began)
    emit(log, 'screened', index=index, seconds=screen_s, passed=not screened.rejected,
         issues=[(i.code, i.subject_ids) for i in screened.issues])
    if screened.rejected:
        return 'screen_rejected'
    began = monotonic()
    world = scene.build_scene(inputs, placement, {})
    try:
        native = router._Router(world, m.RouteConfig(0, 0, 0, (), 0), 0)
        failures = tuple(native._preflight_failures(certified_only=True))
    except _Refusal as error:
        failures = (error.failure,)
    preflight_s = seconds(began)
    emit(log, 'preflight', index=index, seconds=preflight_s, passed=not failures,
         failures=[(f.kind, f.conductor_id, f.blocker_ids, f.detail) for f in failures])
    if failures:
        return 'preflight_rejected'
    findings, judge_s = judge_placement(placement)
    emit(log, 'judged', index=index, seconds=judge_s, passed=not findings, findings=findings)
    if findings:
        return 'judge_rejected'
    return native, dict(screen=screen_s, preflight=preflight_s, judge=judge_s)


def draft_error(draft: dict, payload: bytes, scheduled: set[str], seed: str,
                template_sha256: str, reroute_budget: int) -> str | None:
    from heron_layout import _engine, codec

    if codec.encode_placement(_engine._placement(draft['placement'])) != payload:
        return 'draft placement differs from canonical authority'
    routes = draft['routes'].keys()
    issues = [row['wire'] for row in draft['issues']]
    if not routes <= scheduled or len(issues) != len(set(issues)) or set(issues) != scheduled - routes:
        return 'draft routes and issues do not account for the frozen schedule'
    if not STRONG_WIRES <= routes:
        return f'strong witness routes were not exported: {sorted(STRONG_WIRES - routes)}'
    provenance = draft['provenance']
    if (provenance.get('mode') != 'fresh-field' or 'native_input_sha256' not in provenance
            or provenance['native_input_sha256'] is not None or provenance.get('resumed_sha256') is not None):
        return 'draft is not from an autonomous fresh field'
    if provenance.get('seed') != seed or provenance.get('template_sha256') != template_sha256:
        return 'draft does not bind the recipe seed and v2 template'
    stats = draft['stats']
    actual = stats.get('reroutes')
    if (provenance.get('budgets', {}).get('reroutes') != reroute_budget or type(actual) is not int
            or not 0 <= actual <= reroute_budget):
        return 'draft reroute counts do not bind the expected stage budget'
    return None


def native_replay(stage: Path, name: str, draft: dict, scheduled: set[str]) -> dict:
    file = stage / f'{name}.json'
    raw = (json_line(draft) + '\n').encode('utf-8')
    file.write_bytes(raw)
    # The full guided proof can repair contacts. The partial diagnostic measures the
    # exact emitted geometry regardless of whether the draft has 42 or 43 routes.
    score = import_module('r33-wide-score')
    digest, report, report_file = score.proof(file, raw, False)
    omitted, unbound = report['omitted'], report['emitted_but_unbound']
    missing = omitted.keys() | unbound.keys()
    if (report['kind'] != 'native-partial-diagnostic-only' or report['source_sha256'] != digest
            or report['approval_payload_sha256'] != PAYLOAD or report['scheduled'] != len(scheduled)
            or report['emitted'] != len(draft['routes']) or omitted.keys() != scheduled - draft['routes'].keys()
            or not unbound.keys() <= draft['routes'].keys() or report['bound'] != len(scheduled - missing)):
        raise RuntimeError(f'{file}: exact replay does not bind the draft and frozen schedule')
    return dict(draft=file.name, draft_sha256=digest, report=report_file.relative_to(stage).as_posix(),
                report_sha256=sha256(report_file.read_bytes()).hexdigest(), encoded=report['emitted'],
                bound=report['bound'], native_pairs=report['pair_count'], missing=sorted(missing),
                independent_witnesses=len(report['other_witnesses']), proof_seconds=report['seconds'],
                stats=draft['stats'], provenance=draft['provenance'])


def publish(stage: Path, target: Path, payload: bytes, evidence: dict) -> Path | None:
    (stage / 'placement.json').write_bytes(payload)
    write_json(stage / 'admission.json', evidence)
    # The .json inputs, exact replays and provenance become visible together.
    try:
        stage.rename(target)
    except OSError as error:
        if error.errno not in (errno.EEXIST, errno.ENOTEMPTY) or not target.is_dir():
            raise
        return None
    return target / 'placement.json'


def assess(plan: Plan, data: m.FrozenInputs, config: m.SearchConfig, identity: m.RunIdentity,
           hashes: dict, index: int, log: TextIO, imported: Path | None) -> str:
    from heron_layout import _engine, codec, model as m, search
    from judge import judge

    recipe = search.start_recipe(identity, config, index)
    seed = str(recipe.seed)
    emit(log, 'started', index=index, seed=seed, moves=MOVES, wire_moves=WIRE_MOVES,
         negotiated_reroute_budget=REROUTES, imported=imported.relative_to(ROOT).as_posix() if imported else None)
    judged = {}

    def judge_placement(placement: m.Placement) -> tuple[list, float]:
        digest = sha256(codec.encode_placement(placement)).hexdigest()
        if digest not in judged:
            run = m.RunInfo(identity, config.scenario_id, plan.seed, m.StartProvenance(recipe, digest),
                            0., 'placement-only', hashes['search_config_sha256'])
            began = monotonic()
            judged[digest] = judge(data.inputs, run, placement), seconds(began)
        return judged[digest]

    def accept_placement(placement: m.Placement) -> bool:
        findings, duration = judge_placement(placement)
        if findings:
            emit(log, 'candidate_judge_rejected', index=index, seconds=duration, findings=findings)
        return not findings

    existing = source = exact = None
    if imported is not None:
        try:
            existing, original, source = read_authority(imported)
        except (OSError, ValueError, KeyError, TypeError, m.SchemaError) as error:
            emit(log, 'import_rejected', index=index, error=str(error))
            return 'import_rejected'
        emit(log, 'import_bound', index=index, source=source, orientation=existing.up_side)
        if (plan.directory / 'admitted' / source['sha256']).is_dir():
            return 'duplicate'
        exact = exact_checks(data.inputs, existing, judge_placement, index, log)
        if isinstance(exact, str):
            return exact

    began = monotonic()
    try:
        generation = _engine._generate(data, recipe, MOVES, WIRE_MOVES,
                                       existing=existing, accept_placement=accept_placement)
    except m.StartConstructionError as error:
        emit(log, 'generation_incomplete', index=index, seconds=seconds(began), error=str(error))
        return 'incomplete'
    generation_s = seconds(began)
    placement = generation.placement
    payload = codec.encode_placement(placement)
    digest = sha256(payload).hexdigest()
    if imported is not None and payload != original:
        raise m.ApprovalError('worker result does not bind the imported canonical authority')
    generation_metrics = dict(fixed=generation.fixed, guide_admission=generation.admission,
                              corridors=generation.corridors, fan_hints=generation.fan_hints,
                              hv_hint=generation.hv_hint, strong=generation.strong,
                              joint=generation.joint._asdict() if generation.joint is not None else None,
                              proposals=generation.proposals, changes=generation.changes, maps=generation.maps)
    emit(log, 'generated', index=index, seconds=generation_s, placement_sha256=digest,
         orientation=placement.up_side, **generation_metrics)
    target = plan.directory / 'admitted' / digest
    if target.is_dir():
        return 'duplicate'
    if generation.admission is None:
        return 'guide_rejected'
    cold, negotiated, strong = generation.cold_draft, generation.negotiated_draft, generation.strong
    if cold is None or negotiated is None:
        return 'drafts_missing'
    if strong is None:
        return 'strong_witnesses_missing'
    fuse, wg = strong.get('fuse'), strong.get('wg')
    if (not isinstance(fuse, dict) or fuse.get('kind') not in ('direct', 'splice') or fuse.get('wire') != FUSE_WIRE
            or not isinstance(wg, dict) or type(wg.get('index')) is not int
            or not isinstance(wg.get('wires'), list) or sorted(wg['wires']) != list(WG_WIRES)
            or strong.get('departure_disk') is not True):
        return 'strong_witnesses_invalid'

    if exact is None:
        exact = exact_checks(data.inputs, placement, judge_placement, index, log)
        if isinstance(exact, str):
            return exact
    native, timings = exact
    began = monotonic()
    wg_clear = selected_wg_clear(native, native.scene, wg['index'])
    emit(log, 'wg_checked', index=index, placement_sha256=digest, seconds=seconds(began),
         selected_variant=wg['index'], passed=wg_clear)
    if not wg_clear:
        return 'native_wg_rejected'

    scheduled = set(data.inputs.schedule.conductors)
    template = hashes['templates'][placement.up_side]
    stages = (('cold', cold, 0), ('negotiated', negotiated, REROUTES))
    for name, draft, budget in stages:
        if error := draft_error(draft, payload, scheduled, seed, template, budget):
            emit(log, 'draft_rejected', index=index, stage=name, error=error)
            return 'draft_rejected'
    if negotiated['stats']['reroutes'] == 0 and (cold['issues'] or cold['stats']['pairs']):
        emit(log, 'draft_rejected', index=index, stage='negotiated', error='no reroute was attempted on a deficient bank')
        return 'draft_rejected'

    stage = plan.directory / 'pending' / str(index)
    stage.mkdir()
    try:
        proofs = {}
        for name, draft, _ in stages:
            try:
                proofs[name] = native_replay(stage, name, draft, scheduled)
            except (RuntimeError, subprocess.TimeoutExpired) as error:
                emit(log, 'proof_error', index=index, stage=name, error=str(error))
                return 'proof_error'
            emit(log, 'native_replay', index=index, stage=name, **proofs[name])
        proof = proofs['cold']
        if proof['bound'] < MIN_BOUND or proof['independent_witnesses']:
            return 'cold_native_rejected'
        if STRONG_WIRES.intersection(proof['missing']):
            return 'cold_native_strong_unbound'
        evidence = dict(index=index, seed=seed, campaign_seed=str(plan.seed), placement_sha256=digest,
                        orientation=placement.up_side, generator=recipe.generator, generator_version=recipe.version,
                        parameters=dict(recipe.parameters), hashes=hashes, generation=generation_metrics,
                        imported=source, guide_wg_gate_pass=True, guide_fuse_gate_pass=True, screen_pass=True,
                        native_preflight_pass=True, judge_pass=True, native_wg_selected_clear=True,
                        native_replays=proofs, timings=dict(generation=generation_s, **timings))
        path = publish(stage, target, payload, evidence)
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    if path is None:
        return 'duplicate'
    emit(log, 'admitted', index=index, seed=seed, placement_sha256=digest,
         path=path.relative_to(plan.directory).as_posix())
    print(f'ADMITTED {path} {index} {seed}', flush=True)
    return 'admitted'


def lane(plan: Plan, number: int) -> None:
    from heron_layout import _engine

    began = monotonic()
    # Trusted data from the already joined setup process in this fresh run directory.
    with plan.prepared.open('rb') as stream:
        data, config, identity, hashes = pickle.load(stream)
    packed, _ = load_problem(hashes['templates'])
    _engine.prime(data, packed)
    try:
        with (plan.directory / f'lane-{number}.jsonl').open('x', encoding='utf-8', newline='\n') as log:
            emit(log, 'lane_ready', lane=number, seconds=seconds(began), hashes=hashes)
            imported = ((INDEX_LIMIT - 1 - ordinal, plan.imports[ordinal])
                        for ordinal in range(number, len(plan.imports), plan.lanes))
            fresh = ((index, None) for index in range(plan.first + number, plan.end, plan.lanes))
            for index, source in chain(imported, fresh):
                if plan.expired():
                    break
                began = monotonic()
                outcome = assess(plan, data, config, identity, hashes, index, log, source)
                emit(log, 'completed', index=index, outcome=outcome, seconds=seconds(began))
    finally:
        _engine.close()


def child(target, plan: Plan, *args: int) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if os.name != 'nt':
        os.setsid()
    os.chdir(ROOT)
    target(plan, *args)


def stop(processes: list[mp.Process]) -> None:
    active = [p for p in processes if p.exitcode is None]
    if os.name == 'nt' and active:
        # A synchronous Node search can outlive the worker unless we stop the entire tree.
        command = ['taskkill', '/F', '/T']
        for process in active:
            command.extend(('/PID', str(process.pid)))
        subprocess.run(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    elif active:
        for process in active:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                # A child not yet in its process group cannot have started Node.
                pass
    for process in active:
        if process.exitcode is None:
            process.kill()
    for process in processes:
        process.join()


def supervise(plan: Plan, context, target, jobs: list[tuple[int, ...]]) -> bool:
    processes = []
    pending = {}
    try:
        for args in jobs:
            if plan.expired():
                return False
            process = context.Process(target=child, args=(target, plan, *args), name=f'r33-{target.__name__}-{args}')
            process.start()
            processes.append(process)
            pending[process.sentinel] = process
        while pending:
            remaining = plan.deadline - monotonic()
            if remaining <= 0 or not (ready := wait(pending, timeout=remaining)):
                return False
            for handle in ready:
                process = pending.pop(handle)
                process.join()
                if process.exitcode:
                    raise RuntimeError(f'{process.name} exited with status {process.exitcode}')
        return True
    finally:
        stop(processes)


def summarize(plan: Plan, reason: str) -> None:
    events: Counter[str] = Counter()
    passes: Counter[str] = Counter()
    outcomes: Counter[str] = Counter()
    orientations: Counter[str] = Counter()
    cold_bound: Counter[int] = Counter()
    negotiated_pairs: Counter[int] = Counter()
    distinct = set()
    for path in sorted(plan.directory.glob('lane-*.jsonl')):
        with path.open('rb') as stream:
            for line in stream:
                if not line.endswith(b'\n'):
                    break  # Forced cutoff may truncate the last unflushed progress event.
                row = json.loads(line)
                event = row['event']
                events[event] += 1
                if event == 'generated':
                    distinct.add(row['placement_sha256'])
                    orientations[row['orientation']] += 1
                    passes['guide'] += row['guide_admission'] is not None
                elif 'passed' in row:
                    passes[event] += row['passed']
                elif event == 'completed':
                    outcomes[row['outcome']] += 1
                elif event == 'native_replay':
                    if row['stage'] == 'cold':
                        cold_bound[row['bound']] += 1
                    else:
                        negotiated_pairs[row['native_pairs']] += 1
    # Atomic publication is the source of truth, even if cutoff beat the corresponding log event.
    admitted = sorted(path.parent.name for path in (plan.directory / 'admitted').glob('*/placement.json'))
    summary = dict(reason=reason, seconds=seconds(plan.began), events=events, passes=passes, outcomes=outcomes,
                   interrupted=events['started'] - events['completed'], distinct_placements=len(distinct),
                   generated_by_orientation=orientations, admitted=len(admitted), admitted_sha256=admitted,
                   cold_native_bound=cold_bound, negotiated_native_pairs=negotiated_pairs)
    summary_path = plan.directory / 'summary.json'
    write_json(summary_path, summary)
    print(f'CAMPAIGN_END {summary_path} {json_line(summary)}', flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True, help='new directory inside joint scratch')
    parser.add_argument('--seconds', type=float, default=MAX_SECONDS, help='wall cap (default and maximum 2100)')
    parser.add_argument('--lanes', type=int, choices=range(1, MAX_LANES + 1), default=MAX_LANES)
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED)
    parser.add_argument('--start-index', type=int, default=0)
    parser.add_argument('--max-starts', type=int, help='number of fresh starts (0 for import only)')
    parser.add_argument('--import-dir', type=Path, help='prior admitted/ directory, with <sha256>/placement.json entries')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= MAX_SECONDS:
        parser.error(f'--seconds must be positive and at most {MAX_SECONDS}')
    if not 0 <= args.seed < 1 << 64:
        parser.error('--seed must be an unsigned 64-bit integer')
    imports = ()
    if args.import_dir is not None:
        import_dir = (ROOT / args.import_dir).resolve()
        if ROOT not in import_dir.parents or not import_dir.is_dir():
            parser.error('--import-dir must be an existing directory inside joint scratch')
        imports = tuple(sorted(import_dir.glob('*/placement.json')))
        if any(not path.resolve().is_relative_to(import_dir) for path in imports):
            parser.error('--import-dir contains a placement outside the authority directory')
    # Import indices are reserved at the top of the safe range, independent of the fresh start range.
    maximum_end = INDEX_LIMIT - len(imports)
    end = maximum_end if args.max_starts is None else args.start_index + args.max_starts
    if not 0 <= args.start_index <= end <= maximum_end or not imports and args.start_index == end:
        parser.error('provide import jobs or a nonempty fresh range with JavaScript-safe indices')
    directory = (ROOT / args.run_dir).resolve()
    if ROOT not in directory.parents:
        parser.error('--run-dir must be a new directory inside joint scratch')
    try:
        directory.mkdir(parents=True)
    except FileExistsError:
        parser.error(f'--run-dir already exists: {directory}')
    for sub in ('admitted', 'pending'):
        (directory / sub).mkdir()
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
        os.environ[key] = '1'
    began = monotonic()
    plan = Plan(directory, began, began + args.seconds, min(args.lanes, end - args.start_index + len(imports)),
                args.seed, args.start_index, end, imports)
    print(f'CAMPAIGN_START {directory} ' + json_line(dict(seconds=args.seconds, lanes=plan.lanes,
          seed=str(plan.seed), first_index=plan.first, end_index=plan.end, imports=len(imports),
          moves=MOVES, wire_moves=WIRE_MOVES, negotiated_reroute_budget=REROUTES)), flush=True)
    context = mp.get_context('spawn')
    reason = 'error'
    try:
        complete = supervise(plan, context, prepare, [()]) and supervise(
            plan, context, lane, [(number,) for number in range(plan.lanes)])
        reason = 'start_limit' if complete and not plan.expired() else 'deadline'
    except KeyboardInterrupt:
        reason = 'interrupted'
        raise
    finally:
        plan.prepared.unlink(missing_ok=True)
        shutil.rmtree(directory / 'pending')
        summarize(plan, reason)


if __name__ == '__main__':
    main()
