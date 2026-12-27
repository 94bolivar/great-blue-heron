"""The sole bridge from frozen placement facts to the packaged Node solver."""
from __future__ import annotations

import atexit
from dataclasses import dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess

from base64 import b64encode
from collections import defaultdict
from collections.abc import Iterable
from dataclasses import replace
from itertools import product
from math import dist, hypot, isfinite
from typing import NamedTuple

import numpy as np

from . import geometry as g
from .geometry import bounds, point, transform
from ._route_clearance import AXES, cross, dot, local, scale, shifted, sub, unit
from ._route_fanout import choices as fanout_choices
from ._route_loops import Lane, loop_pieces, loop_variants
from ._route_plan import _need, _placed, _port, _wire_size, direct_lead_admitted
from ._route_search import EPS, Port
from ._route_unfused import choices as battery_choices, pair_ids

from . import codec, model as m, router, scene, starts
from ._search_screen import _rail_wire_permissions, _screen

_ENGINE = Path(__file__).resolve().with_name('engine')
_ENTRY = _ENGINE / 'worker.mjs'
_NODE_VERSION = re.compile(r'v([0-9]+)\.[0-9]+\.[0-9]+\Z')
_NODE_REQUIRED = 'guided-maps requires Node.js 20 or later; install Node.js and put node on PATH'


@dataclass(frozen=True, slots=True)
class Template:
    orientation: m.ID
    sha256: str
    payload: bytes


@dataclass(frozen=True, slots=True)
class Problem:
    sha256: str
    templates: tuple[Template, ...]


_cached: tuple[tuple[str, ...], Problem] | None = None
_worker: _Node | None = None


def _node() -> Path:
    found = shutil.which('node')
    if found is not None:
        return Path(found).resolve()
    if os.name == 'nt':
        path = Path(os.environ.get('ProgramFiles', 'C:/Program Files')) / 'nodejs' / 'node.exe'
        if path.is_file():
            return path.resolve()
    raise m.ApprovalError(_NODE_REQUIRED)


class _Node:
    def __init__(self) -> None:
        node = str(_node())
        self.loaded: set[str] = set()
        env = {k:v for k,v in os.environ.items() if not k.upper().startswith('NODE_')}
        for flag in ('--permission','--experimental-permission'):
            command = [node,flag,f'--allow-fs-read={_ENGINE}',str(_ENTRY)]
            try:
                self.process = subprocess.Popen(command,executable=node,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                                stderr=subprocess.PIPE,env=env)
            except OSError as error:
                raise m.ApprovalError(_NODE_REQUIRED) from error
            line=self.process.stdout.readline()
            if not line:
                diagnostic=self.process.stderr.read(4096).decode('utf-8',errors='replace')
                self.close()
                if flag=='--permission' and 'bad option: --permission' in diagnostic:
                    continue
                if 'bad option' in diagnostic or not diagnostic:
                    raise m.ApprovalError(_NODE_REQUIRED)
                raise m.ApprovalError(f'guided-maps Node worker failed to load: {diagnostic.strip()}')
            try:
                hello=self._message(line)
            except m.ApprovalError:
                self.close()
                raise
            version = hello.get('node_version', '')
            match = _NODE_VERSION.fullmatch(version) if isinstance(version,str) else None
            if hello.get('type')!='ready' or hello.get('protocol')!=1 or match is None or int(match[1])<20:
                self.close()
                raise m.ApprovalError(_NODE_REQUIRED)
            self.version=version
            break

    def close(self) -> None:
        process = self.process
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        process.stdout.close()
        process.stderr.close()

    def send(self, *chunks: bytes) -> None:
        try:
            for chunk in chunks:
                self.process.stdin.write(chunk)
            self.process.stdin.write(b'\n')
            self.process.stdin.flush()
        except BrokenPipeError as error:
            raise m.ApprovalError('guided-maps Node worker closed its input') from error

    def read(self) -> dict:
        line = self.process.stdout.readline()
        if not line:
            raise m.ApprovalError('guided-maps Node worker exited before returning a result')
        return self._message(line)

    @staticmethod
    def _message(line: bytes) -> dict:
        try:
            response = json.loads(line)
        except ValueError as error:
            raise m.ApprovalError('guided-maps Node worker returned invalid JSON') from error
        if not isinstance(response, dict):
            raise m.ApprovalError('guided-maps Node worker returned an invalid message')
        if response.get('type') == 'error':
            raise m.ApprovalError(f"guided-maps Node worker: {response.get('message', 'unknown error')}")
        return response

    def load(self, template: Template) -> None:
        if template.sha256 in self.loaded:
            return
        self.send(b'{"type":"problem","sha256":"',template.sha256.encode('ascii'),
                  b'","problem":',template.payload,b'}')
        loaded = self.read()
        if loaded != {'type': 'loaded', 'sha256': template.sha256}:
            raise m.ApprovalError('guided-maps Node worker loaded a different placement problem')
        self.loaded.add(template.sha256)


def close() -> None:
    global _worker
    if _worker is not None:
        _worker.close()
        _worker = None


atexit.register(close)


def _session() -> _Node:
    global _worker
    if _worker is None:
        _worker = _Node()
    return _worker


def _data_identity(frozen: m.FrozenInputs) -> tuple[str, ...]:
    return frozen.inputs.catalogue_sha256, frozen.inputs.schedule_sha256, frozen.inputs.rules_sha256, frozen.approval_sha256


def prime(frozen: m.FrozenInputs, packed: Problem) -> None:
    global _cached
    _cached=_data_identity(frozen),packed


def problem(frozen: m.FrozenInputs) -> Problem:
    global _cached
    identity=_data_identity(frozen)
    if _cached is None or _cached[0] != identity:
        templates = _compile_problem(frozen.inputs)
        manifest = codec.canonical_bytes(tuple((t.orientation, t.sha256) for t in templates))
        _cached = identity, Problem(sha256(manifest).hexdigest(), templates)
    return _cached[1]


def pins(frozen: m.FrozenInputs) -> dict[str, str]:
    version = _session().version
    return {'node_version': version, 'problem_sha256': problem(frozen).sha256}


def _placement(value) -> m.Placement:
    try:
        return codec.decode(m.Placement,codec.canonical_bytes(value))
    except m.SchemaError as error:
        raise m.ApprovalError('guided-maps Node worker returned an invalid Placement') from error


def _union_rules(world: m.Scene) -> tuple[tuple[str, ...], ...]:
    solver = router._Router(world,m.RouteConfig(0,0,0,(5.,),1),0)
    rail=_rail_wire_permissions(world)
    learned=[]
    for cid,p in solver.plans.items():
        solver.permissions[cid].update(rail.get(cid,()))
        landings=(p.spec.a_landing_id,p.spec.b_landing_id)
        if p.reverse:
            landings=landings[::-1]
        for i,stub in enumerate(solver._stubs(p)):
            far=(p.b,p.a)[i]
            hit=solver._bend_trap(solver._end_plan(p,i),stub,far.point_mm)
            if hit is not None and hit.others:
                learned.append((landings[i],*sorted((hit.blocker,*hit.others))))
        if (hit:=solver._inboard_bend_trap(p)) is not None and hit.others:
            learned.append(('@'+cid,*sorted((hit.blocker,*hit.others))))
    return tuple(sorted(set(learned)))


def _verdict(inputs: m.Inputs, placement: m.Placement) -> tuple[bool, tuple[tuple[str, ...], ...]]:
    screened = _screen(inputs,placement,rank=False,collect=True)
    if screened.rejected:
        if any(i.code=='screen_first_bend' and len(i.subject_ids)>2 for i in screened.issues):
            return False, _union_rules(scene.build_scene(inputs,placement,{}))
        return False, ()
    world = scene.build_scene(inputs,placement,{})
    failures = router._preflight_failures(world)
    if failures:
        return False, _union_rules(world) if any(len(f.blocker_ids)>1 for f in failures) else ()
    return True, ()


class _Generation(NamedTuple):
    placement: m.Placement
    fixed: int
    admission: int | None


def generate(frozen: m.FrozenInputs, recipe: m.StartRecipe, moves: int, wire_moves: int) -> m.Placement:
    return _generate(frozen,recipe,moves,wire_moves).placement


def _generate(frozen: m.FrozenInputs, recipe: m.StartRecipe, moves: int, wire_moves: int) -> _Generation:
    exported=problem(frozen)
    if recipe.parameters['problem_sha256']!=exported.sha256:
        raise m.ApprovalError('guided-maps problem digest differs from the recorded recipe')
    worker=_session()
    if recipe.parameters['node_version']!=worker.version:
        raise m.ApprovalError(f"guided-maps recipe requires Node.js {recipe.parameters['node_version']}; found {worker.version}")
    template=exported.templates[starts._Random(recipe.seed).integer(len(exported.templates))]
    worker.load(template)
    worker.send(codec.canonical_bytes({'type':'generate','id':recipe.index,'sha256':template.sha256,
                                      'seed':str(recipe.seed),'moves':moves,'wireMoves':wire_moves}))
    try:
        while True:
            message=worker.read()
            if message.get('id')!=recipe.index:
                raise m.ApprovalError('guided-maps Node worker returned a result for a different recipe')
            if message.get('type')=='result' and message.get('placement') is None:
                raise m.StartConstructionError('guided-maps exhausted its budget without a complete placement')
            placement=_placement(message.get('placement'))
            if placement.up_side!=template.orientation:
                raise m.ApprovalError('guided-maps Node worker returned the wrong worn orientation')
            if message.get('type')=='result':
                fixed,admission=message.get('fixed'),message.get('admission')
                if type(fixed) is not int or fixed<0 or admission is not None and (type(admission) is not int or not 0<=admission<=moves):
                    raise m.ApprovalError('guided-maps Node worker returned invalid generation counts')
                return _Generation(placement,fixed,admission)
            if message.get('type')!='candidate':
                raise m.ApprovalError('guided-maps Node worker returned an unexpected generation message')
            admitted,learn=_verdict(frozen.inputs,placement)
            worker.send(codec.canonical_bytes({'type':'verdict','id':recipe.index,'proposal':message['proposal'],
                                              'admitted':admitted,'learn':learn}))
    except (m.SchemaError,m.ApprovalError,KeyboardInterrupt):
        close()
        raise


ZERO = (0., 0., 0.)
GRID = 2.54
TOL = 1e-6
_FINE_GRID = .1
_SKELETON_ROLES=frozenset({'enclosure','gland_bat','mount_rail','main_fuse_holder','main_fuse',
                          'conv_24v','fan','gnd_bar','hv_bar','control_board','nano','branch_fuse_block',
                          'lvd','gland_mast','gland_leg','conv_5v','factory_inline_protection'})


class _GuideRandom(starts._Random):
    def integers(self, stop: int) -> int:
        return self.integer(int(stop))

    def random(self, count: int | None = None) -> float | np.ndarray:
        if count is None:
            return self.fraction()
        return (self._bits.random_raw(count) >> np.uint64(11)) / (1 << 53)

    def uniform(self, lo: float | np.ndarray, hi: float | np.ndarray, count: int | None = None) -> float | np.ndarray:
        if count is None and isinstance(lo, np.ndarray):
            count = len(lo)
        return lo+(hi-lo)*self.random(count)


class MountOption(NamedTuple):
    mount: m.ID
    turn: int
    low: np.ndarray
    high: np.ndarray


class StudChoice(NamedTuple):
    mount: m.ID
    turn: int
    pickup: tuple[m.Selection, m.ExitOption]
    carried: tuple[m.Selection, m.ExitOption]


def trans(frame: m.Frame) -> tuple[np.ndarray, np.ndarray]:
    return np.array(frame.origin_mm), np.array(frame.basis).T


@dataclass(frozen=True, slots=True)
class Option:
    selection: m.Selection
    point: m.Vec3
    axis: m.Vec3
    relief: float
    radius: float
    bend: float
    occupied: tuple[m.ID, ...]
    pre: float
    stock: float
    factory_cap: float
    lead_profile: m.ID | None
    direct_profiles: frozenset[m.ID]
    allowed_profiles: frozenset[m.ID]


@dataclass(frozen=True, slots=True)
class Item:
    key: m.ID
    owner: m.ID
    kind: str
    states: tuple[m.ID, ...]
    # Nominal solid AABB in owner's frame, radius and axis for an actual axial cylinder.
    low: m.Vec3
    high: m.Vec3
    tol: m.Vec3
    axis: int
    radius: float
    conditional: bool = False


class Passage(NamedTuple):
    owner: m.ID
    centre: m.Vec3
    axis: m.Vec3
    before: float
    after: float
    shell: tuple[m.ID, ...]
    lanes: frozenset[m.ID]
    waypoint: m.ID | None = None

    def line(self) -> m.Straight:
        return m.Straight(starts._shift(self.centre,self.axis,-self.before),starts._shift(self.centre,self.axis,self.after))


class Plan(NamedTuple):
    radius: float
    bend: float
    passages: tuple[Passage, ...]


class Zones(NamedTuple):
    locknuts: dict[m.ID,m.ID]


class Prepared(NamedTuple):
    plans: dict[m.ID,Plan]
    permissions: dict[m.ID,set[m.ID]]
    zones: Zones
    rail_permissions: dict[m.ID,set[m.ID]]


def prepare(world: m.Scene, construction: starts._Construction) -> Prepared:
    inputs=world.inputs
    c=construction
    rules,schedule=inputs.rules,inputs.schedule
    surplus=rules.limits['straight_surplus_mm'].value
    minimum_bend=rules.limits['bend_od_multiple'].value
    if surplus is None or minimum_bend is None:
        raise m.StartConstructionError('mandatory routing dimensions are unresolved')
    poses=world.placement.poses
    parents={id:pose.mount_id.partition(':')[0] for id,pose in poses.items()
             if pose.mount_id.partition(':')[0] in schedule.instances}
    assemblies=defaultdict(set)
    for id,group in c.mated.items():
        assemblies[group].add(id)
    bundle_wires,clamped=defaultdict(set),defaultdict(set)
    sleeved=defaultdict(list)
    for b in rules.bundles.values():
        if b.sleeve_od_mm is not None:
            sleeved[b.mount_instance_id].append(frozenset(b.member_ids.value or ()))
    relief_members={}
    for b in rules.bundles.values():
        members=frozenset(b.member_ids.value or ())
        if b.sleeve_od_mm is None and members and sum(members<=owner for owner in sleeved[b.mount_instance_id])==1:
            for key in b.local_lane_volume_ids:
                relief_members.setdefault(f'{b.mount_instance_id}:{key}',set()).update(members)
    for b in rules.bundles.values():
        members=b.member_ids.value or ()
        bundle_wires[b.mount_instance_id].update(members)
        if b.clamp_distance_mm is not None:
            clamped[b.mount_instance_id].update(members)
    locknuts={}
    reserve_guest=defaultdict(set)
    ends={cid:{schedule.landings[k].instance_id for k in (e.a_landing_id,e.b_landing_id)}
          for cid,e in schedule.conductors.items()}
    for key,service in sorted(world.services.items()):
        owner=key.partition(':')[0]
        fitting=rules.penetrations.get(owner)
        role=schedule.instances[owner].role
        if (fitting is not None and service.kind=='tool' and service.target_id==f'{owner}:{fitting.cutout_id}'
                and (role.startswith('gland_') or role=='usb_passthrough')):
            locknuts.update((v,owner) for v in service.reserve_ids)
            continue
        if service.kind not in (*starts._ACCESS,'nano_unplug'):
            continue
        carrier=owner
        while carrier in parents and carrier not in rules.penetrations:
            carrier=parents[carrier]
        family=set(assemblies.get(c.mated.get(owner),()))
        for child,parent in parents.items():
            if parent==owner:
                family.update(assemblies.get(c.mated.get(child),()))
        if service.kind in ('usb_access','nano_unplug'):
            visitors={cid for cid,own in ends.items() if owner in own}
        elif service.kind=='restraint' and owner in clamped:
            visitors=clamped[owner]
        else:
            visitors=bundle_wires[carrier] | {cid for cid,own in ends.items() if own & family}
        for v in service.reserve_ids:
            reserve_guest[v].update(visitors)
    plans,permissions,rail_permissions={},{},{}
    loop_entries=defaultdict(list)
    for loop in rules.loops.values():
        space=world.solids.get(f'{loop.gland_id}:{loop.reserve_id}')
        frame=world.frames.get(loop.gland_id)
        if space is not None and frame is not None:
            inward=frame.basis[2]
            entry=g._extent(space,inward)[0]
            for cid in loop.members.value or ():
                loop_entries[cid].append((loop.gland_id,inward,entry))
    for cid,wire in sorted(schedule.conductors.items()):
        profile=inputs.wire_profiles.get(wire.profile_id.value)
        if profile is None or None in (profile.od_mm.value,profile.od_tolerance_mm.value):
            raise m.StartConstructionError(f'{cid}: unresolved wire outside diameter')
        diameter=profile.od_mm.value+profile.od_tolerance_mm.value
        bend=max(minimum_bend,(profile.bend_multiplier.value or 0.) if profile.bend_multiplier else 0.)
        passages=[]
        for id in wire.via.value or ():
            way=rules.waypoints[id]
            frame=world.frames.get(way.mount_instance_id)
            if (frame is None or None in (way.local_station_mm.value,way.local_axis.value,
                                           way.straight_before_mm.value,way.straight_after_mm.value)):
                continue
            owner=way.mount_instance_id
            wall=c.walls.get(poses[owner].mount_id) if owner in poses else None
            shell=tuple(f'{c.case}:{v}' for v in wall.shell_volume_ids.value or ()) if wall is not None and way.portal_id is not None else ()
            bundle=rules.bundles.get(way.bundle_id)
            lanes=() if bundle is None else bundle.local_lane_volume_ids
            passage=Passage(owner,g.transform(frame,way.local_station_mm.value),starts._axis(frame,way.local_axis.value),
                            way.straight_before_mm.value+surplus,way.straight_after_mm.value+surplus,shell,
                            frozenset(f'{owner}:{key}' for key in lanes),id)
            passages.append(passage)
            for gland,inward,entry in loop_entries.get(cid,()):
                if gland!=owner or way.portal_id is None or abs(starts._dot(passage.axis,inward))<1.-1.e-7:
                    continue
                line=passage.line()
                inside=max((line.a_mm,line.b_mm),key=lambda p: starts._dot(p,inward))
                missing=entry-starts._dot(inside,inward)
                if missing>1.e-7:
                    # This is guide pressure, not additional required relief length in the routed schedule.
                    passages.append(Passage(owner,inside,inward,0.,missing,(),passage.lanes))
        plans[cid]=Plan(diameter/2,diameter*bend,tuple(passages))
        keys={key for key,ids in reserve_guest.items() if cid in ids and key not in locknuts}
        keys.update(key for key,members in relief_members.items() if cid in members)
        keys.update(f'{loop.gland_id}:{loop.reserve_id}' for loop in rules.loops.values() if cid in (loop.members.value or ()))
        keys.update(h.reserve_id for id,h in inputs.enclosure.hand_offs.items() if id in ends[cid])
        for key,rail in c.rail_tools.items():
            if any(id in poses and id!=rail and rail in starts._mount_ancestors(poses,poses[id].mount_id) for id in ends[cid]):
                rail_permissions.setdefault(cid,set()).add(key)
        permissions[cid]=keys
    return Prepared(plans,permissions,Zones(locknuts),rail_permissions)


FRAME = m.Frame(ZERO,((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)))


class ServicePair(NamedTuple):
    space: m.PlacedVolume
    obstacle: m.PlacedVolume
    weight: float
    bearing_wall: m.ID | None = None


def _known(motion):
    return motion is not None and (motion.travel_mm if motion.kind=='translate' else motion.sweep_rad) is not None


def _pose(v, operations):
    original = v.key
    for name,keys,frame in operations:
        if original in keys:
            v = replace(g._move(v,frame),key=f'{v.key}:during:{name}',kind='service-shadow')
    return v


def _motions(world, key, lid):
    service = world.services[key]
    done,order = set(),[]
    def visit(name):
        prev = world.services.get(name)
        if name not in done and prev is not None:
            done.add(name)
            for earlier in prev.order_after:
                visit(earlier)
            order.append(name)
    for name in service.order_after:
        visit(name)
    frames,detached = [],set()
    if service.state=='lid_open' and _known(lid):
        frames.append(('lid-open',frozenset(lid.moving_volume_keys),g._motion_frame(lid,1.)))
    for name in order:
        previous = world.services[name]
        motion = world.motions.get(previous.motion_id)
        if not _known(motion):
            continue
        need = None if previous.min_travel_mm is None else previous.min_travel_mm.value
        if previous.kind=='cover_remove' and motion.kind=='translate' and (
                previous.min_travel_mm is None or need is not None and motion.travel_mm>=need):
            detached.update(motion.moving_volume_keys)
        else:
            frames.append((name,frozenset(motion.moving_volume_keys),g._motion_frame(motion,1.)))
    return frames,detached


def _sweep(v, motion, key):
    if motion.kind=='translate':
        b = g._swept_box(v,motion)
        yield m.PlacedVolume(f'{v.key}:sweep:{key}',v.owner,'service-shadow',FRAME,b,ZERO,v.states,()),1.
    else:
        for i in range(1,9):
            p = g._move(v,g._motion_frame(motion,i/8))
            yield replace(p,key=f'{v.key}:sweep:{key}:{i}',kind='service-shadow'),.25


def service_pairs(world, construction, solids, options):
    c = construction
    hard = {*starts._HARD,'external_keepout'}
    obstacles = tuple(v for v in solids.values() if v.kind in hard)
    case = c.case
    lid = world.motions.get(f'{case}:{world.inputs.enclosure.lid_motion.id}')
    ancestors = {id:frozenset(starts._mount_ancestors(world.placement.poses,p.mount_id)) for id,p in world.placement.poses.items()}
    seats = {id:f'{owner or case}:{mount.seat_id}' for id,p in world.placement.poses.items()
             for owner,mount in (c.mounts[p.mount_id],)}
    shell = {f'{case}:{k}':w.mount_id for w in c.walls.values() for k in w.shell_volume_ids.value or ()}
    mobile = {id for id, opts in options.items() if len({c.mounts[o.mount][1].seat_id for o in opts})>1}
    for key,service in world.services.items():
        frames,detached = _motions(world,key,lid)
        motion = world.motions.get(service.motion_id)
        moving = set(motion.moving_volume_keys if motion is not None else ())
        available = tuple(v for v in obstacles if service.state in v.states and v.key not in detached and v.key not in moving)
        for reserve in service.reserve_ids:
            v = world.solids.get(reserve)
            if v is None:
                continue
            space = _pose(v,frames)
            admitted = set(c.guests.get(v.key,())) | set(c.occupants.get(v.key,()))
            for obstacle in available:
                if obstacle.kind!='external_keepout' and (obstacle.owner==v.owner or obstacle.owner in admitted):
                    continue
                if c.rail_tools.get(v.key) in ancestors.get(obstacle.owner,()):
                    continue
                bearing=shell.get(obstacle.key) if service.clear_to=='exterior' and v.owner in world.inputs.rules.penetrations else None
                if obstacle.key==seats.get(v.owner) and v.owner not in mobile:
                    normal = world.frames[v.owner].basis[2]
                    if service.clear_to=='datum' or g._extent(v,normal)[0]>=g._extent(obstacle,normal)[1]-1.e-7:
                        continue
                yield ServicePair(space,_pose(obstacle,frames),1.,bearing)
        if not _known(motion):
            continue
        for name,keys,frame in frames:
            if moving and moving <= keys:
                motion = replace(motion,origin_mm=g.transform(frame,motion.origin_mm),axis=g._rotate(frame,motion.axis))
        access_assembly = {id for reserve in service.reserve_ids for id in c.guests.get(reserve,())}
        for item_key in sorted(moving-detached):
            raw = world.solids.get(item_key)
            if raw is None:
                continue
            item = _pose(raw,frames)
            candidates = []
            for obstacle in available:
                # The fitted toggle uses its own cutout; the uncut panel proxy cannot model that stroke.
                bearing=shell.get(obstacle.key) if service.kind=='switch_reach' else None
                posed = _pose(obstacle,frames)
                same = c.mated.get(obstacle.owner) is not None and c.mated.get(obstacle.owner)==c.mated.get(item.owner)
                if service.kind in starts._ACCESS and obstacle.kind!='external_keepout' and (same or obstacle.owner in access_assembly):
                    continue
                if (obstacle.kind!='external_keepout' and (same or obstacle.owner==item.owner or obstacle.key==seats.get(item.owner))
                        and g._aabb_gap(g.bounds(item),g.bounds(posed))<=1.e-7
                        and g.volume_gap(item,posed,inflated=False).hi<=1.e-7):
                    continue
                candidates.append((posed,bearing))
            for volume,weight in _sweep(item,motion,key):
                for obstacle,bearing in candidates:
                    yield ServicePair(volume,obstacle,weight,bearing)
    # Lid motion is also required even where no particular part names it as a service predecessor.
    if _known(lid):
        for key in lid.moving_volume_keys:
            v = world.solids.get(key)
            if v is None:
                continue
            for proxy,weight in _sweep(v,lid,'lid'):
                for obstacle in obstacles:
                    if obstacle.key not in lid.moving_volume_keys and (v.owner!=case or obstacle.owner!=case):
                        yield ServicePair(proxy,obstacle,weight)
    for id,handoff in world.inputs.enclosure.hand_offs.items():
        reserve = world.solids.get(handoff.reserve_id)
        if reserve is not None:
            for obstacle in obstacles:
                if obstacle.owner not in (reserve.owner,id) and set(reserve.states).intersection(obstacle.states):
                    yield ServicePair(reserve,obstacle,1.,shell.get(obstacle.key))


class _PackingTemplate:
    def __init__(self, inputs: m.Inputs, seed: int, *, up_side: m.ID) -> None:
        self.i = inputs
        self.turn = np.array(starts._TURNS).transpose(0, 2, 1)
        self.hard = frozenset((*starts._BODY, 'lug', 'fastener', 'mount_seat'))
        self.rng = _GuideRandom(seed)
        c = starts._Construction(inputs, starts._Random(seed), 1, 5, up_side=up_side)
        self.con = c
        self.up = c.up
        self.case = c.case
        self.stud = c.stud
        self.stud_actor = c.stud[1].instance_id if c.stud else None
        self.stud_choices = tuple(StudChoice(*choice) for choice in c._stud_candidates(avoid_power=False)) if self.stud else ()
        self.current_stud = StudChoice(*c._current_stud()) if self.stud else None
        self.branches = dict(c.branches)
        self.opts: dict[m.ID, tuple[MountOption, ...]] = {}
        self.handoff = {k: owner for k, ho in sorted(inputs.enclosure.hand_offs.items())
                        if (owner := c.reserves.get(ho.reserve_id)) in c.dynamic}
        self.measured_handoff = {id: np.asarray(inputs.enclosure.hand_offs[id].position_mm.value) for id in self.handoff
                                 if inputs.enclosure.hand_offs[id].position_mm.value is not None}
        self.parts = tuple(sorted(c.parts))
        self.closed = c.closed
        self.fan, self.wg, self.fan_range = self.fan_group()
        self.fan_uv = None if self.fan_range is None else self.fan_range.mean(axis=0)
        self.poses=self.random_poses()
        holder = self.poses.get(inputs.rules.protection.main_holder_instance_id)
        support = None if holder is None else self.parent(holder.mount_id)
        self.rail = support if c.roles.get(support)=='mount_rail' and self.on_plate(support) else None
        self.fixed_bearing = {k: trans(f) for k, (_, d) in c.mounts.items() if (f := starts._frame(d.frame)) is not None}
        self.prepare_battery_group()
        from ._route_board import choices as board_choices

        self.board_choices=board_choices(self.i)
        self.board=next((id for id in self.poses if c.roles[id]=='control_board'),None)
        selected={k:x[0] for k,x in c.assignments.items()}
        if self.battery_actor is None:
            self.prefer_facing_battery_wall()
        else:
            selected.update(self.battery_choices[self.battery_index].assignments)
        if self.board_choices:
            board_seed=self.board_choices[self.rng.integers(len(self.board_choices))]
            self.poses.update((id,p) for id,p in board_seed.poses if id!=self.board)
            selected.update(board_seed.assignments)
        placement=m.Placement(self.up,self.poses,selected,self.branches)
        try:
            base = scene.build_scene(self.i,placement,{})
        except m.SchemaError as error:
            raise m.ApprovalError(f'cannot compile the guided problem: {error}') from error
        try:
            self.route_facts=prepare(base,c)
        except m.StartConstructionError as error:
            raise m.ApprovalError(f'cannot compile the guided problem: {error}') from error
        if any(c.limits[key] is None for key in ('body_nominal_gap_mm','body_inflated_gap_mm','floor_wall_margin_mm',
                                               'wire_gap_mm','unfused_battery_plus_mm','inner_wall_datum_allowance_mm')):
            raise m.ApprovalError('cannot compile the guided problem: a clearance or length limit is unresolved')
        self.handoff = {id: owner for id, owner in self.handoff.items() if id in base.frames}
        self.base_frames = {k: trans(v) for k, v in base.frames.items()}
        if set(self.poses)-self.base_frames.keys():
            raise m.ApprovalError('cannot compile the guided problem: a posed part has an unresolved world frame')
        self.wall_basis = {w.mount_id:np.asarray(w.inner_surface.basis.value).T for w in inputs.enclosure.walls.values()
                           if w.inner_surface.basis.value is not None}
        self.mount_offset = {}
        for id,p in self.poses.items():
            parent = self.parent(p.mount_id)
            origin,basis = self.fixed_bearing[p.mount_id]
            actual = self.base_frames[id][0]
            if parent is not None:
                base_origin,base_basis = self.base_frames[parent]
                actual = base_basis.T @ (actual-base_origin)
            offset = basis.T @ (actual-origin)-np.array((p.u_mm,p.v_mm,0.))
            if np.any(np.abs(offset)>TOL):
                self.mount_offset[id] = offset
        self.handoff_offset = {}
        for k,parent in self.handoff.items():
            if k not in self.measured_handoff:
                p=self.poses[parent]
                origin,basis=self.fixed_bearing[p.mount_id]
                self.handoff_offset[k]=basis.T @ (self.base_frames[k][0]-origin)-np.array((p.u_mm,p.v_mm,0.))
        self.wires = tuple(sorted(self.i.schedule.conductors))
        self.landing_ids = tuple(k for cid in self.wires for k in self.ends(cid))
        self.widx = {k: n for n, k in enumerate(self.landing_ids)}
        self.lands = self.i.schedule.landings
        self.wire_specs = [self.i.schedule.conductors[cid] for cid in self.wires]
        self.walls = {f'{c.case}:{key}': w.mount_id for w in c.walls.values() for key in w.shell_volume_ids.value or ()}
        self.choice = {}
        alternatives=starts._lead_alternatives(inputs)
        land_options=dict(starts._clear_terminals(inputs,None,c.landing_profiles,alternatives=alternatives))
        self.assignment = dict(selected)
        for k in self.landing_ids:
            id = self.lands[k].instance_id
            spec = self.i.schedule.conductors[c.landing_wires[k]]
            contact = ()
            dt = self.i.schedule.dt_assemblies.get(id)
            if dt:
                attached = dt.contacts_by_cavity[self.assignment[k].terminal_id].value
                contact = tuple(f'{attached}:{v.id}' for v in c.parts[attached].volumes if v.kind in ('body', 'lug'))
            self.choice[k] = {}
            for s, o in land_options[k]:
                allowed=o.allowed_profiles.value
                extra=frozenset(p for p in alternatives.get(k,()) if allowed is None or p in allowed)
                profiles=tuple(p for p in (spec.profile_id.value,*sorted(extra)) if allowed is None or p in allowed)
                size=starts._exit_size(inputs,profiles,c.parts[id],s)
                p = o.wire_exit_mm.value
                if None in (size,p,o.outward_axis.value,o.required_straight_mm.value,o.pre_exit_path_mm.value,o.on_stock_mm.value):
                    continue
                if id in self.i.rules.penetrations and p[2] < 0. and self.i.rules.penetrations[id].bearing_face.value == 'outer':
                    p = (*p[:2], p[2] - c.walls[self.poses[id].mount_id].exterior_scenario_mm.value)
                lead=c.parts[id].lead_specs.get(s.terminal_id)
                stock_cap=None if lead is None else lead.available_mm.value
                self.choice[k][s] = Option(s,p,o.outward_axis.value,o.required_straight_mm.value+c.limits['straight_surplus_mm'],
                                           *size,tuple(f'{id}:{v}' for v in o.occupied_volume_ids)+contact,o.pre_exit_path_mm.value,
                                           o.on_stock_mm.value,np.inf if stock_cap is None else stock_cap,
                                           None if lead is None else lead.profile_id.value,extra,frozenset(allowed or ()))
            if selected[k] not in self.choice[k]:
                raise m.ApprovalError(f'{k}: selected terminal geometry is unresolved for the guide')
        stock=tuple(j for j in range(len(self.wires))
                    if any(np.isfinite(o.factory_cap) for k in self.landing_ids[2*j:2*j+2]
                           for o in self.choice[k].values()))
        self.factory_j=np.asarray([j for j in stock if self.wire_specs[j].splice_part_ids.value==()],dtype=np.intp)
        self.splice_stock_j=np.asarray([j for j in stock if self.wire_specs[j].splice_part_ids.value],dtype=np.intp)
        self.terminal_nodes = {(id, t.id): t.electrical_node for id, p in c.parts.items() for t in p.terminals}
        self.branch_land = {b: next(k for k in self.landing_ids if (self.lands[k].instance_id,self.lands[k].node_id)==(v.fuse_instance_id,v.load_node_id))
                            for b, v in self.i.schedule.branches.items()}
        self.branch_for_land = {v: k for k, v in self.branch_land.items()}
        self.conditional = {f'{id}:{v}' for id, p in c.parts.items() for t in p.terminals for o in t.options for v in o.occupied_volume_ids}
        solids = dict(base.solids)
        for id, part in c.parts.items():
            for v in part.volumes:
                key = f'{id}:{v.id}'
                if key in self.conditional and key not in solids and id in base.frames:
                    for vol in starts._placed(id, (v,), base.frames[id], part.tolerance_mm.value):
                        solids[key] = vol
        self.items = []
        self.box_exact = []
        services = tuple(service_pairs(base,c,solids,self.opts))
        for key, v in sorted(solids.items()):
            if v.kind not in (*self.hard,'reserve','external_keepout','bundle_lane'):
                continue
            self.items.append(self.item(v))
            self.box_exact.append(isinstance(v.solid,m.Box) and starts._cardinal(v.frame))
        self.sweep_owners: dict[int,m.ID]={}
        counts={}
        for choice in self.battery_choices:
            by_wire=defaultdict(int)
            for cid,_ in choice.swept:
                by_wire[cid]+=1
            for cid,n in by_wire.items():
                counts[cid]=max(counts.get(cid,0),n)
        self.battery_sweeps=self.add_sweeps(self.battery_actor,counts)
        self.exterior_sweeps,self.exterior_placements=self.add_exterior_sweeps()
        self.add_board_sweeps()
        self.nsource = len(self.items)
        physical_keys = {v.key for v in self.items}
        proxies = {v.key:v for pair in services for v in (pair.space,pair.obstacle) if v.key not in physical_keys}
        for _,v in sorted(proxies.items()):
            self.items.append(self.item(v))
            self.box_exact.append(False)
        self.nsolid = len(self.items)
        self.box_exact=np.asarray(self.box_exact,dtype=bool)
        self.passage_rows = defaultdict(list)
        self.passage_records = []
        self.wire_at = [cid for cid in self.wires for _ in range(2)]
        for cid in self.wires:
            plan = self.route_facts.plans[cid]
            for lane in plan.passages:
                origin,basis = self.base_frames[lane.owner]
                line = lane.line()
                a = basis.T @ (np.asarray(line.a_mm)-origin)
                b = basis.T @ (np.asarray(line.b_mm)-origin)
                j = len(self.wire_at)
                self.wire_at.append(cid)
                self.passage_rows[lane.owner].append((j,a,b,plan.radius))
                self.passage_records.append((j,cid,lane))
        self.nstub = len(self.wire_at)
        self.rowids = {v.key: j for j, v in enumerate(self.items)}
        shadow_keys = [(j,v.key.split(':during:',1)[0].split(':sweep:',1)[0])
                       for j,v in enumerate(self.items[self.nsource:],self.nsource)]
        self.shadow_active = tuple((j,self.rowids[key]) for j,key in shadow_keys if key in self.conditional and key in self.rowids)
        self.rows = defaultdict(list)
        for j, item in enumerate(self.items):
            self.rows[item.owner].append(j)
        for j, k in enumerate(self.landing_ids):
            self.rows[self.lands[k].instance_id].append(self.nsolid+j)
        for j,_,lane in self.passage_records:
            self.rows[lane.owner].append(self.nsolid+j)
        self.rows = {id: np.array(self.rows[id], dtype=np.intp) for id in self.parts}
        self.lane_directions = defaultdict(dict)
        for v in solids.values():
            if v.kind=='bundle_lane':
                self.lane_directions[v.owner][self.rowids[v.key]]=np.asarray(v.frame.basis[2]) @ self.base_frames[v.owner][1]
        self.bend=np.asarray([self.route_facts.plans[cid].bend for cid in self.wire_at])
        self.children = defaultdict(list)
        for id, options in self.opts.items():
            for parent in dict.fromkeys(self.parent(o.mount) for o in options):
                if parent is not None:
                    self.children[parent].append(id)
        for k, parent in self.handoff.items():
            self.children[parent].append(k)
        if self.fan is not None:
            self.children[self.wg].append(self.fan)
        actors = [k for k,options in sorted(self.opts.items()) if k not in self.battery_members
                  and (len(options)>1 or any(np.any(o.low<o.high) for o in options))]
        actors.extend(id for id in (self.fan,self.stud_actor) if id is not None)
        if len(self.battery_choices)>1:
            actors.append(self.battery_actor)
        self.actors = tuple(dict.fromkeys(actors))
        self.index = {id: j for j, id in enumerate(self.actors)}
        self.depend = {k:self.descendants(k) for k in self.parts}
        self.battery_depend=frozenset(child for owner in self.battery_members for child in self.depend[owner])
        if self.battery_actor is not None:
            self.depend[self.battery_actor]=tuple(sorted(self.battery_depend))
        self.fixed_landings=self.battery_landings
        self.hard_slop = .003
        self.build_terms(base, services)

    def prepare_battery_group(self) -> None:
        self.battery_actor=None
        self.battery_index=0
        self.battery_choices=()
        self.battery_members=frozenset()
        self.battery_landings=frozenset()
        self.battery_wires=frozenset()
        if self.rail is None or pair_ids(self.i)[0] is None:
            return
        group=tuple(c for c in battery_choices(self.i) if c.up_side==self.up
                    and all(p.mount_id in self.con.choices.get(id,()) for id,p in c.poses))
        if not group:
            raise m.StartConstructionError('no certified battery group on this worn face')
        self.battery_index=self.rng.integers(len(group))
        self.battery_choices=group
        chosen=group[self.battery_index]
        self.battery_members=frozenset(id for id,_ in chosen.poses)
        self.battery_actor=next(id for id,_ in chosen.poses if self.con.roles[id]=='gland_bat')
        self.battery_landings=frozenset(id for id,_ in chosen.assignments)
        self.battery_wires=frozenset(r.conductor_id for r in chosen.routes)
        self.poses.update(chosen.poses)


    def add_sweeps(self, owner: m.ID, counts: dict[m.ID,int], *, exact: bool=True) -> dict[m.ID,tuple[int,...]]:
        result={}
        states=tuple(self.i.rules.assembly_states.value or ())
        for cid,count in sorted(counts.items()):
            rows=tuple(range(len(self.items),len(self.items)+count))
            result[cid]=rows
            for i,row in enumerate(rows):
                self.sweep_owners[row]=cid
                self.items.append(Item(f'{owner}:{cid}-sweep-{i}',owner,'route_sweep',
                                       states,ZERO,ZERO,ZERO,-1,0.,False))
                self.box_exact.append(exact)
        return result

    def add_exterior_sweeps(self):
        self.exterior_wires={}
        if not self.i.rules.loops:
            return {},{}
        from ._route_fanout import guide_choices
        variants=guide_choices(self.i)
        for (owner,_,_),options in sorted(variants.items()):
            if options:
                self.exterior_wires[owner]=frozenset(cid for cid,_ in options[0])
        representatives={owner:min(members) for owner,members in self.exterior_wires.items()}
        rows={owner:np.asarray(self.add_sweeps(owner,{cid:4},exact=False)[cid],dtype=np.intp)
              for owner,cid in sorted(representatives.items())}
        alternatives={}
        for key,options in sorted(variants.items()):
            if not options:
                continue
            # Hulls of spatially coherent pieces reserve the whole bundle without scoring every arc fragment.
            low=np.asarray([box.lo_mm for _,box in options[0]])
            high=np.asarray([box.hi_mm for _,box in options[0]])
            centers=(low+high)*.5
            groups=[np.arange(len(low))]
            while len(groups)<4:
                best=max(range(len(groups)),key=lambda k:len(groups[k]))
                group=groups.pop(best)
                if len(group)<2:
                    groups.insert(best,group)
                    break
                axis=int(np.argmax(np.ptp(centers[group],axis=0)))
                ordered=group[np.argsort(centers[group,axis],kind='stable')]
                groups.extend(np.split(ordered,(len(ordered)//2,)))
            alternatives[key]=(rows[key[0]][:len(groups)],
                               np.asarray([low[g].min(axis=0) for g in groups]),
                               np.asarray([high[g].max(axis=0) for g in groups]))
        return rows,alternatives

    def skeleton(self) -> frozenset[m.ID]:
        chosen={id for id in self.parts if self.con.roles[id] in _SKELETON_ROLES}
        for id in tuple(sorted(chosen)):
            if self.con.roles[id] in ('gland_mast','gland_leg','hv_bar'):
                chosen.update(self.depend[id])
        chosen.update(self.battery_depend)
        if self.board is not None:
            chosen.update(self.depend[self.board])
        for id in tuple(sorted(chosen)):
            root=self.poses.get(id)
            while root is not None and (parent:=self.parent(root.mount_id)) is not None:
                chosen.add(parent)
                root=self.poses.get(parent)
        return frozenset(chosen)

    def parent(self, mount: m.ID) -> m.ID | None:
        return self.con.mounts[mount][0]

    def on_plate(self, id: m.ID) -> bool:
        return self.con.mounts[self.poses[id].mount_id][1].kind == 'plate'

    def fan_group(self) -> tuple[m.ID | None, m.ID | None, np.ndarray | None]:
        """Couple a fan to its inlet when they share a plate and the inlet can carry it."""
        c = self.con
        if c.cooling is None:
            return None, None, None
        host, fan, inlet_id, _, _ = c.cooling
        if host not in c.choices or fan not in c.choices or not set(c.choices[host]).issubset(c.choices[fan]):
            return None, None, None
        definition = next((v for v in c.parts[host].volumes if f'{host}:{v.id}'==inlet_id),None)
        if definition is None:
            return None, None, None
        inlet = starts._solid(definition.solid)
        bodies = tuple(starts._solid(v.solid) for v in c.parts[fan].volumes if v.kind=='body')
        if not isinstance(inlet,m.Box) or not bodies or not all(isinstance(v,m.Box) for v in bodies):
            return None, None, None
        low = np.asarray(inlet.lo_mm[:2])-np.min([b.lo_mm[:2] for b in bodies],axis=0)
        high = np.asarray(inlet.hi_mm[:2])-np.max([b.hi_mm[:2] for b in bodies],axis=0)
        tolerance = (definition.inflate_mm or c.parts[host].tolerance_mm).value
        if tolerance is None:
            return None,None,None
        # A lead leaving a nominal inlet face needs room for both the tube and the inlet tolerance.
        for lid, (selection, option) in sorted(c.assignments.items()):
            if self.i.schedule.landings[lid].instance_id!=fan or lid not in c.landing_profiles:
                continue
            outward = option.outward_axis.value
            point = option.wire_exit_mm.value
            radius = starts._exit_radius(self.i,c.landing_profiles[lid],c.parts[fan],selection)
            if outward is None or point is None or radius is None:
                continue
            if sum(v!=0. for v in outward)!=1:
                continue
            axis = next(n for n,v in enumerate(outward) if v!=0.)
            if axis==2:
                continue
            if outward[axis]>0.:
                low[axis] = max(low[axis],inlet.hi_mm[axis]+tolerance[axis]+radius-point[axis]+TOL)
            else:
                high[axis] = min(high[axis],inlet.lo_mm[axis]-tolerance[axis]-radius-point[axis]-.0001)
        if np.any(low>high):
            return None,None,None
        return fan, host, np.stack((low,high))

    def ends(self, id):
        c = self.i.schedule.conductors[id]
        return c.a_landing_id, c.b_landing_id

    def slot(self, k, s):
        return self.lands[k].instance_id, s.terminal_id, s.slot

    def random_poses(self) -> dict[m.ID, m.Pose]:
        c = self.con
        p = {}
        thermal_reserves=set(self.i.rules.thermal.required_reserve_ids.value or ())
        wall_shells = []
        for axis,sign,at in c.planes:
            if sign>0:
                at = max((shape.grown_hi[axis] for shape in c.wall_shells if abs(shape.hi[axis]-at)<TOL),default=at)
            else:
                at = min((shape.grown_lo[axis] for shape in c.wall_shells if abs(shape.lo[axis]-at)<TOL),default=at)
            wall_shells.append((axis,sign,at))
        for id in c.dynamic:
            opts = []
            for mount in c.choices[id]:
                parent, d = c.mounts[mount]
                shape = d.support_outline.value
                if not shape or starts._frame(d.frame) is None:
                    continue
                lo, hi = c._window(id, mount, shape)
                if id in c.anchored:
                    lo = hi = (0., 0.)
                turns = (c.bound_turns[id],) if id in c.bound_turns else d.allowed_turns.value
                for turn in sorted(turns or ()):
                    lo0,hi0 = np.asarray(lo,dtype=float),np.asarray(hi,dtype=float)
                    if parent is None and not c._turn_ok(id, c._at(id, mount, turn)):
                        continue
                    if d.kind == 'plate':
                        shapes=c._shapes(id,c._at(id,mount,turn))
                        margin=c.limits['floor_wall_margin_mm'] or 0.
                        envelopes=tuple((s,margin if s.kind=='body' else 0.) for s in shapes
                                        if self.closed in s.states and (s.kind=='body' or s.key in thermal_reserves))
                        if envelopes:
                            for axis,sign,at in wall_shells:
                                if sign>0:
                                    lo0[axis]=max(lo0[axis],at+max(gap-s.grown_lo[axis] for s,gap in envelopes))
                                else:
                                    hi0[axis]=min(hi0[axis],at-max(gap+s.grown_hi[axis] for s,gap in envelopes))
                    if d.kind == 'board':
                        self.clip_board_support(id,parent,d,turn,lo0,hi0)
                        lo0 = np.ceil((lo0-TOL)/GRID)*GRID
                        hi0 = np.floor((hi0+TOL)/GRID)*GRID
                    if np.all(lo0<=hi0):
                        opts.append(MountOption(mount, turn, lo0, hi0))
            if not opts:
                raise m.StartConstructionError(f'{id}: no bounded guided mount domain')
            self.opts[id] = tuple(opts)
        if self.fan is not None:
            host_options = []
            for option in self.opts[self.wg]:
                window = self.fan_host_window(*option)
                if window is not None and np.all(window[0]<=window[1]):
                    host_options.append(option)
            if not host_options:
                raise m.StartConstructionError(f'{self.wg}: no mount can keep the fan on its support')
            self.opts[self.wg] = tuple(host_options)
        for id in c.dynamic:
            p[id]=self.draw_pose(id)
        self.fan_follow(p)
        return p

    def clip_board_support(self, id, parent, mount, turn, lo, hi) -> None:
        """A board-grid shift is useful only if the child's nominal body stays on its seat."""
        c=self.con
        seat=next((v for v in c.definitions[parent] if v.id==mount.seat_id),None)
        if seat is None:
            return
        board_frame=m.Frame(ZERO,starts._TURNS[0])
        support=next(iter(starts._placed(parent,(seat,),board_frame,ZERO)),None)
        if support is None:
            return
        locator=starts._frame(mount.frame)
        frame=g.compose(locator,m.Frame(ZERO,starts._TURNS[turn]))
        bodies=tuple(v for v in starts._placed(id,c.definitions[id],frame,ZERO) if v.kind in starts._BODY)
        if not bodies:
            return
        for k,axis in enumerate(locator.basis[:2]):
            seat_lo,seat_hi=g._extent(support,axis)
            edges=tuple(g._extent(v,axis) for v in bodies)
            lo[k]=max(lo[k],seat_lo-min(a for a,_ in edges))
            hi[k]=min(hi[k],seat_hi-max(b for _,b in edges))

    def fan_host_window(self, mount: m.ID, turn: int, lo: np.ndarray, hi: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
        fan = next((o for o in self.opts[self.fan] if o[:2]==(mount,turn)),None)
        if fan is None:
            return None
        offset = self.turn[turn,:2,:2] @ self.fan_uv
        return np.maximum(lo,fan.low-offset),np.minimum(hi,fan.high-offset)

    def draw_pose(self, id: m.ID, option: MountOption | None = None, uv: Iterable[float] | None = None) -> m.Pose:
        mount, turn, lo, hi = option if option is not None else self.opts[id][self.rng.integers(len(self.opts[id]))]
        if id==self.wg:
            lo,hi = self.fan_host_window(mount,turn,lo,hi)
        definition = self.con.mounts[mount][1]
        grid = GRID if definition.kind=='board' else _FINE_GRID
        coords = self.rng.uniform(lo,hi) if uv is None else np.asarray(uv)
        u,v = (float(x) for x in np.clip(np.rint(coords/grid)*grid, lo, hi))
        outline = definition.support_outline.value
        if not starts._inside((u,v),outline):
            choices = [p for p in outline if all(a <= x <= b for x,a,b in zip(p,lo,hi))]
            if choices:
                u,v = min(choices,key=lambda p:(p[0]-u)**2+(p[1]-v)**2)
            else:
                raise m.StartConstructionError(f'{id}: the guided grid does not meet the mount support locus')
        return m.Pose(mount,u,v,turn)

    def fan_follow(self, poses: dict[m.ID, m.Pose]) -> None:
        if self.fan is not None:
            p = poses[self.wg]
            dx,dy = self.turn[p.turn,:2,:2] @ self.fan_uv
            poses[self.fan] = m.Pose(p.mount_id,float(p.u_mm+dx),float(p.v_mm+dy),p.turn)

    def item(self, v):
        org, basis = self.base_frames[v.owner]
        loc = np.array(v.frame.basis).T
        q = basis.T @ loc
        origin = basis.T @ (np.array(v.frame.origin_mm)-org)
        frame = m.Frame(tuple(map(float, origin)), tuple(tuple(map(float, b)) for b in q.T))
        shape = m.PlacedVolume(v.key,v.owner,v.kind,frame,v.solid,ZERO,v.states,())
        b = g.bounds(shape)
        axis, radius = -1, 0.
        if isinstance(v.solid,m.Cylinder):
            direction = q @ (np.array(v.solid.b_mm)-v.solid.a_mm)
            if np.count_nonzero(direction) == 1:
                axis, radius = int(np.argmax(np.abs(direction))), v.solid.radius_mm
        return Item(v.key,v.owner,v.kind,v.states,b.lo_mm,b.hi_mm,tuple(np.abs(q) @ v.inflate_mm),axis,radius,v.key in self.conditional)

    def descendants(self, id: m.ID) -> tuple[m.ID, ...]:
        pending, seen = [id], {id}
        for parent in pending:
            for child in self.children.get(parent, ()):
                if child not in seen:
                    seen.add(child)
                    pending.append(child)
        return tuple(pending)

    def affected(self, id):
        if id in self.battery_members:
            return self.index.get(self.battery_actor,-1)
        if id in self.index:
            return self.index[id]
        if id in self.handoff:
            return self.affected(self.handoff[id])
        pose = self.poses.get(id)
        parent = None if pose is None else self.parent(pose.mount_id)
        return -1 if parent is None else self.affected(parent)

    def build_terms(self, base: m.Scene, services: tuple) -> None:
        c, i = self.con, self.i
        owners = [v.owner for v in self.items]
        wires = [self.lands[k].instance_id for k in self.landing_ids]+[lane.owner for _,_,lane in self.passage_records]
        self.rowowner = owners+wires
        patch = {frozenset((p.a_key,p.b_key)) for p in base.contact_patches}
        by_mount = {k: f'{parent or c.case}:{v.seat_id}' for k,(parent,v) in c.mounts.items()}
        mount_ids = {id: {o.mount for o in opts} for id,opts in self.opts.items()}
        if self.stud:
            mount_ids[self.stud_actor].update(x.mount for x in self.stud_choices)
        mounts_by_seat = {}
        for owner, ids in mount_ids.items():
            seats = defaultdict(list)
            for mount in sorted(ids):
                seats[by_mount[mount]].append(mount)
            for seat, mounts in seats.items():
                mounts_by_seat[owner, seat] = () if len(mounts)==len(ids) else tuple(mounts)
        named = {v for service in base.services.values() for v in service.reserve_ids}
        hand = {ho.reserve_id for ho in i.enclosure.hand_offs.values()}
        reserve = {v.key for v in self.items[:self.nsource] if v.kind=='reserve' and v.key not in hand and
                   (v.key not in named or (v.owner in c.loops and v.key.endswith(':'+c.loops[v.owner])))}
        loops = {f'{loop.gland_id}:{loop.reserve_id}':tuple(loop.members.value or ())
                 for loop in i.rules.loops.values()}
        self.loop_reserves=frozenset(loops)
        permissions = self.route_facts.permissions
        wall_controls=defaultdict(lambda:defaultdict(list))
        fittings=i.rules.penetrations

        def control(kind,index,owner,mount):
            if mount is not None and owner in self.poses:
                wall_controls[owner][kind].append((index,mount))

        def seat_mate(owner, key):
            mounts = mounts_by_seat.get((owner, key))
            if mounts is None:
                return False
            for mount in mounts:
                control(0,len(ss),owner,mount)
            return not mounts

        ss = []
        for b,y in enumerate(self.items[:self.nsource]):
            for a, x in enumerate(self.items[:b]):
                bearing=(y.owner,self.walls[x.key]) if x.key in self.walls and y.owner in fittings else (
                         (x.owner,self.walls[y.key]) if y.key in self.walls and x.owner in fittings else None)
                if (x.owner==y.owner or not set(x.states).intersection(y.states)
                        or bearing is None and frozenset((x.key,y.key)) in patch):
                    continue
                if c.mated.get(x.owner) is not None and c.mated[x.owner] == c.mated.get(y.owner):
                    continue
                if a in self.sweep_owners or b in self.sweep_owners:
                    sweep,remote=(a,b) if a in self.sweep_owners else (b,a)
                    actor=self.items[sweep].owner
                    group=self.exterior_wires.get(actor,(self.sweep_owners[sweep],))
                    other=self.items[remote]
                    if (other.owner not in self.depend[actor]
                            and not (other.owner==self.case and other.kind in self.hard)
                            and other.kind in (*self.hard,'reserve','bundle_lane','external_keepout','route_sweep')
                            and any(other.key not in permissions[wire] and
                                    other.key not in self.route_facts.rail_permissions.get(wire,()) for wire in group)):
                        clearance=(_FINE_GRID if other.key in loops else
                                   c.limits['wire_gap_mm'] if other.kind=='route_sweep' else 0.)
                        ss.append((a,b,-1000.,clearance,1.,False))
                    continue
                if x.kind in self.hard and y.kind in self.hard:
                    # The owner and the physical seat must match the selected mount.
                    # An adhesive wall clip has a seat, but grants no shell passage.
                    mates = ((y.owner,x.key),(x.owner,y.key))
                    if any(mounts_by_seat.get(mate)==() for mate in mates):
                        continue
                    for mate in mates:
                        seat_mate(*mate)
                    if bearing is not None:
                        control(0,len(ss),*bearing)
                    kind = {x.kind,y.kind}
                    mere = bool(kind & {'lug','fastener'}) or kind == {'mount_seat'} or any(k.owner==self.case and k.kind=='mount_seat' for k in (x,y))
                    margin = (x.key in self.walls and y.owner in c.plate_instances and y.kind in starts._BODY or
                              y.key in self.walls and x.owner in c.plate_instances and x.kind in starts._BODY)
                    want0 = 0. if mere else c.limits['body_nominal_gap_mm']
                    want1 = c.limits['floor_wall_margin_mm'] if margin else (-1000. if mere else c.limits['body_inflated_gap_mm'])
                    strict_contact = mere and kind!={'mount_seat'}
                    slack0 = self.hard_slop if strict_contact else 0.
                    ss.append((a,b,want0+slack0,want1,1.,False))
                elif x.kind=='reserve' and y.kind in self.hard or y.kind=='reserve' and x.kind in self.hard:
                    ri, oj, ri_idx, oj_idx = (x,y,a,b) if x.kind=='reserve' else (y,x,b,a)
                    if oj.owner in c.occupants.get(ri.key,()) or oj.owner in c.guests.get(ri.key,()):
                        continue
                    if ri.key in c.rail_tools and ri.owner in starts._mount_ancestors(self.poses, self.poses[oj.owner].mount_id if oj.owner in self.poses else ''):
                        continue
                    if ri.key in hand or ri.key in named and ri.key not in reserve:
                        continue
                    if seat_mate(ri.owner,oj.key):
                        continue
                    hard = ri.key in reserve
                    if bearing is not None:
                        control(0,len(ss),*bearing)
                    ss.append((ri_idx,oj_idx,-1000.,_FINE_GRID if ri.key in loops else 0.,1. if hard else .075,not hard))
                elif (x.key in loops and y.kind in ('reserve','bundle_lane','external_keepout') or
                      y.key in loops and x.kind in ('reserve','bundle_lane','external_keepout')):
                    # A just-tangent tool column leaves no clearance for certifying the returning leg.
                    if any(any(other not in permissions[cid] for cid in loops.get(loop,()))
                           for loop,other in ((x.key,y.key),(y.key,x.key))):
                        ss.append((a,b,-1000.,_FINE_GRID,.5,False))
        for pair in services:
            control(0,len(ss),pair.space.owner,pair.bearing_wall)
            ss.append((self.rowids[pair.space.key],self.rowids[pair.obstacle.key],-1000.,0.,pair.weight,False))
        self.ss = np.asarray(ss,dtype=float).reshape(-1,6)
        self.ss_ab = self.ss[:,:2].astype(np.intp).T
        bunds = [set(v.member_ids.value or ()) for _,v in sorted(i.rules.bundles.items())]
        # All bend permission inputs depend on ownership and schedule, not placement coordinates.
        route = self.route_facts
        rail = route.rail_permissions
        st,be,weights,lane_scope = [],[],[],[]
        for index, lid in enumerate(self.landing_ids):
            id = wires[index]
            cid = self.wires[index//2]
            spec = i.schedule.conductors[cid]
            plan = route.plans[cid]
            ends = {self.lands[k].instance_id for k in self.ends(cid)}
            permits = set(route.permissions[cid]) | set(rail.get(cid,()))
            occupied = {v for o in self.choice[lid].values() for v in o.occupied}
            lanes = {key for passage in plan.passages for key in passage.lanes}
            paired=cid in self.battery_sweeps and (cid in self.battery_wires or id in self.battery_depend)
            for vj, v in enumerate(self.items[:self.nsource]):
                if (self.sweep_owners.get(vj)==cid or (paired and vj in self.sweep_owners and v.owner==self.battery_actor)
                        or (vj in self.sweep_owners and v.owner in self.exterior_sweeps
                            and (id in self.depend[v.owner] or cid in self.exterior_wires[v.owner]))):
                    continue
                mating = vj not in self.sweep_owners and (v.owner == id or v.key in occupied)
                screen_zone = v.kind in self.hard or v.key in c.lead_zones or v.key in c.nut_tools
                if v.key in permits or not screen_zone and v.kind not in ('reserve','external_keepout','bundle_lane','route_sweep'):
                    continue
                if self.closed not in v.states and not set(i.rules.assembly_states.value or ()).intersection(v.states):
                    continue
                if c.lead_zones.get(v.key) in ends or c.nut_tools.get(v.key)==id:
                    continue
                st.append((index,vj,mating))
                weights.append(2. if screen_zone else 1.)
                lane_scope.append(v.key in lanes)
        for j,cid,lane in self.passage_records:
            paired=cid in self.battery_sweeps and lane.owner==self.battery_actor
            for vj,v in enumerate(self.items[:self.nsource]):
                if ((paired and vj in self.sweep_owners and v.owner==self.battery_actor)
                        or (vj in self.sweep_owners and v.owner==lane.owner and v.owner in self.exterior_sweeps)):
                    continue
                if v.key in route.permissions[cid] or v.key in rail.get(cid,()) or v.kind=='reserve' and c.nut_tools.get(v.key)==lane.owner:
                    continue
                if v.kind=='reserve' and route.zones.locknuts.get(v.key)==lane.owner:
                    continue
                if v.kind in self.hard and v.owner==lane.owner:
                    continue
                if v.kind in self.hard or v.kind in ('reserve','bundle_lane','external_keepout','route_sweep'):
                    if lane.shell:
                        control(1,len(st),lane.owner,self.walls.get(v.key))
                    st.append((j,vj,False))
                    weights.append(1.)
                    lane_scope.append(v.key in lane.lanes)
        self.st = np.asarray(st,dtype=np.intp).reshape(-1,3)
        self.st_weight = np.array(weights)
        self.st_padding = np.asarray([.0001+(c.limits['wire_gap_mm'] if b in self.sweep_owners else 0.) for _,b,_ in st])
        self.st_lane = np.array(lane_scope,dtype=bool)
        self.be=np.asarray(be,dtype=np.intp).reshape(-1,2)
        self.be_ab=self.be.T
        pairs = [(a,b) for b in range(self.nstub) for a in range(b) if self.wire_at[a]!=self.wire_at[b]]
        shared = [any(self.wire_at[a] in bnd and self.wire_at[b] in bnd for bnd in bunds) for a,b in pairs]
        retained = [(pair,0. if grouped and pair[0]>=len(self.landing_ids) and wires[pair[0]]==wires[pair[1]]
                     else self.con.limits['wire_gap_mm']) for pair,grouped in zip(pairs,shared)]
        self.ww = np.asarray([pair for pair,_ in retained],dtype=np.intp).reshape(-1,2)
        self.ww_clearance = np.array([gap for _,gap in retained])
        self.ww_padding = np.zeros(len(retained))
        lid = {f'{self.case}:{v.id}' for v in i.enclosure.lid_free_cells}
        planes = tuple(starts._inner_planes(i.enclosure,max((g._extent(v,(0.,0.,1.))[1] for v in base.free_cells if v.key in lid),
                                                           default=None)))
        co = []
        bd = []
        for j, v in enumerate(self.items):
            if v.kind not in self.hard or v.owner not in self.poses:
                continue
            if v.kind!='mount_seat' and self.closed in v.states:
                root=v.owner
                while (parent:=self.parent(self.poses[root].mount_id)) in self.poses:
                    root=parent
                bearing=self.poses[root].mount_id
                candidate=frozenset(o.mount for o in self.opts.get(root,()) if o.mount in c.walls)
                for mid, _, normal, at in planes:
                    if mid in candidate:
                        control(4,len(co),root,mid)
                    elif mid==bearing:
                        continue
                    axis = int(np.argmax(np.abs(normal)))
                    co.append((j,axis,normal[axis],at))
            mount = self.poses[v.owner].mount_id
            d = c.mounts[mount][1]
            if d.kind=='board' and v.kind in starts._BODY and by_mount[mount] in self.rowids:
                bd.append((j,self.rowids[by_mount[mount]]))
        self.co = np.asarray(co,dtype=float).reshape(-1,4)
        self.co_i = self.co[:,0].astype(np.intp)
        self.bd = np.asarray(bd,dtype=np.intp).reshape(-1,2)
        self.wall_controls={id:tuple((k,np.asarray([j for j,_ in terms]),np.asarray([mount for _,mount in terms]))
                                     for k,terms in groups.items()) for id,groups in wall_controls.items()}
        self.conn = []
        for j,cid in enumerate(self.wires):
            spec = i.schedule.conductors[cid]
            via = tuple(i.rules.waypoints[k] for k in spec.via.value or ())
            self.conn.append((j,wires[2*j],wires[2*j+1],via))
        names=(None,*sorted(set(owners)|set(wires)|set(self.depend)))
        self.owner_code={name:k for k,name in enumerate(names)}
        solid=np.asarray([self.owner_code[name] for name in owners],dtype=np.intp)
        wire=np.asarray([self.owner_code[name] for name in wires],dtype=np.intp)
        self.term_owners = (
            (solid[self.ss_ab[0]],solid[self.ss_ab[1]]),
            (wire[self.st[:,0]],solid[self.st[:,1]]),
            (wire[self.ww[:,0]],wire[self.ww[:,1]]),
            (wire[self.be_ab[0]],solid[self.be_ab[1]]),
            (solid[self.co_i],np.zeros(len(self.co_i),dtype=np.intp)),
            (solid[self.bd[:,0]],solid[self.bd[:,1]]),
        )
        actor=np.asarray([self.affected(name) if name else -1 for name in names],dtype=np.intp)
        self.idxmap=[(actor[a],actor[b]) for a,b in self.term_owners]
        self.vias_by_owner = defaultdict(list)
        self.battery_j = None
        for j,a,b,vias in self.conn:
            for way in vias:
                if self.con.roles[a] not in starts._EXTERNAL or self.con.roles[b] not in starts._EXTERNAL:
                    self.vias_by_owner[way.mount_instance_id].append((j,way))
                    if (self.wire_specs[j].role.value=='battery_positive'
                            and c.roles[way.mount_instance_id]=='gland_bat'):
                        self.battery_j = j,2*j+int(self.con.roles[a] in starts._EXTERNAL),way.mount_instance_id

    def placement(self) -> m.Placement:
        return m.Placement(self.up,self.poses,self.assignment,self.branches)

    def prefer_facing_battery_wall(self) -> None:
        """Start on a wall that actually faces the measured exterior hand-off."""
        for _,c in sorted(self.i.schedule.conductors.items()):
            if c.role.value!='battery_positive':
                continue
            for landing in (c.a_landing_id,c.b_landing_id):
                owner=self.i.schedule.landings[landing].instance_id
                if owner not in self.measured_handoff:
                    continue
                gland=self.handoff[owner]
                if not any(self.i.rules.waypoints[w].mount_instance_id==gland for w in c.via.value or ()):
                    continue
                contacts=[]
                for opt in self.opts.get(gland,()):
                    if opt.mount not in self.fixed_bearing:
                        continue
                    origin,basis=self.fixed_bearing[opt.mount]
                    u,v,outside=basis.T @ (self.measured_handoff[owner]-origin)
                    if outside>=0.:
                        continue
                    uv=np.array((u,v))
                    distance=np.linalg.norm(uv-np.clip(uv,opt.low,opt.high))
                    contacts.append((distance,opt,uv))
                if contacts:
                    self.opts[gland]=tuple(opt for _,opt,_ in contacts)
                    _,opt,uv=min(contacts,key=lambda candidate:candidate[0])
                    self.poses[gland]=self.draw_pose(gland,opt,uv)

    def add_board_sweeps(self) -> None:
        self.board_rows={}
        if not self.board_choices:
            return
        counts={}
        for choice in self.board_choices:
            totals=defaultdict(int)
            for cid,_ in choice.swept:
                totals[cid]+=1
            for cid,n in totals.items():
                counts[cid]=max(counts.get(cid,0),n)
        self.board_rows=self.add_sweeps(self.board,counts,exact=False)
        self.exterior_wires[self.board]=frozenset(counts)
        self.exterior_sweeps[self.board]=np.asarray([j for rows in self.board_rows.values() for j in rows],dtype=np.intp)


def encoded(q,typ):
    return b64encode(np.asarray(q,dtype=typ).tobytes()).decode('ascii')


def trap_data(x,world,parts,mounts,codes):
    i=x.i; r=router._Router(world,m.RouteConfig(0,0,0,(5.,),1),0)
    allowed_rail=_rail_wire_permissions(world)
    kinds=[]
    for j,v in enumerate(x.items):
        if j>=x.nsource or j in x.sweep_owners:
            kinds.append(0)
        elif x.box_exact[j]:
            kinds.append(1)
        elif v.axis>=0:
            kinds.append(2)
        else:
            kinds.append(0)
    wall=[-1]*x.nsolid
    for key,name in x.walls.items():
        if key in x.rowids:wall[x.rowids[key]]=mounts[name]
    profiles=tuple(sorted(i.wire_profiles));code={k:j for j,k in enumerate(profiles)}
    options=[]
    geometry=[]
    for j,k in enumerate(x.landing_ids):
        owner=x.lands[k].instance_id;part=x.con.parts[owner]
        terms={t.id:t for t in part.terminals}
        data=[]
        for s in x.choice[k]:
            t=terms[s.terminal_id];o=next(q for q in t.options if q.id==s.exit_option_id and q.slot==s.slot)
            lead=part.lead_specs.get(s.terminal_id)
            data.append([code[lead.profile_id.value] if lead else -1,[code[p] for p in o.allowed_profiles.value or ()]])
        options.append(data)
    ports=[]
    rows=[]
    for j,cid in enumerate(x.wires):
        plan=r.plans[cid];spec=plan.spec
        a,b=2*j,2*j+1
        routes=[w for w in plan.passages if w.shell]
        owners=sorted({parts[w.owner] for w in plan.passages})
        bearings=sorted({parts[w.owner] for w in routes})
        permissions=r.permissions[cid]|allowed_rail.get(cid,set())
        lanes={v.key for w in plan.passages for u in r._passage_bundles(plan,w) for v in r.lanes[u]}
        # USB's own nut is exempt only when this terminal is the exiting end.
        for end,far in ((a,b),(b,a)):
            own=x.lands[x.landing_ids[end]].instance_id
            ids=[b for b,v in enumerate(x.items) if kinds[b] and v.key not in permissions and v.key not in lanes
                 and parts[v.owner] not in owners and not (v.kind=='reserve' and r.zones.locknuts.get(v.key)==own
                                                           and x.con.roles[own]=='usb_passthrough')]
            ports.append([end,far,j,-1,bearings,encoded(ids,'<u2')])
        for k,c,passage in x.passage_records:
            if c!=cid or len(plan.passages)!=1 or not passage.shell or x.con.roles[passage.owner]!='gland_bat':
                continue
            far=b if x.con.roles[x.lands[x.landing_ids[b]].instance_id] not in ('battery','battery_adapter') else a
            ids=[b for b,v in enumerate(x.items) if kinds[b] and v.key not in permissions and v.key not in lanes
                 and parts[v.owner] not in owners and v.owner not in (plan.a.ref.instance_id,plan.b.ref.instance_id)]
            ports.append([k,far,j,parts[passage.owner],bearings,encoded(ids,'<u2')])
        splice=bool(spec.splice_part_ids.value) and not (plan.loops or plan.passages) and spec.role.value not in ('battery_positive','usb')
        relief=min((o.required_straight_mm.value+r.surplus if o.required_straight_mm.value is not None else 0.
                    for k in spec.splice_part_ids.value or () for t in i.parts[k].terminals for o in t.options),default=0.) if splice else None
        direct=[code[p] for p in profiles if direct_lead_admitted(i,spec,p,profiles)]
        geometry.append([code[spec.profile_id.value],relief,direct])
    return dict(ports=ports,kinds=kinds,wall=wall,choices=options,wires=geometry,sizes=[_wire_size(i,k,k) for k in profiles])


def _pair_data(x):
    pairs=(x.ss_ab.T,x.st[:,:2]+(x.nsolid,0),x.ww+x.nsolid,x.be_ab.T+(x.nsolid,0),
           np.stack((x.co_i,x.co_i),axis=1),x.bd)
    actors=tuple(np.column_stack((a,b)) for a,b in x.idxmap)
    for a,b in (ab.T for ab in actors):
        b[(a==b)&(a>=0)]=-1
    actors[5][:,1]=-1
    case=x.owner_code[x.case]
    walls=tuple(np.ones(len(a),dtype=bool) if k==4 else (a==case)|(b==case) if k in (0,1)
                else np.zeros(len(a),dtype=bool) for k,(a,b) in enumerate(x.term_owners))
    groups={}
    sweep=[]
    rows=frozenset(x.sweep_owners)
    roots={owner:x.actors[i] if (i:=x.affected(owner))>=0 else owner for owner in set(x.rowowner)}
    for terms in pairs[:2]:
        kept=[]
        group=[]
        for j,(a,b) in enumerate(terms):
            if a in rows or b in rows:
                key=tuple(sorted((roots[x.rowowner[a]],roots[x.rowowner[b]])))
                kept.append(j)
                group.append(groups.setdefault(key,len(groups)))
        sweep.append((np.asarray(kept,dtype=np.intp),np.asarray(group,dtype=np.intp)))
    sizes=np.bincount(np.concatenate([k for _,k in sweep]),minlength=len(groups))
    base=x.ss[:,4].copy()
    a,b=sweep[0]
    base[a]/=sizes[b]
    return pairs,actors,base,walls,sweep,len(groups)


class _LaunchData(NamedTuple):
    ports: np.ndarray
    partner: np.ndarray
    internal: np.ndarray
    target: np.ndarray
    j: np.ndarray
    b: np.ndarray
    toward_loop: np.ndarray
    inboard: tuple[int,...]
    terms: np.ndarray


def _launch_data(x) -> _LaunchData:
    n=len(x.landing_ids)
    ports=list(range(n))
    partner=[k^1 for k in ports]
    inboard=[]
    for j,cid,lane in x.passage_records:
        if x.con.roles[lane.owner]=='gland_bat' and cid not in x.battery_wires:
            k=x.wires.index(cid)
            inside=2*k+int(x.con.roles[x.rowowner[x.nsolid+2*k]] in starts._EXTERNAL)
            ports.append(j)
            partner.append(inside)
            inboard.append(j)
    owners=[x.rowowner[x.nsolid+j] for j in ports]
    internal=np.asarray([x.con.roles[k] not in starts._EXTERNAL and x.wire_at[j] not in x.battery_wires
                         for j,k in zip(ports,owners)],dtype=bool)
    target=np.full(len(ports),-1,dtype=np.intp)
    for wire,a,b,vias in x.conn:
        side=int(x.con.roles[a] in starts._EXTERNAL)
        if vias and x.con.roles[(a,b)[side]] not in starts._EXTERNAL:
            target[2*wire+side]=wire
    toward=np.asarray([x.con.roles[owner]=='branch_fuse_block' and target[j]>=0 for j,owner in enumerate(owners)])
    j,b=x.st[:,:2].T
    compact=np.full(x.nstub,-1,dtype=np.intp)
    compact[ports]=np.arange(len(ports))
    by_port=compact[j]
    selected=np.flatnonzero(by_port>=0)
    terms=selected[np.argsort(by_port[selected],kind='stable')]
    return _LaunchData(np.asarray(ports,dtype=np.intp),np.asarray(partner,dtype=np.intp),internal,
                       target,by_port[terms],b[terms],toward,tuple(inboard),terms)


def _compile_problem(inputs: m.Inputs) -> tuple[Template,...]:
    construction=starts._Construction(inputs,starts._Random(0),1,5)
    templates=[]
    for up in construction.orientations:
        x=_PackingTemplate(inputs,0,up_side=up)
        guide=_guide_data(x)
        value={'version':1,'guide':guide,'field':_field_data(inputs,guide),'initialRules':[]}
        payload=json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False,ensure_ascii=False,
                           default=lambda n:n.item()).encode('utf-8')
        templates.append(Template(up,sha256(payload).hexdigest(),payload))
    return tuple(templates)



def col(a,t):
    return b64encode(np.asarray(a,dtype=t).tobytes()).decode('ascii')


def flat(a):
    return np.ravel(a).tolist()


def _guide_data(x):
    pairs,actors,weights,case,sweep,groups=_pair_data(x)
    t=_launch_data(x)
    part={k:j for j,k in enumerate(x.parts)};mounts={k:j for j,k in enumerate(x.fixed_bearing)}
    codes={k:{s:j for j,s in enumerate(x.choice[k])} for k in x.landing_ids}
    slotkeys=sorted({x.slot(k,s) for k,v in codes.items() for s in v}); slots={k:j for j,k in enumerate(slotkeys)}
    def pose(p):return [mounts[p.mount_id],p.turn,p.u_mm,p.v_mm]
    def opt(o):return [mounts[o.mount],o.turn,*o.low,*o.high]
    def sel(s):return [s.terminal_id,s.exit_option_id,s.slot]
    def sc(k,s):return [x.widx[k],codes[k][s]]
    bs=[]
    for q in x.battery_choices:
        seen={}; boxes=[]
        for cid,b in q.swept:
            j=seen.get(cid,0);seen[cid]=j+1;boxes.append([x.battery_sweeps[cid][j],*b.lo_mm,*b.hi_mm])
        bs.append(dict(p=[[part[k],*pose(p)] for k,p in q.poses],s=[sc(k,s) for k,s in q.assignments if k in x.widx],sweep=boxes))
    board=[]
    board_init=-1
    for q in x.board_choices:
        origin,_=x.fixed_bearing[dict(q.poses)[x.board].mount_id]
        seen={};boxes=[]
        for cid,b in q.swept:
            j=seen.get(cid,0);seen[cid]=j+1;boxes.append([x.board_rows[cid][j],*(np.asarray(b.lo_mm)-origin),*(np.asarray(b.hi_mm)-origin)])
        if all(k==x.board or x.poses[k]==p for k,p in q.poses) and all(x.assignment[k]==s for k,s in q.assignments):
            board_init=len(board)
        board.append(dict(p=[[part[k],*pose(p)] for k,p in q.poses],s=[sc(k,s) for k,s in q.assignments if k in x.widx],
                          sweep=boxes,opts=[opt(o) for o in x.opts[x.board]]))
    if board and board_init<0:
        raise m.StartConstructionError('could not bind the certified PCB seed')
    base=scene.build_scene(x.i,x.placement(),{})
    svc={k:s.kind for _,s in base.services.items() for k in s.reserve_ids}
    def class_(v):
        key=v.key.split(':during:',1)[0].split(':sweep:',1)[0]
        return [key in x.loop_reserves,svc.get(key),x.con.roles[v.owner]]
    options=[]
    for j,k in enumerate(x.landing_ids):
        options.append([[sel(s),slots[x.slot(k,s)],*o.point,*o.axis,o.relief,max(o.radius,x.route_facts.plans[x.wire_at[j]].radius),
                         o.pre,o.stock,o.factory_cap if np.isfinite(o.factory_cap) else None,
                         [x.rowids[v] for v in o.occupied if v in x.rowids],x.terminal_nodes[x.lands[k].instance_id,s.terminal_id],
                         o.factory_cap if np.isfinite(o.factory_cap) else None]
                        for s,o in x.choice[k].items()])
    group=[(part[k],[[j,int(row),mounts[m]] for j,rows,ms in q for row,m in zip(rows,ms)]) for k,q in x.wall_controls.items()]
    sweeps=[(part[owner],mounts[m],t,[[int(j),*a,*b] for j,a,b in zip(ids,l,h)]) for (owner,m,t),(ids,l,h) in x.exterior_placements.items()]
    gterms=[col(np.column_stack((rows,idx)),'<u4') for rows,idx in sweep]
    result=dict(up=x.up,case=part[x.case],part=list(x.parts),roles=[x.con.roles[k] for k in x.parts],
       positions=[pose(x.poses[k]) if k in x.poses else None for k in x.parts],
       mount=[[k,part.get(x.con.mounts[k][0],-1),x.con.mounts[k][1].kind,flat(o),flat(b),x.con.mounts[k][1].support_outline.value]
              for k,(o,b) in x.fixed_bearing.items()],
       offset=[flat(x.mount_offset.get(k,(0,0,0))) for k in x.parts],
       frames=[[flat(z[0]),flat(z[1])] if (z:=x.base_frames.get(k)) is not None else None for k in x.parts],
       hand=[[part[x.handoff[k]],flat(x.measured_handoff[k]) if k in x.measured_handoff else None,
              flat(x.handoff_offset[k]) if k in x.handoff_offset else None] if k in x.handoff else None for k in x.parts],
       wallBasis=[[mounts[k],flat(b)] for k,b in x.wall_basis.items()],
       fan=[part.get(x.fan,-1),part.get(x.wg,-1),flat(x.fan_range) if x.fan_range is not None else [],flat(x.fan_uv) if x.fan_uv is not None else []],
       opts=[[opt(o) for o in x.opts.get(k,())] for k in x.parts], turns=flat(x.turn),actor=[part[k] for k in x.actors],
       skeleton=[part[k] for k in sorted(x.skeleton())],depend=[[part[p] for p in x.depend[k]] for k in x.parts],rows=[flat(x.rows[k]) for k in x.parts],
       rowOwner=[part[k] for k in x.rowowner],nsolid=x.nsolid,nsource=x.nsource,nstub=x.nstub,key=[v.key for v in x.items],
       kind=[v.kind for v in x.items],rowClass=[class_(v) for v in x.items],walls=[[x.rowids[k],mounts[w]] for k,w in x.walls.items() if k in x.rowids],
       solids=[[*v.low,*v.high,*v.tol,v.axis,v.radius,int(v.conditional)] for v in x.items],shadows=x.shadow_active,
       lanes=[[row,*d] for dmap in x.lane_directions.values() for row,d in dmap.items()],
       pairs=[col(p,'<u2') for p in pairs],pairActor=[col(np.stack((a,b),axis=1),'<i2') for a,b in (v.T for v in actors)],
       params=[col(np.column_stack((x.ss[:,2:4],weights)),'<f8'),col(np.column_stack((x.st[:,2],x.st_padding,x.st_lane,x.st_weight)),'<f8'),
               col(x.ww_clearance+x.ww_padding,'<f8'),col(x.be[:,2:4],'<f8'),col(x.co[:,1:],'<f8')],
       pairCount=[len(v) for v in pairs],caseMask=[col(q,'u1') for q in case],sweepGroups=gterms,sweepGroupCount=groups,
       wallControl=group,exterior=sweeps,ids=x.landing_ids,wire=x.wire_at,byWire=x.wires,branches=x.branches,
       node=[x.branches[x.branch_for_land[k]][1] if k in x.branch_for_land else None for k in x.landing_ids],
       slots=len(slots),landOwner=[part[x.lands[k].instance_id] for k in x.landing_ids],exits=[codes[k][x.assignment[k]] for k in x.landing_ids],
       fixed=[x.widx[k] for k in sorted(x.fixed_landings)],options=options,extras={k:sel(s) for k,s in x.assignment.items() if k not in x.widx},
       poleGroups=[],
       passages=[[j,part[k],*a,*b,r] for k,spans in x.passage_rows.items() for j,a,b,r in spans],
       physicalPassages=[[cid,lane.waypoint,j] for j,cid,lane in x.passage_records if lane.waypoint is not None],
       via=[[j,part[k],*q.local_station_mm.value,*q.local_axis.value,q.straight_before_mm.value+x.con.limits['straight_surplus_mm'],
             q.straight_after_mm.value+x.con.limits['straight_surplus_mm']] for k,v in x.vias_by_owner.items() for j,q in v],
       factory=x.factory_j.tolist(),reach=[],
       reachActors=[],batteryActor=part.get(x.battery_actor,-1),fiveActor=-1,boardActor=part.get(x.board,-1),
       battery=bs,five=[],board=board,batteryInit=x.battery_index,fiveInit=-1,boardInit=board_init,sweep=[*x.sweep_owners],
       batteryParams=None if x.battery_j is None else [x.battery_j[0],x.battery_j[1],part[x.battery_j[2]],
             x.route_facts.plans[x.wires[x.battery_j[0]]].bend,x.con.limits['unfused_battery_plus_mm']-x.con.limits['inner_wall_datum_allowance_mm']],
       turnSpace=dict(ports=flat(t.ports),partner=flat(t.partner),internal=np.asarray(t.internal,dtype=int).tolist(),radius=flat(x.bend[t.ports]),
                      target=flat(t.target),battery=None,forward=np.sin(np.linspace(0,np.pi/2,5)).tolist(),side=(1-np.cos(np.linspace(0,np.pi/2,5))).tolist(),
                      obstacles=col(np.column_stack((t.j,t.b)),'<u2'),toward=t.toward_loop.tolist(),inboard=[j for j in t.inboard],
                      allowed=flat(t.terms)),
       stud=[dict(p=[part[x.stud_actor],mounts[s.mount],s.turn,0.,0.],rows=[x.rowids[key] for k,q in zip(x.stud,s[2:])
                    for v in q[1].occupied_volume_ids if (key:=f'{k.instance_id}:{v}') in x.rowids],
                    s={k.id:sel(q[0]) for k,q in zip(x.stud,s[2:])},
                    slots=[slots[x.slot(k.id,q[0])] for k,q in zip(x.stud,s[2:]) if x.slot(k.id,q[0]) in slots]) for s in x.stud_choices],
       studInit=x.stud_choices.index(x.current_stud) if x.current_stud is not None else -1)
    result['softStock']=x.splice_stock_j.tolist()
    result['traps']=trap_data(x,base,part,mounts,codes)
    return result


EXCLUDED = frozenset(('cutout', 'hot_zone'))


def _field_placement(t):
    poses = {id: m.Pose(t['mount'][p[0]][0], p[2], p[3], p[1])
             for id, p in zip(t['part'], t['positions'], strict=True) if p is not None}
    selected = {id: options[j][0] for id, options, j in
                zip(t['ids'], t['options'], t['exits'], strict=True)}
    selected.update(t['extras'])
    return m.Placement(t['up'], poses, {id: m.Selection(*s) for id, s in selected.items()},
                       {id: tuple(pair) for id, pair in t['branches'].items()})


def row_ids(keys, rows):
    return sorted({rows[k] for k in keys if k in rows})


def vector(frame, v):
    return tuple(dot(col, v) for col in frame.basis)


def pieces_in(frame, pieces):
    return [dict(tag='line', a=local(frame, p.a_mm), b=local(frame, p.b_mm)) if isinstance(p, m.Straight)
            else dict(tag='arc', center=local(frame, p.centre_mm), radial=vector(frame, p.radial0),
                      tangent=vector(frame, p.tangent0), radius=p.radius_mm, sweep=p.sweep_rad)
            for p in pieces]


def passage_data(t, r, parts, rows):
    mounts = {entry[0]: j for j, entry in enumerate(t['mount'])}
    case = t['part'][t['case']]
    walls = sorted([mounts[w.mount_id], row_ids((f'{case}:{k}' for k in w.shell_volume_ids.value), rows)]
                   for w in r.scene.inputs.enclosure.walls.values() if w.mount_id in mounts)
    guide = {(cid,key):row for cid,key,row in t['physicalPassages']}
    result = []
    for cid in t['byWire']:
        p = r.plans[cid]
        passages = []
        for w in p.passages:
            j=guide[cid,w.key]
            frame = r.scene.frames[w.owner]
            axis = vector(frame, w.axis)
            passages.append(dict(id=w.key, row=j, owner=parts[w.owner],
                                 mount=mounts[r.scene.placement.poses[w.owner].mount_id],
                                 center=local(frame, w.centre), axis=axis, before=w.before, after=w.after,
                                 outward=axis[2] < 0 if w.portal is not None else None, reverse=p.reverse,
                                 portal=w.portal, cutouts=w.cutouts, bundle=w.bundle,
                                 shell=row_ids(w.shell, rows), walls=walls if w.shell else [],
                                 lanes=row_ids((v.key for v in r.lanes[w.bundle]), rows) if w.bundle else [],
                                 locknuts=row_ids((k for k, owner in r.zones.locknuts.items()
                                                    if owner == w.owner), rows)))
        result.append(passages)
    return result


def cylinder_in(frame, volume):
    solid = volume.solid
    if not isinstance(solid, m.Cylinder):
        raise ValueError(f'{volume.key}: field splice geometry must be cylindrical')
    a, b = (local(frame, transform(volume.frame, q)) for q in (solid.a_mm, solid.b_mm))
    return dict(tag='cylinder', a=a, b=b, radius=solid.radius_mm)


def cylinder_pads(volume):
    """Maximum axial and radial components of the native inflation box."""
    a, b = volume.solid.a_mm, volume.solid.b_mm
    axis = unit(sub(b, a))
    axial = sum(abs(d)*pad for d, pad in zip(axis, volume.inflate_mm))
    radial = max(hypot(*cross(axis, corner)) for corner in product(*((-p, p) for p in volume.inflate_mm)))
    return axial, radial


def _barrel(frame: m.Frame, body: m.PlacedVolume):
    if isinstance(body.solid,m.Cylinder):
        return cylinder_in(frame,body),cylinder_pads(body)
    # The field tests a cylinder; circumscribe a boxed barrel rather than grant it extra room.
    nominal=[]
    padding=[]
    for axis in frame.basis:
        lo,hi=g._extent(body,axis)
        origin=dot(frame.origin_mm,axis)
        nominal.append(max(abs(lo-origin),abs(hi-origin)))
        padding.append(sum(abs(dot(axis,v))*d for v,d in zip(body.frame.basis,body.inflate_mm)))
    length,y,z=nominal
    return (dict(tag='cylinder',a=(-length,0.,0.),b=(length,0.,0.),radius=hypot(y,z)),
            (padding[0],hypot(*padding[1:])))


def splice_data(r, p):
    if not p.can_splice:
        return []
    inputs = r.scene.inputs
    factory = 0 if p.leads[0] is not None else 1
    source = (p.a, p.b)[factory]
    lead = p.leads[factory]
    near_profile, far_profile = lead.profile_id.value, p.spec.profile_id.value
    near_wire, far_wire = (_wire_size(inputs, profile, p.id) for profile in (near_profile, far_profile))
    allowance = r._lead_allowance(p, source)
    available = _need(lead.available_mm.value, 'factory lead length', p.id)
    result = []
    for part_id in sorted(p.spec.splice_part_ids.value):
        part = inputs.parts[part_id]
        if part.role_tags.value != ('splice',) or len(part.terminals) != 2:
            continue
        for ta, tb in (part.terminals, part.terminals[::-1]):
            if not any(e.kind == 'common' and {e.a_node, e.b_node} == {ta.electrical_node, tb.electrical_node}
                       for e in part.internal_edges):
                continue
            for oa, ob in product(ta.options, tb.options):
                if near_profile not in oa.allowed_profiles.value or far_profile not in ob.allowed_profiles.value:
                    continue
                a, b = oa.wire_exit_mm.value, ob.wire_exit_mm.value
                x = unit(scale(oa.outward_axis.value, -1.))
                separation = dot(sub(b, a), x)
                if separation <= EPS or dist(ob.outward_axis.value, x) > EPS:
                    continue
                volumes = r._splice_volumes(part_id, f'splice:{p.id}', p.id)
                body, = (v for v in volumes if v.kind == 'body')
                tool_ids={key for s in part.services if s.kind=='tool' and s.target_id==body.key.rsplit(':',1)[1]
                          for key in s.reserve_ids}
                access=next((v for v in volumes if v.key.rsplit(':',1)[1] in tool_ids),None)
                if access is None:
                    z=unit(cross(x,min(AXES,key=lambda axis:abs(dot(axis,x)))))
                else:
                    if not isinstance(access.solid,m.Cylinder):
                        raise ValueError(f'{access.key}: field crimp access must be cylindrical')
                    c,d=(transform(access.frame,q) for q in (access.solid.a_mm,access.solid.b_mm))
                    z=unit(sub(d,c))
                    if abs(dot(x,z))>EPS:
                        raise ValueError(f'{access.key}: crimp sweep axis is not transverse to the barrel')
                y = unit(cross(z, x))
                mid = shifted(a, sub(b, a), .5)
                frame = m.Frame(mid, (x, y, cross(x, y)))
                barrel,(axial,radial)=_barrel(frame,body)
                access_limits=None
                crimp=None
                if access is not None:
                    crimp=cylinder_in(frame,access)
                    access_axial,access_radial=cylinder_pads(access)
                    a0,b0=crimp['a'],crimp['b']
                    if abs(a0[1])>EPS or abs(b0[1])>EPS:
                        raise ValueError(f'{access.key}: crimp axis is offset from the barrel/roll plane')
                    access_limits=[a0[0],a0[2]-access_axial,b0[2]+access_axial,crimp['radius']+access_radial]
                before = oa.required_straight_mm.value + r.surplus
                after = ob.required_straight_mm.value + r.surplus
                on_stock = oa.on_stock_mm.value
                deduction = source.stock_mm + allowance + on_stock
                result.append(dict(id=part_id, factory=factory, before=before, after=after, onStock=on_stock,
                                   deduction=deduction, allowance=allowance, available=available,
                                   farOnStock=ob.on_stock_mm.value, nearProfile=near_profile, farProfile=far_profile,
                                   nearWire=near_wire, farWire=far_wire, near=[ta.id, oa.id, oa.slot],
                                   far=[tb.id, ob.id, ob.slot], separation=separation, farOffset=local(frame, b),
                                   nearOffset=local(frame, a), length=dist(barrel['a'], barrel['b']),
                                   radius=barrel['radius']+radial, nominalRadius=barrel['radius'], axialPad=axial,
                                   radialTol=radial, axialTol=axial, barrel=barrel,
                                   access=access_limits,
                                   accessShape=crimp, origin=frame.origin_mm, basis=frame.basis))
    return result


def loop_data(r, parts):
    """Compile intrinsic geometry; test it against the actual placement in Bun."""
    result={cid:dict(kind='none') for cid in r.plans}
    local_axes=m.Frame((0.,0.,0.),AXES)
    banks=fanout_choices(r.scene.inputs)
    for loop in r.rules.loops.values():
        if not loop.members.value:
            continue
        frame=r.scene.frames[loop.gland_id]
        plans=tuple(r.plans[cid] for cid in loop.members.value)
        spaces=tuple(r._loop_space(p,loop) for p in plans)
        reserve=spaces[0][1];lo,hi=reserve.solid.lo_mm,reserve.solid.hi_mm
        payout=loop.min_recoverable_mm.value;extra=loop.min_extra_mm.value
        lanes=[]
        for p,(w,_) in zip(plans,spaces):
            u,v,_=local(reserve.frame,w.centre)
            clamp=local(reserve.frame,r._wall_face(w.owner)[0])[2]+(r._clamp_station(p,w) or 0.)
            depth,_=r._payout_lane_depth(p,w,reserve)
            lanes.append(Lane(*(round(x,8) for x in (u,v,p.radius,p.bend,max(depth+payout/2,clamp)))))
        variants=loop_variants(tuple(lanes),lo,hi,extra,payout,r.gap)
        per_wire=[[] for _ in plans]
        for turns in variants[:24]:
            for n,(p,(w,_),lane,t) in enumerate(zip(plans,spaces,lanes,turns)):
                entry,first,bridge,second,_=(_placed(piece,reserve.frame) for piece in loop_pieces(lane,t,lo[2]))
                path=(entry,first,bridge,second,m.Straight(point(second,1.),w.centre))
                per_wire[n].append(dict(entry=local(frame,entry.a_mm),axis=vector(frame,r._withdrawal(p,w)),
                                        pieces=pieces_in(frame,path)))
        for p,variants in zip(plans,per_wire):
            tails=[]
            for choice in banks:
                if choice.gland!=loop.gland_id:continue
                geometry=next((s for s in choice.signature if s[0]==p.id),None)
                if geometry is None:continue
                _,origin,far,radius,bend,before,after=geometry
                if abs(radius-p.radius)>EPS or abs(bend-p.bend)>EPS:continue
                pieces=dict(choice.tails)[p.id]
                tails.append(dict(origin=origin,point=far,after=after+r.surplus,pieces=pieces_in(local_axes,pieces)))
            result[p.id]=dict(kind='catalogue',id=loop.id,owner=parts[loop.gland_id],
                              reverse=p.reverse,payout=payout,variants=variants,tails=tails)
    return result


def battery_data(t, r, parts, wire_indices):
    inputs = r.scene.inputs
    plus, ret = pair_ids(inputs)
    if plus is None:
        return None, []
    p = r.plans[plus]
    holder = r.rules.protection.main_holder_instance_id
    fuse = next(term for term in p.terminals if term.ref.instance_id == holder)
    w = next(w for w in p.passages if w.shell)
    plane, normal = r._wall_face(w.owner)
    allowance = r._wall_allowance(p)
    limit = r.rules.limits['unfused_battery_plus_mm'].value
    cap = r._unfused_segment_limit(p, Port(w.centre, w.axis, w.after), _port(fuse, r.surplus))
    unfused = dict(wire=wire_indices[plus], returnWire=wire_indices[ret], owner=parts[w.owner],
                   holder=parts[holder], limit=limit, cap=limit-allowance, allowance=allowance,
                   takeup=fuse.pre_exit_path_mm, offset=dot(sub(w.centre, plane), normal),
                   segmentCap=cap if isfinite(cap) else None)
    if not t['battery']:
        return unfused, []
    bank = {(choice.poses, choice.assignments): choice for choice in battery_choices(inputs) if choice.up_side == t['up']}
    world = m.Frame((0., 0., 0.), AXES)
    pinned = []
    for opt in t['battery']:
        poses = tuple(sorted((t['part'][owner], m.Pose(t['mount'][mount][0], u, v, turn))
                             for owner, mount, turn, u, v in opt['p']))
        assignments = tuple(sorted((t['ids'][j], m.Selection(*t['options'][j][choice][0]))
                                   for j, choice in opt['s']))
        choice = bank.get((poses, assignments))
        if choice is None:
            pinned.append(dict(kind='unsupported', reason='no exact native battery option match'))
            continue
        # Native choice certification is local to the battery assembly;
        # these world-space pieces still need clearance in the full placement.
        route, = choice.routes
        span, = route.spans
        pinned.append(dict(kind='native-choice', positive=pieces_in(world, span.pieces),
                           returnPrefix=pieces_in(world, choice.return_prefix), margin=choice.margin_mm))
    return unfused, pinned


def _field_data(inputs, t):
    world = scene.build_scene(inputs, _field_placement(t), {})
    r = router._Router(world, m.RouteConfig(0, 0, 0, (6.,), 1), 0)
    wires = t['byWire']
    if set(wires) != r.plans.keys():
        raise ValueError(f'{t["up"]}: guide and native conductor IDs differ')
    rows = {key: j for j, key in enumerate(t['key'])}
    parts = {id: j for j, id in enumerate(t['part'])}
    mounts = {entry[0]: j for j, entry in enumerate(t['mount'])}
    physical = {v.key: v for _, v in r.obstacles.entries}
    # The guide retains potential terminal solids even when not selected in
    # the reference scene. Exclude guide-only sweeps and service shadows.
    conditional = {t['key'][j] for j in range(t['nsource']) if t['solids'][j][11] and t['kind'][j] not in EXCLUDED}
    obstacles = row_ids(physical.keys() | conditional, rows)
    permissions, stock_allowance, splice_allowance = [], [], []
    for cid in wires:
        p = r.plans[cid]
        keys = r.permissions[cid] | {k for k, v in physical.items() if r._own_relief(p, v) or r._own_fanout(p, v)}
        permissions.append(row_ids(keys, rows))
        stock_allowance.append(r._lead_allowance(p, p.a, p.b) if any(p.leads) else 0.)
        factory = p.a if p.leads[0] is not None else p.b if p.leads[1] is not None else None
        splice_allowance.append(r._lead_allowance(p, factory) if factory is not None else 0.)
    missing = sorted(physical.keys() - rows.keys())
    passes = passage_data(t, r, parts, rows)
    splices = [splice_data(r, r.plans[cid]) for cid in wires]
    loops = loop_data(r, parts)
    unfused, pinned = battery_data(t, r, parts, {id: j for j, id in enumerate(wires)})
    return dict(up=t['up'], gap=r.gap, turn=r.turn, free=[[*b.lo_mm, *b.hi_mm] for b in r.limits],
                obstacles=obstacles, missing=missing, permissions=permissions,
                reverse=[r.plans[cid].reverse for cid in wires],
                stockAllowance=stock_allowance, spliceAllowance=splice_allowance,
                passes=passes, splices=splices, loop=[loops[cid] for cid in wires],
                batteryUnfused=unfused, batteryPinned=pinned)
