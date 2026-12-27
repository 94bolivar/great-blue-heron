"""Versioned construction using only current, in-memory input records."""

from __future__ import annotations

from hashlib import sha256
from math import acos, asin, ceil, dist, floor, hypot, inf, sqrt
from typing import NamedTuple

from numpy import arange, asarray, column_stack, meshgrid
from numpy.random import PCG64

from . import holds, model as m
from .codec import encode_placement
from .geometry import _extent, _support, _volume_error, bounds, compose, curve_gap, transform, volume_gap
from .model import DiversityPolicy, FrozenInputs, Inputs, Placement, StartProvenance, StartRecipe

_ZERO = (0., 0., 0.)
_X, _Y, _Z = (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)
_IDENTITY = m.Frame(_ZERO, (_X, _Y, _Z))
_TURNS = ((_X, _Y, _Z), (_Y, (-1., 0., 0.), _Z), ((-1., 0., 0.), (0., -1., 0.), _Z),
          ((0., -1., 0.), _X, _Z))
_BODY = ('body', 'board', 'flange')
_EXTERNAL = ('battery', 'battery_adapter', 'strap_button', 'dt8_box', 'dt6_box', 'dt8_harness', 'dt6_harness',
             'dt_contact', 'dt_wedge', 'dt_cavity_plug')
_RANDOM_GENERATOR = 'random-legalisation'
_VERSION = '5'
_GUIDED_GENERATOR = 'guided-maps'
_GUIDED_VERSION = '24'
# Services whose reserve is room for a hand, a plug or a cap; the connector they serve may stand in it (K19).
_ACCESS = ('switch_reach', 'dt_hand', 'dt_withdrawal', 'restraint', 'usb_access', 'battery_access', 'battery_release',
           'strap_access', 'breather_exposure')


def _parameters(generator, version, parameters, *, bound=False):
    if (generator,version)==(_GUIDED_GENERATOR,_GUIDED_VERSION):
        limits={'moves','wire_moves'}
        pins={'problem_sha256','node_version'}
        if parameters.keys()==limits|pins:
            digest=parameters['problem_sha256']
            runtime=parameters['node_version']
            if not isinstance(digest,str) or len(digest)!=64 or any(c not in '0123456789abcdef' for c in digest):
                raise m.SchemaError('guided problem_sha256 must be 64 lower-case hexadecimal digits')
            if not isinstance(runtime,str) or not runtime.startswith('v') or len(runtime[1:].split('.'))!=3 or not all(
                    p.isascii() and p.isdigit() for p in runtime[1:].split('.')):
                raise m.SchemaError('guided node_version must have the form vN.N.N')
        elif parameters.keys()!=limits:
            raise m.SchemaError('guided parameters require moves and wire_moves, with both runtime pins or neither')
        elif bound:
            raise m.ApprovalError('guided-maps recipe is missing the problem digest and Node.js version')
        moves,wire_moves=parameters['moves'],parameters['wire_moves']
        if type(moves) is not int or not 1<=moves<=5000:
            raise m.SchemaError('guided moves must be an integer in [1, 5000]')
        if type(wire_moves) is not int or not 0<=wire_moves<=5000:
            raise m.SchemaError('guided wire_moves must be an integer in [0, 5000]')
        return moves,wire_moves
    if (generator,version)!=(_RANDOM_GENERATOR,_VERSION):
        raise m.SchemaError(f'unregistered start generator {generator}/{version}')
    if parameters.keys() != {'retries', 'pitch_mm'}:
        raise m.SchemaError('start parameters must be exactly retries and pitch_mm')
    retries, pitch = parameters['retries'], parameters['pitch_mm']
    if type(retries) is not int or not 1 <= retries <= 256:
        raise m.SchemaError('start retries must be an integer in [1, 256]')
    if type(pitch) is not int or not 1 <= pitch <= 25:
        raise m.SchemaError('start pitch_mm must be an integer in [1, 25]')
    return retries, pitch


class _Random:
    def __init__(self, seed):
        self._bits = PCG64(seed)

    def integer(self, n):
        if n == 1:
            return 0
        stop = (1 << 64) - (1 << 64) % n
        raw = int(self._bits.random_raw())
        while raw >= stop:
            raw = int(self._bits.random_raw())
        return raw % n

    def fraction(self):
        return (int(self._bits.random_raw()) >> 11) / (1 << 53)

    def order(self, items):
        items = list(items)
        for i in range(len(items)-1, 0, -1):
            j = self.integer(i+1)
            items[i], items[j] = items[j], items[i]
        return items


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def _axis(frame, axis):
    return tuple(sum(a*b[i] for a, b in zip(axis, frame.basis)) for i in range(3))


def _frame(fact):
    return None if None in (fact.origin_mm.value, fact.basis.value) else m.Frame(fact.origin_mm.value, fact.basis.value)


def _solid(source):
    if isinstance(source, m.BoxFacts):
        vals, factory = (source.lo_mm.value, source.hi_mm.value), m.Box
    elif isinstance(source, m.CylinderFacts):
        vals, factory = (source.a_mm.value, source.b_mm.value, source.radius_mm.value), m.Cylinder
    else:
        vals, factory = (source.vertices_mm.value, source.faces), m.Convex
    return None if None in vals else factory(*vals)


def _inside(point, outline):
    if len(outline) == 1:
        return point == outline[0]
    if len(outline) == 2:
        a, b = outline
        return ((b[0]-a[0])*(point[1]-a[1]) == (b[1]-a[1])*(point[0]-a[0]) and
                all(min(x, y) <= p <= max(x, y) for p, x, y in zip(point, a, b)))
    sides = tuple((b[0]-a[0])*(point[1]-a[1]) - (b[1]-a[1])*(point[0]-a[0])
                  for a, b in zip(outline, (*outline[1:], outline[0])))
    return bool(outline) and (min(sides) >= 0 or max(sides) <= 0)


def _mounts(inputs):
    result = {d.id: (None, d) for d in inputs.enclosure.fixed_mounts}
    for id, i in sorted(inputs.schedule.instances.items()):
        part = inputs.parts.get(i.part_id.value)
        if part is not None:
            result.update((f'{id}:{d.id}', (id, d)) for d in sorted(part.mounts, key=lambda d: d.id))
    return result


def _mated(inputs, mount_of):
    """The maker-fixed assembly of each member (K15): mated DT connectors, and the main fuse in its holder.

    Members of one assembly are one body to the gap rule, each only at the mount the assembly gives it.
    """
    group, connectors, plan = {}, inputs.schedule.dt_assemblies, inputs.rules.protection
    for housing, a in sorted(connectors.items()):
        host = (mount_of.get(housing) or '').partition(':')[0]
        group[housing] = name = host if host in connectors else housing
        for slot, fact in (('wedge', a.wedge_instance_id), *sorted(a.contacts_by_cavity.items()), *sorted(a.plugs_by_cavity.items())):
            if fact.value is not None and mount_of.get(fact.value) == f'{housing}:{slot}':
                group[fact.value] = name
    fuse, holder = plan.main_fuse_instance_id, plan.main_holder_instance_id
    if (mount_of.get(fuse) or '').partition(':')[0] == holder:
        group[fuse] = group[holder] = holder
    return group


def _anchored(inputs):
    """Every member of a maker-fixed assembly; K15 leaves none of them any offset on its mount."""
    plan = inputs.rules.protection
    found = {plan.main_fuse_instance_id, plan.main_holder_instance_id}
    for a in inputs.schedule.dt_assemblies.values():
        found.update((a.housing_instance_id, a.wedge_instance_id.value, *(f.value for f in a.contacts_by_cavity.values()),
                      *(f.value for f in a.plugs_by_cavity.values())))
    return found


def _mount_ancestors(poses, mount):
    """Placed owners above a mount, nearest first."""
    while ':' in mount:
        owner = mount.partition(':')[0]
        yield owner
        if owner not in poses:
            return
        mount = poses[owner].mount_id


def _rail_tool_zones(inputs):
    return {f'{id}:{reserve}': id for id, item in inputs.schedule.instances.items() if item.role == 'mount_rail'
            for tool in inputs.parts[item.part_id.value].services if tool.kind == 'tool' and tool.clear_to == 'datum'
            for reserve in tool.reserve_ids}


class _Cooling(NamedTuple):
    host: m.ID
    fan: m.ID
    inlet: m.ID
    channels: m.Vec3 | None
    flow: m.Vec3 | None


def _cooling(inputs):
    """The two directions come from the thermal plan, not the part IDs or the wire exits."""
    plan = inputs.rules.thermal
    required = set(plan.required_instance_ids.value or ())
    roles = {r.role:id for id,r in inputs.schedule.instances.items() if id in required}
    host,fan = roles.get('conv_24v'),roles.get('fan')
    if host is None or fan is None:
        return None
    inlet = f'{host}:fan-inlet'
    if inlet not in (plan.required_reserve_ids.value or ()):
        return None
    channels = next((c.local_axis.value for c in plan.orientation_checks
                     if c.instance_id==host and c.worn_relation.value=='collinear'),None)
    flow = next((c.local_axis.value for c in plan.orientation_checks
                 if c.instance_id==fan and c.worn_relation.value in ('parallel','antiparallel')),None)
    return _Cooling(host,fan,inlet,channels,flow)


def _volume_midpoint(volumes, axis):
    ends = [_extent(v,axis) for v in volumes]
    return (min(v[0] for v in ends)+max(v[1] for v in ends))/2. if ends else None


def _parallel(a, b):
    return abs(_dot(a,b)) >= (1.-1.e-10)*hypot(*a)*hypot(*b)


def _lead_zones(inputs):
    """Fan-out, socket plug and piece-scoped panel nut permissions (K29i)."""
    fanouts, plugs, nuts = {}, {}, {}
    for id, instance in inputs.schedule.instances.items():
        part = inputs.parts[instance.part_id.value]
        if not instance.role.startswith('gland_'):
            fanouts.update((f'{id}:{v.id}', id) for v in part.volumes if v.kind == 'bundle_lane')
        penetration = inputs.rules.penetrations.get(id)
        for service in part.services:
            if service.kind in ('usb_access', 'nano_unplug'):
                plugs.update((f'{id}:{key}', id) for key in service.reserve_ids)
            if (instance.role == 'usb_passthrough' and penetration is not None and service.kind == 'tool'
                    and service.target_id == penetration.cutout_id):
                nuts.update((f'{id}:{key}', id) for key in service.reserve_ids)
    return fanouts, plugs, nuts


def _root_mount(mounts, poses, mount):
    for _ in range(len(poses)+1):
        parent, definition = mounts[mount]
        if parent is None:
            return definition
        if parent not in poses:
            return None
        mount = poses[parent].mount_id
    return None


def _root_kind(mounts, poses, mount):
    root = _root_mount(mounts, poses, mount)
    return None if root is None else root.kind


def _inner_planes(enclosure, lid_top):
    """Enclosure-local containment planes, with outward normals; only the mount at the root may cross its own."""
    walls = {w.mount_id: w for w in enclosure.walls.values()}
    lids = tuple(d for d in enclosure.fixed_mounts if d.kind == 'lid')
    yield 'floor', 'floor', (0., 0., -1.), 0.
    for mount, name, f in (*((k, w.id, w.inner_surface) for k, w in sorted(walls.items())),
                           *((d.id, d.id, d.frame) for d in lids)):
        frame = _frame(f)
        if frame is not None:
            out = tuple(-x for x in frame.basis[2])
            yield mount, name, out, _dot(frame.origin_mm, out)
    if not lids and lid_top is not None:
        yield None, 'lid', _Z, lid_top


def _wall_face(up, wall):
    if wall == up:
        return 'up'
    cycle = ('Y_POS', 'X_POS', 'Y_NEG', 'X_NEG')
    return ('up', 'right', 'down', 'left')[(cycle.index(wall)-cycle.index(up)) % 4]


def _mount_allowed(inputs, id, up, mount):
    p = inputs.rules.penetrations.get(id)
    if p is None:
        return True
    wall = next((w.id for w in inputs.enclosure.walls.values() if w.mount_id == mount), None)
    if wall is None or wall not in m.WALL_IDS:
        return False
    face = _wall_face(up, wall)
    forced = {'gland_mast': 'up', 'gland_leg': 'down'}.get(p.role)
    return (forced is None or forced == face) and (p.permitted_worn_faces.value is None or face in p.permitted_worn_faces.value)


def _match(choices, order):
    """Augmenting paths avoid spending construction retries on a greedy matching dead end."""
    assigned = {}
    picked = {}

    def augment(id, visited):
        for key, value in choices[id]:
            if key not in visited:
                visited.add(key)
                previous = assigned.get(key)
                if previous is None or augment(previous, visited):
                    assigned[key] = id
                    picked[id] = value
                    return True
        return False

    if all(augment(id, set()) for id in order):
        return picked
    return None


def _options(inputs, id, profiles=(), branch_outputs=None, *, alternatives=()):
    landing = inputs.schedule.landings[id]
    part = inputs.parts[inputs.schedule.instances[landing.instance_id].part_id.value]
    output = None if branch_outputs is None else branch_outputs.get((landing.instance_id, landing.node_id))
    choices = landing.choices.value
    if choices is None:
        return ()
    compatible = []
    for t in sorted(part.terminals, key=lambda t: t.id):
        for o in sorted(t.options, key=lambda o: (o.id, o.slot)):
            selection = m.Selection(t.id, o.id, o.slot)
            allowed=o.allowed_profiles.value
            lead=part.lead_specs.get(t.id) if profiles else None
            if allowed is None:
                admitted=True
            elif lead is not None:
                admitted=lead.profile_id.value is None or lead.profile_id.value in allowed
            else:
                admitted=all(p in allowed for p in profiles) or any(p in allowed for p in alternatives)
            if (selection in choices and (output is None or t.electrical_node == output) and
                    (t.capacity.value is None or o.slot < t.capacity.value) and admitted):
                compatible.append((selection, o))
    return tuple(compatible)


_STUD_LANDINGS = ('sense-stack-pickup', 'sense-high-side')


def _stud_stack(inputs):
    """The prescribed physical joint, an absent joint, or an inconsistent declaration."""
    schedule = inputs.schedule
    pair = tuple(schedule.landings.get(id) for id in _STUD_LANDINGS)
    marked = tuple(e for e in schedule.fixed_connections if e.condition is not None and e.condition.value == 'selected-hv-stud-stack')
    if not marked and not any(pair):
        return ()
    pickup, carried = pair
    edges = tuple(e for e in schedule.fixed_connections if e.kind == 'common' and {e.a_node, e.b_node} == {'hv_plus', 'sense-hv-high'})
    if (pickup is None or carried is None or len(marked)!=1 or edges!=marked or
        (pickup.node_id, carried.node_id) != ('hv_plus', 'sense-hv-high') or
        (schedule.instances[pickup.instance_id].role, schedule.instances[carried.instance_id].role) != ('hv_bar', 'resistor')):
        return None
    return pair


def _stack_mates(pickup, carried, mount, turn):
    if mount.seat_id not in pickup.occupied_volume_ids or turn not in (mount.allowed_turns.value or ()):
        return False
    frame = _frame(mount.frame)
    a, b = pickup.wire_exit_mm.value, carried.wire_exit_mm.value
    u, v = pickup.outward_axis.value, carried.outward_axis.value
    if None in (frame, a, b, u, v):
        return None
    child = compose(frame, m.Frame(_ZERO, _TURNS[turn]))
    return (dist(a, frame.origin_mm)<=1.e-7 and dist(a, transform(child, b))<=1.e-7 and
            dist(_axis(child, v), tuple(-x for x in u))<=1.e-7)


def _plate_instances(inputs):
    mounts = _mounts(inputs)
    pending = {id: item.mount_ids.value for id, item in inputs.schedule.instances.items() if item.mount_ids.value}
    result = set()
    while pending:
        ready = {id for id, keys in pending.items() if all(
            mount.kind == 'plate' if parent is None else parent in result
            for parent, mount in (mounts[k] for k in keys))}
        if not ready:
            break
        result.update(ready)
        for id in ready:
            del pending[id]
    return result


def _lead_alternatives(inputs):
    from ._route_plan import direct_lead_admitted
    schedule=inputs.schedule
    alternatives={}
    for c in schedule.conductors.values():
        profile=c.profile_id.value
        if profile is None:
            continue
        a,b=c.a_landing_id,c.b_landing_id
        for lid,far in ((a,b),(b,a)):
            landing=schedule.landings[far]
            part=inputs.parts[schedule.instances[landing.instance_id].part_id.value]
            candidates={lead.profile_id.value for s in landing.choices.value or ()
                        if (lead:=part.lead_specs.get(s.terminal_id)) is not None
                        and lead.profile_id.value is not None}
            valid=tuple(p for p in sorted(candidates) if direct_lead_admitted(inputs,c,p,candidates))
            if valid:
                alternatives[lid]=valid
    return alternatives


def _exit_size(inputs, profiles, part, selected):
    lead=part.lead_specs.get(selected.terminal_id)
    profiles=(lead.profile_id.value,) if lead is not None else profiles
    minimum=inputs.rules.limits['bend_od_multiple'].value or 0.
    values=[]
    for id in profiles:
        wire=inputs.wire_profiles.get(id)
        if wire is None or None in (wire.od_mm.value,wire.od_tolerance_mm.value):
            return None
        diameter=wire.od_mm.value+wire.od_tolerance_mm.value
        factor=minimum if wire.bend_multiplier is None else max(minimum,wire.bend_multiplier.value or 0.)
        values.append((diameter/2.,diameter*factor))
    return None if not values else (min(v[0] for v in values),min(v[1] for v in values))


def _exit_radius(inputs, profiles, part, selected):
    size=_exit_size(inputs,profiles,part,selected)
    return None if size is None else size[0]


def _exit_behind(volume, point, axis):
    """Nominal exit-plane contact with a solid moving with its own terminal (K29h)."""
    return _extent(volume, axis)[1]+_volume_error(volume)<=_dot(point, axis)+1.e-6


def _clear_terminals(inputs, outputs, profiles, *, alternatives=None):
    """Certified intrinsic clashes are independent of how a plate-mounted part is posed."""
    plate = _plate_instances(inputs)
    schedule = inputs.schedule
    surplus = inputs.rules.limits['straight_surplus_mm'].value
    states = set(inputs.rules.assembly_states.value or ())
    passed = {w.mount_instance_id for w in inputs.rules.waypoints.values()}
    static = {}
    if alternatives is None:
        alternatives=_lead_alternatives(inputs)
    for lid in sorted(profiles):
        owner = schedule.landings[lid].instance_id
        extra=alternatives.get(lid,())
        choices = _options(inputs, lid, profiles[lid], outputs, alternatives=extra)
        if owner not in plate or owner in passed or surplus is None:
            yield lid, choices
            continue
        part = inputs.parts[schedule.instances[owner].part_id.value]
        if owner not in static:
            conditional = {v for t in part.terminals for o in t.options for v in o.occupied_volume_ids}
            solids = (v for v in part.volumes if v.kind in _HARD and v.id not in conditional)
            static[owner] = tuple((v, bounds(v)) for v in _placed(owner, solids, _IDENTITY, part.tolerance_mm.value or _ZERO)
                                  if states.intersection(v.states))
        available = []
        for selected, option in choices:
            point, axis, straight = option.wire_exit_mm.value, option.outward_axis.value, option.required_straight_mm.value
            allowed=option.allowed_profiles.value
            feasible=tuple(p for p in (*profiles[lid],*extra) if allowed is None or p in allowed)
            radius = _exit_radius(inputs, feasible, part, selected)
            if None not in (point, axis, straight, radius):
                line = m.Straight(point, _shift(point, axis, straight+surplus))
                box = bounds(line)
                tube = m.Tube(line, radius)
                if any(_aabb_gap(box, other)<=radius and not _exit_behind(v, point, axis)
                       and curve_gap(tube, v).hi < -1.e-6 for v, other in static[owner]):
                    continue
            available.append((selected, option))
        yield lid, available


def _assign(inputs, rng):
    holds.require_clear()
    schedule = inputs.schedule
    bids = sorted(schedule.branches)
    possible = {bid: rng.order(sorted(b.pair_candidates.value or ())) for bid, b in sorted(schedule.branches.items())}
    selected, used = {}, set()

    def choose_pair(index):
        if index == len(bids):
            return True
        bid = bids[index]
        b = schedule.branches[bid]
        for pair in possible[bid]:
            keys = tuple((b.fuse_instance_id, i, v) for i, v in enumerate(pair))
            if any(k in used for k in keys):
                continue
            used.update(keys)
            selected[bid] = pair
            if choose_pair(index+1):
                return True
            used.difference_update(keys)
        return False

    if not choose_pair(0):
        raise m.StartConstructionError('no compatible complete branch matching')
    outputs = {(b.fuse_instance_id, b.load_node_id): selected[id][1] for id, b in sorted(schedule.branches.items())}
    profiles = {}
    for c in (schedule.conductors[id] for id in sorted(schedule.conductors)):
        for id in (c.a_landing_id, c.b_landing_id):
            profiles.setdefault(id, []).append(c.profile_id.value)
    cleared=dict(_clear_terminals(inputs,outputs,profiles))
    options={}
    for lid,choices in cleared.items():
        owner=schedule.landings[lid].instance_id
        options[lid]=rng.order(((owner,s.terminal_id,s.slot),(s,o)) for s,o in choices)
    matching = _match(options, sorted(options, key=lambda id: (len(options[id]), id)))
    if matching is None:
        raise m.StartConstructionError('no compatible terminal stack matching')
    return matching, selected


def _aabb_gap(a, b):
    return _box_gap(a.lo_mm, a.hi_mm, b.lo_mm, b.hi_mm)


def _cardinal(frame):
    return all(sum(abs(x) for x in axis) == 1. and sum(x != 0 for x in axis) == 1 for axis in frame.basis)


def _shift(point, axis, distance):
    return tuple(p+distance*a for p, a in zip(point, axis))


def _placed(owner, definitions, frame, tolerance):
    for d in definitions:
        shape = _solid(d.solid)
        inflation = tolerance if d.inflate_mm is None else d.inflate_mm.value
        if shape is not None and inflation is not None and d.states.value is not None:
            yield m.PlacedVolume(f'{owner}:{d.id}', owner, d.kind, frame, shape, inflation, d.states.value, ())


class _Shape(NamedTuple):
    volume: m.PlacedVolume | None
    key: str
    owner: str
    kind: str
    lo: m.Vec3
    hi: m.Vec3
    grown_lo: m.Vec3
    grown_hi: m.Vec3
    exact: bool
    states: tuple[str, ...]
    wire: m.Tube | None = None
    lead_ends: frozenset[m.ID] = frozenset()


class _Port(NamedTuple):
    """One end of a required connection in its owner's frame; a loop reserve has no single axis."""
    owner: str
    point: m.Vec3
    axis: m.Vec3 | None
    relief: float
    bend: float
    radius: float


class _Reach(NamedTuple):
    goal: m.Vec3
    axis: m.Vec3 | None
    far_axis: m.Vec3 | None
    bend: float
    weight: float
    room: float | None
    lane: bool
    usb: bool


class _Pair(NamedTuple):
    lo: m.Vec3
    hi: m.Vec3
    other_lo: m.Vec3
    other_hi: m.Vec3
    need: float
    penalty: float | None
    solids: tuple[_Shape, _Shape] | None
    inflated_reserve: bool


def _reserve_gap(reserve, surface, normal):
    """Test a reserve at the exact face it rides with (K29); retain every other tolerance."""
    gap = _extent(reserve, normal)[0]-_extent(surface, normal)[1]
    if abs(gap)<=1.e-7:
        return m.IntervalBound(0., 0.)
    if gap>0.:
        component = next((i for i, axis in enumerate(surface.frame.basis)
                          if min(dist(axis, normal), dist(axis, tuple(-x for x in normal)))<=1.e-7), None)
        if component is not None:
            inflate = tuple(0. if i==component else t for i,t in enumerate(surface.inflate_mm))
            surface = m.PlacedVolume(surface.key, surface.owner, surface.kind, surface.frame, surface.solid, inflate, surface.states, ())
    return volume_gap(reserve, surface, inflated=True)


class _BatteryBound(NamedTuple):
    crossing: m.Vec3
    exits: tuple[m.Vec3, ...]
    room_mm: float


class _Option(NamedTuple):
    """One mount and turn for a part, with everything that does not depend on where it slides."""
    mount: str
    turn: int
    outline: tuple[m.Vec2, ...]
    base: m.Frame
    frame: m.Frame
    fixed: dict[int, float]
    mins: m.Vec2
    maxs: m.Vec2
    shapes: tuple[_Shape, ...]
    targets: tuple[tuple[tuple[_Reach, ...], ...], ...]
    window: tuple[m.Vec3, m.Vec3, m.Vec3, m.Vec3] | None
    support: m.Box | None
    pairs: list[_Pair]
    centre: m.Vec2 | None
    on_plate: bool
    plane_checks: tuple[tuple[m.Vec3, float], ...]
    bearing: tuple[_Shape, m.Vec3] | None
    unfused_bounds: tuple[_BatteryBound, ...]


# Ranking weights only. A proven violation is rejected separately and never traded against these.
_STUB_COST, _BEND_COST, _CROWD_COST, _LENGTH_COST, _OFFSET_COST = 400., 40., 6., 2000., 200.
# Length kept free on the unfused run, so that its router still has a choice of path.
_UNFUSED_SPARE = 20.
_HARD = (*_BODY, 'lug', 'fastener', 'mount_seat')
_MAX_LIFTS = 4
_MAX_REPAIR_LIFTS = 60


def _volume_shape(volume, kind):
    plain = bounds(m.PlacedVolume(volume.key, volume.owner, volume.kind, volume.frame, volume.solid, _ZERO, volume.states, ()))
    grown = bounds(volume)
    return _Shape(volume, volume.key, volume.owner, kind, plain.lo_mm, plain.hi_mm, grown.lo_mm, grown.hi_mm,
                  isinstance(volume.solid, m.Box) and _cardinal(volume.frame), volume.states)


def _tube_shape(owner, kind, a, b, radius):
    lo = tuple(min(x, y)-radius for x, y in zip(a, b))
    hi = tuple(max(x, y)+radius for x, y in zip(a, b))
    return _Shape(None, f'{owner}:{kind}', owner, kind, lo, hi, lo, hi, False, ())


def _box_gap(alo, ahi, blo, bhi):
    x = max(blo[0]-ahi[0], alo[0]-bhi[0])
    y = max(blo[1]-ahi[1], alo[1]-bhi[1])
    z = max(blo[2]-ahi[2], alo[2]-bhi[2])
    if x <= 0. and y <= 0. and z <= 0.:
        return max(x, y, z)
    return hypot(max(x, 0.), max(y, 0.), max(z, 0.))


def _turn_shortfall(away, axis, far_axis, bend):
    """How far two relieved ends are from admitting a path with no detour, in bend radii.

    Travel leaves along `axis` and arrives against `far_axis`. This ignores obstacles and
    longer ways round, so it ranks placements and never rejects one.
    """
    if not bend:
        return 0.
    ahead = _dot(away, axis)
    facing = _dot(axis, far_axis)
    if facing < -.999:
        lateral = hypot(*_shift(away, axis, -ahead))
        need = 2*bend if lateral >= 2*bend else 1.1*sqrt(lateral*(4*bend-lateral))
        return max(0., need-ahead)/bend
    if facing > .999:
        # Both ends look the same way, so the wire must double back whatever the spacing.
        return 1.+max(0., 2*bend-hypot(*_shift(away, axis, -ahead)))/bend
    # One right-angle turn leaves the third axis alone: an offset there needs two full bends or none.
    offset = hypot(*_shift(_shift(away, axis, -ahead), far_axis, -_dot(away, far_axis)))
    step = 0. if offset <= 1.e-6 else max(0., 2*bend-offset)
    return (max(0., bend-ahead)+max(0., bend+_dot(away, far_axis))+step)/bend


class _Construction:
    def __init__(self, inputs, rng, retries, pitch, *, placement=None, up_side=None):
        holds.require_clear()
        self.inputs, self.rng, self.retries, self.pitch = inputs, rng, retries, pitch
        self.poses, self.frames, self.obstacles = {}, {}, []
        enc, schedule, rules = inputs.enclosure, inputs.schedule, inputs.rules
        self.parts = {id: inputs.parts[item.part_id.value] for id, item in sorted(schedule.instances.items())}
        self.roles = {id: item.role for id, item in sorted(schedule.instances.items())}
        self.case = next(id for id, role in self.roles.items() if role == 'enclosure')
        self.mounts = _mounts(inputs)
        self.rail_tools = _rail_tool_zones(inputs)
        self.fanouts, plugs, self.nut_tools = _lead_zones(inputs)
        self.lead_zones = self.fanouts | plugs
        self.walls = {w.mount_id: w for _, w in sorted(enc.walls.items())}
        self.dynamic = tuple(id for id in self.parts if id not in enc.fixed_poses and id not in enc.hand_offs)
        self.plate_instances = _plate_instances(inputs)
        options = [(up, {id: tuple(k for k in sorted(schedule.instances[id].mount_ids.value or ())
                                   if k in self.mounts and _mount_allowed(inputs, id, up, k)) for id in self.dynamic})
                   for up in sorted(enc.worn_frames)]
        options = [(up, mounts) for up, mounts in options if all(mounts.values())]
        if not options:
            raise m.StartConstructionError('no legal worn orientation and mount combination')
        self.orientations=tuple(sorted(up for up,_ in options))
        if placement is None:
            if up_side is not None:
                options=tuple((up,mounts) for up,mounts in options if up==up_side)
                if not options:
                    raise m.StartConstructionError(f'{up_side}: no legal mount combination')
            self.up, self.choices = options[rng.integer(len(options))]
            self.assignments, self.branches = _assign(inputs, rng)
        else:
            self.up=placement.up_side
            self.choices=next(mounts for up,mounts in options if up==self.up)
            self.assignments={id:next((s,o) for s,o in _options(inputs,id) if s==selected)
                              for id,selected in sorted(placement.assignments.items())}
            self.branches=dict(placement.branch_pairs)
        self.worn = _frame(enc.worn_frames[self.up])
        self.limits = {k: rules.limits[k].value for k in ('body_nominal_gap_mm', 'body_inflated_gap_mm', 'floor_wall_margin_mm',
                                                          'straight_surplus_mm', 'wire_gap_mm', 'bend_od_multiple',
                                                          'unfused_battery_plus_mm', 'inner_wall_datum_allowance_mm')}
        self.closed = next(iter(rules.assembly_states.value or ()), None)
        self.clamped = {b.mount_instance_id for b in rules.bundles.values() if b.clamp_distance_mm is not None}
        self.anchored = _anchored(inputs)
        self.bound_turns = {}
        self._bind_stud_stack(placement)
        only = {id: mounts[0] for id, mounts in self.choices.items() if len(mounts) == 1}
        self.mated = _mated(inputs, only)
        self.guests = self._access_guests({id: self.mounts[mount][0] for id, mount in only.items()})
        self.clamp_spaces = {f'{id}:{key}' for id in self.clamped for service in self.parts[id].services
                             if service.kind == 'restraint' for key in service.reserve_ids}
        # Inner wall planes, as the axis they block, the direction of free space along it, and where they stand.
        self.planes = []
        for _, w in sorted(enc.walls.items()):
            f = _frame(w.inner_surface)
            if f is not None and _cardinal(f):
                axis = next(i for i, x in enumerate(f.basis[2]) if x)
                self.planes.append((axis, f.basis[2][axis], f.origin_mm[axis]))
        self.loops = {loop.gland_id: loop.reserve_id for _, loop in sorted(rules.loops.items())}
        self.static_reserves = {f'{id}:{v.id}' for id,part in self.parts.items() for v in part.volumes
                                if v.kind == 'reserve' and not any(v.id in svc.reserve_ids for svc in part.services)}
        self.static_reserves.update(f'{id}:{key}' for id,key in self.loops.items())
        self.occupants = {key: frozenset(f.value or ()) for key, f in sorted(rules.thermal.reserve_occupant_ids.items())}
        self.cooling = _cooling(inputs)
        self.thermal_host = {}
        for key, ids in self.occupants.items():
            host, _, local = key.partition(':')
            for id in sorted(ids):
                if id != host and host in self.parts:
                    self.thermal_host[id] = host, local
        if self.cooling is not None:
            host,fan,inlet,_,_ = self.cooling
            self.thermal_host[fan] = host,inlet.partition(':')[2]
        self.children = {}
        for id in self.dynamic:
            parents = {self.mounts[k][0] for k in self.choices[id]}
            if len(parents) == 1 and None not in parents:
                self.children.setdefault(parents.pop(), []).append(id)
        self.tool_reserves = {f'{id}:{r}' for id,part in self.parts.items() for svc in part.services
                              if svc.kind == 'tool' or svc.motion_id is not None for r in svc.reserve_ids}
        self.exterior_reserves = {f'{id}:{r}' for id,part in self.parts.items() for svc in part.services
                                  if svc.clear_to == 'exterior' for r in svc.reserve_ids}
        self._connect()
        self.unfused_glands = {gland.owner for _, gland in self.unfused}
        self.unfused_parts = self.unfused_glands | {fuse.owner for fuse,_ in self.unfused}
        self.unfused_parts.update(self.mounts[k][0] for fuse,_ in self.unfused for k in self.choices.get(fuse.owner, ()))
        self._volumes()
        self._fixed()
        self.crowded_floor = False
        if self.cell is not None:
            lo,hi = self.cell
            area = (hi[0]-lo[0])*(hi[1]-lo[1])
            for id,mounts in self.choices.items():
                if any(self.mounts[k][1].kind=='plate' for k in mounts):
                    footprint=self._footprint(self._shapes(id,_IDENTITY))
                    if footprint and (footprint[0][1]-footprint[0][0])*(footprint[1][1]-footprint[1][0])>=.10*area:
                        self.crowded_floor=True
                        break
        self.order = {id: i for i, id in enumerate(rng.order(self.dynamic))}

    def _bind_stud_stack(self, placement):
        self.stud = _stud_stack(self.inputs)
        if self.stud is None:
            raise m.StartConstructionError('invalid sense stack schedule')
        if not self.stud:
            return
        _,carried = self.stud
        self.stud_seats = self.choices[carried.instance_id]
        candidates = self._stud_candidates()
        if not candidates:
            raise m.StartConstructionError('sense stack has no clear matching seat')
        if placement is None:
            choice=candidates[self.rng.integer(len(candidates))]
        else:
            pickup,carried=self.stud
            p=placement.poses[carried.instance_id]
            choice=next((c for c in candidates if c==(p.mount_id,p.turn,self.assignments[pickup.id],
                                                      self.assignments[carried.id])),None)
            if choice is None:
                raise m.StartConstructionError('refinement parent has no matching sense-stack seat')
        self._take_stud(choice)

    def _stud_power(self,owner,occupied):
        return tuple(_placed(owner,(v for v in self.parts[owner].volumes if v.id in occupied and v.kind in _HARD),
                             _IDENTITY,_ZERO))

    def _stud_conflicts(self,key,turn,power):
        if not power:
            return frozenset()
        _,carried=self.stud
        _,mount=self.mounts[key]
        frame=compose(_frame(mount.frame),m.Frame(_ZERO,_TURNS[turn]))
        body=tuple(_placed(carried.instance_id,(v for v in self.parts[carried.instance_id].volumes if v.kind in _HARD),
                           frame,_ZERO))
        return frozenset(existing.key for existing in power if any(volume_gap(v,existing,inflated=False).hi<=0. for v in body))

    def _stud_candidates(self, *, avoid_power=True):
        pickup, carried = self.stud
        parent, id = pickup.instance_id, carried.instance_id
        landings = self.inputs.schedule.landings
        occupied = {v for lid, (_, op) in self.assignments.items() if landings[lid].instance_id == parent and lid!=pickup.id
                    for v in op.occupied_volume_ids}
        power=self._stud_power(parent,occupied) if avoid_power else ()
        used = {(landings[lid].instance_id, s.terminal_id, s.slot) for lid, (s, _) in self.assignments.items()
                if lid not in (pickup.id,carried.id)}
        exits = tuple((s, o) for s, o in _options(self.inputs, carried.id) if (id, s.terminal_id, s.slot) not in used)
        pickups = tuple((s, o) for s, o in _options(self.inputs, pickup.id) if (parent, s.terminal_id, s.slot) not in used)
        candidates = []
        for key in self.stud_seats:
            owner, mount = self.mounts[key]
            if owner != parent:
                continue
            for turn in mount.allowed_turns.value or ():
                for low in pickups:
                    for high in exits:
                        if _stack_mates(low[1], high[1], mount, turn) is not True:
                            continue
                        if self._stud_conflicts(key,turn,power):
                            continue
                        candidates.append((key, turn, low, high))
        return candidates

    def _take_stud(self, candidate):
        pickup,carried = self.stud
        id = carried.instance_id
        key,turn,low,high = candidate
        self.choices[id] = (key,)
        self.anchored.add(id)
        self.bound_turns[id] = turn
        self.assignments[pickup.id],self.assignments[carried.id] = low,high

    def _current_stud(self):
        a,b = self.stud
        child = b.instance_id
        return self.choices[child][0],self.bound_turns[child],self.assignments[a.id],self.assignments[b.id]

    def _access_guests(self, parents):
        """Who may stand in each access zone (K19): its owner's assembly, any it carries, and the fitting they hang on."""
        guests = {}
        for id, part in self.parts.items():
            carried = (id, *(child for child, parent in parents.items() if parent == id))
            names = {self.mated[i] for i in carried if i in self.mated}
            inside, root = {i for i, name in self.mated.items() if name in names}, id
            while root is not None and root not in self.inputs.rules.penetrations:
                root = parents.get(root)
            if root is not None:
                inside.add(root)
            for service in part.services:
                allowed = inside if service.kind in _ACCESS and not (service.kind == 'restraint' and id in self.clamped) else set()
                for v in service.reserve_ids:
                    key = f'{id}:{v}'
                    guests[key] = guests[key] & allowed if key in guests else allowed
        return guests

    def _connect(self):
        schedule, rules = self.inputs.schedule, self.inputs.rules
        self.ports = {id: [] for id in self.parts}
        self.links = {id: [] for id in self.parts}
        self.usb, self.unfused, self.approach = {}, {}, {}
        self.critical_ports = set()
        self.port_ends = {}
        self.fan_radii = {}
        self.landing_profiles = {}
        self.landing_wires = {}
        self.unfused_lengths = []
        surplus = self.limits['straight_surplus_mm'] or 0.
        limit = self.limits['unfused_battery_plus_mm']
        budget = inf if limit is None else limit-(self.limits['inner_wall_datum_allowance_mm'] or 0.)-_UNFUSED_SPARE
        for cid, c in sorted(schedule.conductors.items()):
            wire = self.inputs.wire_profiles.get(c.profile_id.value)
            od = 0. if wire is None else (wire.od_mm.value or 0.)+(wire.od_tolerance_mm.value or 0.)
            multiple = max(self.limits['bend_od_multiple'] or 0.,
                           (wire.bend_multiplier.value or 0.) if wire is not None and wire.bend_multiplier is not None else 0.)
            ends = []
            landing_owners = frozenset(schedule.landings[lid].instance_id for lid in (c.a_landing_id, c.b_landing_id))
            for lid in (c.a_landing_id, c.b_landing_id):
                selected,option = self.assignments[lid]
                owner = schedule.landings[lid].instance_id
                self.landing_profiles.setdefault(lid, []).append(c.profile_id.value)
                self.landing_wires[lid] = cid
                if None in (option.wire_exit_mm.value, option.outward_axis.value):
                    ends.append(None)
                    continue
                port = _Port(owner, option.wire_exit_mm.value, option.outward_axis.value,
                             (option.required_straight_mm.value or 0.)+surplus, multiple*od, od/2)
                ends.append(port)
                self.ports[owner].append(port)
                self.port_ends[port] = self.port_ends.get(port, landing_owners) & landing_owners
                if (self.cooling is not None and owner==self.cooling.fan and self.limits['straight_surplus_mm'] is not None
                        and option.required_straight_mm.value is not None):
                    if (radius := _exit_radius(self.inputs,(c.profile_id.value,),self.parts[owner],selected)) is not None:
                        self.fan_radii[port]=radius
            if c.role.value == 'usb' and None not in ends:
                self.usb[ends[0].owner], self.usb[ends[1].owner] = ends, ends[::-1]
            if None in ends:
                continue
            chain = [ends[0]]
            for wid in c.via.value or ():
                way = rules.waypoints[wid]
                station, axis = way.local_station_mm.value, way.local_axis.value
                if None in (station, axis):
                    continue
                gland = way.mount_instance_id
                inward = max(way.straight_before_mm.value or 0., way.straight_after_mm.value or 0.)+surplus
                self.ports[gland].append(_Port(gland, station, _Z, inward, multiple*od, od/2))
                for end in ends:
                    if self.roles[end.owner] in _EXTERNAL:
                        side = _Port(gland, station, (0., 0., -1.), inward, multiple*od, od/2)
                    elif gland in self.loops:
                        side = _Port(gland, self._loop_entry(gland, station, multiple*od, od/2), None, 0., 0., od/2)
                        self.approach[gland] = max(self.approach.get(gland, 0.), multiple*od)
                    else:
                        side = _Port(gland, station, _Z, inward, multiple*od, od/2)
                    self._link(end, side)
                    if c.role.value == 'battery_positive' and self.roles[end.owner] not in _EXTERNAL:
                        option = self.assignments[c.a_landing_id if end is ends[0] else c.b_landing_id][1]
                        self.unfused[end, side] = budget-end.relief-side.relief-(option.pre_exit_path_mm.value or 0.)
                        if c.splice_part_ids.value == ():
                            self.unfused_lengths.append((end,side,way,option.pre_exit_path_mm.value or 0.))
                            if wire is not None and wire.od_mm.value is not None and wire.od_tolerance_mm.value is not None:
                                self.critical_ports.add(end)
                chain = None
            if chain is not None:
                self._link(*ends)

    def _loop_solid(self, gland):
        solid = next((_solid(v.solid) for v in self.parts[gland].volumes if v.id == self.loops[gland]), None)
        return solid if isinstance(solid, m.Box) else None

    def _loop_entry(self, gland, station, bend, radius):
        """Where a wire enters its loop space: on the face towards the wall, two bends aside from the passage.

        The loop turns back beside the passage, so a space lying to one side can only be entered on that side.
        """
        solid = self._loop_solid(gland)
        if solid is None:
            return _ZERO
        entries = []
        for u, v in ((x/hypot(x, y), y/hypot(x, y)) for x in (-1, 0, 1) for y in (-1, 0, 1) if x or y):
            room = min(((hi if e > 0. else lo)-at)/e for e, at, lo, hi in zip((u, v), station, solid.lo_mm, solid.hi_mm) if e)
            if room >= 2*bend+radius:
                entries.append((station[0]+2*bend*u, station[1]+2*bend*v))
        if not entries:
            entries = [tuple((x+y)/2 for x, y in zip(solid.lo_mm[:2], solid.hi_mm))]
        return (*(sum(x)/len(entries) for x in zip(*entries)), solid.lo_mm[2])

    def _link(self, a, b):
        self.links[a.owner].append((a, b))
        self.links[b.owner].append((b, a))

    def _volumes(self):
        self.definitions = {}
        self.active_seats = set()
        seats = {(owner or self.case, mount.seat_id) for owner, mount in self.mounts.values()}
        for id, part in self.parts.items():
            conditional = {v for t in part.terminals for o in t.options for v in o.occupied_volume_ids}
            used = {v for lid, (_, option) in self.assignments.items() if self.inputs.schedule.landings[lid].instance_id == id
                    for v in option.occupied_volume_ids}
            self.definitions[id] = tuple(v for v in part.volumes
                                         if (v.kind in (*_HARD, 'reserve') or f'{id}:{v.id}' in self.fanouts)
                                         and (v.id not in conditional or v.id in used))
            self.active_seats.update((id, v.id) for v in self.definitions[id] if (id, v.id) in seats and _solid(v.solid) is not None)

    def _fixed(self):
        enc = self.inputs.enclosure
        self.cell = None
        lid_top = None
        shell = enc.fixed_poses.get(self.case)
        if shell is not None and shell.space == 'enclosure' and (frame := _frame(shell.frame)) is not None:
            definitions = (*enc.base_free_cells, *enc.lid_free_cells)
            cells = [bounds(c) for c in _placed(self.case, definitions, frame, _ZERO)]
            lid_top = max((_extent(c, _Z)[1] for c in _placed(self.case, enc.lid_free_cells, frame, _ZERO)), default=None)
            if cells and len(cells) == len(definitions):
                self.cell = (tuple(min(b.lo_mm[i] for b in cells) for i in range(3)),
                             tuple(max(b.hi_mm[i] for b in cells) for i in range(3)))
        self.inner_planes = tuple(_inner_planes(enc, lid_top))
        shells = {v.id: v for v in self.definitions[self.case]}
        self.wall_shells = []
        for wall in self.walls.values():
            frame = _frame(wall.inner_surface)
            measured = wall.thickness_mm.value
            thickness = measured[1] if measured is not None else wall.exterior_scenario_mm.value
            if frame is None or thickness is None:
                continue
            for key in wall.shell_volume_ids.value or ():
                v = shells.get(key)
                if v is None or self.closed not in (v.states.value or ()) or not isinstance(raw := _solid(v.solid), m.Box):
                    continue
                solid = m.Box((*raw.lo_mm[:2], raw.lo_mm[2]*thickness), (*raw.hi_mm[:2], raw.hi_mm[2]*thickness))
                inflate = (v.inflate_mm.value if v.inflate_mm is not None else None) or self.parts[self.case].tolerance_mm.value
                if inflate is not None:
                    self.wall_shells.append(_volume_shape(m.PlacedVolume(f'{self.case}:{key}', self.case, v.kind, frame,
                                                           solid, inflate, v.states.value, ()), 'body'))
        walls = {v for _, w in sorted(enc.walls.items()) for v in w.shell_volume_ids.value or ()}
        for id, fixed in sorted(enc.fixed_poses.items()):
            frame = _frame(fixed.frame)
            if frame is None or fixed.space == 'worn' and self.worn is None:
                continue
            self.frames[id] = compose(self.worn, frame) if fixed.space == 'worn' else frame
            # Wall shells are thickness templates that only the scene can place; the free cells stand in for them.
            self.obstacles.extend(s for s in self._shapes(id, self.frames[id])
                                  if id != self.case or s.volume is not None and s.key.partition(':')[2] not in walls)
        self.reserves = {h.reserve_id: next((v.owner_id for v in enc.worn_keepouts if v.id == h.reserve_id), None)
                         for _, h in sorted(enc.hand_offs.items())}
        self.facing = {}
        for id, h in sorted(enc.hand_offs.items()):
            gland = self.reserves[h.reserve_id]
            if h.position_mm.value is not None and gland in self.choices and len(self.choices[gland]) == 1:
                base = self._mount_frame(self.choices[gland][0])
                if base is not None:
                    self.frames[id] = m.Frame(h.position_mm.value, base.basis)
                    self.facing[gland] = id

    def _shapes(self, id, frame, wall=None):
        shapes = []
        boundary = None
        if wall is not None and id in self.inputs.rules.penetrations:
            inner = _frame(wall.inner_surface)
            measured = wall.thickness_mm.value
            thickness = measured[1] if measured is not None else wall.exterior_scenario_mm.value
            if inner is not None and thickness is not None:
                n = inner.basis[2]
                boundary = n, _dot(inner.origin_mm,n)-thickness
        for v in _placed(id, self.definitions[id], frame, self.parts[id].tolerance_mm.value or _ZERO):
            if boundary is not None and v.kind == 'reserve':
                n, at = boundary
                edge = _extent(v,n)[1]
                if v.key in self.exterior_reserves or edge<=_dot(frame.origin_mm,n)+1.e-7:
                    placed = m.Frame(_shift(frame.origin_mm,n,at-edge),frame.basis)
                    v = m.PlacedVolume(v.key,v.owner,v.kind,placed,v.solid,v.inflate_mm,v.states,())
            kind = 'body' if v.kind in _BODY else {
                'reserve': 'reserve', 'mount_seat': 'seat', 'bundle_lane': 'wire-lane',
            }.get(v.kind, 'part')
            if self.loops.get(id) == v.key.partition(':')[2]:
                kind = 'loop'
            shapes.append(_volume_shape(v, kind))
        if id in self.approach and (solid := self._loop_solid(id)) is not None:
            # The members come round the loop space to its wall side, so other parts had better leave a bend's room.
            room = self.approach[id]
            a = transform(frame, (solid.lo_mm[0]-room, solid.lo_mm[1]-room, 0.))
            b = transform(frame, _shift(solid.hi_mm, (1., 1., 1.), room))
            shapes.append(_tube_shape(id, 'approach', a, b, 0.))
        gap = self.limits['wire_gap_mm'] or 0.
        for port in self.ports[id]:
            point, axis = transform(frame, port.point), _axis(frame, port.axis)
            head = _shift(point, axis, port.relief)
            ends = self.port_ends.get(port, frozenset())
            if port in self.critical_ports:
                wire = m.Tube(m.Straight(point,head),port.radius)
                shape = _tube_shape(id, 'stub', point, head, port.radius)
                shapes.append(shape._replace(key=f'{id}:unfused-straight', wire=wire, lead_ends=ends))
            else:
                shapes.append(_tube_shape(id, 'stub', point, head, port.radius+gap)._replace(lead_ends=ends))
            if id not in self.loops:
                shape = _tube_shape(id, 'bend', head, _shift(head, axis, port.bend), port.radius+gap)
                shapes.append(shape._replace(lead_ends=ends))
        return tuple(shapes)

    def _mount_frame(self, mount):
        parent, defn = self.mounts[mount]
        f = _frame(defn.frame)
        return f if f is None or parent is None else compose(self.frames[parent], f)

    def _at(self, id, mount, turn):
        frame = self._mount_frame(mount)
        if frame is None:
            return None
        pen, wall = self.inputs.rules.penetrations.get(id), self.walls.get(mount)
        thickness = wall.thickness_mm.value if wall is not None else None
        z = -thickness[0] if pen is not None and pen.bearing_face.value == 'outer' and thickness else 0.
        return compose(frame, m.Frame((0., 0., z), _TURNS[turn]))

    def _level(self, port):
        """World Z of an unplaced port when every mount above it slides horizontally."""
        id, chain = port.owner, []
        while id is not None and id not in self.frames:
            choices = self.choices.get(id, ())
            if len(choices) != 1 or len(chain) > len(self.parts):
                return None
            parent, definition = self.mounts[choices[0]]
            local = _frame(definition.frame)
            if local is None or abs(local.basis[2][2]) != 1.:
                return None
            chain.append(local)
            id = parent
        frame = self.frames.get(id, _IDENTITY)
        if abs(frame.basis[2][2]) != 1.:
            return None
        for local in reversed(chain):
            frame = compose(frame, local)
        return transform(frame, port.point)[2]

    def _alignment(self, id, frame, base):
        """In-plane coordinates that would let the USB lead run straight; a preference, since it may bend."""
        if id not in self.usb:
            return {}
        mine, far = self.usb[id]
        point, axis = transform(frame, mine.point), _axis(frame, mine.axis)
        if far.owner in self.frames:
            target = self.frames[far.owner]
            if dist(axis, _axis(target, tuple(-x for x in far.axis))) > 1.e-9 or sum(x != 0. for x in axis) != 1:
                return {}
            centre = transform(target, far.point)
            equations = tuple((i, centre[i]) for i in range(3) if axis[i] == 0.)
        else:
            level = self._level(far)
            if level is None or axis[2] != 0.:
                return {}
            equations = ((2, level),)
        fixed = {}
        for i, value in equations:
            coefficient = tuple(column[i] for column in base.basis[:2])
            if coefficient.count(0.) == 1:
                j = int(coefficient[0] == 0.)
                fixed[j] = (value-point[i])/coefficient[j]
        return fixed

    def _mate(self, id, frame):
        """Nearest frame for the far end of this part's lead that keeps it straight, once this part is at `frame`."""
        mine, far = self.usb[id]
        if self._level(far) is None:
            return None
        point, axis = transform(frame, mine.point), _axis(frame, mine.axis)
        for basis in _TURNS:
            turned = m.Frame(_ZERO, basis)
            if dist(_axis(turned, far.axis), tuple(-x for x in axis)) <= 1.e-9:
                end = _shift(point, axis, mine.relief+far.relief)
                return m.Frame(_sub(end, transform(turned, far.point)), basis)
        return None

    def _host_window(self, id, frame):
        """Where a child's USB lead would run straight to its panel, and the area this host offers the child."""
        for child in self.children.get(id, ()):
            if child not in self.usb or self.usb[child][1].owner not in self.frames:
                continue
            panel = self.usb[child][1].owner
            mate = self._mate(panel, self.frames[panel])
            definition = self.mounts[self.choices[child][0]][1]
            local, outline = _frame(definition.frame), definition.support_outline.value
            if mate is None or local is None or not outline:
                continue
            corners = [transform(compose(frame, local), (*uv, 0.)) for uv in outline]
            inward = _axis(self.frames[panel], self.usb[child][1].axis)
            return (mate.origin_mm, inward, tuple(map(min, zip(*corners))), tuple(map(max, zip(*corners))))
        return None

    def _turn_ok(self, id, frame):
        for c in self.inputs.rules.thermal.orientation_checks:
            axis, relation, maximum = c.local_axis.value, c.worn_relation.value, c.max_deviation_rad.value
            if c.instance_id != id or self.worn is None or None in (axis, relation, maximum):
                continue
            a, b = _axis(frame, axis), self.worn.basis[1]
            v = max(-1., min(1., _dot(a, b)/(hypot(*a)*hypot(*b))))
            angle = {'parallel': acos(v), 'antiparallel': acos(-v), 'collinear': acos(abs(v)),
                     'perpendicular': asin(abs(v))}[relation]
            if angle > maximum:
                return False
        cool = self.cooling
        if cool is not None and id==cool.host and self.worn is not None and cool.channels is not None:
            relation = next((c.worn_relation.value for c in self.inputs.rules.thermal.orientation_checks
                             if c.instance_id==cool.fan and c.worn_relation.value in ('parallel','antiparallel')),None)
            if relation is not None:
                axis = self.worn.basis[1]
                if relation=='antiparallel':
                    axis = tuple(-x for x in axis)
                if not _parallel(axis,_axis(frame,cool.channels)):
                    return False
                shape = self._shapes(id,frame)
                inlet = next((v.volume for v in shape if v.key==cool.inlet),None)
                target = _volume_midpoint((v.volume for v in shape if v.kind=='body'),axis)
                if inlet is not None and target is not None and _extent(inlet,axis)[0]>=target:
                    return False
        return True

    def _fan_planes(self, id, frame, shapes):
        cool = self.cooling
        if cool is None or id!=cool.fan:
            return ()
        inlet = next((s.volume for s in self.obstacles if s.key==cool.inlet),None)
        bodies = tuple(s.volume for s in shapes if s.volume is not None and s.volume.kind=='body')
        if inlet is None or not bodies:
            return ()
        normals = inlet.frame.basis
        directions = (*normals,*(tuple(-x for x in n) for n in normals))
        checks = tuple((n,_extent(inlet,n)[1]-max(_extent(v,n)[1] for v in bodies)+1.e-7) for n in directions)
        if cool.channels is not None and cool.flow is not None:
            axis = _axis(frame,cool.flow)
            if not _parallel(axis,_axis(self.frames[cool.host],cool.channels)):
                return None
            target = _volume_midpoint((s.volume for s in self.obstacles
                                       if s.owner==cool.host and s.volume is not None and s.volume.kind=='body'),axis)
            if target is not None:
                checks += ((axis,target-_volume_midpoint(bodies,axis)-1.e-7),)
            axial = next((n for n in normals if abs(_dot(n,axis))>=1.-1.e-10),None)
            if axial is not None:
                sides = tuple(n for n in normals if abs(_dot(n,axis))<1.e-10)
                spans = tuple((min(_extent(v,n)[0] for v in bodies),max(_extent(v,n)[1] for v in bodies))
                              for n in sides)
                outside = _dot(_support(inlet,True)(tuple(-x for x in axis)),axis)
                for port in self.ports[id]:
                    known = self.fan_radii.get(port)
                    if known is None or _dot(axis,_axis(frame,port.axis))>-1.+1.e-10:
                        continue
                    point = transform(frame,port.point)
                    if all(a<=_dot(point,n)<=b for n,(a,b) in zip(sides,spans)):
                        # A lead leaving the supported fan backwards needs its round end
                        # outside the air space, even when the fan itself fits within it.
                        checks += ((axis,outside-_dot(point,axis)-known+1.e-7),)
        return checks

    @staticmethod
    def _clip_plane_window(base, mins, maxs, planes):
        lo,hi = list(mins),list(maxs)
        for axis,room in planes:
            projected = tuple(_dot(axis,v) for v in base.basis[:2])
            free = [i for i,x in enumerate(projected) if abs(x)>1.e-9]
            if not free and room<0.:
                return None
            if len(free)==1:
                i = free[0]
                value = projected[i]
                if value>0.:
                    hi[i] = min(hi[i],room/value)
                else:
                    lo[i] = max(lo[i],room/value)
        return tuple(lo),tuple(hi)

    def _unfused_bounds(self, id, frame):
        """An exact-wall chord lower bound, also usable when a rail carries a pinned holder."""
        limit = self.limits['unfused_battery_plus_mm']
        surplus = self.limits['straight_surplus_mm']
        if limit is None or surplus is None:
            return ()
        limit = min(178.,limit)-(self.limits['inner_wall_datum_allowance_mm'] or 0.)
        result = []
        for port, gland, waypoint, preexit in self.unfused_lengths:
            pose = self.poses.get(gland.owner)
            if pose is None or (wall := self.walls.get(pose.mount_id)) is None:
                continue
            if port.owner==id:
                frames = (frame,)
            elif port.owner in self.anchored and port.owner in self.children.get(id, ()):
                mount = self.mounts[self.choices[port.owner][0]][1]
                base = _frame(mount.frame)
                if base is None:
                    continue
                frames = tuple(compose(compose(frame,base),m.Frame(_ZERO,_TURNS[k]))
                               for k in mount.allowed_turns.value or ())
            else:
                continue
            surface = _frame(wall.inner_surface)
            axis = waypoint.local_axis.value
            before,after = waypoint.straight_before_mm.value,waypoint.straight_after_mm.value
            if None in (surface,axis,before,after) or not frames:
                continue
            resolved = self.frames[gland.owner]
            normal = surface.basis[2]
            along = _axis(resolved,axis)
            reverse = tuple(-x for x in normal)
            if along==reverse:
                before,after = after,before
            elif along!=normal:
                continue
            centre = transform(resolved,waypoint.local_station_mm.value)
            h = _dot(_sub(centre,surface.origin_mm),normal)
            if -after-surplus<=h<=before+surplus:
                exits = tuple(transform(f,port.point) for f in frames)
                result.append(_BatteryBound(_shift(centre,normal,-h),exits,limit-preexit))
        return tuple(result)

    def _targets(self, id, frame):
        """Connections from this part, and from parts that can only sit on it, to what is already placed."""
        groups = [(self._reach(id, frame, True),)]
        for child in self.children.get(id, ()):
            definition = self.mounts[self.choices[child][0]][1]
            mount = _frame(definition.frame)
            if mount is None:
                continue
            if self._rides(definition):
                middle = self._middle(child, definition)
                groups.append(tuple(self._reach(child, compose(frame, compose(mount, m.Frame((*middle, 0.), _TURNS[turn]))), True)
                                    for turn in sorted(definition.allowed_turns.value or (0,))))
            else:
                groups.append((self._reach(child, compose(frame, mount), False),))
        return tuple(g for g in groups if any(g))

    @staticmethod
    def _rides(definition):
        """A point or rail mount leaves the host's position almost entirely in charge of the rider's."""
        return len(definition.support_outline.value or ()) in (1, 2)

    def _middle(self, id, definition):
        outline = definition.support_outline.value
        return (0., 0.) if id in self.anchored else tuple((x+y)/2 for x, y in zip(outline[0], outline[-1]))

    def _riders(self, id, frame):
        """Solids that must ride on this part, kept as look-ahead only until they are placed themselves."""
        found = []
        for child in self.children.get(id, ()):
            definition = self.mounts[self.choices[child][0]][1]
            mount = _frame(definition.frame)
            if mount is None or not self._rides(definition) or child in self.frames:
                continue
            turn = min(definition.allowed_turns.value or (0,))
            own = compose(frame, compose(mount, m.Frame((*self._middle(child, definition), 0.), _TURNS[turn])))
            found.extend(s._replace(volume=None, kind='stub') for s in self._shapes(child, own) if s.volume is not None)
            found.extend(self._riders(child, own))
        return found

    def _reach(self, id, frame, posed):
        result = []
        for mine, far in self.links[id]:
            if far.owner not in self.frames:
                continue
            other = self.frames[far.owner]
            point = transform(frame, mine.point if posed else _ZERO)
            goal = transform(other, far.point)
            axis = _axis(frame, mine.axis) if posed and mine.axis is not None else None
            far_axis = None if far.axis is None else _axis(other, far.axis)
            if axis is not None:
                point = _shift(point, axis, mine.relief)
            if far_axis is not None:
                goal = _shift(goal, far_axis, far.relief)
            result.append(_Reach(_sub(goal, point), axis, far_axis, mine.bend, mine.bend/8, self.unfused.get((mine, far)),
                                 self.facing.get(id) == far.owner, id in self.usb and self.usb[id][1] == far))
        return tuple(result)

    def _travel(self, reach, moved):
        cost = 0.
        for goal, axis, far_axis, bend, weight, room, lane, usb in reach:
            away = _sub(goal, moved)
            if lane:
                # A passage turned half round makes its leads cross between it and the cable landing.
                cost += _BEND_COST*hypot(*_shift(away, axis, -_dot(away, axis)))
            if usb and axis is not None and (_dot(axis, far_axis) > -.999 or hypot(*_shift(away, axis, -_dot(away, axis))) > 1.e-6):
                cost += _OFFSET_COST
            length = abs(away[0])+abs(away[1])+abs(away[2])
            short = _turn_shortfall(away, axis, far_axis, bend) if axis is not None and far_axis is not None else 0.
            if room is not None:
                cost += length+_LENGTH_COST*(short+max(0., length-room)/20.)
            # A detour costs space in proportion to the bend radius that has to fit in it.
            cost += _BEND_COST*min(short, 2.)*bend/15
        return cost

    def _pairs(self, id, mount, shapes, base, mins, maxs):
        """Everything this part could meet from any position its mount and window allow."""
        parent, definition = self.mounts[mount]
        seat = f'{parent or self.case}:{definition.seat_id}'
        corners = [tuple(u*x+v*y for x, y in zip(*base.basis[:2])) for u in (mins[0], maxs[0]) for v in (mins[1], maxs[1])]
        low, high = tuple(map(min, zip(*corners))), tuple(map(max, zip(*corners)))
        widest = max(self.limits['body_nominal_gap_mm'] or 0., self.limits['body_inflated_gap_mm'] or 0.)
        obstacles = [o for o in self.obstacles if o.owner != id and o.key != seat]
        ancestors = set(_mount_ancestors(self.poses, mount)) if self.rail_tools else ()
        plate = _root_kind(self.mounts,self.poses,mount)=='plate'
        pairs = []
        for s in shapes:
            x0, y0, z0 = (a+b-widest for a, b in zip(s.grown_lo, low))
            x1, y1, z1 = (a+b+widest for a, b in zip(s.grown_hi, high))
            for o in obstacles:
                clamp = s.key in self.clamp_spaces or o.key in self.clamp_spaces
                if not clamp and o.owner in self.mated and self.mated[o.owner] == self.mated.get(s.owner):
                    continue
                if o.owner in self.guests.get(s.key, ()) or s.owner in self.guests.get(o.key, ()):
                    continue
                if s.volume is None and o.volume is None and s.owner in self.usb and self.usb[s.owner][1].owner == o.owner:
                    continue
                lo, hi = o.grown_lo, o.grown_hi
                if lo[0] > x1 or hi[0] < x0 or lo[1] > y1 or hi[1] < y0 or lo[2] > z1 or hi[2] < z0:
                    continue
                kinds = {s.kind, o.kind}
                if s.volume is not None and o.volume is not None and 'wire-lane' in kinds:
                    continue
                if (self.lead_zones.get(s.key) in o.lead_ends or self.lead_zones.get(o.key) in s.lead_ends or
                    o.kind == 'stub' and o.owner in o.lead_ends and self.nut_tools.get(s.key) == o.owner or
                    s.kind == 'stub' and s.owner in s.lead_ends and self.nut_tools.get(o.key) == s.owner):
                    continue
                if (s.kind in ('body', 'part', 'seat') and o.key in self.rail_tools and o.owner in ancestors or
                    o.kind in ('body', 'part', 'seat') and s.key in self.rail_tools and o.owner in self.poses
                    and id in _mount_ancestors(self.poses, self.poses[o.owner].mount_id)):
                    continue
                solids = None
                if o.owner == self.case and id in self.inputs.rules.penetrations and s.kind not in ('loop','stub','bend'):
                    continue
                if (s.wire is not None and o.volume is not None and o.kind in ('body','part','seat') or
                        o.wire is not None and s.volume is not None and s.kind in ('body','part','seat')):
                    if s.wire is not None:
                        foreign = self.poses.get(o.owner)
                        stands = foreign is not None and _root_kind(self.mounts,self.poses,foreign.mount_id)=='plate'
                        solid = o
                    else:
                        stands,solid = plate,s
                    if not stands or self.closed not in solid.states:
                        continue
                    need,solids,penalty=0.,(s,o),None
                elif s.volume is not None and o.volume is not None:
                    if clamp:
                        if self.closed not in s.states or self.closed not in o.states:
                            continue
                    elif not any(state in o.states for state in s.states):
                        continue
                    if kinds <= {'body', 'part', 'seat'}:
                        # A foreign seat is as solid as its owner's body, except the enclosure's own; two seats may share a face.
                        mere = 'part' in kinds or kinds == {'seat'} or o.owner == self.case and o.kind == 'seat'
                        need = 0. if mere else self.limits['body_nominal_gap_mm'] or 0.
                        solids, penalty = (s, o), None
                    elif 'loop' in kinds and kinds <= {'loop', 'reserve'}:
                        need, penalty = 0., _STUB_COST
                    elif kinds == {'reserve'}:
                        continue
                    elif o.owner == self.case and s.kind == 'reserve' and s.key not in self.static_reserves:
                        # Some service space is only needed once the lid is open, so this ranks and does not reject.
                        need, penalty = 0., _STUB_COST
                    else:
                        reserve, solid = (s, o) if s.kind in ('reserve', 'loop') else (o, s)
                        if solid.owner in self.occupants.get(reserve.key, ()):
                            continue
                        need, solids, penalty = 0., (s, o), None
                elif 'approach' in kinds:
                    if self.case in (s.owner, o.owner) or not kinds & {'body', 'reserve', 'loop'}:
                        continue
                    need, penalty = 0., _BEND_COST
                else:
                    need = 0.
                    penalty = (_STUB_COST if 'bend' not in kinds else _CROWD_COST if kinds == {'bend'} else
                               _BEND_COST if 'stub' in kinds else 3*_BEND_COST)
                inflated_reserve = solids is not None and (s.key in self.static_reserves or o.key in self.static_reserves)
                pairs.append(_Pair(s.lo,s.hi,o.lo,o.hi,need,penalty,solids,inflated_reserve))
        pairs.sort(key=lambda p: p.penalty is not None)
        return pairs

    def _violates(self, pair, moved):
        """A proven separation violation; a box test decides only when both boxes are exact."""
        s, o = pair.solids
        volumes = None
        if s.wire is not None or o.wire is not None:
            if all(x.exact if x.wire is None else
                   sum(a!=b for a,b in zip(x.wire.piece.a_mm,x.wire.piece.b_mm))<=1 for x in (s,o)):
                r = 0. if s.wire is None else s.wire.radius_mm
                t = 0. if o.wire is None else o.wire.radius_mm
                lo,hi = (s.grown_lo,s.grown_hi) if s.wire is None else (s.lo,s.hi)
                ol,oh = (o.grown_lo,o.grown_hi) if o.wire is None else (o.lo,o.hi)
                limit = r+t+pair.need-1.e-6
                if limit>0.:
                    return sum(max(0.,a+t-b+r-d,c+r+d-e+t)**2
                               for a,b,c,e,d in zip(ol,hi,lo,oh,moved)) < limit**2
                return False
            if s.wire is not None:
                wire, solid = s.wire, o.wire or o.volume
                piece = m.Straight(tuple(x+d for x,d in zip(wire.piece.a_mm,moved)),
                                   tuple(x+d for x,d in zip(wire.piece.b_mm,moved)))
                wire = m.Tube(piece,wire.radius_mm)
            else:
                wire, solid = o.wire, s.volume
                frame = m.Frame(tuple(x+d for x,d in zip(solid.frame.origin_mm,moved)),solid.frame.basis)
                solid = m.PlacedVolume(solid.key,solid.owner,solid.kind,frame,solid.solid,solid.inflate_mm,solid.states,())
            return curve_gap(wire,solid).hi < pair.need-1.e-6
        checks = [(pair.inflated_reserve, pair.need)]
        touching = pair.inflated_reserve or pair.need > 0. or s.kind == o.kind == 'seat'
        if pair.need > 0.:
            checks.append((True, self.limits['body_inflated_gap_mm'] or 0.))
        for grown, need in checks:
            a = (s.grown_lo, s.grown_hi) if grown else (s.lo, s.hi)
            b = (o.grown_lo, o.grown_hi) if grown else (o.lo, o.hi)
            gap = _box_gap(tuple(map(sum, zip(a[0], moved))), tuple(map(sum, zip(a[1], moved))), *b)
            if gap > need or gap == need and touching:
                continue
            if not (s.exact and o.exact):
                if volumes is None:
                    v = s.volume
                    frame = m.Frame(tuple(map(sum, zip(v.frame.origin_mm, moved))), v.frame.basis)
                    volumes = m.PlacedVolume(v.key, v.owner, v.kind, frame, v.solid, v.inflate_mm, v.states, ()), o.volume
                gap = volume_gap(*volumes, inflated=grown).hi
                if gap > need or gap == need and touching:
                    continue
            return True
        return False

    def _within(self, s, moved, on_plate, fitting):
        """Nominal containment, and the wall clearances the gap and margin rules ask of each kind of solid.

        The extent of any convex solid along an axis is exact, so these comparisons prove what they reject.
        """
        if (s.volume is None or self.closed in s.states) and any(
                l+d < lo or h+d > hi for l, h, d, lo, hi in zip(s.lo, s.hi, moved, *self.cell)):
            return False
        if fitting or s.kind not in ('body', 'seat', 'part'):
            return True
        nominal = self.limits['body_nominal_gap_mm'] or 0.
        grown = (self.limits['floor_wall_margin_mm'] if on_plate and s.kind == 'body' else self.limits['body_inflated_gap_mm']) or 0.
        for axis, free, at in self.planes:
            plain = s.lo[axis]+moved[axis]-at if free > 0. else at-s.hi[axis]-moved[axis]
            wide = s.grown_lo[axis]+moved[axis]-at if free > 0. else at-s.grown_hi[axis]-moved[axis]
            if plain <= 0. or s.kind != 'part' and (plain < nominal or wide < grown):
                return False
        return True

    def _reserve_surface_hit(self, shape, moved, bearing):
        if bearing is None or shape.kind not in ('reserve', 'loop') or shape.key in self.tool_reserves:
            return False
        surface, normal = bearing
        reserve = shape.volume
        if not any(state in surface.states for state in shape.states):
            return False
        lo = tuple(x+d for x,d in zip(shape.grown_lo, moved))
        hi = tuple(x+d for x,d in zip(shape.grown_hi, moved))
        if _box_gap(lo,hi,surface.grown_lo,surface.grown_hi)>0.:
            return False
        frame = m.Frame(tuple(x+d for x,d in zip(reserve.frame.origin_mm,moved)),reserve.frame.basis)
        local = m.PlacedVolume(reserve.key,reserve.owner,reserve.kind,frame,reserve.solid,reserve.inflate_mm,reserve.states,())
        return _reserve_gap(local,surface.volume,normal).hi<0.

    def _shell_gap_hit(self, shape, moved, limit, own_face=None):
        if limit is None or not self.wall_shells:
            return False
        lo = tuple(x+d for x,d in zip(shape.grown_lo, moved))
        hi = tuple(x+d for x,d in zip(shape.grown_hi, moved))
        current = None
        for wall in self.wall_shells:
            if wall is own_face or not any(state in wall.states for state in shape.states):
                continue
            if _box_gap(lo, hi, wall.grown_lo, wall.grown_hi)>=limit:
                continue
            if shape.exact and wall.exact:
                return True
            if current is None:
                source = shape.volume
                frame = m.Frame(tuple(x+d for x,d in zip(source.frame.origin_mm, moved)), source.frame.basis)
                current = m.PlacedVolume(source.key, source.owner, source.kind, frame, source.solid, source.inflate_mm, source.states, ())
            if volume_gap(current, wall.volume, inflated=True).hi<limit:
                return True
        return False

    def _footprint(self, shapes):
        solids = tuple(s for s in shapes if s.kind in ('body','part') or s.key in self.static_reserves)
        return tuple((min(s.lo[i] for s in solids),max(s.hi[i] for s in solids)) for i in range(2)) if solids else ()

    def _position_cost(self, id, option, moved):
        """Cost and proofs that depend only on this part, not its neighbours."""
        inside = self.cell is not None and self.roles[id] not in _EXTERNAL
        fitting = id in self.inputs.rules.penetrations
        if any(_dot(moved, normal) > room for normal, room in option.plane_checks):
            return inf
        for bound in option.unfused_bounds:
            if not any(dist(tuple(x+d for x,d in zip(p,moved)),bound.crossing)<=bound.room_mm+1.e-7 for p in bound.exits):
                return inf
        cost = 0.
        if option.support is not None:
            for s in option.shapes:
                if s.kind == 'body' and any(l+d < lo or h+d > hi for i, (l, h, d, lo, hi) in enumerate(
                        zip(s.lo, s.hi, moved, option.support.lo_mm, option.support.hi_mm)) if option.base.basis[2][i] == 0.):
                    return inf
        if inside:
            for s in option.shapes:
                if self._reserve_surface_hit(s,moved,option.bearing):
                    return inf
                if s.key in self.static_reserves and self._shell_gap_hit(
                        s,moved,0.,option.bearing[0] if option.bearing is not None else None):
                    return inf
                if s.kind == 'approach' or fitting and (
                        s.kind in ('reserve', 'seat', 'part', 'stub') or s.kind == 'body' and s.volume.kind == 'flange'):
                    continue
                if option.on_plate and s.kind == 'body' and self.closed in s.states and self._shell_gap_hit(
                        s,moved,self.limits['floor_wall_margin_mm']):
                    return inf
                if not self._within(s, moved, option.on_plate, fitting):
                    if s.volume is not None and s.kind != 'reserve':
                        return inf
                    # With no room for the first quarter turn before a wall there is no exit at all.
                    cost += _STUB_COST
        if option.window is not None:
            goal, inward, lo, hi = option.window
            for g, a, l, h, d in zip(goal, inward, lo, hi, moved):
                if a == 0. and l != h and not l+d <= g <= h+d or a > 0. and h+d < g or a < 0. and l+d > g:
                    cost += _OFFSET_COST
        for group in option.targets:
            cost += min(self._travel(reach, moved) for reach in group)
        return cost

    def _near(self, p, dx, dy, dz):
        grown = p.solids is not None and (p.need>0. or p.inflated_reserve or
                                          p.solids[0].wire is not None or p.solids[1].wire is not None)
        if grown:
            shape, other = p.solids
            lo, hi, olo, ohi = shape.grown_lo, shape.grown_hi, other.grown_lo, other.grown_hi
            need = max(p.need, self.limits['body_inflated_gap_mm'] or 0.)
        else:
            lo, hi, olo, ohi, need = p.lo, p.hi, p.other_lo, p.other_hi, p.need
        return not (olo[0]-hi[0]-dx > need or lo[0]+dx-ohi[0] > need or olo[1]-hi[1]-dy > need or lo[1]+dy-ohi[1] > need or
                    olo[2]-hi[2]-dz > need or lo[2]+dz-ohi[2] > need)

    def _cost(self, id, option, moved, bound):
        """Ranking cost of one position, or infinity once a violation there is proven."""
        cost = self._position_cost(id, option, moved)
        if cost >= bound:
            return inf
        dx, dy, dz = moved
        for p in option.pairs:
            if not self._near(p, dx, dy, dz):
                continue
            if p.penalty is None:
                if self._violates(p, moved):
                    return inf
            elif p.solids is None or self._violates(p,moved):
                cost += p.penalty
                if cost >= bound:
                    return inf
        return cost

    def _window(self, id, key, outline):
        mins, maxs = tuple(map(min, zip(*outline))), tuple(map(max, zip(*outline)))
        wall, pen = self.walls.get(key), self.inputs.rules.penetrations.get(id)
        if wall is None or pen is None or not wall.drillable_uv.value or wall.min_edge_mm.value is None:
            return mins, maxs
        cutout = next((v.solid for v in self.parts[id].volumes if v.id == pen.cutout_id), None)
        if not isinstance(cutout, m.CylinderFacts) or cutout.radius_mm.value is None:
            return mins, maxs
        # A hole exactly on the edge limit cannot be certified in floating point, so stay a hair inside.
        pad = wall.min_edge_mm.value+cutout.radius_mm.value+1.e-6
        drill = tuple(zip(*wall.drillable_uv.value))
        return (tuple(max(l, min(x)+pad) for l, x in zip(mins, drill)),
                tuple(min(h, max(x)-pad) for h, x in zip(maxs, drill)))

    def _mount_options(self, id):
        for key in self.rng.order(self.choices[id]):
            parent, defn = self.mounts[key]
            outline = defn.support_outline.value
            if (parent is not None and parent not in self.frames or not outline or
                    (parent or self.case, defn.seat_id) not in self.active_seats):
                continue
            if id in self.anchored:
                if not _inside((0., 0.), outline):
                    continue
                outline = ((0., 0.),)
            base = self._mount_frame(key)
            if base is None:
                continue
            wall = self.walls.get(key)
            seat_key = f'{parent or self.case}:{defn.seat_id}'
            support_shape = next((o for o in self.obstacles if o.key==seat_key),None)
            bearing = None
            if wall is not None and id in self.inputs.rules.penetrations:
                outer = next((s for s in self.wall_shells if s.key==seat_key),None)
                if outer is not None:
                    bearing = outer, tuple(-x for x in base.basis[2])
            elif support_shape is not None and abs(_extent(support_shape.volume,base.basis[2])[1]-
                                                  _dot(base.origin_mm,base.basis[2]))<=1.e-7:
                bearing = support_shape, base.basis[2]
            mins, maxs = self._window(id, key, outline)
            if any(l > h for l, h in zip(mins, maxs)):
                continue
            turns = (self.bound_turns[id],) if id in self.bound_turns else self.rng.order(sorted(defn.allowed_turns.value or ()))
            for turn in turns:
                frame = self._at(id, key, turn)
                if frame is None or not self._turn_ok(id, frame):
                    continue
                fixed = self._alignment(id, frame, base)
                shapes = self._shapes(id, frame, wall)
                if id in self.usb and self.usb[id][1].owner not in self.frames and (mate := self._mate(id, frame)) is not None:
                    shapes += tuple(s._replace(volume=None, kind='stub') for s in self._shapes(self.usb[id][1].owner, mate)
                                    if s.volume is not None)
                shapes += tuple(self._riders(id, frame))
                fan_planes = self._fan_planes(id,frame,shapes)
                if fan_planes is None:
                    continue
                low,high = mins,maxs
                if any(a>b for a,b in zip(low,high)):
                    continue
                targets = self._targets(id, frame)
                support = None
                if defn.kind == 'board':
                    support = None if support_shape is None else m.Box(support_shape.lo, support_shape.hi)
                root = _root_mount(self.mounts, self.poses, key)
                solids = tuple(s.volume for s in shapes if s.volume is not None and s.kind in ('body', 'part')
                               and self.closed in s.states)
                checks = tuple((n, at-max(_extent(v, n)[1] for v in solids)+1.e-7)
                               for mount, _, n, at in self.inner_planes
                               if solids and (mount is None or root is None or mount != root.id))
                yield _Option(key, turn, outline, base, frame, fixed, low,high, shapes, targets, self._host_window(id, frame),
                              support, self._pairs(id,key,shapes,base,low,high), self._centre(id, base, frame, targets),
                              root is not None and root.kind == 'plate', checks+fan_planes, bearing,
                              self._unfused_bounds(id,frame))

    def _centre(self, id, base, frame, targets):
        def plane(offset):
            return tuple(_dot(offset, axis) for axis in base.basis[:2])

        if id in self.facing:
            # Line the passage up with the measured cable landing it serves.
            return plane(_sub(self.frames[self.facing[id]].origin_mm, frame.origin_mm))
        host = self.thermal_host.get(id)
        if host is not None:
            zone = next((s for s in self.obstacles if s.key == f'{host[0]}:{host[1]}'), None)
            if zone is not None:
                return plane(_sub(tuple((x+y)/2 for x, y in zip(zone.lo, zone.hi)), frame.origin_mm))
        ends = [t for group in targets for t in group[0]]
        chosen = [t for t in ends if t.room is not None]
        total = sum(t.weight for t in chosen)
        return tuple(sum(t.weight*plane(t.goal)[i] for t in chosen)/total for i in range(2)) if total else None

    def _draw(self, option, trial, exact):
        outline, mins, maxs, centre = option.outline, option.mins, option.maxs, option.centre
        if len(outline) <= 2:
            a, b = outline[0], outline[-1]
            n = floor(dist(a, b)/self.pitch)
            step = self.rng.integer(n+1)
            return tuple(x+(y-x)*step/n for x, y in zip(a, b)) if n else a
        if exact and trial % 2 == 0:
            return centre
        uv = []
        for i, (lo, hi) in enumerate(zip(mins, maxs)):
            if trial % 4 != 3 and lo <= option.fixed.get(i, inf) <= hi:
                uv.append(option.fixed[i])
                continue
            low, high = ceil(lo/self.pitch), floor(hi/self.pitch)
            if low > high:
                return None
            if centre is not None and trial % 4:
                middle = min(high, max(low, round(centre[i]/self.pitch)))
                spread = max(2, (high-low)//(2*(trial % 4)))
                low, high = max(low, middle-spread), min(high, middle+spread)
            uv.append(float((low+self.rng.integer(high-low+1))*self.pitch))
        return tuple(uv)

    def _trials(self, id, options):
        for trial in range(self.retries):
            i = trial%len(options)
            period = trial//len(options)
            option = options[i]
            uv = self._draw(option, period, id in self.facing)
            if uv is not None and _inside(uv, option.outline) and all(l <= u <= h for l, u, h in zip(option.mins, uv, option.maxs)):
                yield option, uv, tuple(option.base.basis[0][i]*uv[0]+option.base.basis[1][i]*uv[1] for i in range(3))

    def _place(self, id):
        holds.require_clear()
        options = tuple(self._mount_options(id))
        if not options:
            raise m.StartConstructionError(f'{id}: no admissible resolved mount or orientation')
        selected, best = None, inf
        for option, uv, moved in self._trials(id, options):
            cost = self._cost(id, option, moved, best)
            if cost < best:
                selected, best = (option, uv, moved), cost
                if best == 0.:
                    break
        if selected is None and self.cooling is not None and id==self.cooling.fan:
            for option in options:
                window = self._clip_plane_window(option.base,option.mins,option.maxs,option.plane_checks)
                if window is None:
                    continue
                for u,v in self._grid(option._replace(mins=window[0],maxs=window[1])):
                    uv = float(u),float(v)
                    moved = tuple(a*u+b*v for a,b in zip(*option.base.basis[:2]))
                    if _inside(uv,option.outline) and (cost:=self._cost(id,option,moved,best))<best:
                        selected,best = (option,uv,moved),cost
        if selected is None:
            raise m.StartConstructionError(f'{id}: legalisation retries exhausted')
        self._accept(id, *selected)

    def _accept(self, id, option, uv, moved):
        holds.require_clear()
        pose = m.Pose(option.mount,*uv,option.turn)
        frame = m.Frame(tuple(map(sum,zip(option.frame.origin_mm,moved))),option.frame.basis)
        self._install(id,pose,frame)

    def _install(self, id, pose, frame):
        self.poses[id],self.frames[id] = pose,frame
        self.obstacles.extend(self._shapes(id,frame,self.walls.get(pose.mount_id)))
        if id in self.usb and self.usb[id][1].owner in self.frames:
            mine, far = self.usb[id]
            a, b = transform(self.frames[id], mine.point), transform(self.frames[far.owner], far.point)
            axis = _axis(self.frames[id], mine.axis)
            if hypot(*_shift(_sub(b, a), axis, -_dot(_sub(b, a), axis))) <= 1.e-6:
                self.obstacles.append(_tube_shape(id, 'stub', a, b, mine.radius)._replace(key=f'{id}:usb-link'))

    def _adjustable_owner(self, id, parents):
        while id in self.poses and id not in parents:
            parent, mount = self.mounts[self.poses[id].mount_id]
            if parent not in self.poses or len(self.choices[id])>1 or (id not in self.anchored and not self._rides(mount)):
                return id
            id = parent
        return None

    def _blockers(self, option, moved, parents, lifts, limit):
        blockers = set()
        for pair in option.pairs:
            if pair.penalty is not None:
                break
            if not self._near(pair, *moved) or not self._violates(pair, moved):
                continue
            owner = self._adjustable_owner(pair.solids[1].owner, parents)
            if owner is None or lifts.get(owner, 0)>=_MAX_LIFTS:
                return None
            blockers.add(owner)
            if len(blockers)>limit:
                return None
        return blockers

    def _placement_dependencies(self, id, mount):
        thermal = self.thermal_host.get(id)
        stack = [*(() if thermal is None else (thermal[0],)), *_mount_ancestors(self.poses, mount)]
        dependencies = set()
        while stack:
            owner = stack.pop()
            if owner not in dependencies:
                dependencies.add(owner)
                thermal = self.thermal_host.get(owner)
                if thermal is not None:
                    stack.append(thermal[0])
                if owner in self.poses:
                    stack.extend(_mount_ancestors(self.poses, self.poses[owner].mount_id))
        return dependencies

    def _repair(self, id, lifts, budget):
        """Choose a legal local pose that frees the fewest movable blockers."""
        options = tuple(self._mount_options(id))
        if not options:
            return None
        parents = {mount: self._placement_dependencies(id, mount) for mount in {o.mount for o in options}}
        best, selected = None, None
        for option, uv, moved in self._trials(id, options):
            cost = self._position_cost(id, option, moved)
            if cost == inf:
                continue
            limit = budget if best is None else min(best[0], budget)
            blockers = self._blockers(option, moved, parents[option.mount], lifts, limit)
            if blockers is None:
                continue
            score = len(blockers), len(blockers & self.unfused_parts), sum(lifts.get(owner, 0) for owner in blockers), cost
            if best is None or score<best:
                best, selected = score, (option, uv, moved, blockers)
        return selected

    def _priority(self, id):
        parent_placed = id in self.usb
        hosts_usb = any(child in self.usb for child in self.children.get(id, ()))
        hosts_unfused = any(a.owner == id or a.owner in self.children.get(id, ()) for a, _ in self.unfused)
        rooted = any(self.mounts[k][0] is not None for k in self.choices[id])
        size = -sum(1 for v in self.definitions[id] if v.kind == 'reserve')
        return (not (self.crowded_floor and id in self.unfused_glands), id not in self.facing, id not in self.loops,
                not (id in self.usb and id in self.inputs.rules.penetrations),
                not (rooted and self.roles[id] not in _EXTERNAL), not parent_placed, not hosts_usb, not hosts_unfused,
                id not in self.thermal_host, size, self.order[id])

    def _undo(self, id):
        """Lift a host and everything already standing on it."""
        lifted, gone = [id], {id}
        for host in lifted:
            for child,pose in self.poses.items():
                thermal = self.thermal_host.get(child)
                if child not in gone and (self.mounts[pose.mount_id][0] == host or thermal and thermal[0] == host):
                    lifted.append(child)
                    gone.add(child)
        for item in lifted:
            del self.poses[item], self.frames[item]
        stale = {f'{self.usb[item][1].owner}:usb-link' for item in lifted if item in self.usb}
        self.obstacles = [o for o in self.obstacles if o.owner not in gone and o.key not in stale]
        return lifted

    def _grid(self, option):
        if len(option.outline) < 3:
            a,b = option.outline[0],option.outline[-1]
            n = floor(dist(a,b)/self.pitch)
            return asarray([tuple(x+(y-x)*i/n for x,y in zip(a,b)) for i in range(n+1)] if n else [a])
        axes = []
        for a,b in zip(option.mins,option.maxs):
            step = 1 if b-a<2*self.pitch else self.pitch
            axes.append(arange(ceil(a/step),floor(b/step)+1)*step)
        for i, at in option.fixed.items():
            if option.mins[i]<=at<=option.maxs[i]:
                axes[i] = asarray([*axes[i],at])
        u,v = meshgrid(*axes)
        return column_stack((u.ravel(),v.ravel()))

    def make(self):
        holds.require_clear()
        pending = list(self.dynamic)
        lifts = {}
        repairs = _MAX_REPAIR_LIFTS
        while pending:
            ready = [id for id in pending if any(self.mounts[k][0] is None or self.mounts[k][0] in self.frames
                                                 for k in self.choices[id])
                     and (id not in self.thermal_host or self.thermal_host[id][0] not in pending)]
            if not ready:
                raise m.StartConstructionError('no remaining mount has a placed parent')
            id = min(ready, key=self._priority)
            try:
                self._place(id)
            except m.StartConstructionError:
                if repairs and (repair := self._repair(id, lifts, repairs)) is not None:
                    option, uv, moved, blockers = repair
                    for owner in sorted(blockers):
                        if owner in self.poses:
                            lifts[owner] = lifts.get(owner, 0)+1
                            pending.extend(self._undo(owner))
                            repairs -= 1
                    self._accept(id, option, uv, moved)
                else:
                    host = self.mounts[self.choices[id][0]][0]
                    if host not in self.poses or lifts.get(host, 0) >= _MAX_LIFTS:
                        raise
                    lifts[host] = lifts.get(host, 0)+1
                    pending.extend(self._undo(host))
                    continue
            pending.remove(id)
        return Placement(self.up, self.poses, {id: value[0] for id, value in sorted(self.assignments.items())}, self.branches)


def generate_start(frozen: FrozenInputs, recipe: StartRecipe) -> Placement:
    holds.require_clear()
    parameters = _parameters(recipe.generator, recipe.version, recipe.parameters,bound=True)
    if type(recipe.index) is not int or recipe.index < 0 or type(recipe.seed) is not int or not 0 <= recipe.seed < 1 << 128:
        raise m.SchemaError('registered start generators require an unsigned 128-bit seed and nonnegative index')
    inputs = frozen.inputs
    identity = recipe.identity
    if (identity.catalogue_sha256,identity.schedule_sha256,identity.rules_sha256,identity.approval_sha256) != (
            inputs.catalogue_sha256,inputs.schedule_sha256,inputs.rules_sha256,frozen.approval_sha256):
        raise m.ApprovalError('start recipe data identity differs from frozen inputs')
    if recipe.generator == _GUIDED_GENERATOR:
        from . import _engine

        return _engine.generate(frozen,recipe,*parameters)
    retries,pitch=parameters
    return _Construction(inputs,_Random(recipe.seed),retries,pitch).make()


def replay_start(frozen: FrozenInputs, provenance: StartProvenance) -> Placement:
    holds.require_clear()
    result = generate_start(frozen, provenance.recipe)
    if sha256(encode_placement(result)).hexdigest() != provenance.start_sha256:
        raise m.ApprovalError('replayed placement does not match the recorded start hash')
    return result


def is_distinct(inputs: Inputs, a: Placement, b: Placement, policy: DiversityPolicy) -> bool:
    def definition(mount_id):
        parent, sep, local = mount_id.partition(':')
        if not sep:
            return next((x for x in inputs.enclosure.fixed_mounts if x.id==mount_id),None)
        owner=inputs.schedule.instances.get(parent)
        part=inputs.parts.get(owner.part_id.value) if owner is not None else None
        return None if part is None else next((x for x in part.mounts if x.id==local),None)

    changed = body = 0
    required, required_body = max(3,policy.min_changed), max(1,policy.min_body_changed)
    for id, p in a.poses.items():
        q = b.poses.get(id)
        if q is None or p == q:
            continue
        ma = definition(p.mount_id)
        mb = ma if p.mount_id==q.mount_id else definition(q.mount_id)
        instance = inputs.schedule.instances.get(id)
        if ma is None or mb is None or instance is None:
            continue
        part = inputs.parts.get(instance.part_id.value)
        period = None if part is None else part.rotation_period_turns.value
        board = ma.kind == mb.kind == 'board'
        internal = ma.kind != 'wall' and mb.kind != 'wall' and instance.role not in _EXTERNAL
        minimum = max(5.,policy.board_cell_mm) if board else max(15.,policy.cell_mm)
        if (p.mount_id != q.mount_id or period and (p.turn-q.turn) % period != 0 or
                dist((p.u_mm,p.v_mm),(q.u_mm,q.v_mm)) >= minimum):
            changed += 1
            body += int(internal)
            if changed >= required and body >= required_body:
                return True
    return False
