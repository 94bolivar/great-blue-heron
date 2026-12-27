"""What one conductor must respect, read from the resolved scene: ends, gland passages and access zones."""
from __future__ import annotations

from collections.abc import Collection
from dataclasses import dataclass, replace
from math import ceil, dist, hypot
from typing import NamedTuple

from .geometry import length, point, tangent, transform
from .model import (Arc, ConductorDef, Frame, ID, Inputs, LeadDef, LoopDef, ResolvedTerminal, RouteFailure, Straight,
                    TerminalRef, Vec3)
from ._route_clearance import ZERO, dot, line_stations, scale, shifted, sub, unit
from ._route_search import EPS, Port


class _Refusal(Exception):
    def __init__(self, kind, detail, subject=None, blockers=(), position=None):
        self.failure = RouteFailure(kind, subject, blockers, position, detail)


def _need(v, key, subject=None):
    if v is None:
        raise _Refusal('invalid_scene', f'{key} is unresolved', subject, (key,))
    return v


def _key(owner, name):
    return name if name in (owner,) or name.startswith(owner+':') else f'{owner}:{name}'


def _axis(frame, v):
    return transform(Frame(ZERO, frame.basis), v)


class _Passage(NamedTuple):
    key: ID
    centre: Vec3
    axis: Vec3
    before: float
    after: float
    portal: str | None
    bundle: str | None
    shell: tuple[str, ...]
    cutouts: tuple[str, ...]
    owner: str

    def line(self):
        return Straight(shifted(self.centre, self.axis, -self.before), shifted(self.centre, self.axis, self.after))


@dataclass(slots=True)
class _Plan:
    spec: ConductorDef
    a: ResolvedTerminal
    b: ResolvedTerminal
    profile: ID
    radius: float
    bend: float
    passages: tuple[_Passage, ...]
    loops: tuple[LoopDef, ...]
    leads: tuple[LeadDef | None, LeadDef | None]
    reverse: bool = False
    direct: bool = True
    extension_admitted: bool = True

    @property
    def can_splice(self):
        return (self.extension_admitted and bool(self.spec.splice_part_ids.value) and not (self.passages or self.loops)
                and self.spec.role.value not in ('usb','battery_positive') and any(self.leads))

    def splice_profiles(self):
        scheduled = self.spec.profile_id.value
        return tuple(scheduled if lead is None else lead.profile_id.value for lead in self.leads)

    @property
    def id(self):
        return self.spec.id

    @property
    def terminals(self):
        return self.a,self.b


def _required_geometry(scene):
    # A fixed worn item with an unknown position is exterior evidence, not
    # an unresolved obstacle inside the box. Actual wire ends still need stations.
    unlocated_worn = {id for id,p in scene.inputs.enclosure.fixed_poses.items()
                      if p.space == 'worn' and id not in scene.frames}
    for id in sorted(scene.inputs.schedule.instances):
        if id not in unlocated_worn:
            _need(scene.frames.get(id), id)
    optional = set(scene.unresolved_worn)
    for id, pen in scene.inputs.rules.penetrations.items():
        if pen.installed_interior_mm.value is None:
            optional.add(f'{id}:installed-interior')
    for id, ho in scene.inputs.enclosure.hand_offs.items():
        if ho.position_mm.value is None or ho.envelope_mm.value is None:
            optional.add(f'{id}:hand-off-envelope')
    for id, instance in scene.inputs.schedule.instances.items():
        part = scene.inputs.parts[instance.part_id.value]
        if id not in scene.inputs.rules.penetrations:
            for hole in part.holes:
                if hole.fastener_id is not None and None in (hole.centre_mm.value,hole.diameter_mm.value):
                    optional.add(_key(id,hole.fastener_id))
                    optional.update(_key(id,r) for s in part.services if s.kind == 'tool' and s.target_id == hole.fastener_id
                                    for r in s.reserve_ids)
    for path in sorted(scene.provenance):
        collection, _, key = path[1:].partition('/')
        if collection in ('solids', 'portals'):
            key = key.replace('~1','/').replace('~0','~')
            if (key not in scene.solids and key not in scene.portals and key not in optional and
                key.partition(':')[0] not in unlocated_worn):
                raise _Refusal('invalid_scene', 'required obstacle or passage geometry is unresolved', None, (key,))


def _part(scene, owner):
    p = scene.splices[owner].part_id if owner in scene.splices else scene.inputs.schedule.instances[owner].part_id.value
    return scene.inputs.parts[p]


def _terminal(scene, landing, cid):
    target = scene.inputs.schedule.landings[landing]
    s = scene.placement.assignments.get(landing)
    if s is None or s not in (target.choices.value or ()):
        raise _Refusal('invalid_scene', f'{landing}: incompatible landing selection', cid, (landing,))
    ref = TerminalRef(target.instance_id, s.terminal_id, s.exit_option_id, s.slot)
    t = _need(scene.terminals.get(ref), landing, cid)
    term = next(x for x in _part(scene, target.instance_id).terminals if x.id == s.terminal_id)
    option = next(x for x in term.options if x.id == s.exit_option_id and x.slot == s.slot)
    return t, _need(option.allowed_profiles.value, landing, cid)


def _passage(scene, w, surplus, cid):
    frame = _need(scene.frames.get(w.mount_instance_id), w.mount_instance_id, cid)
    owner = w.mount_instance_id
    portal = None if w.portal_id is None else _key(owner, w.portal_id)
    shell, cutouts = (), ()
    if portal is not None:
        v = _need(scene.portals.get(portal), portal, cid)
        # For an interval, the resolved portal spans the enclosure's shell range;
        # an unresolved fitting frame is already refused above.
        p = scene.inputs.rules.penetrations[owner]
        if w.portal_id != p.portal_id or v.owner != owner:
            raise _Refusal('invalid_scene', 'waypoint does not name its own penetration portal', cid, (w.id, portal))
        wall = scene.placement.poses[owner].mount_id
        wall_spec = next(x for x in scene.inputs.enclosure.walls.values() if x.mount_id == wall)
        case = next(i.id for i in scene.inputs.schedule.instances.values() if i.role == 'enclosure')
        shell = tuple(_key(case, k) for k in _need(wall_spec.shell_volume_ids.value, wall, cid))
        cutouts = (_key(owner, p.cutout_id),)
        if p.cutout_flat_u_mm is not None:
            cutouts += (_key(owner, 'cutout-flat'),)
        for key in (*shell, *cutouts):
            _need(scene.solids.get(key), key, cid)
    return _Passage(w.id, transform(frame, _need(w.local_station_mm.value, w.id, cid)),
                    unit(_axis(frame, _need(w.local_axis.value, w.id, cid))),
                    _need(w.straight_before_mm.value, w.id, cid)+surplus,
                    _need(w.straight_after_mm.value, w.id, cid)+surplus, portal, w.bundle_id, shell, cutouts, owner)


def _wire_size(inputs, profile, cid):
    wire = inputs.wire_profiles[profile]
    diameter = _need(wire.od_mm.value,profile,cid)+_need(wire.od_tolerance_mm.value,profile,cid)
    bend = max(_need(inputs.rules.limits['bend_od_multiple'].value,'bend_od_multiple'),
               _need(wire.bend_multiplier.value,profile,cid) if wire.bend_multiplier is not None else 0.)
    # Round upward to a nanometre of radius without pushing an exact
    # lattice multiple onto a whole extra routing cell.
    return diameter/2, ceil(diameter*bend*1_000_000.)/1_000_000.


def direct_lead_admitted(inputs: Inputs, conductor: ConductorDef, lead_profile_id: ID,
                         far_profiles: Collection[ID]) -> bool:
    """Reject known per-case overloads; the checker resolves protection and inherited sums."""
    if conductor.role.value is None or lead_profile_id not in far_profiles:
        return False
    required = 0.
    for case_id in conductor.current_case_ids.value or ():
        case = inputs.rules.current_cases[case_id]
        if case.question in ('fuse_sizing','continuous_enforced') and case.bound_a.value is not None:
            required = max(required,case.bound_a.value)
    if required == 0.:
        return True  # No known bound, including USB where ampacity is inapplicable.
    ampacity = inputs.wire_profiles[lead_profile_id].base_ampacity_a
    factor = inputs.rules.protection.layout_derate_factor.value
    return ampacity is not None and ampacity.value is not None and factor is not None and ampacity.value*factor >= required


def _profiled(inputs,plan,profile):
    if profile == plan.profile:
        return plan
    radius,bend = _wire_size(inputs,profile,plan.id)
    return replace(plan,profile=profile,radius=radius,bend=bend)


def _plans(scene,surplus,only=None):
    rules, schedule = scene.inputs.rules, scene.inputs.schedule
    plans = {}
    occupied = {}
    ids = schedule.conductors if only is None else only
    for cid in sorted(ids):
        c = schedule.conductors[cid]
        if c.role.value is None:
            raise _Refusal('invalid_scene', 'schedule has an unresolved conductor role')
        scheduled = _need(c.profile_id.value, 'wire profile', cid)
        a, allowed_a = _terminal(scene, c.a_landing_id, cid)
        b, allowed_b = _terminal(scene, c.b_landing_id, cid)
        ends, allowed = (a,b),(allowed_a,allowed_b)
        lead = tuple(_part(scene, end.ref.instance_id).lead_specs.get(end.ref.terminal_id) for end in ends)
        factory = tuple(i for i,l in enumerate(lead) if l is not None)
        if len(factory)>1:
            raise _Refusal('invalid_scene','K34: a conductor may have only one factory lead',cid)
        profile,direct,extension = scheduled,True,True
        if factory:
            i, = factory
            stock_profile = _need(lead[i].profile_id.value,'factory wire profile',cid)
            direct = direct_lead_admitted(scene.inputs,c,stock_profile,allowed[1-i])
            extension = scheduled in allowed[1-i]
            if direct:
                profile = stock_profile
        else:
            stock_profile = scheduled
        for i,end in enumerate(ends):
            label = f'{end.ref.instance_id}:{end.ref.terminal_id}'
            admitted = stock_profile in allowed[i] if lead[i] is not None else bool(factory) or scheduled in allowed[i]
            if abs(hypot(*end.outward_axis)-1.) > 1.e-9 or not admitted or end.ref in occupied:
                raise _Refusal('invalid_scene','terminal orientation, capacity or profile is incompatible',cid,
                               (label,),end.point_mm)
            occupied[end.ref] = cid
        radius,bend = _wire_size(scene.inputs,profile,cid)
        via = tuple(_passage(scene, rules.waypoints[w], surplus, cid) for w in _need(c.via.value, 'waypoints', cid))
        loops = tuple(loop for _, loop in sorted(rules.loops.items()) if cid in _need(loop.members.value, loop.id))
        reverse = bool(loops and via and dot(via[0].axis, scene.frames[via[0].owner].basis[2]) > 0.)
        if reverse:
            a, b, lead = b, a, lead[::-1]
            via = tuple(w._replace(axis=scale(w.axis, -1.), before=w.after, after=w.before) for w in reversed(via))
        plan = _Plan(c,a,b,profile,radius,bend,via,loops,lead,reverse,direct,extension)
        if not direct and not plan.can_splice:
            end = b if lead[0] is not None else a
            raise _Refusal('no_path',f'K34: the selected exit or current cases do not admit {stock_profile}, '
                                    f'and no extension splice to {scheduled} is admitted',cid,
                           (end.ref.instance_id,stock_profile,scheduled),end.point_mm)
        plans[cid] = plan
    return plans


# Services whose reserve is room for a hand, a plug or a cap (K19).
_ACCESS = frozenset({'dt_hand', 'dt_withdrawal', 'restraint', 'switch_reach', 'usb_access', 'breather_exposure',
                     'battery_access', 'strap_access', 'battery_release', 'nano_unplug'})
_SOCKET_ACCESS = frozenset({'usb_access','nano_unplug'})


def _assemblies(scene):
    """The K15 maker-fixed assemblies, indexed by member after checking every exact mount."""
    schedule, protection = scene.inputs.schedule, scene.inputs.rules.protection

    def mount(id, parent=None):
        pose = scene.placement.poses.get(id)
        scheduled = schedule.instances[id].mount_ids.value or ()
        if (pose is None or pose.mount_id not in scheduled or pose.u_mm != 0. or pose.v_mm != 0. or
            parent is not None and pose.mount_id.partition(':')[0] != parent):
            raise _Refusal('invalid_scene', f'{id} is not at its exact scheduled assembly mount with zero offset',
                           None, (id, *scheduled), scene.frames.get(id).origin_mm if id in scene.frames else None)
        return pose.mount_id

    halves, mates = {}, {}
    for id, dt in sorted(schedule.dt_assemblies.items()):
        parent = mount(id).partition(':')[0]
        if schedule.instances[id].role.endswith('_harness'):
            if parent in mates:
                raise _Refusal('invalid_scene', f'{parent} has more than one installed DT mate', None, (parent, mates[parent], id))
            mates[parent] = id
        members = {id}
        for fact in (dt.wedge_instance_id, *dt.contacts_by_cavity.values(), *dt.plugs_by_cavity.values()):
            child = _need(fact.value, id)
            mount(child, id)
            members.add(child)
        halves[id] = members

    fuse, holder = protection.main_fuse_instance_id, protection.main_holder_instance_id
    groups = []
    if holder in schedule.instances or fuse in schedule.instances:
        mount(holder)
        mount(fuse,holder)
        groups.append(frozenset((fuse,holder)))
    groups.extend(frozenset(halves[box] | halves[harness]) for box, harness in mates.items())
    return {id: group for group in groups for id in group}


class _Zones(NamedTuple):
    wires: dict[ID, set[ID]]
    solids: dict[ID, set[ID]]
    locknuts: dict[ID, ID]


def _zones(scene, assemblies):
    """K19 occupants by reserve, with K18's narrower clamp and locknut rules."""
    schedule, rules = scene.inputs.schedule, scene.inputs.rules
    parents = {id: pose.mount_id.partition(':')[0] for id, pose in scene.placement.poses.items()
               if pose.mount_id.partition(':')[0] in schedule.instances}
    ends = {cid: {schedule.landings[k].instance_id for k in (c.a_landing_id, c.b_landing_id)}
            for cid, c in schedule.conductors.items()}
    by_gland, clamped = {}, {}
    for bundle in rules.bundles.values():
        owner, members = bundle.mount_instance_id, bundle.member_ids.value or ()
        by_gland.setdefault(owner, set()).update(members)
        if bundle.clamp_distance_mm is not None:
            clamped.setdefault(owner, set()).update(members)

    wires, solids, locknuts, clamps = {}, {}, {}, {}
    for key, service in sorted(scene.services.items()):
        owner = key.partition(':')[0]
        instance = schedule.instances.get(owner)
        role = instance.role if instance is not None else ''
        penetration = rules.penetrations.get(owner)
        nut = 'locknut-tool' if role.startswith('gland_') else 'panel-nut-tool' if role == 'usb_passthrough' else None
        if (penetration is not None and service.kind == 'tool' and service.id == nut and
            service.target_id == _key(owner,penetration.cutout_id)):
            locknuts.update((key, owner) for key in service.reserve_ids if key.partition(':')[0] == owner)
            continue
        if service.kind not in _ACCESS:
            continue
        if service.kind == 'restraint' and owner in clamped:
            clamps.update((key, owner) for key in service.reserve_ids if key.partition(':')[0] == owner)
            continue
        carrier = owner
        while carrier in parents and carrier not in rules.penetrations:
            carrier = parents[carrier]
        near = set(assemblies.get(owner, ()))
        for id, parent in parents.items():
            if parent == owner:
                near.update(assemblies.get(id, ()))
        if service.kind in _SOCKET_ACCESS:
            members = {cid for cid,at in ends.items() if owner in at}
        else:
            members = by_gland.get(carrier,set()) | {cid for cid,at in ends.items() if at & near}
        near.add(owner)
        if carrier in rules.penetrations:
            near.add(carrier)
        for reserve in service.reserve_ids:
            wires.setdefault(reserve, set()).update(members)
            solids.setdefault(reserve, set()).update(near)
    # The declared hand-off corridor is also for the station's own envelope.
    for id, handoff in scene.inputs.enclosure.hand_offs.items():
        solids.setdefault(handoff.reserve_id, set()).add(id)
    for key, owner in clamps.items():
        wires[key] = clamped[owner]
        solids.pop(key, None)
    for key in locknuts:
        wires.pop(key, None)
        solids.pop(key, None)
    return _Zones(wires, solids, locknuts)


def _placed(piece, frame):
    if isinstance(piece, Straight):
        return Straight(transform(frame, piece.a_mm), transform(frame, piece.b_mm))
    return Arc(transform(frame, piece.centre_mm), _axis(frame, piece.radial0), _axis(frame, piece.tangent0),
               piece.radius_mm, piece.sweep_rad)


def _loop_interval(pieces, group, reserve):
    """Stations where the two legs cross the loop space's face, and the length above their chord (K18)."""
    first, last = group[0], group[-1]
    before, after = (line_stations(pieces[i], reserve) for i in (first-1, last+1))
    if before is None or after is None or before[1] < 1.-EPS or after[0] > EPS:
        return None
    start = sum(map(length, pieces[:first-1]))+before[0]*length(pieces[first-1])
    stop = sum(map(length, pieces[:last+1]))+after[1]*length(pieces[last+1])
    chord = dist(point(pieces[first-1], before[0]), point(pieces[last+1], after[1]))
    return start, stop, stop-start-chord


def _port(terminal, surplus):
    return Port(terminal.point_mm, terminal.outward_axis, terminal.required_straight_mm+surplus)


def _reversed(piece):
    if isinstance(piece, Straight):
        return Straight(piece.b_mm, piece.a_mm)
    return Arc(piece.centre_mm, unit(sub(point(piece, 1.), piece.centre_mm)), scale(tangent(piece, 1.), -1.),
               piece.radius_mm, piece.sweep_rad)
