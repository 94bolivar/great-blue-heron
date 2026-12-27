"""Service loops: the modelled payout stroke of a harness through its gland, and the jacket clamps.

One stroke translates the bends of a loop by half the payout, feeds the straight through
the gland, and carries everything beyond that straight, with the connector, by the full
payout along the gland axis. Everything on the box side of the bends stays where it is.
"""

from __future__ import annotations

from functools import partial
from math import dist, hypot
from typing import NamedTuple

import numpy as np

from . import _checks_routes as routes, geometry as g, model as m
from ._checks_access import reserve_hits, sweep
from ._checks_common import (
    HARD, RESIDUAL, Clearances, fact_refs, mount_for, own_seat, pointer, relief_lanes, report_unknown_solids, role, rule_limit, settle, shared_state,
    wall_allowance,
)

_STILL = (0., 0.)


class _Member(NamedTuple):
    """One wire of a loop whose witness agrees with its gland and its path."""
    id: str
    span: int
    group: tuple[int, int]
    payout: int
    forward: bool
    stroke_mm: float
    connector: str


def _loop_path(loop):
    return "rules.json#" + pointer("loops", loop.id)


def _outward(ctx, gland):
    """The withdrawal axis of a gland: out of the box along the wall's normal."""
    return g._scale(ctx.scene.frames[gland].basis[2], -1.)


def _connector_root(ctx, instance, gland):
    """The outermost instance that travels with a terminal: up its mounts, but not onto the gland itself."""
    while True:
        parent, mount = mount_for(ctx, instance)
        if mount is None or parent == gland or parent not in ctx.layout.placement.poses:
            return instance
        instance = parent


def _riders(ctx, root):
    """An instance and everything mounted on it, directly or not."""
    riders, size = {root}, 0
    while len(riders) > size:
        size = len(riders)
        riders |= {id for id, pose in ctx.layout.placement.poses.items() if pose.mount_id.partition(":")[0] in riders and ":" in pose.mount_id}
    return riders


def _witness(ctx, a, loop, cid):
    """The loop witness of a member after its stations and piece indices are known to make sense, else None."""
    ids = (loop.id, cid)
    route = ctx.layout.routes.get(cid)
    witnesses = () if route is None else tuple(w for w in route.loop_witnesses if w.loop.id == loop.id)
    if len(witnesses) != 1:
        a.add("fail", ids, "gland member has no unique continuous loop witness")
        return None
    witness, = witnesses
    if not 0 <= witness.loop.span_index < len(route.spans):
        a.add("fail", ids, "loop witness names a nonexistent span")
        return None
    span = route.spans[witness.loop.span_index]
    if not routes.valid_chain(span.pieces):
        a.add("blocked", ids, "payout needs a valid continuous centreline")
        return None
    if not 0. <= witness.loop.s0_mm < witness.loop.s1_mm <= routes.stations_of(span.pieces)[-1]:
        a.add("fail", ids, "loop interval lies outside its continuous span")
        return None
    group, last = witness.translating_piece_indices, len(span.pieces)
    if not group or group != tuple(range(group[0], group[-1]+1)) or group[0] <= 0 or group[-1]+1 >= last or not (
            0 <= witness.payout_straight_index < last) or witness.payout_straight_index in group:
        a.add("fail", ids, "loop payout does not name a contiguous bend group and separate straight")
        return None
    return witness


def _member(ctx, a, loop, cid):
    """Check one witness against the gland it pays out through; the witness decides nothing by itself."""
    witness, ids = _witness(ctx, a, loop, cid), (loop.id, cid)
    if witness is None:
        return None
    route = ctx.layout.routes[cid]
    pieces = route.spans[witness.loop.span_index].pieces
    waypoint = routes.gland_waypoint(ctx, cid, loop.gland_id)
    crossed = None if waypoint is None else routes.passage(ctx, cid, waypoint)
    if loop.gland_id not in ctx.scene.frames or crossed is None:
        a.add("blocked" if waypoint is None or loop.gland_id not in ctx.scene.frames else "fail", ids,
              "payout straight cannot be found: the wire has no single passage through its gland")
        return None
    axis, index = _outward(ctx, loop.gland_id), witness.payout_straight_index
    if crossed[:2] != (witness.loop.span_index, index):
        a.add("fail", ids, "payout straight does not pass through its gland", point=crossed[2])
        return None
    if dist(witness.axis, axis) > RESIDUAL:
        a.add("fail", ids, "loop payout axis is not the withdrawal axis of its gland")
        return None
    turn = routes._axis_angle(g.tangent(pieces[index], 0.), axis)
    group = witness.translating_piece_indices
    forward = turn < np.pi/2
    if min(turn, np.pi-turn) > RESIDUAL or (index < group[0]) == forward:
        a.add("fail", ids, "payout straight does not lie between the loop and the connector")
        return None
    before, after = pieces[group[0]-1], pieces[group[-1]+1]
    ends = route.spans[-1].b if forward else route.spans[0].a
    member = _Member(cid, witness.loop.span_index, (group[0], group[-1]), index, forward, witness.payout_mm,
                     _connector_root(ctx, ends.instance_id, loop.gland_id))
    # Both legs have to run back along the axis, or the travelling bends would stretch them.
    if (not all(isinstance(x, m.Straight) for x in (before, after)) or
            not any(isinstance(pieces[i], m.Arc) for i in group) or
            routes._axis_angle(g.tangent(before, 0.), g._scale(axis, -1.)) > RESIDUAL or
            routes._axis_angle(g.tangent(after, 0.), axis) > RESIDUAL):
        a.add("fail", ids, "payout moves against its parallel take-up legs or withdrawal axis")
        return None
    if any(g.length(pieces[i]) <= witness.payout_mm/2 for i in (group[0]-1, group[-1]+1) if i != index):
        a.add("fail", ids, "loop payout cannot shorten two positive adjoining straight legs")
        return None
    return member


def _room(reserve, piece, radius, leg):
    """How far a wire piece stays inside a box-shaped loop space, less the radius it owes to each face.

    K18: a leg that meets a flat face at a right angle counts from the point where its centreline meets it,
    so there it owes that face no radius. The counted piece still may not start beyond the face.
    """
    frame, space = reserve.frame, reserve.solid
    def turned(v):
        return tuple(g._dot(axis, v) for axis in frame.basis)

    if isinstance(piece, m.Straight):
        held = m.Straight(g._local(frame, piece.a_mm), g._local(frame, piece.b_mm))
    else:
        held = m.Arc(g._local(frame, piece.centre_mm), turned(piece.radial0), turned(piece.tangent0), piece.radius_mm, piece.sweep_rad)
    box, along, least = g.bounds(held), (0., 0., 0.) if leg is None else turned(g.tangent(leg, 0.)), []
    for i in range(3):
        low = high = radius
        if leg is not None and max(abs(x) for k, x in enumerate(along) if k != i) <= RESIDUAL:
            ends = g._local(frame, leg.a_mm)[i], g._local(frame, leg.b_mm)[i]
            low, high = 0. if min(ends) <= space.lo_mm[i]+RESIDUAL else radius, 0. if max(ends) >= space.hi_mm[i]-RESIDUAL else radius
        least += box.lo_mm[i]-space.lo_mm[i]-low, space.hi_mm[i]-box.hi_mm[i]-high
    return min(least)


def _face_station(piece,reserve,at_start):
    if not isinstance(reserve.solid,m.Box):
        return None
    a,b = (g._local(reserve.frame,p) for p in (piece.a_mm,piece.b_mm))
    along = g._unit(g._sub(b,a))
    axis = max(range(3),key=lambda i:abs(along[i]))
    if max(abs(along[i]) for i in range(3) if i != axis) > RESIDUAL:
        return None
    side = reserve.solid.lo_mm if (along[axis] > 0.) == at_start else reserve.solid.hi_mm
    t = (side[axis]-a[axis])/(b[axis]-a[axis])
    return t if 0. < t < 1. else None


def _loop_extent(ctx, a, loop, member, witness, reserve, radius):
    """The slack is real, large enough, and stays in the loop's own reserve at both ends of the stroke."""
    ids, path = (loop.id, member.id), _loop_path(loop)
    pieces = ctx.layout.routes[member.id].spans[member.span].pieces
    stations = routes.stations_of(pieces)
    start, end = witness.loop.s0_mm, witness.loop.s1_mm
    legs = member.group[0]-1, member.group[1]+1
    for at_start,i,claim in ((True,legs[0],start),(False,legs[1],end)):
        t = _face_station(pieces[i],reserve,at_start)
        if t is not None:
            face = stations[i]+t*(stations[i+1]-stations[i])
            short = claim-face if at_start else face-claim
            if short > RESIDUAL:
                a.add("fail",ids,"loop interval falls short of the face it crosses",
                      observed=short,limit=0.,unit="mm",refs=reserve.fact_refs,point=g.point(pieces[i],t))
    parts = []
    for i, piece in enumerate(pieces):
        lo, hi, size = stations[i], stations[i+1], stations[i+1]-stations[i]
        # An end on a joint must not reach over it by a rounding error.
        if lo < end-RESIDUAL and hi > start+RESIDUAL:
            parts.append((i, routes.subpiece(piece, max(0., (start-lo)/size), min(1., (end-lo)/size))))
    chord = dist(g.point(parts[0][1], 0.), g.point(parts[-1][1], 1.))
    extra, recoverable = loop.min_extra_mm.value, loop.min_recoverable_mm.value
    if extra is not None:
        a.lower(end-start-chord, extra, ids, "loop extra arclength", refs=(path+"/min_extra_mm", *reserve.fact_refs))
    if recoverable is not None:
        a.lower(member.stroke_mm, recoverable, ids, "modelled recoverable payout", refs=(path+"/min_recoverable_mm",))
    if not {*range(member.group[0], member.group[1]+1)} <= {i for i, _ in parts}:
        a.add("fail", ids, "loop interval does not hold the bends that pay out")
    step = m.Frame(g._scale(_outward(ctx, loop.gland_id), member.stroke_mm/2), g._AXES)
    held = [(piece, pieces[i] if i in legs else None) for i, piece in parts]
    held.extend((g._move(m.Tube(pieces[i], radius), step).piece, None) for i in range(member.group[0], member.group[1]+1))
    for piece, leg in held:
        room, point = None, g.point(piece, .5)
        if isinstance(reserve.solid, m.Box):
            room = _room(reserve, piece, radius, leg)
            inside = maybe = room >= -RESIDUAL
        else:
            inside, maybe = (routes.covers(x, 0., 1.) for x in routes.station_intervals(piece, (reserve,), radius_mm=radius))
        if not maybe:
            a.add("fail", ids, "inflated payout leaves its service reserve", observed=room, limit=None if room is None else 0.,
                  unit=None if room is None else "mm", refs=reserve.fact_refs, point=point)
        elif not inside:
            a.add("blocked", ids, "payout reserve clearance interval straddles zero", refs=reserve.fact_refs, point=point)


def _shifts(ctx, member):
    """For each piece of a wire the travel of its two ends at the end of the stroke, in parts of the payout."""
    route, result = ctx.layout.routes[member.id], {}
    for si, span in enumerate(route.spans):
        for i in range(len(span.pieces)):
            at, own = (si, i), (member.span, member.payout)
            a = b = 1. if (at > own) == member.forward and at != own else 0.
            if si == member.span:
                if member.group[0] <= i <= member.group[1]:
                    a = b = .5
                elif i == member.group[0]-1:
                    b = .5
                elif i == member.group[1]+1:
                    a = .5
                if i == member.payout:
                    a, b = (a, 1.) if member.forward else (1., b)
            if a or b:
                result[member.id, si, i] = a, b
    return result


def _moved(piece, shift, step):
    return m.Straight(g._add(piece.a_mm, g._scale(step, shift[0])), g._add(piece.b_mm, g._scale(step, shift[1])))


def _track(piece, shift, step):
    """Everywhere a sliding straight reaches during the stroke; it never leaves its own line."""
    end = _moved(piece, shift, step)
    forward = g._dot(g.tangent(piece, 0.), step) > 0.
    return m.Straight(piece.a_mm if forward else end.a_mm, end.b_mm if forward else piece.b_mm)


def _withdraws_from_seat(patches,connectors,ctx,body,seat,motion):
    if body.owner not in connectors or body.kind != "body" or seat.kind != "mount_seat" or own_seat(ctx,body.owner) != seat.key:
        return False
    patch = patches.get(frozenset((body.key,seat.key)))
    if patch is None:
        return False
    normal = g._unit(patch.normal)
    along = g._dot(normal,motion.axis)
    if abs(along) <= RESIDUAL:
        return False
    if along < 0.:
        normal = g._scale(normal,-1.)
    plane = g._extent(seat,normal)[1]
    if abs(g._extent(body,normal)[0]-plane) > RESIDUAL:
        return False
    region = m.PlacedVolume(patch.id,body.owner,"patch",patch.frame,patch.solid,g._ZERO,(),())
    lo,hi = g._extent(region,normal)
    if not lo-RESIDUAL <= plane <= hi+RESIDUAL:
        return False
    contact = settle(g._volume_steps(body,seat,inflated=False),RESIDUAL,strict=True)
    # The support plane separates this pair, and the positive outward projection only grows.
    return contact.lo >= -RESIDUAL and contact.hi <= RESIDUAL


def _relative_axial_gap(one,two,limit):
    """Bound the clearance to an axial straight in the frame of a rigid piece."""
    if not isinstance(one.piece,m.Straight) or two.shift_a != two.shift_b:
        one,two = two,one
        if not isinstance(one.piece,m.Straight) or two.shift_a != two.shift_b:
            return None
    origin = one.piece.a_mm
    chord = g._sub(one.piece.b_mm,origin)
    first = g._sub(one.shift_a,two.shift_a)
    last = g._add(chord,g._sub(one.shift_b,two.shift_a))
    axis = g._unit(chord)
    corners = (chord,first,last)
    lateral = max(hypot(*g._cross(axis,p)) for p in corners)
    if lateral > RESIDUAL:
        return None
    stations = (0.,*(g._dot(axis,p) for p in corners))
    track = m.Straight(g._add(origin,g._scale(axis,min(stations))),g._add(origin,g._scale(axis,max(stations))))
    error = lateral+g._roundoff(*origin,*one.piece.b_mm,*one.shift_a,*one.shift_b,*two.shift_a)
    # A moving point is a bilinear blend of the four endpoint positions.
    # Its axial projection covers the full interval between corner extrema;
    # the same blend keeps its lateral error bounded by those corners.
    bound = settle(g._curve_steps(m.Tube(track,one.radius_mm),m.Tube(two.piece,two.radius_mm)),limit+error)
    return g._enclose(bound.lo,bound.hi,error)


class _PayoutGaps(g._TubeGaps):
    def __init__(self,strands,pairs,groups,limit,apart):
        self.limit = limit
        super().__init__(strands,pairs,groups,apart=apart)

    def _exact(self,todo):
        todo = super()._exact(todo)
        if self.apart is not None or not len(todo):
            return todo
        # Do not use an unconstrained sweep to judge the nonlocal station
        # requirement, or to replace a temporal collision witness.
        i,j = self.i[todo],self.j[todo]
        rigid = (self.sa == self.sb).all(axis=1)
        line = self.sweep == 0.
        search = (self.slip[todo] > 0.) & ((line[i] & rigid[j]) | (line[j] & rigid[i]))
        kept = np.ones(len(todo),dtype=bool)
        for n in np.flatnonzero(search):
            group = self.group[todo[n]]
            if self.hi[group] < self.limit:
                continue
            gap = _relative_axial_gap(self.strands[i[n]],self.strands[j[n]],self.limit)
            if gap is not None and gap.lo >= self.limit:
                self.floor[group] = min(self.floor[group],gap.lo)
                self.hi[group] = min(self.hi[group],gap.hi)
                kept[n] = False
        return todo[kept]


class _Stroke:
    """All wires and solids that travel together with one connector or in one jacket."""

    def __init__(self, ctx, a, loop, members, rows):
        self.ctx, self.a, self.loop, self.members = ctx, a, loop, members
        self.step = g._scale(_outward(ctx, loop.gland_id), members[0].stroke_mm)
        self.rows = rows
        self.shift = {key: x for member in members for key, x in _shifts(ctx, member).items()}
        self.riders = set().union(*(_riders(ctx, member.connector) for member in members))
        self.unknown_ends = {}
        for owner in sorted({member.connector for member in members}):
            hand = ctx.inputs.enclosure.hand_offs.get(owner)
            if hand is not None and hand.position_mm.value is None:
                self.unknown_ends[owner] = hand.position_mm
        unknown_riders = set().union(*(_riders(ctx,owner) for owner in self.unknown_ends))
        obstacles = [v for v in ctx.scene.solids.values() if v.kind in HARD | {"external_keepout"}]
        self.solids = [v for v in obstacles if v.owner in self.riders and v.owner not in unknown_riders]
        reserve = ctx.scene.solids[f"{loop.gland_id}:{loop.reserve_id}"]
        self.still = [v for v in obstacles if v.owner not in self.riders and shared_state(v, reserve)]
        self.relief = ctx.shared(relief_lanes)
        self.still.extend(v for key in self.relief if (v := ctx.scene.solids.get(key)) is not None and
                          v.owner not in self.riders and shared_state(v,reserve))
        self.clearances = Clearances(a, 0., "wire clearance during payout", "service_gap", strict=True)

    def check(self):
        self._straights()
        self._wires_past_solids()
        self._wires_past_connector()
        self._connector_past_solids()
        self._wires_past_wires()
        self.clearances.report()

    def _straights(self):
        """Every required straight still holds when the legs are at their shortest."""
        for member in self.members:
            route, needs = self.ctx.layout.routes[member.id], self.ctx.shared(routes.straight_needs, member.id)
            for i in {member.group[0]-1, member.group[1]+1, member.payout}:
                key = member.span, i
                end = _moved(route.spans[member.span].pieces[i], self.shift[(member.id, *key)], self.step)
                routes.hold_needs(self.a, (self.loop.id, member.id), end, needs.get(key, ()), ())

    def _entries(self, member, track, radius):
        """Where the payout straight may be inside its own gland and wall."""
        waypoint = routes.gland_waypoint(self.ctx, member.id, self.loop.gland_id)
        portal = self.ctx.scene.portals.get(f"{waypoint.mount_instance_id}:{waypoint.portal_id}")
        return () if portal is None else ((portal.owner, routes.station_intervals(track, (portal,), radius_mm=radius)),)

    def _wires_past_solids(self):
        spaces = [(v, g.bounds(v)) for v in self.still]
        for member in self.members:
            for (cid, si, i), tube in self.rows.items():
                shift = self.shift.get((cid, si, i), _STILL)
                if cid != member.id or shift == _STILL or i != member.payout and shift[0] != shift[1]:
                    continue  # A leg that only shortens stays on wire that is checked where it lies.
                slides = (si, i) == (member.span, member.payout)
                track = _track(tube.piece, shift, self.step) if slides else tube.piece
                entries = self._entries(member, track, tube.radius_mm) if slides else ()
                ends = tuple(g._scale(self.step, x) for x in shift)
                around = g._object_box(m.Tube(track, tube.radius_mm))
                if not slides:
                    around = g._cover(around, g._object_box(g._move(tube, m.Frame(ends[0], g._AXES))))
                for volume, space in spaces:
                    if g._aabb_gap(around, space) > 0 or cid in self.relief.get(volume.key,()):
                        continue
                    ids, refs = (self.loop.id, cid, volume.key), (routes.piece_path(cid, si, i), *volume.fact_refs)
                    if slides:
                        routes.clear_passage(self.ctx, self.a, cid, m.Tube(track, tube.radius_mm), entries, volume,
                                             self.clearances, ids, refs)
                    else:
                        self.clearances.check(g._curve_body_steps(tube, g._Body(volume, True), ends), ids, refs=refs,
                                              point=g.point(tube.piece, .5))

    def _wires_past_connector(self):
        """Seen from the connector, every wire that does not travel with it comes the other way."""
        back = g._scale(self.step, -1.)
        spaces = [(v, g.bounds(v)) for v in self.solids]
        for (cid, si, i), tube in self.rows.items():
            shift = self.shift.get((cid, si, i), _STILL)
            if shift == (1., 1.):
                continue
            ends = tuple(g._scale(back, 1-x) for x in shift)
            piece = tube.piece
            slides = shift != _STILL and 1. in shift
            track = _track(piece, (1-shift[0], 1-shift[1]), back) if slides else None
            around = g._object_box(m.Tube(track, tube.radius_mm)) if slides else g._cover(
                *(g._object_box(g._move(tube, m.Frame(x, g._AXES))) for x in (g._ZERO, *ends)))
            for volume, space in spaces:
                if g._aabb_gap(around, space) > 0.:
                    continue
                if slides:
                    if routes.terminal_touch(self.ctx, self.ctx.layout.routes[cid].spans[si], i, volume):
                        continue
                    steps = g._curve_steps(m.Tube(track, tube.radius_mm), volume)
                else:
                    steps = g._curve_body_steps(tube, g._Body(volume, True), ends)
                self.clearances.check(steps, (self.loop.id, cid, volume.key), refs=(routes.piece_path(cid, si, i), *volume.fact_refs),
                                      point=g.point(piece, .5))

    def _connector_past_solids(self):
        connectors = {member.connector for member in self.members}
        for owner,position in self.unknown_ends.items():
            path = "parts.json#"+pointer("enclosure","hand_offs",owner,"position_mm")
            self.a.accept_null(path)
            self.a.add("provisional",(self.loop.id,owner),"position unknown; moving hand-off envelope not checked",
                       refs=fact_refs(position,path),code="worn_unknown")
        for owner in sorted(connectors-{v.owner for v in self.solids}-self.unknown_ends.keys()):
            self.a.add("blocked",(self.loop.id,owner),"moving service geometry is unknown")
        if not self.solids:
            return
        motion = m.ResolvedMotion("translate", (), g._ZERO, g._unit(self.step), g.length(m.Straight(g._ZERO, self.step)), None, ())
        clearances = Clearances(self.a, 0., "connector clearance during payout", "service_gap", strict=True)
        patches = {frozenset((p.a_key,p.b_key)):p for p in self.ctx.scene.contact_patches}
        release = partial(_withdraws_from_seat,patches,connectors)
        sweep(self.ctx, self.a, self.solids, motion, [(v.key, v, g.bounds(v)) for v in self.still],
              f"{self.loop.id}:{self.members[0].connector}", clearances,seat_release=release)
        clearances.report()

    def _strands(self):
        """The wires with the travel of their ends and the stations of those ends before and after the stroke."""
        result = []
        for (cid, si, i), tube in self.rows.items():
            shift, start = self.shift.get((cid, si, i), _STILL), self.stations[cid, si]
            result.append(g._Strand(tube.piece, tube.radius_mm, *(g._scale(self.step, x) for x in shift),
                                    tuple(s[i] for s in start), tuple(s[i+1] for s in start)))
        return result

    def _wires_past_wires(self):
        limit = max(.25, rule_limit(self.ctx, self.a, "wire_gap_mm", self.loop.id) or 0.)
        self.stations = {}
        for cid, route in self.ctx.layout.routes.items():
            for si, span in enumerate(route.spans):
                if any((cid, si, i) in self.rows for i in range(len(span.pieces))):
                    now = routes.stations_of(span.pieces)
                    then = routes.stations_of([_moved(p, self.shift.get((cid, si, i), _STILL), self.step) if isinstance(p, m.Straight) else p
                                               for i, p in enumerate(span.pieces)])
                    self.stations[cid, si] = now, then
        keys, strands = list(self.rows), self._strands()
        moving = np.array([key in self.shift for key in keys])
        spans = {key: n for n, key in enumerate(dict.fromkeys(key[:2] for key in keys))}
        span = np.array([spans[key[:2]] for key in keys])
        shift = np.array([self.shift.get(key, _STILL) for key in keys])
        slides = shift[:, 0] != shift[:, 1]
        i, j = np.triu_indices(len(keys))
        apply = (moving[i] | moving[j]) & ~((shift[i] == shift[j]).all(axis=1) & ~slides[i])
        i, j = i[apply], j[apply]
        own = span[i] == span[j]
        self._own_wires(keys, strands, np.stack((i[own], j[own]), axis=1), span, limit)
        i, j = i[~own], j[~own]
        # Straights of one jacket slide along fixed parallel lines, which wire_gaps has certified with their lane permissions.
        lined = np.array([slides[x] and slides[y] and self._parallel(strands[x], strands[y]) for x, y in zip(i, j)], dtype=bool)
        self._other_wires(keys, strands, np.stack((i[~lined], j[~lined]), axis=1), limit)
        for x, y in zip(i[lined], j[lined]):
            self._sliding_pair(keys[x], keys[y], limit)

    def _parallel(self, one, two):
        axis = g._unit(self.step)
        return all(isinstance(s.piece, m.Straight) and g.length(m.Straight(g._ZERO, g._cross(g.tangent(s.piece, 0.), axis))) <= RESIDUAL
                   for s in (one, two))

    def _own_wires(self, keys, strands, pairs, span, limit):
        if not len(pairs):
            return
        labels, groups = np.unique(span[pairs[:, 0]], return_inverse=True)
        first = {int(n): keys[x][0] for x, n in enumerate(span)}
        apart = np.array([6*np.pi*2*strands[x].radius_mm for x in pairs[:, 0]])
        self._decided(keys, strands, pairs, groups, limit, "nonlocal self-clearance during payout",
                      [(self.loop.id, first[int(n)]) for n in labels], apart)

    def _other_wires(self, keys, strands, pairs, limit):
        if not len(pairs):
            return
        moving = [x if keys[x] in self.shift else y for x, y in pairs]
        names = sorted({keys[x][0] for x in moving})
        self._decided(keys, strands, pairs, np.array([names.index(keys[x][0]) for x in moving]), limit, "wire clearance during payout",
                      [(self.loop.id, cid) for cid in names])

    def _decided(self, keys, strands, pairs, groups, limit, label, names, apart=None):
        field = _PayoutGaps(strands,pairs,groups,limit,apart)
        while field.refine((field.lo < limit) & (field.hi >= limit)):
            pass
        routes.report_groups(self.a, field, keys, strands, pairs, groups, limit, label, "payout_wire_gap", names, apart)

    def _sliding_pair(self, one, two, limit):
        """Two parallel straights keep the distance of their lines, however far they slide."""
        tracks = [m.Tube(_track(self.rows[key].piece, self.shift[key], self.step), self.rows[key].radius_mm) for key in (one, two)]
        if settle(g._curve_steps(*tracks), limit).lo >= limit:
            return
        lanes = routes.lane_volumes(self.ctx, one[0]).keys() & routes.lane_volumes(self.ctx, two[0]).keys()
        permitted = [{lane: routes.station_intervals(track.piece, routes.lane_volumes(self.ctx, one[0])[lane]) for lane in lanes}
                     for track in tracks]
        # Straights that only grow are both at full length at the end; elsewhere two places need not be held at once.
        at_once = all(sorted(self.shift[key]) == [0., 1.] for key in (one, two))
        for w, v, exempt, maybe in routes.stretches(*permitted):
            needed = 0. if exempt else limit
            bound = settle(routes.restricted_steps(tracks[0], w, tracks[1], v), needed)
            if bound.lo < needed:
                hit = at_once and bound.hi < (0. if maybe else needed)
                self.a.add("fail" if hit else "blocked", (self.loop.id, one[0], two[0]),
                           "wire clearance during payout below required clearance", observed=bound, limit=needed, unit="mm",
                           refs=(routes.piece_path(*one), routes.piece_path(*two)), code="payout_wire_gap")


def _cohorts(ctx, a, loop, members, bundle):
    """Members that have to move as one: those on one connector, and all of a sleeved jacket."""
    jacketed = set(bundle.member_ids.value or ()) if bundle is not None and bundle.sleeve_od_mm is not None else set()
    cohorts = {}
    for member in members:
        cohorts.setdefault(member.connector, []).append(member)
    joined = [group for group in cohorts.values() if jacketed & {x.id for x in group}]
    if len(joined) > 1:
        rest = [group for group in cohorts.values() if group not in joined]
        cohorts = dict(enumerate([sum(joined, []), *rest]))
    result = []
    for group in cohorts.values():
        if len({x.stroke_mm for x in group}) > 1:
            a.add("fail", (loop.id, *(x.id for x in group)), "wires of one connector or jacket pay out by different strokes")
        else:
            result.append(group)
    return result


def _left_behind(ctx, a, loop, group):
    """A wire that ends on the travelling connector without a loop of its own would be torn off."""
    riders = set().union(*(_riders(ctx, member.connector) for member in group))
    for cid, route in sorted(ctx.layout.routes.items()):
        if cid not in {x.id for x in group} and route.spans and {route.spans[0].a.instance_id, route.spans[-1].b.instance_id} & riders:
            a.add("fail", (loop.id, cid), "wire on the travelling connector has no payout of its own")


def _clamp_spaces(ctx,gland,state):
    return tuple(v for key,service in ctx.scene.services.items()
                 if key.partition(":")[0] == gland and service.kind == "restraint"
                 for r in service.reserve_ids if (v := ctx.scene.solids.get(r)) is not None and
                 v.kind == "reserve" and v.owner == gland and state in v.states)


def _clamp_section(ctx,gland,point,axis,radius):
    datum = ctx.scene.frames[gland].origin_mm
    point = g._add(datum,g._scale(axis,g._dot(g._sub(point,datum),axis)))
    solid = m.Cylinder(g._sub(point,axis),g._add(point,axis),radius)
    return m.PlacedVolume(f"{gland}:clamp-section",gland,"reserve",g._WORLD,solid,g._ZERO,(),())


def _jacket_clamp(ctx, a, loop, members, bundle):
    """A clamp holds every wire on the straight that leaves the gland; the mast's also has to be near the inner shell and the gland."""
    path, mast = _loop_path(loop), role(ctx, loop.gland_id) == "gland_mast"
    if not mast and (bundle is None or bundle.clamp_distance_mm is None):
        return
    name = "mast restraint" if mast else "jacket clamp"
    limit = a.fact(loop.clamp_max_mm, path+"/clamp_max_mm", loop.id) if mast else None
    bundle_path = "rules.json#" + pointer("bundles", loop.id if bundle is None else bundle.id, "clamp_distance_mm")
    beyond = a.fact(None if bundle is None else bundle.clamp_distance_mm, bundle_path, loop.id)
    allowance = wall_allowance(ctx, a, loop.id) if mast else None
    if beyond is None or mast and limit is None:
        return
    if mast:
        a.upper(beyond, limit, loop.id, "along-sleeve distance to mast restraint", refs=(bundle_path, path+"/clamp_max_mm"))
    states = a.fact(ctx.inputs.rules.assembly_states,"rules.json#/assembly_states",loop.id)
    installed = states[0] if states else None
    spaces = _clamp_spaces(ctx,loop.gland_id,installed)
    sleeve_path = "rules.json#" + pointer("bundles",bundle.id,"sleeve_od_mm")
    sleeve = a.fact(bundle.sleeve_od_mm,sleeve_path,loop.id)
    guests = frozenset(bundle.member_ids.value or ())
    clearances = Clearances(a,0.,"clearance of the clamp space","service_gap")
    used = set()
    for cid in members:
        ids, waypoint = (loop.id, cid), routes.gland_waypoint(ctx, cid, loop.gland_id)
        crossed = None if waypoint is None or cid not in ctx.layout.routes else routes.passage(ctx, cid, waypoint)
        portal = None if waypoint is None else ctx.scene.portals.get(f"{loop.gland_id}:{waypoint.portal_id}")
        shell = routes.inner_shell(ctx, a, cid, loop.gland_id)
        if crossed is None or portal is None or shell is None:
            a.add("blocked", ids, f"distance to the {name} cannot be measured along an unrouted wire")
            continue
        si, i, station = crossed
        pieces = ctx.layout.routes[cid].spans[si].pieces
        at, inward = routes.linear_parameter(pieces[i], shell[0], shell[1])
        size = routes.length_bound(pieces[i])
        here = dist(pieces[i].a_mm, station)/size.hi
        window = next((w for w in routes.station_intervals(pieces[i], (portal,))[1] if w[0] <= here <= w[1]), None)
        if at is None or not 0 <= at <= 1 or window is None:
            a.add("fail", ids, "wire does not cross the inner shell on its straight through the gland", point=station)
            continue
        leave = window[1] if inward > 0 else window[0]
        run = abs(leave-float(at))*size.hi
        behind = 1.-leave if inward > 0 else leave
        holds = a.lower(m.IntervalBound(behind*size.lo, behind*size.hi), beyond, ids, f"straight from the gland to the {name}",
                        refs=(routes.piece_path(cid, si, i), bundle_path), point=station)
        if holds == "pass" and sleeve is not None and installed is not None:
            t = leave + (beyond / size.hi if inward > 0 else -beyond / size.hi)
            clamp = g.point(pieces[i],t)
            axis = g._unit(g._sub(pieces[i].b_mm,pieces[i].a_mm))
            section = _clamp_section(ctx,loop.gland_id,clamp,axis,sleeve/2)
            local = [v for v in spaces if settle(g._contained_steps(section,(v,),inflated=False),-RESIDUAL).lo >= -RESIDUAL]
            if not local:
                a.add("provisional",ids,"clamp space not modelled",refs=(bundle_path,sleeve_path),point=clamp)
            for v in local:
                if v.key not in used:
                    reserve_hits(ctx,a,v,clearances,allowed_wires=guests,state=installed)
                    used.add(v.key)
        low, high = abs(leave-float(at))*size.lo+beyond, run+beyond
        if mast and (allowance is not None or low > limit):
            extra = allowance or 0.
            a.upper(m.IntervalBound(low+extra, high+extra), limit, ids,
                    f"centreline distance to the mast restraint, {high:.3f} mm from the modelled inner shell plus {extra:g} mm wall allowance,",
                    refs=(shell[2], bundle_path, "rules.json#/limits/inner_wall_datum_allowance_mm"), point=station)
    clearances.report()


def service_loops(ctx, a):
    report_unknown_solids(ctx, a, HARD, exterior=True)
    loops, tubes = ctx.inputs.rules.loops, {(cid, si, i): tube for cid, si, i, tube in ctx.shared(routes.tubes)}
    for id, instance in sorted(ctx.inputs.schedule.instances.items()):
        if instance.role in ("gland_mast", "gland_leg", "gland_key") and not any(x.gland_id == id for x in loops.values()):
            a.add("fail", id, "required gland service loop is missing")
    reserves = Clearances(a, 0., "clearance of a service reserve", "service_gap")
    for id, loop in sorted(loops.items()):
        path = _loop_path(loop)
        listed = a.fact(loop.members, path+"/members", id) or ()
        for name in ("min_extra_mm", "min_recoverable_mm"):
            a.fact(getattr(loop, name), path+"/"+name, id)
        # A gland may hold its wires in several lanes; the clamp belongs to one of them.
        bundle = min((x for x in ctx.inputs.rules.bundles.values() if x.mount_instance_id == loop.gland_id),
                     key=lambda x: (x.clamp_distance_mm is None, x.sleeve_od_mm is None, x.id), default=None)
        _jacket_clamp(ctx, a, loop, listed, bundle)
        reserve = ctx.scene.solids.get(f"{loop.gland_id}:{loop.reserve_id}")
        if reserve is None:
            a.add("blocked", id, "service loop reserve is unknown")
            continue
        reserve_hits(ctx, a, reserve, reserves, allowed_wires=listed)
        members = [x for cid in listed if (x := _member(ctx, a, loop, cid)) is not None]
        for member in members:
            witness = next(w for w in ctx.layout.routes[member.id].loop_witnesses if w.loop.id == id)
            tube = tubes.get((member.id, member.span, member.payout))
            if tube is None:
                a.add("blocked", (id, member.id), "loop tube diameter is unknown")
            else:
                _loop_extent(ctx, a, loop, member, witness, reserve, tube.radius_mm)
        if members:
            a.add("pass", (id, loop.gland_id), "payout is a service stroke with its cap loose: clamp released for payout", refs=(path,))
        for group in _cohorts(ctx, a, loop, members, bundle):
            _left_behind(ctx, a, loop, group)
            if all((x.id, x.span, x.payout) in tubes for x in group):
                _Stroke(ctx, a, loop, group, tubes).check()
    reserves.report()
