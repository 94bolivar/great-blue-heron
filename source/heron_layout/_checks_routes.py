"""Independent route predicates; no routing verdict or layout permission is authoritative."""

from __future__ import annotations

from fractions import Fraction
from functools import partial
from itertools import combinations, pairwise
from math import atan2, cos, dist, hypot, inf, isfinite, isqrt, nextafter, pi, sin, ulp
from typing import NamedTuple

import numpy as np

from . import geometry as g, model as m
from .geometry import _cross, _dot, _scale, _sub
from .catalogue import _lead_definition
from ._checks_common import (
    HARD, RESIDUAL as _JOINT, Clearances, _unknown_solids, access_guests, exit_option, expected_end, fact_refs, is_known, nut_tool,
    part, part_ref, pointer, relief_lanes, report_unknown_solids, role, rule_limit, settle, wall_allowance, wall_at, wall_shell,
)

_UNIT = 1e-9
_FULL = ((0., 1.),)


def _axis_angle(a, b):
    return atan2(hypot(*_cross(a, b)), _dot(a, b))


def _valid_piece(p):
    if isinstance(p, m.Straight):
        size = g.length(p)
        return 0 < size < inf
    return (isinstance(p, m.Arc) and p.radius_mm > 0 and 0 < p.sweep_rad <= pi/2 and
            0 < g.length(p) < inf and
            abs(hypot(*p.radial0)-1) <= _UNIT and abs(hypot(*p.tangent0)-1) <= _UNIT and
            abs(_dot(p.radial0, p.tangent0)) <= _UNIT)


def _joint(left, right):
    return (dist(g.point(left, 1.), g.point(right, 0.)),
            _axis_angle(g.tangent(left, 1.), g.tangent(right, 0.)))


def valid_chain(pieces):
    return (bool(pieces) and isinstance(pieces[0], m.Straight) and isinstance(pieces[-1], m.Straight) and
            all(_valid_piece(p) for p in pieces) and
            all(type(p) is not type(q) and max(_joint(p, q)) <= _JOINT for p, q in pairwise(pieces)))


def _span_path(cid, si):
    return "layout.json#" + pointer("routes", cid, "spans", si)


def piece_path(cid, si, i):
    return _span_path(cid, si) + f"/pieces/{i}"


def _routing(ctx):
    for cid, route in sorted(ctx.layout.routes.items()):
        for i, span in enumerate(route.spans):
            yield cid, i, span


def _diameter(ctx, cid, span, a=None):
    """The greatest outside diameter of a span's wire, None when unknown; an audit also gets the reason."""
    profile = ctx.inputs.wire_profiles.get(span.profile_id)
    if profile is None:
        if a is not None:
            a.add("blocked", (cid, span.profile_id), "wire outside diameter unknown")
        return None
    od, tol = profile.od_mm.value, profile.od_tolerance_mm.value
    if od is None or tol is None:
        return None
    if od <= 0 or not 0 <= tol < od or not isfinite(od+tol):
        if a is not None:
            a.add("fail", (cid, span.profile_id), "invalid wire outside-diameter interval",
                  refs=("parts.json#" + pointer("wire_profiles", span.profile_id),))
        return None
    return _round_fraction(Fraction(od)+Fraction(tol), True)


def tubes(ctx):
    """Every resolved piece as (conductor ID, span index, piece index, upper-radius tube)."""
    found = []
    for cid, si, span in _routing(ctx):
        diameter = _diameter(ctx, cid, span)
        if diameter is not None:
            found.extend((cid, si, i, m.Tube(p, diameter/2)) for i, p in enumerate(span.pieces) if _valid_piece(p))
    return tuple(found)


def subpiece(piece, lo, hi):
    """Restrict a piece to a normalized-arclength interval, retaining its geometry."""
    if lo == 0. and hi == 1.:
        return piece
    if isinstance(piece, m.Straight) or hi == lo:
        return m.Straight(g.point(piece, lo), g.point(piece, hi))
    theta = lo*piece.sweep_rad
    c, s = cos(theta), sin(theta)
    return m.Arc(piece.centre_mm, tuple(c*x+s*y for x, y in zip(piece.radial0, piece.tangent0)),
                 g.tangent(piece, lo), piece.radius_mm, (hi-lo)*piece.sweep_rad)


def _join(windows):
    out = []
    for lo, hi in sorted(windows):
        if out and lo <= out[-1][1]:
            out[-1] = (out[-1][0], max(hi, out[-1][1]))
        else:
            out.append((lo, hi))
    return tuple(out)


def _intersect(left, right):
    return _join((max(a, c), min(b, d)) for a, b in left for c, d in right if max(a, c) <= min(b, d))


def _outside(windows):
    lo = 0.
    for a, b in windows:
        if lo < a:
            yield lo, a
        lo = max(lo, b)
    if lo < 1.:
        yield lo, 1.


def covers(windows, lo, hi):
    return any(a <= lo and hi <= b for a, b in windows)


def _outside_point(piece, windows, lo, hi):
    if lo == hi:
        return g.point(piece, lo)
    for a, b in _outside(windows):
        left, right = max(lo, a), min(hi, b)
        if left < right:
            return g.point(piece, (left+right)/2)
    return None


def _round_fraction(value, upper):
    result = float(value)
    if (result < value if upper else result > value):
        return nextafter(result, inf if upper else -inf)
    return result


def _sq(v):
    return sum(x*x for x in v)


def _sqrt_fraction(value, upper):
    if not value:
        return Fraction(0)
    num, den = value.numerator, value.denominator
    shift = 64-(num.bit_length()-den.bit_length())//2
    if shift >= 0:
        units = 1 << shift
        root = Fraction(isqrt((num << (2*shift))//den), units)
        step = Fraction(1, units)
    else:
        units = 1 << -shift
        root = Fraction(isqrt(num//(den << (-2*shift)))*units)
        step = units
    return root+step if upper and root*root < value else root


def _clip_planes(volume, section):
    solid, frame = volume.solid, volume.frame
    if isinstance(solid, m.Box):
        for i, axis in enumerate(frame.basis):
            if section and i == 2:
                continue
            yield axis, frame.origin_mm, solid.hi_mm[i]
            yield _scale(axis, -1.), frame.origin_mm, -solid.lo_mm[i]
    else:
        vertices = tuple(g.transform(frame, p) for p in solid.vertices_mm)
        for face in solid.faces:
            anchor = vertices[face[0]]
            for i, j in pairwise(face[1:]):
                normal = _cross(_sub(vertices[i], anchor), _sub(vertices[j], anchor))
                size = hypot(*normal)
                if size:
                    yield _scale(normal, 1/size), anchor, 0.
                    break


def _cylinder(volume, *, exact=False):
    s = volume.solid
    if exact:
        col = next(i for i, (x, y) in enumerate(zip(s.a_mm, s.b_mm)) if x != y)
        step = Fraction(s.b_mm[col])-Fraction(s.a_mm[col])
        axis = _scale(volume.frame.basis[col], 1. if step > 0 else -1.)
        origin = tuple(Fraction(o)+sum(Fraction(x)*Fraction(y) for x, y in zip(row, s.a_mm))
                       for o, row in zip(volume.frame.origin_mm, zip(*volume.frame.basis)))
        return origin, axis, abs(step), s.radius_mm
    origin = g.transform(volume.frame, s.a_mm)
    local_direction = _sub(s.b_mm, s.a_mm)
    direction = tuple(_dot(row, local_direction) for row in zip(*volume.frame.basis))
    size = hypot(*direction)
    return origin, _scale(direction, 1/size), size, s.radius_mm


def _linear_clip(p, planes, radius, error):
    lo, hi = Fraction(0), Fraction(1)
    for normal, origin, offset in planes:
        n = tuple(map(Fraction, normal))
        base = sum(k*(Fraction(x)-Fraction(o)) for k, x, o in zip(n, p.a_mm, origin))
        change = sum(k*(Fraction(x)-Fraction(y)) for k, x, y in zip(n, p.b_mm, p.a_mm))
        remaining = Fraction(offset)-Fraction(radius)+Fraction(error)-base
        if change > 0:
            hi = min(hi, remaining/change)
        elif change < 0:
            lo = max(lo, remaining/change)
        elif remaining < 0:
            return ()
        if lo > hi:
            return ()
    return ((lo, hi),)


def _radial_clip(p, origin, axis, radius, upper):
    if radius < 0:
        return ()
    # In a circular section the squared offset is |(p-origin) x axis|².
    # Rational coefficients preserve a tangent or axial line without an epsilon.
    q = tuple(Fraction(x)-Fraction(y) for x, y in zip(p.a_mm, origin))
    d = tuple(Fraction(y)-Fraction(x) for x, y in zip(p.a_mm, p.b_mm))
    axis = tuple(map(Fraction, axis))
    q, d = _cross(q, axis), _cross(d, axis)
    k = _sq(d)
    c = _sq(q) - radius*radius*_sq(axis)
    if not k:
        return _FULL if c <= 0 else ()
    b = sum(x*y for x, y in zip(q, d))
    disc = b*b-k*c
    if disc < 0:
        return ()
    # Bound the square root before cancellation at either root.
    root = _sqrt_fraction(disc/(k*k), upper)
    lo, hi = max(Fraction(0), -b/k-root), min(Fraction(1), -b/k+root)
    return ((lo, hi),) if lo <= hi else ()


def _station_error(piece, volume):
    b = g.bounds(piece)
    solid = volume.solid
    if isinstance(solid, m.Box):
        sizes = (*solid.lo_mm, *solid.hi_mm)
    elif isinstance(solid, m.Cylinder):
        sizes = (*solid.a_mm, *solid.b_mm, solid.radius_mm)
    else:
        sizes = (max(abs(x) for v in solid.vertices_mm for x in v),)
    values = (*b.lo_mm, *b.hi_mm, *volume.frame.origin_mm, *sizes)
    if isinstance(piece, m.Arc):
        values = (*values, *piece.centre_mm, piece.radius_mm)
    scale = max(1., *map(abs, values))
    basis = volume.frame.basis
    residual = max(sum(abs(_dot(a, b)-(i == j)) for j, b in enumerate(basis)) for i, a in enumerate(basis))
    return 512*ulp(scale)+8*scale*residual


def station_intervals(piece, regions, *, radius_mm=0., section=False):
    """Return (certain windows, possible windows) in normalized arclength.

    Positive radius erodes the region: the centre may authorize a whole tube ball
    only in the certain windows. `section` ignores the axial caps of a cutout.
    """
    certain, possible = [], []
    for region in regions:
        cyl = isinstance(region.solid, m.Cylinder)
        exact = isinstance(piece, m.Straight) and g._cardinal(region.frame) and (
            isinstance(region.solid, m.Box) or cyl and
            sum(x != y for x, y in zip(region.solid.a_mm, region.solid.b_mm)) == 1)
        if cyl:
            origin, axis, size, radius = _cylinder(region, exact=exact)
            planes = () if section else ((axis, origin, size), (_scale(axis, -1.), origin, 0.))
        else:
            planes = tuple(_clip_planes(region, section))
        error = 0. if exact else _station_error(piece, region)
        if isinstance(piece, m.Straight):
            for output, upper in ((certain, False), (possible, True)):
                err = error if upper else -error
                window = _linear_clip(piece, planes, radius_mm, err)
                if cyl and window:
                    window = _intersect(window, _radial_clip(piece, origin, axis,
                                        Fraction(radius)-Fraction(radius_mm)+Fraction(err), upper))
                output.extend(window)
            continue
        # Signed half-space and radial margins have Lipschitz constant one.
        # Midpoints may witness failure, but only a full enclosure proves coverage.
        speed = g.length(piece) * hypot(hypot(*piece.radial0), hypot(*piece.tangent0))
        queue = [(0., 1.)]
        for _ in range(8192):
            if not queue:
                break
            lo, hi = queue.pop()
            mid = (lo+hi)/2.
            p = g.point(piece, mid)
            margin = min((offset-_dot(_sub(p, origin), n) for n, origin, offset in planes), default=inf)
            if cyl:
                margin = min(margin, radius-hypot(*_cross(_sub(p, origin), axis)))
            reach = speed*(hi-lo)/2+error
            if margin-reach >= radius_mm:
                certain.append((lo, hi))
                possible.append((lo, hi))
            elif margin+reach >= radius_mm:
                if reach <= _JOINT/4 or mid in (lo, hi):
                    possible.append((lo, hi))
                else:
                    queue.extend(((mid, hi), (lo, mid)))
        possible.extend(queue)
    certain, possible = _join(certain), _join(possible)
    if isinstance(piece, m.Straight):
        # Coalesce exact line windows first: directed rounding must not open
        # a phantom gap at a shared free-cell or lane face.
        inner = tuple((_round_fraction(x, True), _round_fraction(y, False)) for x, y in certain)
        outer = tuple((_round_fraction(x, False), _round_fraction(y, True)) for x, y in possible)
        return tuple((x, y) for x, y in inner if x <= y), _join(outer)
    return certain, possible


def route_primitives(ctx, a):
    for cid, si, span in _routing(ctx):
        root = _span_path(cid, si)
        limit = rule_limit(ctx, a, "max_turn_rad", cid) if any(isinstance(p, m.Arc) for p in span.pieces) else None
        if not span.pieces or not isinstance(span.pieces[0], m.Straight) or not isinstance(span.pieces[-1], m.Straight):
            a.add("fail", cid, "span must start and end with a positive straight", refs=(root,))
        for i, p in enumerate(span.pieces):
            ref = piece_path(cid, si, i)
            a.note(ref)
            if not _valid_piece(p):
                if isinstance(p, m.Arc) and p.sweep_rad > pi/2:
                    a.upper(p.sweep_rad, min(pi/2, limit) if limit is not None else pi/2,
                           cid, "arc turn", refs=(ref,), unit="rad")
                else:
                    a.add("fail", cid, "invalid line or circular arc representation", refs=(ref,))
            elif isinstance(p, m.Arc) and limit is not None:
                a.upper(p.sweep_rad, min(pi/2, limit), cid, "arc turn", refs=(ref,), point=g.point(p, 0.), unit="rad")
        for i, (p, q) in enumerate(pairwise(span.pieces)):
            if not _valid_piece(p) or not _valid_piece(q):
                continue
            refs = (piece_path(cid, si, i), piece_path(cid, si, i+1))
            if type(p) is type(q):
                a.add("fail", cid, "span pieces do not alternate straight and arc", refs=refs, point=g.point(p, 1.))
            gap, angle = _joint(p, q)
            if gap > _JOINT:
                a.upper(gap, _JOINT, cid, "centreline joint residual", refs=refs, point=g.point(p, 1.))
            if angle > _JOINT:
                a.upper(angle, _JOINT, cid, "signed tangent joint residual", refs=refs, point=g.point(p, 1.), unit="rad")


def waypoint_binding(ctx, cid, wp):
    penetration = ctx.inputs.rules.penetrations.get(wp.mount_instance_id)
    return (wp.conductor_id == cid and (wp.portal_id is None or
            penetration is not None and penetration.portal_id == wp.portal_id))


def _waypoint_geometry(ctx, wp):
    if ctx.scene is None or wp.local_axis.value is None or wp.local_station_mm.value is None:
        return None
    f = ctx.scene.frames.get(wp.mount_instance_id)
    pen = ctx.inputs.rules.penetrations.get(wp.mount_instance_id)
    pose = ctx.layout.placement.poses.get(wp.mount_instance_id)
    if pen is not None and pose is not None and pen.bearing_face.value == "outer":
        wall = next((w for w in ctx.inputs.enclosure.walls.values() if w.mount_id == pose.mount_id), None)
        if wall is not None and is_known(wall.thickness_mm):
            lo, hi = wall.thickness_mm.value
            if lo != hi:
                return None
        elif wp.local_station_mm.value[2] < 0.:
            # Exterior stations use the same named scenario as exterior terminal exits.
            thickness = wall.exterior_scenario_mm.value if wall is not None else None
            if f is None or thickness is None:
                return None
            f = m.Frame(g.transform(f, (0., 0., -thickness)), f.basis)
    if f is None:
        return None
    axis = tuple(_dot(row, wp.local_axis.value) for row in zip(*f.basis))
    return g.transform(f, wp.local_station_mm.value), axis


def _station_hits(route, origin, axis):
    aligned, misaligned = [], []
    for si, span in enumerate(route.spans):
        for i, p in enumerate(span.pieces):
            if not isinstance(p, m.Straight) or not _valid_piece(p):
                continue
            u = g.tangent(p, 0.)
            t = _dot(_sub(origin, p.a_mm), u)
            size = g.length(p)
            if 0 <= t <= size and dist(g.point(p, t/size), origin) <= _JOINT:
                sample = (si, i, t, size)
                (aligned if _axis_angle(u, axis) <= _JOINT else misaligned).append(sample)
    return aligned, misaligned


def _waypoint_offsets(piece, station):
    delta = tuple(Fraction(y)-Fraction(x) for x, y in zip(piece.a_mm, piece.b_mm))
    square = _sq(delta)
    projection = sum((Fraction(x)-Fraction(y))*d for x, y, d in zip(station, piece.a_mm, delta))
    lo, hi = _sqrt_fraction(square, False), _sqrt_fraction(square, True)
    return tuple(m.IntervalBound(_round_fraction(max(0, num)/hi, False),
                                 _round_fraction(max(0, num)/lo, True)) for num in (projection, square-projection))


class _Need(NamedTuple):
    """Straight length a piece has to keep before and after a point: its end "a" or "b", or a waypoint station."""
    name: str
    at: str | m.Vec3
    before: float
    after: float
    refs: tuple


def gland_waypoint(ctx, cid, gland):
    conductor = ctx.inputs.schedule.conductors.get(cid)
    via = () if conductor is None else conductor.via.value or ()
    found = [wp for id in via if (wp := ctx.inputs.rules.waypoints.get(id)) is not None and wp.mount_instance_id == gland and
             wp.portal_id is not None and waypoint_binding(ctx, cid, wp)]
    return found[0] if len(found) == 1 else None


def passage(ctx, cid, waypoint):
    """The one straight that crosses a waypoint along its signed axis, as (span, piece, station), else None."""
    placed = _waypoint_geometry(ctx, waypoint)
    if placed is None:
        return None
    hits, bad = _station_hits(ctx.layout.routes[cid], *placed)
    return None if len(hits) != 1 or bad else (hits[0][0], hits[0][1], placed[0])


def straight_needs(ctx, cid):
    """The straight lengths every piece has to hold, surplus included: at its terminals and around its waypoints."""
    route, needs = ctx.layout.routes[cid], {}
    limit = ctx.inputs.rules.limits.get("straight_surplus_mm")
    surplus = max(2., (None if limit is None else limit.value) or 2.)
    for si, span in enumerate(route.spans):
        for end, ref, i in (("a", span.a, 0), ("b", span.b, len(span.pieces)-1)):
            option, path = exit_option(ctx, ref)
            required = None if option is None else option.required_straight_mm.value
            if required is not None and span.pieces:
                before, after = (0., required+surplus) if end == "a" else (required+surplus, 0.)
                needs.setdefault((si, i), []).append(_Need(ref.instance_id, end, before, after, (path,)))
    conductor = ctx.inputs.schedule.conductors.get(cid)
    for id in (conductor.via.value or ()) if conductor is not None else ():
        waypoint = ctx.inputs.rules.waypoints.get(id)
        if waypoint is None or not waypoint_binding(ctx, cid, waypoint):
            continue
        crossed = passage(ctx, cid, waypoint)
        before, after = waypoint.straight_before_mm.value, waypoint.straight_after_mm.value
        if crossed is not None and None not in (before, after):
            si, i, station = crossed
            needs.setdefault((si, i), []).append(
                _Need(id, station, before+surplus, after+surplus, ("rules.json#" + pointer("waypoints", id),)))
    return needs


def hold_needs(a, subjects, piece, needs, refs):
    """Certify that a straight holds every required length, and that no two of them share a stretch of it."""
    size, windows = length_bound(piece), []
    for need in needs:
        ids, cited = (*subjects, need.name), (*refs, *need.refs)
        if need.at in ("a", "b"):
            a.lower(size, need.before+need.after, ids, "termination straight including surplus", refs=cited,
                    point=g.point(piece, float(need.at == "b")))
            at = Fraction(size.hi if need.at == "b" else 0.)
        else:
            offsets = _waypoint_offsets(piece, need.at)
            for length, bound, side in zip((need.before, need.after), offsets, ("approach", "departure")):
                a.lower(bound, length, ids, f"waypoint {side} straight including surplus", refs=cited, point=need.at)
            at = Fraction(offsets[0].lo)
        windows.append((at-Fraction(need.before), at+Fraction(need.after), need.name, cited))
    for left, right in pairwise(sorted(windows)):
        # Stations along one line; what rounding adds is far below the joint residual.
        overlap = float(left[1]-right[0])
        if overlap > _JOINT:
            a.add("fail", (*subjects, left[2], right[2]), "required straights overlap on one line", observed=overlap, limit=0.,
                  unit="mm", refs=(*left[3], *right[3]))


def _termination(ctx, a, cid, si, span, end, ref):
    tag, i = ("b", len(span.pieces)-1) if end else ("a", 0)
    root = _span_path(cid, si) + f"/{tag}"
    option, op = exit_option(ctx, ref)
    subjects = (cid, ref.instance_id, ref.terminal_id)
    if option is None:
        a.add("fail", subjects, "span endpoint does not name a real termination option and slot", refs=(root,))
        return
    profiles = option.allowed_profiles.value
    if profiles is not None and span.profile_id not in profiles:
        a.add("fail", subjects, "termination does not accept the span profile", refs=(root, op+"/allowed_profiles"))
    term = ctx.scene.terminals.get(ref) if ctx.scene is not None else None
    if term is None:
        a.add("blocked", subjects, "wire exit or its required geometry unknown", refs=(root, op))
        return
    if not span.pieces:
        a.add("fail", subjects, "missing termination straight", refs=(root,))
        return
    p = span.pieces[i]
    refs = (root, piece_path(cid, si, i), *term.fact_refs)
    if not isinstance(p, m.Straight) or not _valid_piece(p):
        a.add("fail", subjects, "termination requires a positive straight", refs=refs)
        return
    start = g.point(p, float(end))
    axis = _scale(g.tangent(p, float(end)), -1. if end else 1.)
    residual, angle = dist(start, term.point_mm), _axis_angle(axis, term.outward_axis)
    if residual > _JOINT:
        a.upper(residual, _JOINT, subjects, "wire-exit position residual", refs=refs, point=start)
    if angle > _JOINT:
        a.upper(angle, _JOINT, subjects, "outward exit-axis residual", refs=refs, point=start, unit="rad")


def _waypoint_order(ctx, a, cid, route):
    """Every scheduled waypoint is crossed exactly once, along its axis and in schedule order."""
    conductor = ctx.inputs.schedule.conductors.get(cid)
    root = "schedule.json#" + pointer("conductors", cid, "via")
    last = None
    for waypoint in (conductor.via.value or ()) if conductor is not None else ():
        wp = ctx.inputs.rules.waypoints.get(waypoint)
        ids, refs = (cid, waypoint), (root, "rules.json#" + pointer("waypoints", waypoint))
        if wp is None or not waypoint_binding(ctx, cid, wp):
            a.add("fail", ids, "waypoint has the wrong conductor, fitting or portal", refs=refs)
            continue
        placed = _waypoint_geometry(ctx, wp)
        if placed is None:
            a.add("blocked", ids, "waypoint station or bearing transform unresolved", refs=refs)
            continue
        if wp.portal_id is not None and f"{wp.mount_instance_id}:{wp.portal_id}" not in ctx.scene.portals:
            a.add("blocked", ids, "scheduled portal geometry unresolved", refs=refs)
        hits, bad = _station_hits(route, *placed)
        if len(hits) != 1 or bad:
            a.add("fail", ids, "waypoint must be crossed exactly once on an uninterrupted straight with the signed axis",
                  point=placed[0], refs=refs)
            continue
        if last is not None and hits[0][:3] <= last:
            a.add("fail", ids, "waypoints are out of schedule order", point=placed[0], refs=refs)
        last = hits[0][:3]


def terminations(ctx, a):
    if ctx.scene is None:
        a.add("blocked", "scene", "terminal and waypoint geometry unknown")
    rule_limit(ctx, a, "straight_surplus_mm", "routes")
    for cid, route in sorted(ctx.layout.routes.items()):
        for si, span in enumerate(route.spans):
            _termination(ctx, a, cid, si, span, 0, span.a)
            _termination(ctx, a, cid, si, span, 1, span.b)
        _waypoint_order(ctx, a, cid, route)
        for (si, i), needs in sorted(ctx.shared(straight_needs, cid).items()):
            p = route.spans[si].pieces[i]
            if isinstance(p, m.Straight) and _valid_piece(p):
                hold_needs(a, (cid,), p, needs, (piece_path(cid, si, i),))


def _bend_min(ctx, cid, span, od, floor, a=None):
    profile = ctx.inputs.wire_profiles.get(span.profile_id)
    own = profile.bend_multiplier if profile is not None else None
    if own is None:
        extra = None
    elif a is None:
        if own.value is None:
            return None
        extra = own.value
    else:
        extra = a.fact(own, "parts.json#"+pointer("wire_profiles", span.profile_id, "bend_multiplier"), cid)
        if extra is None:
            return None
    if floor is None or od is None:
        return None
    return max(6., floor, extra if extra is not None else 6.)*od


def bend_radii(ctx, a):
    for cid, si, span in _routing(ctx):
        arcs = tuple((i, p) for i, p in enumerate(span.pieces) if isinstance(p, m.Arc))
        if not arcs:
            continue
        od = _diameter(ctx, cid, span, a)
        floor = rule_limit(ctx, a, "bend_od_multiple", cid)
        required = _bend_min(ctx, cid, span, od, floor, a)
        for i, p in arcs:
            known = required if required is not None else max(6., floor if floor is not None else 6.)*od if od is not None else None
            if known is not None and (required is not None or p.radius_mm < known):
                a.lower(p.radius_mm, known, (cid, span.profile_id), "centreline bend radius at upper OD",
                       refs=(piece_path(cid, si, i),), point=p.centre_mm)


def _splice_findings(ctx, cid):
    """What breaks the physical links of a route: outcome, subjects, message and refs; not a splice count or a proximity."""
    route, found = ctx.layout.routes[cid], []
    root = "layout.json#" + pointer("routes", cid)

    def fail(ids, message, *refs):
        found.append(("fail", ids, message, refs))

    if len(route.spans) != len(route.splice_ids)+1 or len(set(route.splice_ids)) != len(route.splice_ids):
        fail(cid, "each named splice needs two ordered, physical adjoining spans", root)
    conductor = ctx.inputs.schedule.conductors.get(cid)
    if conductor is None or route.conductor_id != cid:
        fail(cid, "route does not name its scheduled conductor", root)
        return tuple(found)
    if route.spans:
        for landing, actual in ((conductor.a_landing_id, route.spans[0].a), (conductor.b_landing_id, route.spans[-1].b)):
            if expected_end(ctx, landing) != actual:
                fail((cid, landing), "physical route end does not match the selected schedule landing",
                     "layout.json#" + pointer("placement", "assignments", landing), root)
    if not route.splice_ids:
        return tuple(found)
    spath = "schedule.json#" + pointer("conductors", cid, "splice_part_ids")
    approved = conductor.splice_part_ids.value or ()
    for i, sid in enumerate(route.splice_ids):
        ids, path = (cid, sid), "layout.json#" + pointer("splices", sid)
        splice = ctx.layout.splices.get(sid)
        if splice is None or (splice.id, splice.conductor_id) != (sid, cid):
            fail(ids, "listed splice has no placed body on this conductor", root, path)
            continue
        definition = ctx.inputs.parts.get(splice.part_id)
        if definition is None or splice.part_id not in approved:
            fail(ids, "placed splice part is not approved for this conductor", path, spath)
            continue
        if "splice" not in (definition.role_tags.value or ()):
            fail(ids, "intermediate part is not a splice", path, spath)
        if i+1 >= len(route.spans):
            continue
        before, after = route.spans[i], route.spans[i+1]
        ends = before.b, after.a
        ports = tuple(next((t for t in definition.terminals if t.id == r.terminal_id), None) for r in ends)
        options = tuple(exit_option(ctx, r) for r in ends)
        if any(r.instance_id != sid for r in ends) or ends[0].terminal_id == ends[1].terminal_id or (
                None in ports or any(option is None for option, _ in options)):
            fail(ids, "splice endpoints are not two distinct terminals of its placed body", root, path)
            continue
        nodes, size = {ports[0].electrical_node}, 0
        while len(nodes) > size:
            size = len(nodes)
            nodes |= {b for edge in definition.internal_edges if edge.kind == "common" and edge.condition is None
                      for x, b in ((edge.a_node, edge.b_node), (edge.b_node, edge.a_node)) if x in nodes}
        if ports[1].electrical_node not in nodes or len(nodes) < 2:
            fail(ids, "splice has no declared common through-path", path, part_ref(definition.id, "internal_edges"))
        for span, (option, ref) in zip((before, after), options):
            profiles = option.allowed_profiles.value
            if profiles is not None and span.profile_id not in profiles:
                fail(ids, "splice opening does not accept the actual span wire profile", path, ref)
        bodies = tuple(f"{sid}:{v.id}" for v in definition.volumes if v.kind == "body")
        if not bodies:
            fail(ids, "splice part has no physical body", path)
        elif ctx.scene is None or any(key not in ctx.scene.solids for key in bodies) or any(
                ref not in ctx.scene.terminals for ref in ends):
            found.append(("blocked", ids, "placed splice body and exits are unresolved", (path,)))
    return tuple(found)


def _splice_chain(ctx, a, cid):
    """Report the physical links of a route. True when no link is known to be broken."""
    findings = ctx.shared(_splice_findings, cid)
    for outcome, ids, message, refs in findings:
        a.add(outcome, ids, message, refs=refs)
    return all(outcome != "fail" for outcome, *_ in findings)


def length_bound(piece):
    if isinstance(piece, m.Arc):
        exact = Fraction(piece.radius_mm)*Fraction(piece.sweep_rad)
        return m.IntervalBound(_round_fraction(exact, False), _round_fraction(exact, True))
    delta = tuple(Fraction(x)-Fraction(y) for x, y in zip(piece.a_mm, piece.b_mm) if x != y)
    if len(delta) <= 1:
        size = abs(delta[0]) if delta else Fraction(0)
        return m.IntervalBound(_round_fraction(size, False), _round_fraction(size, True))
    square = _sq(delta)
    return m.IntervalBound(_round_fraction(_sqrt_fraction(square, False), False),
                           _round_fraction(_sqrt_fraction(square, True), True))


def _sum_bounds(bounds):
    pairs = [(b.lo, b.hi) if isinstance(b, m.IntervalBound) else (b, b) for b in bounds]
    return m.IntervalBound(_round_fraction(sum((Fraction(lo) for lo, _ in pairs), Fraction(0)), False),
                           _round_fraction(sum((Fraction(hi) for _, hi in pairs), Fraction(0)), True))


def _point_at_station(pieces, ends, station):
    for p, (lo, hi) in zip(pieces, pairwise(ends)):
        if station <= hi:
            return g.point(p, (station-lo)/(hi-lo))
    return g.point(pieces[-1], 1.)


def stations_of(pieces):
    stations = [0.]
    for p in pieces:
        stations.append(stations[-1]+g.length(p))
    return stations


def route_topology(ctx, a):
    for cid, route in sorted(ctx.layout.routes.items()):
        _splice_chain(ctx, a, cid)
        found = set()
        for i, witness in enumerate(route.loop_witnesses):
            interval = witness.loop
            ids = (cid, interval.id)
            path = "layout.json#" + pointer("routes", cid, "loop_witnesses", i)
            lp = ctx.inputs.rules.loops.get(interval.id)
            if lp is None or interval.id in found or not 0 <= interval.span_index < len(route.spans):
                a.add("fail", ids, "undeclared, repeated or out-of-span service loop", refs=(path,))
                continue
            found.add(interval.id)
            rule = "rules.json#" + pointer("loops", interval.id)
            members = a.fact(lp.members, rule+"/members", ids)
            if members is not None and cid not in members:
                a.add("fail", ids, "conductor is not a scheduled member of this loop", refs=(path, rule))
                continue
            span = route.spans[interval.span_index]
            if not valid_chain(span.pieces):
                a.add("blocked", ids, "a continuous tangent path is required to resolve loop stations", refs=(path,))
                continue
            stations = stations_of(span.pieces)
            if not 0 <= interval.s0_mm < interval.s1_mm <= stations[-1]:
                a.add("fail", ids, "service loop has an invalid station interval", refs=(path,),
                      observed=interval.s1_mm, limit=stations[-1], unit="mm")
                continue
            entry = _point_at_station(span.pieces, stations, interval.s0_mm)
            exit = _point_at_station(span.pieces, stations, interval.s1_mm)
            if dist(entry, exit) <= _JOINT:
                a.add("fail", ids, "claimed service detour returns to its entry station", refs=(path,), point=entry)
            reserve_key = f"{lp.gland_id}:{lp.reserve_id}"
            reserve = ctx.scene.solids.get(reserve_key) if ctx.scene is not None else None
            if reserve is None:
                a.add("blocked", ids, "service loop has no resolved reserve", refs=(path, rule))
                continue
            # An interval may end on a face of the reserve (K18), where rounding decides the last 1e-7 mm.
            for p, (lo, hi) in zip(span.pieces, pairwise(stations)):
                left, right = max(lo, interval.s0_mm+_JOINT), min(hi, interval.s1_mm-_JOINT)
                if left >= right:
                    continue
                u, v = (left-lo)/(hi-lo), (right-lo)/(hi-lo)
                certain, possible = station_intervals(p, (reserve,))
                if not covers(possible, u, v):
                    a.add("fail", ids, "claimed loop leaves its designated reserve", refs=(path, *reserve.fact_refs),
                          point=_outside_point(p, possible, u, v))
                elif not covers(certain, u, v):
                    a.add("blocked", ids, "could not certify the loop interval inside its reserve", refs=(path, *reserve.fact_refs))
        # Exact repeated joint stations are a return even without any asserted loop.
        # Non-joint self-crossings are enforced as nonlocal self-clearance below.
        for si, span in enumerate(route.spans):
            if not valid_chain(span.pieces):
                continue
            visited = {g.point(span.pieces[0], 0.)}
            for i, p in enumerate(span.pieces):
                q = g.point(p, 1.)
                if q in visited:
                    a.add("fail", cid, "route returns to an earlier joint", refs=(piece_path(cid, si, i),), point=q)
                visited.add(q)
    for sid, splice in sorted(ctx.layout.splices.items()):
        route = ctx.layout.routes.get(splice.conductor_id)
        if route is None or sid not in route.splice_ids:
            a.add("fail", (splice.conductor_id, sid), "placed splice is not part of its conductor's route",
                  refs=("layout.json#"+pointer("splices", sid),))


def _portal_permissions(ctx, a, cid, route):
    result = {}
    pending = []
    conductor = ctx.inputs.schedule.conductors.get(cid)
    if conductor is None:
        return result, pending
    via = conductor.via.value
    if via is None:
        for _, wp in sorted(ctx.inputs.rules.waypoints.items()):
            if wp.portal_id is not None and waypoint_binding(ctx, cid, wp):
                pending.append((wp.mount_instance_id, ((), _FULL)))
        return result, pending
    for wid in via:
        wp = ctx.inputs.rules.waypoints.get(wid)
        path = "rules.json#" + pointer("waypoints", wid)
        if wp is None or not waypoint_binding(ctx, cid, wp):
            a.add("fail", (cid, wid), "wire cannot use a waypoint of another conductor or another fitting's portal",
                  refs=(path,), code="v5_wrong_portal")
            continue
        if wp.portal_id is None:
            continue
        key = f"{wp.mount_instance_id}:{wp.portal_id}"
        portal = ctx.scene.portals.get(key)
        ids = (cid, key)
        geom = _waypoint_geometry(ctx, wp)
        if portal is None or geom is None:
            a.add("blocked", ids, "scheduled portal or passage station unresolved", refs=(path,))
            hits, bad = _station_hits(route, *geom) if geom is not None else ((), ())
            if len(hits) == 1 and not bad:
                si, i, _, _ = hits[0]
                result.setdefault((si, i), []).append((wp.mount_instance_id, ((), _FULL)))
            elif geom is None:
                pending.append((wp.mount_instance_id, ((), _FULL)))
            else:
                a.add("fail", ids, "wire misses an otherwise resolved passage station", refs=(path,),
                      point=geom[0], code="v5_wrong_portal")
            continue
        if portal.owner != wp.mount_instance_id or portal.kind != "portal":
            a.add("fail", ids, "passage does not resolve to its assigned fitting's portal", refs=(path,), code="v5_wrong_portal")
            continue
        station, axis = geom
        hits, bad = _station_hits(route, station, axis)
        if len(hits) != 1 or bad:
            a.add("fail", ids, "wire does not cross its own portal at the scheduled signed station",
                  refs=(path, *portal.fact_refs), point=station, code="v5_wrong_portal")
            continue
        si, i, s, total = hits[0]
        span = route.spans[si]
        od = _diameter(ctx, cid, span)
        if od is None:
            continue
        clipped = station_intervals(span.pieces[i], (portal,), radius_mm=od/2)
        if not covers(clipped[1], s/total, s/total):
            a.add("fail", ids, "upper-radius wire is outside the scheduled portal bore", refs=(path, *portal.fact_refs),
                  point=station, code="gland_tube_outside_bore")
        elif not covers(clipped[0], s/total, s/total):
            a.add("blocked", ids, "cannot certify full wire section in the scheduled portal bore", refs=(path, *portal.fact_refs),
                  point=station)
        result.setdefault((si, i), []).append((portal.owner, clipped))
    return result, pending


def _behind_exit(volume, point, axis):
    """The wire and the very terminal it is crimped to move together within the part's tolerance."""
    n = g._unit(axis)
    return _dot(g._support(volume, False)(n), n) - _dot(point, n) + g._volume_error(volume) <= _JOINT


def _axial_exit(end, near, far):
    return dist(near, end.point_mm) <= _JOINT and _axis_angle(_sub(far, near), end.outward_axis) <= _JOINT


def terminal_touch(ctx, span, i, volume):
    """Only the first axial straight shares the nominal geometry of its terminal's owner."""
    p = span.pieces[i]
    last = len(span.pieces)-1
    reserve = volume.kind == "reserve"
    if (i != 0 and i != last) or not isinstance(p, m.Straight) or not (reserve or volume.kind in HARD):
        return False
    for ref, free, far, at in ((span.a, p.a_mm, p.b_mm, 0), (span.b, p.b_mm, p.a_mm, last)):
        if i != at or reserve and volume.owner != ref.instance_id:
            continue
        end = ctx.scene.terminals.get(ref)
        if (end is not None and (volume.owner == ref.instance_id or volume.key in end.volume_keys) and
                _axial_exit(end, free, far) and _behind_exit(volume, end.point_mm, end.outward_axis)):
            return True
    return False


def _nut_crossing(ctx, owner, cid):
    if not (role(ctx,owner) or "").startswith("gland_") or not any(
        cid in (b.member_ids.value or ()) for b in ctx.inputs.rules.bundles.values() if b.mount_instance_id == owner
    ):
        return None
    wp = gland_waypoint(ctx, cid, owner)
    portal = None if wp is None else ctx.scene.portals.get(f"{owner}:{wp.portal_id}")
    if portal is None or portal.kind != "portal" or portal.owner != owner:
        return None
    crossed = passage(ctx, cid, wp)
    return None if crossed is None else crossed[:2]


def _landed_ends(ctx, cid):
    """The two scheduled ends this route actually reaches, never a splice or an asserted owner."""
    conductor = ctx.inputs.schedule.conductors.get(cid)
    route = ctx.layout.routes[cid]
    if conductor is None or not route.spans:
        return ()
    first, last = route.spans[0], route.spans[-1]
    ends = ((first.a, conductor.a_landing_id, 0, 0, False),
            (last.b, conductor.b_landing_id, len(route.spans)-1, len(last.pieces)-1, True))
    landed = []
    for ref, landing, si, i, reverse in ends:
        end = ctx.scene.terminals.get(ref)
        pieces = route.spans[si].pieces
        if end is not None and ref == expected_end(ctx, landing) and pieces and _valid_piece(pieces[i]) and (
                dist(g.point(pieces[i], float(reverse)), end.point_mm) <= _JOINT):
            landed.append((ref, si, i, reverse))
    return tuple(landed)


def _lands_on(ctx, cid, owner):
    return any(ref.instance_id == owner for ref, _, _, _ in ctx.shared(_landed_ends, cid))


def _fanout_owner(ctx, owner):
    return not (role(ctx, owner) or "").startswith("gland_")


def service_wire(ctx, key, cid, si, i):
    """K19 guests, with K18 and K29's narrower socket and nut rules."""
    service, owner = ctx.scene.services[key], key.partition(":")[0]
    if service.kind in ("usb_access", "nano_unplug"):
        return _lands_on(ctx, cid, owner)
    if cid in ctx.shared(access_guests, key)[1]:
        return True
    if not nut_tool(ctx, owner, service):
        return False
    if role(ctx, owner) != "usb_passthrough":
        return ctx.shared(_nut_crossing, owner, cid) == (si, i)
    piece = ctx.layout.routes[cid].spans[si].pieces[i]
    return isinstance(piece, m.Straight) and any(
        ref.instance_id == owner and (si, i) == (span, index) and _axial_exit(
            ctx.scene.terminals[ref], piece.b_mm if reverse else piece.a_mm, piece.a_mm if reverse else piece.b_mm)
        for ref, span, index, reverse in ctx.shared(_landed_ends, cid))


def _reserve_services(ctx):
    result = {}
    for key, service in ctx.scene.services.items():
        for volume in service.reserve_ids:
            result.setdefault(volume, []).append(key)
    return result


def _qualified_reserve(ctx, a, cid, si, i, key):
    route = ctx.layout.routes[cid]
    for lid, lp in sorted(ctx.inputs.rules.loops.items()):
        if key == f"{lp.gland_id}:{lp.reserve_id}":
            members = a.fact(lp.members, "rules.json#"+pointer("loops", lid, "members"), (cid, key))
            return cid in (members or ())
    for hand_id, ho in sorted(ctx.inputs.enclosure.hand_offs.items()):
        if ho.reserve_id == key:
            c = ctx.inputs.schedule.conductors.get(cid)
            if c is not None:
                for landing_id in (c.a_landing_id, c.b_landing_id):
                    landing = ctx.inputs.schedule.landings.get(landing_id)
                    end = expected_end(ctx, landing_id)
                    if landing is not None and landing.instance_id == hand_id and route.spans and end is not None:
                        if end in (route.spans[0].a, route.spans[-1].b):
                            return True
    services = ctx.shared(_reserve_services).get(key)
    return bool(services and all(service_wire(ctx, s, cid, si, i) for s in services))


def _cut_permissions(ctx, a, cid, tube, entrances, obstacle):
    certain, possible = [], []
    for owner, (inside, maybe) in entrances:
        wall = wall_at(ctx, owner)
        if wall is None:
            continue
        if obstacle.owner == owner and obstacle.kind in HARD:
            certain.extend(inside)
            possible.extend(maybe)
            continue
        if not wall_shell(ctx, wall, obstacle):
            continue
        penetration = ctx.inputs.rules.penetrations[owner]
        keys = [f"{owner}:{penetration.cutout_id}"]
        if penetration.cutout_flat_u_mm is not None:
            keys.append(f"{owner}:cutout-flat")
        for key in keys:
            cutout = ctx.scene.solids.get(key)
            if cutout is None or cutout.kind != "cutout":
                a.add("blocked", (cid, key), "owned shell cutout profile unresolved")
                inside = ()
                continue
            lo, hi = station_intervals(tube.piece, (cutout,), radius_mm=tube.radius_mm, section=True)
            inside, maybe = _intersect(inside, lo), _intersect(maybe, hi)
        certain.extend(inside)
        possible.extend(maybe)
    return _join(certain), _join(possible)


def _slice_tube(tube, w):
    return tube if w == (0., 1.) else m.Tube(subpiece(tube.piece, *w), tube.radius_mm)


def _slice_error(tube, window, sliced):
    if tube is sliced:
        return 0.
    p = tube.piece
    if isinstance(p, m.Straight):
        squared = max(_sq(Fraction(z)-Fraction(x)-Fraction(t)*(Fraction(y)-Fraction(x))
                          for x, y, z in zip(p.a_mm, p.b_mm, endpoint))
                      for t, endpoint in zip(window, (sliced.piece.a_mm, sliced.piece.b_mm)))
        return _round_fraction(_sqrt_fraction(squared, True), True)
    return 256*ulp(max(1., p.radius_mm, *map(abs, p.centre_mm)))


def restricted_steps(tube, window, obstacle, other_window=None):
    """The gap of a stretch of tube to a solid or to a stretch of another tube, widened by what slicing rounds."""
    left = _slice_tube(tube, window)
    right = obstacle if other_window is None else _slice_tube(obstacle, other_window)
    error = _slice_error(tube, window, left) + (0. if other_window is None else _slice_error(obstacle, other_window, right))
    for b in g._curve_steps(left, right):
        yield g._enclose(b.lo, b.hi, error) if error else b


def _obstacle_steps(tube, volume, windows):
    """The least gap outside the permitted windows; nothing when they cover the whole piece."""
    return g._least_steps([restricted_steps(tube, w, volume) for w in _outside(windows)])


def _obstacle_point(tube, volume, windows):
    """A point of the wire that alone proves the hit, or None: a point is optional."""
    def hits(window):
        return settle(restricted_steps(tube, window, volume), 0., strict=True).hi <= 0.

    window = next((w for w in _outside(windows) if hits(w)), None)
    if window is None:
        return None
    lo, hi = window
    for _ in range(24):
        mid = (lo+hi)/2
        for t in (mid, lo, hi):
            if hits((t, t)):
                return g.point(tube.piece, t)
        if lo < mid < hi and hits((lo, mid)):
            hi = mid
        elif lo < mid < hi and hits((mid, hi)):
            lo = mid
        else:
            break
    return None


def _is_exterior(ctx, cid, route):
    """Whether a wire leaves the box: it ends at a hand-off or passes a portal."""
    conductor = ctx.inputs.schedule.conductors.get(cid)
    via = () if conductor is None else conductor.via.value or ()
    waypoints = ctx.inputs.rules.waypoints
    return (any(r.instance_id in ctx.inputs.enclosure.hand_offs for span in route.spans for r in (span.a, span.b)) or
            any(v in waypoints and waypoints[v].portal_id is not None for v in via))


def _box_gaps(tube_list, obstacles):
    """Certified lower gaps of the bounding boxes of every tube to every obstacle."""
    def limits(boxes):
        return np.array([b.lo_mm for b in boxes]).reshape(-1, 3), np.array([b.hi_mm for b in boxes]).reshape(-1, 3)

    (alo, ahi), (blo, bhi) = limits([g.bounds(t.piece) for t in tube_list]), limits([g.bounds(v) for v in obstacles])
    gaps = np.maximum(0., np.maximum(alo[:, None]-bhi[None], blo[None]-ahi[:, None]))
    top = max((float(np.max(np.abs(x), initial=1.)) for x in (alo, ahi, blo, bhi)), default=1.)
    radius = np.array([t.radius_mm for t in tube_list]).reshape(-1, 1)
    return np.sqrt((gaps*gaps).sum(axis=2)) - radius - 64*ulp(top)


def clear_passage(ctx, a, cid, tube, entrances, volume, clearances, ids, refs):
    """Certify a tube against one solid everywhere outside the wire's own passages through a fitting and its wall."""
    certain, possible = _cut_permissions(ctx, a, cid, tube, entrances, volume)
    if not any(_outside(certain)):
        return
    steps = _obstacle_steps(tube, volume, certain)
    bound = settle(steps, 0., strict=True)
    if bound.lo > 0.:
        clearances.keep(bound, steps, ids, refs=refs, point=g.point(tube.piece, 0.))
        return
    if certain != possible:
        if not any(_outside(possible)):
            a.add("blocked", ids, "wire clearance at the permission boundary is unresolved", refs=refs)
            return
        bound = settle(_obstacle_steps(tube, volume, possible), 0., strict=True)
    if bound.hi <= 0.:
        a.add("fail", ids, "wire touches or intersects a solid outside an authorized passage", observed=bound, limit=0.,
              unit="mm", refs=refs, point=_obstacle_point(tube, volume, possible))
    else:
        a.add("blocked", ids, "wire/obstacle clearance interval includes contact", observed=bound, limit=0., unit="mm", refs=refs)


def wire_obstacles(ctx, a):
    states = ctx.inputs.rules.assembly_states.value
    kinds = HARD | {"reserve", "external_keepout"}
    exterior = {cid for cid, route in ctx.layout.routes.items() if _is_exterior(ctx, cid, route)}
    report_unknown_solids(ctx, a, kinds, exterior=bool(exterior))
    relief = ctx.shared(relief_lanes)
    for key, kind, outcome, message, refs, _ in ctx.shared(_unknown_solids):
        if kind == "bundle_lane" and (key in relief or _fanout_owner(ctx, key.partition(":")[0])):
            a.add(outcome, key, message, refs=refs)
    obstacles = [v for _, v in sorted(ctx.scene.solids.items())
                 if (v.kind in kinds or v.kind == "bundle_lane" and (v.key in relief or _fanout_owner(ctx, v.owner))) and
                 (states is None or any(s in v.states for s in states))]
    for cid, si, span in _routing(ctx):
        _diameter(ctx, cid, span, a)
        for i, piece in enumerate(span.pieces):
            if not _valid_piece(piece):
                a.add("blocked", cid, "invalid primitive prevents continuous obstacle clearance", refs=(piece_path(cid, si, i),))
    rows = ctx.shared(tubes)
    clearances = Clearances(a, 0., "wire clearance from solids", strict=True)
    passages = {cid: _portal_permissions(ctx, a, cid, route) for cid, route in sorted(ctx.layout.routes.items())}
    gaps = _box_gaps([t for *_, t in rows], obstacles)
    far = []
    for r, (cid, si, i, tube) in enumerate(rows):
        span = ctx.layout.routes[cid].spans[si]
        entrances, pending = passages[cid]
        path = piece_path(cid, si, i)
        for k, volume in enumerate(obstacles):
            if volume.kind == "external_keepout" and cid not in exterior:
                continue
            if volume.kind == "bundle_lane":
                members = relief.get(volume.key)
                if (cid in members if members is not None else _lands_on(ctx,cid,volume.owner)):
                    continue
            if gaps[r, k] > 0.:
                far.append((float(gaps[r, k]), r, k))
                continue
            if terminal_touch(ctx, span, i, volume):
                continue
            if volume.kind == "reserve" and _qualified_reserve(ctx, a, cid, si, i, volume.key):
                continue
            clear_passage(ctx, a, cid, tube, (*pending, *entrances.get((si, i), ())), volume, clearances,
                          (cid, volume.key), (path, *volume.fact_refs))
    least = min((row[2] for row in clearances.passed), default=inf)
    for lo, r, k in sorted(far):
        if clearances.passed and lo > least:
            clearances.others += 1
            continue
        cid, si, i, tube = rows[r]
        clearances.far(lo, partial(g._curve_steps, tube, obstacles[k]), (cid, obstacles[k].key),
                       refs=(piece_path(cid, si, i), *obstacles[k].fact_refs), point=g.point(tube.piece, 0.))
    clearances.report()


def _same_windows(actual, claimed):
    return len(actual) == len(claimed) and all(
        max(abs(x-u), abs(y-v)) <= _JOINT for (x, y), (u, v) in zip(actual, claimed))


def _bundle_windows(ctx, a):
    """Derive permissions before looking at claimant intervals; claims never grant access."""
    lanes = {}
    claimed_ids = {i.id for route in ctx.layout.routes.values() for i in route.bundle_intervals}
    for bid, bundle in sorted(ctx.inputs.rules.bundles.items()):
        if (bundle.member_ids.value is not None and bid not in claimed_ids and
                not any(cid in ctx.layout.routes for cid in bundle.member_ids.value)):
            continue
        root = "rules.json#" + pointer("bundles", bid)
        members = a.fact(bundle.member_ids, root+"/member_ids", bid)
        sleeve = a.fact(bundle.sleeve_od_mm, root+"/sleeve_od_mm", bid) if bundle.sleeve_od_mm is not None else None
        limit = a.fact(bundle.pack_limit_mm, root+"/pack_limit_mm", bid)
        volumes, missing = [], False
        if sleeve is not None and limit is not None:
            a.upper(sleeve, limit, bid, "declared jacket outside diameter", refs=(root,))
        for local in bundle.local_lane_volume_ids:
            key = f"{bundle.mount_instance_id}:{local}"
            vol = ctx.scene.solids.get(key) if ctx.scene is not None else None
            if vol is None:
                missing = True
                a.add("blocked", (bid, key), "bundle lane geometry is unknown", refs=(root,))
            elif vol.owner != bundle.mount_instance_id or vol.kind != "bundle_lane":
                a.add("fail", (bid, key), "bundle lane has the wrong kind or owner", refs=(root,))
                missing = True
            else:
                volumes.append(vol)
        lanes[bid] = members, tuple(volumes), missing, bundle.sleeve_od_mm is not None, sleeve, limit
    windows = {}
    for cid, route in sorted(ctx.layout.routes.items()):
        claims = {}
        for interval in route.bundle_intervals:
            b = lanes.get(interval.id)
            ids = (cid, interval.id)
            path = "layout.json#" + pointer("routes", cid, "bundle_intervals")
            if (b is None or b[0] is not None and cid not in b[0] or
                    not 0 <= interval.span_index < len(route.spans) or not 0 <= interval.s0_mm < interval.s1_mm):
                a.add("fail", ids, "bundle interval has wrong membership, span or stations", refs=(path,), code="v5_fake_bundle")
                continue
            claims.setdefault((interval.id, interval.span_index), []).append((interval.s0_mm, interval.s1_mm))
        for si, span in enumerate(route.spans):
            if any(not _valid_piece(p) for p in span.pieces):
                a.add("blocked", cid, "cannot derive lane stations on an invalid span", refs=(_span_path(cid, si),))
                continue
            ends = stations_of(span.pieces)
            for bid, (members, volumes, missing, sleeved, sleeve, limit) in lanes.items():
                claimed = sorted(claims.get((bid, si), ()))
                if members is not None and cid not in members:
                    continue
                ids = (cid, bid)
                refs = (_span_path(cid, si), "layout.json#"+pointer("routes", cid, "bundle_intervals"),
                        "rules.json#"+pointer("bundles", bid))
                if claimed and (claimed[-1][1] > ends[-1]+_JOINT or
                                any(x[1] >= y[0] for x, y in pairwise(claimed))):
                    a.add("fail", ids, "overlapping, adjoining or out-of-span bundle claims",
                          refs=refs, code="v5_fake_bundle")
                derived = [[], []]
                for i, (p, (s0, s1)) in enumerate(zip(span.pieces, pairwise(ends))):
                    certain, possible = station_intervals(p, volumes)
                    if members is None:
                        certain = ()
                    if missing:
                        possible = _FULL
                    if possible:
                        windows.setdefault((cid, si, i), {})[bid] = certain, possible
                    for group, source in zip(derived, (certain, possible)):
                        group.extend((s0+t*(s1-s0), s0+u*(s1-s0)) for t, u in source if t < u)
                    if sleeved and isinstance(p, m.Arc) and any(x < y for x, y in possible):
                        a.add("blocked", ids, "jacket bend radius is undefined for an arc in the sleeve lane",
                              refs=refs, point=g.point(p, sum(possible[0])/2), code="v5_bundle_arc_in_sleeve")
                    if (not missing and members is not None and len(volumes) == 1 and
                            isinstance(volumes[0].solid, m.Cylinder) and isinstance(p, m.Straight) and possible):
                        caps = tuple(x for x in (limit, sleeve) if x is not None)
                        od = _diameter(ctx, cid, span)
                        if caps and od is not None:
                            origin, axis, _, _ = _cylinder(volumes[0])

                            def extent(intervals):
                                return max(((hypot(*_cross(_sub(g.point(p, t), origin), axis)), t)
                                            for pair in intervals for t in pair), default=(0., None))

                            lo, t = extent(certain)
                            hi, _ = extent(possible)
                            error = 2*_station_error(p, volumes[0])
                            width = m.IntervalBound(max(0., 2*lo+od-error) if certain else 0., 2*hi+od+error)
                            a.upper(width, min(caps), ids, "wire extent relative to the sleeve or pack section",
                                   refs=(*refs, piece_path(cid, si, i)),
                                   point=g.point(p, t) if t is not None else None, code="bundle_pack")
                low, high = (_join(x) for x in derived)
                if missing or members is None:
                    continue
                if _same_windows(low, claimed) and _same_windows(high, claimed):
                    continue
                claim_outer = tuple((x-_JOINT, y+_JOINT) for x, y in claimed)
                possible_outer = tuple((x-_JOINT, y+_JOINT) for x, y in high)
                if (any(not covers(possible_outer, x, y) for x, y in claimed) or
                        any(not covers(claim_outer, x, y) for x, y in low)):
                    a.add("fail", ids, "claimed bundle stations disagree with clipped scheduled lanes",
                          refs=refs, code="v5_fake_bundle")
                else:
                    a.add("blocked", ids, "bundle boundary stations could not be certified",
                          refs=refs, code="v5_fake_bundle")
    return windows


def _window_parts(lanes):
    cuts = sorted({0., 1., *(t for interval in lanes.values() for side in interval for w in side for t in w)})
    return tuple((w, frozenset(bid for bid, (sure, _) in lanes.items() if covers(sure, *w)),
                  frozenset(bid for bid, (_, maybe) in lanes.items() if covers(maybe, *w))) for w in pairwise(cuts))


def stretches(lanes_left, lanes_right):
    """Stretches of two pieces, each with whether both certainly and possibly run in one shared lane.

    The closure of an open stretch outside a lane has the same least gap, so the one-sided
    approach to an entrance or exit is covered without sampling.
    """
    right_parts = _window_parts(lanes_right)
    for w, sure, maybe in _window_parts(lanes_left):
        for x, right_sure, right_maybe in right_parts:
            yield w, x, bool(sure & right_sure), bool(maybe & right_maybe)


def lane_volumes(ctx, cid):
    """The resolved lane solids of each bundle a wire is scheduled in."""
    lanes = {}
    for id, bundle in ctx.inputs.rules.bundles.items():
        volumes = tuple(ctx.scene.solids.get(f"{bundle.mount_instance_id}:{local}") for local in bundle.local_lane_volume_ids)
        if cid in (bundle.member_ids.value or ()) and None not in volumes:
            lanes[id] = volumes
    return lanes


def _splice_windows(ctx, cid):
    """Where the two wires of a splice may meet: only inside its own resolved contact patch."""
    route = ctx.layout.routes[cid]
    if any(outcome == "fail" for outcome, *_ in ctx.shared(_splice_findings, cid)):
        return {}
    windows = {}
    for si, sid in enumerate(route.splice_ids):
        left, right = route.spans[si:si+2]
        p, q = (ctx.scene.terminals.get(ref) for ref in (left.b, right.a))
        if p is None or q is None or not valid_chain(left.pieces) or not valid_chain(right.pieces):
            continue
        last, first = left.pieces[-1], right.pieces[0]
        if max(dist(last.b_mm, p.point_mm), dist(first.a_mm, q.point_mm)) > _JOINT:
            continue
        for patch in ctx.scene.contact_patches:
            if any(x in p.volume_keys and y in q.volume_keys for x, y in ((patch.a_key, patch.b_key), (patch.b_key, patch.a_key))):
                region = m.PlacedVolume(patch.id, sid, "reserve", patch.frame, patch.solid, (0., 0., 0.), (), patch.fact_refs)
                name = (sid, patch.id)
                windows.setdefault((cid, si, len(left.pieces)-1), {})[name] = station_intervals(last, (region,))
                windows.setdefault((cid, si+1, 0), {})[name] = station_intervals(first, (region,))
    return windows


def _wire_strands(ctx, a):
    """Every piece with a certified arclength station, and the least separation at which its own wire counts as another."""
    keys, strands, apart = [], [], []
    for cid, si, span in _routing(ctx):
        od = _diameter(ctx, cid, span, a)
        if not valid_chain(span.pieces):
            a.add("blocked", cid, "same-span clearance requires a continuous tangent centreline", refs=(_span_path(cid, si),))
        if od is None:
            continue
        if valid_chain(span.pieces) and any(isinstance(p, m.Arc) for p in span.pieces):
            minimum = _bend_min(ctx, cid, span, od, rule_limit(ctx, a, "bend_od_multiple", cid), a)
            if minimum is None or any(isinstance(p, m.Arc) and p.radius_mm < minimum for p in span.pieces):
                a.add("blocked", cid, "same-span local shortcut requires certified minimum bend radius", refs=(_span_path(cid, si),))
        for i, (p, (lo, hi)) in enumerate(zip(span.pieces, pairwise(stations_of(span.pieces)))):
            if _valid_piece(p):
                keys.append((cid, si, i))
                strands.append(g._Strand(p, od/2, start=(lo, lo), stop=(hi, hi)))
                apart.append(pi*6*od)
    return keys, strands, np.array(apart)


def _decide(field, limit):
    """Refine the groups that straddle the limit, blur the mean or can still be the least one."""
    while True:
        lo, hi = field.lo, field.hi
        width = np.subtract(hi, lo, out=np.zeros_like(hi), where=np.isfinite(hi))
        least = lo <= hi.min(initial=inf)
        if not field.refine(((lo < limit) & (hi >= limit)) | (width > .01) & (hi >= limit) | least & (width > 1e-4)):
            return


def _nearest_pair(strands, pairs, limit, apart=None):
    """The pair behind a failing group."""
    field = g._TubeGaps(strands, pairs, np.arange(len(pairs)), apart=apart)
    while field.hi.min() >= limit and field.refine(field.lo < limit):
        pass
    return pairs[int(np.argmin(field.hi))]


def report_groups(a, field, keys, strands, pairs, groups, limit, label, code, names, apart=None):
    """One finding per group that does not pass and one for the least of all that do."""
    passed = (field.lo >= limit) & np.isfinite(field.lo)
    for k in np.flatnonzero(field.lo < limit):
        own = groups == k
        i, j = _nearest_pair(strands, pairs[own], limit, None if apart is None else apart[own])
        a.lower(m.IntervalBound(float(field.lo[k]), float(field.hi[k])), limit, names[k], label, code=code,
                refs=tuple(dict.fromkeys(piece_path(*keys[x]) for x in (i, j))), point=g.point(strands[i].piece, 0.))
    if passed.any():
        k = int(np.flatnonzero(passed)[np.argmin(field.lo[passed])])
        a.add("pass", names[k], f"{int(passed.sum())} passing comparisons; least {label}", limit=limit, unit="mm", code=code,
              observed=m.IntervalBound(float(field.lo[k]), float(field.hi[k])))


def _self_gaps(a, keys, strands, apart, limit):
    """The clearance of each span to itself, beyond the arclength a minimum bend needs to turn back."""
    spans, names, pairs, groups = {}, [], [], []
    for x, (cid, si, _) in enumerate(keys):
        spans.setdefault((cid, si), []).append(x)
    for (cid, _), members in spans.items():
        rows = [(x, y) for n, x in enumerate(members) for y in members[n:]]
        pairs.extend(rows)
        groups.extend([len(names)]*len(rows))
        names.append(cid)
    if not pairs:
        return
    pairs, groups = np.array(pairs), np.array(groups)
    need = apart[pairs[:, 0]]
    field = g._TubeGaps(strands, pairs, groups, apart=need)
    while field.refine((field.lo < limit) & (field.hi >= limit)):
        pass
    report_groups(a, field, keys, strands, pairs, groups, limit, "nonlocal self-clearance", "self_wire_gap", names, need)


def _lane_pairs(lanes, keys):
    """Pairs of pieces of different spans that share a lane or a splice patch."""
    holders = {}
    for x, key in enumerate(keys):
        for lane in lanes.get(key, ()):
            holders.setdefault(lane, []).append(x)
    return sorted({(x, y) for row in holders.values() for x, y in combinations(row, 2) if keys[x][:2] != keys[y][:2]})


def _shared_lane_gaps(a, lanes, keys, strands, shared, limit):
    """Pieces in one lane may touch where both are certainly inside it; the full gap holds everywhere else.

    Returns the least gap of each pair of wires outside its lanes.
    """
    packed = Clearances(a, 0., "packed upper-radius wire gap", "bundle_overlap")
    free, least = Clearances(a, limit, "out-of-bundle wire clearance", "wire_gap"), {}
    for x, y in shared:
        ids = tuple(dict.fromkeys((keys[x][0], keys[y][0])))
        refs = (piece_path(*keys[x]), piece_path(*keys[y]))
        left, right = (m.Tube(strands[k].piece, strands[k].radius_mm) for k in (x, y))
        steps = g._curve_steps(left, right)
        whole = settle(steps, limit)
        if whole.lo >= limit:
            free.keep(whole, steps, ids, refs=refs)
            least[ids] = min(least.get(ids, inf), whole.lo)
            continue
        for w, v, exempt, maybe in stretches(lanes[keys[x]], lanes[keys[y]]):
            if maybe:
                packed.check(restricted_steps(left, w, right, v), ids, refs=refs)
            if exempt:
                continue
            steps = restricted_steps(left, w, right, v)
            bound = settle(steps, limit)
            if not maybe:
                free.check(steps, ids, bound=bound, refs=refs)
                least[ids] = min(least.get(ids, inf), bound.lo)
            elif bound.lo < limit and bound.hi >= 0.:
                a.add("blocked", ids, "cannot certify nominal gap or both stations inside the same authorized lane",
                      observed=bound, refs=refs, limit=limit, unit="mm", code="wire_gap_boundary")
    packed.report()
    free.report()
    return least


def wire_gaps(ctx, a):
    known = rule_limit(ctx, a, "wire_gap_mm", "routes")
    limit = max(.25, known or 0.)
    lanes = _bundle_windows(ctx, a)
    for cid, route in sorted(ctx.layout.routes.items()):
        for key, windows in (_splice_windows(ctx, cid) if route.splice_ids else {}).items():
            lanes.setdefault(key, {}).update(windows)
    keys, strands, apart = _wire_strands(ctx, a)
    if not strands:
        return
    _self_gaps(a, keys, strands, apart, limit)
    shared = _lane_pairs(lanes, keys)
    lane_gaps = _shared_lane_gaps(a, lanes, keys, strands, shared, limit)
    wires = {cid: n for n, cid in enumerate(dict.fromkeys(cid for cid, _, _ in keys))}
    spans = {key: n for n, key in enumerate(dict.fromkeys(key[:2] for key in keys))}
    wire, span = (np.array(x) for x in ([wires[k[0]] for k in keys], [spans[k[:2]] for k in keys]))
    i, j = np.triu_indices(len(keys), 1)
    apply = span[i] != span[j]
    if shared:
        apply &= ~np.isin(i*len(keys)+j, [x*len(keys)+y for x, y in shared])
    pairs = np.stack((i[apply], j[apply]), axis=1)
    if not len(pairs):
        return
    labels, groups = np.unique(wire[pairs[:, 0]]*len(wires)+wire[pairs[:, 1]], return_inverse=True)
    order = list(wires)
    names = [tuple(dict.fromkeys((order[x // len(wires)], order[x % len(wires)]))) for x in labels.tolist()]
    field = g._TubeGaps(strands, pairs, groups)
    _decide(field, limit)
    report_groups(a, field, keys, strands, pairs, groups, limit, "out-of-bundle wire clearance", "wire_gap", names)
    least = {ids: min(float(lo), lane_gaps.pop(ids, inf)) for ids, lo in zip(names, field.lo)} | lane_gaps
    a.add("pass", "routes", "mean certified gap of every pair of wires", observed=float(np.mean(list(least.values()))), unit="mm",
          code="wire_gap_mean")


def _lead_end(ctx, a, cid, si, span, ref):
    definition = part(ctx, ref.instance_id)
    if definition is None:
        return
    lead_id, lead = _lead_definition(definition, ref.terminal_id)
    if lead is None:
        return
    path = part_ref(definition.id, "lead_specs", lead_id)
    ids = (cid, ref.instance_id, ref.terminal_id)
    profile = a.fact(lead.profile_id, path+"/profile_id", ids)
    if profile is not None and span.profile_id != profile:
        a.add("fail", ids, "factory-side span uses the wrong wire profile", refs=(path, _span_path(cid, si)))
    conductor = ctx.inputs.schedule.conductors.get(cid)
    if conductor is not None and not ctx.layout.routes[cid].splice_ids:
        far, far_path = exit_option(ctx, span.b if ref == span.a else span.a)
        if far is not None and profile is not None:
            allowed = a.fact(far.allowed_profiles, far_path + "/allowed_profiles", ids)
            if allowed is not None and profile not in allowed:
                a.add("fail", ids, "Far terminal does not admit the factory lead profile",
                      refs=(path, far_path, _span_path(cid, si)))
    role = conductor.role.value if conductor is not None else None
    owner = ctx.inputs.schedule.instances.get(ref.instance_id)
    usb = role == "usb" and owner is not None and owner.role == "usb_passthrough"
    usb_unknown = usb and lead.available_mm.value is None
    available = a.fact(lead.available_mm, path+"/available_mm", ids, null=None if usb_unknown else "blocked")
    trim = a.fact(lead.trim_policy, path+"/trim_policy", ids, null=None if usb_unknown else "blocked")
    if usb_unknown and trim is None:
        trim = "retain"
    if lead.factory_terminal is not None:
        factory = a.fact(lead.factory_terminal, path+"/factory_terminal", ids)
        if trim == "retain" and factory is not None and ref.terminal_id != factory:
            a.add("fail", ids, "untrimmed lead must use its retained factory terminal", refs=(path, _span_path(cid, si)))
    for iid in lead.retained_instance_ids:
        retention = path+"/retained_instance_ids"
        if iid not in ctx.inputs.schedule.instances or (
                iid not in ctx.layout.placement.poses and iid not in ctx.inputs.enclosure.fixed_poses):
            a.add("fail", (*ids, iid), "route removes a retained factory component", refs=(retention,))
            continue
        for other, data in sorted(ctx.inputs.schedule.conductors.items()):
            ends = (expected_end(ctx, lid) for lid in (data.a_landing_id, data.b_landing_id))
            for expected in (r for r in ends if r is not None and r.instance_id == iid):
                routed = ctx.layout.routes.get(other)
                if routed is None or not routed.spans or expected not in (routed.spans[0].a, routed.spans[-1].b):
                    a.add("fail", (*ids, iid, other), "required factory terminal is disconnected from the routed assembly",
                          refs=(retention,))
    if not valid_chain(span.pieces):
        a.add("blocked", ids, "lead stock requires a valid continuous centreline", refs=(_span_path(cid, si),))
        return
    options, complete = [], True
    refs = [path, _span_path(cid, si)]
    for end in (span.a, span.b):
        opt, r = exit_option(ctx, end)
        stock = a.fact(opt.on_stock_mm if opt is not None else None, r+"/on_stock_mm", ids,
                       label="termination stock")
        if stock is None:
            complete = False
        else:
            options.append(stock)
        refs.append(r+"/on_stock_mm")
    bound = _sum_bounds((*map(length_bound, span.pieces), *options))
    allowance_note = ""
    if any(end.instance_id in ctx.inputs.rules.penetrations and wall_at(ctx, end.instance_id) is not None for end in (span.a, span.b)):
        allowance = wall_allowance(ctx, a, ids)
        complete &= allowance is not None
        if allowance is not None:
            allowance_note = f", {bound.hi:.3f} mm measured plus {allowance:g} mm wall allowance"
            bound = _sum_bounds((bound, allowance))
        refs.append("rules.json#/limits/inner_wall_datum_allowance_mm")
    if available is None:
        if usb_unknown:
            a.add("provisional", ids, f"USB lead length unknown: needs at least {bound.lo:g} mm{allowance_note}; surplus stowage unchecked",
                  observed=bound, unit="mm", refs=refs, code="usb_lead_unknown_provisional")
    elif complete or bound.lo > available:
        a.upper(bound, available, ids, "factory lead centreline plus both termination stock allowances"+allowance_note, refs=refs)
        if trim == "retain" and complete and bound.hi < available:
            surplus = _sum_bounds((available, m.IntervalBound(-bound.hi, -bound.lo)))
            a.add("provisional", ids, f"surplus of {surplus.hi:g} mm to fold, stowage not checked", observed=surplus, unit="mm",
                  refs=(*refs, path+"/available_mm", path+"/trim_policy"), code="retained_lead_surplus")


def lead_lengths(ctx, a):
    for cid, route in sorted(ctx.layout.routes.items()):
        _splice_chain(ctx, a, cid)
        for si, span in enumerate(route.spans):
            for ref in (span.a, span.b):
                _lead_end(ctx, a, cid, si, span, ref)
    for sid, splice in sorted(ctx.layout.splices.items()):
        route = ctx.layout.routes.get(splice.conductor_id)
        if route is None or sid not in route.splice_ids:
            a.add("fail", (splice.conductor_id, sid), "physical splice is not counted by its routed lead",
                  refs=("layout.json#"+pointer("splices", sid),))


def _fuse_target(ctx, a, cid, conductor):
    plan = ctx.inputs.rules.protection
    fuse = part(ctx, plan.main_fuse_instance_id)
    path = "rules.json#/protection"
    if fuse is None:
        a.add("blocked", (cid, plan.main_fuse_instance_id), "main-fuse line-side entry is unknown", refs=(path,))
        return None
    edges = tuple(e for e in fuse.internal_edges if e.kind == "fuse")
    if len(edges) != 1:
        a.add("fail", (cid, plan.main_fuse_instance_id), "the main fuse must have one declared current entry",
              refs=(path, part_ref(fuse.id, "internal_edges")))
        return None
    matches = []
    for end, lid in enumerate((conductor.a_landing_id, conductor.b_landing_id)):
        landing = ctx.inputs.schedule.landings.get(lid)
        ref = expected_end(ctx, lid)
        if landing is None or ref is None or ref.instance_id not in (plan.main_holder_instance_id, plan.main_fuse_instance_id):
            continue
        device = part(ctx, ref.instance_id)
        terminal = next((t for t in device.terminals if t.id == ref.terminal_id), None) if device is not None else None
        if terminal is not None and edges[0].a_node in (terminal.electrical_node, landing.node_id):
            matches.append((end, ref))
    if len(matches) != 1:
        a.add("fail", cid, "battery-positive run does not end at the selected main-fuse line-side current entry",
              refs=(path, part_ref(fuse.id, "internal_edges")))
        return None
    return matches[0]


def inner_shell(ctx, a, cid, gland):
    wall = wall_at(ctx, gland)
    if wall is None:
        a.add("blocked", (cid, gland), "gland inner wall datum unresolved")
        return None
    root = "parts.json#" + pointer("enclosure", "walls", wall.id, "inner_surface")
    origin = a.fact(wall.inner_surface.origin_mm, root+"/origin_mm", (cid, gland))
    basis = a.fact(wall.inner_surface.basis, root+"/basis", (cid, gland))
    if origin is None or basis is None:
        return None
    return origin, basis[2], root


def linear_parameter(p, origin, axis):
    start = sum(Fraction(k)*(Fraction(x)-Fraction(o)) for x, o, k in zip(p.a_mm, origin, axis))
    delta = sum(Fraction(k)*(Fraction(y)-Fraction(x)) for x, y, k in zip(p.a_mm, p.b_mm, axis))
    return (-start/delta, delta) if delta else (None, delta)


def _factor_bound(value, bound):
    return m.IntervalBound(_round_fraction(value*Fraction(bound.lo), False),
                           _round_fraction(value*Fraction(bound.hi), True))


def _inside_suffix(ctx, a, cid, portions):
    free = ctx.scene.free_cells
    if not free:
        a.add("blocked", cid, "interior free-cell geometry missing for unfused path")
        return
    for si, i, p, lo, hi in portions:
        certain, possible = station_intervals(p, free)
        f = (piece_path(cid, si, i), *(x for v in free for x in v.fact_refs))
        if not covers(possible, lo, hi):
            a.add("fail", cid, "unfused run leaves the enclosure after the battery penetration",
                  refs=f, point=_outside_point(p, possible, lo, hi))
        elif not covers(certain, lo, hi):
            a.add("blocked", cid, "could not certify the whole unfused run stays inside after penetration", refs=f)


def _unfused_one(ctx, a, cid, conductor, route, limit):
    target = _fuse_target(ctx, a, cid, conductor)
    if target is None or not route.spans:
        return
    end, fuse_ref = target
    if not _splice_chain(ctx, a, cid):
        return
    root = "schedule.json#" + pointer("conductors", cid, "via")
    via = a.fact(conductor.via, root, cid)
    if via is None:
        return
    waypoints = ctx.inputs.rules.waypoints
    candidates = [waypoints[v] for v in via if v in waypoints and waypoints[v].portal_id is not None and
                  (owner := ctx.inputs.schedule.instances.get(waypoints[v].mount_instance_id)) is not None and owner.role == "gland_bat"]
    if len(candidates) != 1:
        a.add("fail", cid, "battery-positive run needs exactly one scheduled BAT penetration", refs=(root,))
        return
    wp, = candidates
    refs = [root, "rules.json#" + pointer("waypoints", wp.id)]
    gland = wp.mount_instance_id
    if not waypoint_binding(ctx, cid, wp):
        a.add("fail", (cid, wp.id), "BAT passage is assigned to another conductor or portal", refs=refs)
        return
    inner = inner_shell(ctx, a, cid, gland)
    resolved = _waypoint_geometry(ctx, wp)
    if ctx.scene is None or inner is None or resolved is None:
        a.add("blocked", (cid, gland), "BAT passage or inner shell datum unresolved", refs=refs)
        return
    portal = f"{gland}:{wp.portal_id}"
    if portal not in ctx.scene.portals:
        a.add("blocked", (cid, portal), "BAT portal geometry unresolved", refs=refs)
    hits, bad = _station_hits(route, *resolved)
    if len(hits) != 1 or bad:
        a.add("fail", (cid, gland), "battery run misses its only continuous BAT entry straight", refs=refs, point=resolved[0])
        return
    start_span, start_piece, _, _ = hits[0]
    piece = route.spans[start_span].pieces[start_piece]
    origin, axis, wall_ref = inner
    at, sign = linear_parameter(piece, origin, axis)
    if at is None or not 0 <= at <= 1 or (sign > 0) != bool(end):
        a.add("fail", (cid, gland), "BAT entry straight does not cross the inner shell toward the main fuse",
              refs=(*refs, wall_ref, piece_path(cid, start_span, start_piece)), point=resolved[0])
        return
    bounds, portions = [], []
    incomplete = False
    for si, span in enumerate(route.spans):
        if (end and si < start_span) or (not end and si > start_span):
            continue
        if not valid_chain(span.pieces):
            a.add("blocked", cid, "unfused length requires a continuous tangent route", refs=(_span_path(cid, si),))
            incomplete = True
        for i, p in enumerate(span.pieces):
            if si == start_span and ((end and i < start_piece) or (not end and i > start_piece)):
                continue
            if not _valid_piece(p):
                continue
            refs.append(piece_path(cid, si, i))
            b = length_bound(p)
            lo, hi = 0., 1.
            if si == start_span and i == start_piece:
                b = _factor_bound((1-at) if end else at, b)
                if end:
                    lo = _round_fraction(at, True)
                else:
                    hi = _round_fraction(at, False)
            portions.append((si, i, p, lo, hi))
            bounds.append(b)
    # Both exits of every downstream splice add contact-to-exit paths. The
    # external adapter and the modelled approach to the wall are not counted.
    terminals = [fuse_ref]
    for i in range(len(route.spans)-1):
        if (end and i >= start_span) or (not end and i < start_span):
            terminals.extend((route.spans[i].b, route.spans[i+1].a))
    for terminal in terminals:
        opt, path = exit_option(ctx, terminal)
        name = path+"/pre_exit_path_mm"
        refs.append(name)
        value = a.fact(opt.pre_exit_path_mm if opt is not None else None, name,
                       (cid, terminal.instance_id, terminal.terminal_id), label="pre-exit conductive path")
        if value is None:
            incomplete = True
        else:
            bounds.append(value)
    _inside_suffix(ctx, a, cid, portions)
    measured, allowance = _sum_bounds(bounds), wall_allowance(ctx, a, cid)
    total, ceiling = _sum_bounds((*bounds, allowance or 0.)), 178. if limit is None else limit
    ids = (cid, fuse_ref.instance_id)
    refs.extend((wall_ref, "rules.json#/limits/unfused_battery_plus_mm", "rules.json#/limits/inner_wall_datum_allowance_mm"))
    point = g.point(piece, float(at))
    if incomplete:
        a.add("blocked", ids, "complete unfused length unknown", refs=refs, point=point)
    else:
        a.add("pass", ids, "in-box unfused battery-positive length from the modelled inner wall", observed=measured, unit="mm",
              refs=refs, point=point, code="unfused_length")
    if None not in (limit, allowance) and not incomplete or total.lo > ceiling:
        a.upper(total, ceiling, ids, f"unfused battery-positive run, {measured.hi:.3f} mm measured plus {allowance or 0.:g} mm wall allowance,",
                refs=refs, point=point)


def unfused_run(ctx, a):
    limit = rule_limit(ctx, a, "unfused_battery_plus_mm", "battery_positive")
    limit = min(178., limit) if limit is not None else None
    positives = []
    for cid, c in sorted(ctx.inputs.schedule.conductors.items()):
        role = a.fact(c.role, "schedule.json#"+pointer("conductors", cid, "role"), cid)
        if role == "battery_positive":
            positives.append((cid, c))
    if not positives:
        a.add("blocked", "battery_positive", "no scheduled battery-positive path to measure")
    for cid, c in positives:
        route = ctx.layout.routes.get(cid)
        if route is None or not route.spans:
            a.add("fail", cid, "scheduled battery-positive path is not routed", refs=("layout.json#"+pointer("routes", cid),))
            continue
        _unfused_one(ctx, a, cid, c, route, limit)


def hot_zones(ctx, a):
    path = "rules.json#/thermal/hot_zone_ids"
    names = a.fact(ctx.inputs.rules.thermal.hot_zone_ids, path, ctx.inputs.rules.thermal.id)
    if not names:
        return
    known = []
    incomplete = []
    for cid, si, span in _routing(ctx):
        od = _diameter(ctx, cid, span, a)
        for i, p in enumerate(span.pieces):
            ref = piece_path(cid, si, i)
            if not _valid_piece(p):
                incomplete.append((cid, None, ref))
                continue
            if od is not None:
                known.append((cid, m.Tube(p, od/2), g.bounds(p), ref))
            else:
                incomplete.append((cid, length_bound(p).hi, ref))
    for key in sorted(set(names)):
        zone = ctx.scene.solids.get(key) if ctx.scene is not None else None
        if zone is None:
            a.add("blocked", key, "declared hot-zone geometry unresolved", refs=(path,))
            continue
        if zone.kind != "hot_zone":
            a.add("fail", key, "thermal hot-zone ID does not name a hot-zone volume", refs=(path,))
            continue
        refs = [path, *fact_refs(ctx.inputs.rules.thermal.hot_zone_ids, path), *zone.fact_refs]
        subjects, measured = set(), []
        zone_box = g.bounds(zone)
        for cid, tube, box, ref in known:
            if g._aabb_gap(box, zone_box) > tube.radius_mm:
                continue
            exposure = g.clip_arclength(tube.piece, (zone,), radius_mm=tube.radius_mm)
            if exposure.hi:
                subjects.add(cid)
                refs.append(ref)
                measured.append(exposure)
        for cid, upper, ref in incomplete:
            subjects.add(cid)
            refs.append(ref)
            if upper is not None:
                measured.append(m.IntervalBound(0., upper))
        ids = (*sorted(subjects), key)
        exposure = _sum_bounds(measured)
        if incomplete:
            finite_upper = all(upper is not None for _, upper, _ in incomplete)
            a.add("blocked", ids, "total hot-zone exposure unknown because a routed tube is unresolved",
                  observed=exposure, refs=refs, unit="mm",
                  code="hot_exposure" if finite_upper else "hot_exposure_known_part")
        elif exposure.hi-exposure.lo > 1e-6:
            a.add("blocked", ids, "hot-zone exposure interval is not resolved", observed=exposure,
                  unit="mm", refs=refs, code="hot_exposure")
        else:
            a.add("pass", ids, "continuous upper-radius wire exposure in the hot zone",
                  observed=exposure, unit="mm", refs=refs, code="hot_exposure")
