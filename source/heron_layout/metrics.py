"""Descriptive totals of a routed layout. They grade nothing and permit nothing."""

from __future__ import annotations

from math import atan2, ceil, dist, fsum, hypot, sqrt, tau

import numpy as np

from . import geometry as g, holds, model as m
from .model import CutFactors, CutLength, GapSummary, Layout, Metrics, Scene
from .scene import _pointer as pointer

_VERIFIED = frozenset(("requirement", "approved_decision", "datasheet", "measured"))
# Largest distance between an arc and the chords that stand in for it in the crossing count.
_SAGITTA = 0.01
# Plan points closer than this are one point.
_SAME = 1e-3
# Two directions closer than this run along one another; a crossing needs more.
_ALONG = 0.02


def measure(scene: Scene, layout: Layout, gaps: GapSummary) -> Metrics:
    holds.require_clear()
    pieces = [piece for _, route in sorted(layout.routes.items()) for span in route.spans for piece in span.pieces]
    total = fsum(map(g.length, pieces))
    inside = min(total, fsum(g.clip_arclength(piece, scene.free_cells).lo for piece in pieces))
    cells = tuple(sorted({ref for cell in scene.free_cells for ref in cell.fact_refs}))
    return Metrics(
        wire_total_mm=total, wire_inside_mm=inside, wire_outside_mm=total-inside,
        bends=sum(isinstance(piece, m.Arc) for piece in pieces), plan_crossings=_plan_crossings(layout), contacts_3d=gaps.contacts_3d,
        wire_gap_min_mm=gaps.wire_gap_min_mm, wire_gap_mean_mm=gaps.wire_gap_mean_mm,
        body_gap_nominal_min_mm=gaps.body_gap_nominal_min_mm, body_gap_inflated_min_mm=gaps.body_gap_inflated_min_mm,
        body_gap_inflated_mean_mm=gaps.body_gap_inflated_mean_mm, tool_min_mm=gaps.tool_min_mm, service_min_mm=gaps.service_min_mm,
        hot_zone_mm=gaps.hot_zone_mm, unfused_battery_plus_mm=gaps.unfused_battery_plus_mm, splice_count=len(layout.splices),
        fact_refs={**gaps.fact_refs, **({"wire_inside_mm": cells} if cells else {})},
    )


def cut_lengths(factors: tuple[CutFactors, ...]) -> tuple[CutLength, ...]:
    holds.require_clear()
    rows = []
    for f in sorted(factors, key=lambda f: (f.conductor_id, f.span_index)):
        parts = (f.external_mm, *f.stock_mm, f.slack_not_in_route_mm)
        known = all(part.value is not None and part.status in _VERIFIED for part in parts)
        refs = {ref for part in parts for ref in ("sources.json#"+pointer("sources", part.source_id), *part.inputs)}
        rows.append(CutLength(f.conductor_id, f.span_index, f.routed_inside_mm,
                              fsum((f.routed_inside_mm, *(part.value for part in parts))) if known else None, tuple(sorted(refs))))
    return tuple(rows)


def _chords(layout):
    """The wires in plan as chords: ends, wire, span, piece, and the plan direction the wire itself has at both ends.

    Vertical parts are points and drop out."""
    a, b, owners, way = [], [], [], []
    for wire, (_, route) in enumerate(sorted(layout.routes.items())):
        for index, span in enumerate(route.spans):
            for number, piece in enumerate(span.pieces):
                n = 1 if isinstance(piece, m.Straight) else max(1, ceil(piece.sweep_rad*sqrt(piece.radius_mm/(8*_SAGITTA))))
                points = [g.point(piece, i/n)[:2] for i in range(n+1)]
                slopes = [g.tangent(piece, i/n)[:2] for i in range(n+1)]
                for i in range(n):
                    if dist(points[i], points[i+1]) > _SAME:
                        a.append(points[i])
                        b.append(points[i+1])
                        owners.append((wire, index, number))
                        # A bend out of the plan ends as a point there; the chord has the direction it comes from.
                        chord = tuple(q-p for p, q in zip(points[i], points[i+1]))
                        way.append(tuple(slope if hypot(*slope) > 1e-6 else chord for slope in slopes[i:i+2]))
    return np.array(a, float).reshape(-1, 2), np.array(b, float).reshape(-1, 2), owners, way


def _rays(owners, way, i, at, reach):
    """Plan angles in which a wire leaves a point of chord i, back and onward; None at the end of a span."""
    before, after = way[i], way[i]
    if at*reach < _SAME:
        if i == 0 or owners[i-1][:2] != owners[i][:2]:
            return None
        before = way[i-1][1], way[i-1][1]
    if (1-at)*reach < _SAME:
        if i+1 == len(way) or owners[i+1][:2] != owners[i][:2]:
            return None
        after = way[i+1][0], way[i+1][0]
    (px, py), (qx, qy) = (tuple(u*(1-at)+v*at for u, v in zip(*pair)) for pair in (before, after))
    return atan2(-py, -px), atan2(qy, qx)


def _crosses(one, two):
    """Whether the second wire comes in on one side of the first and goes out on the other."""
    if one is None or two is None:
        return False
    open_to = (one[1]-one[0]) % tau
    sides = []
    for ray in two:
        off = (ray-one[0]) % tau
        if min(off, tau-off, abs(off-open_to)) < _ALONG:
            return False
        sides.append(off < open_to)
    return sides[0] != sides[1]


def _plan_crossings(layout):
    """Points where two wires cross in plan. Wires that run along one another, touch, or end at the place do not cross."""
    a, b, owners, way = _chords(layout)
    if not owners:
        return 0
    found = {}
    lo, hi, reach = np.minimum(a, b), np.maximum(a, b), np.hypot(*(b-a).T)
    first = [i for i in range(len(owners)) if i == 0 or owners[i-1] != owners[i]]
    wire = np.array([owners[i][0] for i in first])
    low, high = np.minimum.reduceat(lo, first), np.maximum.reduceat(hi, first)
    pieces = list(map(slice, first, (*first[1:], len(owners))))
    for i, own in enumerate(pieces):
        for other in np.flatnonzero((wire > wire[i]) & (low <= high[i]).all(1) & (high >= low[i]).all(1)):
            its = pieces[other]
            ab, cd, ca = (b[own]-a[own])[:, None], (b[its]-a[its])[None], a[its][None]-a[own][:, None]
            turn = ab[..., 0]*cd[..., 1]-ab[..., 1]*cd[..., 0]
            safe = np.where(turn == 0., 1., turn)
            t, u = (ca[..., 0]*cd[..., 1]-ca[..., 1]*cd[..., 0])/safe, (ca[..., 0]*ab[..., 1]-ca[..., 1]*ab[..., 0])/safe
            for p, q in zip(*np.nonzero((turn != 0.) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1))):
                one, two = own.start+p, its.start+q
                point, seen = a[one]+t[p, q]*(b[one]-a[one]), found.setdefault((wire[i], wire[other]), [])
                if not any(dist(point, old) < 2*_SAME for old in seen) and _crosses(
                        _rays(owners, way, one, t[p, q], reach[one]), _rays(owners, way, two, u[p, q], reach[two])):
                    seen.append(point)
    return sum(map(len, found.values()))
