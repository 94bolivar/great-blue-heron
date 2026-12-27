"""Orthographic projection of resolved geometry; for appearance only, never for a check.

Curves are drawn as true arcs where they lie in the view plane, otherwise as chords that
stay within CHORD of the curve.
"""

from __future__ import annotations

from math import acos, ceil, cos, hypot, pi, sin
from typing import NamedTuple

import numpy as np

from . import geometry as g, model as m

CHORD = 0.02
# Two pieces of one wire this close in depth are painted as one stroke.
_LEVEL = 0.01
# A sloping piece is cut into steps of this depth, so crossings paint in the right order.
_STEP = 2.


class View(NamedTuple):
    """right × up points at the viewer."""
    key: str
    title: str
    right: m.Vec3
    up: m.Vec3
    toward: m.Vec3

    def flat(self, p):
        return g._dot(self.right, p), g._dot(self.up, p)

    def depth(self, p):
        return g._dot(self.toward, p)


_X, _Y, _Z = g._AXES
PLAN = View("plan", "PLAN, looking down on the floor, lid removed, hinge side at the top", _X, _Y, _Z)
FRONT = View("front", "FRONT ELEVATION, from the latch side (−Y)", _X, _Z, (0., -1., 0.))
SIDE = View("side", "SIDE ELEVATION, from the right (+X)", (0., 0., -1.), _Y, _X)


class Outline(NamedTuple):
    """A closed outline in view coordinates; a circle has a radius and its centre as the only point."""
    points: tuple[tuple[float, float], ...]
    radius: float | None = None

    def bounds(self):
        r = self.radius or 0.
        us, vs = zip(*self.points)
        return min(us)-r, min(vs)-r, max(us)+r, max(vs)+r

    def ring(self):
        """The outline as points, a circle within CHORD."""
        if self.radius is None:
            return self.points
        (u, v), n = self.points[0], _chords(self.radius, 2*pi)
        return tuple((u+self.radius*cos(2*pi*i/n), v+self.radius*sin(2*pi*i/n)) for i in range(n))


def _chords(radius, sweep):
    return max(2, ceil(sweep/(2*acos(max(0., 1-CHORD/radius)))))


def _hull(points):
    points = sorted({(round(u, 9), round(v, 9)) for u, v in points})
    if len(points) < 3:
        return tuple(points)

    def half(row):
        chain = []
        for p in row:
            while len(chain) > 1 and ((chain[-1][0]-chain[-2][0])*(p[1]-chain[-2][1])
                                      - (chain[-1][1]-chain[-2][1])*(p[0]-chain[-2][0])) <= 1e-9:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return (*half(points), *half(points[::-1]))


def _rim(volume):
    """Points that span a resolved solid in the world frame."""
    solid, place = volume.solid, lambda p: g.transform(volume.frame, p)
    if isinstance(solid, m.Box):
        return tuple(place(p) for p in g._box_vertices(solid.lo_mm, solid.hi_mm))
    if isinstance(solid, m.Convex):
        return tuple(place(p) for p in solid.vertices_mm)
    axis = g._unit(g._sub(solid.b_mm, solid.a_mm))
    side = g._unit(g._cross(axis, min(g._AXES, key=lambda e: abs(g._dot(axis, e)))))
    other, n = g._cross(axis, side), _chords(solid.radius_mm, 2*pi)
    ring = [g._add(g._scale(side, solid.radius_mm*cos(2*pi*i/n)), g._scale(other, solid.radius_mm*sin(2*pi*i/n))) for i in range(n)]
    return tuple(place(g._add(end, r)) for end in (solid.a_mm, solid.b_mm) for r in ring)


def outline(volume, view, motion=None):
    """The silhouette of a placed solid, after an optional complete motion."""
    solid = volume.solid
    if motion is None and isinstance(solid, m.Cylinder):
        a, b = (view.flat(g.transform(volume.frame, p)) for p in (solid.a_mm, solid.b_mm))
        if hypot(a[0]-b[0], a[1]-b[1]) < 1e-9:
            return Outline((a,), solid.radius_mm)
    points = _rim(volume)
    if motion is not None:
        points = tuple(moved(motion, p) for p in points)
    return Outline(_hull(view.flat(p) for p in points))


def moved(motion, p, part=1.):
    """Where a point ends after part of a resolved motion."""
    if motion.kind == "translate":
        return g._add(p, g._scale(motion.axis, part*(motion.travel_mm or 0.)))
    d, k, angle = g._sub(p, motion.origin_mm), motion.axis, part*(motion.sweep_rad or 0.)
    turned = g._add(g._add(g._scale(d, cos(angle)), g._scale(g._cross(k, d), sin(angle))), g._scale(k, g._dot(k, d)*(1-cos(angle))))
    return g._add(motion.origin_mm, turned)


def face_on(volume, view):
    """Whether a thin plate is seen on its broad face, so a filled outline would hide what lies behind."""
    solid = volume.solid
    if not isinstance(solid, m.Box):
        return False
    size = g._sub(solid.hi_mm, solid.lo_mm)
    return abs(g._dot(volume.frame.basis[size.index(min(size))], view.toward)) > .7


def clip(points, area):
    """A convex outline cut to u0, v0, u1, v1."""
    for axis, limit, sign in ((0, area[0], 1), (1, area[1], 1), (0, area[2], -1), (1, area[3], -1)):
        kept = []
        for p, q in zip(points, (*points[1:], *points[:1])):
            a, b = sign*(p[axis]-limit), sign*(q[axis]-limit)
            if a >= 0:
                kept.append(p)
            if (a >= 0) != (b >= 0):
                t = a/(a-b)
                kept.append((p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1])))
        points = kept
        if not points:
            break
    return tuple(points)


# --- wires ---------------------------------------------------------------------

class Stroke(NamedTuple):
    """A run of one wire at one depth: a start and then lines or true arcs."""
    depth: float
    start: tuple[float, float]
    # (end, None) is a line; (end, (radius, clockwise on paper)) an arc.
    steps: tuple[tuple[tuple[float, float], tuple[float, bool] | None], ...]
    # Unit directions of travel at both ends, to let neighbours overlap a hair.
    leaves: tuple[float, float]
    arrives: tuple[float, float]


def _direction(a, b):
    size = hypot(b[0]-a[0], b[1]-a[1])
    return ((b[0]-a[0])/size, (b[1]-a[1])/size)


def _pieces(piece, view):
    """A piece as (points, depth, arc) runs; an end-on straight gives a single point."""
    if isinstance(piece, m.Arc):
        normal = g._dot(g._cross(piece.radial0, piece.tangent0), view.toward)
        if abs(abs(normal)-1) < 1e-9:
            ends = tuple(view.flat(g.point(piece, t)) for t in (0., 1.))
            slopes = tuple(view.flat(g.tangent(piece, t)) for t in (0., 1.))
            return ((ends, view.depth(g.point(piece, 0.)), (piece.radius_mm, normal < 0, slopes)),)
        n = _chords(piece.radius_mm, piece.sweep_rad)
    else:
        rise = abs(view.depth(piece.b_mm)-view.depth(piece.a_mm))
        if hypot(*(b-a for a, b in zip(view.flat(piece.a_mm), view.flat(piece.b_mm)))) < 1e-6:
            return (((view.flat(piece.a_mm),), max(view.depth(piece.a_mm), view.depth(piece.b_mm)), None),)
        n = max(1, ceil(rise/_STEP))
    points = tuple(g.point(piece, i/n) for i in range(n+1))
    rows, start = [], 0
    for i in range(1, n+1):
        if i == n or abs(view.depth(points[i+1])-view.depth(points[start])) > _STEP:
            run = points[start:i+1]
            rows.append((tuple(view.flat(p) for p in run), (view.depth(run[0])+view.depth(run[-1]))/2, None))
            start = i
    return tuple(rows)


def strokes(pieces, view):
    """The painted runs of one span, and the end-on points where it runs along the line of sight."""
    runs, ends, open_ = [], [], None
    for piece in pieces:
        for points, depth, arc in _pieces(piece, view):
            if len(points) == 1:
                ends.append((points[0], depth))
                open_ = None
                continue
            if arc is None:
                points = [p for i, p in enumerate(points) if i == 0 or hypot(p[0]-points[i-1][0], p[1]-points[i-1][1]) > 1e-9]
                if len(points) < 2:
                    continue
                steps = [(p, None) for p in points[1:]]
                leaves, arrives = _direction(*points[:2]), _direction(*points[-2:])
            else:
                radius, clockwise, (leaves, arrives) = arc
                steps = [(points[1], (radius, clockwise))]
            if open_ is not None and abs(open_[0]-depth) <= _LEVEL:
                open_[2].extend(steps)
                open_[4] = arrives
            else:
                open_ = [depth, points[0], steps, leaves, arrives]
                runs.append(open_)
    return tuple(Stroke(d, a, tuple(s), u, v) for d, a, s, u, v in runs), tuple(ends)


def samples(pieces, spacing):
    """Centreline points no farther apart than spacing as rows of x, y, z, and their distance along the span."""
    points, along, base = [], [], 0.
    for piece in pieces:
        size = g.length(piece)
        t = np.linspace(0., 1., max(1, ceil(size/spacing))+1)
        if isinstance(piece, m.Straight):
            a, b = np.array(piece.a_mm), np.array(piece.b_mm)
            points.append(a+(b-a)*t[:, None])
        else:
            angle = piece.sweep_rad*t[:, None]
            points.append(np.array(piece.centre_mm)+piece.radius_mm*(np.array(piece.radial0)*np.cos(angle)+np.array(piece.tangent0)*np.sin(angle)))
        along.append(base+size*t)
        base += size
    return np.concatenate(points), np.concatenate(along)
