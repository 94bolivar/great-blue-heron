"""Continuous clearance queries; positive means separated, not merely AABB-disjoint.

Every measurement is a stream of certified enclosures, each at least as tight as the
last. A public function runs its stream to the end. A caller with a rule to decide may
stop at the first enclosure that settles it, so no rule ever enters this module.
"""

from __future__ import annotations

from collections import Counter
from fractions import Fraction
from heapq import heapify, heappop, heappush
from itertools import combinations, product
from math import acos, atan2, ceil, cos, floor, fsum, gcd, hypot, inf, lcm, nextafter, pi, sin, ulp
from typing import NamedTuple

import numpy as np

from .model import Arc, Box, Convex, Cylinder, Frame, IntervalBound, Piece, PlacedVolume, ResolvedMotion, SchemaError, Straight, Tube, Vec3

_ZERO = (0., 0., 0.)
_AXES = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
_WORLD = Frame(_ZERO, _AXES)
_TARGET = 2.5e-7
_WORK = 8192
_HINGE_WORK = 1024
_BOXES = 2_000_000


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a, b):
    return fsum((a[0] * b[0], a[1] * b[1], a[2] * b[2]))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(v):
    size = hypot(*v)
    return (v[0] / size, v[1] / size, v[2] / size)


def _rotate(frame, v):
    a, b, c = frame.basis
    return tuple(fsum((a[i] * v[0], b[i] * v[1], c[i] * v[2])) for i in range(3))


def _local(frame, p):
    d = _sub(p, frame.origin_mm)
    return tuple(_dot(column, d) for column in frame.basis)


def transform(frame: Frame, point_mm: Vec3) -> Vec3:
    return _add(frame.origin_mm, _rotate(frame, point_mm))


def compose(parent: Frame, child: Frame) -> Frame:
    return Frame(transform(parent, child.origin_mm), tuple(_rotate(parent, axis) for axis in child.basis))


def point(piece: Piece, t: float) -> Vec3:
    if isinstance(piece, Straight):
        return tuple(fsum((a * (1 - t), b * t)) for a, b in zip(piece.a_mm, piece.b_mm))
    theta = piece.sweep_rad * t
    return tuple(fsum((c, piece.radius_mm * r * cos(theta), piece.radius_mm * u * sin(theta)))
                 for c, r, u in zip(piece.centre_mm, piece.radial0, piece.tangent0))


def tangent(piece: Piece, t: float) -> Vec3:
    if isinstance(piece, Straight):
        return _unit(_sub(piece.b_mm, piece.a_mm))
    theta = piece.sweep_rad * t
    return _sub(_scale(piece.tangent0, cos(theta)), _scale(piece.radial0, sin(theta)))


def length(piece: Piece) -> float:
    return hypot(*_sub(piece.b_mm, piece.a_mm)) if isinstance(piece, Straight) else piece.radius_mm * piece.sweep_rad


# --- rounding ----------------------------------------------------------------

def _roundoff(*values):
    return 256 * ulp(max(1., *(abs(x) for x in values)))


def _enclose(lo, hi, error):
    return IntervalBound(nextafter(lo - error, -inf), nextafter(hi + error, inf))


def _sum_down(a, b):
    # Error-free binary64 addition: move only when the discarded tail is negative.
    s = a + b
    v = s - a
    tail = (a - (s - v)) + (b - v)
    return nextafter(s, -inf) if tail < 0 else s


def _sum_up(a, b):
    return -_sum_down(-a, -b)


def _cardinal(frame):
    for column in frame.basis:
        if column not in _AXES and tuple(-x for x in column) not in _AXES:
            return False
    return True


def _orthant(gaps, upper):
    positive = [x for x in gaps if x > 0]
    if len(positive) < 2:
        return max(gaps)
    value = hypot(*positive)
    return nextafter(value, inf if upper else -inf)


def _skew(frame):
    # Local-distance formulae treat the basis as an isometry. The infinity norm of its
    # Gram residual bounds the singular-value defect per unit of length.
    return 4 * max(fsum(abs(_dot(a, b) - (i == j)) for j, b in enumerate(frame.basis)) for i, a in enumerate(frame.basis))


def _size(solid):
    if isinstance(solid, Box):
        return (*solid.lo_mm, *solid.hi_mm)
    if isinstance(solid, Convex):
        return tuple(x for p in solid.vertices_mm for x in p)
    return (*solid.a_mm, *solid.b_mm, solid.radius_mm)


def _volume_error(v):
    return _roundoff(*v.frame.origin_mm, *v.inflate_mm, *_size(v.solid))


def _piece_error(p):
    if isinstance(p, Straight):
        return _roundoff(*p.a_mm, *p.b_mm)
    return _roundoff(*p.centre_mm, p.radius_mm)


# --- streams -----------------------------------------------------------------

def _last(steps):
    for bound in steps:
        pass
    return bound


def _subdivide(query, widths, work=_WORK):
    """Best-first interval subdivision; an exhausted budget leaves its open enclosure."""
    start = ((0., 1.),) * len(widths)
    lo, hi = query(start)
    lo = min(lo, hi)
    yield IntervalBound(lo, hi)
    heap, serial = [(lo, 0, start)], 0
    for _ in range(work):
        if hi - heap[0][0] <= _TARGET:
            return
        low, _, box = heappop(heap)
        i = max(range(len(widths)), key=lambda j: widths[j] * (box[j][1] - box[j][0]))
        a, b = box[i]
        mid = (a + b) / 2
        if not a < mid < b or not widths[i]:
            return
        for sub in ((a, mid), (mid, b)):
            child = box[:i] + (sub,) + box[i+1:]
            l, h = query(child)
            hi = min(hi, h)
            serial += 1
            if l < hi:
                heappush(heap, (max(l, low), serial, child))
        if not heap:
            yield IntervalBound(hi, hi)
            return
        yield IntervalBound(min(hi, heap[0][0]), hi)


def _least_steps(streams):
    """Enclose the least of several measurements; refine only one that can still be it."""
    heap, hi = [], inf
    for i, steps in enumerate(streams):
        bound = next(steps)
        hi = min(hi, bound.hi)
        heappush(heap, (bound.lo, i, steps))
    while True:
        lo, i, steps = heappop(heap)
        yield IntervalBound(min(lo, hi), hi)
        bound = next(steps, None)
        if bound is None:
            return
        hi = min(hi, bound.hi)
        heappush(heap, (max(lo, bound.lo), i, steps))


# --- boxes -------------------------------------------------------------------

def _box_limits(volume, inflated):
    """Interval endpoints of a cardinal box, including exact representable faces."""
    box = volume.solid
    tol = volume.inflate_mm if inflated else _ZERO
    lo, hi = [None] * 3, [None] * 3
    for i, (a, b, t) in enumerate(zip(box.lo_mm, box.hi_mm, tol)):
        j = next(j for j, x in enumerate(volume.frame.basis[i]) if x)
        if volume.frame.basis[i][j] < 0:
            a, b = -b, -a
        o = volume.frame.origin_mm[j]
        lo[j] = (_sum_down(_sum_down(o, a), -t), _sum_up(_sum_up(o, a), -t))
        hi[j] = (_sum_down(_sum_down(o, b), t), _sum_up(_sum_up(o, b), t))
    return lo, hi


def _axis_gaps(a, b):
    """Signed separation of two interval boxes along each world axis."""
    (al, ah), (bl, bh) = a, b
    return ([max(_sum_down(l[0], -h[1]), _sum_down(k[0], -j[1])) for l, h, k, j in zip(al, bh, bl, ah)],
            [max(_sum_up(l[1], -h[0]), _sum_up(k[1], -j[0])) for l, h, k, j in zip(al, bh, bl, ah)])


def _box_gap(a, b, inflated):
    lo, hi = _axis_gaps(_box_limits(a, inflated), _box_limits(b, inflated))
    return IntervalBound(_orthant(lo, False), _orthant(hi, True))


def _aabb_gap(a, b):
    """A lower bound of the distance between anything in a and anything in b."""
    return _orthant([max(0., _sum_down(l, -h), _sum_down(k, -j))
                     for l, h, k, j in zip(a.lo_mm, b.hi_mm, b.lo_mm, a.hi_mm)], False)


def _grow(box, margin):
    return Box(tuple(_sum_down(x, -margin) for x in box.lo_mm), tuple(_sum_up(x, margin) for x in box.hi_mm))


def _cover(*boxes):
    return Box(tuple(map(min, zip(*(b.lo_mm for b in boxes)))), tuple(map(max, zip(*(b.hi_mm for b in boxes)))))


# --- supports and bounds -------------------------------------------------------

def _local_support(shape, d):
    if isinstance(shape, Box):
        return tuple(b if n >= 0 else a for n, a, b in zip(d, shape.lo_mm, shape.hi_mm))
    if isinstance(shape, Convex):
        return max(shape.vertices_mm, key=lambda p: _dot(p, d))
    v = _unit(_sub(shape.b_mm, shape.a_mm))
    base = shape.b_mm if _dot(v, d) >= 0 else shape.a_mm
    # The double cross avoids cancellation for directions parallel to the axis.
    radial = _cross(v, _cross(d, v))
    r = hypot(*radial)
    return _add(base, _scale(radial, shape.radius_mm / r)) if r else base


def _support(v, inflated):
    tol = v.inflate_mm if inflated else _ZERO
    def support(d):
        local = tuple(_dot(d, col) for col in v.frame.basis)
        p = _local_support(v.solid, local)
        return transform(v.frame, tuple(p[i] + (tol[i] if local[i] >= 0 else -tol[i]) for i in range(3)))
    return support


def _least_wave(a, b, start, stop):
    """Least value of a cos t + b sin t over [start, stop]."""
    low = min(a * cos(start) + b * sin(start), a * cos(stop) + b * sin(stop))
    trough = (atan2(b, a) + pi - start) % (2*pi)
    return -hypot(a, b) if trough <= stop - start + 1e-12 or trough >= 2*pi - 1e-12 else low


def _least_along(piece, n, start, stop):
    """Least projection on n of the part of a piece between two parameters."""
    if isinstance(piece, Straight):
        a, b = _dot(n, piece.a_mm), _dot(n, piece.b_mm)
        return min(a + (b-a)*start, a + (b-a)*stop)
    r, w = piece.radius_mm, piece.sweep_rad
    return _dot(n, piece.centre_mm) + _least_wave(r*_dot(n, piece.radial0), r*_dot(n, piece.tangent0), w*start, w*stop)


def _arc_limits(piece):
    low, high = [], []
    for i, axis in enumerate(_AXES):
        error = _roundoff(piece.centre_mm[i], piece.radius_mm)
        low.append(_least_along(piece, axis, 0., 1.) - error)
        high.append(-_least_along(piece, _scale(axis, -1.), 0., 1.) + error)
    return Box(tuple(low), tuple(high))


def bounds(piece: Piece | PlacedVolume) -> Box:
    """Outward bounds include stationary arc projections and local tolerance support."""
    if isinstance(piece, Straight):
        return Box(tuple(map(min, zip(piece.a_mm, piece.b_mm))), tuple(map(max, zip(piece.a_mm, piece.b_mm))))
    if isinstance(piece, Arc):
        return _arc_limits(piece)
    if isinstance(piece.solid, Box) and _cardinal(piece.frame):
        lo, hi = _box_limits(piece, True)
        return Box(tuple(x[0] for x in lo), tuple(x[1] for x in hi))
    support = _support(piece, True)
    err = _volume_error(piece)
    return Box(tuple(nextafter(support(_scale(axis, -1.))[i] - err, -inf) for i, axis in enumerate(_AXES)),
               tuple(nextafter(support(axis)[i] + err, inf) for i, axis in enumerate(_AXES)))


def _extent(v, axis):
    """Nominal projection interval of a volume on an axis."""
    support = _support(v, False)
    return _dot(support(tuple(-x for x in axis)), axis), _dot(support(axis), axis)


# --- separation of convex sets ---------------------------------------------------

def _simplex_weights(points):
    """Weights of the point of an affine simplex nearest the origin, or None if degenerate."""
    a = points[0]
    edges = [_sub(p, a) for p in points[1:]]
    if len(edges) == 1:
        e, = edges
        square = e[0]*e[0] + e[1]*e[1] + e[2]*e[2]
        if not square:
            return None
        w = (-(a[0]*e[0] + a[1]*e[1] + a[2]*e[2]) / square,)
    elif len(edges) == 2:
        e, f = edges
        normal = _cross(e, f)
        square = normal[0]**2 + normal[1]**2 + normal[2]**2
        if not square:
            return None
        s, t = _cross(f, normal), _cross(normal, e)
        w = (-(a[0]*s[0] + a[1]*s[1] + a[2]*s[2]) / square, -(a[0]*t[0] + a[1]*t[1] + a[2]*t[2]) / square)
    else:
        e, f, g = edges
        c0, c1, c2 = _cross(f, g), _cross(g, e), _cross(e, f)
        det = e[0]*c0[0] + e[1]*c0[1] + e[2]*c0[2]
        if not det:
            return None
        w = tuple(-(a[0]*c[0] + a[1]*c[1] + a[2]*c[2]) / det for c in (c0, c1, c2))
    return (1. - sum(w), *w)


def _nearest_simplex(points):
    # A solve only proposes a witness. Its normalized nonnegative weights keep the
    # result inside the hull, so its distance is an upper bound whatever the rounding.
    newest = points[-1]
    best = min(points, key=lambda p: p[0]*p[0] + p[1]*p[1] + p[2]*p[2])
    low, active = best[0]**2 + best[1]**2 + best[2]**2, [best]
    for size in range(1, min(4, len(points))):
        for others in combinations(points[:-1], size):
            subset = (*others, newest)
            weights = _simplex_weights(subset)
            if weights is None or min(weights) <= 0.:
                continue
            total = sum(weights)
            q = tuple(sum(w * p[i] for w, p in zip(weights, subset)) / total for i in range(3))
            n = q[0]*q[0] + q[1]*q[1] + q[2]*q[2]
            if n < low:
                best, low, active = q, n, list(subset)
    return best, active


def _spread():
    # Six fixed directions in general position: ties between them would flatten the first shell.
    a = _unit((.62, .53, .58))
    b = _unit(_cross(a, (.21, -.77, .6)))
    return tuple(_scale(v, s) for v in (a, b, _cross(a, b)) for s in (1., -1.))


_SPREAD = _spread()


def _shell_face(p, q, r):
    normal = _cross(_sub(q, p), _sub(r, p))
    size = hypot(*normal)
    if not size:
        return None
    n = _scale(normal, 1/size)
    return min(_dot(n, p), _dot(n, q), _dot(n, r)), n, (p, q, r)


def _separation(a, b, direction, error):
    """Enclosures (lo, hi, n) of the signed distance of two convex supports.

    The signed distance is the greatest n·(a-b) least support over unit n, so any
    direction gives lo. A point of a-b bounds separation above. A closed shell of
    points of a-b seen everywhere from its inside bounds penetration above.
    """
    def difference(d):
        return _sub(a(d), b(_scale(d, -1.)))

    d = _unit(direction) if direction != _ZERO else _AXES[0]
    simplex = [difference(d)]
    lo, hi, normal = -_dot(simplex[0], d), hypot(*simplex[0]), _scale(d, -1.)
    yield lo, hi, normal
    for _ in range(64):
        q, simplex = _nearest_simplex(simplex)
        size = hypot(*q)
        hi = min(hi, size)
        if size <= error:
            break
        d = _scale(q, -1/size)
        p = difference(d)
        below = -_dot(p, d)
        if below > lo:
            lo, normal = below, _scale(d, -1.)
        yield lo, hi, normal
        if hi - lo <= _TARGET / 4:
            return
        if p in simplex:
            break
        simplex.append(p)
    if lo > error:
        return
    x, x_, y, y_, z, z_ = (difference(d) for d in _SPREAD)
    corners = ((x, y, z), (y, x_, z), (x_, y_, z), (y_, x, z), (y, x, z_), (x_, y, z_), (y_, x_, z_), (x, y_, z_))
    # The shell is a closed cycle of oriented faces with their counts. It may fold over itself: a face
    # and its reverse cancel, or the sheets of a fold would double with every new point.
    shell = {}

    def cover(p, q, r, count):
        if p in (q, r) or q == r:
            return
        first = min(p, q, r)
        key = (p, q, r) if p == first else (q, r, p) if q == first else (r, p, q)
        back = (key[0], key[2], key[1])
        count -= shell.pop(back, (None, 0))[1]
        if count < 0:
            shell[back] = _shell_face(*back), -count
        elif count:
            face, there = shell.get(key) or (_shell_face(*key), 0)
            shell[key] = face, there + count

    for corner in corners:
        cover(*corner, 1)
    for _ in range(256):
        # A convex shell has two faces per point; far more than that is a fold that no longer closes up.
        if not shell or len(shell) > 1024 or any(face is None for face, _ in shell.values()):
            return
        depth, n, corner = min((face for face, _ in shell.values()), key=lambda f: f[0])
        if depth > error:
            hi = min(hi, -depth)
        p = difference(n)
        reach = _dot(p, n)
        if -reach > lo:
            lo, normal = -reach, _scale(n, -1.)
        yield lo, hi, normal
        if hi - lo <= _TARGET / 4 or reach - depth <= error * 1e-3 or p in corner:
            return
        # A face level with p is replaced too: a shared edge in line with p would leave a flat triangle.
        seen = [key for key, (f, _) in shell.items() if key == corner or _dot(f[1], p) > f[0] - error * .05]
        edges = Counter()
        for i, j, k in seen:
            count = shell.pop((i, j, k))[1]
            for edge in ((i, j), (j, k), (k, i)):
                edges[edge] += count
        for (i, j), count in edges.items():
            count -= edges.get((j, i), 0)
            if count > 0:
                cover(i, j, p, count)


def _bounded(steps, error):
    for lo, hi, _ in steps:
        yield _enclose(lo, hi, error)


# --- one convex solid ------------------------------------------------------------

def _planes(v):
    """Outward unit normals and offsets of a flat-faced solid in the world frame."""
    s = v.solid
    if isinstance(s, Box):
        basis = v.frame.basis
        for i, axis in enumerate(basis):
            normal = _unit(_cross(basis[(i+1) % 3], basis[(i+2) % 3]))
            for x, sign in ((s.lo_mm[i], -1.), (s.hi_mm[i], 1.)):
                n = _scale(normal, sign)
                yield n, _dot(n, v.frame.origin_mm) + x*_dot(n, axis)
    elif isinstance(s, Convex):
        for face in s.faces:
            p, *rest = (transform(v.frame, s.vertices_mm[i]) for i in face)
            normals = (_cross(_sub(a, p), _sub(b, p)) for a, b in zip(rest, rest[1:]))
            n = _unit(next(n for n in normals if n != _ZERO))
            yield n, _dot(n, p)


class _Body:
    """Support and nearest-boundary queries of one convex solid."""

    def __init__(self, volume, inflated=True):
        self.volume, self.solid, self.frame = volume, volume.solid, volume.frame
        self.tol = volume.inflate_mm if inflated else _ZERO
        self.support = _support(volume, inflated)
        self.error = _volume_error(volume)
        self.skew = _skew(self.frame)
        self.size = max(map(abs, (*_size(self.solid), *self.tol)))
        self.planes = tuple(_planes(volume)) if isinstance(self.solid, Convex) and self.tol == _ZERO else ()
        if isinstance(self.solid, Cylinder):
            step = _sub(self.solid.b_mm, self.solid.a_mm)
            self.height = hypot(*step)
            self.axis = _unit(step)
            along = [i for i, x in enumerate(step) if x]
            self.along = along[0] if len(along) == 1 else None

    def reach(self, n):
        """Greatest projection of the solid on n."""
        local = tuple(_dot(n, col) for col in self.frame.basis)
        s = self.solid
        if isinstance(s, Box):
            value = fsum(x * (h if x >= 0 else l) for x, l, h in zip(local, s.lo_mm, s.hi_mm))
        elif isinstance(s, Convex):
            value = max(_dot(local, p) for p in s.vertices_mm)
        else:
            value = max(_dot(local, s.a_mm), _dot(local, s.b_mm)) + s.radius_mm * hypot(*_cross(local, self.axis))
        return _dot(n, self.frame.origin_mm) + value + fsum(abs(x) * t for x, t in zip(local, self.tol))

    def nearest(self, p, slack=_TARGET / 4):
        """Signed distance enclosure of a point and a unit normal that nearly attains it."""
        s = self.solid
        error = self.error + _roundoff(*p) + self.skew * (self.size + hypot(*_sub(p, self.frame.origin_mm)))
        if isinstance(s, Box):
            q = _local(self.frame, p)
            lo, hi = _sub(s.lo_mm, self.tol), _add(s.hi_mm, self.tol)
            d = _point_box(q, lo, hi)
            return d - error, d + error, _rotate(self.frame, _box_normal(q, lo, hi))
        if isinstance(s, Cylinder) and (self.tol == _ZERO or self.along is not None):
            d, normal = self._round(_local(self.frame, p))
            return d - error, d + error, _rotate(self.frame, normal)
        if self.planes:
            d, n = max((_dot(n, p) - k, n) for n, k in self.planes)
            if d < -error:
                return d - error, d + error, n
        for lo, hi, n in _separation(lambda _: p, self.support, _sub(p, self.frame.origin_mm), error):
            if hi - lo <= slack:
                break
        return lo - error, hi + error, n

    def _round(self, q):
        # A cylinder grown by a box aligned with its axis is a rounded rectangle swept
        # along that axis, so the radial and axial distances stay independent.
        s = self.solid
        d = _sub(q, s.a_mm)
        z = _dot(d, self.axis)
        w = _sub(d, _scale(self.axis, z))
        tz = 0.
        if self.tol != _ZERO:
            tz = self.tol[self.along]
            limits = tuple(0. if i == self.along else t for i, t in enumerate(self.tol))
            outside = tuple(max(abs(x) - t, 0.) for x, t in zip(w, limits))
            if any(outside):
                w = tuple(u if x >= 0 else -u for u, x in zip(outside, w))
                rho = hypot(*w)
            else:
                i = max((i for i in range(3) if i != self.along), key=lambda i: abs(w[i]) - limits[i])
                rho = abs(w[i]) - limits[i]
                w = tuple((1. if x >= 0 else -1.) if j == i else 0. for j, x in enumerate(w))
        else:
            rho = hypot(*w)
        side = _unit(w) if any(w) else _unit(_cross(self.axis, min(_AXES, key=lambda a: abs(_dot(self.axis, a)))))
        cap = self.axis if z >= self.height / 2 else _scale(self.axis, -1.)
        radial, axial = rho - s.radius_mm, max(-z, z - self.height) - tz
        if radial > 0 and axial > 0:
            size = hypot(radial, axial)
            return size, _add(_scale(side, radial/size), _scale(cap, axial/size))
        return (radial, side) if radial >= axial else (axial, cap)


def _box_normal(q, lo, hi):
    outside = tuple(a - x if x < a else b - x if x > b else 0. for x, a, b in zip(q, lo, hi))
    if any(outside):
        return _scale(_unit(outside), -1.)
    i = max(range(3), key=lambda i: max(lo[i] - q[i], q[i] - hi[i]))
    sign = 1. if q[i] - hi[i] >= lo[i] - q[i] else -1.
    return tuple(sign if j == i else 0. for j in range(3))


def _point_box(p, lo, hi):
    g = tuple(max(a - x, x - b) for x, a, b in zip(p, lo, hi))
    return hypot(*(max(0., x) for x in g)) if max(g) > 0 else max(g)


def _point_solid(v, p, inflated):
    lo, hi, _ = _Body(v, inflated).nearest(p)
    return IntervalBound(lo, hi)


# --- solid against solid -----------------------------------------------------------

def _parallel_cylinders(a, b, inflated):
    if inflated and (a.inflate_mm != _ZERO or b.inflate_mm != _ZERO):
        return None
    p, q = transform(a.frame, a.solid.a_mm), transform(a.frame, a.solid.b_mm)
    r, s = transform(b.frame, b.solid.a_mm), transform(b.frame, b.solid.b_mm)
    dirs = [_sub(q, p), _sub(s, r)]
    if a.frame.basis == b.frame.basis and not _cardinal(a.frame):
        origin = _local(a.frame, b.frame.origin_mm)
        result = _parallel_cylinders(_placed(a, _WORLD), _placed(b, Frame(origin, _AXES)), inflated)
        if result is not None:
            size = max(hypot(*x) for x in (origin, a.solid.a_mm, a.solid.b_mm, b.solid.a_mm, b.solid.b_mm))
            return _enclose(result.lo, result.hi, _volume_error(a) + _volume_error(b) + _skew(a.frame)*size)
    for i in range(3):
        if all(all(x == 0 for j, x in enumerate(d) if j != i) and d[i] != 0 for d in dirs):
            axial = max(min(p[i], q[i]) - max(r[i], s[i]), min(r[i], s[i]) - max(p[i], q[i]))
            radial = hypot(*(p[j] - r[j] for j in range(3) if j != i)) - a.solid.radius_mm - b.solid.radius_mm
            value = _orthant((axial, radial), True) if max(axial, radial) > 0 else max(axial, radial)
            if axial == 0 and radial < 0 and _cardinal(a.frame) and _cardinal(b.frame):
                # Touching caps get the same exact certification as cardinal boxes.
                axis_limits = []
                for v in (a, b):
                    j = next(j for j, col in enumerate(v.frame.basis) if col[i])
                    coords = sorted(v.frame.basis[j][i] * p[j] for p in (v.solid.a_mm, v.solid.b_mm))
                    axis_limits.append(tuple((_sum_down(v.frame.origin_mm[i], x), _sum_up(v.frame.origin_mm[i], x)) for x in coords))
                (al, ah), (bl, bh) = axis_limits
                if al[0] == al[1] == bh[0] == bh[1] or bl[0] == bl[1] == ah[0] == ah[1]:
                    return IntervalBound(0., 0.)
            return _enclose(value, value, _volume_error(a) + _volume_error(b))
    return None


def _placed(v, frame, solid=None):
    return PlacedVolume(v.key, v.owner, v.kind, frame, v.solid if solid is None else solid, v.inflate_mm, v.states, v.fact_refs)


def _axis_box(c):
    s = c.solid
    return _placed(c, c.frame, Box(tuple(map(min, zip(s.a_mm, s.b_mm))), tuple(map(max, zip(s.a_mm, s.b_mm)))))


def _cardinal_axis(c):
    """World axis index of a cylinder along a cardinal frame column, or None."""
    along = [i for i, (a, b) in enumerate(zip(c.solid.a_mm, c.solid.b_mm)) if a != b]
    if len(along) != 1 or not _cardinal(c.frame):
        return None
    return next(i for i, x in enumerate(c.frame.basis[along[0]]) if x)


def _cylinder_box(c, b, inflated):
    z = _cardinal_axis(c)
    if z is None or not _cardinal(b.frame):
        return None
    # The Minkowski difference factors into an axial interval and a rectangle
    # dilated by a disk. The box part includes both local tolerance boxes.
    lo, hi = _axis_gaps(_box_limits(_axis_box(c), inflated), _box_limits(b, inflated))
    radial_lo = _sum_down(_orthant([x for i, x in enumerate(lo) if i != z], False), -c.solid.radius_mm)
    radial_hi = _sum_up(_orthant([x for i, x in enumerate(hi) if i != z], True), -c.solid.radius_mm)
    return IntervalBound(_orthant((radial_lo, lo[z]), False), _orthant((radial_hi, hi[z]), True))


def _exact_volume_gap(a, b, inflated):
    shapes = type(a.solid), type(b.solid)
    if shapes == (Box, Box):
        if _cardinal(a.frame) and _cardinal(b.frame):
            return _box_gap(a, b, inflated)
        if a.frame == b.frame:
            # A shared invertible transform preserves exact contact even when its
            # binary64 columns are not perfectly orthonormal.
            g = _box_gap(_placed(a, _WORLD), _placed(b, _WORLD), inflated)
            if g.lo == g.hi == 0.:
                return g
    if shapes == (Cylinder, Box):
        return _cylinder_box(a, b, inflated)
    if shapes == (Box, Cylinder):
        return _cylinder_box(b, a, inflated)
    if shapes == (Cylinder, Cylinder):
        return _parallel_cylinders(a, b, inflated)
    return None


def _volume_steps(a, b, *, inflated):
    exact = _exact_volume_gap(a, b, inflated)
    if exact is not None:
        yield exact
        return
    error = _volume_error(a) + _volume_error(b)
    yield from _bounded(_separation(_support(a, inflated), _support(b, inflated),
                                    _sub(a.frame.origin_mm, b.frame.origin_mm), error), error)


def volume_gap(a: PlacedVolume, b: PlacedVolume, *, inflated: bool) -> IntervalBound:
    """Signed separation or translation depth."""
    return _last(_volume_steps(a, b, inflated=inflated))


# --- tube against solid --------------------------------------------------------------

def _cardinal_line(p):
    return isinstance(p, Straight) and sum(a != b for a, b in zip(p.a_mm, p.b_mm)) <= 1


def _straight_box(tube, box, inflated):
    lo, hi = _box_limits(box, inflated)
    lower, upper = [], []
    for p, q, l, h in zip(tube.piece.a_mm, tube.piece.b_mm, lo, hi):
        a, b = min(p, q), max(p, q)
        # The axial signed field is max(lo-x, x-hi), minimized by
        # clamping the midpoint to the line's extent.
        lower.append(max(_sum_down(l[0], -b), _sum_down(a, -h[1]), _sum_down(l[0], -h[1]) / 2))
        upper.append(max(_sum_up(l[1], -b), _sum_up(a, -h[0]), _sum_up(l[1], -h[0]) / 2))
    return IntervalBound(_sum_down(_orthant(lower, False), -tube.radius_mm),
                         _sum_up(_orthant(upper, True), -tube.radius_mm))


def _segment_box(p, q, lo, hi):
    d = _sub(q, p)
    cuts = sorted({0., 1., *((bound - p[i]) / d[i] for i in range(3) if d[i]
                  for bound in (lo[i], hi[i]) if 0 < (bound - p[i]) / d[i] < 1)})
    planes = tuple((a - x, -u) for a, x, u in zip(lo, p, d)) + tuple((x - b, u) for x, b, u in zip(p, hi, d))
    result = min(_point_box(p, lo, hi), _point_box(q, lo, hi))
    for start, stop in zip(cuts, cuts[1:]):
        mid = _add(p, _scale(d, (start + stop) / 2))
        if all(a <= x <= b for x, a, b in zip(mid, lo, hi)):
            # Inside, the signed field is the upper envelope of six affine planes.
            stations = [start, stop]
            for (a, u), (b, v) in combinations(planes, 2):
                if u != v and start < (b - a) / (u - v) < stop:
                    stations.append((b - a) / (u - v))
            result = min(result, *(max(a + u*t for a, u in planes) for t in stations))
        else:
            slopes, offsets = [], []
            for i, (x, a, b) in enumerate(zip(mid, lo, hi)):
                if x < a or x > b:
                    slopes.append(d[i])
                    offsets.append(p[i] - (a if x < a else b))
            norm2 = fsum(x*x for x in slopes)
            t = min(stop, max(start, -fsum(x*y for x, y in zip(slopes, offsets)) / norm2)) if norm2 else start
            result = min(result, _point_box(_add(p, _scale(d, t)), lo, hi))
    return result


def _ring_cylinder(tube, volume):
    """Exact clearance of an arc in a plane square to a cylinder's axis; it can be equidistant."""
    p, s = tube.piece, volume.solid
    base = transform(volume.frame, s.a_mm)
    step = _rotate(volume.frame, _sub(s.b_mm, s.a_mm))
    axis, height = _unit(step), hypot(*step)
    tilt = p.radius_mm * hypot(*_cross(axis, _cross(p.radial0, p.tangent0)))
    if tilt > 1e-9:
        return None
    offset = _sub(p.centre_mm, base)
    z = _dot(offset, axis)
    w = _sub(offset, _scale(axis, z))
    trough = (atan2(_dot(w, p.tangent0), _dot(w, p.radial0)) + pi) % (2*pi)
    rho = min(hypot(*_add(w, _add(_scale(p.radial0, p.radius_mm*cos(t)), _scale(p.tangent0, p.radius_mm*sin(t)))))
              for t in (0., p.sweep_rad, *((trough,) if trough < p.sweep_rad else ())))
    gaps = rho - s.radius_mm, max(-z, z - height)
    value = (hypot(*gaps) if min(gaps) > 0 else max(gaps)) - tube.radius_mm
    skew = _skew(volume.frame) * (hypot(*offset) + max(map(abs, _size(s))))
    return _enclose(value, value, 2*tilt + skew + _volume_error(volume) + _piece_error(p))


def _exact_curve_solid(tube, volume, inflated):
    p, s = tube.piece, volume.solid
    if isinstance(s, Box):
        if _cardinal(volume.frame) and _cardinal_line(p):
            return _straight_box(tube, volume, inflated)
        if isinstance(p, Straight):
            tol = volume.inflate_mm if inflated else _ZERO
            a, b = _local(volume.frame, p.a_mm), _local(volume.frame, p.b_mm)
            value = _segment_box(a, b, _sub(s.lo_mm, tol), _add(s.hi_mm, tol)) - tube.radius_mm
            size = max(hypot(*x) for x in (a, b, s.lo_mm, s.hi_mm, tol))
            return _enclose(value, value, _volume_error(volume) + 2*_piece_error(p) + _skew(volume.frame)*size)
    if isinstance(s, Cylinder) and isinstance(p, Arc) and (not inflated or volume.inflate_mm == _ZERO):
        return _ring_cylinder(tube, volume)
    return None


def _curve_body_steps(tube, body, shift=None):
    """A tube, optionally with each end of its piece translated along its own vector, against a solid.

    The signed distance to a convex solid is at least n·x minus its reach on n for any
    unit n. With n taken at the midpoint, the bound's error is second order in the box.
    """
    piece, r = tube.piece, tube.radius_mm
    start, stop = shift or (_ZERO, _ZERO)
    error = _piece_error(piece) + body.error + _roundoff(*start, *stop) + _roundoff(r)
    line = isinstance(piece, Straight)

    def query(box):
        (u0, u1), (t0, t1) = box if shift else (*box, (0., 0.))
        um, tm = (u0+u1)/2, (t0+t1)/2
        x = point(piece, um)
        if shift:
            x = _add(x, _scale(_add(_scale(start, 1-um), _scale(stop, um)), tm))
        _, hi, n = body.nearest(x)
        if line:
            a, b = _dot(n, piece.a_mm), _dot(n, piece.b_mm)
            c, d = _dot(n, start), _dot(n, stop)
            least = min((a + c*t)*(1-u) + (b + d*t)*u for u in (u0, u1) for t in (t0, t1))
        else:
            c = _dot(n, start)
            least = _least_along(piece, n, u0, u1) + min(c*t0, c*t1)
        return least - body.reach(n) - r - error, hi - r + error

    widths = (length(piece),)
    return _subdivide(query, (*widths, max(hypot(*start), hypot(*stop))) if shift else widths)


def _curve_steps(tube, other, *, inflate_solid=True):
    if isinstance(other, Tube):
        if _cardinal_line(tube.piece) and _cardinal_line(other.piece):
            yield _straight_tubes(tube, other)
            return
        field = _TubeGaps((_Strand(tube.piece, tube.radius_mm), _Strand(other.piece, other.radius_mm)), ((0, 1),))
        yield from field.steps()
        return
    exact = _exact_curve_solid(tube, other, inflate_solid)
    if exact is not None:
        yield exact
        return
    yield from _curve_body_steps(tube, _Body(other, inflate_solid))


def curve_gap(a: Tube, b: Tube | PlacedVolume, *, inflate_solid: bool = True) -> IntervalBound:
    """Signed centreline clearance less radii."""
    return _last(_curve_steps(a, b, inflate_solid=inflate_solid))


# --- many tubes against each other ------------------------------------------------------

def _straight_tubes(a, b):
    lo, hi = [], []
    for x, y, p, q in zip(a.piece.a_mm, a.piece.b_mm, b.piece.a_mm, b.piece.b_mm):
        al, ah = min(x, y), max(x, y)
        bl, bh = min(p, q), max(p, q)
        lo.append(max(0., _sum_down(al, -bh), _sum_down(bl, -ah)))
        hi.append(max(0., _sum_up(al, -bh), _sum_up(bl, -ah)))
    return IntervalBound(_sum_down(_sum_down(_orthant(lo, False), -a.radius_mm), -b.radius_mm),
                         _sum_up(_sum_up(_orthant(hi, True), -a.radius_mm), -b.radius_mm))


class _Strand(NamedTuple):
    """One tube piece for _TubeGaps.

    Over a stroke, time 0 to 1, the ends of the piece translate by shift_a and shift_b,
    and their arclength stations run between the pairs in start and stop.
    """
    piece: Piece
    radius_mm: float
    shift_a: Vec3 = _ZERO
    shift_b: Vec3 = _ZERO
    start: tuple[float, float] = (0., 0.)
    stop: tuple[float, float] = (0., 0.)


def _dots(a, b):
    return np.einsum("ij,ij->i", a, b)


class _TubeGaps:
    """Least clearances of grouped tube pairs, each group enclosed by lo and hi at every stage.

    refine() bisects the boxes of the groups the caller still cares about. With apart
    set, only stations at least that far along the common centreline count; a group
    without any has hi = inf.
    """

    def __init__(self, strands, pairs, groups=None, *, apart=None):
        self.strands = tuple(strands)
        pairs = np.asarray(pairs, dtype=np.intp).reshape(-1, 2)
        self.i, self.j = pairs[:, 0], pairs[:, 1]
        self.group = np.zeros(len(pairs), dtype=np.intp) if groups is None else np.asarray(groups, dtype=np.intp)
        count = int(self.group.max()) + 1 if len(pairs) else 0
        self.apart = None if apart is None else np.asarray(apart, dtype=float)
        self._table()
        self.hi, self.floor = np.full(count, inf), np.full(count, inf)
        self.pair_radius = self.radius[self.i] + self.radius[self.j]
        slips = [a[self.i] - b[self.j] for a in (self.sa, self.sb) for b in (self.sa, self.sb)]
        self.slip = np.sqrt(np.max([_dots(x, x) for x in slips], axis=0))
        self.work = 0
        todo = self._exact(self._cull(np.arange(len(pairs))))
        self.live = [np.zeros(0, dtype=np.intp), np.zeros((0, 6)), np.zeros(0), np.zeros((0, 3))]
        for part in np.array_split(todo, len(todo)//50_000 + 1):
            box = np.zeros((len(part), 6))
            box[:, 1::2] = 1.
            box[self.slip[part] == 0., 5] = 0.
            self._admit(part, box, np.full(len(part), -inf))
        self._settle()

    def _table(self):
        n = len(self.strands)
        c, d, e, f = (np.zeros((n, 3)) for _ in range(4))
        self.sweep = np.zeros(n)
        for row, strand in enumerate(self.strands):
            p = strand.piece
            if isinstance(p, Straight):
                c[row], d[row] = p.a_mm, _sub(p.b_mm, p.a_mm)
            else:
                c[row], e[row], f[row] = p.centre_mm, _scale(p.radial0, p.radius_mm), _scale(p.tangent0, p.radius_mm)
                self.sweep[row] = p.sweep_rad
        ee, ff, ef = _dots(e, e), _dots(f, f), _dots(e, f)
        # The norm of the second derivative: the greatest stretch of the plane basis.
        self.curl = np.sqrt((ee+ff)/2 + np.hypot((ee-ff)/2, ef)) * (1 + 1e-12)
        self.c, self.d, self.e, self.f = c, d, e, f
        self.radius = np.array([s.radius_mm for s in self.strands])
        self.sa, self.sb = (np.array([getattr(s, k) for s in self.strands]).reshape(n, 3) for k in ("shift_a", "shift_b"))
        self.start, self.stop = (np.array([getattr(s, k) for s in self.strands]).reshape(n, 2) for k in ("start", "stop"))
        self.length = np.array([length(s.piece) for s in self.strands])
        top = max((float(np.max(np.abs(x), initial=0.)) for x in (c, c+d, self.curl, self.radius, self.sa, self.sb)), default=1.)
        self.error = 4096 * ulp(max(1., 2*top))
        self.station_error = 4096 * ulp(max(1., float(np.max(np.abs(self.stop), initial=0.))))

    def _at(self, i, u, t):
        angle = self.sweep[i] * u
        u, t = u[:, None], t[:, None]
        return (self.c[i] + self.d[i]*u + self.e[i]*np.cos(angle)[:, None] + self.f[i]*np.sin(angle)[:, None]
                + t*(self.sa[i]*(1-u) + self.sb[i]*u))

    def _cull(self, todo):
        """Drop pairs whose bounding boxes are already farther apart than another pair of the group."""
        if len(todo) < 64:
            return todo
        limits = [bounds(s.piece) for s in self.strands]
        low = np.array([b.lo_mm for b in limits]) + np.minimum(0., np.minimum(self.sa, self.sb))
        high = np.array([b.hi_mm for b in limits]) + np.maximum(0., np.maximum(self.sa, self.sb))
        i, j = self.i[todo], self.j[todo]
        gaps = np.maximum(0., np.maximum(low[i] - high[j], low[j] - high[i]))
        nearest = np.sqrt(_dots(gaps, gaps)) - self.pair_radius[todo] - self.error
        if self.apart is None:
            zero = np.zeros(len(self.strands))
            every = np.arange(len(self.strands))
            middle = self._at(every, zero + .5, zero)
            reach = middle[i] - middle[j]
            np.minimum.at(self.hi, self.group[todo], np.sqrt(_dots(reach, reach)) - self.pair_radius[todo] + self.error)
        return todo[nearest < self.hi[self.group[todo]]]

    def _exact(self, todo):
        """Decide still pairs of cardinal lines without rounding, so a gap exactly on a limit stays on it."""
        ends = np.stack((self.c, self.c), axis=0)
        ends[1] = [s.piece.b_mm if isinstance(s.piece, Straight) else s.piece.centre_mm for s in self.strands]
        line = (self.sweep == 0.) & (np.sum(ends[0] != ends[1], axis=1) <= 1)
        exact = line[self.i[todo]] & line[self.j[todo]] & (self.slip[todo] == 0.)
        if self.apart is not None or not exact.any():
            return todo
        k = todo[exact]
        low, high, i, j = ends.min(axis=0), ends.max(axis=0), self.i[k], self.j[k]
        for upper, target in ((False, self.floor), (True, self.hi)):
            add = _add_up if upper else _add_down
            gaps = np.maximum(0., np.maximum(add(low[i], -high[j]), add(low[j], -high[i])))
            size = np.sqrt(_dots(gaps, gaps)) * (1 + (1e-15 if upper else -1e-15))
            size = np.where(np.sum(gaps > 0., axis=1) > 1, size, np.max(gaps, axis=1))
            np.minimum.at(target, self.group[k], add(add(size, -self.radius[i]), -self.radius[j]))
        return todo[~exact]

    def _wave(self, i, n, u0, u1):
        a, b = _dots(n, self.e[i]), _dots(n, self.f[i])
        start, stop = self.sweep[i]*u0, self.sweep[i]*u1
        ends = np.minimum(a*np.cos(start) + b*np.sin(start), a*np.cos(stop) + b*np.sin(stop))
        trough = (np.arctan2(b, a) + pi - start) % (2*pi)
        inside = (trough <= stop - start + 1e-12) | (trough >= 2*pi - 1e-12)
        return np.where(inside & (self.sweep[i] > 0), -np.hypot(a, b), ends)

    def _least(self, i, n, u0, u1, t):
        base = _dots(n, self.c[i] + t[:, None]*self.sa[i])
        slope = _dots(n, self.d[i] + t[:, None]*(self.sb[i] - self.sa[i]))
        return base + np.minimum(slope*u0, slope*u1) + self._wave(i, n, u0, u1)

    def _measure(self, k, box):
        i, j = self.i[k], self.j[k]
        u0, u1, v0, v1, t0, t1 = box.T
        t = (t0+t1)/2
        p, q = self._at(i, u0, t), self._at(j, v0, t)
        u, v, w = self._at(i, u1, t) - p, self._at(j, v1, t) - q, p - q
        s, r = _closest_parameters(u, v, w)
        gap = w + s[:, None]*u - r[:, None]*v
        size = np.sqrt(_dots(gap, gap))
        n = gap / np.where(size > 0, size, 1.)[:, None]
        chord = _dots(n, w) + np.minimum(0., _dots(n, u)) - np.maximum(0., _dots(n, v))
        bend_u = self.curl[i] * (self.sweep[i]*(u1-u0))**2 / 8 * (1 + 1e-12)
        bend_v = self.curl[j] * (self.sweep[j]*(v1-v0))**2 / 8 * (1 + 1e-12)
        plane = self._least(i, n, u0, u1, t) + self._least(j, -n, v0, v1, t)
        slack = self.slip[k]*(t1-t0)/2 * (1 + 1e-12)
        margin = self.pair_radius[k] + self.error
        lo = np.maximum(0., np.maximum(chord - bend_u - bend_v, plane)) - slack - margin
        su, sv = u0 + s*(u1-u0), v0 + r*(v1-v0)
        apart = self._at(i, su, t) - self._at(j, sv, t)
        hi = np.sqrt(_dots(apart, apart)) - self.pair_radius[k] + self.error
        cost = np.stack((bend_u, bend_v, slack), axis=1)
        if self.apart is not None:
            lo, hi, cost = self._apart(k, box, lo, hi, cost)
        return lo, hi, cost

    def _station(self, i, u, t):
        a = self.start[i, 0] + (self.start[i, 1] - self.start[i, 0])*t
        b = self.stop[i, 0] + (self.stop[i, 1] - self.stop[i, 0])*t
        return a + (b-a)*u

    def _apart(self, k, box, lo, hi, cost):
        i, j, need = self.i[k], self.j[k], self.apart[k]
        u0, u1, v0, v1, t0, t1 = box.T
        t = (t0+t1)/2
        widest = np.maximum(*(self._station(j, v1, x) - self._station(i, u0, x) for x in (t0, t1)))
        tightest = np.minimum(*(self._station(j, v0, x) - self._station(i, u1, x) for x in (t0, t1)))
        none, every = widest < need - self.station_error, tightest >= need + self.station_error
        # Until the whole box is far enough along the wire, only its farthest corner is a witness.
        corner = self._at(i, u0, t) - self._at(j, v1, t)
        far = self._station(j, v1, t) - self._station(i, u0, t) >= need + self.station_error
        witness = np.where(far, np.sqrt(_dots(corner, corner)) - self.pair_radius[k] + self.error, inf)
        hi = np.where(every, hi, witness)
        spans = np.stack((self.length[i]*(u1-u0), self.length[j]*(v1-v0), cost[:, 2]), axis=1)
        return np.where(none, inf, lo), np.where(none, inf, hi), np.where(every[:, None], cost, np.maximum(cost, spans))

    def _admit(self, k, box, parent):
        """Measure boxes, keep those that can still hold their group's least value."""
        self.work += len(k)
        lo, hi, cost = self._measure(k, box)
        group = self.group[k]
        np.minimum.at(self.hi, group, hi)
        lo = np.maximum(lo, parent)
        kept = lo < self.hi[group]
        done = kept & (np.max(cost, axis=1, initial=0.) <= _TARGET / 8)
        np.minimum.at(self.floor, group[done], lo[done])
        kept &= ~done
        for slot, new in enumerate((k, box, lo, cost)):
            self.live[slot] = np.concatenate((self.live[slot], new[kept]))

    def _settle(self):
        k, _, lo, _ = self.live
        low = self.floor.copy()
        np.minimum.at(low, self.group[k], lo)
        self.lo = np.minimum(low, self.hi)

    def refine(self, open_):
        """Bisect the undecided boxes of the open groups. False when nothing is left to bisect."""
        k, box, lo, cost = self.live
        group = self.group[k]
        kept = lo < self.hi[group]
        chosen = kept & open_[group]
        if not chosen.any() or self.work > _BOXES:
            return False
        self.live = [x[kept & ~chosen] for x in self.live]
        k, box, lo, axis = k[chosen], box[chosen], lo[chosen], np.argmax(cost[chosen], axis=1)
        rows = np.arange(len(k))
        middle = (box[rows, 2*axis] + box[rows, 2*axis+1]) / 2
        left, right = box.copy(), box
        left[rows, 2*axis+1] = middle
        right[rows, 2*axis] = middle
        self._admit(np.concatenate((k, k)), np.concatenate((left, right)), np.concatenate((lo, lo)))
        self._settle()
        return True

    def steps(self):
        """The least value over all groups as a stream."""
        while True:
            lo, hi = float(self.lo.min()), float(self.hi.min())
            yield IntervalBound(lo, hi)
            if hi - lo <= _TARGET or not self.refine(self.lo < hi):
                return


def _add_down(a, b):
    s = a + b
    v = s - a
    return np.where((a - (s - v)) + (b - v) < 0., np.nextafter(s, -inf), s)


def _add_up(a, b):
    return -_add_down(-a, -b)


def _closest_parameters(u, v, w):
    """Parameters in [0,1] of nearest points of the segments w+u·s and v·t."""
    uu, vv, uv, uw, vw = _dots(u, u), _dots(v, v), _dots(u, v), _dots(u, w), _dots(v, w)
    safe_u, safe_v = np.where(uu > 0, uu, 1.), np.where(vv > 0, vv, 1.)
    zero, one = np.zeros(len(uu)), np.ones(len(uu))
    unit = lambda x: np.clip(x, 0., 1.)
    choices = [(zero, unit(vw/safe_v)), (one, unit((vw+uv)/safe_v)), (unit(-uw/safe_u), zero), (unit((uv-uw)/safe_u), one)]
    det = uu*vv - uv*uv
    crossing = det > 1e-14*uu*vv
    safe = np.where(crossing, det, 1.)
    s, t = (uv*vw - vv*uw)/safe, (uu*vw - uv*uw)/safe
    inside = crossing & (s >= 0) & (s <= 1) & (t >= 0) & (t <= 1)
    choices.append((np.where(inside, s, 0.), np.where(inside, t, unit(vw/safe_v))))
    size = []
    for s, t in choices:
        gap = w + s[:, None]*u - t[:, None]*v
        size.append(_dots(gap, gap))
    best = np.argmin(size, axis=0)
    rows = np.arange(len(best))
    return np.stack([c[0] for c in choices])[best, rows], np.stack([c[1] for c in choices])[best, rows]


# --- exact flat-faced pieces -----------------------------------------------------------

_BOX_FACES = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
_SIDES = 32


def _box_vertices(lo, hi):
    return tuple(product(*zip(lo, hi)))


def _ring(outer):
    """A regular polygon around, or inside, the unit circle, exact where it meets the two axes."""
    step = 2*pi / _SIDES
    if not outer:
        table = {0: (1., 0.), _SIDES//4: (0., 1.), _SIDES//2: (-1., 0.), 3*_SIDES//4: (0., -1.)}
        return tuple(table.get(k) or (cos(k*step)*(1-1e-12), sin(k*step)*(1-1e-12)) for k in range(_SIDES))
    result = []
    for k in range(_SIDES):
        angle, scale = (k+.5)*step, (1+1e-12) / cos(step/2)
        x, y = cos(angle)*scale, sin(angle)*scale
        near = k in (0, _SIDES//2 - 1, _SIDES//2, _SIDES - 1), k in (_SIDES//4 - 1, _SIDES//4, 3*_SIDES//4 - 1, 3*_SIDES//4)
        result.append((float(round(x)) if near[0] else x, float(round(y)) if near[1] else y))
    return tuple(result)


_RINGS = _ring(False), _ring(True)


def _shape(volume, inflated=False, outer=True, *, faced=True):
    """Exact world corners and outward faces of a solid; a cylinder becomes the prism around or inside it.

    Without faces, a grown round or slanted solid is only the set of points whose hull it is.
    """
    s = volume.solid
    tol = tuple(map(Fraction, volume.inflate_mm if inflated else _ZERO))
    if isinstance(s, Convex):
        corners, faces = s.vertices_mm, s.faces
    elif isinstance(s, Box):
        corners, faces = _box_vertices(s.lo_mm, s.hi_mm), _BOX_FACES
    else:
        axis = _unit(_sub(s.b_mm, s.a_mm))
        e = next((a for a in _AXES if _dot(a, axis) == 0.), None) or _unit(_cross(axis, min(_AXES, key=lambda a: abs(_dot(axis, a)))))
        f = _cross(axis, e)
        e, f, *ends = (tuple(map(Fraction, p)) for p in (e, f, s.a_mm, s.b_mm))
        r, n = Fraction(s.radius_mm), _SIDES
        rim = [_add(_scale(e, r*Fraction(x)), _scale(f, r*Fraction(y))) for x, y in _RINGS[outer]]
        corners = tuple(_add(p, x) for p in ends for x in rim)
        faces = (tuple(range(n))[::-1], tuple(range(n, 2*n)), *((k, (k+1) % n, n + (k+1) % n, n + k) for k in range(n)))
    corners = tuple(tuple(map(Fraction, p)) for p in corners)
    if any(tol):
        if isinstance(s, Box):
            corners = _box_vertices(_sub(corners[0], tol), _add(corners[-1], tol))
        else:
            corners = tuple(_add(p, d) for p in corners for d in _box_vertices(_scale(tol, -1), tol))
            faces = _hull(corners) if faced else ()
    origin = tuple(map(Fraction, volume.frame.origin_mm))
    rows = tuple(tuple(map(Fraction, r)) for r in zip(*volume.frame.basis))
    return tuple(_add(origin, tuple(_qdot(row, p) for row in rows)) for p in corners), faces


def _hull(points):
    """Outward triangles of the convex hull, decided exactly. Raises for a flat set."""
    p = [tuple(map(Fraction, x)) for x in points]
    whole = max(x.denominator for q in p for x in q)
    p = [tuple(int(x*whole) for x in q) for q in p]
    first = p[0]
    def side(i, j, k, m):
        return _qdot(_cross(_sub(p[j], p[i]), _sub(p[k], p[i])), _sub(p[m], p[i]))
    try:
        b = next(i for i in range(1, len(p)) if p[i] != first)
        c = next(i for i in range(1, len(p)) if any(_cross(_sub(p[b], first), _sub(p[i], first))))
        d = next(i for i in range(1, len(p)) if side(0, b, c, i))
    except StopIteration:
        raise SchemaError("a solid needs four points that do not share a plane") from None
    if side(0, b, c, d) > 0:
        b, c = c, b
    faces = {(0, b, c), (0, d, b), (b, d, c), (c, d, 0)}
    for m in range(1, len(p)):
        seen = {f for f in faces if side(*f, m) > 0}
        edges = {(f[i], f[(i+1) % 3]) for f in seen for i in range(3)}
        faces = (faces - seen) | {(i, j, m) for i, j in edges if (j, i) not in edges}
    return tuple(sorted(faces))


def _qdot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


class _Poly(NamedTuple):
    """A convex polytope with exact corners in homogeneous integers, weight positive."""
    corners: tuple
    faces: tuple

    @classmethod
    def of(cls, volume, inflated=False, outer=True):
        corners, faces = _shape(volume, inflated, outer)
        rows = []
        for p in corners:
            whole = max(x.denominator for x in p)
            rows.append((*(int(x*whole) for x in p), whole))
        return cls(tuple(rows), faces)

    def planes(self):
        """Outward half-spaces (a, b, c, d), a x + b y + c z <= d w, holding every corner of their face."""
        centre = tuple(sum(Fraction(p[i], p[3]) for p in self.corners) / len(self.corners) for i in range(3))
        for face in self.faces:
            points = [tuple(Fraction(x, p[3]) for x in p[:3]) for p in (self.corners[i] for i in face)]
            n = _polygon_normal(points)
            if _qdot(n, _sub(centre, points[0])) > 0:
                n = _scale(n, -1)
            row = (*n, min(_qdot(n, p) for p in points))
            whole = lcm(*(x.denominator for x in row))
            yield tuple(int(x*whole) for x in row)

    def points(self):
        return tuple(tuple(float(Fraction(x, p[3])) for x in p[:3]) for p in self.corners)

    def cut(self, plane):
        """Split by a plane into the parts inside and outside; a part without volume is None."""
        a, b, c, d = plane
        side = [a*p[0] + b*p[1] + c*p[2] - d*p[3] for p in self.corners]
        if max(side) <= 0:
            return self, None
        if min(side) >= 0:
            return None, self
        corners, crossing = list(self.corners), {}
        level = {i for i, x in enumerate(side) if not x}
        def cross(i, j):
            key = (i, j) if i < j else (j, i)
            if key not in crossing:
                p, q, u, v = corners[i], corners[j], abs(side[j]), abs(side[i])
                point = tuple(u*x + v*y for x, y in zip(p, q))
                shrink = gcd(*point)
                crossing[key] = len(corners)
                level.add(len(corners))
                corners.append(tuple(x // shrink for x in point))
            return crossing[key]
        parts = []
        for sign in (-1, 1):
            faces, follow = [], {}
            for face in self.faces:
                ring = []
                for i, j in zip(face, (*face[1:], face[0])):
                    if side[i]*sign >= 0:
                        ring.append(i)
                    if side[i]*side[j] < 0:
                        ring.append(cross(i, j))
                if len(ring) < 3 or all(i in level for i in ring):
                    continue
                faces.append(tuple(ring))
                for i, j in zip(ring, (*ring[1:], ring[0])):
                    if i in level and j in level:
                        follow[j] = i
            start = i = next(iter(follow))
            cap = [start]
            while (i := follow[i]) != start:
                cap.append(i)
            faces.append(tuple(cap))
            used = {i: k for k, i in enumerate(sorted({i for face in faces for i in face}))}
            parts.append(_Poly(tuple(corners[i] for i in used), tuple(tuple(used[i] for i in face) for face in faces)))
        return tuple(parts)


def _polygon_normal(points):
    if len(points) < 3:
        return _ZERO
    p = points[0]
    return next((n for a, b in zip(points[1:], points[2:]) if any(n := _cross(_sub(a, p), _sub(b, p)))), _ZERO)


def _split_polygon(poly, normal, offset):
    inside, outside = [], []
    d = tuple(_qdot(normal, p) - offset for p in poly)
    for i, p in enumerate(poly):
        j = i - 1
        if d[i] * d[j] < 0:
            q = _add(poly[j], _scale(_sub(p, poly[j]), d[j]/(d[j]-d[i])))
            inside.append(q)
            outside.append(q)
        if d[i] <= 0:
            inside.append(p)
        if d[i] >= 0:
            outside.append(p)
    return tuple(inside), tuple(outside)


def _uncovered(piece, cells):
    """Convex pieces of a polytope left over outside every cell."""
    pieces = [piece]
    for cell in cells:
        planes = tuple(cell.planes())
        rest = []
        for piece in pieces:
            for plane in planes:
                piece, outside = piece.cut(plane)
                if outside is not None:
                    rest.append(outside)
                if piece is None:
                    break
        pieces = rest
    return pieces


def _overlap(a, b, outer=True):
    """The nominal intersection of two solids, None without volume; a cylinder counts as its prism."""
    piece = _Poly.of(a, outer=outer)
    for plane in _Poly.of(b, outer=outer).planes():
        piece, _ = piece.cut(plane)
        if piece is None:
            return None
    return piece


def _engagement(one, two, patch):
    """Enclose how far the overlap of two solids stays inside a patch, and its depth along the patch normal."""
    region = _Body(PlacedVolume(patch.id, one.owner, "patch", patch.frame, patch.solid, _ZERO, (), ()), False)
    axis, spans, reach = _unit(patch.normal), {}, {}
    for outer in (True, False):
        overlap = _overlap(one, two, outer)
        points = () if overlap is None else overlap.points()
        along = [_dot(p, axis) for p in points]
        spans[outer] = max(along) - min(along) if along else 0.
        reach[outer] = [region.nearest(p) for p in points]
    error = _volume_error(one) + _volume_error(two)
    margin = IntervalBound(-max((r[1] for r in reach[True]), default=0.) - error,
                           -max((r[0] for r in reach[False]), default=-inf) + error)
    return margin, IntervalBound(max(0., spans[False] - error), spans[True] + error)


def _passage_margin(volume, slab, openings):
    """Least margin, square to each bore, of the part of a solid within a slab to every opening through it.

    None when no part of the solid is within the slab.
    """
    corners = {}
    for outer in (True, False) if isinstance(volume.solid, Cylinder) else (True,):
        part = _overlap(volume, slab, outer)
        corners[outer] = () if part is None else part.points()
    if not corners[True]:
        return None
    body, margins = _Body(volume, False), []
    for opening in openings:
        bore, s = opening.frame.basis[2], opening.solid
        error = body.error + _volume_error(opening) + _skew(opening.frame)*(body.size + max(map(abs, _size(s))))
        square = isinstance(volume.solid, Cylinder) and hypot(*_cross(_rotate(volume.frame, body.axis), bore)) <= 1e-9
        if isinstance(s, Cylinder):
            centre = transform(opening.frame, s.a_mm)
            def off(p):
                return hypot(*_cross(_sub(p, centre), bore))
            if square:
                value = s.radius_mm - off(transform(volume.frame, volume.solid.a_mm)) - volume.solid.radius_mm
                margins.append((value - error, value + error))
                continue
            values = {outer: s.radius_mm - max(map(off, points)) if points else inf for outer, points in corners.items()}
        else:
            sides = [(n, k) for n, k in _planes(opening) if abs(_dot(n, bore)) < .5]
            if square:
                value = min(k - body.reach(n) for n, k in sides)
                margins.append((value - error, value + error))
                continue
            values = {outer: min((k - _dot(n, p) for n, k in sides for p in points), default=inf) for outer, points in corners.items()}
        margins.append((values[True] - error, values.get(False, values[True]) + error))
    lo, hi = min(m[0] for m in margins), min(m[1] for m in margins)
    return IntervalBound(lo, hi if hi < inf else max(lo, 0.))


def _exposed_faces(cells):
    # Exact rational face arrangement prevents a rounded plane equation
    # from swallowing a narrow exterior slit or inventing a shared face.
    faces = []
    for cell in cells:
        corners, rings = _shape(cell)
        faces.append(tuple(tuple(corners[i] for i in ring) for ring in rings))
    def plane(poly):
        n = _polygon_normal(poly)
        scale = next(abs(x) for x in n if x)
        n = tuple(x/scale for x in n)
        return n, _qdot(n, poly[0])
    planes = [tuple(map(plane, group)) for group in faces]
    for i, group in enumerate(faces):
        for face, (n, k) in zip(group, planes[i]):
            exposed = [face]
            for j, other in enumerate(planes):
                if i == j:
                    continue
                # Other cells on the inward side do not cover that face.
                if any(m == n and d == k for m, d in other):
                    continue
                remainder = []
                for polygon in exposed:
                    for m, d in other:
                        if m == _scale(n, -1) and d == -k:
                            # A shared plane with its other halfspace occupied:
                            # the other planes decide the covered portion.
                            continue
                        polygon, out = _split_polygon(polygon, m, d)
                        if any(_polygon_normal(out)):
                            remainder.append(out)
                        if not any(_polygon_normal(polygon)):
                            break
                exposed = remainder
            for polygon in exposed:
                yield tuple(tuple(map(float, p)) for p in polygon)


# --- containment ---------------------------------------------------------------------------

def _corners(volume, inflated, outer):
    return tuple(tuple(map(float, p)) for p in _shape(volume, inflated, outer, faced=False)[0])


def _single_containment(volume, cell, inflated):
    """Signed margin in one convex cell.

    The signed distance to a convex cell is convex, so over a solid it is greatest at
    an extreme point. For a cylinder the prisms around and inside it bound that value.
    """
    if isinstance(cell.solid, Box) and _cardinal(cell.frame):
        z = _cardinal_axis(volume) if isinstance(volume.solid, Cylinder) else None
        if z is not None or isinstance(volume.solid, Box) and _cardinal(volume.frame):
            low, high = _box_limits(volume if z is None else _axis_box(volume), inflated)
            cl, ch = _box_limits(cell, False)
            pad = [0. if z is None or i == z else -volume.solid.radius_mm for i in range(3)]
            lo = min(_sum_down(min(_sum_down(l[0], -a[1]), _sum_down(b[0], -h[1])), p) for l, h, a, b, p in zip(low, high, cl, ch, pad))
            hi = min(_sum_up(min(_sum_up(l[1], -a[0]), _sum_up(b[1], -h[0])), p) for l, h, a, b, p in zip(low, high, cl, ch, pad))
            if lo >= 0.:
                return IntervalBound(lo, hi)
    body = _Body(volume, inflated)
    lo = hi = inf
    if not isinstance(cell.solid, Cylinder):
        error = body.error + _volume_error(cell) + _skew(volume.frame)*body.size
        margin = min(k - body.reach(n) for n, k in _planes(cell))
        if margin >= error:
            return _enclose(margin, margin, error)
        hi = margin + error
    region = _Body(cell, False)
    outer = [region.nearest(p) for p in _corners(volume, inflated, True)]
    lo = -max(h for _, h, _ in outer)
    inner = outer if not isinstance(volume.solid, Cylinder) else [region.nearest(p) for p in _corners(volume, inflated, False)]
    return IntervalBound(lo, max(lo, min(hi, -max(l for l, _, _ in inner))))


def _axis_cell_union(free):
    if not all(isinstance(c.solid, Box) and _cardinal(c.frame) for c in free):
        return None
    cells = []
    for c in free:
        lo, hi = _box_limits(c, False)
        # Do not guess an ordering or snap two numerically close faces.
        if any(a != b for a, b in (*lo, *hi)):
            return None
        cells.append((tuple(x[0] for x in lo), tuple(x[0] for x in hi)))
    axes = [sorted({p[i] for c in cells for p in c}) for i in range(3)]
    gaps = []
    for x, y, z in product(*(zip(a, a[1:]) for a in axes)):
        lo, hi = (x[0], y[0], z[0]), (x[1], y[1], z[1])
        if not any(all(a <= p and q <= b for a, b, p, q in zip(l, h, lo, hi)) for l, h in cells):
            gaps.append(Box(lo, hi))
    return Box(tuple(a[0] for a in axes), tuple(a[-1] for a in axes)), gaps


def _region(solid):
    return PlacedVolume("region", "geometry", "free_cell", _WORLD, solid, _ZERO, (), ())


def _union_margin(volume, free, inflated):
    """Margin of a covered solid to the exposed boundary, ignoring faces the cells share."""
    merged = _axis_cell_union(free)
    if merged is not None:
        outer, gaps = merged
        values = [_single_containment(volume, _region(outer), inflated),
                  *(volume_gap(volume, _region(s), inflated=inflated) for s in gaps)]
    elif any(isinstance(c.solid, Cylinder) for c in free):
        return None
    else:
        support, error = _support(volume, inflated), _volume_error(volume)
        centre = _scale(_add(support(_AXES[0]), support(_scale(_AXES[0], -1.))), .5)
        values = [_last(_bounded(_separation(support, lambda d, face=face: max(face, key=lambda p: _dot(p, d)), _sub(centre, face[0]),
                                             error), error + _roundoff(*(x for p in face for x in p)))) for face in _exposed_faces(free)]
    return min(v.lo for v in values), min(v.hi for v in values)


def _overhang_steps(outer, inner, regions, top):
    """Enclose the greatest distance to the cells over the uncovered pieces, as a negative margin."""
    def far(corners):
        return min(max(max(0., region.nearest(p)[1]) for p in corners) for region in regions)

    def seen(p):
        return min(region.nearest(p)[0] for region in regions)

    def centre(corners):
        return tuple(fsum(p[i] for p in corners) / len(corners) for i in range(3))

    pieces = [piece.points() for piece in outer]
    witnesses = pieces if inner is outer else [piece.points() for piece in inner]
    deepest = max((seen(p) for corners in witnesses for p in (centre(corners), *corners)), default=-top)
    low = -max(map(far, pieces))
    yield IntervalBound(min(low, -deepest), max(low, -deepest))
    if inner is not outer:
        return
    # Bisect a cover by tetrahedra; rounding their corners is within the error of every distance.
    heap, serial = [], 0
    for piece, corners in zip(outer, pieces):
        middle = centre(corners)
        for face in piece.faces:
            for j, k in zip(face[1:], face[2:]):
                heap.append((-far((middle, corners[face[0]], corners[j], corners[k])), serial, (middle, corners[face[0]], corners[j], corners[k])))
                serial += 1
    heapify(heap)
    for _ in range(_WORK // 8):
        yield IntervalBound(min(heap[0][0], -deepest), -deepest)
        if -deepest - heap[0][0] <= _TARGET:
            return
        _, _, corners = heappop(heap)
        i, j = max(combinations(range(4), 2), key=lambda ij: hypot(*_sub(corners[ij[0]], corners[ij[1]])))
        middle = _scale(_add(corners[i], corners[j]), .5)
        deepest = max(deepest, seen(middle))
        for k in (i, j):
            half = (*corners[:k], middle, *corners[k+1:])
            serial += 1
            heappush(heap, (-far(half), serial, half))


def _contained_steps(volume, free, *, inflated=True):
    if not free:
        raise SchemaError("containment needs at least one free cell")
    if len(free) == 1:
        yield _single_containment(volume, free[0], inflated)
        return
    box, limits = _grow(bounds(volume), 0.), [bounds(c) for c in free]
    outer = _cover(*limits)
    error = 2*_volume_error(volume)
    top = min(min(a - b for a, b in zip(box.lo_mm, outer.lo_mm)), min(b - a for a, b in zip(box.hi_mm, outer.hi_mm))) + error
    if not inflated:
        top += fsum(volume.inflate_mm)
    near = [c for c, limit in zip(free, limits) if _aabb_gap(box, limit) <= 0.]
    best = max((_single_containment(volume, c, inflated).lo for c in near), default=-inf)
    covered = best >= 0.
    if covered:
        yield IntervalBound(best, max(best, top))
    else:
        merged = _axis_cell_union(near) if near else None
        flat = isinstance(volume.solid, Box) and _cardinal(volume.frame) or isinstance(volume.solid, Cylinder) and _cardinal_axis(volume) is not None
        if merged is not None and flat:
            covered = _union_margin(volume, near, inflated)[0] >= 0.
        if not covered:
            pieces = _uncovered(_Poly.of(volume, inflated), [_Poly.of(c, outer=False) for c in near])
            covered = not pieces
    if not covered:
        inner = pieces
        if any(isinstance(v.solid, Cylinder) for v in (volume, *near)):
            inner = _uncovered(_Poly.of(volume, inflated, outer=False), [_Poly.of(c) for c in near])
        yield from _overhang_steps(pieces, inner, [_Body(c, False) for c in free], max(0., top))
        return
    best = max(best, 0.)
    if best == 0.:
        yield IntervalBound(best, max(best, top))
    margin = _union_margin(volume, free, inflated)
    if margin is not None:
        lo = max(best, margin[0])
        yield IntervalBound(lo, max(lo, margin[1]))


def contained(volume: PlacedVolume, free: tuple[PlacedVolume, ...], *, inflated: bool = True) -> IntervalBound:
    """Signed margin to a union: use exposed boundaries, not internal cell faces."""
    return _last(_contained_steps(volume, free, inflated=inflated))


# --- motion -----------------------------------------------------------------------------------

def _motion_matrix(axis, theta):
    c, s = cos(theta), sin(theta)
    return tuple(_add(_add(_scale(e, c), _scale(_cross(axis, e), s)), _scale(axis, (1-c) * _dot(axis, e))) for e in _AXES)


def _turned(pivot, axis, theta):
    f = Frame(_ZERO, _motion_matrix(axis, theta))
    return Frame(_sub(pivot, _rotate(f, pivot)), f.basis)


def _motion_frame(motion, t):
    """World frame of the moving assembly at a fraction of its stroke."""
    axis = _unit(motion.axis)
    if motion.kind == "translate":
        return Frame(_scale(axis, motion.travel_mm*t), _AXES)
    return _turned(motion.origin_mm, axis, motion.sweep_rad*t)


def _move(obj, frame):
    if isinstance(obj, PlacedVolume):
        return _placed(obj, compose(frame, obj.frame))
    p = obj.piece
    if isinstance(p, Straight):
        return Tube(Straight(transform(frame, p.a_mm), transform(frame, p.b_mm)), obj.radius_mm)
    return Tube(Arc(transform(frame, p.centre_mm), _rotate(frame, p.radial0), _rotate(frame, p.tangent0),
                    p.radius_mm, p.sweep_rad), obj.radius_mm)


def _object_box(obj):
    return _grow(bounds(obj.piece), obj.radius_mm) if isinstance(obj, Tube) else bounds(obj)


def _swept_box(obj, motion):
    """Bounds of an object over its whole stroke."""
    box = _object_box(obj)
    axis = _unit(motion.axis)
    if motion.kind == "translate":
        delta = _scale(axis, motion.travel_mm)
        return Box(tuple(min(x, _sum_down(x, d)) for x, d in zip(box.lo_mm, delta)),
                   tuple(max(x, _sum_up(x, d)) for x, d in zip(box.hi_mm, delta)))
    # Each corner of the bounding box travels on its own arc, and their hull holds the object.
    boxes = []
    for p in _box_vertices(box.lo_mm, box.hi_mm):
        r = _sub(p, motion.origin_mm)
        centre = _add(motion.origin_mm, _scale(axis, _dot(axis, r)))
        radial = _sub(p, centre)
        radius = hypot(*radial)
        if not radius:
            boxes.append(Box(p, p))
            continue
        start = _unit(radial)
        turn = _cross(axis, start)
        boxes.append(bounds(Arc(centre, start, turn if motion.sweep_rad >= 0 else _scale(turn, -1.), radius, abs(motion.sweep_rad))))
    return _cover(*boxes)


def _vertices(volume):
    s = volume.solid
    if isinstance(s, Cylinder):
        return ()
    if isinstance(s, Box):
        return tuple(transform(volume.frame, p) for p in _box_vertices(_sub(s.lo_mm, volume.inflate_mm), _add(s.hi_mm, volume.inflate_mm)))
    offsets = _box_vertices(_scale(volume.inflate_mm, -1.), volume.inflate_mm) if any(volume.inflate_mm) else (_ZERO,)
    return tuple(transform(volume.frame, _add(p, d)) for p in s.vertices_mm for d in offsets)


class _Turn:
    """Projections of points turning about a hinge, enclosed over a range of angle."""

    def __init__(self, motion, sign):
        self.pivot, self.axis = motion.origin_mm, _unit(motion.axis)
        self.angle = sign * motion.sweep_rad

    def at(self, t):
        return _turned(self.pivot, self.axis, self.angle*t)

    def least(self, x, n, t0, t1):
        r = _sub(x, self.pivot)
        along = _dot(self.axis, n) * _dot(self.axis, r)
        start, stop = sorted((self.angle*t0, self.angle*t1))
        return _dot(n, self.pivot) + along + _least_wave(_dot(n, r) - along, _dot(n, _cross(self.axis, r)), start, stop)

    def speed(self, points):
        return abs(self.angle) * max(hypot(*_cross(_sub(p, self.pivot), self.axis)) for p in points)


def _swing_tube_steps(tube, body, turn):
    piece, r = tube.piece, tube.radius_mm
    box = bounds(piece)
    speed = turn.speed(_box_vertices(box.lo_mm, box.hi_mm))
    error = 4*(_piece_error(piece) + body.error + _roundoff(*turn.pivot, speed, r))
    curl = 0. if isinstance(piece, Straight) else piece.radius_mm * hypot(*piece.radial0, *piece.tangent0)

    def query(box):
        (t0, t1), (u0, u1) = box
        x = transform(turn.at((t0+t1)/2), point(piece, (u0+u1)/2))
        _, hi, n = body.nearest(x)
        sag = curl * (piece.sweep_rad*(u1-u0))**2 / 8 if curl else 0.
        least = min(turn.least(point(piece, u), n, t0, t1) for u in (u0, u1)) - sag
        return least - body.reach(n) - r - error, hi - r + error

    return _subdivide(query, (speed, length(piece)))


def _swing_tubes_steps(tube, other, turn):
    piece, rod, radii = tube.piece, other.piece, tube.radius_mm + other.radius_mm
    box = bounds(piece)
    speed = turn.speed(_box_vertices(box.lo_mm, box.hi_mm))
    error = 4*(_piece_error(piece) + _piece_error(rod) + _roundoff(*turn.pivot, speed, radii))
    curl = 0. if isinstance(piece, Straight) else piece.radius_mm * hypot(*piece.radial0, *piece.tangent0)

    def query(box):
        (t0, t1), (u0, u1), (v0, v1) = box
        x, y = transform(turn.at((t0+t1)/2), point(piece, (u0+u1)/2)), point(rod, (v0+v1)/2)
        gap = _sub(x, y)
        size = hypot(*gap)
        if not size:
            return -radii - error, error - radii
        n = _scale(gap, 1/size)
        sag = curl * (piece.sweep_rad*(u1-u0))**2 / 8 if curl else 0.
        least = min(turn.least(point(piece, u), n, t0, t1) for u in (u0, u1)) - sag + _least_along(rod, _scale(n, -1.), v0, v1)
        return max(0., least) - radii - error, size - radii + error

    return _subdivide(query, (speed, length(piece), length(rod)))


def _swing_points_steps(points, body, turn):
    speed = turn.speed(points)
    error = 4*(body.error + _roundoff(*turn.pivot, speed, *(x for p in points for x in p)))

    def query(box):
        (t0, t1), = box
        frame = turn.at((t0+t1)/2)
        placed = [transform(frame, p) for p in points]
        slack = max(_TARGET/4, .02*speed*(t1-t0))
        for lo, hi, n in _separation(lambda d: max(placed, key=lambda p: _dot(p, d)), body.support,
                                     _sub(placed[0], body.frame.origin_mm), error):
            if hi - lo <= slack:
                break
        return min(turn.least(p, n, t0, t1) for p in points) - body.reach(n) - error, hi + error

    # These support solves are much costlier than the segment/curve query.
    # At the cap, keep the remaining enclosure, not an unproved contact decision.
    return _subdivide(query, (speed,), _HINGE_WORK)


def _creep_steps(moving, motion, obstacle):
    """Two cylinders about a hinge: the gap changes no faster than the object travels."""
    box = bounds(moving)
    speed = _Turn(motion, 1.).speed(_box_vertices(box.lo_mm, box.hi_mm))
    error = _roundoff(*motion.origin_mm, speed)

    def query(box):
        (t0, t1), = box
        slack = speed*(t1-t0)/2
        for bound in _volume_steps(_move(moving, _motion_frame(motion, (t0+t1)/2)), obstacle, inflated=True):
            if bound.hi - bound.lo <= max(_TARGET/4, slack/8):
                break
        return bound.lo - slack - error, bound.hi + error

    return _subdivide(query, (speed,), _HINGE_WORK)


def _slide_boxes(moving, step, obstacle):
    """Exact stroke of one cardinal box along a cardinal axis past another."""
    line = Tube(Straight(_ZERO, step), 0.)
    (al, ah), (bl, bh) = _box_limits(moving, True), _box_limits(obstacle, True)
    lo = tuple((_sum_down(l[0], -h[1]), _sum_up(l[1], -h[0])) for l, h in zip(bl, ah))
    hi = tuple((_sum_down(h[0], -l[1]), _sum_up(h[1], -l[0])) for h, l in zip(bh, al))
    outer = _straight_box(line, _region(Box(tuple(x[0] for x in lo), tuple(x[1] for x in hi))), False)
    inner = _straight_box(line, _region(Box(tuple(x[1] for x in lo), tuple(x[0] for x in hi))), False)
    return IntervalBound(outer.lo, inner.hi)


def _slide_steps(moving, step, obstacle):
    flat = all(isinstance(v.solid, Box) and _cardinal(v.frame) for v in (moving, obstacle))
    if flat and sum(x != 0 for x in step) <= 1:
        yield _slide_boxes(moving, step, obstacle)
        return
    a, b = _Body(moving), _Body(obstacle)
    error = a.error + b.error + _roundoff(*step)
    direction = _sub(moving.frame.origin_mm, obstacle.frame.origin_mm)
    def swept(d):
        return _add(a.support(d), step) if _dot(d, step) > 0 else a.support(d)
    # Apart, the whole swept hull is exactly as far away as the nearest instant.
    for lo, hi, _ in _separation(swept, b.support, direction, error):
        if hi - lo <= _TARGET / 4 or lo <= error and hi <= error:
            break
    if lo > error:
        yield _enclose(lo, hi, error)
        return

    # Any direction bounds the whole stroke below by a line in time, so the depth is convex in time:
    # the lowest crossing of a falling and a rising line bounds it, and is where to look next.
    falling = rising = None
    t, low, high, idle = 0., -inf, inf, 0
    for _ in range(64):
        offset = _scale(step, t)
        _, hi, n = _last(_separation(lambda d: _add(a.support(d), offset), b.support, _add(direction, offset), error))
        slope, level = _dot(n, step), -a.reach(_scale(n, -1.)) - b.reach(n)
        if slope < 0:
            falling = slope, level
        else:
            rising = slope, level
        if rising is None:
            at, least = 1., falling[0] + falling[1]
        elif falling is None:
            at, least = 0., rising[1]
        else:
            width = rising[0] - falling[0]
            at = min(1., max(0., (falling[1]-rising[1]) / width))
            least = (rising[0]*falling[1] - falling[0]*rising[1]) / width
        before = low, high
        low, high = max(low, least - error), min(high, hi + error)
        yield IntervalBound(min(low, high), high)
        idle = idle + 1 if (low, high) == before else 0
        if high - low <= _TARGET or idle == 3:
            return
        t = at


def _sweep_steps(moving, motion, obstacle):
    """Least clearance of one object over a continuous stroke past one still obstacle."""
    extent = motion.travel_mm if motion.kind == "translate" else motion.sweep_rad
    if extent is None:
        raise SchemaError("sweep gap needs a resolved motion extent")
    tubes = isinstance(moving, Tube), isinstance(obstacle, Tube)
    if motion.kind == "translate":
        step = _scale(_unit(motion.axis), extent)
        if all(tubes):
            strands = _Strand(moving.piece, moving.radius_mm, step, step), _Strand(obstacle.piece, obstacle.radius_mm)
            return _TubeGaps(strands, ((0, 1),)).steps()
        if tubes[0]:
            return _curve_body_steps(moving, _Body(obstacle), (step, step))
        if tubes[1]:
            return _curve_body_steps(obstacle, _Body(moving), (_scale(step, -1.),)*2)
        return _slide_steps(moving, step, obstacle)
    if tubes == (True, False):
        return _swing_tube_steps(moving, _Body(obstacle), _Turn(motion, 1.))
    if tubes == (False, True):
        return _swing_tube_steps(obstacle, _Body(moving), _Turn(motion, -1.))
    if all(tubes):
        return _swing_tubes_steps(moving, obstacle, _Turn(motion, 1.))
    for a, b, sign in ((obstacle, moving, -1.), (moving, obstacle, 1.)):
        if not isinstance(a.solid, Cylinder):
            return _swing_points_steps(_vertices(a), _Body(b), _Turn(motion, sign))
    return _creep_steps(moving, motion, obstacle)


def sweep_gap(
    moving: tuple[PlacedVolume | Tube, ...], motion: ResolvedMotion, obstacles: tuple[PlacedVolume | Tube, ...],
) -> IntervalBound:
    """Enclose the continuous minimum over the whole stroke."""
    if not moving or not obstacles:
        raise SchemaError("sweep gap needs moving geometry and an obstacle")
    return _last(_least_steps(_sweep_steps(a, motion, b) for a in moving for b in obstacles))


# --- arclength inside regions -------------------------------------------------------------------

def _line_box_clip(p, q, lo, hi):
    a, b = 0., 1.
    for x, y, low, high in zip(p, q, lo, hi):
        if x == y:
            if not low <= x <= high:
                return None
            continue
        start, delta = Fraction(x), Fraction(y)-Fraction(x)
        t, s = sorted(((Fraction(low)-start)/delta, (Fraction(high)-start)/delta))
        a, b = max(a, t), min(b, s)
        if a >= b:
            return None
    return a, b


def _union_exact(intervals):
    end, covered = Fraction(0), Fraction(0)
    for lo, hi in sorted(intervals):
        lo, hi = Fraction(lo), Fraction(hi)
        if hi > end:
            covered += hi - max(lo, end)
            end = hi
    return covered


def _fraction_bound(value, upper):
    guess = float(value)
    exact_guess = Fraction(guess)
    if upper and exact_guess < value:
        return nextafter(guess, inf)
    if not upper and exact_guess > value:
        return nextafter(guess, -inf)
    return guess


def _union_length(intervals):
    end, covered = 0., []
    for lo, hi in sorted(intervals):
        if hi > end:
            covered.append(hi - max(lo, end))
            end = hi
    return fsum(covered)


def _intersect_intervals(a, b):
    return [(max(p,x), min(q,y)) for p,q in a for x,y in b if max(p,x) < min(q,y)]


def _cos_windows(a, b, limit, end):
    magnitude = hypot(a,b)
    if limit >= magnitude:
        return [(0., end)]
    if limit <= -magnitude:
        return []
    root = acos(limit/magnitude)
    phase = atan2(b,a)
    result = []
    for k in range(ceil((-phase-2*pi+root)/(2*pi)), floor((end-phase-root)/(2*pi)) + 1):
        lo, hi = max(0., phase+root+k*(2*pi)), min(end, phase+2*pi-root+k*(2*pi))
        if lo < hi:
            result.append((lo,hi))
    return result


def _arc_poly_clip(piece, regions):
    lower, upper = [], []
    err = _piece_error(piece)
    for c in regions:
        lc, uc = [(0.,piece.sweep_rad)], [(0.,piece.sweep_rad)]
        for n, offset in _planes(c):
            a = piece.radius_mm * _dot(piece.radial0,n)
            b = piece.radius_mm * _dot(piece.tangent0,n)
            limit = offset - _dot(piece.centre_mm,n)
            error = _volume_error(c) + err
            if a == b == limit == 0 and isinstance(c.solid,Box) and _cardinal(c.frame):
                # Exact equality on a cardinal face does not consume length.
                i = next(i for i,x in enumerate(n) if x)
                if piece.radial0[i] == piece.tangent0[i] == 0:
                    lo, hi = _box_limits(c,False)
                    face = hi[i] if n[i] > 0 else lo[i]
                    if face[0] == face[1] == piece.centre_mm[i]:
                        continue
            lc = _intersect_intervals(lc, _cos_windows(a,b,limit-error,piece.sweep_rad))
            uc = _intersect_intervals(uc, _cos_windows(a,b,limit+error,piece.sweep_rad))
            if not uc:
                break
        lower.extend((p/piece.sweep_rad,q/piece.sweep_rad) for p,q in lc)
        upper.extend((p/piece.sweep_rad,q/piece.sweep_rad) for p,q in uc)
    entire = length(piece)
    return IntervalBound(max(0.,_union_length(lower)*entire-err), min(entire+err,_union_length(upper)*entire+err))


def clip_arclength(piece: Piece, regions: tuple[PlacedVolume, ...], *, radius_mm: float = 0) -> IntervalBound:
    """Closed-region union length; undecided parameter intervals contribute only to hi."""
    total = length(piece)
    if not total or not regions:
        return IntervalBound(0., 0.)
    if isinstance(piece, Straight) and not radius_mm and all(isinstance(v.solid, Box) and _cardinal(v.frame) for v in regions):
        ins, outs = [], []
        for v in regions:
            lo, hi = _box_limits(v, False)
            inner = _line_box_clip(piece.a_mm, piece.b_mm, tuple(x[1] for x in lo), tuple(x[0] for x in hi))
            outer = _line_box_clip(piece.a_mm, piece.b_mm, tuple(x[0] for x in lo), tuple(x[1] for x in hi))
            if inner is not None:
                ins.append(inner)
            if outer is not None:
                outs.append(outer)
        if not outs:
            return IntervalBound(0., 0.)
        if _cardinal_line(piece):
            axis = next(i for i,(a,b) in enumerate(zip(piece.a_mm, piece.b_mm)) if a != b)
            exact = abs(Fraction(piece.a_mm[axis]) - Fraction(piece.b_mm[axis]))
            low = exact * _union_exact(ins)
            high = exact * _union_exact(outs)
            return IntervalBound(_fraction_bound(low, False), _fraction_bound(high, True))
        err = _piece_error(piece)
        return IntervalBound(max(0., total*_union_length(ins)-err), min(total+err, total*_union_length(outs)+err))
    if isinstance(piece, Arc) and not radius_mm and all(isinstance(v.solid, (Box, Convex)) for v in regions):
        return _arc_poly_clip(piece, regions)
    speed = total if isinstance(piece, Straight) else total * hypot(*piece.radial0, *piece.tangent0)
    certain, unknown, heap = 0., 1., [(-1., 0., 1.)]
    err = _piece_error(piece)
    solids = [_Body(region, False) for region in regions]
    for _ in range(_WORK):
        if not heap or unknown*total <= _TARGET:
            break
        _, x, y = heappop(heap)
        mid = (x+y)/2
        p = point(piece, mid)
        reach = speed*(y-x)/2 + err
        gs = [solid.nearest(p) for solid in solids]
        if min(hi for _, hi, _ in gs) + reach <= radius_mm:
            certain += y-x
            unknown -= y-x
        elif min(lo for lo, _, _ in gs) - reach > radius_mm:
            unknown -= y-x
        else:
            heappush(heap, (x-mid, x, mid))
            heappush(heap, (mid-y, mid, y))
    return IntervalBound(max(0., nextafter(certain*total, -inf)), nextafter((certain+unknown)*total, inf))
