"""Independent router bounds, using chords with certified sagitta envelopes."""
from __future__ import annotations

from functools import lru_cache
from itertools import product
from math import dist, floor, fsum, hypot, inf, nextafter, ulp
from typing import NamedTuple

from .geometry import bounds, length, point
from .model import Arc, Box, Cylinder, Frame, Piece, PlacedVolume, Straight, Vec3

ZERO = (0., 0., 0.)
AXES = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))


def add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0]+b[0], a[1]+b[1], a[2]+b[2])


def sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0]-b[0], a[1]-b[1], a[2]-b[2])


def scale(a: Vec3, k: float) -> Vec3:
    return (a[0]*k, a[1]*k, a[2]*k)


def dot(a: Vec3, b: Vec3) -> float:
    return fsum((a[0]*b[0], a[1]*b[1], a[2]*b[2]))


def cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def unit(a: Vec3) -> Vec3:
    return scale(a, 1 / hypot(*a))


def shifted(a: Vec3, u: Vec3, s: float) -> Vec3:
    return add(a, scale(u, s))


def local(frame: Frame, p: Vec3) -> Vec3:
    delta = sub(p, frame.origin_mm)
    return tuple(dot(u, delta) for u in frame.basis)


def _error(*points: Vec3) -> float:
    magnitude = 1.
    for x,y,z in points:
        magnitude = max(magnitude,abs(x),abs(y),abs(z))
    return 1024*ulp(magnitude)


@lru_cache(maxsize=256)
def _orthogonal_error(basis: tuple[Vec3,Vec3,Vec3]) -> float:
    return max(sum(abs(dot(u,v)-(i==j)) for j,v in enumerate(basis)) for i,u in enumerate(basis))


def _rigid_error(f: Frame, *p: Vec3) -> float:
    residual = _orthogonal_error(f.basis)
    error = _error(f.origin_mm,*p)
    return error+4*residual*max(1.,*(dist(q,f.origin_mm) for q in p)) if residual else error


def _delta(a: Box, b: Box) -> Vec3:
    return tuple(max(0., a.lo_mm[i]-b.hi_mm[i], b.lo_mm[i]-a.hi_mm[i]) for i in range(3))


def box_far(a: Box, b: Box, required: float) -> bool:
    for i in range(3):
        if (a.lo_mm[i] > nextafter(b.hi_mm[i]+required,inf) or
            b.lo_mm[i] > nextafter(a.hi_mm[i]+required,inf)):
            return True
    return hypot(*_delta(a, b)) > required + _error(a.lo_mm, b.lo_mm, a.hi_mm, b.hi_mm)


def _cells(b: Box, pad: float):
    return product(*(range(floor((a-pad)/32), floor((z+pad)/32)+1) for a, z in zip(b.lo_mm, b.hi_mm)))


class Spatial:
    """Insertion-ordered index; dictionary bucket order is never a routing decision."""
    def __init__(self):
        self.buckets = {}
        self.entries = []

    def add(self, box: Box, value, pad: float = 0.):
        index = len(self.entries)
        self.entries.append((box, value))
        for key in _cells(box, pad):
            self.buckets.setdefault(key, []).append(index)

    def near(self, box: Box, pad: float):
        indices = set()
        for key in _cells(box, pad):
            indices.update(self.buckets.get(key, ()))
        return (self.entries[i] for i in sorted(indices))


def _box_point(p, lo, hi):
    g = tuple(max(a-x, x-b) for a, x, b in zip(lo, p, hi))
    return hypot(*(max(0., k) for k in g)) if max(g) > 0 else max(g)


def _segment_box(p, q, lo, hi):
    """Minimize the squared Euclidean distance in each fixed face regime."""
    if _axis_segment(p,q):
        return hypot(*(max(0., lo[i]-max(p[i], q[i]), min(p[i], q[i])-hi[i]) for i in range(3)))
    d = sub(q, p)
    cuts = [0., 1.]
    for x, v, a, b in zip(p, d, lo, hi):
        if v:
            cuts.extend(t for e in (a, b) if 0 < (t := (e-x)/v) < 1)
    cuts.sort()
    best = min(_box_point(p, lo, hi), _box_point(q, lo, hi))
    for a, b in zip(cuts, cuts[1:]):
        mid = shifted(p, d, (a+b)/2)
        active = tuple((i, lo[i] if x < lo[i] else hi[i]) for i, x in enumerate(mid) if not lo[i] <= x <= hi[i])
        denom = sum(d[i]**2 for i, _ in active)
        t = min(b, max(a, sum((f-p[i])*d[i] for i, f in active)/denom)) if denom else (a+b)/2
        best = min(best, _box_point(shifted(p, d, t), lo, hi))
    return best


def _clip(p, q, lo, hi):
    a, b = 0., 1.
    for x, d, f, g in zip(p, sub(q, p), lo, hi):
        if not d:
            if not f <= x <= g:
                return None
            continue
        s, t = sorted(((f-x)/d, (g-x)/d))
        a, b = max(a, s), min(b, t)
        if a > b:
            return None
    return (a, b)


def support(v: PlacedVolume, axis: Vec3, inflate: bool) -> float:
    d = tuple(dot(axis, u) for u in v.frame.basis)
    s = v.solid
    if isinstance(s, Box):
        hi = sum(t*(a if t < 0 else b) for t, a, b in zip(d, s.lo_mm, s.hi_mm))
    elif isinstance(s, Cylinder):
        e = unit(sub(s.b_mm, s.a_mm))
        hi = max(dot(d, s.a_mm), dot(d, s.b_mm)) + s.radius_mm * hypot(*cross(e, d))
    else:
        hi = max(dot(d, p) for p in s.vertices_mm)
    return dot(axis, v.frame.origin_mm) + hi + (sum(abs(t)*k for t, k in zip(d, v.inflate_mm)) if inflate else 0.)


def _planes(v):
    shape = v.solid
    for face in shape.faces:
        a, b, c = (shape.vertices_mm[i] for i in face[:3])
        n = unit(cross(sub(b, a), sub(c, a)))
        yield n, dot(n, a)


def _point_volume(v, p):
    s = v.solid
    if isinstance(s, Box):
        return _box_point(p, sub(s.lo_mm, v.inflate_mm), add(s.hi_mm, v.inflate_mm))
    if isinstance(s, Cylinder):
        w = sub(s.b_mm, s.a_mm)
        h, u = hypot(*w), unit(w)
        v0 = sub(p, s.a_mm)
        z = dot(v0, u)
        dx, dz = hypot(*cross(v0, u))-s.radius_mm, max(-z, z-h)
        return hypot(max(0., dx), max(0., dz)) if max(dx, dz) > 0 else max(dx, dz)
    return max(dot(n, p)-offset for n, offset in _planes(v))


def _signed_product(a, b):
    if min(a,b)>0.:
        return hypot(a,b)
    return max(a,b)


@lru_cache(maxsize=256)
def _axial_cylinder_probe(shape,inflate):
    # In its own cardinal frame the cylinder is a disk times an interval.
    # The tolerance box preserves that product: the disk dilates the radial
    # rectangle, and the axial interval extends independently.
    active = tuple(i for i in range(3) if shape.a_mm[i]!=shape.b_mm[i])
    if len(active)!=1:
        return None
    k, = active
    i,j = (d for d in range(3) if d!=k)
    ax,ay = shape.a_mm[i],shape.a_mm[j]
    ix,iy,iz = inflate[i],inflate[j],inflate[k]
    r = shape.radius_mm
    lo,hi = sorted((shape.a_mm[k],shape.b_mm[k]))
    centre = tuple((lo+hi)*.5 if d==k else shape.a_mm[d] for d in range(3))
    lo,hi = lo-iz,hi+iz

    def probe(p):
        radial = _signed_product(abs(p[i]-ax)-ix,abs(p[j]-ay)-iy)-r
        return _signed_product(radial,max(lo-p[k],p[k]-hi))

    return probe,centre


def _sagitta(piece, dt):
    return 0. if isinstance(piece, Straight) else nextafter(piece.radius_mm*(piece.sweep_rad*dt)**2/8, inf)


class Contact(NamedTuple):
    position: Vec3
    upper: float | None


def solid_contact(piece: Piece, radius: float, v: PlacedVolume) -> Contact | None:
    """None is continuous clearance, not the absence of a sampled hit."""
    frame, shape = v.frame, v.solid
    is_box = isinstance(shape,Box)
    cylinder = isinstance(shape,Cylinder)
    axial = _axial_cylinder_probe(shape,v.inflate_mm) if cylinder and any(v.inflate_mm) else None
    outer = 0. if is_box or axial else hypot(*v.inflate_mm)
    inner = min(v.inflate_mm) if cylinder and not axial else 0.
    if is_box:
        lo,hi = sub(shape.lo_mm,v.inflate_mm),add(shape.hi_mm,v.inflate_mm)
        if isinstance(piece,Straight):
            p,q = piece.a_mm,piece.b_mm
            a,b = local(frame,p),local(frame,q)
            if _axis_segment(a,b):
                error = _rigid_error(frame,p,q)
                if _segment_box(a,b,lo,hi)>radius+error:
                    return None
                k = next((i for i in range(3) if a[i]!=b[i]),None)
                t = 0. if k is None else min(1.,max(0.,(max(lo[k],min(a[k],b[k]))-a[k])/(b[k]-a[k])))
                pos = point(piece,t)
                upper = _box_point(local(frame,pos),lo,hi)+error-radius
                return Contact(pos,upper if upper<0. else None)
    if axial and isinstance(piece,Straight):
        p,q = piece.a_mm,piece.b_mm
        a,b = local(frame,p),local(frame,q)
        if _axis_segment(a,b):
            probe,centre = axial
            k = next((i for i in range(3) if a[i]!=b[i]),None)
            t = 0. if k is None else min(1.,max(0.,(centre[k]-a[k])/(b[k]-a[k])))
            pos = point(piece,t)
            signed = probe(local(frame,pos))-radius
            error = _rigid_error(frame,p,q,pos)
            if signed>error:
                return None
            return Contact(pos,signed+error if signed+error<0. else None)
    size = length(piece)
    if inner and isinstance(piece,Straight):
        # The inflation box contains this ball. Probe the closest station
        # to the axis early, before a near miss at an earlier station can
        # exhaust the subdivision and hide a firm penetration witness.
        p,q = piece.a_mm,piece.b_mm
        x,y = local(frame,p),local(frame,q)
        u = unit(sub(shape.b_mm,shape.a_mm))
        radial,step = cross(sub(x,shape.a_mm),u),cross(sub(y,x),u)
        dd = dot(step,step)
        t = min(1.,max(0.,-dot(radial,step)/dd)) if dd else .5
        at = point(piece,t)
        upper = _point_volume(v,local(frame,at))-inner+_rigid_error(frame,p,q,at)-radius
        if upper < 0.:
            return Contact(at,upper)
    pending = [(0., 1.)]
    while pending:
        a, b = pending.pop()
        m = (a+b)/2
        p, q, mid = point(piece, a), point(piece, b), point(piece, m)
        pp, qq, mm = (local(frame, x) for x in (p, q, mid))
        e = _rigid_error(frame, p, q, mid)
        # Box chord is exact up to rounding; the other convex shapes use Lipschitz bounds.
        if is_box:
            chord = _segment_box(pp, qq, lo, hi)
            if chord - _sagitta(piece, b-a) > radius + e:
                continue
        probe = _box_point(mm,lo,hi) if is_box else axial[0](mm) if axial else _point_volume(v,mm)
        if is_box or cylinder or probe < 0.:
            if probe-inner+e < radius:
                return Contact(mid,probe-inner+e-radius)
        step = (b-a)*size
        if probe-step/2 > radius+outer+e:
            continue
        if step <= 0.000001:
            return Contact(mid, None)
        pending.extend(((m, b), (a, m)))
    return None


def _axis_segment(p, q):
    return sum(x != y for x, y in zip(p, q)) <= 1


def _segment_pair(p, q, a, b):
    """Lower bound via the separating direction at the candidate closest points."""
    u, v = sub(q, p), sub(b, a)
    def project(x, origin, d):
        dd = dot(d, d)
        return shifted(origin, d, min(1., max(0., dot(sub(x, origin), d)/dd))) if dd else origin
    w = sub(p, a)
    candidates = [(e, project(e, a, v)) for e in (p, q)]+[(project(e, p, u), e) for e in (a, b)]
    k = cross(u, v)
    kk = dot(k, k)
    if kk:
        s, t = -dot(cross(w, v), k)/kk, -dot(cross(w, u), k)/kk
        if 0 <= s <= 1 and 0 <= t <= 1:
            candidates.append((shifted(p, u, s), shifted(a, v, t)))
    left,right = min(candidates,key=lambda pair:dist(*pair))
    closest = sub(left,right)
    hi = hypot(*closest)
    uu = dot(u,u)
    witness = max(0.,min(1.,dot(sub(left,p),u)/uu)) if uu else 0.
    if not hi:
        return 0., 0., witness
    n = scale(closest, 1/hi)
    lo = min(dot(p, n), dot(q, n))-max(dot(a, n), dot(b, n))
    return lo, hi, witness


def pair_contact(p: Piece, q: Piece, required: float, *, station_delta: float | None = None,
                 nonlocal_mm: float = 0.) -> Contact | None:
    if station_delta is None and isinstance(p, Straight) and isinstance(q, Straight) and _axis_segment(p.a_mm, p.b_mm) and _axis_segment(q.a_mm, q.b_mm):
        delta = tuple(max(0., min(p.a_mm[i], p.b_mm[i])-max(q.a_mm[i], q.b_mm[i]),
                          min(q.a_mm[i], q.b_mm[i])-max(p.a_mm[i], p.b_mm[i])) for i in range(3))
        gap = hypot(*delta)
        error = _error(p.a_mm,p.b_mm,q.a_mm,q.b_mm)
        if gap>=required+error:
            return None
        if gap+error<required:
            nearest = tuple(min(max(a,b),max(min(a,b),min(c,d)))
                            for a,b,c,d in zip(p.a_mm,p.b_mm,q.a_mm,q.b_mm))
            return Contact(nearest,gap+error-required)
        if sum(d != 0. for d in delta) == 1 and max(delta) >= required:
            # Compare the exact gap of two binary64 coordinate intervals at equality.
            from fractions import Fraction
            axis = next(i for i, d in enumerate(delta) if d)
            pairs = sorted((sorted((p.a_mm[axis], p.b_mm[axis])), sorted((q.a_mm[axis], q.b_mm[axis]))))
            if Fraction(pairs[1][0])-Fraction(pairs[0][1]) >= Fraction(required):
                return None
    l1, l2 = length(p), length(q)
    pending = [(0., 1., 0., 1.)]
    while pending:
        a, b, c, d = pending.pop()
        if station_delta is not None and station_delta + d*l2-a*l1 < nonlocal_mm:
            continue
        pp, pq, qp, qq = point(p, a), point(p, b), point(q, c), point(q, d)
        lo, hi, s = _segment_pair(pp, pq, qp, qq)
        e = _error(pp, pq, qp, qq) + _sagitta(p, b-a) + _sagitta(q, d-c)
        if lo-e >= required:
            continue
        if hi+e < required and (station_delta is None or station_delta+c*l2-b*l1 >= nonlocal_mm):
            return Contact(point(p, a+(b-a)*s), hi+e-required)
        s1, s2 = (b-a)*l1, (d-c)*l2
        if max(s1, s2) <= .000001:
            return Contact(point(p, (a+b)/2), None)
        if s1 >= s2:
            m = (a+b)/2
            pending.extend(((m, b, c, d), (a, m, c, d)))
        else:
            m = (c+d)/2
            pending.extend(((a, b, m, d), (a, b, c, m)))
    return None


def _deepest_pair(p: Piece, q: Piece, upper: float) -> Contact | None:
    """Tighten a known distance upper bound, to 0.01 mm, for repair ranking."""
    l1,l2 = length(p),length(q)
    pending = [(0.,1.,0.,1.)]
    found = None
    while pending:
        a,b,c,d = pending.pop()
        pp,pq,qp,qq = point(p,a),point(p,b),point(q,c),point(q,d)
        lo,hi,s = _segment_pair(pp,pq,qp,qq)
        error = _error(pp,pq,qp,qq)+_sagitta(p,b-a)+_sagitta(q,d-c)
        if hi+error<upper:
            upper = hi+error
            found = Contact(point(p,a+(b-a)*s),upper)
        if lo-error>=upper-.01:
            continue
        e,f = _sagitta(p,b-a),_sagitta(q,d-c)
        if e==f==0.:
            continue
        if e>f or e==f and (b-a)*l1>=(d-c)*l2:
            m = (a+b)*.5
            pending.extend(((m,b,c,d),(a,m,c,d)))
        else:
            m = (c+d)*.5
            pending.extend(((a,b,m,d),(a,b,c,m)))
    return found


def line_inside(line: Straight, v: PlacedVolume, radius: float, *, section: bool = False) -> bool:
    """The tube over the line lies inside a convex region (end balls included)."""
    for world in (line.a_mm, line.b_mm):
        p = local(v.frame, world)
        s = v.solid
        r = radius + _rigid_error(v.frame, world)
        if isinstance(s, Box):
            if any(min(p[i]-s.lo_mm[i], s.hi_mm[i]-p[i]) < r for i in range(2 if section else 3)):
                return False
        elif isinstance(s, Cylinder):
            u = unit(sub(s.b_mm, s.a_mm))
            v0 = sub(p, s.a_mm)
            z = dot(v0, u)
            if hypot(*cross(v0, u)) + r > s.radius_mm or (not section and min(z, dist(s.a_mm, s.b_mm)-z) < r):
                return False
        elif section or any(dot(n, p) + r > offset for n, offset in _planes(v)):
            return False
    return True


def portion_near(line: Straight, box: Box, radius: float) -> Straight | None:
    r = radius + _error(line.a_mm, line.b_mm, box.lo_mm, box.hi_mm)
    lim = _clip(line.a_mm, line.b_mm, sub(box.lo_mm, (r,)*3), add(box.hi_mm, (r,)*3))
    return Straight(*(point(line, t) for t in lim)) if lim else None


def line_stations(line: Straight, v: PlacedVolume) -> tuple[float, float] | None:
    """Closed nominal centreline interval for boxes and flat-ended cylinders."""
    s = v.solid
    p, q = local(v.frame, line.a_mm), local(v.frame, line.b_mm)
    if isinstance(s, Box):
        return _clip(p, q, s.lo_mm, s.hi_mm)
    if isinstance(s, Cylinder):
        u = unit(sub(s.b_mm, s.a_mm))
        p0, d = sub(p, s.a_mm), sub(q, p)
        pz, dz = dot(p0, u), dot(d, u)
        h = dist(s.a_mm, s.b_mm)
        interval = _clip((pz, 0., 0.), (pz+dz, 0., 0.), (0., 0., 0.), (h, 0., 0.))
        w, z = cross(p0, u), cross(d, u)
        aa, bb, cc = dot(z, z), dot(w, z), dot(w, w)-s.radius_mm**2
        if not interval:
            return None
        if not aa:
            return interval if cc <= 0 else None
        discriminant = bb**2-aa*cc
        if discriminant < 0.:
            return None
        root = discriminant**.5
        lo, hi = max(interval[0], (-bb-root)/aa), min(interval[1], (-bb+root)/aa)
        return (lo, hi) if lo <= hi else None
    a, b = 0., 1.
    for n, offset in _planes(v):
        x, d = dot(n, p)-offset, dot(n, sub(q, p))
        if not d:
            if x > 0.:
                return None
        elif d > 0.:
            b = min(b, -x/d)
        else:
            a = max(a, -x/d)
        if a > b:
            return None
    return a, b


def move(piece, da, db):
    if isinstance(piece, Straight):
        return Straight(add(piece.a_mm, da), add(piece.b_mm, db))
    return Arc(add(piece.centre_mm, da), piece.radial0, piece.tangent0, piece.radius_mm, piece.sweep_rad)


def swept_box(piece, end):
    a, b = bounds(piece), bounds(end)
    return Box(tuple(min(x, y) for x, y in zip(a.lo_mm, b.lo_mm)), tuple(max(x, y) for x, y in zip(a.hi_mm, b.hi_mm)))


def motion_bounds(box, a, b):
    """A straight's endpoint displacement interpolates; an arc translates rigidly."""
    if a == b == ZERO:
        return box
    return Box(tuple(nextafter(x+min(0.,u,v),-inf) for x,u,v in zip(box.lo_mm,a,b)),
               tuple(nextafter(x+max(0.,u,v),inf) for x,u,v in zip(box.hi_mm,a,b)))
