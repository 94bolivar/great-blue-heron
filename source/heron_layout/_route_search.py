"""Deterministic tangent-circle candidates and sparse heading-aware search."""
from __future__ import annotations

from heapq import heappop, heappush
from itertools import chain, count, permutations, product, zip_longest
from math import acos, atan2, dist, hypot, pi, tan
from typing import NamedTuple

from .geometry import point, tangent
from .model import Arc, Piece, Straight, Vec3
from ._route_clearance import AXES, add, cross, dot, scale, shifted, sub, unit

EPS = 1.e-8  # Representation, not physical clearance.
SHORT = 1.e-3  # A straight between two bends must be long enough to have a direction.


class Port(NamedTuple):
    point: Vec3
    axis: Vec3
    relief: float


def join(pieces: tuple[Piece, ...]) -> tuple[Piece, ...]:
    result = []
    for piece in pieces:
        if (result and isinstance(piece, Straight) and isinstance(result[-1], Straight)
                and dot(tangent(result[-1], 0.), tangent(piece, 0.)) > 0.
                and hypot(*cross(tangent(result[-1], 0.), tangent(piece, 0.))) < EPS):
            result[-1] = Straight(result[-1].a_mm, piece.b_mm)
        else:
            result.append(piece)
    return tuple(result)


def _turn(a, b, radius, max_turn):
    """Turn angle and the length it takes from both legs, or None for a straight or too sharp a corner."""
    sine, cosine = hypot(*cross(a, b)), dot(a, b)
    angle = atan2(sine, cosine)
    if sine <= EPS or angle > max_turn:
        return None
    return angle, radius*tan(angle/2)


def _arc(p, a, b, radius, angle, trim):
    head = shifted(p, a, -trim)
    radial = unit(sub(scale(a, dot(a, b)), b))
    return Arc(shifted(head, radial, -radius), radial, a, radius, angle)


def fillet(vertices, start: Port, end: Port, radius: float, max_turn: float) -> tuple[Piece, ...]:
    points = [vertices[0]]
    for p in vertices[1:]:
        if dist(p, points[-1]) < EPS:
            continue
        if len(points) > 1:
            a, b = sub(points[-1], points[-2]), sub(p, points[-1])
            if dot(a, b) > 0 and hypot(*cross(unit(a), unit(b))) < EPS:
                points.pop()
        points.append(p)
    if len(points) < 2:
        return ()
    axes = [unit(sub(b, a)) for a, b in zip(points, points[1:])]
    if dist(axes[0], start.axis) > EPS or dist(axes[-1], scale(end.axis, -1.)) > EPS:
        return ()
    if len(points) == 2:
        return (Straight(*points),) if dist(*points) >= start.relief+end.relief else ()
    # Decide on lengths alone first; most candidates end here.
    turns, last_trim = [], start.relief
    for i, corner in enumerate(points[1:-1]):
        turn = _turn(axes[i], axes[i+1], radius, max_turn)
        if turn is None or dist(points[i], corner) < turn[1]+last_trim+(SHORT-EPS if i else 0.):
            return ()
        turns.append(turn)
        last_trim = turn[1]
    if dist(points[-2], points[-1]) < last_trim+end.relief:
        return ()
    result = []
    p = points[0]
    for i, (corner, turn) in enumerate(zip(points[1:-1], turns)):
        v = _arc(corner, axes[i], axes[i+1], radius, *turn)
        head = point(v, 0.)
        if dist(p, head) < SHORT/2:
            return ()
        result.extend((Straight(p, head), v))
        p = point(v, 1.)
    if dist(p, points[-1]) < SHORT/2:
        return ()
    result.append(Straight(p, points[-1]))
    return tuple(result)


def _elbow(a, u, b, v):
    perp = cross(u, v)
    denom = dot(perp, perp)
    if denom < EPS or abs(dot(sub(b, a), perp)) > EPS:
        return None
    d = dot(cross(sub(b, a), v), perp) / denom
    e = dot(cross(sub(b, a), u), perp) / denom
    if min(d, e) > EPS:
        return shifted(a, u, d)
    return None


def direct(a: Port, b: Port, radius: float, max_turn: float):
    p, q = a.point, b.point
    yield (p, q)
    v = _elbow(p, a.axis, q, b.axis)
    if v is not None:
        yield p, v, q
    if dist(a.axis, scale(b.axis, -1.)) < EPS:
        along = dot(sub(q, p), a.axis)
        lateral = sub(sub(q, p), scale(a.axis, along))
        width = hypot(*lateral)
        if width > EPS:
            angle = min(max_turn, acos(max(-1., 1-width/(2*radius))))
            for fraction in (.99, .89, .70, .50):
                phi = fraction*angle
                if phi <= EPS:
                    continue
                trim = radius*tan(phi/2)
                run = width/tan(phi)
                surplus = along-run-2*trim-a.relief-b.relief
                if surplus <= EPS:
                    continue
                for split in (.5, .05, .95):
                    d = a.relief+trim+split*surplus
                    yield p, shifted(p, a.axis, d), shifted(q, a.axis, d+run-along), q


def transverse_return(a: Port, b: Port, radius: float, max_turn: float):
    """Two true quarter turns between offset ends facing the same way."""
    if max_turn<pi/2 or dist(a.axis,b.axis)>=EPS:
        return
    p,q = a.point,b.point
    along = dot(sub(q,p),a.axis)
    across = sub(sub(q,p),scale(a.axis,along))
    if hypot(*across)<=2*radius+SHORT:
        return
    # The bridge must be exactly transverse: otherwise one end needs
    # more than a right angle while the other needs less.
    room = max(a.relief,b.relief+along)+radius
    axis = next((i for i,x in enumerate(a.axis) if abs(x)==1.),None)
    for extra in (SHORT,.25*radius,.5*radius,.75*radius,radius,1.5*radius):
        apex = shifted(p,a.axis,room+extra)
        far = add(apex,across) if axis is None else tuple(apex[i] if i==axis else v for i,v in enumerate(q))
        yield p,apex,far,q


def _turn_lengths(a, b, r, pitch):
    d = sub(b.point, a.point)
    toward = dot(d, a.axis)
    return tuple(sorted({a.relief+r+SHORT, a.relief+r+pitch/2, a.relief+r+pitch,
                         a.relief+r+2*pitch, a.relief+r+3*pitch,
                         max(a.relief+r+SHORT, toward-b.relief-r),
                         max(a.relief+r+SHORT, (toward+a.relief-b.relief)/2)}))


def corridors(a: Port, b: Port, r, pitch):
    """A few low-bend rectangular corridors before graph search.

    Offsets of a few wire pitches let neighbouring terminals run side by side.
    """
    lane = r/6+.5
    da, db = (tuple(sorted({*_turn_lengths(p, q, r, pitch), *(p.relief+r+SHORT+k*lane for k in range(1, 6))}))
              for p, q in ((a, b), (b, a)))
    pairs = sorted(((x+y, x, y) for x in da for y in db))
    for _, x, y in pairs:
        p, q = shifted(a.point, a.axis, x), shifted(b.point, b.axis, y)
        yield a.point, p, q, b.point
        for order in permutations(i for i in range(3) if abs(p[i]-q[i]) > EPS):
            points = [a.point, p]
            here = list(p)
            for i in order:
                here[i] = q[i]
                points.append(tuple(here))
            yield (*points, b.point)


def _steer_companion(points,a,b,separation):
    left,right = dist(points[0],points[1]),dist(points[-1],points[-2])
    da,db = sub(a.point,points[0]),sub(b.point,points[-1])
    along = sub(b.point,a.point)
    if hypot(*along)<EPS:
        return
    along = unit(along)
    u = unit(cross(along,min(AXES,key=lambda axis:abs(dot(along,axis)))))
    v = cross(along,u)
    shifts = ((0.,0.,0.),)
    if len(points)>4:
        shifts += (scale(u,separation),scale(u,-separation),scale(v,separation),scale(v,-separation))
    span = len(points)-3
    for bump,spread in product(shifts,(0.,separation,-separation)):
        p = shifted(a.point,a.axis,max(a.relief+SHORT,left+spread))
        q = shifted(b.point,b.axis,max(b.relief+SHORT,right+spread))
        middle = tuple(add(add(x,add(scale(da,1.-i/span),scale(db,i/span))),bump)
                       for i,x in enumerate(points[2:-2],1))
        yield (a.point,p,*middle,q,b.point)


def offset_corridors(pieces, a: Port, b: Port, separation: float, *, local_first=False):
    """Retune coordinate runs of an already-clear parallel circuit's path.

    The companion is from the current scene and order. Its route grants no
    clearance to this one: every new fillet, straight and gap is checked.
    """
    points = [point(pieces[0],0.)]
    for arc in pieces:
        if isinstance(arc,Arc):
            points.append(shifted(point(arc,0.),arc.tangent0,arc.radius_mm*tan(arc.sweep_rad/2)))
    points.append(point(pieces[-1],1.))
    if len(points)<4:
        return
    if any(sum(abs(x-y)>EPS for x,y in zip(p,q))!=1 for p,q in zip(points,points[1:])):
        yield from _steer_companion(points,a,b,separation)
        return
    # Along each axis the path keeps one level per run. A run at either end belongs to a
    # terminal; every other run may move to either side, or stay, on its own.
    fixed, free = [], []
    for k in range(3):
        lo = 0
        for hi in range(1, len(points)+1):
            if hi != len(points) and abs(points[hi][k]-points[lo][k]) <= EPS:
                continue
            if lo == 0:
                if hi == len(points) and abs(a.point[k]-b.point[k]) > EPS:
                    return
                fixed.append((k, lo, hi, a.point[k]))
            elif hi == len(points):
                fixed.append((k, lo, hi, b.point[k]))
            else:
                free.append((k, lo, hi, points[lo][k]))
            lo = hi
    if len(free) > 5:
        return
    sides_to_try = product((1., -1., 0.), repeat=len(free))
    if local_first:
        one_run = (tuple(sign if i==j else 0. for i in range(len(free)))
                   for j in range(len(free)) for sign in (1.,-1.))
        sides_to_try = chain(one_run,(row for row in sides_to_try if sum(v!=0. for v in row)>1))
    for sides in sides_to_try:
        coordinates = [[0.,0.,0.] for _ in points]
        for (k, lo, hi, level), side in chain(((run, 0.) for run in fixed), zip(free, sides)):
            for i in range(lo, hi):
                coordinates[i][k] = level+side*separation
        yield tuple(map(tuple, coordinates))


def crossing_detours(a: Port, b: Port, radius: float, station: Vec3, rise: float):
    """Lift a short stretch of a straight through a crowding point."""
    along = dot(sub(station,a.point),a.axis)
    run = dist(a.point,b.point)
    u = unit(cross(a.axis,min(AXES,key=lambda x:abs(dot(x,a.axis)))))
    v = cross(a.axis,u)
    half = max(2.,radius/3)
    for height,ramp,lateral in product((rise,rise*2.),(radius/2,radius),(u,scale(u,-1.),v,scale(v,-1.))):
        if along-half-ramp<=a.relief or run-along-half-ramp<=b.relief:
            continue
        p,q,r,s = (shifted(a.point,a.axis,x) for x in (along-half-ramp,along-half,along+half,along+half+ramp))
        yield a.point,p,shifted(q,lateral,height),shifted(r,lateral,height),s,b.point


def bypasses(a: Port, b: Port, r: float, pitch: float):
    """Split an axis at a support level to cross in 3-D rather than a plan layer."""
    da, db = _turn_lengths(a, b, r, pitch), _turn_lengths(b, a, r, pitch)
    for x, y in sorted(((x,y) for x in da[:4] for y in db[:4]), key=lambda p: (sum(p), p)):
        p, q = shifted(a.point,a.axis,x), shifted(b.point,b.axis,y)
        for i, j, k in permutations(range(3)):
            if abs(p[i]-q[i]) <= EPS or abs(p[j]-q[j]) <= EPS:
                continue
            for fraction in (.5, .25, .75):
                middle = p[i]+(q[i]-p[i])*fraction
                u = list(p)
                u[k] = q[k]
                first = tuple(u)
                u[i] = middle
                second = tuple(u)
                u[j] = q[j]
                third = tuple(u)
                yield a.point, p, first, second, third, q, b.point
            for level in (max(p[k],q[k])+2*r+pitch/4, min(p[k],q[k])-2*r-pitch/4):
                u = list(p)
                u[k] = level
                first = tuple(u)
                u[i] = q[i]
                second = tuple(u)
                u[j] = q[j]
                third = tuple(u)
                yield a.point, p, first, second, third, q, b.point


def return_corridors(a: Port, b: Port, r: float, pitch: float):
    """An angled cross-box leg between parallel turns, then the destination turn."""
    for start,end,reverse in ((a,b,False),(b,a,True)):
        k = next((i for i,x in enumerate(start.axis) if abs(x)==1.),None)
        if k is None or end.axis[k] != 0.:
            continue
        for x,y in product(_turn_lengths(start,end,r,pitch),_turn_lengths(end,start,r,pitch)):
            p,q = shifted(start.point,start.axis,x),shifted(end.point,end.axis,y)
            if abs(p[k]-q[k]) <= 2*r+SHORT:
                continue
            middle = tuple(p[k] if i == k else v for i,v in enumerate(q))
            if dist(p,middle) <= 2*r+SHORT:
                continue
            corners = (start.point,p,middle,q,end.point)
            yield corners[::-1] if reverse else corners


def layers(a: Port, b: Port, r: float, pitch: float, lo: Vec3, hi: Vec3):
    """Rise above occupied component rows, then join support points in one layer."""
    offsets_a, offsets_b = _turn_lengths(a, b, r, pitch), _turn_lengths(b, a, r, pitch)
    for k in (2, 0, 1):
        if abs(a.axis[k]) > EPS or abs(b.axis[k]) > EPS:
            continue
        i, j = (x for x in range(3) if x != k)
        mid = (a.point[k]+b.point[k])/2.
        pad = 2*(r+SHORT)
        levels = (+1, -1)
        heights = sorted({a.point[k]+s*pad for s in levels} | {b.point[k]+s*pad for s in levels} |
                         {lo[k]+pitch, hi[k]-pitch, mid,
                          (a.point[k]+b.point[k]+lo[k])/3., (a.point[k]+b.point[k]+hi[k])/3.},
                         key=lambda h: (abs(h-mid), h))
        for z in heights:
            if not lo[k] < z < hi[k] or min(abs(z-a.point[k]),abs(z-b.point[k])) <= pad:
                continue
            for x, y in sorted(((x,y) for x in offsets_a for y in offsets_b),key=lambda p:(sum(p),p)):
                p, q = shifted(a.point,a.axis,x), shifted(b.point,b.axis,y)
                if any(p[t] <= lo[t] or p[t] >= hi[t] or q[t] <= lo[t] or q[t] >= hi[t] for t in (i,j)):
                    continue
                high_p, high_q = (tuple(z if t==k else v for t,v in enumerate(u)) for u in (p,q))
                sx, sy = abs(p[i]-q[i]), abs(p[j]-q[j])
                if sx > pad and sy > pad:
                    for f in (i,j):
                        corner = tuple(high_q[t] if t==f else v for t,v in enumerate(high_p))
                        yield a.point, p, high_p, corner, high_q, q, b.point
                if sx > pad:
                    for y0 in (min(p[j],q[j])-pad, max(p[j],q[j])+pad):
                        if lo[j] < y0 < hi[j]:
                            p1, q1 = (tuple(y0 if t==j else v for t,v in enumerate(u)) for u in (high_p,high_q))
                            yield a.point, p, high_p, p1, q1, high_q, q, b.point
                if sy > pad:
                    for x0 in (min(p[i],q[i])-pad, max(p[i],q[i])+pad):
                        if lo[i] < x0 < hi[i]:
                            p1, q1 = (tuple(x0 if t==i else v for t,v in enumerate(u)) for u in (high_p,high_q))
                            yield a.point, p, high_p, p1, q1, high_q, q, b.point


def interleave(*sources):
    for group in zip_longest(*sources):
        for value in group:
            if value is not None:
                yield value


def inclined_layers(a: Port, b: Port, r, pitch, lo: Vec3, hi: Vec3, heights):
    """Cross on a high span, with short, oblique ramps rather than four right angles."""
    pad = r+SHORT
    floor = max(a.point[2],b.point[2])
    candidates = {floor+pad, floor+2*pad, floor+3*pad, hi[2]-pitch/2, *heights}

    def approaches(start, other, z):
        if abs(start.axis[2]) > EPS:
            if (z-start.point[2])*start.axis[2] > start.relief+pad:
                yield None,(start.point[0],start.point[1],z)
            return
        rise = z-start.point[2]
        side = (-start.axis[1],start.axis[0],0.)
        toward = sub(other.point,start.point)
        normal = dot(side,toward)
        order = (0., .5, -.5, 1., -1.) if normal>=0. else (0., -.5, .5, -1., 1.)
        for slope in (.5,1.,.25):
            for lateral in order:
                run = add(scale(start.axis,slope),scale(side,lateral))
                heading = unit((run[0],run[1],1.))
                trim = r*tan(acos(max(-1.,min(1.,dot(heading,start.axis))))/2.)
                for free in (SHORT,pitch/2):
                    base = shifted(start.point,start.axis,start.relief+trim+free)
                    high = (base[0]+rise*run[0],base[1]+rise*run[1],z)
                    if all(lo[i] < high[i] < hi[i] for i in (0,1)):
                        yield base,high

    for z in sorted(candidates):
        if not floor+pad/2 < z < hi[2]-SHORT:
            continue
        left,right = tuple(approaches(a,b,z)),tuple(approaches(b,a,z))
        # Diagonal order reaches both fan-out ends before exhausting either one.
        for n in range(len(left)+len(right)-1):
            for i in range(max(0,n-len(right)+1),min(n+1,len(left))):
                u,p = left[i]
                v,q = right[n-i]
                yield (a.point,*(() if u is None else (u,)),p,q,*(() if v is None else (v,)),b.point)


def _levels(a, b, lower, upper, pitch, radius, extra):
    levels = []
    for i in range(3):
        av, bv = a[i], b[i]
        start = int(lower[i]//pitch)
        stop = int(upper[i]//pitch)+1
        values = {av, bv, (av+bv)/2, *extra[i]}
        stride = max(1,(stop-start+95)//96)
        values.update(k*pitch for k in range(start,stop,stride))
        values.update(x+sign*2*(radius+SHORT) for x in (av, bv) for sign in (-1, 1))
        levels.append(tuple(sorted(x for x in values if lower[i] <= x <= upper[i])))
    return levels


def _joins(p, axis, room, dest, approach, b, radius, max_turn):
    """Whether the last two corners of a path through p and dest leave room for their bends."""
    span = dist(p, dest)
    if span < EPS:
        return True
    heading = scale(sub(dest, p), 1/span)
    used = 0.
    for one, two, available in ((axis, heading, room), (heading, scale(b.axis, -1.), approach-b.relief)):
        if hypot(*cross(one, two)) <= EPS:
            if dot(one, two) < 0.:
                return False
            continue
        turn = _turn(one, two, radius, max_turn)
        if turn is None or turn[1] > available+EPS:
            return False
        used += turn[1]
    return used+SHORT <= span+EPS


def visibility(a: Port, b: Port, radius, max_turn, lower, upper, pitch, extra, spend, clear, *,
               diagonal=False,length_limit=float('inf'),price=None):
    """A* state includes the incoming heading and run available for the next fillet.

    A transition commits the previous straight and its destination fillet. The
    final straight is committed only after an exact connection to the end ray.
    """
    if any(lo >= hi for lo, hi in zip(lower, upper)):
        return
    headings = (*AXES, *(scale(u,-1.) for u in AXES))
    if diagonal:
        headings += tuple(unit(u) for u in product((-1.,0.,1.),repeat=3) if sum(x != 0. for x in u) > 1)

    def reaches(start,end):
        runs = _turn_lengths(start,end,radius,pitch)
        if diagonal:
            small = {start.relief+turn[1]+step for u in headings
                     if (turn := _turn(start.axis,u,radius,max_turn)) for step in (SHORT,pitch/4)}
            runs = tuple(sorted(set(runs)|small))
        return runs

    ends = tuple((shifted(b.point,b.axis,d),d) for d in reaches(b,a))
    levels = _levels(a.point,b.point,lower,upper,pitch,radius,extra)

    def steps(p,u,i,limit):
        if i < 6:
            k = i%3
            for x in levels[k] if u[k] > 0. else reversed(levels[k]):
                yield (x-p[k])*u[k],tuple(x if j==k else v for j,v in enumerate(p))
        else:
            # Step to component face levels on any of the axes this ray
            # crosses. Round queue keys, not the geometry of the actual ray.
            end = min(((hi if d > 0. else lo)-v)/d for v,d,lo,hi in zip(p,u,lower,upper) if d)
            distances = {(x-v)/d for v,d,ls in zip(p,u,levels) if d for x in ls
                         if limit < (x-v)/d < end}
            for distance in sorted(distances):
                yield distance,shifted(p,u,distance)

    def node(p,axis,run,first):
        where = tuple(round(x,7) for x in p) if diagonal else p
        return where,axis,round(min(run,radius+SHORT),8),first
    serial = count()
    heap = []
    seen = {}
    queued = {}
    turns = {}
    bounded = length_limit < float('inf')
    for d in reaches(a,b):
        p = shifted(a.point,a.axis,d)
        heappush(heap,(d+dist(p,b.point),next(serial),d,0.,p,a.axis,a.point,(a.point,p)))
    while heap:
        _,_,cost,used,p,axis,head,path = heappop(heap)
        run = dist(p, head)
        key = node(p,axis,run,len(path)==2)
        if cost >= seen.get(key, float('inf')):
            continue
        if not spend():
            return
        seen[key] = cost
        minimum = a.relief if len(path) == 2 else SHORT
        for dest, approach in ends:
            step = sub(dest,p)
            if dot(axis,step) < -EPS or dot(b.axis,step) > EPS or not _joins(p,axis,run-minimum,dest,approach,b,radius,max_turn):
                continue
            route = fillet((*path, dest, b.point), a, b, radius, max_turn)
            if route and all(clear(piece) for piece in route[-5:]):
                yield route
        for i, u in enumerate(headings):
            turn = _turn(axis, u, radius, max_turn)
            if turn is None or run < turn[1]+minimum:
                continue
            trim = turn[1]
            turn_key = p,axis,u
            if turn_key not in turns:
                turns[turn_key] = _arc(p,axis,u,radius,*turn)
            arc = turns[turn_key]
            if dist(head, point(arc, 0.)) < EPS:
                continue
            straight = Straight(head,point(arc,0.))
            if not clear(straight) or not clear(arc):
                continue
            priced = 0. if price is None else price(straight)+price(arc)
            new_head = point(arc,1.)
            completed = used+run-trim+radius*turn[0] if bounded else 0.
            if bounded and completed+dist(new_head,b.point) > length_limit+EPS:
                continue
            for step,q in steps(p,u,i,trim+SHORT):
                if step <= trim+SHORT:
                    continue
                # Every possible next bend removes at most R from this leg.
                # A blocked mandatory prefix excludes every farther node on the ray.
                if step > trim+radius+SHORT and not clear(Straight(new_head,shifted(q,u,-radius))):
                    break
                if bounded:
                    history = cost-used if price is not None and len(path)>2 else 0.
                    new_cost = completed+history+priced
                else:
                    new_cost = cost+step+radius/2+priced
                key = node(q,u,step-trim,False)
                if new_cost >= queued.get(key,float('inf')):
                    continue
                queued[key] = new_cost
                estimate = dist(new_head,b.point) if bounded else dist(q,b.point)
                heappush(heap,(new_cost+estimate,next(serial),new_cost,completed,q,u,new_head,(*path,q)))
