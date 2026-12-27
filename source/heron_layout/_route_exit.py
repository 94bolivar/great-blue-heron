"""Conservative curvature traps made by the union of several solid cross-sections."""
from math import asin,dist,hypot,sqrt,ulp

from .geometry import transform
from .model import Box,Cylinder,ID,PlacedVolume,Vec3
from ._route_search import EPS


def _cover(rectangles,lo,hi):
    """Every transverse slice between rectangle edges must have no uncovered interval."""
    cuts = sorted({lo[0],hi[0],*(x for a,b,_,_,_,_ in rectangles for x in (a,b) if lo[0] < x < hi[0])})
    for left,right in zip(cuts,cuts[1:]):
        until = lo[1]
        for _,_,a,b,_,_ in sorted((r for r in rectangles if r[0] <= left and r[1] >= right),key=lambda r:r[2]):
            if a > until:
                break
            until = max(until,b)
            if until >= hi[1]:
                break
        if until < hi[1]:
            return False
    return True


def compulsory_plane(start: Vec3, end: Vec3, forward_mm: float, station_mm: float,
                     bend_mm: float, shortest_splice_relief: float | None, error: float) -> bool:
    """Before that plane a bounded-curvature departure has travelled at most R asin(t/R)."""
    limit = bend_mm*asin(station_mm/bend_mm)+error
    if shortest_splice_relief is not None and shortest_splice_relief<=limit:
        return False
    if forward_mm < -error or forward_mm > station_mm:
        return True
    goal_station = min(station_mm,max(0.,forward_mm+error))
    return dist(start,end)>bend_mm*asin(goal_station/bend_mm)+error


def cylinder_shadow(p: Vec3, far: Vec3, axis: int, sign: float, bend: float, tube: float,
                    volume: PlacedVolume, splice_relief: float | None = None) -> tuple[Vec3,float,float] | None:
    """Find a plane on which a transverse cylindrical solid blocks the whole reachable disk."""
    cylinder = volume.solid
    if not isinstance(cylinder,Cylinder):
        return None
    frame = volume.frame
    if any(sum(abs(x)==1. for x in u)!=1 or sum(x!=0. for x in u)!=1 for u in frame.basis):
        return None
    a,b = (transform(frame,q) for q in (cylinder.a_mm,cylinder.b_mm))
    longitudinal = tuple(i for i in range(3) if a[i]!=b[i])
    if len(longitudinal)!=1 or longitudinal[0]==axis:
        return None
    normal, = longitudinal
    side = next(i for i in range(3) if i not in (axis,normal))
    pad = tuple(sum(abs(u[i])*e for u,e in zip(frame.basis,volume.inflate_mm)) for i in range(3))
    err = max(EPS,1024*ulp(max(1.,bend,tube,cylinder.radius_mm,*map(abs,(*p,*far,*a,*b,*pad)))))
    axial_min,axial_max = min(a[normal],b[normal]),max(a[normal],b[normal])
    middle = sign*(a[axis]-p[axis])
    front = middle-cylinder.radius_mm-pad[axis]
    forward = sign*(far[axis]-p[axis])
    best = None
    near_face = tuple(front-fraction*tube for fraction in (-.5,-.25,0.,.25,.5,.75))
    # A wire beside a column may just miss its rounded front, but still be
    # unable to turn away before reaching the broader central section.
    near_axis = (middle-pad[axis]*2.,middle-pad[axis],middle)
    for t in (*near_face,*near_axis):
        x = p[axis]+sign*t
        advance = t+err
        radius = bend-err
        # Here the goal lies beyond the plane, so the first crossing is
        # compulsory. Before advancing R the tangent cannot be sideways.
        if not err<t or advance>=radius or not compulsory_plane(p,far,forward,advance,radius,splice_relief,err):
            continue
        lateral = advance*advance/(radius+sqrt(radius*radius-advance*advance))+err
        if p[normal]-lateral < axial_min+err or p[normal]+lateral > axial_max-err:
            continue
        # Distance to the disk plus its tolerance rectangle. Even the
        # farthest reachable centreline is closer than the wire radius.
        along = max(0.,abs(x-a[axis])-pad[axis]+err)
        across = max(0.,abs(p[side]-a[side])+lateral-pad[side]+err)
        upper = max(0.,hypot(along,across)-cylinder.radius_mm)-tube+err
        if upper < 0. and (best is None or upper < best[2]):
            best = (tuple(x if i==axis else y for i,y in enumerate(p)),lateral,upper)
    return best


def box_shadow(p: Vec3, far: Vec3, axis: int, sign: float, bend: float, tube: float,
               box: Box, splice_relief: float | None = None) -> tuple[Vec3,float,float] | None:
    """Test rounded tube contact, including a centreline just outside a box's projection."""
    lo,hi = box.lo_mm,box.hi_mm
    error = max(EPS,1024*ulp(max(1.,bend,tube,*map(abs,(*p,*far,*lo,*hi)))))
    transverse = tuple(i for i in range(3) if i!=axis)
    depth = min(min(p[i]-lo[i],hi[i]-p[i]) for i in transverse)
    gap = hypot(*(max(0.,lo[i]-p[i],p[i]-hi[i]) for i in transverse))
    face = lo[axis] if sign>0. else hi[axis]
    leading = sign*(face-p[axis])
    thickness = hi[axis]-lo[axis]
    advance_to_goal = sign*(far[axis]-p[axis])
    radius = bend-error
    best = None
    for offset in (-.875,-.75,-.625,-.5,-.375,-.25,-.125,0.,.125,.25,.5,.75,1.):
        t = leading+tube*offset
        advance = t+error
        if offset*tube>thickness or t<=error or advance>=radius:
            continue
        if not compulsory_plane(p,far,advance_to_goal,advance,radius,splice_relief,error):
            continue
        lateral = advance*advance/(radius+sqrt(radius*radius-advance*advance))+error
        across = max(0.,lateral-depth) if depth>=0. else lateral+gap
        upper = hypot(max(0.,-tube*offset)+error,across)-tube+error
        if upper<0. and (best is None or upper<best[2]):
            best = tuple(p[i]+sign*t if i==axis else p[i] for i in range(3)),lateral,upper
    return best


def union_shadow(p: Vec3, far: Vec3, axis: int, sign: float, bend: float, tube: float,
                 boxes: list[tuple[ID,Box]], splice_relief: float | None = None
                 ) -> tuple[tuple[ID,...], Vec3, float, float] | None:
    """Prove a tube hit before the first perpendicular heading, or return no conclusion."""
    if len(boxes) < 2:
        return None
    i,j = (k for k in range(3) if k != axis)
    planes = sorted({sign*((b.lo_mm if sign > 0 else b.hi_mm)[axis]-p[axis])-tube*f
                     for _,b in boxes for f in (.25,.5,.75)})
    forward = sign*(far[axis]-p[axis])
    for t in planes:
        if not EPS < t < bend-EPS:
            continue
        if not compulsory_plane(p,far,forward,t+EPS,bend,splice_relief,EPS):
            continue
        x = p[axis]+sign*t
        lateral = t*t/(bend+sqrt(bend*bend-t*t))+EPS
        lo,hi = (p[i]-lateral,p[j]-lateral),(p[i]+lateral,p[j]+lateral)
        rectangles = []
        for key,b in boxes:
            distance = max(0.,b.lo_mm[axis]-x,x-b.hi_mm[axis])
            if distance+EPS < tube and b.hi_mm[i] > lo[0] and b.lo_mm[i] < hi[0] and b.hi_mm[j] > lo[1] and b.lo_mm[j] < hi[1]:
                rectangles.append((b.lo_mm[i]+EPS,b.hi_mm[i]-EPS,b.lo_mm[j]+EPS,b.hi_mm[j]-EPS,key,distance+EPS-tube))
        if len(rectangles) >= 2 and _cover(rectangles,lo,hi):
            return (tuple(sorted(r[4] for r in rectangles)),tuple(x if k == axis else y for k,y in enumerate(p)),
                    lateral,max(r[5] for r in rectangles))
    return None
