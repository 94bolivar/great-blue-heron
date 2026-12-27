"""Short spatial S paths for opposed terminal rays in tight stock budgets."""
from __future__ import annotations

from itertools import chain, islice, product
from math import atan2, ceil, cos, dist, hypot, isfinite, pi, sin

from scipy.optimize import brentq

from .geometry import bounds, length, point
from .model import Arc, Straight
from ._route_clearance import AXES, ZERO, add, cross, dot, scale, shifted, sub, unit
from ._route_search import EPS, SHORT, corridors, fillet, transverse_return


def short_returns(a,b,r,turn,cap):
    """Use planar and elevated quarter-turn returns for co-directed exits."""
    for corners in transverse_return(a,b,r,turn):
        path = fillet(corners,a,b,r,turn)
        if path and sum(map(length,path))<=cap:
            yield path
        _,p,q,_ = corners
        n = unit(cross(a.axis,sub(q,p)))
        if dot(n,AXES[2])<0.:
            n = scale(n,-1.)
        for f,d in product((.3,.5,.7),(8.,13.,18.,23.)):
            high = add(shifted(p,sub(q,p),f),scale(n,d))
            path = fillet((a.point,p,high,q,b.point),a,b,r,turn)
            if path and sum(map(length,path))<=cap:
                yield path


def local_stock_paths(r,ids,*,limit=8,bank_size=24,spend=None,allow_uncapped=False):
    """Proof-carrying proposals for a fixed local scene without passes or splices."""
    from ._route_plan import _port
    from ._route_unfused import analytic_paths
    work,banks = 0,[]
    for cid in ids:
        plan = r.plans[cid]
        a,b = (_port(t,r.surplus) for t in (plan.a,plan.b))
        cap = r._connection_limit(plan,a,b)
        if cap is None:
            return (),work,True
        if not allow_uncapped and not isfinite(cap):
            return (),work,False
        rectangular = (fillet(v,a,b,plan.bend,r.turn) for v in islice(corridors(a,b,plan.bend,6.),110))
        paths = chain(short_returns(a,b,plan.bend,r.turn,cap),analytic_paths(a,b,plan.bend,r.turn,cap),
                      islice(stock_slews(a,b,plan.bend,r.turn,cap),42),rectangular)
        bank,seen,geometry = [],set(),set()
        for pieces in paths:
            if spend is not None and not spend():
                return (),work,False
            work += 1
            if not pieces or pieces in seen:
                continue
            seen.add(pieces)
            n = sum(map(length,pieces))
            if n>cap:
                continue
            signature = tuple(tuple(round(v/2) for v in point(p,t)) for p in pieces for t in (0.,.5,1.))
            if signature in geometry or r._static(plan,pieces) is not None:
                continue
            route = r._oriented_result(plan,pieces,(),())
            entries = tuple((bounds(w.piece),w) for w in r.entries(plan,route))
            if any(r._wires_near(w,r.stubs,box) or r._wires_near(w,r.wires,box) for box,w in entries):
                continue
            geometry.add(signature)
            bank.append((route,entries,n))
            if len(bank)>=bank_size:
                break
        if not bank:
            return (),work,True
        banks.append(bank)
    result = []
    for choice in sorted(product(*banks),key=lambda c:sum(n for _,_,n in c)):
        if spend is not None and not spend():
            return result,work,False
        work += 1
        if any(r._pair(a,b,ab,bb) for i,(_,aa,_) in enumerate(choice) for _,bbank,_ in choice[:i]
               for (ab,a),(bb,b) in product(aa,bbank)):
            continue
        result.append(tuple((route,n) for route,_,n in choice))
        if len(result)==limit:
            break
    return result,work,True


def _slew(a,b,radius,maximum):
    angle = atan2(hypot(*cross(a,b)),dot(a,b))
    if angle<=EPS or angle>=pi-EPS:
        return ()
    count = ceil(angle/maximum)
    arc_angle = angle/count
    u = unit(sub(b,scale(a,dot(a,b))))
    p = ZERO
    pieces = []
    for j in range(count):
        theta = j*arc_angle
        heading = add(scale(a,cos(theta)),scale(u,sin(theta)))
        side = add(scale(a,-sin(theta)),scale(u,cos(theta)))
        arc = Arc(shifted(p,side,radius),scale(side,-1.),heading,radius,arc_angle)
        pieces.append(arc)
        p = point(arc,1.)
        if j+1<count:
            following = add(scale(a,cos(theta+arc_angle)),scale(u,sin(theta+arc_angle)))
            # The profile limits each arc; leave a real tangent straight between them.
            out = shifted(p,following,2*SHORT)
            pieces.append(Straight(p,out))
            p = out
    return tuple(pieces)


def _explode(groups,headings,runs,a,b,cap):
    if min(runs)<=SHORT:
        return ()
    total = sum(runs)+sum(length(p) for group in groups for p in group)
    if total>cap:
        return ()
    result = []
    at = a
    for index,(heading,run) in enumerate(zip(headings,runs)):
        end = shifted(at,heading,run)
        if index==len(groups):
            if dist(end,b)>EPS:
                return ()
            end = b
        result.append(Straight(at,end))
        at = end
        if index==len(groups):
            break
        for piece in groups[index]:
            if isinstance(piece,Straight):
                result.append(Straight(add(at,piece.a_mm),add(at,piece.b_mm)))
            else:
                result.append(Arc(add(at,piece.centre_mm),piece.radial0,piece.tangent0,
                                  piece.radius_mm,piece.sweep_rad))
        at = point(result[-1],1.)
    return tuple(result)


def _planar(a,b,u,v,radius,turn,cap,along,across):
    if turn<pi/2:
        return
    for relief in (2*SHORT,2.,6.,13.):
        forward = along-a.relief-b.relief-relief
        hinge = min(turn,pi-2*EPS)
        for lo,hi,gap in ((.04,hinge,0.),(hinge+EPS,pi-EPS,2*SHORT)):
            def residual(angle):
                return forward*sin(angle)+(2*radius-across)*cos(angle)-2*radius-2*gap*sin(angle/2)
            if residual(lo)*residual(hi)>=0.:
                continue
            angle = brentq(residual,lo,hi,xtol=1.e-13)
            middle = add(scale(u,cos(angle)),scale(v,sin(angle)))
            first,last = _slew(u,middle,radius,turn),_slew(middle,u,radius,turn)
            if not first or not last:
                continue
            used = add(point(first[-1],1.),point(last[-1],1.))
            travel = (across-dot(used,v))/sin(angle)
            for spread in (.5,.1,.9):
                lengths = a.relief+spread*relief,travel,b.relief+(1-spread)*relief
                if route:=_explode((first,last),(u,middle,u),lengths,a.point,b.point,cap):
                    yield route


def stock_slews(a,b,radius,turn,cap):
    """Join parallel headings by two planar or three spatial circular slews.

    The spatial bridge solves for genuine straight lengths after subtracting
    the arc displacement. Oblique mid-headings let a closely capped run
    rise over a part without spending stock on two whole lift doglegs.
    """
    u = a.axis
    if dist(u,scale(b.axis,-1.))>EPS:
        return
    delta = sub(b.point,a.point)
    along = dot(delta,u)
    crosswise = sub(delta,scale(u,along))
    width = hypot(*crosswise)
    if width<EPS:
        return
    v = scale(crosswise,1/width)
    w = cross(u,v)
    yield from _planar(a,b,u,v,radius,turn,cap,along,width)
    head = {}
    # The plan angles include headings beyond perpendicular: the wire can
    # spend some of its small forward reach on both arms of the crossing.
    for alpha,beta in product((70,90,104,115,126,140),(14,28,42,58,72,-14,-28,-42,-58,-72)):
        t,s = alpha*pi/180,beta*pi/180
        h = add(scale(u,cos(t)),scale(add(scale(v,cos(s)),scale(w,sin(s))),sin(t)))
        first = _slew(u,h,radius,turn)
        last = _slew(h,u,radius,turn)
        head[alpha,beta] = h,first,last
    found = []
    for (alpha,beta),(m1,first,_) in head.items():
        if not first:
            continue
        for alpha2 in (alpha,max(70,alpha-12),94):
            for lean in (14,28,42,58,72):
                sign = -1 if beta>0 else 1
                key = (alpha2,sign*lean)
                if key in head:
                    m2,_,last = head[key]
                else:
                    t,s = alpha2*pi/180,sign*lean*pi/180
                    m2 = add(scale(u,cos(t)),scale(add(scale(v,cos(s)),scale(w,sin(s))),sin(t)))
                    last = _slew(m2,u,radius,turn)
                det = dot(u,cross(m1,m2))
                if abs(det)<1.e-5 or not last or not (middle:=_slew(m1,m2,radius,turn)):
                    continue
                groups = first,middle,last
                d = sub(delta,add(add(point(first[-1],1.),point(middle[-1],1.)),point(last[-1],1.)))
                span = dot(d,cross(m1,m2))/det
                l1,l2 = dot(d,cross(m2,u))/det,dot(d,cross(u,m1))/det
                available = span-a.relief-b.relief
                if available<2*SHORT or min(l1,l2)<=SHORT:
                    continue
                length_mm = span+l1+l2+sum(length(p) for g in groups for p in g)
                if length_mm<=cap:
                    found.append((length_mm,groups,m1,m2,l1,l2,available))
    for _,groups,m1,m2,l1,l2,extra in sorted(found,key=lambda row:row[0]):
        for split in (.5,.1,.9):
            runs = a.relief+extra*split,l1,l2,b.relief+extra*(1.-split)
            if result := _explode(groups,(u,m1,m2,u),runs,a.point,b.point,cap):
                yield result
