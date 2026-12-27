"""Support-plane certificates for the router's static and swept hardware."""
from __future__ import annotations

from dataclasses import replace
from itertools import product
from math import cos, hypot, sin

from .geometry import bounds, transform
from .model import Box, Cylinder, Frame
from ._route_clearance import ZERO, add, box_far, cross, dot, scale, shifted, sub, support, unit
from ._route_search import EPS


_BODY = frozenset({'body', 'flange', 'board', 'mount_seat'})


def _separated(a,b,*,inflated=True,clearance=0.,step=ZERO):
    """Prove one separating plane, including the full translation of a."""
    def gap(n):
        if hypot(*n)<=EPS:
            return False
        n = unit(n)
        back = scale(n,-1.)
        advance = dot(step,n)
        limit = clearance+EPS
        return (-support(b,back,inflated)-support(a,n,inflated)-max(0.,advance)>limit
                or -support(a,back,inflated)-support(b,n,inflated)-max(0.,-advance)>limit)
    if any(map(gap,(*a.frame.basis,*b.frame.basis))):
        return True
    if any(gap(cross(x,y)) for x,y in product(a.frame.basis,b.frame.basis)):
        return True
    def centre(v):
        if isinstance(v.solid,Cylinder):
            return transform(v.frame,scale(add(v.solid.a_mm,v.solid.b_mm),.5))
        return v.frame.origin_mm
    towards = sub(centre(b),shifted(centre(a),step,.5))
    if gap(towards):
        return True
    for obj in (a,b):
        s = obj.solid
        if isinstance(s,Cylinder):
            axis = unit(sub(transform(obj.frame,s.b_mm),transform(obj.frame,s.a_mm)))
            if gap(shifted(towards,axis,-dot(towards,axis))):
                return True
    # A diagonal between disjoint projections often proves the full D-6a
    # distance, not just the maximum of its three coordinate components.
    aa,bb = bounds(a),bounds(b)
    da = tuple(lo+min(0.,d) for lo,d in zip(aa.lo_mm,step))
    db = tuple(hi+max(0.,d) for hi,d in zip(aa.hi_mm,step))
    return gap(tuple(max(0.,x-hi)-max(0.,lo-y) for x,y,lo,hi in zip(bb.lo_mm,bb.hi_mm,da,db)))


def _hardware_clear(a,box_a,b,box_b,gaps):
    if a.kind=='body' and b.kind=='body':
        nominal,inflated = gaps
        return ((box_far(box_a,box_b,nominal) or _separated(a,b,inflated=False,clearance=nominal)) and
                (box_far(box_a,box_b,inflated) or _separated(a,b,clearance=inflated)))
    return box_far(box_a,box_b,0.) or _separated(a,b)


def _translated(box,step):
    return Box(tuple(x+min(0.,d) for x,d in zip(box.lo_mm,step)),
               tuple(x+max(0.,d) for x,d in zip(box.hi_mm,step)))


def _hinge(v,motion,s):
    axis = motion.axis
    c,k = cos(s),sin(s)
    def rotate(u):
        return add(add(scale(u,c),scale(cross(axis,u),k)),scale(axis,dot(axis,u)*(1.-c)))
    frame = v.frame
    return replace(v,frame=Frame(add(motion.origin_mm,rotate(sub(frame.origin_mm,motion.origin_mm))),
                                 tuple(map(rotate,frame.basis))))


def _service_sweeps(scene):
    for name,motion in sorted(scene.motions.items()):
        for key in motion.moving_volume_keys:
            obj = scene.solids[key]
            if motion.kind=='translate':
                if motion.travel_mm is None:
                    continue
                step = scale(motion.axis,motion.travel_mm)
                yield name,obj,_translated(bounds(obj),step),step,None,0.
            elif motion.sweep_rad is not None:
                box = bounds(obj)
                # An inflated AABB contains the solid. Its corner radii bound
                # the speed of every constituent point under the hinge.
                radius = max(hypot(*cross(motion.axis,sub(w,motion.origin_mm)))
                             for w in product(*zip(box.lo_mm,box.hi_mm)))
                mid = bounds(_hinge(obj,motion,motion.sweep_rad*.5))
                pad = radius*abs(motion.sweep_rad)*.5
                envelope = Box(tuple(x-pad for x in mid.lo_mm),tuple(x+pad for x in mid.hi_mm))
                yield name,obj,envelope,ZERO,motion,radius


def _sweep_clear(v,box,entry):
    _,moving,envelope,step,motion,radius = entry
    if box_far(box,envelope,0.):
        return True
    if motion is None:
        return _separated(moving,v,step=step)
    ends = sorted((0.,motion.sweep_rad))
    pending = [(*ends,0)]
    while pending:
        lo,hi,depth = pending.pop()
        m = (lo+hi)*.5
        sample = _hinge(moving,motion,m)
        spread = radius*(hi-lo)*.5
        if _separated(sample,v,clearance=spread):
            continue
        if depth>=16 or not _separated(sample,v):
            return False
        pending.extend(((lo,m,depth+1),(m,hi,depth+1)))
    return True