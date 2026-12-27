"""Soft routing costs. They rank certified candidates and never permit geometry."""
from __future__ import annotations

from dataclasses import replace
from itertools import combinations, product
from math import atan2, cos, dist, fsum, hypot, inf, nextafter, pi, sin
from typing import NamedTuple

import numpy as np

# Shared measurements can only veto cleanup; acceptance still requires the router's own proof.
from .geometry import bounds, clip_arclength, curve_gap, length, sweep_gap, tangent
from .metrics import _chords, _crosses, _rays, _SAME
from .model import Arc, Box, ID, PlacedVolume, ResolvedMotion, Route, Straight, Tube
from ._route_clearance import (ZERO, Spatial, _error, add, box_far, cross, dot, motion_bounds, move,
                                pair_contact, scale, solid_contact, sub, unit)
from ._route_motion import _HARDWARE, _Wire


class _RouteView(NamedTuple):
    routes: dict[ID, Route]


class Projection:
    def __init__(self, route: Route):
        self.a, b, self.owners, self.way = _chords(_RouteView({route.conductor_id: route}))
        self.d = b-self.a
        self.lo = np.minimum(self.a,b)
        self.hi = np.maximum(self.a,b)
        self.reach = np.hypot(*self.d.T)
        self.pieces = tuple(p for span in route.spans for p in span.pieces)
        self.bends = sum(isinstance(p,Arc) for p in self.pieces)
        self.length = fsum(map(length,self.pieces))
        self.runs = tuple((p.a_mm,p.b_mm,tangent(p,0.)) for p in self.pieces
                          if isinstance(p,Straight) and dist(p.a_mm,p.b_mm) >= 8.)


def crossings(a: Projection, b: Projection) -> int:
    """The report's crossing definition for one pair; only compare overlapping chord boxes."""
    ax, bx = np.nonzero((a.lo[:,None,0] <= b.hi[None,:,0]) & (a.hi[:,None,0] >= b.lo[None,:,0]) &
                        (a.lo[:,None,1] <= b.hi[None,:,1]) & (a.hi[:,None,1] >= b.lo[None,:,1]))
    if not len(ax):
        return 0
    ab, cd, ca = a.d[ax], b.d[bx], b.a[bx]-a.a[ax]
    turn = ab[:,0]*cd[:,1]-ab[:,1]*cd[:,0]
    nz = turn != 0.
    ai, bi = ax[nz], bx[nz]
    ab, cd, ca, turn = ab[nz], cd[nz], ca[nz], turn[nz]
    t = (ca[:,0]*cd[:,1]-ca[:,1]*cd[:,0])/turn
    u = (ca[:,0]*ab[:,1]-ca[:,1]*ab[:,0])/turn
    hits = np.flatnonzero((0 <= t)&(t <= 1)&(0 <= u)&(u <= 1))
    # Match reporting order: centreline piece pairs, then chord pairs within those pieces.
    ordered = sorted(hits,key=lambda i:(a.owners[ai[i]],b.owners[bi[i]],ai[i],bi[i]))
    seen = []
    for i in ordered:
        p,q = ai[i],bi[i]
        xy = a.a[p]+t[i]*a.d[p]
        if (not any(dist(xy,x) < 2*_SAME for x in seen) and
            _crosses(_rays(a.owners,a.way,p,t[i],a.reach[p]),_rays(b.owners,b.way,q,u[i],b.reach[q]))):
            seen.append(xy)
    return len(seen)


def _shared(a: Projection, b: Projection) -> float:
    """Millimetres of neighboring parallel runs, on the same or a nearby height band."""
    total = 0.
    for p,q,u in a.runs:
        for r,s,v in b.runs:
            if abs(dot(u,v)) < .999999:
                continue
            rp = sub(r,p)
            if hypot(*cross(rp,u)) >= 12.:
                continue
            lo,hi = sorted((dot(rp,u),dot(sub(s,p),u)))
            total += max(0., min(dist(p,q),hi)-max(0.,lo))
    return total


class Quality(NamedTuple):
    mm: float
    bends: int
    crossings: int
    shared_mm: float

    def change(self, new: Quality) -> Quality:
        return Quality(*(a-b for a,b in zip(self,new)))

    def cost(self):
        # mm equivalent. Use the same cost across singles and jointly replaced wires.
        return self.mm+12*self.bends+10*self.crossings-.02*self.shared_mm


class HarnessQuality:
    """Update only the wire pairs touched by a trial; unchanged pairs cancel."""
    def __init__(self, routes):
        self.projections = {cid:Projection(route) for cid,route in sorted(routes.items())}
        self.pairs = {}
        self.saved = Quality(0.,0,0,0.)

    def _pair(self, a, x, b, y):
        return (crossings(x,y) if a < b else crossings(y,x)), _shared(x,y) if a < b else _shared(y,x)

    def measure(self, trial):
        projections = {cid:Projection(route) for cid,route in trial.items()}
        if not trial:
            raise ValueError('a quality trial changes at least one wire')
        old = tuple(self.projections[k] for k in trial)
        new = tuple(projections.values())
        old_q = new_q = 0
        old_s, new_s = [], []
        keys = sorted(set(self.projections) | projections.keys())
        for a,b in combinations(keys,2):
            if a not in trial and b not in trial:
                continue
            if (a,b) not in self.pairs:
                self.pairs[a,b] = self._pair(a,self.projections[a],b,self.projections[b])
            q,s = self.pairs[a,b]
            r,t = self._pair(a,projections.get(a,self.projections[a]),b,projections.get(b,self.projections[b]))
            old_q += q
            new_q += r
            old_s.append(s)
            new_s.append(t)
        return (Quality(fsum(p.length for p in old),sum(p.bends for p in old),old_q,fsum(old_s)),
                Quality(fsum(p.length for p in new),sum(p.bends for p in new),new_q,fsum(new_s)), projections)

    def improves(self, old, new):
        saved = self.saved.change(new.change(old))
        return min(saved[:3]) >= 0 and new.cost() < old.cost()-1.e-7

    def accept(self, old, new, projections):
        self.saved = self.saved.change(new.change(old))
        self.projections.update(projections)
        self.pairs = {pair: v for pair,v in self.pairs.items() if not projections.keys() & pair}


_ROOM = 3.


class _Gap(NamedTuple):
    kind: str
    a: _Wire
    b: _Wire | PlacedVolume
    motion: ResolvedMotion | None = None

    def wires(self):
        return (self.a.conductor,self.b.conductor) if isinstance(self.b,_Wire) else (self.a.conductor,)


def _moving(w):
    return w.shift_a != ZERO or w.shift_b != ZERO


def _fixed(w):
    return w._replace(shift_a=ZERO,shift_b=ZERO) if _moving(w) else w


def _swept(w):
    box = bounds(w.piece)
    return motion_bounds(box,w.shift_a,w.shift_b) if _moving(w) else box


def _tube(w,t=0.):
    p = move(w.piece,scale(w.shift_a,t),scale(w.shift_b,t)) if t and _moving(w) else w.piece
    return Tube(p,w.radius)


def _travel_box(box, motion):
    axis = unit(motion.axis)
    if motion.kind == 'translate':
        shift = scale(axis,motion.travel_mm)
        return motion_bounds(box,shift,shift)
    # Each coordinate of each box corner traces a sinusoid about the hinge.
    origin = motion.origin_mm
    corners = tuple(product(*zip(box.lo_mm,box.hi_mm)))
    end = motion.sweep_rad
    lo,hi = [inf]*3,[-inf]*3
    for p in corners:
        d = sub(p,origin)
        on_axis = scale(axis,dot(d,axis))
        c, u = add(origin,on_axis), sub(d,on_axis)
        v = cross(axis,u)
        for i in range(3):
            phase = atan2(v[i],u[i])
            values = [u[i],u[i]*cos(end)+v[i]*sin(end)]
            for turn in (phase,phase+pi):
                t = turn % (2*pi) if end >= 0. else -(-turn % (2*pi))
                if abs(end) >= abs(t):
                    values.append(u[i]*cos(t)+v[i]*sin(t))
            lo[i] = min(lo[i],c[i]+min(values))
            hi[i] = max(hi[i],c[i]+max(values))
    e = _error(origin,*corners)
    return Box(tuple(x-e for x in lo),tuple(x+e for x in hi))


class ClearanceGuard:
    """Keep the incumbent minima (capped at 3 mm) and per-zone tube exposure.

    An upper distance bound is a conservative floor for the next candidate.
    Unchanged pairs need no new proof; losing a limiting witness triggers a
    fresh measurement of the committed harness.
    """
    def __init__(self, router):
        self.router = router
        scene = router.scene
        self.tool = frozenset(key for s in scene.services.values() if s.kind == 'tool' for key in s.reserve_ids)
        self.heat = {v.key:(bounds(v),v) for v in scene.solids.values() if v.kind == 'hot_zone'}
        self.travel = Spatial()
        for m in scene.motions.values():
            if (m.travel_mm if m.kind == 'translate' else m.sweep_rad) is None:
                continue
            for key in m.moving_volume_keys:
                if (v := scene.solids.get(key)) is None:
                    continue
                # Translation of a box along a local cardinal axis fills another box exactly.
                if m.kind == 'translate' and isinstance(v.solid,Box):
                    direction = unit(m.axis)
                    cardinal = all(sum(abs(x)==1. for x in e) == sum(x!=0. for x in e) == 1 for e in v.frame.basis)
                    if cardinal and any(direction == e or direction == scale(e,-1.) for e in v.frame.basis):
                        step = scale(tuple(dot(direction,e) for e in v.frame.basis),m.travel_mm)
                        head = tuple(min(0.,d) for d in step)
                        tail = tuple(max(0.,d) for d in step)
                        lo,hi = add(v.solid.lo_mm,head),add(v.solid.hi_mm,tail)
                        # Leave non-exact endpoint arithmetic to the sweep kernel.
                        if all(fsum((x,-d,-a)) == 0. for x,d,a in (*zip(lo,head,v.solid.lo_mm),*zip(hi,tail,v.solid.hi_mm))):
                            swept_volume = replace(v,solid=Box(lo,hi))
                            self.travel.add(bounds(swept_volume),(swept_volume,None))
                            continue
                self.travel.add(_travel_box(bounds(v),m),(v,m))
        self.travel_boxes = {pair: box for box,pair in self.travel.entries}
        self.hardware = Spatial()
        for loop_id,loop in sorted(router.rules.loops.items()):
            members = tuple(k for k in loop.members.value if k in router.routes)
            if not members:
                continue
            w = next((w for k in members for w in router.routes[k].loop_witnesses if w.loop.id == loop_id),None)
            if w is None:
                continue
            shift = scale(w.axis,w.payout_mm)
            owners = {owner for k in members for owner in router._shifted_group(router.plans[k])}
            for v in scene.solids.values():
                if v.owner in owners and v.kind in _HARDWARE:
                    self.hardware.add(motion_bounds(bounds(v),shift,shift),(v,loop_id,shift))
        self.routes = dict(router.routes)
        self.group = {k:(r.loop_witnesses[0].loop.id if r.loop_witnesses else None) for k,r in self.routes.items()}
        self.raw = {k:tuple(self._raw(k,r)) for k,r in self.routes.items()}
        self.split = {k:tuple(router.entries(router.plans[k],r)) for k,r in self.routes.items()}
        self._cache = {}
        self._heat_cache = {}
        self.floor = {}
        self._measure()

    def _raw(self, cid, route):
        router = self.router
        plan = router.plans[cid]
        for i,span in enumerate(route.spans):
            active = router._splice_plans(plan,span,route.splice_ids[0]) if route.splice_ids else plan
            for j,p in enumerate(span.pieces):
                yield active, _Wire(cid,active.radius,p,None,*router._motion(plan,route,i,j))

    def _static(self, plan, w):
        router = self.router
        box = bounds(w.piece)
        p = _fixed(w)
        for other,v in router.obstacles.near(box,w.radius+_ROOM):
            if (v.kind == 'bundle_lane' or box_far(box,other,w.radius+_ROOM) or
                router._permits_solid(plan,w.piece,v,other,complete=True)):
                continue
            yield _Gap('tool' if v.key in self.tool else 'reserve' if v.kind == 'reserve' else 'body', p,v)
        for other,(v,m) in self.travel.near(box,w.radius+_ROOM):
            if not box_far(box,other,w.radius+_ROOM):
                yield _Gap('service',p,v,m)

    def _payout(self, plan, w):
        router = self.router
        if _moving(w):
            for v in router._swept_wire_obstacles(plan,w,_ROOM):
                yield _Gap('payout',w,v)
        box = bounds(w.piece)
        own_group = self.group[w.conductor]
        for other,(v,group,step) in self.hardware.near(_swept(w),w.radius+_ROOM):
            a,b = (w.shift_a,w.shift_b) if own_group == group else (ZERO,ZERO)
            if a == b == step:
                continue
            start,stop = sub(a,step),sub(b,step)
            swept = motion_bounds(box,start,stop)
            if box_far(swept,bounds(v),w.radius+_ROOM):
                continue
            terminal = plan.b
            if (own_group == group and router._terminal_contact(w.piece,terminal,v) and
                router._terminal_contact(move(w.piece,start,stop),terminal,v) and
                max(hypot(*cross(tangent(w.piece,0.),d)) for d in (start,stop)) < 1.e-8):
                continue
            yield _Gap('payout',w._replace(shift_a=start,shift_b=stop),v)

    def _pairs(self, split, touched):
        static, moving = Spatial(), Spatial()
        for lines in split.values():
            for w in lines:
                static.add(bounds(w.piece),w,w.radius)
                if _moving(w):
                    moving.add(_swept(w),w,w.radius)
        for cid in touched:
            for w in split[cid]:
                box, extent = bounds(w.piece), _swept(w)
                pad = w.radius+_ROOM
                for bb,v in static.near(box,pad):
                    k = v.conductor
                    if k == cid or k in touched and k < cid or box_far(box,bb,pad+v.radius):
                        continue
                    if not w.bundle or not v.bundle or w.bundle.isdisjoint(v.bundle):
                        yield _Gap('wire',_fixed(w),_fixed(v))
                for bb,v in moving.near(extent,pad):
                    k = v.conductor
                    if k == cid:
                        continue
                    if self.group[k] == self.group[cid]:
                        if (k not in touched or not _moving(w) or cid < k) and not box_far(extent,bb,pad+v.radius):
                            yield _Gap('payout',w,v)
                    elif not box_far(box,bb,pad+v.radius):
                        yield _Gap('payout',_fixed(w),v)
                if _moving(w):
                    for bb,v in static.near(extent,pad):
                        k = v.conductor
                        if k == cid or box_far(extent,bb,pad+v.radius):
                            continue
                        if k in touched and _moving(v):
                            continue  # The other changed strand measures us against itself.
                        if not _moving(v) or self.group[k] != self.group[cid]:
                            yield _Gap('payout',w,_fixed(v))

    def _events(self, raw, split, touched, *, changed=False):
        for cid in touched:
            prior = self.raw[cid]
            for plan,w in raw[cid]:
                if not changed or not any(old_plan == plan and old.piece == w.piece for old_plan,old in prior):
                    yield from self._static(plan,w)
                if not changed or not any(old_plan == plan and old == w for old_plan,old in prior):
                    yield from self._payout(plan,w)
        for event in self._pairs(split,touched):
            if not changed or not all(self._unchanged(w,self.split,self._can_pin(event)) for w in (event.a,event.b)):
                yield event

    def _can_pin(self,event):
        return event.kind == 'wire' or self.group[event.a.conductor] != self.group[event.b.conductor]

    @staticmethod
    def _unchanged(w,split,pinned):
        return any(old == w or pinned and not _moving(w) and _fixed(old) == w for old in split[w.conductor])

    def _distance(self,event):
        if event not in self._cache:
            a,b = event.a,event.b
            if event.motion is not None:
                gap = sweep_gap((b,),event.motion,(_tube(a),))
            else:
                gap = curve_gap(_tube(a),_tube(b) if isinstance(b,_Wire) else b)
            self._cache[event] = gap
        return self._cache[event]

    def _contact(self,event,floor):
        a,b = event.a,event.b
        if isinstance(b,_Wire):
            if not _moving(a) and not _moving(b):
                return pair_contact(a.piece,b.piece,a.radius+b.radius+floor)
            return self.router._sweep_pair(a,b,_swept(a),_swept(b),gap=floor)
        if not _moving(a):
            return solid_contact(a.piece,a.radius+floor,b)
        return self.router._sweep_constraint(a.piece,a.shift_a,a.shift_b,a.radius+floor,b)

    def _bound(self,event,cap):
        if event.motion is not None:
            return self._distance(event).hi
        a,b = event.a,event.b
        if not _moving(a) and (not isinstance(b,_Wire) or not _moving(b)):
            hit = self._contact(event,cap)
            if hit is None or hit.upper is None:
                return cap
            return nextafter(cap+hit.upper,inf) if isinstance(b,_Wire) else self._distance(event).hi

        def positioned(w,t):
            if not _moving(w):
                return w
            return _fixed(w)._replace(piece=move(w.piece,scale(w.shift_a,t),scale(w.shift_b,t)))

        # A sampled position can give an upper witness for the old minimum.
        # The replacement must prove this floor over the entire stroke.
        for t in (0.,1.,.5):
            event_at = _Gap(event.kind,positioned(a,t),positioned(b,t) if isinstance(b,_Wire) else b)
            if not self._far(event_at,cap):
                hit = self._contact(event_at,cap)
                if hit is not None and hit.upper is not None:
                    cap = min(cap,nextafter(cap+hit.upper,inf))
        return cap

    def _safe(self,event,floor):
        if event.motion is not None:
            return self._distance(event).lo >= floor
        if self._contact(event,floor) is None:
            return True
        a,b = event.a,event.b
        return not _moving(a) and (not isinstance(b,_Wire) or not _moving(b)) and self._distance(event).lo >= floor

    def _far(self,event,cap):
        a,b = event.a,event.b
        if isinstance(b,_Wire):
            return box_far(_swept(a),_swept(b),a.radius+b.radius+cap)
        box = self.travel_boxes.get((b,event.motion))
        if box is None:
            box = bounds(b)
        return box_far(_swept(a),box,a.radius+cap)

    def _measure(self,kinds=None):
        result = {} if kinds is None else {k:v for k,v in self.floor.items() if k not in kinds}
        for event in self._events(self.raw,self.split,self.routes):
            kind = event.kind
            if kinds is not None and kind not in kinds:
                continue
            cap = result.get(kind,(_ROOM,()))[0]
            if self._far(event,cap):
                continue
            upper = self._bound(event,cap)
            if upper < cap:
                result[kind] = upper,event
        self.floor = result

    def _exposure(self,w,key):
        p,r = w.piece,w.radius
        pair = p,r,key
        if pair not in self._heat_cache:
            box,v = self.heat[key]
            self._heat_cache[pair] = None if box_far(bounds(p),box,r) else clip_arclength(p,(v,),radius_mm=r)
        return self._heat_cache[pair]

    def veto(self,trial):
        for cid,route in trial.items():
            def stroke(r):
                return tuple((w.loop.id,w.payout_mm,w.axis) for w in r.loop_witnesses)
            if stroke(route) != stroke(self.routes[cid]):
                return 'payout'
        raw = {**self.raw, **{k:tuple(self._raw(k,r)) for k,r in trial.items()}}
        split = {**self.split, **{k:tuple(self.router.entries(self.router.plans[k],r)) for k,r in trial.items()}}
        for event in self._events(raw,split,trial,changed=True):
            floor = self.floor.get(event.kind,(_ROOM,()))[0]
            if not self._far(event,floor) and not self._safe(event,floor):
                return event.kind
        if not self.heat:
            return None
        old = {_fixed(w) for k in trial for _,w in self.raw[k]}
        new = {_fixed(w) for k in trial for _,w in raw[k]}
        for key in self.heat:
            gone = [b.lo for w in old-new if (b := self._exposure(w,key)) is not None and b.lo]
            added = [b.hi for w in new-old if (b := self._exposure(w,key)) is not None and b.hi]
            if added and (not gone or nextafter(fsum(added),inf) > nextafter(fsum(gone),-inf)):
                return 'hot_zone'
        return None

    def accept(self,trial):
        raw = {k:tuple(self._raw(k,r)) for k,r in trial.items()}
        split = {k:tuple(self.router.entries(self.router.plans[k],r)) for k,r in trial.items()}

        def still(w,event):
            cid = w.conductor
            if cid not in trial:
                return True
            if isinstance(event.b,_Wire):
                return self._unchanged(w,split,self._can_pin(event))
            for plan,old in self.raw[cid]:
                if old.piece != w.piece:
                    continue
                if any(plan == other and (new == old if event.kind == 'payout' else new.piece == old.piece)
                       for other,new in raw[cid]):
                    return True
            return False

        lost = {key for key,(_,e) in self.floor.items()
                if not still(e.a,e) or isinstance(e.b,_Wire) and not still(e.b,e)}
        self.routes.update(trial)
        self.raw.update(raw)
        self.split.update(split)
        if lost:
            self._measure(lost)
