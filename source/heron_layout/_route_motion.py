"""Continuous withdrawal of a routed loop and its connector-side fan-out."""
from __future__ import annotations

from dataclasses import replace
from math import dist, hypot, pi
from typing import NamedTuple

from .geometry import bounds, length, tangent
from .model import Box, Frame, Piece, Straight, Vec3
from ._route_clearance import (AXES, ZERO, Contact, Spatial, add, box_far, cross, dot,
                               motion_bounds, move, pair_contact, scale, solid_contact, sub, support, swept_box)
from ._route_search import EPS


_HARDWARE = frozenset({'board', 'body', 'flange', 'mount_seat', 'lug', 'fastener'})


def _axial_stroke(piece, a, b):
    """Exact swept centreline of a straight sliding along itself."""
    if not isinstance(piece,Straight):
        return None
    direction = sub(piece.b_mm,piece.a_mm)
    axes = tuple(i for i in range(3) if direction[i] or a[i] or b[i])
    if len(axes)!=1:
        return None
    k, = axes
    x,y = piece.a_mm[k],piece.b_mm[k]
    stations = x,y,x+a[k],y+b[k]
    return Straight(tuple(min(stations) if i==k else q for i,q in enumerate(piece.a_mm)),
                    tuple(max(stations) if i==k else q for i,q in enumerate(piece.a_mm)))


class _Wire(NamedTuple):
    conductor: str
    radius: float
    piece: Piece
    bundle: frozenset[str] | None = None
    shift_a: Vec3 = ZERO
    shift_b: Vec3 = ZERO


class _Hit(NamedTuple):
    blocker: str
    detail: str
    where: Vec3
    upper: float | None = None
    others: tuple[str, ...] = ()

    def text(self):
        return self.detail + (f'; clearance upper bound {self.upper:.9g} mm relative to requirement'
                              if self.upper is not None else '; clearance not certified')


class _MovingLinks:
    def _motion(self, plan, route, i, j):
        da = db = ZERO
        for w in route.loop_witnesses:
            if w.loop.span_index != i:
                continue
            s = -1 if plan.reverse else 1
            first = w.translating_piece_indices[0]
            last = w.translating_piece_indices[-1]
            move_out = scale(w.axis, w.payout_mm)
            shrink = scale(move_out, .5)
            if first <= j <= last:
                da = db = shrink
            elif j == w.payout_straight_index:
                da, db = (shrink, move_out) if s == 1 else (move_out, shrink)
            elif (j-w.payout_straight_index)*s > 0:
                da = db = move_out
            elif j == first-1:
                db = shrink
            elif j == last+1:
                da = shrink
        return da, db

    def _shifted_group(self, plan):
        end = plan.b.ref.instance_id
        return self.assemblies.get(end, (end,))

    def _sweep_wire(self, plan, wire):
        for v in self._swept_wire_obstacles(plan,wire):
            if hit := self._sweep_constraint(wire.piece,wire.shift_a,wire.shift_b,wire.radius,v):
                return _Hit(v.key,'modeled withdrawal swept wire',*hit)
        return None

    def _swept_wire_obstacles(self, plan, wire, margin=0.):
        a, b = wire.shift_a, wire.shift_b
        if a == ZERO and b == ZERO:
            return None
        p = wire.piece
        end = move(p, a, b)
        box = swept_box(p, end)
        ignore = self._shifted_group(plan)
        for other, v in self.obstacles.near(box, wire.radius+margin):
            if (box_far(box,other,wire.radius+margin) or v.key in self.permissions[plan.id] or
                self._own_fanout(plan,v) or self._own_relief(plan,v) or v.owner in ignore and v.kind in _HARDWARE):
                continue
            if (v.kind == 'reserve' and self._nut_straight(plan,p,v.key,complete=True) and
                self._nut_straight(plan,end,v.key,complete=True) and
                dot(sub(p.b_mm,p.a_mm),sub(end.b_mm,end.a_mm)) > 0.):
                # Each interpolated endpoint stays on its side of the same lane station.
                continue
            if isinstance(p, Straight) and self._owned_passage(plan, p, v, other) and self._owned_passage(plan, end, v, other):
                if hypot(*cross(sub(p.b_mm, p.a_mm), a)) < EPS and hypot(*cross(sub(p.b_mm, p.a_mm), b)) < EPS:
                    continue
            if (v.kind == 'bundle_lane' and self._lane(plan, p, v) and self._lane(plan, end, v)
                and isinstance(p, Straight) and hypot(*cross(sub(p.b_mm, p.a_mm), a)) < EPS
                and hypot(*cross(sub(p.b_mm, p.a_mm), b)) < EPS):
                continue
            yield v

    def _sweep_self(self, plan, route, span_idx, span):
        pieces = span.pieces
        vectors = [self._motion(plan,route,span_idx,j) for j in range(len(pieces))]
        if not any(a != ZERO or b != ZERO for a,b in vectors):
            return None
        original = [length(p) for p in pieces]
        final = [length(move(p,a,b)) for p,(a,b) in zip(pieces,vectors)]
        cutoff = 12*pi*plan.radius
        required = 2*plan.radius+self.gap
        sweeps = [motion_bounds(bounds(p),a,b) for p,(a,b) in zip(pieces,vectors)]
        for i,p in enumerate(pieces):
            da,db = vectors[i]
            s0 = s1 = 0.
            for j in range(i+1,len(pieces)):
                s0 += original[j-1]
                s1 += final[j-1]
                q = pieces[j]
                dc,dd = vectors[j]
                if (max(s0+original[j],s1+final[j]) < cutoff or
                    da == db == dc == dd and s0 == s1 or
                    box_far(sweeps[i],sweeps[j],required)):
                    continue
                # The test below uses the largest possible station separation in
                # each time bin. It never exempts a currently nonlocal pair.
                pending = [(0.,1.)]
                speed = max(dist(a,b) for a in (da,db) for b in (dc,dd))
                while pending:
                    lo,hi = pending.pop()
                    t = (lo+hi)/2
                    p1 = move(p,scale(da,t),scale(db,t))
                    q1 = move(q,scale(dc,t),scale(dd,t))
                    sep = s0+(s1-s0)*t
                    station_error = ((abs(s1-s0)+abs(final[i]-original[i])+abs(final[j]-original[j]))
                                     *(hi-lo)/2)
                    possible = pair_contact(p1,q1,required+speed*(hi-lo)/2,
                                            station_delta=sep, nonlocal_mm=cutoff-station_error)
                    if possible is None:
                        continue
                    at_mid = pair_contact(p1,q1,required,station_delta=sep,nonlocal_mm=cutoff)
                    if at_mid is not None and at_mid.upper is not None:
                        return _Hit(plan.id, 'nonlocal wire clearance during payout', *at_mid)
                    if (hi-lo)*speed/2+station_error < .000001:
                        return _Hit(plan.id, 'nonlocal wire clearance during payout', possible.position)
                    pending.extend(((t,hi),(lo,t)))
        return None

    def _sweep_pair(self, a, b, box_a, box_b, *, gap=None, probes=None):
        p, q = a.piece, b.piece
        pa, pb = a.shift_a, a.shift_b
        qa, qb = b.shift_a, b.shift_b
        # A nominal arclength interval cannot grant a clearance exemption in motion.
        required = a.radius+b.radius+(self.gap if gap is None else gap)
        if box_far(box_a,box_b,required):
            return None
        if pa == pb == qa == qb:
            if h := pair_contact(p,q,required):
                return _Hit(b.conductor, 'modeled withdrawal swept wire gap', *h)
            return None
        if qa == qb == ZERO and (sweep := _axial_stroke(p,pa,pb)) is not None:
            h = pair_contact(sweep,q,required)
            return _Hit(b.conductor,'modeled withdrawal swept wire gap',*h) if h else None
        if pa == pb == ZERO and (sweep := _axial_stroke(q,qa,qb)) is not None:
            h = pair_contact(p,sweep,required)
            return _Hit(b.conductor,'modeled withdrawal swept wire gap',*h) if h else None
        # In a rigid piece's translating frame, an axial leg has an exact
        # swept centreline. Use it to prove separation before time subdivision;
        # suspected contacts still need a witness at a real world stroke station.
        if qa==qb and (sweep:=_axial_stroke(p,sub(pa,qa),sub(pb,qa))) is not None:
            if pair_contact(sweep,q,required) is None:
                return None
        if pa==pb and (sweep:=_axial_stroke(q,sub(qa,pa),sub(qb,pa))) is not None:
            if pair_contact(p,sweep,required) is None:
                return None
        speed = max(dist(i, j) for i in (pa, pb) for j in (qa, qb))
        pending = [(0., 1.)]
        while pending:
            t0, t1 = pending.pop()
            t = (t0+t1)/2
            p1, q1 = move(p, scale(pa,t), scale(pb,t)), move(q, scale(qa,t), scale(qb,t))
            if h := pair_contact(p1, q1, required+(t1-t0)*speed/2):
                at_mid = pair_contact(p1, q1, required)
                if (at_mid and at_mid.upper is not None) or (t1-t0)*speed < .000001:
                    return _Hit(b.conductor, 'modeled withdrawal swept wire gap', *(at_mid or Contact(h.position, None)))
                if probes is not None:
                    probes -= 1
                    if probes<=0:
                        return _Hit(b.conductor,'modeled withdrawal swept wire gap',h.position)
                pending.extend(((t, t1), (t0, t)))
        return None

    def _sweep_constraint(self, p, a, b, radius, v):
        if a == b == ZERO:
            return solid_contact(p, radius, v)
        pending = [(0.,1.)]
        speed = max(hypot(*a), hypot(*b))
        while pending:
            lo, hi = pending.pop()
            t = (lo+hi)/2
            q = move(p, scale(a,t), scale(b,t))
            possible = solid_contact(q, radius+(hi-lo)*speed/2, v)
            if possible is None:
                continue
            exact = solid_contact(q, radius, v)
            if exact is not None and exact.upper is not None:
                return exact
            if (hi-lo)*speed < .000001:
                return Contact(possible.position, None)
            pending.extend(((t, hi), (lo, t)))
        return None

    def _hardware(self, group, axis, payout, wires, *, wires_only=False):
        owners = set().union(*(self._shifted_group(self.plans[cid]) for cid, _ in group))
        member_ids = {cid for cid, _ in group}
        step = scale(axis, payout)
        patches = {frozenset((p.a_key,p.b_key)):p for p in self.scene.contact_patches}
        relative = Spatial()
        for wire in wires:
            fa, fb = (wire.shift_a,wire.shift_b) if wire.conductor in member_ids else (ZERO,ZERO)
            da, db = sub(fa,step),sub(fb,step)
            if da == db == ZERO:
                continue  # Rigid fan-out preserves nominal clearances.
            relative.add(motion_bounds(bounds(wire.piece),da,db),(wire,da,db),wire.radius)
        for v in self.scene.solids.values():
            if v.owner not in owners or v.kind not in _HARDWARE:
                continue
            nominal = bounds(v)
            if not wires_only and (hit := self._hardware_obstacle(v, nominal, step, owners, patches)):
                return hit
            for box,(wire,da,db) in relative.near(nominal,0.):
                if box_far(box,nominal,wire.radius):
                    continue
                if wire.conductor in member_ids:
                    p = wire.piece
                    terminal = self.plans[wire.conductor].b
                    if (isinstance(p,Straight) and self._terminal_contact(p,terminal,v)
                        and self._terminal_contact(move(p,da,db),terminal,v)
                        and hypot(*cross(tangent(p,0.), da)) < EPS and hypot(*cross(tangent(p,0.), db)) < EPS):
                        continue
                if h := self._sweep_constraint(wire.piece, da, db, wire.radius, v):
                    return _Hit(wire.conductor, f'withdrawing {v.key} against wire tube', *h)
        return None

    def _withdraws_from_own_seat(self,body,seat,step,patch):
        if patch is None or body.kind != 'body':
            return False
        schedule = self.scene.inputs.schedule
        child = schedule.instances.get(body.owner)
        pose = self.scene.placement.poses.get(body.owner)
        if child is None or not child.role.startswith('dt') or pose is None:
            return False
        owner,_,mount_id = pose.mount_id.partition(':')
        if owner != seat.owner:
            return False
        part = self.scene.inputs.parts[schedule.instances[owner].part_id.value]
        mount = next((d for d in part.mounts if d.id == mount_id),None)
        if mount is None or seat.key != f'{owner}:{mount.seat_id}':
            return False
        # K18(e) applies only on the declared seat's plane, never to an
        # inflated flank, a slide parallel to the face or a later collision.
        return any(dot(n,step)>EPS and support(seat,n,False)+support(body,scale(n,-1.),False)<=0.
                   for n in (patch.normal,scale(patch.normal,-1.)))

    def _hardware_obstacle(self, v, nominal, step, owners, patches):
        shifted_v = replace(v, frame=Frame(add(v.frame.origin_mm,step), v.frame.basis))
        moved = bounds(shifted_v)
        swept = Box(tuple(min(a,b) for a,b in zip(nominal.lo_mm,moved.lo_mm)),
                    tuple(max(a,b) for a,b in zip(nominal.hi_mm,moved.hi_mm)))
        for other, obj in self.obstacles.near(swept, 0.):
            if (obj.owner in owners and obj.kind in _HARDWARE or v.owner in self.zones.solids.get(obj.key, ()) or
                obj.kind == 'bundle_lane' or box_far(swept, other, 0.)):
                continue
            patch = patches.get(frozenset((v.key,obj.key)))
            if obj.kind == 'mount_seat':
                if self._withdraws_from_own_seat(v,obj,step,patch):
                    continue
            elif patch is not None and any(
                    support(v,n,True)+support(obj,scale(n,-1.),True) <= 0. and dot(n,step) <= 0.
                    for n in (*AXES,*(scale(a,-1.) for a in AXES))):
                continue
            if (isinstance(v.solid,Box) and isinstance(obj.solid,Box) and
                sum(x != 0. for x in step) == 1 and
                all(sum(abs(x)==1. for x in col) == sum(x != 0. for x in col) == 1
                    for col in (*v.frame.basis,*obj.frame.basis))):
                depth = min(min(support(v,n,True)+max(0.,dot(n,step))+support(obj,scale(n,-1.),True),
                                support(v,scale(n,-1.),True)+max(0.,-dot(n,step))+support(obj,n,True))
                            for n in AXES)
                if depth > EPS:
                    return _Hit(obj.key,f'withdrawing {v.key} sweeps into {obj.kind}',v.frame.origin_mm,-depth+EPS)
            return _Hit(obj.key, f'withdrawing {v.key} has no certified swept-body separation', v.frame.origin_mm)
        return None

