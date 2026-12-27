"""Bind complete part launch constellations to the negotiated routing scene."""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from itertools import islice
from math import ceil, hypot, inf, prod, sqrt

from . import model as m
from .geometry import bounds, length, point
from .scene import add_splices
from ._route_clearance import box_far, dot, scale, shifted, sub
from ._route_motion import _Hit, _Wire
from ._route_part_fan import PartChoice, PartLaunch, _Candidate, _compatible, choices, transformed
from ._route_plan import _port, _reversed, _wire_size
from ._route_search import EPS, join


OWNERS = ('wg','lvd','nine','branch-block')


@dataclass(frozen=True, slots=True)
class _PlacedFan:
    owner: m.ID
    choice: PartChoice
    rows: tuple[_Candidate, ...]
    reach: float

    @property
    def members(self):
        return tuple(w.conductor_id for w in self.choice.launches)


def _side(plan,w: PartLaunch):
    return w.factory_side ^ plan.reverse


def _splice_halves(router,w,world):
    p = router.plans[w.conductor_id]
    i = _side(p,w)
    a,b = p.terminals if i==0 else p.terminals[::-1]
    rr,rb = _wire_size(world.inputs,w.factory_profile,p.id)
    tr,tb = _wire_size(world.inputs,w.extension_profile,p.id)
    sa,sb = world.terminals[w.near],world.terminals[w.far]
    return (replace(p,a=a,b=sa,profile=w.factory_profile,radius=rr,bend=rb,leads=(p.leads[i],None),reverse=False,direct=True),
            replace(p,a=sb,b=b,profile=w.extension_profile,radius=tr,bend=tb,leads=(None,None),reverse=False,direct=True))


def _plain_half(router,plan,w):
    side = _side(plan,w)
    terminal = plan.terminals[side]
    lead = plan.leads[side]
    rr,rb = _wire_size(router.scene.inputs,w.factory_profile,plan.id)
    if lead is not None:
        if not plan.direct or w.factory_profile!=plan.profile:
            return None
        other = plan.terminals[1-side]
        if (lead.available_mm.value-terminal.stock_mm-other.stock_mm-router._lead_allowance(plan,terminal,other)
            < sum(map(length,w.prefix))+router._straight_length_bound(plan,w.end,_port(other,router.surplus))):
            return None
    elif plan.direct:
        # At the passive end, a continuous remote factory wire and a
        # scheduled extension can both arrive. Reserve the larger section.
        rr,rb = max(rr,plan.radius),max(rb,plan.bend)
    return replace(plan,a=terminal,radius=rr,bend=rb,passages=(),loops=())


def _admit_member(router,w,base):
    p = router.plans.get(w.conductor_id)
    if p is None or base.placement.assignments.get(w.landing_id)!=w.assignment:
        return None
    side = _side(p,w)
    if p.loops and side!=0:
        return None
    old = router.obstacles
    ordinary = w.splice is None
    if ordinary:
        front = _plain_half(router,p,w)
        if front is None:
            return None
        world,vols = base,()
    else:
        s = w.splice
        if not p.can_splice or p.leads[side] is None or s.part_id not in p.spec.splice_part_ids.value:
            return None
        hardware = router._splice_hardware(s)
        if not router._splice_space(hardware,p.id):
            return None
        world = add_splices(base,{s.id:s})
        vols = tuple((bounds(v),v) for v in hardware)
        front,tail = _splice_halves(router,w,world)
    try:
        if world is not base:
            router._use_scene(world)
        wires = tuple((bounds(v),_Wire(p.id,front.radius,v)) for v in w.prefix)
        if not ordinary:
            wires += ((bounds(w.out),_Wire(p.id,tail.radius,w.out)),)
        for box,v in wires:
            if hit := router._wires_near(v,router.fixed,box) or router._wires_near(v,router.wires,box):
                router.record(hit._replace(others=(*hit.others,p.id)))
                return None
        if ordinary:
            if (not router._leaves_terminal(w.prefix[0],front.a)
                or any(isinstance(v,m.Arc) and v.radius_mm<front.bend for v in w.prefix)):
                return None
            for i,v in enumerate(w.prefix):
                if hit := router.hits_solid(front,v,complete=True,terminals=(front.a,) if i==0 else ()):
                    router.record(hit._replace(others=(*hit.others,p.id)))
                    return None
        elif (hit := (router._static(front,w.prefix) or router.hits_solid(tail,w.out,complete=True,terminals=(tail.a,))
                      or router._splice_gap(front,tail,w.prefix,(w.out,)))):
            router.record(hit._replace(others=(*hit.others,p.id)))
            return None
        return _Candidate(w,wires,vols)
    finally:
        if world is not base:
            router.scene,router.obstacles = base,old
            router._obstacle_cache.clear()


def _departure_trap(router,source,other):
    """Refuse a splice continuation when another start covers its entire exit disk."""
    w = source.launch
    if w.splice is None or w.conductor_id==other.launch.conductor_id:
        return None
    plan = router.plans[w.conductor_id]
    far = _port(plan.terminals[1-_side(plan,w)],router.surplus)
    tube,bend = _wire_size(router.scene.inputs,w.extension_profile,plan.id)
    end = dot(sub(w.end.point,far.point),far.axis)
    forwards = dot(scale(w.end.axis,-1.),far.axis)
    departure = bounds(m.Straight(far.point,shifted(far.point,far.axis,far.relief+bend)))
    for area,wire in other.wires:
        gap = tube+wire.radius+router.gap
        if box_far(departure,area,gap):
            continue
        steps = max(1,ceil(length(wire.piece)/2.))
        for k in range(steps+1):
            at = point(wire.piece,k/steps)
            delta = sub(at,far.point)
            along = dot(delta,far.axis)
            if not 0. <= along < far.relief+bend-EPS:
                continue
            run = max(0.,along-far.relief)
            # With curvature <= 1/R, a path cannot accumulate a heading
            # angle theta before its forward projection reaches R*sin(theta).
            # Until then integrating the transverse slope bounds its exit disk.
            normal = sqrt(bend*bend-run*run)
            if run>0. and end < along+EPS and forwards >= normal/bend-EPS:
                continue
            upper = hypot(*sub(delta,scale(far.axis,along)))+bend-normal
            if upper+EPS < gap:
                return _Hit(wire.conductor,'fixed launch covers the full curvature-bounded exit disk',at,upper-gap+EPS)
    return None


def _compatible_fans(router,a,b):
    for u in a.rows:
        for v in b.rows:
            first,last = u.launch,v.launch
            if (first.conductor_id==last.conductor_id and first.splice is None and last.splice is None):
                p = router.plans[first.conductor_id]
                lead = next((l for l in p.leads if l is not None),None)
                if lead is not None and lead.available_mm.value is not None:
                    stock = p.a.stock_mm+p.b.stock_mm+router._lead_allowance(p,p.a,p.b)
                    length_bound = (sum(map(length,(*first.prefix,*last.prefix)))
                                    +router._straight_length_bound(p,first.end,last.end))
                    if length_bound+stock>lead.available_mm.value:
                        return False
            if not _compatible(router,u,v) or _departure_trap(router,u,v) or _departure_trap(router,v,u):
                return False
    return True


def _joint_choices(router,proposals,*,limit=24):
    """Bounded best-first beam; dropping a part is worse than any extra crimp."""
    owners = tuple(sorted(proposals,key=lambda k:(len(proposals[k]),k)))
    beam = [((0,0,0.,0.),())]

    @lru_cache(maxsize=None)
    def pairing(a,i,b,j):
        return _compatible_fans(router,proposals[a][i],proposals[b][j])

    for owner in owners:
        options = []
        for (missing,crimps,reach,volume),picked in beam:
            options.append(((missing+1,crimps,reach,volume),picked))
            for j,g in enumerate(proposals[owner]):
                if all(pairing(k,i,owner,j) for k,i in picked):
                    box = g.choice.footprint
                    size = prod(b-a for a,b in zip(box.lo_mm,box.hi_mm))
                    options.append(((missing,crimps+g.choice.splice_count,reach+g.reach,volume+size),(*picked,(owner,j))))
        ranked = sorted(options)
        # Keep more than one coverage class so bounded connection trials can
        # still try the best one-part fallback after a complete pinning misses.
        by_count = {}
        for candidate in ranked:
            by_count.setdefault(candidate[0][0],[]).append(candidate)
        beam = [v for rows in by_count.values() for v in rows[:limit]]
    return tuple({k:proposals[k][j] for k,j in picked} for _,picked in sorted(beam))


class _PartFanPaths:
    def _fan_reach(self,choice):
        total = 0.
        for w in choice.launches:
            p = self.plans[w.conductor_id]
            other = _port(p.terminals[1-_side(p,w)],self.surplus)
            if p.loops and p.id in self.loop_shapes:
                entry = self.loop_shapes[p.id][0]
                other = other._replace(point=entry.a_mm)
            total += self._straight_length_bound(p,w.end,other)
        return total

    def _fan_variants(self,base):
        proposals = {}
        for owner in OWNERS:
            if owner not in base.frames or not any(t.ref.instance_id==owner for p in self.plans.values() for t in p.terminals):
                continue
            frame = base.frames[owner]
            by_start = {}
            room = []
            nearby = []
            for variant in choices(base.inputs,owner):
                if all(base.placement.assignments.get(w.landing_id)==w.assignment and w.conductor_id in self.plans
                       for w in variant.launches):
                    launches = tuple(w for w in variant.launches if w.conductor_id not in self.pinned)
                    if len(launches)<2:
                        continue
                    if len(launches)!=len(variant.launches):
                        members = {w.conductor_id for w in launches}
                        variant = replace(variant,launches=launches,
                                          swept=tuple(row for row in variant.swept if row[0] in members),
                                          access=tuple(row for row in variant.access if row[0] in members))
                    world = transformed(variant,frame)
                    nearby.append((world.splice_count,self._fan_reach(world),world))
            for _,reach,world in sorted(nearby,key=lambda v:v[:2]):
                rows = []
                for w in world.launches:
                    if w not in by_start:
                        by_start[w] = _admit_member(self,w,base)
                    row = by_start[w]
                    if row is None or any(not _compatible(self,row,q) or _departure_trap(self,row,q)
                                          or _departure_trap(self,q,row) for q in rows):
                        break
                    rows.append(row)
                else:
                    room.append(_PlacedFan(owner,world,tuple(rows),reach))
                    if len(room)==20:
                        break
            if room:
                proposals[owner] = tuple(room)
        return proposals

    def _fan_apply(self,groups,base):
        self.fan_active = dict(groups)
        self.fan_starts = {(w.conductor_id,_side(self.plans[w.conductor_id],w)):w for g in groups.values() for w in g.choice.launches}
        self.fan_wires = tuple(x for g in groups.values() for row in g.rows for x in row.wires)
        placements = {sid:self.splices[sid] for cid,route in self.routes.items() if cid in self.pinned
                      for sid in route.splice_ids}
        placements.update((w.splice.id,w.splice) for w in self.fan_starts.values() if w.splice is not None)
        world = add_splices(base,placements) if placements else base
        self._use_scene(world)
        self.splices = placements
        self.fixed = self._fixed_loops()

    def _fan_link(self,plan):
        return (plan.id,0) in self.fan_starts or (plan.id,1) in self.fan_starts

    def _fan_end(self,plan,i):
        if (w := self.fan_starts.get((plan.id,i))) is not None and w.splice is None:
            return w.end,w.prefix
        return _port(plan.terminals[i],self.surplus),()

    def _fan_splice_routes(self,plan,launch,stop,*,field_only=False):
        front,tail = _splice_halves(self,launch,self.scene)
        a,b = launch.end,self._fan_end(plan,1-_side(plan,launch))[0]

        def paths():
            if self.search_price is None:
                yield from islice(self.connections(tail,a,b,graph=False,work_end=stop),5)
            for pitch in (6.,4.,5.):
                if self.budget.order_work>=stop:
                    return
                if pieces := self._field_connection(tail,a,b,stop,inf,pitch=pitch):
                    yield pieces
            if not field_only and self.search_price is None and self.budget.order_work<stop:
                yield from self.connections(tail,a,b,work_end=stop,templates=False)

        for rest in paths():
            complete = join((launch.out,*rest))
            if q := self._test_splice(front,tail,launch.prefix,complete,_side(plan,launch)):
                yield q,launch.splice,self.scene

    def _fan_continuations(self,plan,stop,*,field_only=False):
        starts = (self.fan_starts.get((plan.id,0)),self.fan_starts.get((plan.id,1)))
        stocked = next((w for i,w in enumerate(starts) if w is not None and plan.leads[i] is not None),None)
        if stocked is not None and stocked.splice is not None:
            yield from self._fan_splice_routes(plan,stocked,stop,field_only=field_only)
            return
        if plan.direct:
            for route in self._candidates(plan,field_only=field_only):
                yield route,None,None
        if stocked is None and plan.can_splice and self.budget.order_work<stop:
            yield from self._splice_candidates(plan,field_only=field_only)
