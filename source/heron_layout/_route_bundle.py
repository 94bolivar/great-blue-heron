"""Joint service-loop choices and reservations for all members of a gland."""
from __future__ import annotations

from math import atan2, cos, dist, pi, sin

from .geometry import bounds
from .model import Box, Cylinder, Straight
from ._route_clearance import ZERO, Spatial, dot, line_inside, local, scale, shifted, sub, support, unit
from ._route_loops import BRIDGE, Lane, fit_loops, loop_pieces, loop_variants, solve_loops
from ._route_motion import _Hit, _Wire
from ._route_plan import _Refusal, _key, _need, _placed, _port
from ._route_rrt import _launches
from ._route_search import EPS, Port


class _BundledLoops:
    def _loop_space(self,plan,loop):
        """The gland station and reserve must share a depth axis."""
        w = next((p for p in plan.passages if p.owner == loop.gland_id and p.portal is not None),None)
        if w is None or len(plan.loops) != 1 or len(plan.passages) != 1:
            raise _Refusal('invalid_scene','a loop member needs exactly its own axial gland passage',plan.id,(loop.id,))
        key = _key(loop.gland_id,loop.reserve_id)
        reserve = _need(self.scene.solids.get(key),key,plan.id)
        if not isinstance(reserve.solid,Box) or dist(scale(self._withdrawal(plan,w),-1.),reserve.frame.basis[2]) > EPS:
            raise _Refusal('invalid_scene','the loop space is not a box along its gland axis',plan.id,(key,),w.centre)
        return w,reserve

    def _payout_lane_depth(self,plan,w,reserve):
        """A withdrawing bend cannot enter a straight-only sleeved jacket."""
        axis = reserve.frame.basis[2]
        origin = dot(reserve.frame.origin_mm,axis)
        first = dot(w.centre,axis)-origin+w.before
        limit,blocker = first,None
        for v in self.lanes[w.bundle] if w.bundle is not None else ():
            if not isinstance(v.solid,Cylinder):
                continue
            direction = unit(sub(v.solid.b_mm,v.solid.a_mm))
            u = tuple(dot(axis,e) for e in v.frame.basis)
            if (sum(abs(c) == 1. for c in direction) != 1 or abs(dot(direction,u)) != 1. or
                not line_inside(w.line(),v,plan.radius,section=True)):
                continue
            front = -support(v,scale(axis,-1.),True)-origin
            back = support(v,axis,True)-origin+plan.radius
            if front < first and back > limit:
                limit,blocker = back,v.key
        return limit,blocker

    def _fixed_loops(self,omit=()):
        fixed = Spatial()
        for box,wire in self.stubs.entries:
            fixed.add(box,wire,wire.radius)
        for box,wire in self.fan_wires:
            fixed.add(box,wire,wire.radius)
        for cid,pieces in self.fanouts.items():
            plan = self.plans[cid]
            for piece in pieces:
                lanes = tuple(self._lane_intervals(plan,plan.passages[0],piece)) if isinstance(piece,Straight) else ()
                for wire in self._piece_wires(plan,piece,lanes):
                    fixed.add(bounds(wire.piece),wire,wire.radius)
        for cid,pieces in sorted(self.loop_shapes.items()):
            if cid not in omit:
                self._reserve_loop_pieces(fixed,cid,pieces)
        return fixed

    def _reserve_loop_pieces(self,index,cid,pieces):
        radius = self.plans[cid].radius
        for p in pieces:
            index.add(bounds(p),_Wire(cid,radius,p),radius)

    def _place_loops(self,variant):
        """Reserve every band's coupled shape before any path can occupy it."""
        self.loop_shapes.clear()
        self.loop_choices.clear()
        self.fixed = self._fixed_loops()
        for loop in sorted(self.rules.loops.values(),key=lambda l:l.id):
            if loop.members.value and (failure := self._fit_loop(loop,variant)):
                return failure
        return None

    def _retry_loop(self,loop,variant,available,*,departure=False):
        """Replace a whole group's shape, preserving every other installed path."""
        members = self.rules.loops[loop.id].members.value
        installed = {cid:self.routes[cid] for cid in members if cid in self.routes}
        cost = max(1,len(installed))
        if cost > available or len(self.loop_choices[loop.id]) >= min(40,self.config.candidate_limit):
            return 0
        for cid in installed:
            del self.routes[cid]
        previous = self.fixed
        self.fixed = self._fixed_loops(members)
        self.reindex()
        if self._fit_loop(loop,variant+len(self.loop_choices[loop.id]),departure=departure) is None:
            return cost
        self.fixed = previous
        self.routes.update(installed)
        self.reindex()
        return 0

    def _loop_departure(self,plan,start,axis):
        """Screen an alternative folded leg for at least one real launch into the box."""
        start = Port(start,axis,0.)
        target = _port(plan.a,self.surplus)
        last = None
        def clear(piece):
            nonlocal last
            if hit := self._blocked(plan,piece):
                last = hit
                return False
            return True
        for port,prefix in _launches(start,(),target,plan.bend,self.turn,clear):
            if prefix and clear(Straight(port.point,shifted(port.point,port.axis,2*plan.radius))):
                return None
        return last or _Hit(plan.a.ref.instance_id,'no clear folded-leg departure in the tested launch fan',start.point)

    def _fit_loop(self,loop,variant,*,departure=False,catalogue_only=False):
        id = loop.id
        plans = tuple(self.plans[cid] for cid in loop.members.value)
        spaces = tuple(self._loop_space(plan,loop) for plan in plans)
        if failure := next(((p.id,h) for p,(w,_) in zip(plans,spaces) if (h := self._clamp(p,loop,w))),None):
            return failure
        reserve = spaces[0][1]
        frame = reserve.frame
        lo,hi = reserve.solid.lo_mm,reserve.solid.hi_mm
        payout = _need(loop.min_recoverable_mm.value,id,plans[0].id)
        extra = _need(loop.min_extra_mm.value,id,plans[0].id)
        lanes = []
        for p,(w,_) in zip(plans,spaces):
            u,v,_ = local(frame,w.centre)
            clamp = local(frame,self._wall_face(w.owner)[0])[2]+(self._clamp_station(p,w) or 0.)
            tangent_depth,lane_key = self._payout_lane_depth(p,w,reserve)
            required = tangent_depth+payout/2+p.bend+p.radius
            if lane_key is not None and required > hi[2]+EPS:
                return p.id,_Hit(lane_key,f'{reserve.key} needs depth {required:.9g} mm for payout past the jacket; '
                                 f'box ends at {hi[2]:g} mm',w.centre,hi[2]-required+EPS)
            lanes.append(Lane(u,v,p.radius,p.bend,max(tangent_depth+payout/2,clamp)))
        lanes = tuple(lanes)
        witness = plans[0].id,_Hit(reserve.key,f'no joint loop shape found with {extra:g} mm extra length '
                                  f'and {payout:g} mm payout for all members',spaces[0][0].centre)
        clear = {}

        def permits(i,turn):
            nonlocal witness
            if (i,turn) not in clear:
                plan,w = plans[i],spaces[i][0]
                pieces = tuple(_placed(p,frame) for p in loop_pieces(lanes[i],turn,lo[2]))
                shift = scale(self._withdrawal(plan,w),payout/2)
                rigid = (shift,shift)
                offsets = ((ZERO,shift),rigid,rigid,rigid,(shift,scale(shift,2.)))
                for j,(piece,(a,b)) in enumerate(zip(pieces,offsets)):
                    # The modeled outer leg crosses the real gland, even
                    # though only its reserved portion is indexed here.
                    swept = Straight(piece.a_mm,w.centre) if j == len(pieces)-1 else piece
                    wire = _Wire(plan.id,plan.radius,piece)
                    if hit := (self.hits_solid(plan,piece,terminals=()) or self._wires_near(wire,self.fixed) or
                               self._wires_near(wire,self.wires) or self._sweep_wire(plan,wire._replace(piece=swept,shift_a=a,shift_b=b))):
                        witness = plan.id,hit._replace(detail=f'{reserve.key} footprint: {hit.detail}')
                        clear[i,turn] = ()
                        break
                else:
                    hit = self._loop_departure(plan,pieces[0].a_mm,self._withdrawal(plan,w)) if departure else None
                    if hit:
                        witness = plan.id,hit._replace(detail=f'{reserve.key} folded-leg exit: {hit.detail}')
                    clear[i,turn] = () if hit else pieces
            return bool(clear[i,turn])

        def install(turns):
            self.loop_choices.setdefault(id,[]).append(turns)
            for i,(plan,t) in enumerate(zip(plans,turns)):
                self.loop_shapes[plan.id] = clear[i,t]
                self._reserve_loop_pieces(self.fixed,plan.id,clear[i,t])

        excluded = self.loop_choices.get(id,())
        headings = self._headings(plans,lanes,reserve,variant)
        def select_cached():
            geometry = tuple(Lane(*(round(x,8) for x in lane)) for lane in lanes)
            library = loop_variants(geometry,lo,hi,extra,payout,self.gap)
            def closeness(turns):
                heading = headings[0]
                return sum(abs((t.azimuth-heading+pi)%(2*pi)-pi) for t in turns)
            for turns in sorted(library,key=closeness):
                if turns not in excluded and all(permits(i,t) for i,t in enumerate(turns)):
                    install(turns)
                    return True
            return False

        prefer_cached = bool(catalogue_only or excluded or variant)
        if prefer_cached and select_cached():
            return None
        if catalogue_only:
            return witness
        for bridges in ((BRIDGE,),(BRIDGE,BRIDGE+1.5,BRIDGE+3.5,BRIDGE+6.)):
            for heading in headings:
                turns = solve_loops(lanes,lo,hi,extra,payout,self.gap,heading) if len(bridges) == 1 else None
                if turns is None or turns in excluded or not all(permits(i,t) for i,t in enumerate(turns)):
                    turns = fit_loops(lanes,lo,hi,extra,payout,self.gap,heading,permits=permits,spend=self.budget.spend,
                                      bridges=bridges,asymmetric=len(bridges)>1,phase=variant,excluded=excluded)
                if turns is not None:
                    install(turns)
                    return None
                if self.budget.exhausted:
                    return witness
        return None if not prefer_cached and select_cached() else witness

    @staticmethod
    def _headings(plans,lanes,reserve,variant):
        """Search first on the side facing the internal ends, then rotate priorities."""
        u,v = (sum(getattr(lane,k) for lane in lanes)/len(lanes) for k in ('u','v'))
        ends = [local(reserve.frame,p.a.point_mm) for p in plans]
        wanted = atan2(sum(p[1] for p in ends)/len(ends)-v,sum(p[0] for p in ends)/len(ends)-u)
        lo,hi = reserve.solid.lo_mm,reserve.solid.hi_mm
        width = max(2*lane.bend+lane.radius for lane in lanes)
        ranked = []
        for k in range(8):
            angle = k*pi/4
            direction = cos(angle),sin(angle)
            room = min(((hi[i] if d > 0. else lo[i])-c)/d for i,(d,c) in enumerate(zip(direction,(u,v))) if abs(d)>EPS)
            turn = abs((angle-wanted+pi)%(2*pi)-pi)
            ranked.append((room < width,round(turn,9),k,angle))
        # A coarse heading can have less room than an admissible nearby turn.
        found = tuple(angle for lacking,_,_,angle in sorted(ranked) if not lacking) or (wanted,)
        start = variant%len(found)
        return found[start:]+found[:start]
