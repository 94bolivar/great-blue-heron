"""Place one scheduled inline splice only after the continuous lead search failed."""
from __future__ import annotations

from dataclasses import replace
from itertools import product
from math import acos, ceil, cos, floor, hypot, pi, sin, tan

from .geometry import bounds, compose, length, transform
from .model import Box, Cylinder, Frame, Route, Span, SplicePlacement, Straight, TerminalRef
from .scene import add_splices
from ._route_clearance import AXES, ZERO, Spatial, add, box_far, cross, dot, local, scale, shifted, solid_contact, sub, support, unit
from ._route_field import _DIRECTIONS, _lattice_pitch, _origins
from ._route_hardware import _BODY, _separated, _service_sweeps, _sweep_clear
from ._route_motion import _Hit, _Wire
from ._route_plan import _axis, _need, _port, _profiled, _reversed, _wire_size
from ._route_search import EPS, Port, fillet, join
from ._route_splice_field import SpliceJump, splice_links


_SIDES = (*AXES, *(scale(x,-1.) for x in AXES))


def _prefixes(left,right,relief,max_run,bend,turn):
    """Straight and tangent launches within the factory-side stock budget."""
    minimum = left.relief+relief
    slack = max_run-minimum
    for extra in dict.fromkeys((1.e-6,4.,12.,24.,slack/2,slack-1.e-6)):
        d = minimum+extra
        if minimum <= d <= max_run:
            exit_ = shifted(left.point,left.axis,d)
            yield (Straight(left.point,exit_),), exit_, left.axis
    if slack<=4*EPS:
        return
    axis = left.axis
    target = sub(right.point,left.point)
    across_target = sub(target,scale(axis,dot(axis,target)))
    if hypot(*across_target)<EPS:
        across_target = cross(axis,min(AXES,key=lambda u:abs(dot(axis,u))))
    lateral = unit(across_target)
    normal = cross(axis,lateral)
    vertical = sub(AXES[2],scale(axis,axis[2]))
    if hypot(*vertical)>EPS:
        up = unit(vertical)
    else:
        up = lateral
    rise = cross(axis,up)
    directions = []
    for d in (up,lateral,scale(up,-1.),
              *(add(scale(up,cos(i*pi/12)),scale(rise,sin(i*pi/12))) for i in (1,-1,2,-2,3,-3,4,-4)),
              *(add(scale(lateral,cos(i*pi/4)),scale(normal,sin(i*pi/4))) for i in (1,-1,2,-2,3,-3,4))):
        if not any(dot(d,u)>1.-EPS for u in directions):
            directions.append(d)

    def at(angle,u,along,across):
        heading = u if angle==pi/2 else add(scale(axis,cos(angle)),scale(u,sin(angle)))
        takeup = bend*tan(angle/2)
        elbow = shifted(left.point,axis,left.relief+takeup+along)
        exit_ = shifted(elbow,heading,relief+takeup+across)
        prefix = fillet((left.point,elbow,exit_),left,Port(exit_,scale(heading,-1.),relief),bend,turn)
        if prefix and sum(map(length,prefix))<=max_run:
            return prefix,exit_,heading
        return None

    # On a short pigtail even a 30° turn can consume more than all the slack.
    # Allocate it to bend angle first; the shallow upturn can clear a low body.
    cap = min(turn,slack/bend)
    for fraction,u in product((.99,.78,.50,.25),directions):
        angle = fraction*cap
        spill = slack-bend*angle
        if angle<=EPS:
            continue
        for along,across in ((1.e-5,spill-2.e-5),(spill/2-1.e-5,1.e-5)):
            if min(along,across)>0. and (p:=at(angle,u,along,across)):
                yield p
    for along,across,angle,u in product((.001,5.,12.,24.),(.001,8.,22.,44.),(pi/2,pi/4,pi/3,pi/6),directions):
        if angle<=turn and along+across+bend*angle<=slack and (p:=at(angle,u,along,across)):
            yield p

    # A single bend often puts the barrel across the very obstacle it climbs.
    # Two bends can land it parallel to the original exit or along a free side.
    endings = tuple(dict.fromkeys(sorted((axis,*_SIDES),key=lambda h:(-dot(h,target),h!=axis,h))))
    for angle,u in product((pi/3,pi/4,pi/2,pi/6),directions):
        if angle>turn or bend*angle>=slack:
            continue
        mid = u if angle==pi/2 else add(scale(axis,cos(angle)),scale(u,sin(angle)))
        trim = bend*tan(angle/2)
        for heading in endings:
            other = acos(max(-1., min(1.,dot(mid,heading))))
            remaining = slack-bend*(angle+other)
            if not EPS<other<=turn or remaining<=.06:
                continue
            trim2 = bend*tan(other/2)
            for along,gap,across in ((.02,.02,.02),(.02,min(8.,remaining/2),.02),
                                     (.02,min(22.,remaining-.06),.02),
                                     (.02,min(12.,remaining/3),min(24.,remaining/2)),
                                     (min(12.,remaining/3),.02,min(24.,remaining/2))):
                if along+gap+across>=remaining:
                    continue
                first = shifted(left.point,axis,left.relief+trim+along)
                second = shifted(first,mid,trim+trim2+gap)
                end = shifted(second,heading,relief+trim2+across)
                prefix = fillet((left.point,first,second,end),left,Port(end,scale(heading,-1.),relief),bend,turn)
                if prefix and sum(map(length,prefix))<=max_run:
                    yield prefix,end,heading


def _enclosed(box,cells,limits):
    # Rectangular cells that cover the entire transverse footprint can cover
    # the remaining axis jointly. This admits a rim seam, not a hole or taper.
    pad = 1.e-8
    fits = [[],[],[]]
    for v,f in zip(cells,limits):
        if not isinstance(v.solid,Box) or not all(max(map(abs,axis))==1. for axis in v.frame.basis):
            continue
        outside = tuple(i for i,(a,b,c,d) in enumerate(zip(f.lo_mm,box.lo_mm,box.hi_mm,f.hi_mm))
                        if a+pad>b or c>d-pad)
        if not outside:
            return True
        if len(outside)==1:
            i, = outside
            fits[i].append((f.lo_mm[i]+pad,f.hi_mm[i]-pad))
    for i,intervals in enumerate(fits):
        covered = box.lo_mm[i]
        for lo,hi in sorted(intervals):
            if lo>covered:
                break
            covered = max(covered,hi)
            if covered>=box.hi_mm[i]:
                return True
    return False


def _short_stock_crimp_trap(left,bend,relief,max_run,near,normal,prototype,obstacles):
    """An unavoidable contact for an almost axial factory pigtail, if proved."""
    theta = (max_run-left.relief-relief)/bend
    if not 0.<=theta<pi/6:
        return None
    slope,advance = tan(theta),cos(theta)
    # sin(heading error) grows by at most axial travel / bend. Even
    # the fastest turn spends bend*sin(theta) acquiring its full tilt.
    turn_cost = bend*(1./advance-1.)
    for barrel in prototype:
        tube = barrel.solid
        if barrel.kind!='body' or not isinstance(tube,Cylinder):
            continue
        a,b = (sub(transform(barrel.frame,p),near) for p in (tube.a_mm,tube.b_mm))
        ends = sorted(dot(p,normal) for p in (a,b))
        if ends[0]<0. or any(hypot(*cross(normal,p))>EPS for p in (a,b)):
            continue
        radius = tube.radius_mm
        start = max_run+ends[0]+radius+EPS
        stop = left.relief+advance*(relief+ends[1]-radius)-EPS
        if start>=stop:
            continue
        # The wire's first relief is fixed; all following tangents deviate
        # by at most theta. Inside this part of the barrel axis there is
        # room for a ball of its radius plus the smallest tolerance.
        ball = radius+min(barrel.inflate_mm)
        growth = (stop-left.relief)*slope+ball
        region = bounds(Straight(shifted(left.point,left.axis,start),shifted(left.point,left.axis,stop)))
        for _,volume in obstacles.near(region,growth):
            if volume.kind!='body' or not isinstance(volume.solid,Box):
                continue
            at = local(volume.frame,left.point)
            axis = tuple(dot(u,left.axis) for u in volume.frame.basis)
            lo = sub(volume.solid.lo_mm,volume.inflate_mm)
            hi = add(volume.solid.hi_mm,volume.inflate_mm)
            probes = (start,stop,*(max(start,min(stop,(v-p)/u))
                                   for p,u,x,y in zip(at,axis,lo,hi) if abs(u)>EPS for v in (x,y)))
            for s in probes:
                q = shifted(at,axis,s)
                distance = hypot(*(max(l-x,x-h,0.) for x,l,h in zip(q,lo,hi)))
                short = ball-distance-((s-left.relief)*slope-turn_cost)
                if short>EPS:
                    return _Hit(volume.key,'every crimp within factory stock meets this body',
                                shifted(left.point,left.axis,s),-short)
    return None


class _Splices:
    def _splice_plans(self,plan,span,owner):
        first = span.a.instance_id != owner
        a = plan.a if first else self.scene.terminals[span.a]
        b = self.scene.terminals[span.b] if first else plan.b
        leads = (plan.leads[0],None) if first else (None,plan.leads[1])
        radius,bend = _wire_size(self.scene.inputs,span.profile_id,plan.id)
        return replace(plan,a=a,b=b,leads=leads,profile=span.profile_id,radius=radius,bend=bend,
                       passages=(),loops=(),reverse=False,direct=True)

    def _splice_volumes(self,part,name,cid):
        if part not in self.splice_templates:
            p = SplicePlacement(name,cid,part,ZERO,AXES)
            world = add_splices(self.scene,{**self.splices,name:p})
            self.splice_templates[part] = tuple(v for v in world.solids.values() if v.owner == name)
        return self.splice_templates[part]

    def _splice_hardware(self,pose,prototype=None):
        if prototype is None:
            prototype = self._splice_volumes(pose.part_id,pose.id,pose.conductor_id)
        frame = Frame(pose.origin_mm,pose.basis)
        return tuple(replace(v,key=pose.id+v.key[len(v.owner):],owner=pose.id,frame=compose(frame,v.frame))
                     for v in prototype if v.kind not in ('cutout','hot_zone','bundle_lane'))


    def splice(self,plan):
        found = next(self._splice_candidates(plan),None)
        if found is not None:
            route,place,world = found
            self._use_scene(world)
            self.splices[place.id] = place
            return route
        return None

    def _splice_candidates(self,plan,*,field_only=False,pitch=6.):
        if not plan.can_splice:
            return
        eligible = plan.spec.splice_part_ids.value
        plan = replace(_profiled(self.scene.inputs,plan,plan.spec.profile_id.value),direct=True)
        factory = 0 if plan.leads[0] is not None else 1
        a,b = (plan.a,plan.b) if factory == 0 else (plan.b,plan.a)
        lead = plan.leads[factory]
        available = _need(lead.available_mm.value,'factory lead length',plan.id)
        profile = _need(lead.profile_id.value,'factory wire profile',plan.id)
        radius,bend = _wire_size(self.scene.inputs,profile,plan.id)
        left,right = _port(a,self.surplus),self._fan_end(plan,1-factory)[0]
        name = f'splice:{plan.id}'
        front = replace(plan,a=a,b=b,leads=(lead,None),profile=profile,radius=radius,bend=bend)
        stop = self.budget.limit if field_only else self.budget.order_work+max(256,min(14000,self.graph_share))
        if self.budget.probe_stop is not None:
            stop = min(stop,self.budget.probe_stop)
        for part_id in sorted(eligible):
            part = self.scene.inputs.parts[part_id]
            if part.role_tags.value != ('splice',) or len(part.terminals) != 2:
                continue
            for ta,tb in (part.terminals,part.terminals[::-1]):
                if not any(e.kind == 'common' and {e.a_node,e.b_node} == {ta.electrical_node,tb.electrical_node}
                           for e in part.internal_edges):
                    continue
                for oa,ob in product(ta.options,tb.options):
                    if (profile not in _need(oa.allowed_profiles.value,part_id,plan.id) or
                        plan.profile not in _need(ob.allowed_profiles.value,part_id,plan.id)):
                        continue
                    relief = _need(oa.required_straight_mm.value,part_id,plan.id)+self.surplus
                    stock = _need(oa.on_stock_mm.value,part_id,plan.id)+a.stock_mm
                    max_run = available-stock-self._lead_allowance(plan,a)
                    if max_run < left.relief+relief:
                        self.record(_Hit(part_id,'factory length cannot cover both splice-side reliefs and stock',
                                         a.point_mm,max_run-left.relief-relief))
                        continue
                    local_exit = _need(oa.wire_exit_mm.value,part_id,plan.id)
                    normal = unit(scale(_need(oa.outward_axis.value,part_id,plan.id),-1.))
                    if max_run-left.relief-relief<bend*pi/6:
                        trap = _short_stock_crimp_trap(left,bend,relief,max_run,local_exit,normal,
                                                      self._splice_volumes(part_id,name,plan.id),self.obstacles)
                        if trap is not None:
                            self.record(trap)
                            continue
                    if field_only or self.graph_share>=512 and stop-self.budget.order_work>=192:
                        normal_field = self._splice_field(plan,front,a,b,left,right,name,part_id,ta,tb,oa,ob,
                                                          local_exit,normal,relief,max_run,factory,stop,pitch=pitch)
                        found = next(normal_field,None)
                        if found is not None:
                            yield found
                            yield from normal_field
                        elif self.graph_share>=1024 and stop-self.budget.order_work>=448:
                            yield from self._splice_field(plan,front,a,b,left,right,name,part_id,ta,tb,oa,ob,
                                                          local_exit,normal,relief,max_run,factory,stop,pitch=pitch,repair=True)
                    u = unit(cross(min(AXES,key=lambda x:abs(dot(x,normal))),normal))
                    v = cross(normal,u)
                    # The field has only axial sites. Keep an exact bounded
                    # fallback for off-grid factory caps and tilted barrels.
                    tries = 0
                    for prefix,exit_,heading in _prefixes(left,right,relief,max_run,bend,self.turn):
                        if field_only and tries>=6:
                            break
                        if self.budget.order_work >= stop or not self.budget.spend():
                            return None
                        if not all(self._clear_search(front,p) for p in prefix):
                            continue
                        sides = tuple(dict.fromkeys(unit(y) for x in _SIDES
                                                    if hypot(*(y:=sub(x,scale(heading,dot(x,heading)))))>EPS))
                        for side in sides:
                            if field_only and tries>=6:
                                break
                            if self.budget.order_work >= stop or not self.budget.spend():
                                return None
                            up = unit(cross(heading,side))
                            basis = tuple(add(add(scale(heading,normal[i]),scale(side,u[i])),scale(up,v[i])) for i in range(3))
                            origin = sub(exit_,_axis(Frame(ZERO,basis),local_exit))
                            place = SplicePlacement(name,plan.id,part_id,origin,basis)
                            frame = Frame(origin,basis)
                            volumes = tuple(replace(q,key=name+q.key[len(q.owner):],owner=name,frame=compose(frame,q.frame))
                                            for q in self._splice_volumes(part_id,name,plan.id))
                            if not self._splice_space(volumes,plan.id):
                                continue
                            world = add_splices(self.scene,{**self.splices,name:place})
                            installed = tuple(v for v in world.solids.values() if v.owner == name)
                            if not self._splice_space(installed,plan.id):
                                continue
                            sa = world.terminals[TerminalRef(name,ta.id,oa.id,oa.slot)]
                            sb = world.terminals[TerminalRef(name,tb.id,ob.id,ob.slot)]
                            extension = replace(plan,a=sb,b=b,leads=(None,None))
                            tries += 1
                            if found := self._splice_at(world,replace(front,b=sa),extension,prefix,right,factory,stop,
                                                        field_only=field_only):
                                yield found,place,world

    def _splice_field(self,plan,front,a,b,left,right,name,part,ta,tb,oa,ob,local_exit,normal,
                      relief,max_run,factory,stop,*,pitch=6.,repair=False):
        far_exit = _need(ob.wire_exit_mm.value,part,plan.id)
        delta = sub(far_exit,local_exit)
        separation = dot(delta,normal)
        if separation<=EPS or hypot(*sub(_need(ob.outward_axis.value,part,plan.id),normal))>EPS:
            return
        far_relief = _need(ob.required_straight_mm.value,part,plan.id)+self.surplus
        local_u = unit(cross(min(AXES,key=lambda d:abs(dot(d,normal))),normal))
        local_v = cross(normal,local_u)
        extension = replace(plan,a=a,b=b,leads=(None,None))
        prototype = self._splice_volumes(part,name,plan.id)

        pitch = _lattice_pitch(front.bend,pitch)
        transverse = abs(dot(delta,local_u)),abs(dot(delta,local_v))
        def aligned(step):
            return all(abs(d-round(d/step)*step)<=EPS for d in transverse)
        if not aligned(pitch):
            # Eccentric terminals need an integral transverse jump on the
            # shared grid. Arc radii stay exact via tangent padding.
            width = max(transverse)
            candidates = (width/n for n in range(max(1,ceil((width-EPS)/6.)),floor((width+EPS)/4.)+1))
            pitch = min((p for p in candidates if aligned(p)),key=lambda p:(abs(p-pitch),-p),default=pitch)
        run = ceil((relief+separation+far_relief)/pitch)*pitch-separation
        frames = {}
        for h,heading in enumerate(_DIRECTIONS):
            sides = sorted((x for x in _SIDES if dot(x,heading)==0.),
                           key=lambda x:-dot(cross(heading,x),AXES[2]))
            for side in sides:
                up = cross(heading,side)
                basis = tuple(add(add(scale(heading,normal[i]),scale(side,local_u[i])),scale(up,local_v[i])) for i in range(3))
                offset = _axis(Frame(ZERO,basis),delta)
                step = shifted(offset,heading,run)
                cells = tuple(round(x/pitch) for x in step)
                if all(abs(x-pitch*k)<=EPS for x,k in zip(step,cells)):
                    frames.setdefault((h,cells,offset),[]).append(basis)
        jumps = tuple(SpliceJump(h,cells,offset,tuple(bases)) for (h,cells,offset),bases in frames.items())
        if not jumps:
            return

        def place(link,near):
            for basis in link.frames:
                origin = sub(near,_axis(Frame(ZERO,basis),local_exit))
                site = SplicePlacement(name,plan.id,part,origin,basis)
                if self._splice_space(self._splice_hardware(site,prototype),plan.id):
                    yield site

        def spend():
            return self.budget.order_work<stop and self.budget.spend()

        sites = (site for origin in _origins(left.point,right.point,pitch) if self.budget.order_work<stop
                 for site in splice_links(self.field_workspace,front,extension,left,right,before_mm=relief,
                                          stock_mm=max_run,jumps=jumps,spend=spend,
                                          clear_front=lambda p:self._clear_search(front,p),
                                          clear_extension=lambda p:self._clear_search(extension,p),
                                          place=place,price=self.search_price,pitch=pitch,origin=origin,repair=repair,
                                          site_limit=64 if repair else 128))
        for site,first,last in sites:
            old,obstacles = self.scene,self.obstacles
            world = add_splices(old,{**self.splices,name:site})
            sa = world.terminals[TerminalRef(name,ta.id,oa.id,oa.slot)]
            sb = world.terminals[TerminalRef(name,tb.id,ob.id,ob.slot)]
            self._use_scene(world)
            try:
                material = replace(front,b=sa)
                if hit := self._static(material,first):
                    self.record(hit)
                    continue
                route = self._test_splice(material,replace(extension,a=sb),first,last,factory)
            finally:
                self.scene,self.obstacles = old,obstacles
                self._obstacle_cache.clear()
            if route is not None:
                yield route,site,world

    def _use_scene(self,world):
        self.scene,self.obstacles = world,Spatial()
        self._obstacle_cache.clear()
        for _,v in sorted(world.solids.items()):
            if v.kind not in ('cutout','hot_zone'):
                self.obstacles.add(bounds(v),v)

    def _splice_gap(self,front,tail,prefix,pieces):
        for p,q in product(prefix,pieces):
            if hit := self._pair(_Wire(front.id,front.radius,p),_Wire(tail.id,tail.radius,q)):
                return hit
        return None

    def _splice_at(self,world,front,tail,prefix,right,factory,stop,*,field_only=False):
        old_scene,old_obs,old_graph = self.scene,self.obstacles,self.graph_end
        self._use_scene(world)
        try:
            if self._static(front,prefix) or not all(self._clear_search(front,p) for p in prefix):
                return None
            attempt_end = min(stop,self.budget.order_work+max(96,min(720,self.graph_share//5)))
            self.graph_end = attempt_end
            connect = self._field_connections if field_only else self.connections
            for pieces in connect(tail,_port(tail.a,self.surplus),right,
                                  graph=self.wide_search,work_end=attempt_end):
                if route := self._test_splice(front,tail,prefix,pieces,factory):
                    return route
            return None
        finally:
            self.graph_end = old_graph
            self.scene,self.obstacles = old_scene,old_obs
            self._obstacle_cache.clear()

    def _test_splice(self,front,tail,prefix,pieces,factory):
        original = self.plans[front.id]
        _,landing = self._fan_end(original,1-factory)
        if landing:
            pieces = join((*pieces,*(_reversed(p) for p in reversed(landing))))
        if hit := self._static(tail,pieces) or self._splice_gap(front,tail,prefix,pieces):
            self.record(hit)
            return None
        spans = (Span(front.a.ref,front.b.ref,front.profile,prefix),Span(tail.a.ref,tail.b.ref,tail.profile,pieces))
        if factory == 1:
            spans = tuple(Span(s.b,s.a,s.profile_id,tuple(_reversed(p) for p in reversed(s.pieces))) for s in reversed(spans))
        route = Route(front.id,spans,(front.b.ref.instance_id,),(),())
        if hit := next(self._route_contacts(self.plans[front.id],route,self.wires,self.withdrawals),None):
            self.record(hit)
            return None
        return route

    def _splice_obstacle(self,v,box):
        if not _enclosed(box,self.scene.free_cells,self.limits):
            return _Hit(v.key,'splice body or reserve not enclosed by the free cells',v.frame.origin_mm)
        body = v.kind=='body'
        nominal_gap,inflated_gap = self.splice_body_gaps if body else (0.,0.)
        for other,obj in self.obstacles.near(box,max(nominal_gap,inflated_gap)):
            if obj.owner==v.owner:
                continue
            # An enclosure seat is compared nominally; adding a splice does
            # not grant a seat exception for any part, shell or service reserve.
            owner = self.scene.inputs.schedule.instances.get(obj.owner) if obj.kind=='mount_seat' else None
            seat = body and owner is not None and owner.role=='enclosure'
            if body and obj.kind in _BODY and not seat:
                for inflated,required in ((False,nominal_gap),(True,inflated_gap)):
                    if not box_far(box,other,required) and not _separated(v,obj,inflated=inflated,clearance=required):
                        basis = 'inflated' if inflated else 'nominal'
                        return _Hit(obj.key,f'splice body lacks certified {required:g} mm {basis} clearance',v.frame.origin_mm)
            elif not box_far(box,other,0.) and not _separated(v,obj,inflated=not seat):
                return _Hit(obj.key,'splice body or service reserve has no certified separation',v.frame.origin_mm)
        if not body or not self.scene.motions:
            return None
        key = self.scene.motions
        saved = self.splice_strokes
        if saved is None or saved[0] is not key:
            self.splice_strokes = saved = key,tuple(_service_sweeps(self.scene))
        for sweep in saved[1]:
            if not _sweep_clear(v,box,sweep):
                name,moving,*_ = sweep
                return _Hit(name,f'service stroke of {moving.key} lacks certified clearance to the splice body',
                            v.frame.origin_mm,others=(moving.key,))
        return None

    def _splice_space(self,volumes,cid):
        for v in volumes:
            if v.kind in ('hot_zone','cutout','bundle_lane'):
                continue
            box = bounds(v)
            if hit := self._splice_obstacle(v,box):
                self.record(hit)
                return False
            for index in (self.wires,self.fixed):
                for other,wire in index.near(box,0.):
                    if wire.conductor != cid and not box_far(box,other,wire.radius):
                        if hit := solid_contact(wire.piece,wire.radius,v):
                            self.record(_Hit(wire.conductor,'splice body or reserve against wire',*hit))
                            return False
        return True
