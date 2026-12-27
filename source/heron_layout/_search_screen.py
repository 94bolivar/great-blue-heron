"""Certified early refusals; unproved geometry is scored or deferred."""

from __future__ import annotations

from dataclasses import replace
from math import dist, fsum, hypot, inf, nextafter, pi, sqrt, ulp

from . import _search_access, geometry as g, model as m, router, scene, starts
from ._route_plan import _passage, _wire_size, direct_lead_admitted


_AXES=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
# A route may miss its exit axis by the rounding of its coordinates, so a collision shallower than this proves nothing.
_RESIDUAL=1.e-6
# Budget of the routing probe, and its share for one graph search. A deeper probe costs more and ranks no better.
_PROBE=m.RouteConfig(100000,0,0,(25.,14.),4)
_PROBE_GRAPH=60


def _issue(code, gate, subjects, message, observed=None, limit=None, refs=(), point=None):
    return m.Issue(code,gate,(),tuple(subjects),observed,limit,'mm' if limit is not None else None,tuple(refs),point,message,None)


def _result(issue=None, lower=None, priority=()):
    return m.ScreenResult(issue is not None,() if issue is None else (issue,),lower or {},priority)


def _assignment(inputs, placement):
    schedule = inputs.schedule
    if placement.branch_pairs.keys() != schedule.branches.keys():
        diff = tuple(sorted(placement.branch_pairs.keys() ^ schedule.branches.keys()))
        return _issue('screen_branch_assignment','V-6',diff,'branch assignment coverage differs from the schedule')
    outputs, used = {},set()
    for id,b in sorted(schedule.branches.items()):
        pair = placement.branch_pairs[id]
        part = inputs.parts.get(schedule.instances[b.fuse_instance_id].part_id.value)
        keys = tuple((b.fuse_instance_id,j,node) for j,node in enumerate(pair))
        if (b.pair_candidates.value is not None and pair not in b.pair_candidates.value or
            part is not None and not any(e.kind=='fuse' and (e.a_node,e.b_node)==pair for e in part.internal_edges) or
            any(k in used for k in keys)):
            return _issue('screen_branch_assignment','V-6',(id,b.fuse_instance_id),'incompatible or occupied branch pair')
        used.update(keys)
        outputs[b.fuse_instance_id,b.load_node_id] = pair[1]
    used.clear()
    extra=starts._lead_alternatives(inputs)
    for id,c in sorted(schedule.conductors.items()):
        ends=[]
        profile=c.profile_id.value
        for lid in (c.a_landing_id,c.b_landing_id):
            landing = schedule.landings[lid]
            selection = placement.assignments.get(lid)
            profiles=() if profile is None else (profile,)
            opts=starts._options(inputs,lid,profiles,outputs,alternatives=extra.get(lid,()))
            option=next((o for s,o in opts if s==selection),None)
            if selection is None or (landing.choices.value is not None and option is None):
                return _issue('screen_terminal_assignment','V-6',(id,lid),'missing or incompatible terminal selection')
            key = (landing.instance_id,selection.terminal_id,selection.slot)
            if key in used:
                return _issue('screen_terminal_assignment','V-6',(id,lid),'terminal stack slot is already occupied')
            used.add(key)
            part=inputs.parts[schedule.instances[landing.instance_id].part_id.value]
            ends.append((lid,part.lead_specs.get(selection.terminal_id),None if option is None else option.allowed_profiles.value))
        if profile is not None:
            for here,(_,lead,_) in enumerate(ends):
                far,_,allowed=ends[1-here]
                if allowed is None:
                    continue
                if lead is None:
                    if ends[1-here][1] is None and profile not in allowed:
                        return _issue('screen_terminal_assignment','V-6',(id,far),'scheduled profile is not admitted')
                    continue
                stock=lead.profile_id.value
                if (stock is not None and (profile not in allowed or c.splice_part_ids.value==())
                        and not direct_lead_admitted(inputs,c,stock,allowed)):
                    return _issue('screen_terminal_assignment','V-6',(id,far),
                                  'factory lead cannot terminate directly and no splice extension is admitted')
    stack=starts._stud_stack(inputs)
    if stack is None:
        return _issue('screen_terminal_assignment','V-6',starts._STUD_LANDINGS,'stud stack declaration is incomplete or inconsistent')
    if stack:
        pickup,carried=stack
        options=[]
        for landing in stack:
            selected=placement.assignments.get(landing.id)
            option=next((o for s,o in starts._options(inputs,landing.id) if s==selected),None)
            if option is None or (landing.instance_id,selected.terminal_id,selected.slot) in used:
                return _issue('screen_terminal_assignment','V-6',(landing.id,),'missing, incompatible or occupied stud stack choice')
            options.append(option)
        pose=placement.poses.get(carried.instance_id)
        owner,mount=(None,None) if pose is None else starts._mounts(inputs).get(pose.mount_id,(None,None))
        if (mount is None or owner!=pickup.instance_id or (pose.u_mm,pose.v_mm)!=(0.,0.) or
                starts._stack_mates(*options,mount,pose.turn) is False):
            return _issue('screen_terminal_assignment','V-6',(pickup.id,carried.id),'selected stud stack does not match its carried terminal and seat')
    return None


def _mount_issues(inputs, placement):
    mounts, anchored = starts._mounts(inputs), starts._anchored(inputs)
    for id,p in sorted(placement.poses.items()):
        binding = mounts.get(p.mount_id)
        if binding is None:
            return _issue('screen_mount','V-2',(id,p.mount_id),'pose names no mount')
        if id in inputs.rules.penetrations and not starts._mount_allowed(inputs,id,placement.up_side,p.mount_id):
            return _issue('screen_wall_face','V-4',(id,p.mount_id),'wall does not have a permitted worn face')
        if id in anchored and (p.u_mm,p.v_mm)!=(0.,0.):
            return _issue('screen_mount','V-2',(id,p.mount_id),'member of a maker-fixed assembly is off its mount origin')
        outline = binding[1].support_outline.value
        if outline is not None and not starts._inside((p.u_mm,p.v_mm),outline):
            return _issue('screen_mount','V-2',(id,p.mount_id),'mount datum is outside its support locus')
    return None


def _cutout_reach(cut, flat, axis):
    """Nominal support and its numerical error, for a round or D-shaped hole."""
    error = g._volume_error(cut)
    reach = g._extent(cut,axis)[1]
    if flat is None:
        return reach,error
    # Scene binding models the flat as the retained half-box in the same frame.
    shape = cut.solid
    if not isinstance(shape,m.Cylinder) or not isinstance(flat.solid,m.Box) or cut.frame!=flat.frame:
        return None
    u,v,w = (starts._dot(axis,b) for b in flat.frame.basis)
    if abs(w)>1.e-10 or shape.a_mm[:2]!=shape.b_mm[:2]:
        return None
    x,y = shape.a_mm[:2]
    cap = flat.solid.hi_mm[0]
    error = max(error,g._volume_error(flat))
    size = hypot(u,v)
    if not size or x+shape.radius_mm*u/size<=cap:
        return reach,error
    radius2, offset2 = shape.radius_mm**2,(cap-x)**2
    square = radius2-offset2
    delta = g._roundoff(radius2,offset2)
    if square<=delta:
        return None
    reach = starts._dot(flat.frame.origin_mm,axis)+cap*u+y*v+sqrt(square)*abs(v)
    error += (sqrt(square+delta)-sqrt(square-delta))*abs(v)
    return reach,error


def _wall_issues(world):
    inputs, placement = world.inputs, world.placement
    by_mount = {w.mount_id:w for _,w in sorted(inputs.enclosure.walls.items())}
    for id,p in sorted(inputs.rules.penetrations.items()):
        pose = placement.poses.get(id)
        wall = None if pose is None else by_mount.get(pose.mount_id)
        if wall is None:
            continue
        thickness, accepted = wall.thickness_mm.value,p.wall_thickness_mm.value
        if thickness is not None and accepted is not None and (thickness[0]<accepted[0] or thickness[1]>accepted[1]):
            return _issue('screen_panel_range','V-4',(id,wall.id),'known wall interval is outside the documented range',
                          m.IntervalBound(*thickness),accepted[0] if thickness[0]<accepted[0] else accepted[1],
                          (*wall.thickness_mm.inputs,*p.wall_thickness_mm.inputs))
        outline, edge = wall.drillable_uv.value,wall.min_edge_mm.value
        origin, basis = wall.inner_surface.origin_mm.value,wall.inner_surface.basis.value
        cut = world.solids.get(f'{id}:{p.cutout_id}')
        flat = world.solids.get(f'{id}:cutout-flat')
        if None in (outline,edge,origin,basis,cut) or len(outline)<3 or (p.cutout_flat_u_mm is not None and flat is None):
            continue
        sides = tuple(zip(outline,(*outline[1:],outline[0])))
        sign = fsum(a[0]*b[1]-a[1]*b[0] for a,b in sides)
        for a,b in sides:
            dx,dy = b[0]-a[0],b[1]-a[1]
            length = hypot(dx,dy)
            if not length or not sign:
                continue
            u,v = (dy/length,-dx/length) if sign>0 else (-dy/length,dx/length)
            axis = tuple(u*x+v*y for x,y in zip(*basis[:2]))
            projection = _cutout_reach(cut,flat,axis)
            if projection is None:
                continue
            reach,error = projection
            distance = u*a[0]+v*a[1]+starts._dot(origin,axis)-reach
            proof = g._enclose(distance,distance,error+g._roundoff(*origin,*a,*b,reach))
            if proof.hi < edge:
                return _issue('screen_wall_rim','V-4',(id,wall.id),'cutout cannot maintain the required distance to the drillable edge',
                              proof,edge,cut.fact_refs,cut.frame.origin_mm)
    return None


def _interval_riders(world, case):
    """What moves with a wall of unmeasured thickness, by wall. The scene sweeps each such solid over the
    interval, so the gap between two on one wall is not the gap they really keep."""
    inputs = world.inputs
    walls = {w.mount_id:w for _,w in sorted(inputs.enclosure.walls.items())
             if w.thickness_mm.value is not None and w.thickness_mm.value[0]!=w.thickness_mm.value[1]}
    if not walls:
        return {},{}
    owners = {}
    for id,pose in world.placement.poses.items():
        mount = pose.mount_id
        for _ in world.placement.poses:
            root = mount.partition(':')[0]
            if root not in world.placement.poses:
                break
            mount = world.placement.poses[root].mount_id
        if mount in walls:
            owners[id] = mount
    return owners,{f'{case}:{local}':mount for mount,w in walls.items() for local in w.shell_volume_ids.value or ()}


def _cooling_issue(world):
    cooling=starts._cooling(world.inputs)
    if cooling is None:
        return None
    host,fan,key,channels,flow=cooling
    inlet=world.solids.get(key)
    bodies=tuple(v for v in world.solids.values() if v.owner==fan and v.kind=='body')
    if inlet is None or not bodies:
        return None
    for v in bodies:
        proof=g.contained(v,(inlet,),inflated=False)
        if proof.hi < -_RESIDUAL:
            return _issue('screen_fan_inlet','V-3',(v.key,key),'the nominal fan body extends outside its inlet',
                          proof,0.,(*v.fact_refs,*inlet.fact_refs),v.frame.origin_mm)
    a,b=world.frames.get(host),world.frames.get(fan)
    if None in (a,b,channels,flow):
        return None
    axis=starts._axis(b,flow)
    fins=starts._axis(a,channels)
    if not starts._parallel(axis,fins):
        return _issue('screen_fan_alignment','V-3',(fan,host),'the fan flow axis is not parallel to the fin channels',
                      point=b.origin_mm)
    target=starts._volume_midpoint((v for v in world.solids.values() if v.owner==host and v.kind=='body'),axis)
    if target is not None:
        distance=target-starts._volume_midpoint(bodies,axis)
        if distance < -_RESIDUAL:
            return _issue('screen_fan_alignment','V-3',(fan,host),'the fan points away from the converter',
                          m.IntervalBound(distance,distance),0.,inlet.fact_refs,b.origin_mm)
    return None


def _geometry_issues(world, hard):
    inputs = world.inputs
    case = next(id for id,i in sorted(inputs.schedule.instances.items()) if i.role=='enclosure')
    owners, faces = _interval_riders(world,case)
    lids = {f'{case}:{d.id}' for d in inputs.enclosure.lid_free_cells}
    lid_top = max((g._extent(v,_AXES[2])[1] for v in world.free_cells if v.key in lids),default=None)
    planes = tuple(starts._inner_planes(inputs.enclosure,lid_top))
    rule = inputs.rules.limits
    pairs = {frozenset((p.a_key,p.b_key)) for p in world.contact_patches}
    mounts = starts._mounts(inputs)
    poses = world.placement.poses
    seats, riders = {}, {}
    thick = None
    for id,p in sorted(poses.items()):
        owner,mount=mounts[p.mount_id]
        seat=f'{owner or case}:{mount.seat_id}'
        if seat not in world.solids:
            yield _issue('screen_mount','V-2',(id,seat),'mounted on a seat that is not there')
            return
        seats[id]=seat
        if id in owners:
            root = id
            while (host := mounts[poses[root].mount_id][0]) in poses:
                root = host
            riders[id] = root
    roots = {id:starts._root_mount(mounts,poses,p.mount_id) for id,p in poses.items()}
    on_plate = {id for id,d in roots.items() if d is not None and d.kind=='plate'}
    outside = inputs.enclosure.fixed_poses.keys() | inputs.enclosure.hand_offs.keys()
    widest = max(rule[k].value or 0. for k in ('body_nominal_gap_mm','body_inflated_gap_mm'))
    mated = starts._mated(inputs,{id:p.mount_id for id,p in sorted(poses.items())})
    closed = next(iter(inputs.rules.assembly_states.value or ()),None)
    margin = rule['floor_wall_margin_mm'].value
    walls = {f'{case}:{local}' for _,w in sorted(inputs.enclosure.walls.items()) for local in w.shell_volume_ids.value or ()}
    shells = tuple((v,b) for v,b in hard if v.key in walls)
    own_lid = {f'{case}:{id}' for id in inputs.enclosure.lid_motion.moving_volume_ids}
    complete_cells = bool(world.free_cells) and len(world.free_cells)==len(inputs.enclosure.base_free_cells)+len(inputs.enclosure.lid_free_cells)
    seated = {f'{owner}:{d.seat_id}':owner for _,(owner,d) in sorted(mounts.items()) if d.kind=='board' and owner is not None}
    board_gap = rule['board_gap_mm'].value
    for i,(v,vi) in enumerate(hard):
        body = v.kind in starts._BODY
        seat = seats.get(v.owner)
        own = world.solids.get(seat)
        if body and seat in seated and own is not None:
            for axis in world.frames[v.owner].basis[:2]:
                lo,hi = g._extent(v,axis)
                a,b = g._extent(own,axis)
                if max(a-lo,hi-b)>_RESIDUAL+g._volume_error(v)+g._volume_error(own):
                    yield _issue('screen_board_overhang','V-2',(v.key,seat),'board child overhangs its physical support',
                                 refs=v.fact_refs,point=v.frame.origin_mm)
                    break
        if world.free_cells and v.kind!='mount_seat' and v.owner!=case and v.owner not in outside and closed in v.states:
            root = roots.get(v.owner)
            crossed_own = False
            error = g._volume_error(v)
            for mount,name,out,at in planes:
                excess = g._extent(v,out)[1]-at
                if root is not None and mount==root.id:
                    crossed_own |= excess >= -error
                elif excess > _RESIDUAL+error:
                    yield _issue('screen_containment','V-2',(v.key,name),'known solid crosses an inner plane other than its own',
                                 refs=v.fact_refs,point=v.frame.origin_mm)
            # The validator clips solids crossing their own wall, lid or floor; defer the clipped case.
            if complete_cells and not crossed_own:
                proof = _search_access._proof(
                    g._contained_steps(v,(*world.free_cells,*(() if own is None else (own,))),inflated=False))
                if proof.hi < 0.:
                    yield _issue('screen_containment','V-2',(v.key,),'known solid is not contained in the free interior',proof,0.,
                                 v.fact_refs,v.frame.origin_mm)
        if body and margin is not None and v.owner in on_plate and closed in v.states:
            for shell,box in shells:
                if closed not in shell.states or starts._aabb_gap(vi,box)>=margin:
                    continue
                proof = _search_access._proof(g._volume_steps(v,shell,inflated=True),margin)
                if proof.hi < margin:
                    yield _issue('screen_wall_margin','V-2',(v.key,shell.key),'body standing on the plate is inside the wall margin',
                                 proof,margin,(*v.fact_refs,*shell.fact_refs),v.frame.origin_mm)
        for j in range(i):
            w,wi=hard[j]
            gap = starts._aabb_gap(vi,wi)
            if (board_gap is not None and gap < board_gap and v.owner != w.owner and body and w.kind in starts._BODY
                    and seat in seated and seated[seat] == seated.get(seats.get(w.owner))):
                proof = _search_access._proof(g._volume_steps(v,w,inflated=True),board_gap)
                if proof.hi < board_gap:
                    yield _issue('screen_board_overhang','V-2',(w.key,v.key),'PCB assemblies are closer than their required gap',
                                 proof,board_gap,(*v.fact_refs,*w.fact_refs),v.frame.origin_mm)
                    continue
            if (v.owner==w.owner and (v.kind!='lug' or w.kind!='lug'
                    or v.owner==case and (v.key in own_lid)!=(w.key in own_lid))
                    or gap>widest or not any(s in w.states for s in v.states)):
                continue
            if seats.get(v.owner)==w.key or seats.get(w.owner)==v.key or frozenset((v.key,w.key)) in pairs:
                continue
            if v.owner!=w.owner and v.owner in mated and mated[v.owner]==mated.get(w.owner):
                continue
            a,b = v,w
            if owners:
                wall_a,wall_b = (owners.get(x.owner,faces.get(x.key)) for x in (v,w))
                if wall_a is not None and wall_a==wall_b and (
                        riders.get(v.owner)==riders.get(w.owner) or v.key in faces or w.key in faces):
                    if thick is None:
                        enclosure = inputs.enclosure
                        walls = {id: replace(d, thickness_mm=replace(d.thickness_mm,value=(d.thickness_mm.value[1],)*2))
                                 if d.mount_id in owners.values() else d for id,d in enclosure.walls.items()}
                        thick = scene.build_scene(replace(inputs,enclosure=replace(enclosure,walls=walls)),placement=world.placement,
                                                  splices={}).solids
                    a,b = thick[v.key],thick[w.key]
            kinds = {v.kind,w.kind}
            mere = bool(kinds & {'lug','fastener'}) or kinds=={'mount_seat'}
            own = any(x.owner==case and x.kind=='mount_seat' for x in (v,w))
            for inflated,key in (((False,None),) if mere or own else
                                 ((False,'body_nominal_gap_mm'),(True,'body_inflated_gap_mm'))):
                limit = 0. if key is None else rule[key].value
                if limit is None or gap>limit:
                    continue
                proof = _search_access._proof(g._volume_steps(a,b,inflated=inflated),limit)
                if proof.hi < limit or key is None and proof.hi == 0. and kinds!={'mount_seat'}:
                    yield _issue('screen_body_gap','V-2',(w.key,v.key),'certified hard-volume separation violates the required gap',
                                 proof,limit,tuple(sorted(set((*v.fact_refs,*w.fact_refs)))),v.frame.origin_mm)
                    break


def _battery_issue(world, hard):
    inputs = world.inputs
    roles = {id:x.role for id,x in inputs.schedule.instances.items()}
    up = inputs.enclosure.worn_frames[world.placement.up_side].basis.value
    if up is None:
        return None
    up = up[1]
    batteries = [v for v,_ in hard if v.kind in starts._BODY and roles.get(v.owner)=='battery']
    if not batteries:
        id = next((id for id,role in sorted(roles.items()) if role=='battery_adapter'),None)
        if (frame := world.frames.get(id)) is None:
            return None
        point = frame.origin_mm
        batteries.append(m.PlacedVolume(id,id,'body',m.Frame(point,_AXES),m.Box(g._ZERO,g._ZERO),
                                        g._ZERO,(),()))
    for v in batteries:
        for cell in world.free_cells:
            if g._aabb_gap(g.bounds(v),g.bounds(cell))>0.:
                continue
            bound = g.volume_gap(v,cell,inflated=True)
            if bound.hi <= 0.:
                return _issue('screen_battery','V-4',(v.key,cell.key),'battery is not outside the enclosure',
                              bound,0.,(*v.fact_refs,*cell.fact_refs),v.frame.origin_mm)
        for w,_ in hard:
            if w.kind!='body' or roles.get(w.owner) not in ('conv_24v','conv_9v','conv_5v'):
                continue
            depth = g._extent(w,up)[0]-g._extent(v,up)[1]
            if depth <= 0.:
                return _issue('screen_battery','V-4',(v.key,w.key),'battery is not below the converter',
                              m.IntervalBound(depth,depth),0.,(*v.fact_refs,*w.fact_refs),v.frame.origin_mm)
    return None


def _loop_issue(world):
    inputs = world.inputs
    loops = inputs.rules.loops.values()
    glands = {x.gland_id for x in loops}
    for id,instance in sorted(inputs.schedule.instances.items()):
        if instance.role in ('gland_mast','gland_leg','gland_key') and id not in glands:
            return _issue('screen_loop','V-7',(id,),'required gland service loop is missing')
    for loop in loops:
        if inputs.schedule.instances[loop.gland_id].role != 'gland_mast':
            continue
        bundle = min((b for b in inputs.rules.bundles.values() if b.mount_instance_id==loop.gland_id),
                     key=lambda b:(b.clamp_distance_mm is None,b.sleeve_od_mm is None,b.id),default=None)
        limit = loop.clamp_max_mm.value
        distance = None if bundle is None or bundle.clamp_distance_mm is None else bundle.clamp_distance_mm.value
        if limit is not None and distance is not None and distance > limit:
            return _issue('screen_loop','V-7',(loop.id,),'clamp distance alone exceeds the mast maximum',
                          m.IntervalBound(distance,distance),limit,(*loop.clamp_max_mm.inputs,*bundle.clamp_distance_mm.inputs))
    return None


def _radius(inputs, conductor, landing, selection, alternatives):
    part=inputs.parts[inputs.schedule.instances[landing.instance_id].part_id.value]
    allowed=next((o.allowed_profiles.value for s,o in starts._options(inputs,landing.id) if s==selection),None)
    profiles=tuple(p for p in (conductor.profile_id.value,*alternatives.get(landing.id,()))
                   if allowed is None or p in allowed)
    return starts._exit_radius(inputs,profiles,part,selection)


def _fixed_route_issues(routing, rail):
    """Check the same compulsory straights as preflight, but require a collision bound."""
    fixed=router.Spatial()
    for plan in routing.plans.values():
        if (failure:=routing._factory_length_failure(plan)) is not None:
            yield _issue('screen_factory_lead_short','V-5',(plan.id,*failure.blocker_ids),
                         failure.detail,point=failure.position_mm)
        routing.permissions[plan.id].update(rail.get(plan.id,()))
        pieces=(*zip(routing._stubs(plan),((plan.a,),(plan.b,))),*((w.line(),()) for w in plan.passages))
        for i,(piece,ends) in enumerate(pieces):
            active=routing._end_plan(plan,i) if ends else plan
            radius=active.radius
            code='screen_exit_straight' if ends else 'screen_passage_straight'
            box=g.bounds(piece)
            for other,v in routing.obstacles.near(box,radius):
                if router.box_far(box,other,radius) or routing._permits_solid(
                        active,piece,v,other,complete=False,terminals=ends):
                    continue
                hit=router.solid_contact(piece,radius,v)
                if hit is not None and hit.upper is not None and hit.upper < 0.:
                    proof=g.curve_gap(m.Tube(piece,radius),v)
                    proof=m.IntervalBound(min(proof.lo,hit.upper),min(proof.hi,hit.upper))
                    yield _issue(code,'V-5',(plan.id,v.key),'mandatory straight crosses an unauthorized volume',
                                 proof,0.,v.fact_refs,hit.position)
            lanes=tuple(i for w in plan.passages for i in routing._lane_intervals(plan,w,piece))
            for wire in routing._piece_wires(active,piece,lanes):
                where=g.bounds(wire.piece)
                hit=routing._wires_near(wire,fixed,where,certified_only=True)
                if hit is not None:
                    yield _issue(code,'V-5',(plan.id,hit.blocker),hit.text(),point=hit.where)
                fixed.add(where,wire,wire.radius)


def _stub_opening(world,piece,volume,box,radius,passages):
    for w in passages:
        if w.portal is None or (volume.owner!=w.owner and volume.key not in w.shell):
            continue
        if abs(router.dot(router.tangent(piece,0.),w.axis)) < 1.-router.EPS:
            continue
        near=router.portion_near(piece,box,radius)
        if near is None:
            return True
        if not router.line_inside(near,world.portals[w.portal],radius):
            continue
        if volume.key not in w.shell or all(router.line_inside(near,world.solids[k],radius,section=True) for k in w.cutouts):
            return True
    return False


def _stub_issues(world,hard):
    """A required exit straight has no freedom, so a proven collision with it needs no route search.

    Wires that may touch or pass, by their own gland or by a shared bundle, are left to the router.
    """
    rails=_rail_wire_permissions(world)
    try:
        routing=router._Router(world,m.RouteConfig(0,0,0,(),0),0)
    except router._Refusal as error:
        failure=error.failure
        if failure.kind=='no_path':
            subjects=(*(() if failure.conductor_id is None else (failure.conductor_id,)),*failure.blocker_ids)
            yield _issue('screen_passage_straight','V-5',subjects,failure.detail,point=failure.position_mm)
            return
        # Unresolved geometry can leave unrelated terminal straights usable for a certificate.
    else:
        yield from _fixed_route_issues(routing,rails)
        return
    inputs=world.inputs
    schedule,rules=inputs.schedule,inputs.rules
    surplus=rules.limits['straight_surplus_mm'].value
    gap=rules.limits['wire_gap_mm'].value
    if surplus is None:
        return
    case=next(id for id,i in sorted(schedule.instances.items()) if i.role=='enclosure')
    owners,faces=_interval_riders(world,case)
    shells={w.mount_id:{f'{case}:{local}' for local in w.shell_volume_ids.value or ()} for w in inputs.enclosure.walls.values()}
    states=rules.assembly_states.value or ()
    solid=tuple((v,box) for v,box in hard if any(s in v.states for s in states))
    fanouts,plugs,nuts=starts._lead_zones(inputs)
    lead_zones=fanouts|plugs
    try:
        access=router._zones(world,router._assemblies(world))
    except router._Refusal:
        # Partial maker-assembly evidence cannot prove a wire is foreign to a service.
        named={key for service in world.services.values() for key in service.reserve_ids}
        authorized,locknuts={},{}
    else:
        named=set()
        authorized,locknuts=access.wires,access.locknuts
    loops={f'{loop.gland_id}:{loop.reserve_id}':loop.members.value for loop in rules.loops.values()}
    handoffs={h.reserve_id:id for id,h in inputs.enclosure.hand_offs.items()}
    lanes={}
    for b in rules.bundles.values():
        for key in b.local_lane_volume_ids:
            lanes.setdefault(f'{b.mount_instance_id}:{key}',set()).update(b.member_ids.value or ())
    zones=tuple((v,g.bounds(v)) for key,v in sorted(world.solids.items())
                if v.kind in ('reserve','external_keepout','bundle_lane') and any(s in v.states for s in states))
    bundled=[set(b.member_ids.value or ()) for _,b in sorted(rules.bundles.items())]
    alternatives=starts._lead_alternatives(inputs)
    placed=[]
    for cid,c in sorted(schedule.conductors.items()):
        ends={schedule.landings[lid].instance_id for lid in (c.a_landing_id,c.b_landing_id)}
        passages, unresolved = [],set()
        for key in c.via.value or ():
            waypoint=rules.waypoints[key]
            try:
                passages.append(_passage(world,waypoint,surplus,cid))
            except router._Refusal:
                if waypoint.portal_id is not None:
                    unresolved.add(waypoint.mount_instance_id)
        unknown_shell=set().union(*(shells.get(world.placement.poses[id].mount_id,())
                                    for id in unresolved if id in world.placement.poses))
        for id in (c.a_landing_id,c.b_landing_id):
            landing,s=schedule.landings[id],world.placement.assignments[id]
            t=world.terminals.get(m.TerminalRef(landing.instance_id,s.terminal_id,s.exit_option_id,s.slot))
            radius=_radius(inputs,c,landing,s,alternatives)
            if t is None or radius is None:
                continue
            tube=m.Tube(m.Straight(t.point_mm,_shift(t.point_mm,t.outward_axis,t.required_straight_mm+surplus)),radius)
            line=g.bounds(tube.piece)
            riding=owners.get(landing.instance_id)
            for v,box in solid:
                if starts._aabb_gap(line,box)>radius or v.owner in unresolved or v.key in unknown_shell:
                    continue
                if _stub_opening(world,tube.piece,v,box,radius,passages):
                    continue
                if riding is not None and riding==owners.get(v.owner,faces.get(v.key)):
                    continue
                if (v.owner==t.ref.instance_id or v.key in t.volume_keys) and starts._exit_behind(v,t.point_mm,t.outward_axis):
                    continue
                proof=g.curve_gap(tube,v)
                if proof.hi<-_RESIDUAL:
                    yield _issue('screen_exit_straight','V-5',(cid,v.key),'required exit straight passes through a hard volume',
                                 proof,0.,(*t.fact_refs,*v.fact_refs),t.point_mm)
            for v,box in zones:
                key=v.key
                if v.kind=='reserve' and v.owner==t.ref.instance_id and starts._exit_behind(v,t.point_mm,t.outward_axis):
                    continue
                if (starts._aabb_gap(line,box)>radius or riding is not None and riding==owners.get(v.owner,faces.get(key))
                        or key in named or lead_zones.get(key) in ends or nuts.get(key)==landing.instance_id
                        or locknuts.get(key) in unresolved or key in rails.get(cid,())
                        or any(locknuts.get(key)==w.owner and w.portal is not None and w.bundle is not None
                               and cid in (rules.bundles[w.bundle].member_ids.value or ())
                               and all(hypot(*g._cross(g._sub(p,w.centre),w.axis))<=router.EPS
                                       for p in (tube.piece.a_mm,tube.piece.b_mm)) for w in passages)
                        or handoffs.get(key) in ends or cid in authorized.get(key,()) or cid in lanes.get(key,())
                        or key in loops and (loops[key] is None or cid in loops[key])):
                    continue
                proof=g.curve_gap(tube,v)
                if proof.hi<-_RESIDUAL:
                    yield _issue('screen_exit_straight','V-5',(cid,key),'required exit straight crosses an unauthorized reserve or keepout',
                                 proof,0.,(*t.fact_refs,*v.fact_refs),t.point_mm)
            for other,olane,obox in placed:
                if gap is None or other==cid or starts._aabb_gap(line,obox)>radius+olane.radius_mm+gap:
                    continue
                if any(cid in members and other in members for members in bundled):
                    continue
                proof=g.curve_gap(tube,olane)
                if proof.hi<gap-_RESIDUAL:
                    yield _issue('screen_exit_straight','V-5',(cid,other),'two required exit straights cannot keep the wire gap',
                                 proof,gap,t.fact_refs,t.point_mm)
            placed.append((cid,tube,line))


def _shift(p,axis,d):
    return tuple(x+d*u for x,u in zip(p,axis))


def _conservative(value, *coordinates):
    return max(0.,nextafter(value-128*ulp(max(1.,abs(value),*(abs(x) for p in coordinates for x in p))),-inf))


def _unfused(world):
    """Least in-box length of the unfused run over all compatible exits, with the wall datum allowance added once (K16).

    An unknown allowance adds nothing: it cannot prove a run too long.
    """
    inputs=world.inputs
    limit=inputs.rules.limits['unfused_battery_plus_mm'].value
    surplus=inputs.rules.limits['straight_surplus_mm'].value
    allowance=inputs.rules.limits['inner_wall_datum_allowance_mm'].value or 0.
    lower={}
    for cid,c in sorted(inputs.schedule.conductors.items()):
        if c.role.value!='battery_positive':
            continue
        holder=inputs.rules.protection.main_holder_instance_id
        ids=(c.a_landing_id,c.b_landing_id)
        fuse_landing=next((id for id in ids if inputs.schedule.landings[id].instance_id==holder),None)
        if fuse_landing is None or c.via.value is None or surplus is None:
            continue
        ways=tuple(inputs.rules.waypoints[k] for k in c.via.value
                   if inputs.schedule.instances[inputs.rules.waypoints[k].mount_instance_id].role=='gland_bat')
        if len(ways)!=1 or c.splice_part_ids.value is None or c.splice_part_ids.value:
            continue
        way,=ways
        pose=world.placement.poses[way.mount_instance_id]
        f,ff=world.frames.get(way.mount_instance_id),world.frames.get(holder)
        wall=next((w for _,w in sorted(inputs.enclosure.walls.items()) if w.mount_id==pose.mount_id),None)
        if None in (f,ff,wall,way.local_station_mm.value,way.local_axis.value):
            continue
        origin, basis = wall.inner_surface.origin_mm.value, wall.inner_surface.basis.value
        if None in (origin,basis):
            continue
        normal=basis[2]
        axis=starts._axis(f,way.local_axis.value)
        centre=g.transform(f,way.local_station_mm.value)
        axial=axis==normal or axis==tuple(-v for v in normal)
        h=starts._dot(starts._sub(centre,origin),normal)
        before,after=way.straight_before_mm.value,way.straight_after_mm.value
        if axis!=normal:
            before,after=after,before
        crossing=None
        # The station is per conductor, including its offset within a shared passage.
        if axial and None not in (before,after) and -after-surplus<=h<=before+surplus:
            crossing=_shift(centre,normal,-h)
        values=[]
        options=starts._options(inputs,fuse_landing,() if c.profile_id.value is None else (c.profile_id.value,))
        for _,opt in options:
            if opt.wire_exit_mm.value is None or opt.pre_exit_path_mm.value is None:
                values.append(0.)
                continue
            point=g.transform(ff,opt.wire_exit_mm.value)
            n=max(0.,starts._dot(starts._sub(point,origin),normal))
            pre=opt.pre_exit_path_mm.value
            weak=pre+(dist(crossing,point) if crossing is not None else n)
            pa=pb=None
            if crossing is not None and None not in (opt.outward_axis.value,opt.required_straight_mm.value):
                sa=max(0.,h+after+surplus)
                sb=opt.required_straight_mm.value+surplus
                out=starts._axis(ff,opt.outward_axis.value)
                pa,pb=_shift(crossing,normal,sa),_shift(point,out,sb)
                # Separated straight segments cannot overlap; if their boxes meet, use the weaker bound.
                a,b=g.bounds(m.Straight(crossing,pa)),g.bounds(m.Straight(point,pb))
                if starts._aabb_gap(a,b)>0. and min(starts._dot(starts._sub(p,origin),normal) for p in (point,pb))>_RESIDUAL:
                    middle=dist(pa,pb)
                    profile=c.profile_id.value
                    travel=tuple(-v for v in out)
                    turn=0. if travel==normal else pi/2 if starts._dot(travel,normal)==0. else None
                    if turn is not None and profile in inputs.wire_profiles and sa>_RESIDUAL:
                        try:
                            _,radius=_wire_size(inputs,profile,cid)
                        except router._Refusal:
                            pass
                        else:
                            displacement=starts._sub(pb,pa)
                            middle=max(middle,*(router._axial_turn_length_lower_bound(
                                middle,starts._dot(displacement,heading),radius,turn)
                                for heading in ((normal,travel) if turn else (normal,))))
                    weak=max(weak,pre+sa+sb+middle)
            values.append(_conservative(weak+allowance,origin,point,*(p for p in (crossing,pa,pb) if p is not None)))
        if values:
            lower[cid]=min(values)
            if limit is not None and lower[cid]>limit:
                return lower,_issue('v6_screen_all_assignments_long','V-6',(cid,holder),
                    'minimum certified in-box unfused bound over compatible exits exceeds its length limit',
                    m.IntervalBound(lower[cid],lower[cid]),limit,
                    tuple(i for k in ('unfused_battery_plus_mm','inner_wall_datum_allowance_mm') for i in inputs.rules.limits[k].inputs))
    return lower,None


def _rail_wire_permissions(world):
    """Rail tools share space only with wires removed along with their mounted body."""
    zones={}
    for key,owner in starts._rail_tool_zones(world.inputs).items():
        zones.setdefault(owner,set()).add(key)
    if not zones:
        return {}
    poses=world.placement.poses
    mounted={}
    for id,pose in poses.items():
        keys={key for rail in starts._mount_ancestors(poses,pose.mount_id) for key in zones.get(rail,())}
        if keys:
            mounted[id]=keys
    schedule=world.inputs.schedule
    permissions={}
    for id,c in schedule.conductors.items():
        a=mounted.get(schedule.landings[c.a_landing_id].instance_id)
        b=mounted.get(schedule.landings[c.b_landing_id].instance_id)
        if a or b:
            permissions[id]=a|b if a and b else a or b
    return permissions


def _effort(world, rail_permissions):
    """Search work the router spends on finding every wire a path of its own, with no other wire installed.

    Of all estimates tried this alone predicted a complete route. It is bounded search, so it ranks and
    proves nothing; a placement whose router gives up before the first path gets the whole budget.
    """
    try:
        probe=router._Router(world,_PROBE,0)
        for id,keys in rail_permissions.items():
            probe.permissions[id].update(keys)
        probe.preflight()
        if probe._place_loops(0) is None:
            probe.graph_share=_PROBE_GRAPH
            for _,plan in sorted(probe.plans.items()):
                probe.route(plan)
            return float(probe.budget.work)
    except router._Refusal:
        pass
    return float(_PROBE.max_expansions)


def _priority(world, hard, rail_permissions):
    """Estimates of routing trouble, smaller first. They order the shortlist and reject nothing.

    Solo routing effort, unfused detour, exits with no clear first bend, exits with only one, other forced
    detours, weighted length.
    """
    inputs=world.inputs
    surplus=inputs.rules.limits['straight_surplus_mm'].value or 0.
    multiple=inputs.rules.limits['bend_od_multiple'].value or 0.
    fanouts,plugs,_=starts._lead_zones(inputs)
    lead_zones=fanouts|plugs
    reserves=tuple((v,g.bounds(v)) for key,v in sorted(world.solids.items()) if v.kind=='reserve' or key in fanouts)
    boxes=tuple((v.key,v.owner,b) for v,b in (*hard,*reserves))
    unfused=detour=length=0.
    trapped=crowded=0
    for cid,c in sorted(inputs.schedule.conductors.items()):
        wire=inputs.wire_profiles.get(c.profile_id.value)
        od=0. if wire is None else (wire.od_mm.value or 0.)+(wire.od_tolerance_mm.value or 0.)
        bend=multiple*od
        ends=[]
        for id in (c.a_landing_id,c.b_landing_id):
            landing=inputs.schedule.landings[id]
            s=world.placement.assignments[id]
            t=world.terminals.get(m.TerminalRef(landing.instance_id,s.terminal_id,s.exit_option_id,s.slot))
            if t is not None:
                ends.append((t.ref.instance_id,_shift(t.point_mm,t.outward_axis,t.required_straight_mm+surplus),t.outward_axis))
        if len(ends)!=2:
            continue
        looped=any(cid in (loop.members.value or ()) for _,loop in sorted(inputs.rules.loops.items()))
        inner=[e for e in ends if inputs.schedule.instances[e[0]].role not in starts._EXTERNAL]
        for wid in c.via.value or ():
            way=inputs.rules.waypoints[wid]
            frame=world.frames.get(way.mount_instance_id)
            if frame is not None and way.local_station_mm.value is not None and len(inner)==1:
                into=frame.basis[2]
                run=max(way.straight_before_mm.value or 0.,way.straight_after_mm.value or 0.)+surplus
                inner.append((way.mount_instance_id,_shift(g.transform(frame,way.local_station_mm.value),into,run),into))
        if len(inner)!=2:
            continue
        (_,p,u),(_,q,v)=inner
        away=starts._sub(q,p)
        length+=bend/8*sum(abs(x) for x in away)
        if not looped:
            short=starts._turn_shortfall(away,u,v,bend)
            if c.role.value=='battery_positive':
                unfused+=short
            else:
                detour+=min(short,2.)*bend/15
        if starts._dot(u,v)<-.999 and dist(away,tuple(starts._dot(away,u)*x for x in u))<=_RESIDUAL:
            continue
        for owner,p,u in inner:
            if owner in inputs.rules.penetrations and looped:
                continue
            reach=2*bend+od
            around=m.Box(tuple(x-reach for x in p),tuple(x+reach for x in p))
            allowed=rail_permissions.get(cid,())
            near=[b for key,o,b in boxes if o!=owner and key not in allowed and
                  lead_zones.get(key) not in (ends[0][0],ends[1][0]) and starts._aabb_gap(around,b)<0.]
            free=0
            for axis in (*_AXES,*(tuple(-x for x in a) for a in _AXES)):
                if starts._dot(axis,u)!=0.:
                    continue
                tip=_shift(_shift(p,u,bend),axis,bend)
                sweep=m.Box(tuple(min(x,y)-od/2 for x,y in zip(p,tip)),tuple(max(x,y)+od/2 for x,y in zip(p,tip)))
                free+=not any(starts._aabb_gap(sweep,b)<0. for b in near)
            trapped+=free==0
            crowded+=free==1
    return (_effort(world,rail_permissions),float(round(unfused,3)),float(trapped),float(crowded),float(round(detour,3)),float(round(length)))


def _screen(inputs, placement, *, rank=True, collect=False):
    if placement.up_side not in inputs.enclosure.worn_frames:
        return _result(_issue('screen_mount','V-2',(placement.up_side,),'unknown worn orientation'))
    if (issue := _assignment(inputs,placement)) is not None or (issue := _mount_issues(inputs,placement)) is not None:
        return _result(issue)
    try:
        world=scene.build_scene(inputs,placement,{})
    except m.SchemaError as error:
        return _result(_issue('screen_scene_binding','V-2',('placement',),str(error)))
    if (issue := _wall_issues(world)) is not None or (issue := _cooling_issue(world)) is not None:
        return _result(issue)
    lower,unfused=_unfused(world)
    if unfused is not None and not collect:
        return _result(unfused,lower)
    problems=[] if unfused is None else [unfused]
    hard=tuple((v,g.bounds(v)) for _,v in sorted(world.solids.items()) if v.kind in (*starts._BODY,'lug','fastener','mount_seat'))
    for issue in _geometry_issues(world,hard):
        if not collect or issue.code=='screen_mount':
            return _result(issue,lower)
        problems.append(issue)
    for check,args in ((_battery_issue,(world,hard)),(_loop_issue,(world,))):
        if (issue:=check(*args)) is not None:
            if not collect:
                return _result(issue,lower)
            problems.append(issue)
    stubs=_stub_issues(world,hard)
    if collect:
        problems.extend(stubs)
    elif (issue:=next(stubs,None)) is not None:
        return _result(issue,lower)
    case=next(id for id,x in sorted(inputs.schedule.instances.items()) if x.role=='enclosure')
    mounts=starts._mounts(inputs)
    placed={id:p.mount_id for id,p in placement.poses.items()}
    seats={id:f'{owner or case}:{d.seat_id}' for id,mount in placed.items() for owner,d in (mounts[mount],)}
    if (issue := _search_access.check(world,hard,seats,starts._mated(inputs,placed),case)) is not None:
        if not collect:
            return _result(issue,lower)
        problems.append(issue)
    rail_permissions=_rail_wire_permissions(world)
    first=lambda hit: _issue('screen_first_bend','V-5',(hit.conductor_id,*hit.blocker_ids),hit.detail,point=hit.position_mm)
    if collect:
        problems.extend(first(hit) for hit in router._bend_trap_failures(world,permitted=rail_permissions))
    elif (hit:=router._bend_trap_failure(world,permitted=rail_permissions)) is not None:
        return _result(first(hit),lower)
    if problems:
        return m.ScreenResult(True,tuple(problems),lower,())
    return _result(lower=lower,priority=_priority(world,hard,rail_permissions) if rank else ())