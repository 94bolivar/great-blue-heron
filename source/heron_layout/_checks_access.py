"""State-aware reserve checks and independent service kinematics."""

from __future__ import annotations

from functools import partial
from math import atan2, fsum, hypot

from . import geometry as g, model as m
from ._checks_common import (
    ACCESS_SERVICES, BODY, HARD, RESIDUAL, Clearances, access_guests, enclosure_id, fact_refs, mount_for, mounting_datum, one_assembly,
    nut_tool, own_seat, part, part_ref, pointer, refs_of, relief_lanes, report_unknown_solids, role, settle, shared_state,
    unknown_battery_position, wall_at, wall_shell,
)
from ._checks_routes import _landed_ends, service_wire, terminal_touch, tubes

_ZERO = (0.,0.,0.)
_UP = (0.,0.,1.)
_OBSTACLES = HARD | {"external_keepout"}
_CONVERTERS = frozenset(("conv_24v","conv_9v","conv_5v"))
_FUSE_SERVICES = frozenset(("blade_pull","carrier_open","cover_remove"))


def _boxed_tubes(ctx):
    """Every resolved wire piece as (conductor ID, key, tube, bounding box)."""
    return tuple((id,i,j,f"{id}:{i}:{j}",tube,g._object_box(tube)) for id,i,j,tube in ctx.shared(tubes))


def wires(ctx,a):
    """The boxed tubes; a span whose envelope is not among them is reported."""
    rows = ctx.shared(_boxed_tubes)
    present = {key for _,_,_,key,_,_ in rows}
    for id,route in sorted(ctx.layout.routes.items()):
        for i,span in enumerate(route.spans):
            if any(f"{id}:{i}:{j}" not in present for j in range(len(span.pieces))):
                a.add("blocked",(id,span.profile_id),"routed wire envelope is unresolved")
    return rows


def _gap_steps(volume,obj):
    return g._curve_steps(obj,volume) if isinstance(obj,m.Tube) else g._volume_steps(volume,obj,inflated=True)


def _lid(ctx):
    return ctx.scene.motions.get(f"{enclosure_id(ctx)}:{ctx.inputs.enclosure.lid_motion.id}")


def _order(ctx,key):
    """The services that come before one, in order, and what is wrong with that order."""
    result,done,active,problems = [],set(),set(),[]
    def visit(id):
        if id in active:
            problems.append((id,"service order contains a cycle"))
        elif id not in done:
            s = ctx.scene.services.get(id)
            if s is None:
                problems.append((id,"service predecessor is unresolved"))
                return
            active.add(id)
            for p in s.order_after:
                visit(p)
            active.remove(id)
            done.add(id)
            result.append(id)
    s = ctx.scene.services.get(key)
    for id in s.order_after if s is not None else ():
        visit(id)
    return tuple(result),tuple(problems)


def _predecessors(ctx,key,a):
    order,problems = ctx.shared(_order,key)
    for id,message in problems:
        a.add("fail",(key,id),message)
    return order


def _is_resolved(motion):
    return motion is not None and (motion.travel_mm if motion.kind == "translate" else motion.sweep_rad) is not None


def _service_frames(ctx,service,key,a):
    frames, detached = [], set()
    if service.state == "lid_open":
        lid = _lid(ctx)
        if not _is_resolved(lid):
            a.add("blocked",key,"open-lid clearance cannot resolve lid pose")
        else:
            frames.append((frozenset(lid.moving_volume_keys),g._motion_frame(lid,1.)))
    for predecessor in _predecessors(ctx,key,a):
        definition = ctx.scene.services[predecessor]
        if definition.motion_id is None:
            continue
        motion = ctx.scene.motions.get(definition.motion_id)
        if not _is_resolved(motion):
            a.add("blocked",(key,predecessor),"previous service motion is unresolved")
            continue
        travel = None if definition.min_travel_mm is None else definition.min_travel_mm.value
        if definition.kind == "cover_remove" and motion.kind == "translate" and (
                definition.min_travel_mm is None or travel is not None and motion.travel_mm >= travel):
            detached.update(motion.moving_volume_keys)
        else:
            frames.append((frozenset(motion.moving_volume_keys),g._motion_frame(motion,1.)))
    return frames,detached


def _at_pose(volume, frames):
    for keys,frame in frames:
        if volume.key in keys:
            volume = g._move(volume,frame)
    return volume


def _with_inflation(volume,inflate):
    return m.PlacedVolume(volume.key,volume.owner,volume.kind,volume.frame,volume.solid,inflate,volume.states,volume.fact_refs)


def _reserve_bearing(ctx,reserve,obstacle,seat,service):
    """Positive reserves can touch the one face they ride with, but cannot intrude into it."""
    owner = reserve.owner
    if obstacle.owner == enclosure_id(ctx) and owner in ctx.inputs.rules.penetrations:
        wall = wall_at(ctx,owner)
        if wall_shell(ctx,wall,obstacle) and wall.inner_surface.basis.value is not None:
            normal = g._scale(wall.inner_surface.basis.value[2],-1.)
            if g._extent(reserve,normal)[0] >= g._extent(obstacle,normal)[1]-RESIDUAL:
                return normal
    if obstacle.key == seat and (service is None or service.kind != "tool"):
        frame = ctx.scene.frames.get(owner)
        if frame is not None:
            normal = frame.basis[2]
            if abs(g._extent(obstacle,normal)[1]-g._dot(frame.origin_mm,normal)) <= RESIDUAL:
                return normal
    return None


def reserve_hits(ctx,a,reserve,clearances,*,service_key=None,allowed=(),allowed_keys=(),allowed_wires=(),state=None):
    """Keep unpermitted solids and wires out, in service poses or, for a clamp, in its installed state."""
    s = ctx.scene.services.get(service_key)
    owners,excluded,frames = set(allowed),set(allowed_keys),()
    if state is None:
        owners.add(reserve.owner)
    if s is not None:
        owners |= ctx.shared(access_guests,service_key)[0]
        motion = ctx.scene.motions.get(s.motion_id)
        excluded.update(motion.moving_volume_keys if motion is not None else ())
        frames,detached = _service_frames(ctx,s,service_key,a)
        excluded.update(detached)
    reserve,seat = _at_pose(reserve,frames),own_seat(ctx,reserve.owner)
    space = g.bounds(reserve)
    def examine(key,obj,box):
        apart = g._aabb_gap(space,box)
        about = {"refs":(*reserve.fact_refs,*getattr(obj,"fact_refs",())),"point":reserve.frame.origin_mm}
        if isinstance(obj,m.PlacedVolume):
            if key == seat and _tool_seat_contact(ctx,s,reserve,obj):
                return
            normal = _reserve_bearing(ctx,reserve,obj,seat,s) if apart <= 0. else None
            if normal is not None:
                gap = g._extent(reserve,normal)[0]-g._extent(obj,normal)[1]
                if abs(gap) <= RESIDUAL:
                    return
                if gap > RESIDUAL:
                    component = next((i for i,axis in enumerate(obj.frame.basis) if hypot(*g._cross(axis,normal)) <= RESIDUAL),None)
                    if component is not None:
                        obj = _with_inflation(obj,tuple(0. if i == component else t for i,t in enumerate(obj.inflate_mm)))
                clearances.fixed(_gap_steps(reserve,obj),(reserve.key,key),**about)
                return
        if key == seat:
            clearances.fixed(_gap_steps(reserve,obj),(reserve.key,key),**about)
        elif apart > 0.:
            clearances.far(apart,partial(_gap_steps,reserve,obj),(reserve.key,key),**about)
        else:
            clearances.check(_gap_steps(reserve,obj),(reserve.key,key),**about)

    state = s.state if s is not None else state
    for obj in ctx.scene.solids.values():
        # Something real or worn is in the way whoever it belongs to.
        if obj.kind in _OBSTACLES and (obj.owner not in owners or obj.kind == "external_keepout") and obj.key not in excluded and (
                shared_state(reserve,obj) if state is None else state in obj.states):
            current = _at_pose(obj,frames)
            examine(obj.key,current,g.bounds(current))
    for id,si,i,key,tube,box in wires(ctx,a):
        if id in allowed_wires or s is not None and service_wire(ctx,service_key,id,si,i):
            continue
        if not terminal_touch(ctx,ctx.layout.routes[id].spans[si],i,reserve):
            examine(key,tube,box)


def _reserve_clearances(a,code="service_gap"):
    return Clearances(a,0.,"clearance of a service reserve",code)


def _named_reserves(ctx):
    service = {r:key for key,s in ctx.scene.services.items() for r in s.reserve_ids}
    loop = {f"{x.gland_id}:{x.reserve_id}" for x in ctx.inputs.rules.loops.values()}
    hand = {h.reserve_id for h in ctx.inputs.enclosure.hand_offs.values()}
    return service,loop,hand


def reserved_volumes(ctx,a):
    report_unknown_solids(ctx,a,HARD)
    service,loop,hand = _named_reserves(ctx)
    clearances = _reserve_clearances(a)
    for key,members in sorted(ctx.shared(relief_lanes).items()):
        v = ctx.scene.solids.get(key)
        if v is None:
            a.add("blocked",key,"declared relief lane geometry is unknown")
        else:
            reserve_hits(ctx,a,v,clearances,allowed_wires=members)
    for key,owner in sorted(service.items()):
        if key not in ctx.scene.solids and ctx.scene.services[owner].kind not in ACCESS_SERVICES | {"tool"}:
            a.add("blocked",key,"required service reserve is unresolved")
    for key,v in ctx.scene.solids.items():
        if v.kind != "reserve" or key in loop or key in hand:
            continue
        owner = service.get(key)
        sv = ctx.scene.services.get(owner)
        if sv is not None and sv.kind in ACCESS_SERVICES | {"tool"}:
            continue
        f = ctx.inputs.rules.thermal.reserve_occupant_ids.get(key)
        allowed = a.fact(f,"rules.json#"+pointer("thermal","reserve_occupant_ids",key),key) if f is not None else ()
        # The owner exception is exact; children do not inherit it.
        reserve_hits(ctx,a,v,clearances,service_key=owner,allowed=allowed or ())
    clearances.report()


def _hand_off_permissions(ctx,id):
    """The wires scheduled to a hand-off station and the solids of the terminals they end on."""
    allowed_wires,allowed_keys = set(),{f"{id}:hand-off-envelope"}
    for cid,c in ctx.inputs.schedule.conductors.items():
        for landing in (c.a_landing_id,c.b_landing_id):
            definition = ctx.inputs.schedule.landings.get(landing)
            if definition is None or definition.instance_id != id:
                continue
            allowed_wires.add(cid)
            selection = ctx.layout.placement.assignments.get(landing)
            terminal = None if selection is None else ctx.scene.terminals.get(
                m.TerminalRef(id,selection.terminal_id,selection.exit_option_id,selection.slot))
            if terminal is not None:
                allowed_keys.update(terminal.volume_keys)
    return allowed_wires,allowed_keys


def external_zones(ctx,a):
    report_unknown_solids(ctx,a,HARD,exterior=True)
    clearances = _reserve_clearances(a)
    for id,h in sorted(ctx.inputs.enclosure.hand_offs.items()):
        hp = "parts.json#"+pointer("enclosure","hand_offs",id)
        if id not in ctx.scene.frames:
            a.add("blocked",id,"hand-off position and reserve station are both unknown",refs=fact_refs(h.position_mm,hp+"/position_mm"))
        elif h.position_mm.value is None:
            a.add("provisional",id,"hand-off point, not the measured position",refs=fact_refs(h.position_mm,hp+"/position_mm"),
                  point=ctx.scene.frames[id].origin_mm)
        if h.release_travel_mm is not None:
            a.fact(h.release_travel_mm,hp+"/release_travel_mm",id,label="battery-release travel",null="provisional")
        reserve = ctx.scene.solids.get(h.reserve_id)
        if reserve is None:
            if h.position_mm.value is not None:
                a.add("blocked",(id,h.reserve_id),"hand-off access corridor is unknown")
            continue
        allowed_wires,allowed_keys = _hand_off_permissions(ctx,id)
        reserve_hits(ctx,a,reserve,clearances,allowed_keys=allowed_keys,allowed_wires=allowed_wires)
    for key,s in sorted(ctx.scene.services.items()):
        if s.kind not in ACCESS_SERVICES:
            continue
        for rid in s.reserve_ids:
            r = ctx.scene.solids.get(rid)
            if r is None:
                owner = key.partition(":")[0]
                if unknown_battery_position(ctx,owner):
                    path = "parts.json#"+pointer("enclosure","fixed_poses",owner,"frame","origin_mm")
                    a.add("provisional",(owner,rid),"position unknown; external service reserve unchecked",refs=(path,),code="worn_unknown")
                else:
                    a.add("blocked",(owner,rid),"external service reserve is unknown")
            else:
                reserve_hits(ctx,a,r,clearances,service_key=key)
    clearances.report()


def battery_mount(ctx,a):
    report_unknown_solids(ctx,a,(),exterior=True)
    worn = ctx.inputs.enclosure.worn_frames.get(ctx.layout.placement.up_side)
    if worn is None or worn.basis.value is None:
        a.add("blocked","battery","worn vertical is unknown")
        return
    up = worn.basis.value[1]
    body = [v for v in ctx.scene.solids.values() if role(ctx,v.owner)=="battery" and v.kind in BODY]
    converters = [v for v in ctx.scene.solids.values() if role(ctx,v.owner) in _CONVERTERS and v.kind=="body"]
    for id,x in sorted(ctx.inputs.schedule.instances.items()):
        declared = {f"{id}:{v.id}" for v in part(ctx,id).volumes if v.kind == "body"} if x.role in _CONVERTERS else ()
        for key in sorted(set(declared)-{v.key for v in converters}):
            a.add("blocked",key,"converter body geometry is unknown")
    if not body:
        adapter = next((id for id,x in ctx.inputs.schedule.instances.items() if x.role=="battery_adapter"),None)
        frame = ctx.scene.frames.get(adapter)
        if frame is None:
            a.add("blocked","battery","battery body and hand-off position are unknown")
            return
        refs = ctx.scene.provenance[pointer("frames",adapter)].fact_refs
        a.add("provisional",adapter,"battery envelope unknown; using the hand-off point",refs=refs,point=frame.origin_mm)
        body = [m.PlacedVolume(adapter,adapter,"body",m.Frame(frame.origin_mm,g._AXES),m.Box(_ZERO,_ZERO),_ZERO,(),refs)]
    outside = Clearances(a,0.,"battery outside the enclosure",strict=True)
    for v in body:
        for cell in ctx.scene.free_cells:
            outside.check(g._volume_steps(v,cell,inflated=True),(v.key,cell.key),refs=refs_of(v,cell),point=v.frame.origin_mm)
        for converter in converters:
            a.lower(g._extent(converter,up)[0]-g._extent(v,up)[1],0.,(v.key,converter.key),"battery below converter",strict=True,
                    refs=refs_of(v,converter),point=v.frame.origin_mm)
    outside.report()


def _rim_height(ctx):
    keys = {f"{enclosure_id(ctx)}:{v.id}" for v in ctx.inputs.enclosure.base_free_cells}
    cells = [v for v in ctx.scene.free_cells if v.key in keys]
    return max(g._extent(v,_UP)[1] for v in cells) if cells and len(cells) == len(keys) else None


def _approach(ctx,a,ids,service,column,axis,refs):
    """Whether a tool has a way in at all; a driver from above needs its column up to the open rim (K20)."""
    owner = column.owner
    wall_fitting = owner in ctx.inputs.rules.penetrations and wall_at(ctx,owner) is not None
    if service.clear_to == "exterior" and not wall_fitting:
        a.add("fail",(*ids,column.key),"exterior tool clearance is only for a fitting posed on a wall",refs=refs)
    if (service.clear_to == "datum" and role(ctx,owner) not in ("enclosure","mount_rail") and
            owner not in ctx.layout.splices and not wall_fitting):
        a.add("fail",(*ids,column.key),"datum tool clearance is only for enclosure or rail screws, wall fittings or splice crimps",refs=refs)
    if axis is None:
        return
    if axis == _ZERO:
        a.add("fail",ids,"tool approach has no axis",refs=refs)
        return
    if service.clear_to == "rim":
        rim,top = _rim_height(ctx),g._extent(column,_UP)[1]
        if axis[2] <= 0.:
            a.add("fail",column.key,"tool axis does not approach toward the rim",refs=column.fact_refs)
        elif rim is None:
            a.add("blocked",column.key,"rim height is unknown")
        else:
            short = top < rim-RESIDUAL
            a.add("fail" if short else "pass",column.key,"tool column stops below the rim" if short else "tool column up to the rim certified",
                  observed=m.IntervalBound(top,top),limit=rim,unit="mm",refs=column.fact_refs,point=column.frame.origin_mm)


def _tool_hole(definition,local):
    return next(((i,h) for i,h in enumerate(definition.holes) if local in (h.id,h.fastener_id)),None) if definition is not None else None


def _tool_seat_contact(ctx, service, column, seat):
    """The mounting face moves with its fastener, but a tool cannot penetrate that face."""
    if service is None or service.kind != "tool" or seat.kind != "mount_seat":
        return False
    owner = column.owner
    host,_,target = service.target_id.partition(":")
    match = _tool_hole(part(ctx,owner),target) if host == owner else None
    datum = mounting_datum(ctx,owner,seat,match[1]) if match is not None else None
    axis = None if service.axis is None else service.axis.value
    if datum is None or axis is None:
        return False
    point, normal = datum
    return g._dot(axis,normal) > 0. and g._extent(column,normal)[0] >= g._dot(point,normal)-RESIDUAL


def _tool_target(ctx,a,k,service,column,*,reach=True):
    """A column must start at its target and stand on a screw's known axis."""
    owner = column.owner
    target_id = service.target_id
    target = ctx.scene.solids.get(target_id)
    fitting_nut = nut_tool(ctx,owner,service)
    refs = column.fact_refs
    definition,frame = part(ctx,owner),ctx.scene.frames.get(owner)
    local = target_id.removeprefix(owner+":")
    terminal,point,hole_axis = None,None,None
    if definition is not None and frame is not None and local != target_id:
        match = next(((i,t) for i,t in enumerate(definition.terminals) if t.id == local),None)
        field,datum = "terminals","contact_mm"
        if match is not None:
            _,terminal = match
        else:
            match,field,datum = _tool_hole(definition,local),"holes","centre_mm"
        if match is not None:
            i,record = match
            fact = getattr(record,datum)
            if fact.value is not None:
                point = g.transform(frame,fact.value)
                refs = (*refs,*fact_refs(fact,part_ref(definition.id,field,i,datum)))
                if field == "holes":
                    path = part_ref(definition.id,field,i,"axis")
                    documented = a.fact(record.axis,path,(k,column.key))
                    if documented is not None:
                        hole_axis = g._unit(g._rotate(frame,documented))
                        refs = (*refs,*fact_refs(record.axis,path))
    fastener = target is not None and target.owner == owner and target.kind == "fastener"
    if point is None and fastener:
        point = _solid_centre(target)
    axis = None if service.axis is None else service.axis.value
    if point is not None and axis is not None and axis != _ZERO:
        _tool_column(a,(k,),column,axis,point,refs,hole_axis)
    if not reach:
        return
    if fitting_nut and (target is None or target.kind == "cutout"):
        targets = [v for v in ctx.scene.solids.values() if v.owner == owner and v.kind in HARD]
    else:
        targets = [target] if target is not None and target.owner == owner and target.kind in HARD else []
    bounds = [settle(g._volume_steps(column,v,inflated=False),RESIDUAL,strict=True) for v in targets]
    if not targets and terminal is not None:
        keys = {f"{owner}:{id}" for opt in terminal.options for id in opt.occupied_volume_ids}
        targets.extend(v for v in ctx.scene.solids.values() if v.owner == owner and v.kind in HARD and v.key in keys)
        bounds.extend(settle(g._volume_steps(column,v,inflated=False),RESIDUAL,strict=True) for v in targets)
    if not targets and point is not None:
        bounds.append(g._point_solid(column,point,False))
    if not bounds:
        a.add("blocked",(k,column.key,target_id),"tool target geometry is unknown",refs=refs)
    elif min(b.hi for b in bounds) > RESIDUAL:
        if (terminal is not None or fastener) and point is not None and axis is not None and axis != _ZERO:
            # A through-hole may be at the mounting face instead of at the screw head.
            screw = _solid_centre(target) if fastener else point
            if _recessed_screw(ctx,owner,column,axis,screw):
                return
        gap = m.IntervalBound(min(b.lo for b in bounds),min(b.hi for b in bounds))
        a.add("fail" if gap.lo > RESIDUAL else "blocked",(k,column.key,target_id),"tool column does not reach its screw",
              observed=gap,limit=0.,unit="mm",refs=(*refs,*refs_of(*targets)))


def _solid_centre(volume):
    if isinstance(volume.solid,m.Cylinder):
        return g.transform(volume.frame,g._scale(g._add(volume.solid.a_mm,volume.solid.b_mm),.5))
    if isinstance(volume.solid,m.Box):
        return g.transform(volume.frame,g._scale(g._add(volume.solid.lo_mm,volume.solid.hi_mm),.5))
    return tuple(fsum(g._extent(volume,d))/2 for d in g._AXES)


def _column_axis(column,axis):
    """Inward end and direction of the drawn centreline, oriented for the declared approach."""
    if isinstance(column.solid,m.Cylinder):
        a,b = (g.transform(column.frame,p) for p in (column.solid.a_mm,column.solid.b_mm))
        if g._dot(g._sub(b,a),axis) < 0.:
            a,b = b,a
        return a,g._unit(g._sub(b,a))
    unit = g._unit(axis)
    centre = _solid_centre(column)
    start = g._add(centre,g._scale(unit,g._extent(column,unit)[0]-g._dot(centre,unit)))
    return start,unit


def _recessed_screw(ctx,owner,column,axis,target):
    """A screw backed by the housing can be reached through the maker's opening at the tool's inner axis end."""
    start,_ = _column_axis(column,axis)
    if g._point_solid(column,start,False).hi > RESIDUAL:
        return False
    return any(v.owner == owner and v.kind == "body" and g._point_solid(v,target,False).hi < 0. and
               g._point_solid(v,start,False).hi <= RESIDUAL for v in ctx.scene.solids.values())


def _tool_column(a,ids,column,axis,centre,refs,hole_axis):
    start,unit = _column_axis(column,axis)
    if hole_axis is not None:
        angle = atan2(hypot(*g._cross(unit,hole_axis)),abs(g._dot(unit,hole_axis)))
        if angle > RESIDUAL:
            a.add("fail",(*ids,column.key),"tool column does not follow the mounting hole axis",observed=angle,limit=0.,unit="rad",
                  refs=refs,point=centre)
    gap = hypot(*g._cross(g._sub(centre,start),unit))
    if gap > RESIDUAL:
        a.add("fail",(*ids,column.key),"tool column misses the fastener axis",observed=gap,limit=0.,unit="mm",refs=refs,point=centre)


def tool_paths(ctx,a):
    tools = {k:s for k,s in ctx.scene.services.items() if s.kind == "tool"}
    report_unknown_solids(ctx,a,HARD,exterior=any(s.clear_to == "exterior" for s in tools.values()))
    clearances,columns,unchecked = Clearances(a,0.,"clearance of a tool column","tool_gap"),set(),set()
    for id in sorted(ctx.inputs.schedule.instances):
        p = part(ctx,id)
        for i,h in enumerate(p.holes if p is not None else ()):
            if h.fastener_id is None and id in ctx.inputs.rules.penetrations or h.pilot_only.value is True:
                continue
            ids = (id,h.id)
            refs = (part_ref(p.id,"holes",i,"centre_mm"),part_ref(p.id,"holes",i,"diameter_mm"))
            key = f"{id}:{h.fastener_id or h.id}"
            services = {k:s for k,s in tools.items() if s.target_id == key}
            centre,diameter = h.centre_mm.value,h.diameter_mm.value
            if centre is None or diameter is None:
                a.add("blocked" if id in ctx.inputs.rules.penetrations else "provisional",ids,"fastener unknown and unchecked",refs=refs)
                if centre is None:
                    unchecked.update(k for k,s in tools.items() if s.target_id in (key,f"{id}:{h.id}"))
                    continue
            if not services or (diameter is not None and h.fastener_id is not None and key not in ctx.scene.solids):
                a.add("fail",ids,"known fastener has no tool column",refs=refs)
            elif h.fastener_id is None and diameter is not None:
                a.add("provisional",ids,"fastener envelope unknown and unchecked",refs=refs)
            columns.update(services)
            frame = ctx.scene.frames.get(id)
            for k,s in services.items():
                axis = None if s.axis is None else s.axis.value
                if axis is None or frame is None:
                    a.add("blocked",ids,"tool axis is unknown",refs=refs)
                if not s.reserve_ids:
                    a.add("fail",(*ids,k),"required service reserve is missing",refs=refs)
                for r in s.reserve_ids:
                    column = ctx.scene.solids.get(r)
                    if column is None:
                        a.add("fail",(*ids,r),"known fastener has no tool column",refs=refs)
                        continue
                    _approach(ctx,a,ids,s,column,axis,refs)
                    _tool_target(ctx,a,k,s,column)
                    reserve_hits(ctx,a,column,clearances,service_key=k)
    # Terminal screws and the nuts of wall fittings are no holes, but their tools need the space all the same.
    for k,s in sorted(tools.items()):
        if k in columns:
            continue
        axis,refs = None if s.axis is None else s.axis.value,(pointer("services",k),)
        if axis is None and k not in unchecked:
            a.add("blocked",k,"tool axis is unknown",refs=refs)
        if not s.reserve_ids:
            a.add("fail",k,"required service reserve is missing")
        for r in s.reserve_ids:
            column = ctx.scene.solids.get(r)
            if column is not None:
                _approach(ctx,a,(k,),s,column,axis,refs)
                _tool_target(ctx,a,k,s,column,reach=k not in unchecked)
                reserve_hits(ctx,a,column,clearances,service_key=k)
            elif k not in unchecked:
                a.add("blocked",(k,r),"tool space is unknown")
    clearances.report()


def _open_hinge_separation(moving,obstacle,motion):
    """Prove that a lid lifting on a horizontal hinge leaves everything below the hinge line.

    Through [0,90] degrees both the cosine and the sine coefficient of the height of each moving point stay nonnegative.
    """
    if motion.kind != "hinge" or not 0.<=motion.sweep_rad<=1.5707963267948966 or motion.axis not in (
            (1.,0.,0.),(-1.,0.,0.),(0.,1.,0.),(0.,-1.,0.)):
        return False
    z = motion.origin_mm[2]
    if obstacle.hi_mm[2] > z or moving.lo_mm[2] < z:
        return False
    slope = (-motion.axis[1],motion.axis[0],0.)
    minimum = fsum(n*(moving.lo_mm[i] if n>=0 else moving.hi_mm[i]) for i,n in enumerate(slope))
    return minimum >= g._dot(slope,motion.origin_mm)


def _leaves_seat(ctx,mover,obstacle,motion):
    """Whether a part only slides along or away from the seat it rests on."""
    if motion.kind != "translate" or own_seat(ctx,mover.owner) != obstacle.key:
        return False
    normal = ctx.scene.frames[mover.owner].basis[2]
    travel = g._dot(g._unit(motion.axis),normal)*motion.travel_mm
    return travel >= -RESIDUAL and g._extent(mover,normal)[0] >= g._extent(obstacle,normal)[1]-RESIDUAL


def sweep(ctx,a,moving,motion,obstacles,label,clearances,*,seat_release=None):
    """Certify a continuous stroke of solids past still obstacles; payout can require a stricter seat release."""
    if not moving:
        a.add("blocked",label,"moving service geometry is unknown")
        return
    if not _is_resolved(motion):
        a.add("blocked",label,"service travel or sweep is unknown")
        return
    if motion.axis == _ZERO:
        a.add("fail",label,"service motion has no axis",refs=motion.fact_refs)
        return
    for obj in moving:
        around,box,seat = g._swept_box(obj,motion),g.bounds(obj),own_seat(ctx,obj.owner)
        for key,obstacle,space in obstacles:
            apart = g._aabb_gap(around,space)
            steps = partial(g._sweep_steps,obj,motion,obstacle)
            about = {"refs":motion.fact_refs,"point":obj.frame.origin_mm}
            # A part's own remaining solids and its own seat are where they are in every layout.
            fixed = isinstance(obstacle,m.PlacedVolume) and (obstacle.owner == obj.owner or key == seat)
            if apart > 0.:
                if not fixed:
                    clearances.far(apart,steps,(label,key),**about)
            elif not _open_hinge_separation(box,space,motion):
                if fixed and (seat_release or _leaves_seat)(ctx,obj,obstacle,motion):
                    continue
                (clearances.fixed if fixed else clearances.check)(steps(),(label,key),**about)


def _service_checks(ctx,a,kinds):
    report_unknown_solids(ctx,a,HARD)
    reserves,strokes = _reserve_clearances(a),Clearances(a,0.,"moving service clearance","service_gap")
    for key,s in sorted(ctx.scene.services.items()):
        if s.kind not in kinds:
            continue
        frames,detached = _service_frames(ctx,s,key,a)
        travel = None if s.min_travel_mm is None else s.min_travel_mm.value
        if s.min_travel_mm is not None and travel is None:
            a.add("provisional" if s.kind == "battery_release" else "blocked",key,"reserve is clear; actual travel unknown",
                  refs=(pointer("services",key),))
        if not s.reserve_ids:
            a.add("fail",key,"required service reserve is missing")
        for rid in s.reserve_ids:
            v = ctx.scene.solids.get(rid)
            if v is None:
                a.add("blocked",(key,rid),"service reserve solid is unknown")
            else:
                reserve_hits(ctx,a,v,reserves,service_key=key)
        if s.motion_id is not None:
            _service_stroke(ctx,a,key,s,travel,frames,detached,strokes)
    reserves.report()
    strokes.report()


def _unplug_wires(ctx,a,key,service,motion,moving):
    if service.kind not in ("nano_unplug","dt_withdrawal") or motion.kind != "translate" or motion.travel_mm is None:
        return set()
    pulled = {v.key for v in moving}
    bodies = {v.owner for v in moving if v.kind == "body"} if service.kind == "dt_withdrawal" else ()
    guests = set()
    for cid in sorted(ctx.layout.routes):
        spans = {si for ref,si,_,_ in ctx.shared(_landed_ends,cid)
                 if ref.instance_id in bodies or not pulled.isdisjoint(ctx.scene.terminals[ref].volume_keys)}
        if spans:
            refs = (*motion.fact_refs,"layout.json#"+pointer("routes",cid))
            a.add("provisional",(key,cid),f"own cable must follow {motion.travel_mm:g} mm, slack not checked",
                  observed=motion.travel_mm,unit="mm",refs=refs,code="unplug_cable_slack")
            guests.update((cid,si) for si in spans)
    return guests


def _service_stroke(ctx,a,key,service,travel,frames,detached,clearances):
    motion = ctx.scene.motions.get(service.motion_id)
    if motion is None:
        a.add("blocked",key,"required service motion is unresolved")
        return
    if travel is not None and motion.kind=="translate" and motion.travel_mm is not None and motion.travel_mm < travel:
        a.add("fail",key,"modelled service travel does not reach the required withdrawal",observed=motion.travel_mm,limit=travel,
              refs=motion.fact_refs,unit="mm")
    moved_keys = set(motion.moving_volume_keys)
    for missing in sorted(moved_keys-set(ctx.scene.solids)):
        a.add("blocked",(key,missing),"moving service geometry is unknown")
    if moved_keys & detached:
        a.add("fail",key,"service attempts to move a previously detached cover",refs=motion.fact_refs)
        return
    moving = [_at_pose(ctx.scene.solids[x],frames) for x in motion.moving_volume_keys if x in ctx.scene.solids]
    for keys,frame in frames:
        if moved_keys <= keys:
            motion = m.ResolvedMotion(motion.kind,motion.moving_volume_keys,g.transform(frame,motion.origin_mm),
                                      g._rotate(frame,motion.axis),motion.travel_mm,motion.sweep_rad,motion.fact_refs)
        elif moved_keys & keys:
            a.add("blocked",key,"ordered operations separate the members of the moving assembly",refs=motion.fact_refs)
    # Only the housing this item already touches may stand in for an unmodelled opening (K17).
    removed = {v for keys,_ in frames for v in keys}
    removed.update(ctx.scene.services[k].target_id for k in _predecessors(ctx,key,a))
    still = [(_at_pose(v,frames),v.key) for v in ctx.scene.solids.values()
             if v.kind in _OBSTACLES and v.key not in moved_keys and v.key not in detached and service.state in v.states]
    boxed = [(k,v,g.bounds(v)) for v,k in still]
    guests = _unplug_wires(ctx,a,key,service,motion,moving)
    wire_obstacles = [(k,tube,box) for cid,si,_,k,tube,box in wires(ctx,a) if (cid,si) not in guests]
    if not moving:
        sweep(ctx,a,moving,motion,[],key,clearances)
    for item in moving:
        initial = g.bounds(item)
        own,obstacles = [],[]
        for k,v,box in boxed:
            housing = (k not in removed and v.kind != "external_keepout" and
                       (v.owner == item.owner or one_assembly(ctx,v.owner,item.owner)))
            if (housing and g._aabb_gap(initial,box) <= RESIDUAL and
                    settle(g._volume_steps(item,v,inflated=False),RESIDUAL,strict=True).hi <= RESIDUAL):
                own.append(k)
            else:
                obstacles.append((k,v,box))
        if own:
            a.add("pass",(key,*sorted(own)),"service stroke certified against everything else; own housing not modelled",refs=motion.fact_refs)
        sweep(ctx,a,(item,),motion,(*obstacles,*wire_obstacles),key,clearances)


def fuse_service(ctx,a):
    present = {s.kind for s in ctx.scene.services.values()}
    for kind in sorted(_FUSE_SERVICES-present):
        a.add("fail",kind,"required fuse service operation is missing")
    for key,s in ctx.scene.services.items():
        if s.kind not in ("blade_pull","carrier_open"):
            continue
        owner = key.split(":",1)[0]
        parent,_ = mount_for(ctx,owner)
        prior = _predecessors(ctx,key,a)
        for precursor,definition in ctx.scene.services.items():
            if (definition.kind=="cover_remove" and precursor.startswith(owner+":") or
                    s.kind=="blade_pull" and definition.kind=="carrier_open" and parent is not None and precursor.startswith(parent+":")) and precursor not in prior:
                a.add("fail",(key,precursor),"fuse withdrawal is ordered before its cover or carrier clearance")
    _service_checks(ctx,a,_FUSE_SERVICES)


def nano_service(ctx,a):
    for id,i in sorted(ctx.inputs.schedule.instances.items()):
        if i.role!="nano":
            continue
        by_kind = {s.kind:k for k,s in ctx.scene.services.items() if k.startswith(id+":")}
        for kind in ("nano_unplug","nano_lift","antenna"):
            if kind not in by_kind:
                a.add("fail",(id,kind),"required Nano service reserve is missing")
        if "nano_unplug" in by_kind and "nano_lift" in by_kind and by_kind["nano_unplug"] not in _predecessors(ctx,by_kind["nano_lift"],a):
            a.add("fail",id,"Nano must be unplugged before lifting")
        for cid,c in ctx.inputs.schedule.conductors.items():
            if c.role.value!="usb" or not any(ctx.inputs.schedule.landings.get(l) is not None and ctx.inputs.schedule.landings[l].instance_id==id
                                              for l in (c.a_landing_id,c.b_landing_id)):
                continue
            r = ctx.layout.routes.get(cid)
            if r is None or len(r.spans)!=1 or r.splice_ids:
                a.add("fail",(id,cid),"Nano USB lead must be routed as one span without splices",refs=("layout.json#"+pointer("routes",cid),))
    _service_checks(ctx,a,{"nano_unplug","nano_lift","antenna"})


def sd_service(ctx,a):
    if not any(s.kind=="sd_extract" for s in ctx.scene.services.values()):
        a.add("fail","sd_extract","SD extraction reserve is missing")
    _service_checks(ctx,a,{"sd_extract"})


def lvd_service(ctx,a):
    if not any(s.kind=="lvd_adjust" for s in ctx.scene.services.values()):
        a.add("fail","lvd_adjust","LVD DIP access reserve is missing")
    _service_checks(ctx,a,{"lvd_adjust"})


def lid_service(ctx,a):
    report_unknown_solids(ctx,a,HARD,exterior=True)
    lid = _lid(ctx)
    if lid is None:
        a.add("blocked","lid","lid motion is unresolved")
        return
    keys = set(lid.moving_volume_keys)
    for missing in sorted(keys-set(ctx.scene.solids)):
        a.add("blocked",("lid",missing),"moving service geometry is unknown")
    case = enclosure_id(ctx)
    body,installed,base,obstacles = [],[],[],[]
    for v in ctx.scene.solids.values():
        own = v.owner == case and v.kind in HARD
        if v.key in keys:
            (body if own else installed).append(v)
        elif v.kind in _OBSTACLES:
            (base if own else obstacles).append((v.key,v,g.bounds(v)))
    obstacles.extend((k,tube,box) for _,_,_,k,tube,box in wires(ctx,a))
    clearances = Clearances(a,0.,"moving service clearance","service_gap")
    if body:
        sweep(ctx,a,body,lid,obstacles,"lid-swing",clearances)
    if installed or not body:
        sweep(ctx,a,installed,lid,(*obstacles,*base) if base else obstacles,"lid-swing",clearances)
    clearances.report()
