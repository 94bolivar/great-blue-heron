"""Analytic paths and placement footprints for the unswitched battery feed."""
from __future__ import annotations

from dataclasses import dataclass, replace
from itertools import chain, islice, product
from math import ceil, cos, dist, floor, hypot, inf, pi, sin

from . import holds, model as m
from .geometry import bounds, compose, length, point, tangent, transform
from .scene import build_scene
from ._route_clearance import AXES, ZERO, add, box_far, cross, dot, local, scale, shifted, sub, support
from ._route_plan import _Refusal, _passage, _port, _terminal, _wire_size
from ._route_search import EPS, Port, direct, fillet, join


@dataclass(frozen=True, slots=True)
class BatteryChoice:
    up_side: m.ID
    poses: tuple[tuple[m.ID,m.Pose], ...]
    assignments: tuple[tuple[m.ID,m.Selection], ...]
    swept: tuple[tuple[m.ID,m.Box], ...]
    routes: tuple[m.Route, ...]
    margin_mm: float
    return_prefix: tuple[m.Piece, ...]


@dataclass(frozen=True, slots=True)
class _Group:
    plus: m.ID
    ret: m.ID
    gland: m.ID
    rail: m.ID
    holder: m.ID
    fuse: m.ID
    receiver: m.ID
    plus_via: m.ID
    ret_via: m.ID
    plus_out: m.ID
    plus_in: m.ID
    ret_out: m.ID


def _group(inputs):
    s,r = inputs.schedule,inputs.rules
    positives = [c for c in s.conductors.values() if c.role.value == 'battery_positive']
    if len(positives) != 1 or not positives[0].via.value or len(positives[0].via.value) != 1:
        return None
    p = positives[0]
    plus_via, = p.via.value
    gland = r.waypoints[plus_via].mount_instance_id
    if s.instances[gland].role != 'gland_bat':
        return None
    holder,fuse = r.protection.main_holder_instance_id,r.protection.main_fuse_instance_id
    a,b = (s.landings[k] for k in (p.a_landing_id,p.b_landing_id))
    if b.instance_id != holder:
        a,b = b,a
    if b.instance_id != holder or a.instance_id not in inputs.enclosure.hand_offs:
        return None
    rails = s.instances[holder].mount_ids.value or ()
    owners = {k.partition(':')[0] for k in rails}
    if len(owners) != 1 or not owners <= s.instances.keys():
        return None
    for c in sorted(s.conductors.values(),key=lambda c:c.id):
        via = c.via.value
        if c.role.value != 'return' or not via or len(via) != 1 or r.waypoints[via[0]].mount_instance_id != gland:
            continue
        ends = (s.landings[c.a_landing_id],s.landings[c.b_landing_id])
        outside = next((e for e in ends if e.instance_id == a.instance_id),None)
        if outside is not None:
            return _Group(p.id,c.id,gland,next(iter(owners)),holder,fuse,a.instance_id,plus_via,via[0],a.id,b.id,outside.id)
    return None


def pair_ids(inputs):
    g = _group(inputs)
    return (g.plus,g.ret) if g else (None,None)


def short_corners(a,b,radius):
    delta = sub(b.point,a.point)
    # The straight distances to the virtual corners are free parameters. The
    # middle heading follows exactly from them, including out-of-plane offsets.
    def runs(p,q,d):
        along = dot(d,p.axis)
        other = q.relief if dot(p.axis,q.axis) < -1+EPS else 0.
        return sorted({p.relief+s*radius for s in (.002,.15,.32,.55,.8,1.002,1.25,1.5,2.)} |
                      {v for v in (along-other-radius,along-other,along-other+radius) if v > p.relief})
    for x,y in product(runs(a,b,delta),runs(b,a,scale(delta,-1.))):
        yield a.point,shifted(a.point,a.axis,x),shifted(b.point,b.axis,y),b.point


def analytic_paths(a,b,radius,turn,limit=inf):
    """One or two tangential bends, with a true length cap, not a vertex-polyline cap."""
    if dist(a.point,b.point) > limit:
        return
    seen = set()
    for corners in chain(direct(a,b,radius,turn),short_corners(a,b,radius)):
        path = fillet(corners,a,b,radius,turn)
        if path and path not in seen and sum(map(length,path))<=limit:
            seen.add(path)
            yield path


def slant_prefixes(prefix: tuple[m.Piece,...], target: m.Vec3, max_turn: float):
    """Fan out from the same gland straight without committing to the reserved quarter turn."""
    arc = prefix[-1]
    if not isinstance(arc,m.Arc):
        return
    start = point(arc,0.)
    axis, normal, radius = arc.tangent0,scale(arc.radial0,-1.),arc.radius_mm
    cross_axis = cross(axis,normal)
    variants = []
    for i,j in product(range(24),range(2,7)):
        azimuth,sweep = i*pi/12,j*pi/12
        if sweep > max_turn or i==0 and sweep==arc.sweep_rad:
            continue
        side = add(scale(normal,cos(azimuth)),scale(cross_axis,sin(azimuth)))
        turn = m.Arc(shifted(start,side,radius),scale(side,-1.),axis,radius,sweep)
        toward = sub(target,point(turn,1.))
        # Rank the actual exit heading, not the virtual corner normal.
        alignment = dot(tangent(turn,1.),toward)/max(EPS,hypot(*toward))
        variants.append((-alignment,j,i,turn))
    for _,_,_,turn in sorted(variants):
        yield (*prefix[:-1],turn)


def _partial(inputs,g):
    keep = {g.gland,g.rail,g.holder,g.fuse,g.receiver,*inputs.enclosure.fixed_poses}
    s,r = inputs.schedule,inputs.rules
    conductors = {k:s.conductors[k] for k in (g.plus,g.ret)}
    landings = {k:s.landings[k] for c in conductors.values() for k in (c.a_landing_id,c.b_landing_id)}
    enc = inputs.enclosure
    return replace(inputs,
        enclosure=replace(enc,worn_keepouts=tuple(v for v in enc.worn_keepouts if v.owner_id in keep)),
        schedule=replace(s,instances={k:v for k,v in s.instances.items() if k in keep},
                         conductors=conductors,landings=landings,branches={},dt_assemblies={},fixed_connections=()),
        rules=replace(r,bundles={k:b for k,b in r.bundles.items() if b.mount_instance_id == g.gland},loops={}))


def _boxes(cid,pieces,radius,normal,boundary):
    for piece in pieces:
        if isinstance(piece,m.Straight):
            a,b = piece.a_mm,piece.b_mm
            x,y = dot(a,normal)-boundary,dot(b,normal)-boundary
            if max(x,y) <= 0.:
                continue
            if min(x,y) < 0.:
                crossing = point(piece,x/(x-y))
                piece = m.Straight(crossing,b) if x < 0. else m.Straight(a,crossing)
            parts = (piece,)
        else:
            box = bounds(piece)
            high = sum(max(v*a,v*b) for v,a,b in zip(normal,box.lo_mm,box.hi_mm))
            if high <= boundary:
                continue
            n = max(1,ceil(length(piece)/10.))
            parts = (replace(piece,radial0=scale(sub(point(piece,i/n),piece.centre_mm),1/piece.radius_mm),
                             tangent0=tangent(piece,i/n),sweep_rad=piece.sweep_rad/n) for i in range(n))
        for part in parts:
            box = bounds(part)
            yield cid,m.Box(tuple(x-radius for x in box.lo_mm),tuple(x+radius for x in box.hi_mm))


def _ports(r,p):
    w, = p.passages
    a,b = _port(p.a,r.surplus),_port(p.b,r.surplus)
    return a,Port(w.centre,scale(w.axis,-1.),w.before),Port(w.centre,w.axis,w.after),b


def _segments(r,p,a,b,limit=inf):
    for path in analytic_paths(a,b,p.bend,r.turn,limit):
        if all(r.hits_solid(p,x,terminals=(p.a,p.b)) is None for x in path):
            yield path


def _return_prefix(r,p,g):
    spec = r.scene.inputs.schedule.conductors[g.ret]
    terminal,profiles = _terminal(r.scene,g.ret_out,spec.id)
    profile = spec.profile_id.value
    if profile not in profiles:
        return
    radius,bend = _wire_size(r.scene.inputs,profile,spec.id)
    w = _passage(r.scene,r.rules.waypoints[g.ret_via],r.surplus,spec.id)
    a = _port(terminal,r.surplus)
    q = replace(p,spec=spec,a=terminal,profile=profile,radius=radius,bend=bend,passages=(w,))
    r.permissions[spec.id] = {k for k,wires in r.zones.wires.items() if spec.id in wires}
    r.permissions[spec.id].add(r.scene.inputs.enclosure.hand_offs[g.receiver].reserve_id)
    for outside in _segments(r,q,a,Port(w.centre,scale(w.axis,-1.),w.before)):
        for depth in (0.01,5.,10.):
            head = shifted(w.centre,w.axis,w.after+depth)
            straight = m.Straight(w.centre,head)
            for v in (*AXES,*(scale(x,-1.) for x in AXES)):
                side = sub(v,scale(w.axis,dot(v,w.axis)))
                if hypot(*side) < EPS:
                    continue
                turn = m.Arc(shifted(head,side,bend),scale(side,-1.),w.axis,bend,pi/2)
                parts = join((*outside,straight,turn))
                if r._self(q,parts) or any(r.hits_solid(q,x,complete=True,terminals=(terminal,) if i==0 else ())
                                           for i,x in enumerate(parts)):
                    continue
                wires = tuple(z for x in parts for z in r._piece_wires(q,x,r._lane_intervals(q,w,x) if isinstance(x,m.Straight) else ()))
                yield q,parts,wires
        return


def _margin(r,p,inner):
    a,b = _ports(r,p)[2:]
    return r._unfused_segment_limit(p,a,b)-EPS-sum(map(length,inner))


def _rim(scene,g):
    pose = scene.placement.poses[g.gland]
    wall = next(w for w in scene.inputs.enclosure.walls.values() if w.mount_id == pose.mount_id)
    spec = scene.inputs.rules.penetrations[g.gland]
    t,accepted = wall.thickness_mm.value,spec.wall_thickness_mm.value
    if t is not None and accepted is not None and not accepted[0] <= t[0] <= t[1] <= accepted[1]:
        return False
    outline,edge = wall.drillable_uv.value,wall.min_edge_mm.value
    if not outline or edge is None:
        return False
    cutout = scene.solids[f'{g.gland}:{spec.cutout_id}']
    frame = _frame(wall.inner_surface)
    sides = tuple(zip(outline,(*outline[1:],outline[0])))
    ccw = sum(a[0]*b[1]-b[0]*a[1] for a,b in sides) > 0.
    for a,b in sides:
        du,dv = b[0]-a[0],b[1]-a[1]
        norm = hypot(du,dv)
        if norm == 0.:
            continue
        sign = (1. if ccw else -1.)/norm
        u,v = dv*sign,-du*sign
        normal = shifted(scale(frame.basis[0],u),frame.basis[1],v)
        at = dot(frame.origin_mm,normal)+u*a[0]+v*a[1]
        if at-support(cutout,normal,False) < edge+EPS:
            return False
    return True


def _mount_fits(scene,g):
    rules,inputs = scene.inputs.rules,scene.inputs
    owners = {g.rail,g.holder,g.fuse}
    case = next(i.id for i in inputs.schedule.instances.values() if i.role == 'enclosure')
    margin = rules.limits['floor_wall_margin_mm'].value
    profiles = ('body','flange','board','fastener','lug')
    mounted = tuple(v for v in scene.solids.values() if v.owner in owners and v.kind in profiles)
    gasket = tuple(v for v in scene.solids.values() if v.owner == g.gland and v.kind in (*profiles,'reserve'))
    separation = max(rules.limits[k].value for k in ('body_nominal_gap_mm','body_inflated_gap_mm'))
    if any(not box_far(bounds(a),bounds(b),separation) for a in mounted for b in gasket):
        return False
    for wall in inputs.enclosure.walls.values():
        outward = scale(wall.inner_surface.basis.value[2],-1.)
        shells = tuple(scene.solids[f'{case}:{k}'] for k in wall.shell_volume_ids.value)
        inner = min(-support(s,scale(outward,-1.),True) for s in shells)
        for v in mounted:
            gap = margin if v.kind in ('body','flange','board') else 0.
            if support(v,outward,True)+gap > inner-EPS:
                return False
    return True


def _choice(inputs,g,placement):
    # Late import: this calls the same certified route rules as the full planner.
    from .router import _Router
    try:
        scene = build_scene(inputs,placement,{})
        if not _rim(scene,g) or not _mount_fits(scene,g):
            return None
        r = _Router(scene,m.RouteConfig(1,0,0,(10.,),8),0,only=(g.plus,))
        p = r.plans[g.plus]
        if r._unfused_curve_failure(p):
            return None
        a,u,v,b = _ports(r,p)
        if p.a.ref.instance_id != g.receiver:
            return None
        outer = tuple(islice(_segments(r,p,a,u),4))
        if not outer:
            return None
        cap = r._unfused_segment_limit(p,v,b)
        prefixes = tuple(_return_prefix(r,p,g))
        if not prefixes:
            return None
        combinations = []
        for outside in outer:
            w, = p.passages
            wires = tuple(z for x in outside for z in r._piece_wires(
                p,x,r._lane_intervals(p,w,x) if isinstance(x,m.Straight) else ()))
            combinations.extend((outside,q,prefix,ret) for q,prefix,ret in prefixes
                                if all(r._pair(w,z) is None for w in wires for z in ret))
        if not combinations:
            return None
        candidates = sorted(analytic_paths(v,b,p.bend,r.turn,cap),key=lambda q:sum(map(length,q)))
        plane,normal = r._wall_face(g.gland)
        # The nut cylinder is deliberately not a second hole in the map.
        boundary = max((support(scene.solids[key],normal,True) for key,owner in r.zones.locknuts.items()
                        if owner == g.gland),default=dot(plane,normal))
        for inner in candidates:
            for outside,q,prefix,ret in combinations:
                pieces = join((*outside,*inner))
                intervals,hit = r._bundle_intervals(p,pieces)
                if hit is not None or r._static(p,pieces) is not None:
                    continue
                route = r._oriented_result(p,pieces,(),intervals)
                wires = tuple(r.entries(p,route))
                if any(r._pair(w,z) for w in wires for z in ret):
                    continue
                boxes = (*_boxes(p.id,pieces,p.radius,normal,boundary),*_boxes(q.id,prefix,q.radius,normal,boundary))
                return BatteryChoice(placement.up_side,tuple(sorted(placement.poses.items())),
                                     tuple(sorted(placement.assignments.items())),boxes,(route,),_margin(r,p,inner),prefix)
    except _Refusal:
        # Unknown geometry or a failed mandatory path means no certified choice.
        return None
    return None


def pinned(inputs,placement):
    holds.require_clear()
    g = _group(inputs)
    if g is None or any(k not in placement.poses for k in (g.gland,g.rail,g.holder,g.fuse)):
        return None
    poses = {k:placement.poses[k] for k in (g.gland,g.rail,g.holder,g.fuse)}
    if any(p.u_mm%5. or p.v_mm%5. for p in poses.values()):
        return None
    assignments = {k:placement.assignments[k] for k in (g.plus_out,g.plus_in,g.ret_out) if k in placement.assignments}
    if len(assignments) != 3:
        return None
    return _choice(_partial(inputs,g),g,m.Placement(placement.up_side,poses,assignments,{}))


def _turn_frame(base,turn,u=0.,v=0.):
    x,y,z = AXES
    basis = ((x,y,z),(y,scale(x,-1.),z),(scale(x,-1.),scale(y,-1.),z),(scale(y,-1.),x,z))
    return compose(base,m.Frame((u,v,0.),basis[turn%4]))


def _frame(definition):
    return m.Frame(definition.origin_mm.value,definition.basis.value)


def _grid(outline,axis):
    return range(5*ceil(min(v[axis] for v in outline)/5),5*floor(max(v[axis] for v in outline)/5)+1,5)


def _towards(point,direction,target):
    return dot(sub(target,point),direction)


def _face(up,wall):
    cycle = ('Y_POS','X_POS','Y_NEG','X_NEG')
    return ('up','right','down','left')[(cycle.index(wall)-cycle.index(up))%4]


def _mounts(inputs,id):
    part = inputs.parts[inputs.schedule.instances[id].part_id.value]
    return {f'{id}:{d.id}':d for d in part.mounts}


def _pose_rows(g,up,wall,mount,gu,h_id,f_id,fuse_turns,assignments,bucket):
    seen = set()
    for _,entry in sorted(bucket):
        if entry in seen:
            continue
        seen.add(entry)
        gt,gv,ru,rv,rt,ht = entry
        for ft in fuse_turns:
            poses = {g.gland:m.Pose(wall,float(gu),float(gv),gt),
                     g.rail:m.Pose(mount,float(ru),float(rv),rt),
                     g.holder:m.Pose(h_id,0.,0.,ht),g.fuse:m.Pose(f_id,0.,0.,ft)}
            yield m.Placement(up,poses,assignments,{})


def _placements(inputs,g):
    """Scan five-millimetre placement stations with the longest safe corridor first.

    The rail search is local to the reachable tube from the wall. A 15 mm
    bucket bounds how often the placement guide sees effectively the same group.
    """
    s,r = inputs.schedule,inputs.rules
    fixed = {d.id:d for d in inputs.enclosure.fixed_mounts}
    glands = s.instances[g.gland].mount_ids.value or ()
    rails = s.instances[g.rail].mount_ids.value or ()
    holders,fuses = _mounts(inputs,g.rail),_mounts(inputs,g.holder)
    faces = r.penetrations[g.gland].permitted_worn_faces.value or ()
    p = s.conductors[g.plus]
    _,radius = _wire_size(inputs,p.profile_id.value,p.id)
    waypoint = r.waypoints[g.plus_via]
    surplus = r.limits['straight_surplus_mm'].value
    inner_stub = waypoint.straight_after_mm.value+surplus
    limit = r.limits['unfused_battery_plus_mm'].value-r.limits['inner_wall_datum_allowance_mm'].value
    part = inputs.parts[s.instances[g.holder].part_id.value]
    landing_ids = (g.plus_out,g.plus_in,g.ret_out)
    for picks in product(*(s.landings[k].choices.value or () for k in landing_ids)):
        assignments = dict(zip(landing_ids,picks))
        landing = picks[1]
        terminal = next(t for t in part.terminals if t.id == landing.terminal_id)
        option = next(t for t in terminal.options if t.id == landing.exit_option_id and t.slot == landing.slot)
        for wall in sorted(inputs.enclosure.walls.values(),key=lambda w:w.id):
            if wall.mount_id not in glands:
                continue
            d = fixed[wall.mount_id]
            frame = _frame(wall.inner_surface)
            normal = frame.basis[2]
            ups = tuple(u for u in sorted(inputs.enclosure.worn_frames) if not faces or _face(u,wall.id) in faces)
            for mount in sorted(rails):
                rail = fixed[mount]
                rail_base = _frame(rail.frame)
                us,vs = (_grid(rail.support_outline.value,i) for i in range(2))
                for h_id,f_id in product(sorted(s.instances[g.holder].mount_ids.value or ()),
                                         sorted(s.instances[g.fuse].mount_ids.value or ())):
                    h,f = holders[h_id],fuses[f_id]
                    orientations = []
                    for rt,ht in product(rail.allowed_turns.value or (),h.allowed_turns.value or ()):
                        base = _turn_frame(compose(_turn_frame(rail_base,rt),_frame(h.frame)),ht)
                        origin = transform(base,option.wire_exit_mm.value)
                        axis = tuple(dot(col,option.outward_axis.value) for col in zip(*base.basis))
                        orientations.append((rt,ht,origin,axis))
                    for up in ups:
                        stations = _grid(d.support_outline.value,0)
                        if not stations:
                            continue
                        spacing = max(1,(len(stations)-1)//16)
                        offset = (len(stations)-1)%spacing//2
                        for i,gu in enumerate(stations[offset::spacing]):
                            prefer_depth = (75.,90.,105.,90.)[i%4]
                            bucket = []
                            for rt,ht,origin,axis in orientations:
                                height = local(frame,origin)[1]
                                heights = sorted(_grid(d.support_outline.value,1),key=lambda v:(abs(v-height),v))[:3]
                                for gt,gv in product(d.allowed_turns.value or (),heights):
                                    gland = _turn_frame(frame,gt,gu,gv)
                                    centre = transform(gland,waypoint.local_station_mm.value)
                                    start = shifted(centre,normal,inner_stub)
                                    # A wide, open inward S and the lateral elbow cover the
                                    # useful near-wall heading families without sweeping the plate twice.
                                    across = frame.basis[0]
                                    for depth,lateral in product((60.,75.,90.,105.,120.,135.),(-35.,-20.,0.,20.,35.)):
                                        goal = shifted(shifted(start,normal,depth-inner_stub),across,lateral)
                                        u,v,_ = local(rail_base,sub(goal,sub(origin,rail_base.origin_mm)))
                                        ru,rv = 5*round(u/5),5*round(v/5)
                                        if ru not in us or rv not in vs:
                                            continue
                                        end = shifted(shifted(origin,rail_base.basis[0],ru),rail_base.basis[1],rv)
                                        if dist(start,end)+inner_stub >= limit:
                                            continue
                                        angle = dot(normal,axis)
                                        slack = _towards(start,normal,end)
                                        rank = (angle > EPS,gt != 0,angle > -.99,max(0.,radius-slack),
                                                abs(lateral)+(depth-prefer_depth)**2/45,abs(gv-height),rt,ht,gt,gv,ru,rv)
                                        bucket.append((rank,(gt,gv,ru,rv,rt,ht)))
                            yield (up,wall.mount_id,gu),_pose_rows(g,up,wall.mount_id,mount,gu,h_id,f_id,
                                                                  f.allowed_turns.value or (),assignments,bucket)


# Inputs contain immutable mappings, so an identity single-entry cache avoids both
# rehashing the catalogue per start and accepting a distinct in-memory mutation.
_cache: tuple[m.Inputs,tuple[BatteryChoice,...]] | None = None


def choices(inputs: m.Inputs) -> tuple[BatteryChoice,...]:
    holds.require_clear()
    global _cache
    if _cache is not None and _cache[0] is inputs:
        return _cache[1]
    g = _group(inputs)
    if g is None:
        return ()
    partial = _partial(inputs,g)
    result, tested, successes = {}, {}, set()
    for key,bucket in _placements(inputs,g):
        if key in successes:
            continue
        for placement in islice(bucket,4-tested.get(key,0)):
            tested[key] = tested.get(key,0)+1
            choice = _choice(partial,g,placement)
            if choice is not None:
                successes.add(key)
                result[(choice.up_side,choice.poses,choice.assignments)] = choice
                break
    options = tuple(sorted(result.values(),key=lambda c:(-c.margin_mm,c.up_side,repr(c.poses),repr(c.assignments))))
    _cache = inputs,options
    return options
