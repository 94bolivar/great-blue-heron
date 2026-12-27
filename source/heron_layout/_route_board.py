"""PCB-local body, service and outward-turn constellations."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from itertools import product
from math import ceil, floor, hypot, pi
from random import Random

from . import holds, model as m
from .geometry import bounds, compose, length, point, tangent, transform
from .scene import build_scene
from ._route_clearance import AXES, ZERO, add, box_far, dot, local, scale, shifted, sub
from ._route_motion import _Wire
from ._route_plan import _Plan, _Refusal, _port, _terminal, _wire_size


@dataclass(frozen=True, slots=True)
class BoardChoice:
    poses: tuple[tuple[m.ID,m.Pose], ...]
    assignments: tuple[tuple[m.ID,m.Selection], ...]
    swept: tuple[tuple[m.ID,m.Box], ...]
    exits: tuple[tuple[m.ID,tuple[m.Piece,...]], ...]
    footprint: m.Box


def _turn(v,turn):
    x,y,z = v
    return ((x,y,z),(-y,x,z),(-x,-y,z),(y,-x,z))[turn%4]


def _frame_change(plate,u,v,turn):
    return compose(plate,m.Frame((u,v,0.),tuple(_turn(x,turn) for x in AXES)))


def _direction(source,destination,value):
    return transform(m.Frame(ZERO,destination.basis),tuple(dot(value,a) for a in source.basis))


def _where(source,destination,p):
    return transform(destination,local(source,p))


def _move_box(box,source,destination):
    points = tuple(_where(source,destination,p) for p in product(*zip(box.lo_mm,box.hi_mm)))
    return m.Box(tuple(map(min,zip(*points))),tuple(map(max,zip(*points))))


def _move_piece(piece,source,destination):
    if isinstance(piece,m.Straight):
        return m.Straight(_where(source,destination,piece.a_mm),_where(source,destination,piece.b_mm))
    return replace(piece,centre_mm=_where(source,destination,piece.centre_mm),
                   radial0=_direction(source,destination,piece.radial0),tangent0=_direction(source,destination,piece.tangent0))


def _envelope(boxes):
    boxes = tuple(boxes)
    return m.Box(tuple(min(b.lo_mm[i] for b in boxes) for i in range(3)),
                 tuple(max(b.hi_mm[i] for b in boxes) for i in range(3)))


def _half_paths(r,p,port):
    result = []
    for d in (0.015,4.,9.,16.):
        head = shifted(port.point,port.axis,port.relief+d)
        straight = m.Straight(port.point,head)
        if r.hits_solid(p,straight,complete=True,terminals=(p.a,)):
            break
        for raw in (AXES[2],*AXES[:2],*(scale(x,-1.) for x in AXES)):
            perpendicular = sub(raw,scale(port.axis,dot(port.axis,raw)))
            if (n := hypot(*perpendicular)) < 1.e-8:
                continue
            u = scale(perpendicular,1./n)
            arc = m.Arc(shifted(head,u,p.bend),scale(u,-1.),port.axis,p.bend,pi/2)
            if r.hits_solid(p,arc,complete=True,terminals=()):
                continue
            result.append((straight,arc))
    return tuple(result)


def _pads(cid,pieces,radius):
    for p in pieces:
        if isinstance(p,m.Arc):
            count = ceil(length(p)/9.)
            parts = (replace(p,radial0=scale(sub(point(p,i/count),p.centre_mm),1/p.radius_mm),
                             tangent0=tangent(p,i/count),sweep_rad=p.sweep_rad/count) for i in range(count))
        else:
            parts = (p,)
        for part in parts:
            b = bounds(part)
            yield cid,m.Box(tuple(x-radius for x in b.lo_mm),tuple(x+radius for x in b.hi_mm))


def _members(inputs):
    s = inputs.schedule
    if 'pcb' not in s.instances or s.instances['pcb'].role != 'control_board':
        return ()
    return tuple(sorted(k for k,v in s.instances.items() if (mounts := v.mount_ids.value) and
                        all(x.startswith('pcb:') for x in mounts)))


def _data(inputs,children):
    s,e,r = inputs.schedule,inputs.enclosure,inputs.rules
    case = next(v.id for v in s.instances.values() if v.role=='enclosure')
    group = {'pcb',*children}
    members = group | {case}
    wires = tuple(v for _,v in sorted(s.conductors.items()) if any(s.landings[k].instance_id in group
                  for k in (v.a_landing_id,v.b_landing_id)))
    if any(v.role.value is None for v in wires):
        return None
    if any(sum(s.landings[k].instance_id in group for k in (v.a_landing_id,v.b_landing_id)) != 1 for v in wires):
        # Board traces are part of the board's schedule, not unmodeled wires.
        return None
    lids = sorted({k for c in wires for k in (c.a_landing_id,c.b_landing_id)})
    landings = {k:s.landings[k] for k in lids}
    schedule = replace(s,instances={k:s.instances[k] for k in sorted(members)},landings=landings,
                       conductors={v.id:v for v in wires},branches={},fixed_connections=(),dt_assemblies={})
    enclosure = replace(e,fixed_poses={case:e.fixed_poses[case]},hand_offs={},
                        worn_keepouts=tuple(v for v in e.worn_keepouts if v.owner_id==case))
    return replace(inputs,schedule=schedule,enclosure=enclosure,
                   rules=replace(r,penetrations={},bundles={},loops={})),case


def _paired(boxes,others,nominal_gap,inflated_gap):
    for obj,b,nom in boxes:
        for kind,y,other in others:
            if obj=='reserve' and kind=='reserve':
                continue
            if obj in ('body','board','flange') and kind in ('body','board','flange'):
                if not box_far(nom,other,nominal_gap) or not box_far(b,y,inflated_gap):
                    return False
            elif not box_far(b,y,0.):
                return False
    return True


def _boxes(volumes):
    return tuple((v.kind,bounds(v),bounds(replace(v,inflate_mm=ZERO))) for v in volumes)


def _sweep_boxes(world,owner,volumes):
    inputs = world.inputs
    part = inputs.parts[inputs.schedule.instances[owner].part_id.value]
    by_key = {v.key:v for v in volumes}
    for definition in part.motions:
        key = f'{owner}:{definition.id}'
        motion = world.motions.get(key)
        if motion is None or motion.kind!='translate' or motion.travel_mm is None:
            raise _Refusal('invalid_scene','unresolved board service stroke',owner,(key,))
        shift = tuple(x*motion.travel_mm for x in motion.axis)
        for k in motion.moving_volume_keys:
            if k not in by_key:
                raise _Refusal('invalid_scene','board service stroke has unresolved moving geometry',owner,(key,k))
            v = by_key[k]
            a = bounds(v)
            b = bounds(replace(v,frame=m.Frame(add(v.frame.origin_mm,shift),v.frame.basis)))
            yield 'reserve',_envelope((a,b)),_envelope((a,b))


def _arch(world,child,proto,volumes,seat,step,obstacles,gaps):
    inputs = world.inputs
    s = inputs.schedule
    part = inputs.parts[s.instances['pcb'].part_id.value]
    motions = tuple(_sweep_boxes(world,child,volumes))
    occupied = (*_boxes(volumes),*motions)
    holds_here = ('body','board','flange')
    for d in part.mounts:
        key = f'pcb:{d.id}'
        if key not in (s.instances[child].mount_ids.value or ()) or d.support_outline.value is None:
            continue
        outline = d.support_outline.value
        for turn in d.allowed_turns.value or ():
            view = _frame_change(proto,0.,0.,turn)
            turned = tuple((kind,_move_box(b,proto,view),_move_box(nom,proto,view)) for kind,b,nom in occupied)
            size = _envelope(n for kind,_,n in turned if kind in holds_here)
            sx,sy = (max(seat.lo_mm[i]-size.lo_mm[i],min(v[i] for v in outline)) for i in range(2))
            ex,ey = (min(seat.hi_mm[i]-size.hi_mm[i],max(v[i] for v in outline)) for i in range(2))
            for i,j in product(range(ceil(sx/step),floor(ex/step)+1),range(ceil(sy/step),floor(ey/step)+1)):
                u,v = step*i,step*j
                rel = (u,v,0.)
                boxes = tuple((kind,m.Box(add(b.lo_mm,rel),add(b.hi_mm,rel)),m.Box(add(n.lo_mm,rel),add(n.hi_mm,rel)))
                              for kind,b,n in turned)
                if _paired(boxes,obstacles,*gaps):
                    yield m.Pose(key,u,v,turn),boxes


def _plans(r,owners):
    inputs = r.scene.inputs
    ports = {}
    for k,c in sorted(inputs.schedule.conductors.items()):
        landing = next(v for v in (c.a_landing_id,c.b_landing_id) if inputs.schedule.landings[v].instance_id in owners)
        t,allowed = _terminal(r.scene,landing,k)
        radius,bend = _wire_size(inputs,c.profile_id.value,k)
        if c.profile_id.value not in allowed:
            return ()
        p = _Plan(c,t,t,c.profile_id.value,radius,bend,(),(),(None,None))
        r.permissions[k] = {name for name,members in r.zones.wires.items() if k in members}
        port = _port(t,r.surplus)
        q = _Wire(k,p.radius,m.Straight(t.point_mm,shifted(port.point,port.axis,port.relief)))
        if r.hits_solid(p,q.piece,complete=True,terminals=(t,)) or r._wires_near(q,r.stubs):
            return ()
        r.stubs.add(bounds(q.piece),q,q.radius)
        ports[k] = p,port
    return ports


def _exits(world,owners,case):
    from .router import _Router
    solids = {key:v for key,v in world.solids.items() if v.owner in owners or v.owner==case and v.kind=='mount_seat'}
    provenance = {key:v for key,v in world.provenance.items() if not key.startswith('/solids/') or
                  key[8:].split(':',1)[0] in owners}
    world = replace(world,solids=solids,provenance=provenance)
    try:
        r = _Router(world,m.RouteConfig(1,0,0,(10.,),4),0,only=())
        ports = _plans(r,owners)
        moving = tuple((owner,box) for owner in sorted(owners)
                       for _,box,_ in _sweep_boxes(world,owner,tuple(v for v in solids.values() if v.owner==owner)))
    except _Refusal:
        return None
    if not ports:
        return None
    by = {}
    def blocks(piece,p):
        wire = _Wire(p.id,p.radius,piece)
        if r._wires_near(wire,r.stubs):
            return True
        envelope = bounds(piece)
        # Unplug precedes the Nano lift; after unplug its own USB route
        # does not occupy a fixed station in that service stroke.
        return any(p.a.ref.instance_id!=owner and not box_far(envelope,b,p.radius) for owner,b in moving)

    for k,(p,port) in ports.items():
        options = _half_paths(r,p,port)
        if p.a.ref.instance_id == 'pcb':
            f = world.frames['pcb']
            y = f.basis[1]
            sign = 1. if dot(y,p.a.point_mm)>dot(y,f.origin_mm) else -1.
            options = sorted(options,key=lambda pair:-sign*dot(y,tangent(pair[1],1.)))
        by[k] = tuple(tuple(_Wire(k,p.radius,q) for q in parts) for parts in options
                      if not any(blocks(q,p) for q in parts))
        if not by[k]:
            return None
    budget = 1400
    chosen = {}
    def choose(ids):
        nonlocal budget
        if not ids:
            return True
        head,*remaining = ids
        for options in by[head]:
            if budget==0:
                return False
            budget -= 1
            if any(r._pair(w,v) for w in options for qs in chosen.values() for v in qs):
                continue
            chosen[head] = options
            if choose(remaining):
                return True
            del chosen[head]
        return False
    if not choose(sorted(by,key=lambda k:(len(by[k]),k))):
        return None
    return chosen


_cache = None


def choices(inputs: m.Inputs) -> tuple[BoardChoice,...]:
    holds.require_clear()
    global _cache
    if _cache is not None and _cache[0] is inputs:
        return _cache[1]
    children = _members(inputs)
    result = []
    if (not children or len({inputs.schedule.instances[k].mount_ids.value for k in children})!=1 or
        len(inputs.schedule.instances[children[0]].mount_ids.value)!=1 or (subset := _data(inputs,children)) is None):
        return ()
    local,case = subset
    s = local.schedule
    root = s.instances['pcb']
    mounts = root.mount_ids.value or ()
    if len(mounts)!=1:
        return ()
    picks = tuple((k,v.choices.value[0]) for k,v in sorted(s.landings.items()) if v.instance_id in {'pcb',*children}
                  and v.choices.value)
    wanted = {k for k,v in s.landings.items() if v.instance_id in {'pcb',*children}}
    if {k for k,_ in picks}!=wanted:
        return ()
    up = min(inputs.enclosure.worn_frames)
    base_poses = {'pcb':m.Pose(mounts[0],0.,0.,0),**{k:m.Pose(s.instances[k].mount_ids.value[0],0.,0.,0) for k in children}}
    blank = m.Placement(up,base_poses,dict(picks),{})
    prototype = build_scene(local,blank,{})
    sample = prototype.solids['pcb:board']
    seat = bounds(replace(sample,inflate_mm=ZERO))
    frame = prototype.frames['pcb']
    support = next(m for m in local.parts[root.part_id.value].mounts if m.id==base_poses[children[0]].mount_id.partition(':')[2])
    seat_z = frame.origin_mm[2]+support.frame.origin_mm.value[2]
    proto = m.Frame((frame.origin_mm[0],frame.origin_mm[1],seat_z),frame.basis)
    fixed = _boxes(v for v in prototype.solids.values() if v.owner=='pcb' and v.key!='pcb:board')
    limits = local.rules.limits
    wire_stubs = []
    for c in s.conductors.values():
        ids = tuple(k for k in (c.a_landing_id,c.b_landing_id) if s.landings[k].instance_id=='pcb')
        if not ids:
            continue
        t,_ = _terminal(prototype,ids[0],c.id)
        rho,_ = _wire_size(local,c.profile_id.value,c.id)
        p = _port(t,limits['straight_surplus_mm'].value)
        path = m.Straight(p.point,shifted(p.point,p.axis,p.relief))
        wire_stubs.extend(('wire',b,b) for _,b in _pads(c.id,(path,),rho+limits['wire_gap_mm'].value))
    gaps = (limits['body_nominal_gap_mm'].value,limits['body_inflated_gap_mm'].value)
    try:
        alternatives = {k:tuple(_arch(prototype,k,proto,tuple(v for v in prototype.solids.values() if v.owner==k),
                                     seat,2.5,(*fixed,*wire_stubs),gaps)) for k in children}
    except _Refusal:
        return ()
    if any(not a for a in alternatives.values()):
        return ()
    order = sorted(children,key=lambda k:(len(alternatives[k]),k))
    index = {k:dict(options) for k,options in alternatives.items()}
    rng = Random(0)
    seen = set()
    ready = deque()
    owners = {'pcb',*children}

    def qualify(picked):
        poses = {**base_poses,**{k:p for k,p,_ in picked}}
        key = tuple(sorted(poses.items()))
        if key in seen:
            return
        seen.add(key)
        world = build_scene(local,replace(blank,poses=poses),{})
        exits = _exits(world,owners,case)
        if exits is None:
            return
        boxes = tuple(box for k,ws in sorted(exits.items()) for box in _pads(k,tuple(q.piece for q in ws),ws[0].radius))
        available = tuple(b for _,_,vs in picked for _,b,__ in vs)
        result.append(BoardChoice(key,picks,boxes,tuple((k,tuple(x.piece for x in v)) for k,v in sorted(exits.items())),
                                  _envelope((*available,seat,*(v for _,v in boxes),*(b for _,b,_ in fixed)))))
        ready.append(tuple(picked))
    for _ in range(450):
        picked = []
        for k in order:
            choices = alternatives[k]
            start = rng.randrange(len(choices))
            option = next((choices[(i+start)%len(choices)] for i in range(len(choices))
                           if all(_paired(choices[(i+start)%len(choices)][1],boxes,*gaps) for _,_,boxes in picked)),None)
            if option is None:
                break
            picked.append((k,*option))
        else:
            qualify(picked)
            while ready and len(result)<60:
                current = ready.popleft()
                for i,(k,p,_) in enumerate(current):
                    for du,dv in ((2.5,0.),(-2.5,0.),(0.,2.5),(0.,-2.5)):
                        q = replace(p,u_mm=p.u_mm+du,v_mm=p.v_mm+dv)
                        boxes = index[k].get(q)
                        if boxes is None or any(not _paired(boxes,obs,*gaps) for j,(_,_,obs) in enumerate(current) if i!=j):
                            continue
                        qualify((*current[:i],(k,q,boxes),*current[i+1:]))
                        if len(result)==60:
                            break
                    if len(result)==60:
                        break
            if len(result)==60:
                break
    rows = tuple(sorted(result,key=lambda c:((c.footprint.hi_mm[0]-c.footprint.lo_mm[0])*
                                            (c.footprint.hi_mm[1]-c.footprint.lo_mm[1]),repr(c.poses))))
    _cache = inputs,rows
    return rows


def pinned(inputs: m.Inputs, placement: m.Placement) -> BoardChoice | None:
    holds.require_clear()
    children = _members(inputs)
    root = placement.poses.get('pcb')
    if root is None or not children:
        return None
    for k in children:
        p = placement.poses.get(k)
        if p is None or any(abs(x-2.5*round(x/2.5))>1.e-8 for x in (p.u_mm,p.v_mm)):
            return None
    for choice in choices(inputs):
        if (all(k=='pcb' or placement.poses[k]==p for k,p in choice.poses) and
            all(placement.assignments.get(k)==s for k,s in choice.assignments)):
            return transformed(choice,inputs,root.u_mm,root.v_mm,root.turn)
    return None


def transformed(choice: BoardChoice, inputs: m.Inputs, u_mm: float, v_mm: float, turn: int) -> BoardChoice:
    plate = next(m for m in inputs.enclosure.fixed_mounts if m.id==dict(choice.poses)['pcb'].mount_id)
    source = m.Frame(plate.frame.origin_mm.value,plate.frame.basis.value)
    destination = _frame_change(source,u_mm,v_mm,turn)
    poses = tuple((k,m.Pose(p.mount_id,u_mm,v_mm,turn)) if k=='pcb' else (k,p) for k,p in choice.poses)
    tubes = tuple((k,_move_box(v,source,destination)) for k,v in choice.swept)
    exits = tuple((k,tuple(_move_piece(p,source,destination) for p in parts)) for k,parts in choice.exits)
    return replace(choice,poses=poses,swept=tubes,exits=exits,footprint=_move_box(choice.footprint,source,destination))
