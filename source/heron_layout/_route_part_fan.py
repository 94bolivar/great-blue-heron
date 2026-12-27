"""Part-local joint launches. Catalogue proposals never replace world-space proofs."""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from itertools import islice, product, zip_longest
from math import cos, hypot, inf, pi, sin, tan
from random import Random

from . import holds, model as m
from .geometry import bounds, compose, length, point, tangent, transform
from .scene import add_splices, build_scene
from ._route_clearance import AXES, ZERO, add, box_far, cross, dot, local, scale, shifted, solid_contact, sub, unit
from ._route_motion import _Wire
from ._route_plan import _Plan, _Refusal, _axis, _need, _placed, _port, _terminal, _wire_size, direct_lead_admitted
from ._route_search import EPS, Port, fillet
from ._route_hardware import _hardware_clear
from ._route_splice import _prefixes

_LAUNCH = 12.


@dataclass(frozen=True, slots=True)
class PartLaunch:
    conductor_id: m.ID
    landing_id: m.ID
    assignment: m.Selection
    factory_side: int
    factory_profile: m.ID
    extension_profile: m.ID
    prefix: tuple[m.Piece, ...]
    out: m.Straight | None
    splice: m.SplicePlacement | None
    near: m.TerminalRef | None
    far: m.TerminalRef | None
    end: Port


@dataclass(frozen=True, slots=True)
class PartChoice:
    launches: tuple[PartLaunch, ...]
    swept: tuple[tuple[m.ID, m.Box], ...]
    access: tuple[tuple[m.ID, m.Box], ...]  # Installed splice hardware, including any declared reserves.
    footprint: m.Box

    @property
    def splice_count(self) -> int:
        return sum(w.splice is not None for w in self.launches)


@dataclass(frozen=True, slots=True)
class _Candidate:
    launch: PartLaunch
    wires: tuple[tuple[m.Box, _Wire], ...]
    hardware: tuple[tuple[m.Box, m.PlacedVolume], ...]


def _relative(frame: m.Frame) -> m.Frame:
    return m.Frame(local(frame, ZERO), tuple(tuple(axis[i] for axis in frame.basis) for i in range(3)))


def _box(box: m.Box, frame: m.Frame) -> m.Box:
    points = tuple(transform(frame, p) for p in product(*zip(box.lo_mm, box.hi_mm)))
    return m.Box(tuple(map(min, zip(*points))), tuple(map(max, zip(*points))))


def _launch_at(w: PartLaunch, frame: m.Frame) -> PartLaunch:
    s = w.splice
    if s is not None:
        f = compose(frame, m.Frame(s.origin_mm, s.basis))
        s = replace(s, origin_mm=f.origin_mm, basis=f.basis)
    return replace(w, prefix=tuple(_placed(p,frame) for p in w.prefix),
                   out=None if w.out is None else _placed(w.out,frame), splice=s,
                   end=Port(transform(frame,w.end.point),_axis(frame,w.end.axis),w.end.relief))


def transformed(choice: PartChoice, frame: m.Frame) -> PartChoice:
    """Place the certified local group and its conservative map boxes in a part frame."""
    return PartChoice(tuple(_launch_at(w,frame) for w in choice.launches),
                    tuple((k,_box(v,frame)) for k,v in choice.swept),
                    tuple((k,_box(v,frame)) for k,v in choice.access),_box(choice.footprint,frame))


def _incidence(inputs: m.Inputs, owner: m.ID):
    ends = {}
    for c in inputs.schedule.conductors.values():
        landings = tuple(inputs.schedule.landings[k] for k in (c.a_landing_id,c.b_landing_id))
        indices = tuple(i for i,t in enumerate(landings) if t.instance_id==owner)
        if not indices or c.role.value is None:
            continue
        if len(indices)!=1 or any(inputs.rules.waypoints[v].mount_instance_id==owner for v in c.via.value or ()):
            return {}
        i, = indices
        if not landings[i].choices.value:
            return {}
        ends[c.id] = c,i,landings[i],landings[1-i]
    return dict(sorted(ends.items()))


def _assignments(ends):
    options = tuple((a.id,a.choices.value) for _,_,a,_ in ends.values())
    for values in product(*(v for _,v in options)):
        if len({(v.terminal_id,v.slot) for v in values})==len(values):
            yield dict(zip((k for k,_ in options),values))


def _scene(inputs: m.Inputs,owner: m.ID,picks=None):
    schedule, enclosure, rules = inputs.schedule, inputs.enclosure, inputs.rules
    instance = schedule.instances.get(owner)
    ends = _incidence(inputs,owner)
    if instance is None or not instance.mount_ids.value or not ends:
        return None
    if picks is None:
        picks = next(_assignments(ends),None)
    if picks is None:
        return None
    case = next(x.id for x in schedule.instances.values() if x.role=='enclosure')
    members = {owner,case}
    sliced = replace(inputs,
        schedule=replace(schedule,instances={k:schedule.instances[k] for k in sorted(members)},
                         landings={t.id:t for _,_,a,b in ends.values() for t in (a,b)},
                         conductors={c.id:c for c,_,_,_ in ends.values()},branches={},
                         dt_assemblies={},fixed_connections=()),
        enclosure=replace(enclosure,fixed_poses={case:enclosure.fixed_poses[case]},hand_offs={},
                          worn_keepouts=tuple(v for v in enclosure.worn_keepouts if v.owner_id==case)),
        rules=replace(rules,penetrations={},bundles={},loops={}))
    mount = next((m for m in enclosure.fixed_mounts if m.id in instance.mount_ids.value),None)
    if mount is None or not mount.allowed_turns.value:
        return None
    turn = 0 if 0 in mount.allowed_turns.value else mount.allowed_turns.value[0]
    placement = m.Placement(min(enclosure.worn_frames),{owner:m.Pose(mount.id,0.,0.,turn)},picks,{})
    return build_scene(sliced,placement,{}),ends


def _admitted(inputs, conductor, other, profile):
    part = inputs.parts[inputs.schedule.instances[other.instance_id].part_id.value]
    records = {(t.id,o.id,o.slot):o for t in part.terminals for o in t.options}
    return any(direct_lead_admitted(inputs,conductor,profile,records[s.terminal_id,s.exit_option_id,s.slot].allowed_profiles.value or ())
               for s in other.choices.value or ())


def _rays(a, bend, bend_limit, cap, relief, *, direct=None):
    # Take turns through a stream per departure direction, not the first 60
    # millimetre variants of the first direction.
    vertical = AXES[2] if abs(a.axis[2])<.99 else AXES[0]
    up = unit(sub(vertical,scale(a.axis,dot(a.axis,vertical))))
    side = cross(a.axis,up)
    tilts = (0.,pi/2,-pi/2,pi/6,-pi/6,pi/3,-pi/3,pi/12,-pi/12)
    angles = (pi/2,pi/3,pi/4,pi/6)
    if direct:
        lo,hi = direct
        for n in (lo,(lo+hi)/2.,hi):
            if a.relief+_LAUNCH <= n <= cap:
                tip = shifted(a.point,a.axis,n)
                yield (m.Straight(a.point,tip),),tip,a.axis
    else:
        for n in (30.,48.,64.,80.,96.,112.):
            if a.relief+relief <= n <= cap:
                tip = shifted(a.point,a.axis,n)
                yield (m.Straight(a.point,tip),),tip,a.axis
    for advance,run,angle,tilt in product((1.,9.,21.,33.,5.,15.,42.),
                                          ((0.,10.,18.) if direct else (2.,14.,28.,42.,0.)),angles,tilts):
        if angle>bend_limit:
            continue
        d = add(scale(up,cos(tilt)),scale(side,sin(tilt)))
        h = d if angle==pi/2 else unit(add(scale(a.axis,cos(angle)),scale(d,sin(angle))))
        trim = bend*tan(angle/2.)
        over = a.relief+advance+bend*angle
        across = max(relief+run,direct[0]-over) if direct else relief+run
        if over+across>(min(direct[1],cap) if direct else cap):
            continue
        corner = shifted(a.point,a.axis,a.relief+advance+trim)
        tip = shifted(corner,h,across+trim)
        if pieces := fillet((a.point,corner,tip),a,Port(tip,scale(h,-1.),relief),bend,bend_limit):
            yield pieces,tip,h


def _padded(box,r):
    return m.Box(tuple(x-r for x in box.lo_mm),tuple(x+r for x in box.hi_mm))


def _catalogue_banks(router,inputs,owner,ends):
    scene = router.scene
    pdef = inputs.parts[inputs.schedule.instances[owner].part_id.value]
    outlet = scene.solids.get(f'{owner}:fan-outlet')
    frame = scene.frames[owner]
    inverse = _relative(frame)
    fan = None if outlet is None else _box(bounds(outlet),inverse)

    def avoids_outlet(p, r):
        # Do not use the outlet's projection as a launch corridor, even above it.
        if fan is None:
            return True
        candidate = _box(bounds(p),inverse)
        return any(candidate.hi_mm[i]+r < fan.lo_mm[i] or candidate.lo_mm[i]-r > fan.hi_mm[i] for i in (0,1))

    terminals = tuple((_terminal(scene,v[2].id,cid),cid,v) for cid,v in ends.items())
    for (t,admitted),cid,(spec,side,landing,other) in sorted(terminals,key=lambda row:(local(frame,row[0][0].point_mm),row[1])):
        lead = pdef.lead_specs.get(t.ref.terminal_id)
        ext = _need(spec.profile_id.value,cid)
        profile = ext if lead is None else _need(lead.profile_id.value,cid)
        if profile not in admitted:
            return
        rr,rb = _wire_size(inputs,profile,cid)
        tr,tb = _wire_size(inputs,ext,cid)
        active = _Plan(spec,t,t,profile,rr,rb,(),(),(lead,None))
        router.permissions[cid] = router._plan_permissions(cid,(t,),())
        a = _port(t,router.surplus)
        stock = inf if lead is None else _need(lead.available_mm.value,cid)-t.stock_mm
        options = []
        seen = set()

        def add_choice(prefix,out,splice,near,far,tip,axis,shapes):
            roll = () if splice is None else tuple(round(x*2.) for x in splice.basis[2])
            key = splice is not None,tuple(round(x/6.) for x in tip),tuple(round(x*4.) for x in axis),roll
            if key in seen:
                return
            seen.add(key)
            w = PartLaunch(cid,landing.id,scene.placement.assignments[landing.id],side,profile,ext,
                           prefix,out,splice,near,far,Port(tip,axis,.002))
            wires = tuple((bounds(p),_Wire(cid,rr,p)) for p in prefix)
            if out is not None:
                wires += ((bounds(out),_Wire(cid,tr,out)),)
            options.append(_Candidate(w,wires,shapes))

        if lead is None or _admitted(inputs,spec,other,profile):
            direct = (60.,80.) if lead is not None else (a.relief+_LAUNCH+1.,a.relief+_LAUNCH+max(22.,rb*pi/2.+6.))
            for pieces,tip,axis in _rays(a,rb,router.turn,stock,_LAUNCH,direct=direct):
                if all(avoids_outlet(p,rr) and not router.hits_solid(active,p,complete=True,terminals=(t,) if i==0 else ())
                       for i,p in enumerate(pieces)):
                    add_choice(pieces,None,None,None,None,tip,axis,())
                if len(options)>=32:
                    break
        if lead is None:
            yield tuple(options)
            continue
        direct_count = len(options)
        for part_id in sorted(spec.splice_part_ids.value or ()):
            part = inputs.parts[part_id]
            if part.role_tags.value!=('splice',) or len(part.terminals)!=2:
                continue
            first,last = part.terminals
            if not any(e.kind=='common' and {e.a_node,e.b_node}=={first.electrical_node,last.electrical_node}
                       for e in part.internal_edges):
                continue
            identifier = f'splice:{cid}'
            for first,last in ((first,last),(last,first)):
                for n,f in product(first.options,last.options):
                    if profile not in (n.allowed_profiles.value or ()) or ext not in (f.allowed_profiles.value or ()):
                        continue
                    p = _need(n.wire_exit_mm.value,part_id,cid)
                    old_axis = scale(_need(n.outward_axis.value,part_id,cid),-1.)
                    u = unit(cross(min(AXES,key=lambda e:abs(dot(old_axis,e))),old_axis)); v = cross(old_axis,u)
                    near = m.TerminalRef(identifier,first.id,n.id,n.slot)
                    far = m.TerminalRef(identifier,last.id,f.id,f.slot)
                    cap = stock-_need(n.on_stock_mm.value,part_id,cid)
                    relief = _need(n.required_straight_mm.value,part_id,cid)+router.surplus
                    target = Port(shifted(a.point,a.axis,70.),scale(a.axis,-1.),0.)
                    singles = _rays(a,rb,router.turn,cap,relief)
                    bends = _prefixes(a,target,relief,cap,rb,router.turn)
                    proto = router._splice_volumes(part_id,identifier,cid)
                    for pair in zip_longest(singles,bends):
                        if len(options)-direct_count>=120:
                            break
                        for launch in pair:
                            if launch is None:
                                continue
                            pieces,tip,axis = launch
                            if not all(avoids_outlet(piece,rr) and not router.hits_solid(active,piece,complete=True,
                                                                                       terminals=(t,) if i==0 else ())
                                       for i,piece in enumerate(pieces)):
                                continue
                            up = unit(sub(AXES[2],scale(axis,axis[2]))) if abs(axis[2])<.99 else AXES[0]
                            across = unit(cross(up,axis))
                            for x,y in ((across,up),(up,scale(across,-1.)),(scale(across,-1.),scale(up,-1.)),(scale(up,-1.),across)):
                                basis = tuple(add(add(scale(axis,old_axis[i]),scale(x,u[i])),scale(y,v[i])) for i in range(3))
                                origin = sub(tip,_axis(m.Frame(ZERO,basis),p))
                                place = m.SplicePlacement(identifier,cid,part_id,origin,basis)
                                hardware = router._splice_hardware(place,proto)
                                if not router._splice_space(hardware,cid):
                                    continue
                                world = add_splices(scene,{identifier:place})
                                vols = tuple((bounds(h),h) for h in hardware)
                                sa,sb = world.terminals[near],world.terminals[far]
                                if dot(sb.outward_axis,axis)<1.-EPS:
                                    continue
                                oval = m.Straight(sb.point_mm,shifted(sb.point_mm,axis,max(_LAUNCH,_port(sb,router.surplus).relief)))
                                if not avoids_outlet(oval,tr):
                                    continue
                                prev = router.obstacles
                                router._use_scene(world)
                                try:
                                    front = replace(active,b=sa)
                                    tail = replace(active,a=sb,b=sb,radius=tr,bend=tb,profile=ext,leads=(None,None))
                                    if (router._static(front,pieces) is None and
                                        router.hits_solid(tail,oval,complete=True,terminals=(sb,)) is None and
                                        router._splice_gap(front,tail,pieces,(oval,)) is None):
                                        add_choice(pieces,oval,place,near,far,oval.b_mm,axis,vols)
                                finally:
                                    router.scene,router.obstacles = scene,prev
                                    router._obstacle_cache.clear()
        yield tuple(options)


def _compatible(router,a,b):
    if any(router._pair(p,q,x,y) for x,p in a.wires for y,q in b.wires):
        return False
    for first,last in ((a,b),(b,a)):
        if any(not box_far(x,y,p.radius) and solid_contact(p.piece,p.radius,v)
               for x,p in first.wires for y,v in last.hardware):
            return False
    return all(_hardware_clear(p,x,q,y,router.splice_body_gaps) for x,p in a.hardware for y,q in b.hardware)


def _make_choice(rows,frame):
    swept = tuple((w.conductor,_padded(box,w.radius)) for c in rows for box,w in c.wires)
    access = tuple((c.launch.conductor_id,box) for c in rows for box,_ in c.hardware)
    area = tuple(v for _,v in (*swept,*access))
    occupied = m.Box(tuple(min(b.lo_mm[i] for b in area) for i in range(3)),
                     tuple(max(b.hi_mm[i] for b in area) for i in range(3)))
    return transformed(PartChoice(tuple(c.launch for c in rows),swept,access,occupied),_relative(frame))


def _group_choices(router,banks,frame,quota,rng):
    result = []
    n = len(banks)

    @lru_cache(maxsize=None)
    def compatible(a,i,b,j):
        return _compatible(router,banks[a][i],banks[b][j])

    available = {}
    for i,bank in enumerate(banks):
        for spliced in (False,True):
            seq = tuple(j for j,w in enumerate(bank) if (w.launch.splice is not None)==spliced)
            if seq:
                available[i,spliced] = seq
    flags = tuple(tuple(s for s in (False,True) if (i,s) in available) for i in range(n))
    masks = tuple(islice(product(*flags),128))
    all_crimp = (True,)*n
    if all(True in row for row in flags) and all_crimp not in masks:
        masks = (*masks,all_crimp)
    full = min(120,quota if len(masks)==1 else quota//2) if all_crimp in masks else 0
    regular = max(1,(quota-full)//max(1,len(masks)-bool(full)))
    for mask in sorted(masks,key=lambda v:(sum(v),v)):
        ids = [available[i,s] for i,s in enumerate(mask)]
        order = sorted(range(n),key=lambda i:(len(ids[i]),i))
        selected = {}
        count = 0
        target = min(full if all(mask) else regular,quota-len(result))
        for _ in range(target*2):
            options = {i:rng.sample(ids[i],len(ids[i])) for i in order}
            def assemble(depth):
                if depth==len(order):
                    yield _make_choice(tuple(banks[i][selected[i]] for i in range(n)),frame)
                    return
                i = order[depth]
                for j in options[i]:
                    if all(compatible(k,z,i,j) if k<i else compatible(i,j,k,z) for k,z in selected.items()):
                        selected[i] = j
                        yield from assemble(depth+1)
                        del selected[i]
            candidate = next(assemble(0),None)
            selected.clear()
            if candidate is not None and candidate not in result:
                result.append(candidate)
                count += 1
                if count==target:
                    break
    return result


def _catalogue(inputs: m.Inputs,owner: m.ID) -> tuple[PartChoice, ...]:
    from .router import _Router
    ends = _incidence(inputs,owner)
    if len(ends)<2:
        return ()
    configurations = tuple(islice(_assignments(ends),30))
    quota = max(1,300//max(1,len(configurations)))
    result = []
    rng = Random(40573)
    for picks in configurations:
        data = _scene(inputs,owner,picks)
        if data is None:
            continue
        scene,ends = data
        router = _Router(scene,m.RouteConfig(0,0,0,(),0),0,only=())
        banks = tuple(_catalogue_banks(router,inputs,owner,ends))
        if len(banks)==len(ends) and all(banks):
            result.extend(_group_choices(router,banks,scene.frames[owner],quota,rng))
    def rank(c):
        side = tuple(b-a for a,b in zip(c.footprint.lo_mm,c.footprint.hi_mm))
        return c.splice_count,side[0]*side[1]*side[2],sum(side)
    return tuple(sorted(result,key=rank))


_cache = None


def choices(inputs: m.Inputs,part: m.ID) -> tuple[PartChoice, ...]:
    """Jointly certified launch variants in the named instance's own part coordinates."""
    holds.require_clear()
    global _cache
    if _cache is None or _cache[0] is not inputs:
        _cache = inputs,{}
    owner = part
    if owner not in inputs.schedule.instances:
        matching = tuple(k for k,v in inputs.schedule.instances.items() if v.part_id.value==part)
        if len(matching)!=1:
            return ()
        owner, = matching
    bank = _cache[1]
    if owner not in bank:
        try:
            bank[owner] = _catalogue(inputs,owner)
        except _Refusal:
            bank[owner] = ()
    return bank[owner]

