"""Joint, axial-monotone fan-out of a gland's fixed lane stations into its outer terminals."""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
from itertools import combinations
from math import atan, cos, dist, hypot, sin, sqrt
from types import MappingProxyType
from typing import NamedTuple

import numpy as np
from scipy.optimize import least_squares

from . import holds
from .geometry import bounds, length, point
from .model import Arc, Box, Inputs, Placement, Pose, ResolvedTerminal, RouteConfig, Straight
from .scene import build_scene
from ._route_clearance import ZERO, Spatial, add, box_far, dot, local, motion_bounds, move, pair_contact, scale, shifted, sub
from ._route_motion import _Wire
from ._route_plan import _Passage, _need, _passage, _placed, _terminal, _wire_size
from ._route_search import EPS, SHORT, join


_AXIS = (0.,0.,-1.)
_BEND_MARGIN = .06
_SPLIT = .02


class _Exterior(NamedTuple):
    id: str
    b: ResolvedTerminal
    radius: float
    bend: float
    passages: tuple[_Passage,...]

    @property
    def terminals(self):
        return (self.b,)


class FanoutChoice(NamedTuple):
    gland: str
    signature: tuple
    tails: tuple
    length_mm: float


def _parameters(x,y,radius):
    # tan(turn/2), using the smaller root without cancellation. An S
    # consists of two equal-radius bends with a tangent bridge between them.
    d = x*x-y*(4*radius-y)
    half = y/(x+np.sqrt(np.maximum(d,1.e-12)))
    sine = 2*half/(1+half**2)
    cosine = (1-half**2)/(1+half**2)
    return sine,cosine,2*radius*half**2/(1+half**2),d


def _samples(a,delta,x,r,z):
    y = np.maximum(np.linalg.norm(delta,axis=1),EPS)
    sine,cosine,dy,d = _parameters(x,y,r)
    dx = r*sine
    t = np.clip(z,0.,x[:,None]); rest = x[:,None]-t
    r = r[:,None]
    first = r-np.sqrt(np.maximum(0.,r*r-np.minimum(t,dx[:,None])**2))
    last = y[:,None]-r+np.sqrt(np.maximum(0.,r*r-np.minimum(rest,dx[:,None])**2))
    middle = dy[:,None]+(t-dx[:,None])*(sine/np.maximum(cosine,EPS))[:,None]
    offset = np.where(t<dx[:,None],first,np.where(rest<dx[:,None],last,middle))
    invalid = np.minimum(d,0.)/x + np.minimum(x-2*dx-2*SHORT,0.)
    return a[:,None,:]+(offset/y[:,None])[...,None]*delta[:,None,:],invalid


def _s_bend(a,b,radius,turn):
    delta = sub(b,a)
    x = dot(delta,_AXIS)
    side = sub(delta,scale(_AXIS,x))
    y = hypot(*side)
    if y < EPS:
        return (Straight(a,b),) if x > SHORT else ()
    d = x*x-y*(4*radius-y)
    if x <= SHORT or d <= 0.:
        return ()
    theta = 2*atan(y/(x+sqrt(d)))
    s,c = sin(theta),cos(theta)
    if theta > turn or c <= EPS or x-2*radius*s < SHORT:
        return ()
    v = scale(side,1/y)
    middle = add(scale(_AXIS,c),scale(v,s))
    first = Arc(shifted(a,v,radius),scale(v,-1.),_AXIS,radius,theta)
    p = point(first,1.)
    q = shifted(p,middle,(x-2*radius*s)/c)
    radial = sub(scale(v,c),scale(_AXIS,s))
    last = Arc(shifted(q,radial,-radius),radial,middle,radius,theta)
    return first,Straight(p,q),last


def _tails(stations,bends,before,after,turn,mid):
    tails = []
    for (start,end),bend,near,far,hub in zip(stations,map(float,bends),map(float,before),map(float,after),mid):
        a,b = shifted(start,_AXIS,near),shifted(end,_AXIS,-far)
        if hub is None:
            path = _s_bend(a,b,bend,turn)
        else:
            middle = (float(hub[0]),float(hub[1]),a[2]+(b[2]-a[2])*float(hub[2]))
            a_hub,b_hub = shifted(middle,_AXIS,-_SPLIT/2),shifted(middle,_AXIS,_SPLIT/2)
            front,tail = _s_bend(a,a_hub,bend,turn),_s_bend(b_hub,b,bend,turn)
            path = (*front,Straight(a_hub,b_hub),*tail) if front and tail else ()
        if not path:
            return ()
        tails.append(join((Straight(start,a),*path,Straight(b,end))))
    return tuple(tails)


def _proposals(stations,bends,radii,before,after,gap,turn):
    start = np.array([a for a,_ in stations]); end = np.array([b for _,b in stations])
    L = start[:,2]-end[:,2]-before-after
    count = len(start)
    yield _tails(stations,bends,before,after,turn,(None,)*count)
    if np.any(L <= 4*SHORT) or count<2:
        return
    start,end = start[:,:2],end[:,:2]
    z = np.arange(0.,float(L.max())+.5,.65)[None,:]
    a,b = np.asarray(tuple(combinations(range(count),2))).T
    required = (radii[a]+radii[b]+gap)[:,None]
    end_room = np.minimum(np.linalg.norm(start[a]-start[b],axis=1),np.linalg.norm(end[a]-end[b],axis=1))
    margin = np.clip((end_room[:,None]-required)*.75,.005,_BEND_MARGIN)

    def residual(flat):
        values=flat.reshape(count,3)
        mid = values[:,:2]
        x = L*values[:,2]
        left,bad_a = _samples(start,mid-start,x-_SPLIT/2,bends,z)
        right,bad_b = _samples(mid,end-mid,L-x-_SPLIT/2,bends,z-x[:,None]-_SPLIT/2)
        path = np.where((z<=x[:,None])[...,None],left,right)
        near = []
        for shift in range(1+int(required.max()/.65)):
            indices = ((a,b),) if not shift else ((a,b),(b,a))
            for p,q in indices:
                delta = path[p,shift:]-path[q,:path.shape[1]-shift]
                actual = np.sqrt(np.sum(delta*delta,axis=2)+(shift*.65)**2)
                near.append(np.minimum(actual-required-margin,0.).ravel())
        return np.concatenate((*near,8*bad_a,8*bad_b))

    middle = (start+end)/2
    centres = np.column_stack((middle,np.full(count,.5)))
    quarter = np.column_stack((-start[:,1],start[:,0]))
    # A 180-degree exchange has no useful arithmetic midpoint. Rotate the
    # intermediate cross-section out past the stationary central lane instead.
    if np.allclose(start,-end,atol=EPS,rtol=0.):
        for factor in (3.4,-3.4,4.1,-4.1):
            hub = np.column_stack((factor*quarter,np.full(count,.5)))
            yield _tails(stations,bends,before,after,turn,hub)
    width = max(12.,float(np.abs(middle).max())+8.)
    low = np.tile((-width,-width,.21),count); high = np.tile((width,width,.79),count)
    rng = np.random.default_rng(2026)
    best,least = centres, float('inf')
    for i in range(10):
        perturb = np.zeros((count,3)) if i==0 else rng.normal(size=(count,3))*(
            (.28,.28,.015) if i%3 else (1.8,1.8,.075))
        guess = np.clip(((best if i%3 else centres)+perturb).ravel(),low,high)
        fit = least_squares(residual,guess,bounds=(low,high),max_nfev=65,ftol=1.e-5,xtol=1.e-5)
        hub = fit.x.reshape(count,3)
        if fit.cost<least:
            best,least = hub,fit.cost
        yield _tails(stations,bends,before,after,turn,hub)


def _enough(wires,gap):
    for a,b in combinations(wires,2):
        clearance = a[0].radius+b[0].radius+gap
        for p in a:
            here = bounds(p.piece)
            for q in b:
                if not box_far(here,bounds(q.piece),clearance) and pair_contact(p.piece,q.piece,clearance):
                    return False
    return True


def _signature(frame,links):
    def snap(x): return tuple(round(v,8)+0. for v in x)
    result = []
    for link in links:
        if len(link.passages)!=1:
            return ()
        w, = link.passages
        b = link.b
        if hypot(*add(frame.basis[2],w.axis))>EPS or dist(frame.basis[2],b.outward_axis)>EPS:
            return ()
        result.append((link.id,snap(local(frame,w.centre)),snap(local(frame,b.point_mm)),
                       link.radius,link.bend,w.after,b.required_straight_mm))
    return tuple(result)


def _options(gland,signature,gap,turn,surplus,payout):
    if not signature:
        return ()
    ids,a,b,radii,bends,before,after = zip(*signature)
    stations = tuple(zip(a,b))
    near = np.asarray(before)+.05; far = np.asarray(after)+surplus+.05
    options = {}
    for paths in _proposals(stations,np.asarray(bends),np.asarray(radii),near,far,gap,turn):
        if not paths:
            continue
        # In the translating frame only the first straights change: each
        # becomes longer upstream on its own axis, never anywhere else. The
        # full extension is a superset of the shape at all earlier stations.
        upstream = scale(_AXIS,-payout)
        tracks = tuple((_Wire(cid,r,move(tail[0],upstream,ZERO)),
                        *(_Wire(cid,r,p) for p in tail[1:])) for cid,r,tail in zip(ids,radii,paths))
        if not _enough(tracks,gap):
            continue
        size = sum(length(p) for tail in paths for p in tail)
        options[paths] = FanoutChoice(gland,signature,tuple(zip(ids,paths)),size)
        if len(options)>=4:
            break
    return tuple(sorted(options.values(),key=lambda option:option.length_mm))


def _world_tails(frame,option):
    return tuple((cid,tuple(_placed(p,frame) for p in pieces)) for cid,pieces in option.tails)


def _certificate(router,loop,tails,links):
    axis = router._withdrawal(links[0],links[0].passages[0])
    payout = _need(loop.min_recoverable_mm.value,loop.id)
    step = scale(axis,payout)
    wires = []
    for (cid,tail),link in zip(tails,links):
        terminal = (link.b,)
        for i,piece in enumerate(tail):
            wire = _Wire(cid,link.radius,piece,None,ZERO if i==0 else step,step)
            if hit := (router.hits_solid(link,piece,terminals=terminal) or router._sweep_wire(link,wire)):
                return cid,hit
            wires.append(wire)
    if hit := router._hardware(tails,axis,payout,wires):
        return tails[0][0],hit
    return None


def _reduced(inputs,loop):
    s,enc,r = inputs.schedule,inputs.enclosure,inputs.rules
    group = {loop.gland_id}
    dependents = {}
    for record in enc.worn_keepouts:
        if record.owner_id==loop.gland_id:
            for k,off in enc.hand_offs.items():
                if off.reserve_id==record.id:
                    group.add(k)
    while True:
        more = {id:opts[0] for id,instance in s.instances.items() if id not in group and
                (opts:=tuple(m for m in instance.mount_ids.value or () if m.partition(':')[0] in group)) and len(opts)==1}
        if not more:break
        dependents.update(more);group.update(more)
    case = next(i.id for i in s.instances.values() if i.role=='enclosure')
    keep = group | {case}
    assignments,outer,landings,conductors = {},{},{},{}
    for cid in _need(loop.members.value,loop.id):
        c = s.conductors[cid]
        if c.role.value is None:
            return None
        conductors[cid] = c
        ends=tuple(s.landings[id] for id in (c.a_landing_id,c.b_landing_id))
        landings.update((x.id,x) for x in ends)
        outside=tuple(x for x in ends if x.instance_id in group)
        if len(outside)!=1 or len(outside[0].choices.value or ())!=1:
            return None
        end, = outside
        outer[cid] = end.id;assignments[end.id] = end.choices.value[0]
    part = replace(inputs,enclosure=replace(enc,fixed_poses={k:v for k,v in enc.fixed_poses.items() if k in keep},
                        hand_offs={k:v for k,v in enc.hand_offs.items() if k in group},
                        worn_keepouts=tuple(v for v in enc.worn_keepouts if v.owner_id in keep)),
                   schedule=replace(s,instances={k:v for k,v in s.instances.items() if k in keep},conductors=conductors,
                                landings=landings,branches={},dt_assemblies={k:v for k,v in s.dt_assemblies.items() if k in group},
                                fixed_connections=()),
                   rules=replace(r,loops={loop.id:loop},penetrations={loop.gland_id:r.penetrations[loop.gland_id]},
                                 bundles={k:v for k,v in r.bundles.items() if v.mount_instance_id==loop.gland_id}))
    return part,outer,assignments,dependents


_GuideKey = tuple[str,str,int]
_SweptChoice = tuple[tuple[str,Box],...]
_GuideChoices = Mapping[_GuideKey,tuple[_SweptChoice,...]]
_Catalogue = tuple[Inputs,tuple[FanoutChoice,...],_GuideChoices]
_cache: _Catalogue | None = None


def _swept_boxes(option,payout):
    radii = {link[0]:link[3] for link in option.signature}
    step = scale(_AXIS,payout)
    pieces = []
    for cid,tail in option.tails:
        radius = radii[cid]
        for i,piece in enumerate(tail):
            area = motion_bounds(bounds(piece),ZERO if i==0 else step,step)
            pieces.append((cid,Box(tuple(x-radius for x in area.lo_mm),tuple(x+radius for x in area.hi_mm))))
    return tuple(pieces)


def _catalogue(inputs: Inputs) -> _Catalogue:
    from .router import _Router
    holds.require_clear()
    global _cache
    if _cache is not None and _cache[0] is inputs:
        return _cache
    result,aliases,payouts = {},{},{}
    for loop in sorted(inputs.rules.loops.values(),key=lambda x:x.id):
        reduced = _reduced(inputs,loop)
        if reduced is None:
            continue
        part,outer,assignments,dependents = reduced
        gland = loop.gland_id
        payout = payouts[gland] = _need(loop.min_recoverable_mm.value,loop.id)
        case = next(i.id for i in part.schedule.instances.values() if i.role=='enclosure')
        up = next(iter(sorted(part.enclosure.worn_frames)))
        walls = inputs.schedule.instances[gland].mount_ids.value or ()
        measured = any(x.position_mm.value is not None for x in part.enclosure.hand_offs.values())
        for mount in (m for m in part.enclosure.fixed_mounts if m.id in walls):
            allowed = mount.allowed_turns.value or ()
            turns = allowed if part.enclosure.hand_offs else allowed[:1]
            for turn in turns:
                poses={id:Pose(m,0.,0.,0) for id,m in dependents.items()}
                poses[gland] = Pose(mount.id,0.,72.,turn)
                scene = build_scene(part,Placement(up,poses,assignments,{}),{})
                r = _Router(scene,RouteConfig(0,0,0,(),0),0,only=())
                links = []
                for cid in _need(loop.members.value,loop.id):
                    conductor = part.schedule.conductors[cid]
                    terminal,_ = _terminal(scene,outer[cid],cid)
                    via = tuple(part.rules.waypoints[k] for k in _need(conductor.via.value,cid) if
                                part.rules.waypoints[k].mount_instance_id==gland)
                    if len(via)!=1:
                        break
                    w = _passage(scene,via[0],r.surplus,cid)
                    if dot(w.axis,scene.frames[gland].basis[2])>0.:
                        w = w._replace(axis=scale(w.axis,-1.),before=w.after,after=w.before)
                    radius,bend = _wire_size(part,_need(conductor.profile_id.value,cid),cid)
                    link = _Exterior(cid,terminal,radius,bend,(w,))
                    links.append(link)
                    r.permissions[cid] = r._plan_permissions(cid,(terminal,),(loop,))
                    r.plans[cid] = link
                if len(links)!=len(outer):
                    continue
                frame = scene.frames[gland]
                signature = _signature(frame,links)
                if not signature:
                    continue
                key = gland,signature
                if not measured:
                    for linked_turn in ((turn,) if part.enclosure.hand_offs else allowed):
                        aliases[gland,mount.id,linked_turn] = key
                if key in result:
                    continue
                proposed = _options(gland,signature,r.gap,r.turn,r.surplus,payout)
                shell = {k for link in links for k in link.passages[0].shell}
                obstacles = Spatial()
                for box,v in r.obstacles.entries:
                    if v.owner!=case or v.key in shell:
                        obstacles.add(box,v)
                r.obstacles = obstacles
                result[key] = tuple(option for option in proposed if
                    _certificate(r,loop,_world_tails(frame,option),links) is None)
    options = tuple(sorted((option for group in result.values() for option in group),
                           key=lambda x:(x.gland,x.length_mm,x.signature)))
    envelopes = {key:tuple(_swept_boxes(option,payouts[key[0]]) for option in group) for key,group in result.items()}
    guide = MappingProxyType({pose:envelopes[key] for pose,key in sorted(aliases.items()) if envelopes[key]})
    _cache = inputs,options,guide
    return _cache


def choices(inputs: Inputs) -> tuple[FanoutChoice,...]:
    """Certified manufacture-local choices, keyed by resolved intrinsic geometry."""
    return _catalogue(inputs)[1]


def guide_choices(inputs: Inputs) -> _GuideChoices:
    """Conservative local occupancy maps, ordered like the exact joint choices."""
    return _catalogue(inputs)[2]


def pinned(router):
    candidates = choices(router.scene.inputs)
    for loop in sorted(router.rules.loops.values(),key=lambda x:x.id):
        members = loop.members.value
        if not members or not all(cid in router.plans for cid in members):
            continue
        links = tuple(router.plans[cid] for cid in members)
        frame = router.scene.frames[loop.gland_id]
        signature = _signature(frame,links)
        for option in candidates:
            if option.gland!=loop.gland_id or option.signature!=signature:
                continue
            tails = _world_tails(frame,option)
            if _certificate(router,loop,tails,links) is None:
                yield from tails
                break
