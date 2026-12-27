"""Geometric proposals that lift a hot spot without moving unrelated wire ends."""
from __future__ import annotations

from dataclasses import replace
from itertools import chain, combinations_with_replacement, islice, permutations
from math import dist, hypot

from .geometry import bounds, length, point, tangent
from .model import Box, SchemaError, Straight
from .scene import add_splices, build_scene
from ._route_clearance import add, dot, scale, shifted, sub
from ._route_field import find_field
from ._route_isolation import _binding
from ._route_plan import _Refusal, _loop_interval, _port, _reversed
from ._route_search import EPS, Port, crossing_detours, direct, fillet, join, offset_corridors


def _distance(box,where):
    return hypot(*(max(a-x,x-b,0.) for x,a,b in zip(where,box.lo_mm,box.hi_mm)))


def _members(options,cid,blocker):
    other = next((k for k,o in options.items() if o.splice is not None and
                  (blocker==o.splice.id or blocker.startswith(o.splice.id+':'))),blocker)
    return (cid,) if cid==other or other not in options else tuple(sorted((cid,other)))


def _movable(r,cid):
    return cid not in r.pinned and r.plans[cid].spec.role.value!='battery_positive'


def _orders(r,options,cid,hit):
    movable = {k for k in options if _movable(r,k)}
    members = tuple(k for k in _members(options,cid,hit.blocker) if k in movable)
    if not members:
        return
    where = hit.where or r.plans[cid].a.point_mm
    def near(k):
        return min(_distance(bounds(w.piece),where) for w in options[k].entries)
    nearby = sorted(movable.difference(members),key=lambda k:(near(k),k))
    expanded = (*members,*nearby[:5-len(members)])
    if len(members)==2:
        yield from ((k,) for k in members)
    for size in range(len(members),len(expanded)+1):
        yield from permutations(expanded[:size])


def _protected(route,n):
    return {i for w in route.loop_witnesses if w.loop.span_index==n
            for i in range(w.translating_piece_indices[0]-1,w.translating_piece_indices[-1]+2)}


def _windows(route,where):
    proposals = []
    for n,span in enumerate(route.spans):
        protected = _protected(route,n)
        boxes = tuple(map(bounds,span.pieces))
        closest = min(range(len(boxes)),key=lambda i:(_distance(boxes[i],where),i))
        allowed = tuple(i for i,p in enumerate(span.pieces) if isinstance(p,Straight) and i not in protected
                        and abs(i-closest)<=5)
        for i,j in combinations_with_replacement(allowed,2):
            if any(k in protected for k in range(i,j+1)):
                continue
            gap = min(_distance(b,where) for b in boxes[i:j+1])
            extent = sum(length(p) for p in span.pieces[i:j+1])
            proposals.append((gap,extent,n,i,j))
    return ((n,i,j) for _,_,n,i,j in sorted(proposals))


def _anchor(plan,piece,terminal,start,surplus):
    if terminal:
        port = _port(plan.a if start else plan.b,surplus)
        return port
    axis = tangent(piece,0.)
    return Port(piece.a_mm,axis,0.) if start else Port(piece.b_mm,scale(axis,-1.),0.)


def _old_section(wire,old):
    if wire in old:
        return True
    p = wire.piece
    if not isinstance(p,Straight):
        return False
    for previous in old:
        q = previous.piece
        if not isinstance(q,Straight) or previous.bundle!=wire.bundle or previous.radius!=wire.radius:
            continue
        along = sub(q.b_mm,q.a_mm)
        denom = dot(along,along)
        if denom==0.:
            continue
        u,v = (dot(sub(x,q.a_mm),along)/denom for x in (p.a_mm,p.b_mm))
        if not 0.<=u<=v<=1. or dist(p.a_mm,point(q,u))>EPS or dist(p.b_mm,point(q,v))>EPS:
            continue
        motion = sub(previous.shift_b,previous.shift_a)
        if (dist(wire.shift_a,add(previous.shift_a,scale(motion,u)))<=EPS
            and dist(wire.shift_b,add(previous.shift_a,scale(motion,v)))<=EPS):
            return True
    return False


def _clear_edit(r,plan,candidate,previous):
    changed = (w for w in r.entries(plan,candidate) if not _old_section(w,previous))
    return next(r._route_contacts(plan,candidate,r.wires,r.withdrawals,entries=changed),None) is None


def _renew(r,plan,route,splice,n,i,j,local_path):
    span = route.spans[n]
    pieces = join((*span.pieces[:i],*local_path,*span.pieces[j+1:]))
    if pieces==span.pieces:
        return None
    if splice is not None:
        spans = (*route.spans[:n],replace(span,pieces=pieces),*route.spans[n+1:])
        active = tuple(r._splice_plans(plan,s,splice.id) for s in spans)
        if any(r._static(p,s.pieces) for p,s in zip(active,spans)) or r._splice_gap(*active,*(s.pieces for s in spans)):
            return None
        candidate = replace(route,spans=spans)
    else:
        loops = []
        original_order = pieces
        if plan.reverse:
            pieces = tuple(_reversed(p) for p in reversed(pieces))
        for old in route.loop_witnesses:
            start = old.translating_piece_indices[0]
            old_arc = span.pieces[old.translating_piece_indices[-1] if plan.reverse else start]
            arc = _reversed(old_arc) if plan.reverse else old_arc
            start = pieces.index(arc)
            group = tuple(range(start,start+len(old.translating_piece_indices)))
            spec = next(s for s in plan.loops if s.id==old.loop.id)
            reserve = r._loop_space(plan,spec)[1]
            interval = _loop_interval(pieces,group,reserve)
            if interval is None:
                return None
            loops.append(replace(old,loop=replace(old.loop,s0_mm=interval[0],s1_mm=interval[1]),
                                 translating_piece_indices=group,payout_straight_index=group[-1]+1))
        intervals,hit = r._bundle_intervals(plan,pieces)
        if hit or r._static(plan,pieces):
            return None
        candidate = r._oriented_result(plan,pieces,tuple(loops),intervals)
        if plan.reverse:
            candidate = replace(candidate,spans=(replace(candidate.spans[0],pieces=original_order),))
    if r._loop_measure(plan,candidate) is not None:
        return None
    # An unrelated old collision on this wire need not be fixed by the same edit.
    # The joint diagnostic scores the whole candidate before retaining it.
    previous = frozenset(r.entries(plan,route))
    return candidate if _clear_edit(r,plan,candidate,previous) else None


def _local(r,option,hit,stop,*,fine):
    plan = r.plans[option.id]
    where = hit.where or plan.a.point_mm
    route,splice = option.route,option.splice
    seen = set()
    step = max(.15,-(hit.upper or 0.)+.08)
    windows = tuple(islice(_windows(route,where),4))
    def proposals():
        for n,i,j in windows:
            if r.budget.order_work>=stop:
                return
            span = route.spans[n]
            pieces = span.pieces
            active = (r._splice_plans(plan,span,splice.id) if splice else
                      replace(plan,a=plan.b,b=plan.a,leads=plan.leads[::-1],reverse=False) if plan.reverse else plan)
            a = _anchor(active,pieces[i],i==0,True,r.surplus)
            b = _anchor(active,pieces[j],j==len(pieces)-1,False,r.surplus)
            inside = pieces[i:j+1]
            if not fine:
                if i==j:
                    axis = tangent(pieces[i],0.)
                    station = dot(sub(where,pieces[i].a_mm),axis)
                    if not a.relief<station<length(pieces[i])-b.relief:
                        continue
                    shapes = chain.from_iterable(crossing_detours(a,b,active.bend,where,delta)
                                                 for delta in (step,max(1.,step*1.4),max(3.,step*2.)))
                else:
                    offsets = (step,step*1.6,max(2.,2.2*step),max(4.,3.*step))
                    shapes = chain(direct(a,b,active.bend,r.turn),
                                   chain.from_iterable(islice(offset_corridors(inside,a,b,d,local_first=True),12) for d in offsets))
                for corners in shapes:
                    if not r.budget.spend():
                        return
                    if path := fillet(corners,a,b,active.bend,r.turn):
                        yield n,i,j,path
                continue
            pad = max(8.,min(25.,active.bend))
            envelope = tuple(bounds(p) for p in inside)
            region = Box(tuple(min(v.lo_mm[k] for v in envelope)-pad for k in range(3)),
                         tuple(max(v.hi_mm[k] for v in envelope)+pad for k in range(3)))
            def spend():
                return r.budget.order_work<stop and r.budget.spend()
            def accept(path):
                return (path!=inside and all(r._clear_search(active,p) for p in path)
                        and r._self(active,path) is None)
            solution = find_field(r.field_workspace,active,a,b,spend=spend,clear=lambda p:r._clear_search(active,p),
                                  sweep_limit=96,window=region,accept=accept)
            if solution.pieces:
                yield n,i,j,solution.pieces
    for n,i,j,path in proposals():
        key = n,i,j,path
        if key in seen:
            continue
        seen.add(key)
        if candidate := _renew(r,plan,route,splice,n,i,j,path):
            yield candidate


def _slide_barrel(r,plan,old,base,witness):
    """Translate the barrel on its axis without moving the bends at either end."""
    a,b = old.route.spans
    p,q = a.pieces[-1],b.pieces[0]
    if not isinstance(p,Straight) or not isinstance(q,Straight):
        return
    axis = tangent(p,1.)
    if dist(tangent(q,0.),axis)>EPS:
        return
    near,far = r.scene.terminals[a.b],r.scene.terminals[b.a]
    room = _port(near,r.surplus).relief-length(p),length(q)-_port(far,r.surplus).relief
    previous = frozenset(r.entries(plan,old.route))
    first = max(.2,-(witness.upper or 0.)+.08)
    sizes = sorted({first,.75,1.5,3.,6.,12.,24.,36.})
    saved = r.scene,r.obstacles
    for s in sizes:
        for delta in (-s,s):
            if not room[0]+EPS<delta<room[1]-EPS:
                continue
            if not r.budget.spend():
                return
            splice = replace(old.splice,origin_mm=shifted(old.splice.origin_mm,axis,delta))
            if not r._splice_space(r._splice_hardware(splice),plan.id):
                continue
            world = add_splices(base,{**r.splices,splice.id:splice})
            r._use_scene(world)
            try:
                first_span = replace(a,pieces=(*a.pieces[:-1],Straight(p.a_mm,r.scene.terminals[a.b].point_mm)))
                last_span = replace(b,pieces=(Straight(r.scene.terminals[b.a].point_mm,q.b_mm),*b.pieces[1:]))
                front,tail = (r._splice_plans(plan,span,splice.id) for span in (first_span,last_span))
                left,right = first_span.pieces,last_span.pieces
                if r._static(front,left) or r._static(tail,right) or r._splice_gap(front,tail,left,right):
                    continue
                route = replace(old.route,spans=(first_span,last_span))
                if not _clear_edit(r,plan,route,previous):
                    continue
            finally:
                r.scene,r.obstacles = saved
                r._obstacle_cache.clear()
            yield route,splice,world


def _alternatives(r,held,base,options,cid,witness,serial,*,fine,quick,retain):
    r._install_choice(held,base)
    r.best,r.hits = None,{}
    ceiling = min(r.budget.limit,r.budget.order_work+(1152 if fine else 224))
    flags = r.graph_end,r.budget.probe_stop
    r.graph_end = r.budget.probe_stop = ceiling
    old = options[cid]
    plan = r.plans[cid]
    try:
        if old.splice is not None:
            world = add_splices(r.scene,{**r.splices,old.splice.id:old.splice})
            r._use_scene(world)
            retained_barrel = r._splice_space((v for v in world.solids.values() if v.owner==old.splice.id),cid)
        else:
            world,retained_barrel = None,True
        binding = _binding(r,cid,old.route,old.splice)
        if quick and old.splice is not None and binding is not None:
            for route,splice,placed in _slide_barrel(r,plan,old,base,witness):
                yield r._option(route,next(serial),splice,placed)
        if retained_barrel and binding is not None:
            if quick:
                for route in _local(r,old,witness,ceiling,fine=False):
                    yield r._option(route,next(serial),old.splice,world)
                if witness.upper is not None and -.99 < witness.upper < 0. and old.splice is None:
                    for route in r._nudge(plan,old,witness):
                        yield r._option(route,next(serial))
            if retain and next(r._route_contacts(plan,old.route,r.wires,r.withdrawals),None) is None:
                yield old
            if fine:
                for route in _local(r,old,witness,ceiling,fine=True):
                    yield r._option(route,next(serial),old.splice,world)
        if not fine:
            return
        if old.splice is not None:
            r._install_choice(held,base)
        for pitch in (6.,4.):
            for route in r._candidates(plan,field_only=True,pitch=pitch):
                if r._loop_measure(plan,route) is None:
                    yield r._option(route,next(serial))
        for route,splice,world in r._splice_candidates(plan,field_only=True,pitch=6.):
            yield r._option(route,next(serial),splice,world)
    finally:
        r.graph_end,r.budget.probe_stop = flags


def _lift(r,options,base,order,witness,serial,*,fine=True):
    held = {cid:o for cid,o in options.items() if cid not in order}
    for i,cid in enumerate(order):
        if not r.budget.spend():
            return None
        candidates = _alternatives(r,held,base,options,cid,witness,serial,
                                   fine=fine,quick=not fine or len(order)>1,retain=i>0)
        with_one = next(candidates,None)
        candidates.close()
        if with_one is None:
            return None
        held[cid] = with_one
    return held


def _landings(r,options,base,cid,hit):
    scheduled = base.inputs.schedule
    placement = base.placement
    conductors = {lid:k for k in options for lid in (r.plans[k].spec.a_landing_id,r.plans[k].spec.b_landing_id)}
    def slot(lid,choice):
        return scheduled.landings[lid].instance_id,choice.terminal_id,choice.slot
    occupied = {slot(lid,s):lid for lid,s in placement.assignments.items()}
    for member in _members(options,cid,hit.blocker):
        plan = r.plans[member]
        if not _movable(r,member):
            continue
        a,b = (plan.spec.b_landing_id,plan.spec.a_landing_id) if plan.reverse else (plan.spec.a_landing_id,plan.spec.b_landing_id)
        ends = ((a,plan.a),(b,plan.b))
        for lid,_ in sorted(ends,key=lambda row:(dist(hit.where,row[1].point_mm) if hit.where else 0.,row[0])):
            before = placement.assignments[lid]
            choices = scheduled.landings[lid].choices.value or ()
            for new in sorted(choices,key=lambda s:(s.terminal_id!=before.terminal_id,s.slot!=before.slot,s.terminal_id,s.slot,s.exit_option_id)):
                if new==before:
                    continue
                taken = occupied.get(slot(lid,new))
                if taken in (None,lid):
                    yield ((lid,new),),(member,)
                    continue
                other = conductors.get(taken)
                if other is None or other==member or not _movable(r,other):
                    continue
                for take in scheduled.landings[taken].choices.value or ():
                    if slot(taken,take)==slot(lid,before):
                        yield tuple(sorted(((lid,new),(taken,take)))),(member,other)


def _landed(r,options,base,edits,order,witness,serial):
    if not r.budget.spend():
        return None
    placement = replace(base.placement,assignments={**base.placement.assignments,**dict(edits)})
    try:
        scene = build_scene(base.inputs,placement,{})
        trial = type(r)(scene,r.config,0)
        trial.budget = r.budget
        trial.preflight()
    except (SchemaError,_Refusal):
        # A scheduled alternative can still violate a shared terminal or a fixed passage.
        return None
    trial.pinned.update(r.pinned)
    trial.loop_shapes.update(r.loop_shapes)
    trial.fanouts.update(r.fanouts)
    trial.fixed = trial._fixed_loops()
    held = _lift(trial,options,scene,order,witness,serial)
    if held is not None:
        return trial,scene,held
    return None
