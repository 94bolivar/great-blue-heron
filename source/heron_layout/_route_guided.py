"""Bind an external geometric proposal to the frozen routing facts, then prove it."""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
from itertools import count, zip_longest
from math import dist, isfinite

from . import codec, holds, model as m
from .geometry import bounds, point
from .scene import add_splices, build_scene
from ._route_clearance import _deepest_pair, add, box_far, line_stations, scale
from ._route_isolation import _binding, _piece_valid
from ._route_lift import _landed, _landings, _lift, _members, _movable, _orders
from ._route_motion import _Hit
from ._route_negotiation import _Congestion, _severity
from ._route_plan import _Refusal, _loop_interval, _reversed
from ._route_search import EPS, join
from .router import _Router, _check_config, _routing_inputs


@dataclass(frozen=True,slots=True)
class _GuidedResult:
    placement: m.Placement | None
    result: m.RouteResult
    violations: tuple[m.RouteFailure,...]
    repairs: tuple[tuple[m.ID,...],...]


def _object(value):
    if not isinstance(value,Mapping):
        raise m.SchemaError('expected a guided-joint object')
    return value


def _real(value):
    if type(value) not in (int,float) or not isfinite(value):
        raise m.SchemaError('guided-joint coordinates and dimensions must be finite numbers')
    return float(value)


def _vec(value):
    if not isinstance(value,(tuple,list)) or len(value)!=3:
        raise m.SchemaError('guided-joint vectors must have three coordinates')
    return tuple(map(_real,value))


def _sequence(value):
    if not isinstance(value,(tuple,list)):
        raise m.SchemaError('expected a guided-joint sequence')
    return value


def _decode(cls,value):
    try:
        data = codec.canonical_bytes(value)
    except (TypeError,ValueError) as error:
        raise m.SchemaError(f'invalid guided {cls.__name__}: {error}') from error
    return codec.decode(cls,data)


def _piece(raw):
    data = _object(raw)
    a,b = _vec(data['a']),_vec(data['b'])
    if 'r' in data:
        n,u = _vec(data['n']),_vec(data['u'])
        radius,sweep = _real(data['r']),_real(data['phi'])
        p = m.Arc(add(a,scale(n,radius)),scale(n,-1.),u,radius,sweep)
        if not _piece_valid(p) or not isfinite(radius*sweep) or not dist(point(p,1.),b)<=EPS:
            raise m.SchemaError('guided arc has inconsistent axes, radius, sweep or endpoint')
        return p
    p = m.Straight(a,b)
    if not _piece_valid(p):
        raise m.SchemaError('guided line must have positive length')
    return p


def _reverse(pieces):
    return tuple(_reversed(p) for p in reversed(pieces))


def _coalesce_lines(pieces):
    canonical,indices = [],[]
    for piece in pieces:
        if (canonical and isinstance(piece,m.Straight) and isinstance(canonical[-1],m.Straight)
            and dist(canonical[-1].b_mm,piece.a_mm)<=EPS):
            merged = join((canonical[-1],piece))
            if len(merged)==1:
                canonical[-1] = merged[0]
                indices.append(len(canonical)-1)
                continue
        indices.append(len(canonical))
        canonical.append(piece)
    return tuple(canonical),tuple(indices)


def _splice_pose(cid,record):
    data = _object(record)
    pose = _decode(m.SplicePlacement,{k:data[k] for k in ('id','conductor_id','part_id','origin_mm','basis')})
    if pose.id!=f'splice:{cid}' or pose.conductor_id!=cid:
        raise m.SchemaError('guided splice owner must match its conductor')
    return pose


def _guided_fold(r,plan,pieces,indices,data,flipped):
    if data is None:
        if plan.loops:
            raise m.SchemaError('guided conductor is missing its mandated service loop')
        return ()
    meta = _object(data)
    if len(plan.loops)!=1 or plan.loops[0].id!=meta['id']:
        raise m.SchemaError('guided loop is not scheduled for this conductor')
    loop, = plan.loops
    group = tuple(_sequence(meta['translating_piece_indices']))
    payout_index = meta['payout_straight_index']
    last = len(pieces)-1
    if len(group)!=3 or any(type(i) is not int or not 0<=i<len(indices) for i in (*group,payout_index)):
        raise m.SchemaError('guided loop requires three in-range indices and a payout straight')
    group = tuple(indices[i] for i in group)
    payout_index = indices[payout_index]
    if flipped:
        group = tuple(last-i for i in reversed(group))
        payout_index = last-payout_index
    i,j,k = group
    if (not 0<i<j<k<last or group!=(i,i+1,i+2) or payout_index!=k+1
        or not all(isinstance(pieces[t],m.Straight) for t in (i-1,j,k+1))
        or not all(isinstance(pieces[t],m.Arc) for t in (i,k))):
        raise m.SchemaError('guided loop indices do not name the folded leg and portal straight')
    portal,reserve = r._loop_space(plan,loop)
    interval = _loop_interval(pieces,group,reserve)
    if interval is None:
        raise _Refusal('no_path','guided loop legs do not cross their reserve',plan.id,(reserve.key,),portal.centre)
    before,after = pieces[i-1],pieces[k+1]
    station = line_stations(before,reserve)[0]
    end = line_stations(after,reserve)[1]
    r.loop_shapes[plan.id] = (m.Straight(point(before,station),before.b_mm),*pieces[i:k+1],
                              m.Straight(after.a_mm,point(after,end)))
    tail = (m.Straight(portal.centre,after.b_mm),) if dist(portal.centre,after.b_mm)>EPS else ()
    r.fanouts[plan.id] = (*tail,*pieces[k+2:])
    witness = m.LoopWitness(m.RouteInterval(loop.id,0,*interval[:2]),loop.min_recoverable_mm.value,
                            r._withdrawal(plan,portal),group,payout_index)
    return (witness,)


def _guided_spliced(r,plan,data,splice,pieces,start,end):
    if data.get('loop') is not None:
        raise m.SchemaError('guided splice cannot also carry a service loop')
    raw = _object(data['splice'])
    split = raw['split']
    if type(split) is not int or not 0<split<len(pieces) or not plan.can_splice:
        raise m.SchemaError('guided splice cannot join the specified spans')
    near,far = (_decode(m.TerminalRef,raw[k]) for k in ('nearTerminal','farTerminal'))
    if near.instance_id!=splice.id or far.instance_id!=splice.id or near==far:
        raise m.SchemaError('guided splice terminals do not belong to its pose')
    for key,ref in (('near',near),('far',far)):
        terminal = r.scene.terminals.get(ref)
        if terminal is None or dist(terminal.point_mm,_vec(raw[key]))>EPS:
            raise m.SchemaError(f'guided splice {key} terminal does not agree with its mounted pose')
    factory, = (t.ref for t,lead in zip(plan.terminals,plan.leads) if lead is not None)
    a,b = (plan.b.ref,plan.a.ref) if plan.reverse else (plan.a.ref,plan.b.ref)
    entry,exit = (near,far) if start==factory else (far,near)
    first,last = plan.splice_profiles()
    left,right = _coalesce_lines(pieces[:split])[0],_coalesce_lines(pieces[split:])[0]
    if start==a:
        spans = m.Span(start,entry,first,left),m.Span(exit,end,last,right)
    else:
        spans = m.Span(end,exit,first,_reverse(right)),m.Span(entry,start,last,_reverse(left))
    return m.Route(plan.id,spans,(splice.id,),(),())


def _guided_wire(r,plan,raw,splice):
    data = _object(raw)
    start,end = (_decode(m.TerminalRef,data[k]) for k in ('start','end'))
    if (start,end) not in ((plan.a.ref,plan.b.ref),(plan.b.ref,plan.a.ref)):
        raise m.SchemaError('guided endpoints do not match the placement assignments')
    pieces = tuple(map(_piece,_sequence(data['pieces'])))
    if not pieces:
        raise m.SchemaError('guided conductor has no centreline')
    if splice is not None:
        route = _guided_spliced(r,plan,data,splice,pieces,start,end)
    else:
        pieces,indices = _coalesce_lines(pieces)
        flip = start!=plan.a.ref
        if flip:
            pieces = _reverse(pieces)
        loops = _guided_fold(r,plan,pieces,indices,data.get('loop'),flip)
        intervals,hit = r._bundle_intervals(plan,pieces)
        if hit is not None:
            raise _Refusal('no_path',hit.text(),plan.id,(hit.blocker,*hit.others),hit.where)
        route = r._oriented_result(plan,pieces,loops,intervals)
    proof = _binding(r,plan.id,route,splice)
    if proof is None:
        raise m.SchemaError('guided route is inconsistent with its approved endpoints, stock profiles or splice')
    return proof,splice


def _issue(cid,hit):
    return m.RouteFailure('no_path',cid,tuple(dict.fromkeys((hit.blocker,*hit.others))),hit.where,
                          hit.text()+'; guided candidate after bounded local repair')


def _worst_rest_pair(r,entry,other,witness):
    # The first overlap is sufficient for rejecting a route, but can point
    # local repair at the wrong piece. Minimize all installed tube pairs.
    best = witness
    for a in entry.entries:
        box = bounds(a.piece)
        for area,b in other.rest.near(box,a.radius+r.gap):
            shared = a.bundle and b.bundle and not a.bundle.isdisjoint(b.bundle)
            required = a.radius+b.radius+(0. if shared else r.gap)
            upper = required+(best.upper or 0.)
            if upper<=0. or box_far(box,area,upper):
                continue
            if contact := _deepest_pair(a.piece,b.piece,upper):
                best = _Hit(other.id,'minimum installed wire tube gap',contact.position,contact.upper-required)
    return best


def _diagnose(r,options,base):
    r._install_choice(options,base)
    first = r._finish()
    hits = [] if first is None else [first]
    for cid,o in sorted(options.items()):
        if o.splice is not None:
            volumes = (v for v in r.scene.solids.values() if v.owner==o.splice.id)
            r.best,r.hits = None,{}
            if not r._splice_space(volumes,cid):
                hits.append((cid,r.best))
    if not hits:
        return ()
    joint = r.routes
    try:
        for cid,route in sorted(joint.items()):
            r.routes = {cid:route}
            if fail := r._finish():
                hits.append(fail)
    finally:
        r.routes = joint
    prices = _Congestion(r,options)
    for (a,b),rows in prices.edges(options).items():
        _,hit = max(rows,key=lambda row:_severity(row[1]))
        if hit.blocker==a:
            hits.append((b,hit))
        elif hit.blocker==b:
            hits.append((a,hit))
        else:
            hits.append((a,hit._replace(blocker=b,others=(hit.blocker,*hit.others))))
    unique = {}
    for cid,hit in hits:
        key = tuple(sorted((cid,hit.blocker))) if hit.blocker in options else (cid,hit.blocker)
        if key not in unique or _severity(hit)>_severity(unique[key][1]):
            unique[key] = cid,hit
    worst = ((cid,_worst_rest_pair(r,options[cid],options[h.blocker],h)
                   if h.blocker in options and h.detail in ('wire tube gap','sampled wire tube overlap') else h)
             for cid,h in unique.values())
    return tuple(sorted(worst,key=lambda x:(-_severity(x[1]),x[0],x[1].blocker)))


def _sites(options,rows):
    sites = {}
    for cid,hit in rows:
        pair = _members(options,cid,hit.blocker)
        key = pair if len(pair)==2 else (cid,hit.blocker)
        if key not in sites or _severity(hit)>_severity(sites[key][1]):
            sites[key] = cid,hit
    return tuple(sites.values())


def _score(options,rows):
    unique = _sites(options,rows)
    return len(unique),sum(_severity(hit) for _,hit in unique),len(rows)


def _tries(r,options,base,rows):
    sites = _sites(options,rows)
    for cid,hit in sites:
        for wire in _members(options,cid,hit.blocker):
            if _movable(r,wire):
                yield (wire,),(),hit,False

    def proposals(cid,hit):
        orders = _orders(r,options,cid,hit)
        landings = _landings(r,options,base,cid,hit)
        for order,move in zip_longest(orders,landings):
            if order is not None:
                yield order,(),hit,True
            if move is not None:
                edits,order = move
                yield order,edits,hit,True
    seen = set()
    for group in zip_longest(*(proposals(cid,hit) for cid,hit in sites)):
        for proposal in group:
            if proposal is not None and proposal not in seen:
                seen.add(proposal)
                yield proposal


def _certify_options(r,base,options,serial):
    residuals = _diagnose(r,options,base)
    repairs = []
    for _ in range(r.config.max_ripups):
        if not residuals or r.budget.order_work>=r.budget.limit:
            break
        best = _score(options,residuals)
        for order,edits,witness,fine in _tries(r,options,base,residuals):
            if r.budget.order_work>=r.budget.limit:
                break
            if edits:
                alternative = _landed(r,options,base,edits,order,witness,serial)
                if alternative is None:
                    continue
                router,scene,candidate = alternative
            else:
                candidate = _lift(r,options,base,order,witness,serial,fine=fine)
                if candidate is None:
                    continue
                router,scene = r,base
            problems = _diagnose(router,candidate,scene)
            if _score(candidate,problems)<best:
                r,base,options,residuals = router,scene,candidate,problems
                repairs.append(order)
                break
        else:
            break
    if residuals:
        failures = tuple(_issue(cid,hit) for cid,hit in residuals)
        failure = failures[0]
        if r.config.max_ripups and r.budget.order_work>=r.budget.limit:
            failure = replace(failure,kind='work_limit')
        return _GuidedResult(base.placement,m.RouteResult({}, {}, failure,r.budget.work),failures,tuple(repairs))
    return _GuidedResult(base.placement,m.RouteResult(dict(sorted(r.routes.items())),dict(sorted(r.splices.items())),None,
                                                       r.budget.work),(),tuple(repairs))


def certify_guided(frozen: m.FrozenInputs,draft: Mapping,config: m.RouteConfig,seed: int) -> _GuidedResult:
    holds.require_clear()
    inputs = _routing_inputs(frozen)
    _check_config(config)
    placement,r,cid = None,None,None
    try:
        if _object(draft)['schema']!='guided-joint/1':
            raise m.SchemaError('expected guided-joint/1')
        if any(c.role.value is None for c in inputs.schedule.conductors.values()):
            raise m.SchemaError('schedule has an unresolved conductor role')
        placement = _decode(m.Placement,draft['placement'])
        routes = _object(draft['routes'])
        if any(not isinstance(key,str) for key in routes):
            raise m.SchemaError('guided conductor identifiers must be strings')
        missing,extra = sorted(inputs.schedule.conductors.keys()-routes.keys()),sorted(routes.keys()-inputs.schedule.conductors.keys())
        if missing or extra:
            raise _Refusal('invalid_scene','guided draft must include exactly the scheduled conductors',None,(*missing,*extra))
        base = build_scene(inputs,placement,{})
        r = _Router(base,config,seed)
        r.preflight()
        splices = {}
        for cid,raw in sorted(routes.items()):
            if (value := _object(raw).get('splice')) is not None:
                p = _splice_pose(cid,value)
                if p.part_id not in (r.plans[cid].spec.splice_part_ids.value or ()):
                    raise m.SchemaError('guided splice part is not scheduled for this conductor')
                splices[p.id] = p
        r._use_scene(add_splices(base,splices) if splices else base)
        serial = count()
        options = {}
        for cid,raw in sorted(routes.items()):
            route,splice = _guided_wire(r,r.plans[cid],raw,splices.get(f'splice:{cid}'))
            options[cid] = r._option(route,next(serial),splice,r.scene)
        r.fixed = r._fixed_loops()
        return _certify_options(r,base,options,serial)
    except _Refusal as error:
        failure = error.failure
    except (KeyError,OverflowError,m.SchemaError) as error:
        failure = m.RouteFailure('invalid_scene',cid,(),None,str(error))
    return _GuidedResult(placement,m.RouteResult({}, {}, failure,0 if r is None else r.budget.work),(failure,),())
