"""Improve a complete, certified harness without losing its feasible solution."""
from __future__ import annotations

from dataclasses import replace
from itertools import combinations, islice, chain
from math import dist, fsum

from .geometry import length, point, tangent
from .model import Arc, Straight
from ._route_clearance import Spatial, scale
from ._route_plan import _loop_interval, _port, _reversed
from ._route_quality import ClearanceGuard, HarnessQuality
from ._route_search import EPS, Port, direct, fillet, join


def _shortcuts(router, plan, old):
    """Remove jogs between existing tangent straights without moving any loop bend."""
    for n,span in enumerate(old.spans):
        active = router._splice_plans(plan,span,old.splice_ids[0]) if old.splice_ids else plan
        pieces = span.pieces
        witness = old.loop_witnesses[0] if old.loop_witnesses else None
        group = witness.translating_piece_indices if witness else ()
        if active.reverse:
            last = len(pieces)-1
            pieces = tuple(_reversed(p) for p in reversed(pieces))
            group = tuple(last-i for i in reversed(group))
        positions = [0.]
        for p in pieces:
            positions.append(positions[-1]+length(p))
        elbows = []
        for i,j in combinations((i for i,p in enumerate(pieces) if isinstance(p,Straight)),2):
            if any(i <= k <= j for k in group):
                continue
            distance = dist(pieces[i].a_mm,pieces[j].b_mm)
            extra = positions[j+1]-positions[i]-distance
            if extra > EPS:
                elbows.append((-extra,i,j))
        for _,i,j in sorted(elbows)[:14]:
            first,last = pieces[i],pieces[j]
            a = _port(active.a,router.surplus) if i == 0 else Port(first.a_mm,tangent(first,0.),0.)
            b = _port(active.b,router.surplus) if j == len(pieces)-1 else Port(last.b_mm,scale(tangent(last,0.),-1.),0.)
            for corners in direct(a,b,active.bend,router.turn):
                if not router.budget.spend():
                    return
                part = fillet(corners,a,b,active.bend,router.turn)
                if (not part or fsum(map(length,part)) >= positions[j+1]-positions[i]-EPS or
                    any(router._blocked(active,p) for p in part)):
                    continue
                replacement = join((*pieces[:i],*part,*pieces[j+1:]))
                if old.splice_ids:
                    spans = list(old.spans)
                    spans[n] = replace(span,pieces=replacement)
                    if router._static(active,replacement) is None:
                        yield replace(old,spans=tuple(spans))
                    continue
                intervals,hit = router._bundle_intervals(plan,replacement)
                if hit or router._static(plan,replacement):
                    continue
                loops = ()
                if witness:
                    start = replacement.index(pieces[group[0]])
                    moved = tuple(range(start,start+len(group)))
                    reserve = router._loop_space(plan,plan.loops[0])[1]
                    measured = _loop_interval(replacement,moved,reserve)
                    if measured is None:
                        continue
                    loops = (replace(witness,loop=replace(witness.loop,s0_mm=measured[0],s1_mm=measured[1]),
                                     translating_piece_indices=moved,payout_straight_index=moved[-1]+1),)
                yield router._oriented_result(plan,replacement,loops,intervals)


def _try(router, quality, guard, cid, stop):
    plan = router.plans[cid]
    if cid in router.pinned or plan.spec.role.value == 'battery_positive':
        return False
    old = router.routes.pop(cid)
    shape = quality.projections[cid]
    seen = {old}
    best = []
    router.graph_end = stop
    router.best, router.hits = None, {}
    try:
        candidates = _shortcuts(router,plan,old)
        if not old.splice_ids:
            candidates = chain(candidates, islice(router._candidates(plan),8))
        for route in candidates:
            if route in seen:
                continue
            seen.add(route)
            pieces = tuple(p for span in route.spans for p in span.pieces)
            if (fsum(map(length,pieces)) > shape.length+quality.saved.mm or
                sum(isinstance(p,Arc) for p in pieces) > shape.bends+quality.saved.bends):
                continue
            trial = {cid: route}
            before, after, projected = quality.measure(trial)
            if quality.improves(before,after):
                best.append((after.cost(), route, before, after, projected))
        for _,route,before,after,projected in sorted(best,key=lambda x:x[0]):
            trial = {cid: route}
            if guard.veto(trial) is not None:
                continue
            router.routes[cid] = route
            if router._finish({cid}) is None:
                guard.accept(trial)
                quality.accept(before,after,projected)
                router.reindex()
                return True
    finally:
        if quality.projections[cid] is shape:
            router.routes[cid] = old
    return False


def _shortness(route):
    pieces = tuple(p for span in route.spans for p in span.pieces)
    return fsum(map(length,pieces)), sum(isinstance(p,Arc) for p in pieces)


def _try_group(router, quality, guard, cid, stop, max_blockers):
    """Find a shorter route ignoring installed wires, then replace its actual blockers with it."""
    plan = router.plans[cid]
    if cid in router.pinned or plan.spec.role.value == 'battery_positive':
        return False
    old = router.routes.pop(cid)
    installed, router.wires = router.wires, Spatial()
    withdrawals, router.withdrawals = router.withdrawals, Spatial()
    router.budget.limit = router.graph_end = router.budget.order_work+(stop-router.budget.order_work)//3
    router.best, router.hits = None, {}
    options = []
    try:
        for candidate in islice(router._candidates(plan),12):
            mm,bends = _shortness(candidate)
            if mm >= quality.projections[cid].length-5.:
                continue
            blockers = {h.blocker for h in router._route_contacts(plan,candidate,installed,withdrawals)}
            if len(blockers) <= max_blockers and not any(
                k in router.pinned or router.routes[k].splice_ids or
                router.plans[k].spec.role.value == 'battery_positive' for k in blockers
            ):
                options.append((mm+12*bends, candidate, tuple(sorted(blockers))))
    finally:
        router.wires,router.withdrawals = installed,withdrawals
        router.routes[cid] = old
        router.budget.limit = stop
        router.budget.exhausted = False
    for _,candidate,blockers in sorted(options,key=lambda x:x[0])[:3]:
        if router.budget.order_work >= stop:
            break
        originals = {k:router.routes.pop(k) for k in blockers}
        trial = {cid:candidate}
        router.routes[cid] = candidate
        router.reindex()
        accepted = False
        try:
            for k in blockers:
                router.graph_end = stop
                p = router.plans[k]
                paths = chain(islice(_shortcuts(router,p,originals[k]),3),islice(router._candidates(p),4))
                def cost(route):
                    mm,bends = _shortness(route)
                    return mm+12*bends
                replacement = min(paths,key=cost,default=None)
                if replacement is None:
                    break
                trial[k] = router.routes[k] = replacement
                router._index_route(k,replacement)
            else:
                before,after,projected = quality.measure(trial)
                if (quality.improves(before,after) and guard.veto(trial) is None and
                    router._finish(trial) is None):
                    guard.accept(trial)
                    quality.accept(before,after,projected)
                    accepted = True
                    return True
        finally:
            if not accepted:
                router.routes.update(originals)
                router.routes[cid] = old
                router.wires,router.withdrawals = installed,withdrawals
    return False


def _detour(route):
    """Rank excess over a chord bound that preserves the designated loop and splice anchors."""
    total = lower = 0.
    for n,span in enumerate(route.spans):
        ps = span.pieces
        total += fsum(map(length,ps))
        w = next((w for w in route.loop_witnesses if w.loop.span_index == n),None)
        if w is None:
            lower += dist(ps[0].a_mm,ps[-1].b_mm)
        else:
            i,j = w.translating_piece_indices[0],w.translating_piece_indices[-1]
            lower += dist(ps[0].a_mm,point(ps[i],0.))+fsum(map(length,ps[i:j+1]))+dist(point(ps[j],1.),ps[-1].b_mm)
    return lower-total, route.conductor_id


def polish(router):
    # Spend only in the successful order's unused allowance; graph expansions and
    # shortcut proposals are counted exactly like the first routing pass.
    budget = router.budget
    original_limit = budget.limit
    available = min(original_limit-budget.order_work, max(256,budget.order_work//2), 10000)
    if available <= 0:
        return
    stop = budget.order_work+available
    batch = min(3000, available//3) if available >= 1600 else 0
    solo = stop-batch
    quality = HarnessQuality(router.routes)
    guard = ClearanceGuard(router)
    quota = max(44,min(220,(available-batch)//len(router.routes)))
    try:
        while budget.order_work < solo:
            improved = False
            for route in sorted(router.routes.values(),key=_detour):
                if budget.order_work >= solo:
                    break
                budget.limit = min(solo,budget.order_work+quota)
                budget.exhausted = False
                improved |= _try(router,quality,guard,route.conductor_id,budget.limit)
            if not improved:
                break
        if batch:
            for route in sorted(router.routes.values(),key=_detour):
                if budget.order_work >= stop:
                    break
                if route.splice_ids:
                    continue
                budget.limit = min(stop,budget.order_work+max(180,batch//6))
                budget.exhausted = False
                _try_group(router,quality,guard,route.conductor_id,budget.limit,2)
    finally:
        budget.limit = original_limit
        budget.exhausted = budget.order_work >= original_limit
