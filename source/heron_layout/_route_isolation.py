"""Recheck one isolated path without admitting a partial layout."""
from __future__ import annotations

from dataclasses import replace
from math import dist, hypot

from .geometry import length, point
from .model import Arc, ID, Route, SchemaError, SplicePlacement, Straight
from .scene import add_splices
from ._route_clearance import cross, dot
from ._route_plan import _reversed
from ._route_search import EPS

IsolationProof = tuple[Route, SplicePlacement | None]


def _piece_valid(piece):
    if isinstance(piece,Straight):
        return length(piece)>EPS
    return (isinstance(piece,Arc) and piece.radius_mm>0. and piece.sweep_rad>0.
            and abs(hypot(*piece.radial0)-1.)<=EPS and abs(hypot(*piece.tangent0)-1.)<=EPS
            and abs(dot(piece.radial0,piece.tangent0))<=EPS)


def _binding(r,cid,route,splice):
    if route.conductor_id!=cid or not route.spans or any(not s.pieces or not all(map(_piece_valid,s.pieces)) for s in route.spans):
        return None
    plan = r.plans[cid]
    a,b = (plan.b.ref,plan.a.ref) if plan.reverse else (plan.a.ref,plan.b.ref)
    if route.spans[0].a!=a or route.spans[-1].b!=b:
        return None
    if splice is None:
        if not plan.direct or route.splice_ids or len(route.spans)!=1 or route.spans[0].profile_id!=plan.profile:
            return None
        if any(w.loop.span_index!=0 for w in route.loop_witnesses):
            return None
        pieces = route.spans[0].pieces
        if plan.reverse:
            pieces = tuple(_reversed(p) for p in reversed(pieces))
        # A witness may change an approach, but not the certified joint fold.
        for witness in route.loop_witnesses:
            loop = next((w for w in plan.loops if w.id==witness.loop.id),None)
            indices = witness.translating_piece_indices
            shape = r.loop_shapes.get(cid)
            if (loop is None or witness.payout_mm!=loop.min_recoverable_mm.value or shape is None
                or len(indices)!=3 or any(i<0 or i>=len(pieces) for i in indices)):
                return None
            if plan.reverse:
                indices = tuple(len(pieces)-1-i for i in reversed(indices))
            if any(dist(point(pieces[i],t),point(q,t))>EPS
                   for i,q in zip(indices,shape[1:-1]) for t in (0.,.5,1.)):
                return None
        intervals,hit = r._bundle_intervals(plan,pieces)
        if hit is not None:
            return None
        if plan.reverse:
            total = sum(map(length,pieces))
            intervals = tuple(sorted((replace(t,s0_mm=total-t.s1_mm,s1_mm=total-t.s0_mm) for t in intervals),
                                     key=lambda t:(t.s0_mm,t.s1_mm,t.id)))
        return route if route.bundle_intervals==intervals else replace(route,bundle_intervals=intervals)
    if (route.splice_ids!=(splice.id,) or len(route.spans)!=2 or route.bundle_intervals or route.loop_witnesses
        or not plan.can_splice or splice.conductor_id!=cid or splice.part_id not in plan.spec.splice_part_ids.value):
        return None
    u,v,w = splice.basis
    if any(abs(hypot(*e)-1.)>EPS for e in splice.basis) or abs(dot(u,v))>EPS or dist(cross(u,v),w)>EPS:
        return None
    first,last = route.spans
    start,end = first.b,last.a
    if start.instance_id!=splice.id or end.instance_id!=splice.id or start.terminal_id==end.terminal_id:
        return None
    part = r.scene.inputs.parts[splice.part_id]
    if part.role_tags.value!=('splice',) or len(part.terminals)!=2:
        return None
    terminals = {t.id:t for t in part.terminals}
    ta,tb = terminals.get(start.terminal_id),terminals.get(end.terminal_id)
    if ta is None or tb is None or not any(e.kind=='common' and {e.a_node,e.b_node}=={ta.electrical_node,tb.electrical_node}
                                           for e in part.internal_edges):
        return None
    for span,ref,term,profile in zip((first,last),(start,end),(ta,tb),plan.splice_profiles()):
        if span.profile_id!=profile or not any(opt.id==ref.option_id and opt.slot==ref.slot
                                               and profile in (opt.allowed_profiles.value or ()) for opt in term.options):
            return None
    return route


class _IsolationTrials:
    def __init__(self,r):
        self.router = r
        self.base = r.scene

    def check(self,route: Route,splice: SplicePlacement | None, *, replay: bool = False):
        r = self.router
        cid = route.conductor_id
        original = r.routes,r.splices,r.obstacles
        splices = None if splice is None else {**r.splices,splice.id:splice}
        if splices is not None:
            world = add_splices(self.base,splices)
            if replay and not r._splice_space((v for v in world.solids.values() if v.owner==splice.id),cid):
                return cid,r.best
            r._use_scene(world)
            r.splices = splices
        r.routes = {**r.routes,cid:route}
        try:
            # A new moving assembly or splice body can alter the pinned proof.
            if hit := r._finish(None if splice is not None or route.loop_witnesses else {cid}):
                return hit
            if replay:
                for w in r.entries(r.plans[cid],route):
                    if hit := r._wires_near(w,r.fixed):
                        return cid,hit
            return None
        finally:
            r.routes,r.splices,r.obstacles = original
            if splices is not None:
                r.scene = self.base
                r._obstacle_cache.clear()

    def replay(self,cid: ID,proof: IsolationProof) -> IsolationProof | None:
        route,splice = proof
        r = self.router
        route = _binding(r,cid,route,splice)
        if route is None:
            return None
        r.best,r.hits = None,{}
        try:
            if self.check(route,splice,replay=True) is None:
                return route,splice
        except SchemaError:
            # A stored splice may no longer resolve in the child's scene.
            return None
        return None
