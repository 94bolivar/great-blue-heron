"""Bounded routing over resolved geometry, without validator decisions or caches."""
from __future__ import annotations

from collections.abc import Collection, Mapping
from dataclasses import dataclass, replace
from itertools import count, islice, product
from math import acos, asin, dist, hypot, isfinite, pi, sin, sqrt
from random import Random

from . import codec, holds
from .geometry import bounds, length, point, tangent
from .model import (ApprovalError, Arc, Box, Cylinder, FrozenInputs, ID, Inputs, Placement, Route, RouteConfig,
                    RouteFailure, RouteResult, RouteInterval, Scene, SchemaError, Span, Straight)
from .scene import build_scene
from ._route_clearance import (AXES, ZERO, Spatial, add, box_far, cross, dot, line_inside, line_stations, local,
                               motion_bounds, move, pair_contact, portion_near, scale, shifted, solid_contact, sub,
                               support, swept_box, unit)
from ._route_board import pinned as pinned_board
from ._route_bundle import _BundledLoops
from ._route_candidates import _CandidatePaths
from ._route_exit import box_shadow, compulsory_plane, cylinder_shadow, union_shadow
from ._route_fanout import pinned as pinned_fanouts
from ._route_field import FieldWorkspace
from ._route_isolation import IsolationProof, _IsolationTrials
from ._route_motion import _Hit, _MovingLinks, _Wire
from ._route_negotiation import _NegotiatedPaths
from ._route_polish import polish
from ._route_search import EPS, fillet
from ._route_unfused import pinned, pair_ids
from ._route_plan import (_Refusal, _need, _key, _required_geometry, _plans, _assemblies, _zones,
                          _loop_interval, _port, _profiled, _reversed)
from ._route_splice import _Splices
from ._route_part_paths import _PartFanPaths
 
 
@dataclass(slots=True)
class _Budget:
    limit: int
    work: int = 0
    order_work: int = 0
    exhausted: bool = False
    probe_stop: int | None = None

    def spend(self):
        if self.order_work >= self.limit:
            self.exhausted = True
            return False
        if self.probe_stop is not None and self.order_work >= self.probe_stop:
            return False
        self.order_work += 1
        self.work += 1
        return True

    def restart(self):
        self.order_work = 0
        self.exhausted = False
        self.probe_stop = None


_COMPARED = 4  # clear paths weighed against each other for one wire
_SWEEP_PROBES = 48  # an unresolved search candidate never consumes the final proof budget


class _Router(_MovingLinks,_Splices,_BundledLoops,_CandidatePaths,_NegotiatedPaths,_PartFanPaths):
    def __init__(self,scene,config,seed,*,only=None):
        self.scene, self.config, self.rng = scene, config, Random(seed)
        self.rules = scene.inputs.rules
        _required_geometry(scene)
        self.surplus, self.gap, self.turn = (_need(self.rules.limits[k].value, k) for k in
                                            ('straight_surplus_mm', 'wire_gap_mm', 'max_turn_rad'))
        self.plans = _plans(scene,self.surplus,only)
        self.assemblies = _assemblies(scene)
        self.zones = _zones(scene, self.assemblies)
        self.budget = _Budget(config.max_expansions)
        self.routed_peak = 0
        self.certified_peak = 0
        self.preflight_ok = False
        self.wide_search = False
        self.search_price = None
        self.stock_field_blocked = False
        self.alone = 0
        self.isolation_failures = ()
        self.rounds = []
        self.obstacles = Spatial()
        self.stubs = Spatial()
        self.fronts = Spatial()
        self.fixed = self.stubs
        self.fanouts = {}
        self.loop_shapes = {}
        self.loop_choices = {}
        self.routes = {}
        self.splices = {}
        self.splice_templates = {}
        self.splice_strokes = None
        self.splice_body_gaps = tuple(_need(self.rules.limits[k].value,k) for k in
                                      ('body_nominal_gap_mm','body_inflated_gap_mm'))
        self.pinned = set()
        self.prefixes = {}
        self.fan_active = {}
        self.fan_starts = {}
        self.fan_wires = ()
        self.fan_seed = {}
        self.candidate_limit = config.candidate_limit
        self.graph_share = max(64, config.max_expansions//12)
        self.graph_end = self.graph_share
        self.best = None
        self.hits = {}
        self.limits = tuple(bounds(v) for v in scene.free_cells)
        if not self.limits:
            raise _Refusal('invalid_scene', 'missing enclosure free cells')
        self.inner_lo = tuple(min(b.lo_mm[i] for b in self.limits) for i in range(3))
        self.inner_hi = tuple(max(b.hi_mm[i] for b in self.limits) for i in range(3))
        self.permissions = {}
        self.lanes = {}
        self.bundle_members = {k: frozenset(_need(b.member_ids.value,k)) for k,b in self.rules.bundles.items()}
        self.relief = {k: [] for k,b in self.rules.bundles.items() if b.sleeve_od_mm is not None}
        self.relief_members = {}
        self._obstacle_cache = {}
        for _, v in sorted(scene.solids.items()):
            if v.kind not in ('cutout', 'hot_zone'):
                self.obstacles.add(bounds(v), v)
        for k, bundle in sorted(self.rules.bundles.items()):
            members = _need(bundle.member_ids.value,k)
            self.lanes[k] = tuple(_need(scene.solids.get(_key(bundle.mount_instance_id,l)),l)
                                  for l in bundle.local_lane_volume_ids)
            if bundle.sleeve_od_mm is None:
                jackets = [id for id in self.relief if self.rules.bundles[id].mount_instance_id == bundle.mount_instance_id
                           and self.bundle_members[k] <= self.bundle_members[id]]
                if len(jackets) != 1:
                    raise _Refusal('invalid_scene', 'unsleeved lane has no unique jacketed bundle at its fitting', None, (k,))
                self.relief[jackets[0]].append(k)
                for lane in self.lanes[k]:
                    self.relief_members.setdefault(lane.key,set()).update(members)
                continue
            sleeve = _need(bundle.sleeve_od_mm.value,k)
            limit = _need(bundle.pack_limit_mm.value,k)
            if sleeve > limit:
                raise _Refusal('no_path', f'sleeve exceeds bundle pack limit by {sleeve-limit:g} mm', None, (k,))
            for cid in members:
                if cid not in self.plans:
                    continue
                plan = self.plans[cid]
                w = next((w for w in plan.passages if w.bundle == k and w.owner == bundle.mount_instance_id), None)
                if w is None:
                    raise _Refusal('invalid_scene', 'bundle member lacks its declared lane station', cid, (k,))
                f = scene.frames[w.owner]
                d = sub(w.centre,f.origin_mm)
                offset = hypot(*cross(d,w.axis))
                if offset+plan.radius > sleeve/2:
                    raise _Refusal('no_path', f'wire exceeds the sleeve section by {offset+plan.radius-sleeve/2:g} mm',
                                   cid, (k,), w.centre)
        for cid, plan in self.plans.items():
            self.permissions[cid] = self._plan_permissions(cid,(plan.a,plan.b),plan.loops)
        self.reindex()
        self.field_workspace = FieldWorkspace(self)

    def _plan_permissions(self,cid,terminals,loops):
        keys = {_key(loop.gland_id,loop.reserve_id) for loop in loops}
        keys.update(key for key,wires in self.zones.wires.items() if cid in wires)
        for term in terminals:
            handoff = self.scene.inputs.enclosure.hand_offs.get(term.ref.instance_id)
            if handoff is not None:
                keys.add(handoff.reserve_id)
        return keys

    def reindex(self):
        self.wires = Spatial()
        self.withdrawals = Spatial()
        for cid, route in sorted(self.routes.items()):
            self._index_route(cid,route)

    def _index_route(self,cid,route):
        for wire in self.entries(self.plans[cid],route):
            box = bounds(wire.piece)
            self.wires.add(box,wire,wire.radius)
            if wire.shift_a!=ZERO or wire.shift_b!=ZERO:
                self.withdrawals.add(motion_bounds(box,wire.shift_a,wire.shift_b),wire,wire.radius)

    def record(self, hit):
        self.best = hit
        self.hits[hit.blocker] = self.hits.get(hit.blocker, 0)+1

    def _owned_passage(self, plan, piece, v, box):
        if not isinstance(piece, Straight) or v.kind in ('reserve', 'bundle_lane', 'external_keepout'):
            return False
        for w in plan.passages:
            if not w.portal or (v.owner != w.owner and v.key not in w.shell):
                continue
            if abs(dot(tangent(piece, 0.), w.axis)) < 1-EPS:
                continue
            part = portion_near(piece, box, plan.radius)
            if part is None:
                return True
            portal = self.scene.portals[w.portal]
            if not line_inside(part, portal, plan.radius):
                continue
            if v.key not in w.shell or all(line_inside(part, self.scene.solids[k], plan.radius, section=True) for k in w.cutouts):
                return True
        return False

    @staticmethod
    def _leaves_terminal(piece, terminal):
        if not isinstance(piece,Straight):
            return False
        p,axis = terminal.point_mm,terminal.outward_axis
        return (dist(piece.a_mm,p) <= EPS and dist(tangent(piece,0.),axis) <= EPS or
                dist(piece.b_mm,p) <= EPS and dist(tangent(piece,1.),scale(axis,-1.)) <= EPS)

    def _terminal_contact(self, piece, terminal, v):
        if not isinstance(piece, Straight):
            return False
        attached = v.owner == terminal.ref.instance_id and v.kind not in ('external_keepout','bundle_lane')
        if not attached and v.key not in terminal.volume_keys:
            return False
        if not self._leaves_terminal(piece,terminal):
            return False
        p,axis = terminal.point_mm,terminal.outward_axis
        # A rigid part cannot move relative to its own terminal. A DT lug is
        # on a separate instance and needs the exact cavity binding from scene.
        nominal = attached or v.kind == 'lug'
        if not nominal and v.kind == 'body':
            owner = self.scene.inputs.schedule.instances.get(v.owner)
            nominal = owner is not None and owner.role == 'dt_contact'
        if support(v, axis, not nominal) <= dot(p, axis):
            return True
        # A crimp's terminal and its barrel cap share one local datum.
        # Comparing two transformed supports can round that exact equality
        # in opposite directions. Recognize the actual local cap, not a tolerance.
        return attached and self._is_splice_cap(terminal,v)

    def _is_splice_cap(self,terminal,v):
        if v.kind!='body' or not isinstance(v.solid,Cylinder) or v.frame!=self.scene.frames.get(v.owner):
            return False
        splice = self.scene.splices.get(v.owner)
        if splice is None:
            return False
        ref = terminal.ref
        shape = v.solid
        for t in self.scene.inputs.parts[splice.part_id].terminals:
            if t.id!=ref.terminal_id:
                continue
            for option in t.options:
                if option.id!=ref.option_id or option.slot!=ref.slot:
                    continue
                cap,axis = option.wire_exit_mm.value,option.outward_axis.value
                cylinder_axis = sub(shape.b_mm,shape.a_mm)
                if cap is None or axis is None or cross(cylinder_axis,axis)!=ZERO:
                    return False
                end = shape.b_mm if dot(cylinder_axis,axis)>0. else shape.a_mm
                offset = sub(cap,end)
                return dot(offset,axis)==0. and hypot(*offset)<=shape.radius_mm
        return False

    def _passage_bundles(self, plan, w):
        if w.bundle is not None:
            yield w.bundle
            yield from (k for k in self.relief[w.bundle] if plan.id in self.bundle_members[k])

    def _lane_intervals(self, plan, w, piece):
        for k in self._passage_bundles(plan,w):
            merged = []
            for lo,hi in sorted(s for v in self.lanes[k] if (s := line_stations(piece,v)) is not None and s[0] < s[1]):
                if merged and lo <= merged[-1][1]:
                    merged[-1] = (merged[-1][0],max(hi,merged[-1][1]))
                else:
                    merged.append((lo,hi))
            yield from ((lo,hi,k) for lo,hi in merged)

    @staticmethod
    def _lane_slices(intervals):
        cuts = sorted({0.,1.,*(s for lo,hi,_ in intervals for s in (lo,hi))}) if intervals else (0.,1.)
        for lo,hi in zip(cuts,cuts[1:]):
            members = frozenset(k for a,b,k in intervals if a <= lo and hi <= b) if intervals else None
            yield lo,hi,members

    def _piece_wires(self,plan,piece,intervals,da=ZERO,db=ZERO):
        jacket_intervals = tuple(s for s in intervals if s[2] in self.relief) if intervals else ()
        for lo,hi,members in self._lane_slices(jacket_intervals):
            if lo == 0. and hi == 1.:
                yield _Wire(plan.id,plan.radius,piece,members,da,db)
            else:
                yield _Wire(plan.id,plan.radius,Straight(point(piece,lo),point(piece,hi)),members,
                            shifted(da,sub(db,da),lo),shifted(da,sub(db,da),hi))

    def _lane(self, plan, piece, v):
        if not isinstance(piece, Straight):
            return False
        direction = tangent(piece, 0.)
        for w in plan.passages:
            if (w.bundle is None or abs(dot(direction,w.axis)) < 1-EPS or v not in self.lanes[w.bundle]):
                continue
            # A lane's end planes are stations, not a closed physical obstacle.
            span = line_stations(piece, v)
            if span is not None and line_inside(Straight(*(point(piece, t) for t in span)), v, plan.radius, section=True):
                return True
        return False

    def _nut_straight(self, plan, piece, key, *, complete, terminals=None):
        owner = self.zones.locknuts.get(key)
        if owner is None or not isinstance(piece,Straight):
            return False
        if self.scene.inputs.schedule.instances[owner].role == 'usb_passthrough':
            return any(t.ref.instance_id == owner and self._leaves_terminal(piece,t)
                       for t in (plan.terminals if terminals is None else terminals))
        for w in plan.passages:
            if w.owner != owner or not w.portal or w.bundle is None or plan.id not in self.bundle_members[w.bundle]:
                continue
            a, b = sub(piece.a_mm, w.centre), sub(piece.b_mm, w.centre)
            if max(hypot(*cross(a,w.axis)), hypot(*cross(b,w.axis))) > EPS:
                continue
            # The path search also tests prefixes that will join at this station.
            if not complete or dot(a,w.axis)*dot(b,w.axis) <= 0.:
                return True
        return False

    def _own_fanout(self, plan, v):
        if v.kind != 'bundle_lane' or all(v.owner != t.ref.instance_id for t in plan.terminals):
            return False
        part = self.scene.inputs.schedule.instances.get(v.owner)
        return part is not None and not part.role.startswith('gland_')

    def _own_relief(self,plan,v):
        return plan.id in self.relief_members.get(v.key,())

    def _permits_solid(self, plan, piece, v, box, *, complete, terminals=None):
        return (v.key in self.permissions[plan.id] or
                any(self._terminal_contact(piece,t,v) for t in (plan.terminals if terminals is None else terminals)) or
                v.kind == 'bundle_lane' and (self._own_fanout(plan,v) or self._own_relief(plan,v) or self._lane(plan,piece,v)) or
                v.kind == 'reserve' and self._nut_straight(plan,piece,v.key,complete=complete,terminals=terminals) or
                self._owned_passage(plan, piece, v, box))

    def _potential_opening(self,plan,v):
        # An intersection with the proxy solid is not proof that its real
        # opening is obstructed. Leave an undecided owned opening to routing.
        if v.kind == 'bundle_lane':
            return any(v in self.lanes[k] for w in plan.passages for k in self._passage_bundles(plan,w))
        if v.kind in ('reserve','external_keepout'):
            return False
        return (any(v.owner == t.ref.instance_id or v.key in t.volume_keys for t in (plan.a,plan.b)) or
                any(w.portal and (v.owner == w.owner or v.key in w.shell) for w in plan.passages))

    def hits_solid(self, plan, piece, *, box=None, complete=False, terminals=None, certified_only=False):
        box = bounds(piece) if box is None else box
        for other, v in self.obstacles.near(box, plan.radius):
            if (box_far(box,other,plan.radius) or
                certified_only and self._potential_opening(plan,v) or
                self._permits_solid(plan,piece,v,other,complete=complete,terminals=terminals)):
                continue
            contact = solid_contact(piece,plan.radius,v)
            if contact and (not certified_only or contact.upper is not None):
                return _Hit(v.key,'wire tube against '+v.kind,*contact)
        return None

    def _pair(self, a, b, box_a=None, box_b=None):
        rule = 0. if a.bundle and b.bundle and not a.bundle.isdisjoint(b.bundle) else self.gap
        ba = bounds(a.piece) if box_a is None else box_a
        bb = bounds(b.piece) if box_b is None else box_b
        if box_far(ba,bb,a.radius+b.radius+rule):
            return None
        contact = pair_contact(a.piece, b.piece, a.radius+b.radius+rule)
        if contact:
            return _Hit(b.conductor, 'wire tube gap', *contact)
        return None

    def _wires_near(self, wire, index, box=None, *, certified_only=False):
        box = bounds(wire.piece) if box is None else box
        nearby = sorted(index.near(box,wire.radius+self.gap), key=lambda pair:pair[1].conductor)
        for other_box,other in nearby:
            if other.conductor != wire.conductor:
                h = self._pair(wire,other,box,other_box)
                if h and (not certified_only or h.upper is not None):
                    return h
        return None

    def _bend_trap(self, plan, stub, far, *, passage=None):
        # Until the first perpendicular heading, forward advance is monotone.
        # The fastest permitted turn maximizes transverse displacement at each
        # axial plane t<R: it is R - sqrt(R²-t²), in any transverse direction.
        axis = tangent(stub, 0.)
        component = next((i for i,x in enumerate(axis) if abs(x) == 1.), None)
        if component is None:
            return None
        splice_relief = None
        r,p,tube = plan.bend,stub.b_mm,plan.radius
        if plan.can_splice:
            splice_relief = min((o.required_straight_mm.value+self.surplus if o.required_straight_mm.value is not None else 0.
                                 for k in plan.spec.splice_part_ids.value for t in self.scene.inputs.parts[k].terminals
                                 for o in t.options),default=0.)
        j, sign = component, axis[component]
        forward = sign*(far[j]-p[j])
        reach = Box(tuple(x-r for x in p),tuple(x+r for x in p))
        shadows = []
        for box,obj in self.obstacles.near(reach,tube):
            if (obj.kind == 'bundle_lane' and self._potential_opening(plan,obj) or
                self._permits_solid(plan,stub,obj,box,complete=False) or
                any(obj.owner == w.owner or obj.key in w.shell for w in plan.passages) or
                passage is not None and any(obj.owner == t.ref.instance_id or obj.key in t.volume_keys
                                            for t in (plan.a,plan.b))):
                continue
            if not isinstance(obj.solid,Box):
                foreign = all(obj.owner!=t.ref.instance_id and obj.key not in t.volume_keys for t in (plan.a,plan.b))
                if foreign and (hit := cylinder_shadow(p,far,j,sign,r,tube,obj,splice_relief)):
                    where,lateral,upper = hit
                    label = '' if passage is None else f'mandatory inboard passage {passage}: '
                    return _Hit(obj.key,f'{label}curvature-limited exit; cylinder covers transverse reach {lateral:.9g} mm',
                                where,upper)
                continue
            if any(sum(abs(x)==1. for x in col) != 1 or sum(x!=0. for x in col) != 1 for col in obj.frame.basis):
                continue
            lo,hi = zip(*((-support(obj,scale(u,-1.),True),support(obj,u,True)) for u in AXES))
            shadows.append((obj.key,Box(lo,hi)))
            t = sign*((lo[j] if sign > 0 else hi[j])-p[j])
            if not EPS < t < r-EPS or not compulsory_plane(p,far,forward,t+EPS,r,splice_relief,EPS):
                continue
            edge = min(min(p[i]-lo[i], hi[i]-p[i]) for i in range(3) if i != j)
            if edge >= 0.:
                lateral = t*t/(r+sqrt(r*r-t*t))
                deficit = edge+tube-lateral
                if deficit > EPS:
                    return _Hit(obj.key, f'curvature-limited exit: transverse reach {lateral:.9g} mm; '
                                f'need {edge+tube:.9g} mm at first obstacle plane',
                                shifted(p, axis, t), -min(tube,deficit)+EPS)
        for key,box in shadows:
            if hit := box_shadow(p,far,j,sign,r,tube,box,splice_relief):
                where,lateral,upper = hit
                return _Hit(key,f'curvature-limited exit: box covers transverse reach {lateral:.9g} mm',
                            where,upper)
        if trapped := union_shadow(p,far,j,sign,r,tube,shadows,splice_relief):
            keys,where,lateral,upper = trapped
            return _Hit(keys[0],f'curvature-limited exit: combined solids cover transverse reach {lateral:.9g} mm',
                        where,upper,keys[1:])
        return None

    def _inboard_bend_trap(self,plan):
        if len(plan.passages)!=1:
            return None
        passage, = plan.passages
        if not passage.shell or self.scene.inputs.schedule.instances[passage.owner].role!='gland_bat':
            return None
        _,normal = self._wall_face(passage.owner)
        direction = dot(passage.axis,normal)
        if abs(direction)<1.-EPS:
            return None
        line = passage.line()
        if direction < 0.:
            line = _reversed(line)
        target = plan.b if direction > 0. else plan.a
        return self._bend_trap(plan,line,target.point_mm,passage=passage.key)

    def _bend_traps(self,plan,stubs,ends):
        if hit := self._inboard_bend_trap(plan):
            yield RouteFailure('no_path',plan.id,(hit.blocker,*hit.others),hit.where,hit.text())
        for stub,far,active in zip(stubs,(plan.b,plan.a),ends):
            if hit := self._bend_trap(active,stub,far.point_mm):
                yield RouteFailure('no_path',plan.id,(hit.blocker,*hit.others),hit.where,hit.text())

    def _end_plan(self,plan,i):
        lead = plan.leads[i]
        if lead is not None:
            return _profiled(self.scene.inputs,plan,lead.profile_id.value)
        if not plan.can_splice:
            return plan
        scheduled = _profiled(self.scene.inputs,plan,plan.spec.profile_id.value)
        if not plan.direct:
            return scheduled
        if scheduled.radius>=plan.radius and scheduled.bend>=plan.bend:
            return plan
        # Preflight rejects only if even the most permissive construction fails.
        return replace(plan,radius=min(plan.radius,scheduled.radius),bend=min(plan.bend,scheduled.bend))

    def _stubs(self, plan):
        ports = (_port(term, self.surplus) for term in (plan.a, plan.b))
        return [Straight(p.point, shifted(p.point, p.axis, p.relief)) for p in ports]

    def _preflight_failures(self,*,certified_only=False):
        for plan in self.plans.values():
            stubs = self._stubs(plan)
            active_ends = tuple(self._end_plan(plan,i) for i in (0,1))
            parts = (*stubs,*(w.line() for w in plan.passages))
            for i, piece in enumerate(parts):
                ends = (plan.a,) if i == 0 else (plan.b,) if i == 1 else ()
                active = active_ends[i] if ends else plan
                if hit := self.hits_solid(active,piece,terminals=ends,certified_only=certified_only):
                    yield RouteFailure('no_path',plan.id,(hit.blocker,),hit.where,'mandatory straight: '+hit.text())
                lanes = tuple(s for w in plan.passages for s in self._lane_intervals(plan,w,piece))
                for wire in self._piece_wires(active,piece,lanes):
                    if hit := self._wires_near(wire,self.stubs,certified_only=certified_only):
                        yield RouteFailure('no_path',plan.id,(hit.blocker,),hit.where,'mandatory straight: '+hit.text())
                    self.stubs.add(bounds(wire.piece),wire,wire.radius)
                if i < 2:
                    ahead = Straight(piece.b_mm, shifted(piece.b_mm, tangent(piece, 1.), 2*active.bend))
                    self.fronts.add(bounds(ahead), _Wire((plan.id, i), active.radius, ahead), active.radius)
            yield from self._bend_traps(plan,stubs,active_ends)
        for plan in self.plans.values():
            if fail := self._factory_length_failure(plan):
                yield fail
            if hit := self._unfused_curve_failure(plan):
                yield RouteFailure('no_path',plan.id,(hit.blocker,),hit.where,hit.text())

    def preflight(self):
        if fail := next(self._preflight_failures(),None):
            raise _Refusal(fail.kind,fail.detail,fail.conductor_id,fail.blocker_ids,fail.position_mm)

    def _clear_search(self, plan, piece):
        hit = self._blocked(plan, piece)
        if hit:
            self.record(hit)
        return hit is None

    def _blocked(self, plan, piece):
        box = bounds(piece)
        if plan is self.plans[plan.id]:
            key = plan.id,piece
            if key not in self._obstacle_cache:
                if len(self._obstacle_cache) >= 16384:
                    self._obstacle_cache.clear()
                self._obstacle_cache[key] = self.hits_solid(plan,piece,box=box)
            h = self._obstacle_cache[key]
        else:
            h = self.hits_solid(plan,piece,box=box)
        if h:
            return h
        intervals = ()
        if isinstance(piece,Straight) and piece.a_mm!=piece.b_mm and plan.passages:
            axis = tangent(piece,0.)
            intervals = tuple(s for w in plan.passages if w.bundle is not None and
                              abs(dot(w.axis,axis))>1.-EPS and
                              hypot(*cross(sub(w.centre,piece.a_mm),axis))<EPS
                              for s in self._lane_intervals(plan,w,piece))
        for wire in self._piece_wires(plan,piece,intervals):
            area = box if wire.piece is piece else bounds(wire.piece)
            if hit := self._wires_near(wire,self.fixed,area) or self._wires_near(wire,self.wires,area):
                return hit
        return None


    def _reliefs(self, plan, pieces):
        b = _port(plan.b, self.surplus)
        a = _port(plan.a, self.surplus)
        if (not isinstance(pieces[0], Straight) or not isinstance(pieces[-1], Straight) or
            dist(point(pieces[0], 0.), a.point) > EPS or dist(point(pieces[-1], 1.), b.point) > EPS or
            dist(tangent(pieces[0], 0.), a.axis) > EPS or dist(tangent(pieces[-1], 1.), scale(b.axis, -1.)) > EPS or
            length(pieces[0]) < a.relief or length(pieces[-1]) < b.relief or
            len(pieces) == 1 and length(pieces[0]) < a.relief+b.relief):
            return _Hit(plan.a.ref.instance_id, 'straight relief or terminal axis', a.point)
        for i, p in enumerate(pieces):
            if isinstance(p, Arc):
                if p.radius_mm < plan.bend or not 0. < p.sweep_rad <= self.turn:
                    return _Hit(plan.profile, 'bend radius or sweep', point(p, .5), p.radius_mm-plan.bend)
            elif length(p) <= EPS:
                return _Hit(plan.profile, 'zero straight', point(p, 0.))
            if i and (type(pieces[i-1]) is type(p) or dist(point(pieces[i-1], 1.), point(p, 0.)) > EPS or
                      dist(tangent(pieces[i-1], 1.), tangent(p, 0.)) > EPS):
                return _Hit(plan.profile, 'centreline is not tangent and alternating', point(p, 0.))
        return None

    def _bundle_intervals(self, plan, pieces):
        results = []
        for w in plan.passages:
            offset = 0.
            for i, p in enumerate(pieces):
                size = length(p)
                if isinstance(p, Straight) and dist(tangent(p, 0.), w.axis) <= EPS:
                    station = dot(sub(w.centre, p.a_mm), w.axis)
                    if (station >= w.before and size-station >= w.after and
                            dist(shifted(p.a_mm, w.axis, station), w.centre) <= EPS):
                        if w.bundle is not None:
                            parts = tuple(self._lane_intervals(plan,w,p))
                            if not any(k == w.bundle for _,_,k in parts):
                                return (), _Hit(w.bundle, 'missing lane interval', w.centre)
                            results.extend(RouteInterval(k,0,offset+size*lo,offset+size*hi) for lo,hi,k in parts)
                        break
                offset += size
            else:
                return (), _Hit(w.key, 'no uninterrupted gland straight with both reliefs', w.centre)
        return tuple(sorted(results,key=lambda t:(t.s0_mm,t.s1_mm,t.id))), None

    def _lead_allowance(self, plan, *terminals):
        if any(t.ref.instance_id in self.rules.penetrations for t in terminals):
            return self._wall_allowance(plan)
        return 0.

    def _straight_length_bound(self,plan,a,b):
        # The two mandatory end straights are not permitted to overlap.
        delta = sub(shifted(b.point,b.axis,b.relief),shifted(a.point,a.axis,a.relief))
        tails = hypot(*delta)
        # Heading change applies after the mandatory exit straights and before
        # entering either terminal. Measure it from both ends.
        alignment = max(-1.,min(1.,-dot(a.axis,b.axis)))
        angle = acos(alignment)
        lateral = hypot(*cross(a.axis,delta))
        if a.axis==scale(b.axis,-1.) and lateral>EPS:
            # Parallel end tangents bound transverse speed from both ends.
            # Integrating sin(min(s/R,(L-s)/R,pi/2)) gives this length floor.
            width,diameter = lateral-EPS,2*plan.bend
            lateral_floor = (2*diameter*asin(sqrt(width/(2*diameter))) if width<=diameter
                             else pi*plan.bend+width-diameter)
            tails = max(tails,lateral_floor)
        if angle>EPS or lateral>EPS:
            tails = max(tails,*(_axial_turn_length_lower_bound(tails,dot(d,h),plan.bend,angle)
                               for d,h in ((delta,a.axis),(scale(delta,-1.),b.axis))))
        return max(dist(a.point,b.point),a.relief+b.relief+tails)-EPS

    def _factory_length_failure(self,plan):
        if plan.can_splice:
            return None
        known = tuple(lead for lead in plan.leads if lead is not None and lead.available_mm.value is not None)
        if not known:
            return None
        a,b = (_port(t,self.surplus) for t in (plan.a,plan.b))
        lower = self._straight_length_bound(plan,a,b)
        for lead in known:
            available = (lead.available_mm.value-plan.a.stock_mm-plan.b.stock_mm
                         -self._lead_allowance(plan,plan.a,plan.b))
            if available < lower:
                owners = tuple(sorted({plan.a.ref.instance_id,plan.b.ref.instance_id}))
                return RouteFailure('no_path',plan.id,owners,a.point,
                                    f'factory lead requires at least {lower:.9g} mm after mandatory straights; '
                                    f'{available:.9g} mm available after stock and wall allowance; '
                                    f'{lower-available:.9g} mm short; no splice permitted')
        return None

    def _lengths(self, plan, pieces):
        if not plan.direct:
            return _Hit(plan.profile,'K34: this factory lead requires a splice and scheduled extension',plan.a.point_mm)
        total = sum(map(length, pieces))
        for t, other, lead in ((plan.a, plan.b, plan.leads[0]), (plan.b, plan.a, plan.leads[1])):
            if lead is None:
                continue
            policy, available = lead.trim_policy.value, lead.available_mm.value
            if plan.spec.role.value == 'usb' and available is None and self.scene.inputs.schedule.instances[t.ref.instance_id].role == 'usb_passthrough':
                continue
            need = total+t.stock_mm+other.stock_mm
            if policy is None or available is None:
                return _Hit(t.ref.instance_id, 'required factory length or trim policy is unknown', t.point_mm)
            allowance = self._lead_allowance(plan,t,other)
            if available < need+allowance:
                wall = f' plus {allowance:g} mm wall allowance' if allowance else ''
                return _Hit(t.ref.instance_id, f'factory lead length {need:.9g} mm{wall} versus available {available:.9g} mm',
                            t.point_mm, available-need-allowance)
        if plan.spec.role.value == 'battery_positive':
            # The BAT exit is axial; measure from the inner wall plane, not the outside station.
            inside = total
            for w in plan.passages:
                if w.shell:
                    plane, g = self._wall_face(w.owner)
                    target = next((t for t in (plan.a, plan.b) if t.ref.instance_id in self.scene.inputs.enclosure.hand_offs), None)
                    if target is not None:
                        for p in (pieces if target is plan.a else tuple(_reversed(x) for x in reversed(pieces))):
                            d, e = (dot(sub(point(p, i), plane), g) for i in (0., 1.))
                            if d <= 0. < e and isinstance(p, Straight):
                                inside -= length(p)*(-d)/(e-d)
                                break
                            if e > 0. or d > 0.:
                                return _Hit(w.owner, 'unfused run does not have a certified axial shell crossing', w.centre)
                            inside -= length(p)
                    break
            fuse = self.rules.protection.main_holder_instance_id
            t = plan.a if plan.a.ref.instance_id == fuse else plan.b
            inside += t.pre_exit_path_mm
            limit = _need(self.rules.limits['unfused_battery_plus_mm'].value, 'unfused_battery_plus_mm')
            allowance = self._wall_allowance(plan)
            if inside+allowance > limit:
                return _Hit(fuse, f'in-box unfused run {inside:.9g} mm plus {allowance:g} mm wall allowance '
                            f'exceeds {limit:g} mm', t.point_mm, limit-inside-allowance)
        return None

    def _unfused_segment_limit(self,plan,a,b):
        """The in-box segment's length cap, including the allowance and holder take-up."""
        if plan.spec.role.value == 'battery_positive':
            holder = self.rules.protection.main_holder_instance_id
            fuse = plan.a if plan.a.ref.instance_id == holder else plan.b
            for w in plan.passages:
                if w.shell and ((a.point == fuse.point_mm and b.point == w.centre) or
                                (b.point == fuse.point_mm and a.point == w.centre)):
                    plane,normal = self._wall_face(w.owner)
                    offset = dot(sub(w.centre,plane),normal)
                    axial = abs(dot(w.axis,normal)) > 1.-EPS
                    inside_straight = w.after if dot(w.axis,normal) > 0. else w.before
                    if axial and offset+inside_straight > EPS:
                        allowance = self._wall_allowance(plan)
                        limit = _need(self.rules.limits['unfused_battery_plus_mm'].value,'unfused_battery_plus_mm')
                        return limit-fuse.pre_exit_path_mm-allowance-offset+EPS
        return float('inf')

    def _unfused_curve_failure(self,plan):
        if plan.spec.role.value != 'battery_positive':
            return None
        w = next((p for p in plan.passages if p.shell),None)
        if w is None:
            return None
        holder = self.rules.protection.main_holder_instance_id
        inside_b = plan.b.ref.instance_id == holder
        fuse = plan.b if inside_b else plan.a
        inward = w.axis if inside_b else scale(w.axis,-1.)
        plane,normal = self._wall_face(w.owner)
        if inward != normal:
            return None
        arrival = scale(fuse.outward_axis,-1.)
        if inward == arrival:
            turn = 0.
        elif arrival == w.axis or arrival == scale(w.axis,-1.):
            turn = pi
        elif dot(inward,arrival) == 0. and all(sum(abs(x) == 1. for x in u) == 1 for u in (inward,arrival)):
            turn = pi/2
        else:
            return None
        near = shifted(w.centre,inward,w.after if inside_b else w.before)
        far = shifted(fuse.point_mm,fuse.outward_axis,fuse.required_straight_mm+self.surplus)
        delta = sub(far,near)
        inside = dot(sub(near,plane),inward)
        if (min(inside,dot(sub(far,plane),inward),dot(sub(fuse.point_mm,plane),inward)) <= EPS or
            turn != pi/2 and hypot(*cross(delta,inward)) <= EPS):
            return None
        allowance = self._wall_allowance(plan)
        mandatory = inside+fuse.required_straight_mm+self.surplus+fuse.pre_exit_path_mm+allowance
        chord = hypot(*delta)
        lower = mandatory+max(_axial_turn_length_lower_bound(chord,dot(delta,u),plan.bend,turn)
                             for u in (inward,arrival))-EPS
        limit = _need(self.rules.limits['unfused_battery_plus_mm'].value,'unfused_battery_plus_mm')
        if lower > limit:
            return _Hit(holder,f'fixed headings and compulsory straights need at least {lower:.9g} mm '
                        f'of the {limit:g} mm unfused allowance',near,limit-lower)
        return None

    def _withdrawal(self, plan, portal):
        v = self.scene.frames[portal.owner].basis[2]
        outward = scale(v, -1.)
        if dist(portal.axis, outward) > EPS:
            raise _Refusal('invalid_scene', 'service loop waypoint is not on the withdrawal axis',
                           plan.id, (portal.key,), portal.centre)
        return outward

    def _clamp(self, plan, loop, w):
        """The installed clamp's distance; it is released for a payout stroke (K18)."""
        if loop.clamp_max_mm is None:
            return None
        limit = _need(loop.clamp_max_mm.value, loop.id, plan.id)
        clamp = _need(self._clamp_station(plan, w), loop.id, plan.id)
        allowance = self._wall_allowance(plan)
        if clamp+allowance > limit:
            return _Hit(loop.id, f'clamp station {clamp:g} mm plus {allowance:g} mm wall allowance exceeds {limit:g} mm',
                        w.centre, limit-clamp-allowance)
        return None

    def _clamp_station(self, plan, w):
        """The bundle's own clamp, measured inwards from the wall's inner face, or None without one."""
        bundle = self.rules.bundles[w.bundle] if w.bundle is not None else None
        if bundle is None or bundle.clamp_distance_mm is None:
            return None
        return _need(bundle.clamp_distance_mm.value, bundle.id, plan.id)

    def _wall_face(self, owner):
        mount = self.scene.placement.poses[owner].mount_id
        wall = next(v for v in self.scene.inputs.enclosure.walls.values() if v.mount_id == mount)
        return wall.inner_surface.origin_mm.value, wall.inner_surface.basis.value[2]

    def _wall_allowance(self, plan):
        key = 'inner_wall_datum_allowance_mm'
        return _need(self.rules.limits[key].value, key, plan.id)

    def _inside_reserve(self, piece, reserve, radius, offset):
        # A world-space swept AABB is conservative for oblique reserve frames too.
        box = swept_box(piece, move(piece, offset, offset))
        return all(line_inside(Straight(p, p), reserve, radius)
                   for p in product(*zip(box.lo_mm, box.hi_mm)))


    def _oriented_result(self, plan, pieces, loops, intervals):
        if plan.reverse:
            total, last = sum(map(length, pieces)), len(pieces)-1
            intervals = tuple(sorted((replace(t,s0_mm=total-t.s1_mm,s1_mm=total-t.s0_mm) for t in intervals),
                                     key=lambda t:(t.s0_mm,t.s1_mm,t.id)))
            loops = tuple(replace(w, loop=replace(w.loop, s0_mm=total-w.loop.s1_mm, s1_mm=total-w.loop.s0_mm),
                          translating_piece_indices=tuple(last-i for i in reversed(w.translating_piece_indices)),
                          payout_straight_index=last-w.payout_straight_index) for w in reversed(loops))
            span = Span(plan.b.ref, plan.a.ref, plan.profile, tuple(_reversed(p) for p in reversed(pieces)))
        else:
            span = Span(plan.a.ref, plan.b.ref, plan.profile, pieces)
        return Route(plan.id, (span,), (), intervals, loops)

    def _self(self, plan, pieces):
        distance = 0.
        stations, boxes = [], []
        for p in pieces:
            stations.append(distance)
            boxes.append(bounds(p))
            distance += length(p)
        nonlocal_mm = 12*pi*plan.radius
        for i, p in enumerate(pieces):
            for j in range(i+1, len(pieces)):
                q = pieces[j]
                delta = stations[j]-stations[i]
                if delta+length(q) < nonlocal_mm or box_far(boxes[i], boxes[j], 2*plan.radius+self.gap):
                    continue
                if contact := pair_contact(p, q, 2*plan.radius+self.gap, station_delta=delta, nonlocal_mm=nonlocal_mm):
                    return _Hit(plan.id, 'nonlocal self-clearance', *contact)
        return None

    def _static(self, plan, pieces, *, lengths=True):
        bad = self._reliefs(plan, pieces) or self._self(plan, pieces)
        if lengths and bad is None:
            bad = self._lengths(plan, pieces)
        if bad is not None:
            return bad
        last = len(pieces)-1
        for i,piece in enumerate(pieces):
            ends = (plan.a,plan.b) if last == 0 else (plan.a,) if i == 0 else (plan.b,) if i == last else ()
            if h := self.hits_solid(plan,piece,complete=True,terminals=ends):
                return h
        return None

    def _loop_measure(self, plan, route):
        expected = {loop.id: loop for loop in plan.loops}
        observed = {w.loop.id: w for w in route.loop_witnesses}
        if observed.keys() != expected.keys() or len(observed) != len(route.loop_witnesses):
            return _Hit(plan.id, 'missing or repeated service loop witness', plan.b.point_mm)
        for id, w in sorted(observed.items()):
            spec = expected[id]
            passage = next(p for p in plan.passages if p.owner == spec.gland_id)
            pos = passage.centre
            pieces = route.spans[w.loop.span_index].pieces
            n = len(pieces)
            group = w.translating_piece_indices
            if not group or group != tuple(range(group[0], group[-1]+1)) or not 0 < group[0] <= group[-1] < n-1:
                return _Hit(id, 'loop has no contiguous translating group between straights', pos)
            if hit := self._clamp(plan, spec, passage):
                return hit
            first, last = group[0], group[-1]
            leg, outer = (last+1, first-1) if plan.reverse else (first-1, last+1)
            if w.payout_straight_index != outer or not all(isinstance(pieces[i], Straight) for i in (leg, outer)):
                return _Hit(passage.key, 'payout straight is not the U-bend leg through its own gland waypoint', pos)
            p, q = (_reversed(pieces[i]) if plan.reverse else pieces[i] for i in (outer, leg))
            axis = self._withdrawal(plan, passage)
            minimum = _need(spec.min_recoverable_mm.value, id, plan.id)
            station = dot(sub(pos,p.a_mm), axis)
            if (dist(axis, w.axis) > EPS or dist(tangent(p,0.), axis) > EPS
                or dist(shifted(p.a_mm,axis,station),pos) > EPS or length(p)-station < passage.after):
                return _Hit(passage.key, 'payout straight does not cross its own gland waypoint', pos)
            if dist(tangent(q,1.), scale(axis,-1.)) > EPS:
                return _Hit(id, 'loop bend group has no opposite parallel legs', pos)
            clamp = self._clamp_station(plan, passage)
            inside = dot(sub(self._wall_face(passage.owner)[0], p.a_mm), axis)
            if clamp is not None and clamp > inside:
                return _Hit(id, f'clamp station {clamp:g} mm is not on the {inside:.9g} mm straight behind the gland',
                            pos, inside-clamp)
            if station-w.payout_mm/2 < passage.before:
                return _Hit(passage.key, 'the gland straight does not last for the whole payout stroke', pos,
                            station-w.payout_mm/2-passage.before)
            relief = _port(plan.a,self.surplus).relief if leg in (0, n-1) else 0.
            if w.payout_mm < minimum or length(q)-relief <= w.payout_mm/2:
                return _Hit(id, 'loop does not model sufficient payout from both legs', pos)
            reserve = self._loop_space(plan, spec)[1]
            interval = _loop_interval(pieces, group, reserve)
            if interval is None:
                return _Hit(reserve.key, 'a loop leg does not cross the face of its loop space', pos)
            s0, s1, extra = interval
            required = _need(spec.min_extra_mm.value,id,plan.id)
            if abs(w.loop.s0_mm-s0) > EPS or abs(w.loop.s1_mm-s1) > EPS:
                return _Hit(id, 'loop stations do not match the loop space', pos)
            if extra < required:
                return _Hit(id, f'loop has {extra:.9g} mm extra length of {required:g} mm', pos, extra-required)
            for i in (leg, outer):
                inside = line_stations(pieces[i], reserve)
                part = Straight(*(point(pieces[i], t) for t in inside))
                if not line_inside(part, reserve, plan.radius, section=True):
                    return _Hit(reserve.key, 'a loop leg is closer to a side face than its radius', point(part, .5))
            shift = scale(axis,w.payout_mm/2)
            if not all(self._inside_reserve(pieces[i],reserve,plan.radius,shift) for i in group):
                return _Hit(reserve.key, 'translating bend group leaves its reserve', pos)
        return None

    def _shut_in(self, plan, route, coming):
        """How many ends of wires still to come would lose the room for their first bend."""
        shut = set()
        for wire in self.entries(plan, route):
            for _, front in self.fronts.near(bounds(wire.piece), wire.radius+self.gap):
                other, end = front.conductor
                if other in coming and (other, end) not in shut and self._pair(wire, front):
                    shut.add((other, end))
        return len(shut)

    def _crowding(self, plan, route, moving=()):
        """Ends shut in by this path, plus one if a wire between the same parts could not run beside it.

        Only wires still to come count, including installed ones that would move out of its way.
        """
        coming = {k for k in self.plans if k != plan.id and (k not in self.routes or k in moving)}
        shut = self._shut_in(plan, route, coming)
        ends = {plan.a.ref.instance_id, plan.b.ref.instance_id}
        partners = [] if plan.passages else [
            p for k, p in sorted(self.plans.items()) if k in coming and not p.passages
            and {p.a.ref.instance_id, p.b.ref.instance_id} == ends]
        if not partners:
            return shut
        own = tuple(self.entries(plan, route))

        def fits(partner):
            a, b = _port(partner.a, self.surplus), _port(partner.b, self.surplus)
            for corners in self._companions(partner, a, b):
                pieces = fillet(corners, a, b, partner.bend, self.turn)
                if pieces and not any(self._blocked(partner, p) or any(self._pair(_Wire(partner.id, partner.radius, p), w) for w in own)
                                      for p in pieces):
                    return True
            return False
        self.routes[plan.id] = route
        shut += not all(fits(p) for p in partners)
        del self.routes[plan.id]
        return shut

    def route(self, plan):
        """A path clear of everything fixed and every installed wire, keeping room for wires still to come."""
        self.graph_end = self.budget.order_work+self.graph_share
        best = None
        for route in islice(self._candidates(plan), _COMPARED):
            if plan.spec.role.value == 'battery_positive' and len(route.spans[0].pieces) == 1:
                return route
            self.graph_end = self.budget.order_work  # only plain corridors compete with a clear path
            crowding = self._crowding(plan, route)
            if best is None or crowding < best[0]:
                best = crowding, route
            if not crowding:
                break
        return best and best[1]

    def _route_contacts(self, plan, route, installed, withdrawals, *, entries=None):
        """Check rest and service-stroke contact while reroute alternatives still exist."""
        group = plan.loops[0].id if plan.loops else None
        wires = self.entries(plan,route) if entries is None else entries
        yield from self._indexed_contacts(wires,group,installed,withdrawals,probes=_SWEEP_PROBES)

    def _indexed_contacts(self,entries,group,installed,withdrawals,*,probes):
        for wire in entries:
            here = bounds(wire.piece)
            reach = wire.radius+self.gap
            moving = wire.shift_a!=ZERO or wire.shift_b!=ZERO
            swept = motion_bounds(here,wire.shift_a,wire.shift_b) if moving else here
            for box,other in installed.near(swept,reach):
                if other.conductor==wire.conductor:
                    continue
                if hit := self._pair(wire,other,here,box):
                    yield hit
                    continue
                if moving:
                    loops = self.plans[other.conductor].loops
                    if (not loops or loops[0].id!=group or other.shift_a==other.shift_b==ZERO):
                        if hit := self._sweep_pair(wire,other._replace(shift_a=ZERO,shift_b=ZERO),swept,box,probes=probes):
                            yield hit
            for box,other in withdrawals.near(swept,reach):
                if other.conductor==wire.conductor:
                    continue
                loops = self.plans[other.conductor].loops
                if loops and loops[0].id==group:
                    hit = self._sweep_pair(wire,other,swept,box,probes=probes)
                else:
                    hit = self._sweep_pair(wire._replace(shift_a=ZERO,shift_b=ZERO),other,here,box,probes=probes)
                if hit:
                    yield hit

    def _candidates(self,plan,*,field_only=False,pitch=6.):
        if not plan.direct:
            return
        for pieces, loops in self._paths(plan,field_only=field_only,pitch=pitch):
            if route := self._path_candidate(plan,pieces,loops):
                yield route

    def _path_candidate(self,plan,pieces,loops):
        intervals, hit = self._bundle_intervals(plan,pieces)
        hit = hit or self._static(plan,pieces)
        if hit is None:
            route = self._oriented_result(plan,pieces,loops,intervals)
            hit = self._loop_measure(plan,route) or next(self._route_contacts(plan,route,self.wires,self.withdrawals),None)
            if hit is None:
                return route
        self.record(hit)
        return None

    def entries(self, plan, route):
        for i, span in enumerate(route.spans):
            active = self._splice_plans(plan,span,route.splice_ids[0]) if route.splice_ids else plan
            offset = 0.
            for j, p in enumerate(span.pieces):
                size = length(p)
                da, db = self._motion(plan, route, i, j)
                lanes = ()
                if isinstance(p,Straight) and route.bundle_intervals:
                    lanes = tuple((max(0.,(t.s0_mm-offset)/size),min(1.,(t.s1_mm-offset)/size),t.id)
                                  for t in route.bundle_intervals if t.span_index == i and t.s0_mm < offset+size and t.s1_mm > offset)
                yield from self._piece_wires(active,p,lanes,da,db)
                offset += size

    def _finish(self, changed=None):
        physical = Spatial()
        all_wires = []
        for cid, route in sorted(self.routes.items()):
            if changed is not None and cid not in changed:
                for w in self.entries(self.plans[cid],route):
                    physical.add(bounds(w.piece), w, w.radius)
                continue
            plan = self.plans[cid]
            if h := self._loop_measure(plan, route):
                return cid, h
            if route.splice_ids:
                first,last = route.spans
                expected = plan.splice_profiles()
                if not plan.can_splice or (first.profile_id,last.profile_id)!=expected:
                    return cid,_Hit(route.splice_ids[0],f'K34: splice must connect {expected[0]} to {expected[1]}',
                                    plan.a.point_mm)
                a,b = (self._splice_plans(plan,s,route.splice_ids[0]) for s in (first,last))
                if h := self._static(a,first.pieces) or self._static(b,last.pieces):
                    return cid,h
                if h := self._splice_gap(a,b,first.pieces,last.pieces):
                    return cid,h
                for volume in self.scene.solids.values():
                    if volume.owner==route.splice_ids[0] and volume.kind not in ('hot_zone','cutout','bundle_lane'):
                        if h := self._splice_obstacle(volume,bounds(volume)):
                            return cid,h
            else:
                span = route.spans[0]
                if span.profile_id!=plan.profile:
                    return cid,_Hit(span.profile_id,f'K34: continuous span must use {plan.profile}',plan.a.point_mm)
                pieces = span.pieces
                if plan.reverse:
                    pieces = tuple(_reversed(x) for x in reversed(pieces))
                if h := self._static(plan, pieces):
                    return cid, h
                if h := self._bundle_intervals(plan, pieces)[1]:
                    return cid, h
            for i, span in enumerate(route.spans):
                if h := self._sweep_self(plan,route,i,span):
                    return cid, h
                for j, piece in enumerate(span.pieces):
                    if h := self._sweep_wire(plan, _Wire(cid, plan.radius, piece, None, *self._motion(plan, route, i, j))):
                        return cid, h
            for w in self.entries(plan, route):
                if h := self._wires_near(w, physical):
                    return cid, h
                physical.add(bounds(w.piece), w, w.radius)
                all_wires.append(w)
        if changed is not None:
            # A replacement may also meet an unchanged wire indexed after it.
            for w in all_wires:
                if h := self._wires_near(w, physical):
                    return w.conductor, h
        groups = {}
        for cid, route in sorted(self.routes.items()):
            for loop in route.loop_witnesses:
                groups.setdefault(loop.loop.id, []).append((cid, loop))
        for id, group in sorted(groups.items()):
            first, witness = group[0]
            ids = {cid for cid, _ in group}
            if any(w.payout_mm != witness.payout_mm or w.axis != witness.axis for _, w in group):
                return first, _Hit(id, 'bundle payout is not co-moving', self.plans[first].b.point_mm)
            group_index = Spatial()
            moving = []
            for box,w in physical.entries:
                if w.conductor in ids:
                    swept = motion_bounds(box,w.shift_a,w.shift_b)
                    group_index.add(swept,w,w.radius)
                    if w.shift_a != ZERO or w.shift_b != ZERO:
                        moving.append((swept,w))
            if h := self._hardware(group, witness.axis, witness.payout_mm, all_wires, wires_only=changed is not None):
                return first, h
            for swept,w in moving:
                current = changed is None or w.conductor in changed
                for box,other in group_index.near(swept,w.radius+self.gap):
                    if (w.conductor != other.conductor and (current or other.conductor in changed)
                        and (h := self._sweep_pair(w,other,swept,box))):
                        return w.conductor,h
                for box,other in physical.near(swept,w.radius+self.gap):
                    if other.conductor not in ids and (current or other.conductor in changed):
                        pinned = other._replace(shift_a=ZERO,shift_b=ZERO) if other.shift_a != ZERO or other.shift_b != ZERO else other
                        if h := self._sweep_pair(w,pinned,swept,box):
                            return w.conductor,h
        return None

    def _exit_choices(self, plan):
        distances = []
        for i,term in enumerate((plan.a,plan.b)):
            active = self._end_plan(plan,i)
            p = _port(term,self.surplus)
            head = shifted(p.point,p.axis,p.relief)
            normals = set()
            for e in (*AXES,*(scale(x,-1.) for x in AXES)):
                normal = sub(e,scale(p.axis,dot(e,p.axis)))
                if hypot(*normal)>=EPS:
                    normals.add(unit(normal))
            free = 0
            for normal in sorted(normals):
                for sweep in (pi/4,pi/2):
                    if sweep>self.turn:
                        continue
                    bend = Arc(shifted(head,normal,active.bend),scale(normal,-1.),p.axis,active.bend,sweep)
                    if self._blocked(active,bend) is None:
                        end = point(bend,1.)
                        extension = Straight(end,shifted(end,tangent(bend,1.),2*active.radius))
                        free += self._blocked(active,extension) is None
            distances.append(free)
        return tuple(sorted(distances))

    def solve(self):
        feasible = self._feasible()
        if feasible.failure is not None:
            return feasible
        polish(self)
        return RouteResult(dict(sorted(self.routes.items())), feasible.splices, None, self.budget.work)

    def _install_pinned(self,routes,prefixes):
        installed = []
        for route in routes:
            p = self.plans[route.conductor_id]
            if self._static(p,route.spans[0].pieces) is not None or any(
                    self._wires_near(w,self.fixed) or self._wires_near(w,self.wires) for w in self.entries(p,route)):
                if installed:
                    for cid in installed:
                        del self.routes[cid]
                    self.reindex()
                return
            self.routes[p.id] = route
            self._index_route(p.id,route)
            installed.append(p.id)
        self.pinned.update(installed)
        for cid,prefix in prefixes:
            p = self.plans[cid]
            for side,terminal in enumerate((p.a,p.b)):
                if not self._leaves_terminal(prefix[0],terminal):
                    continue
                if all(self.hits_solid(p,piece,complete=True,terminals=(terminal,) if i==0 else ()) is None
                       for i,piece in enumerate(prefix)):
                    self.prefixes[cid,side] = prefix
                break

    def _prepare_wiring(self):
        self.preflight()
        self.preflight_ok = True
        self.fanouts = dict(pinned_fanouts(self))
        _,battery_return = pair_ids(self.scene.inputs)
        battery_choice = pinned(self.scene.inputs,self.scene.placement)
        board_choice = pinned_board(self.scene.inputs,self.scene.placement)
        scarcity = {k:self._exit_choices(p) for k,p in self.plans.items()}
        def rank(k):
            p = self.plans[k]
            stock = any(lead is not None and lead.available_mm.value is not None for lead in p.leads)
            return (p.spec.role.value != 'battery_positive', k != battery_return,
                    scarcity[k][0], not stock, -p.bend, scarcity[k][1], not p.loops, k)
        def install_groups():
            if battery_choice is not None:
                self._install_pinned(battery_choice.routes,((battery_return,battery_choice.return_prefix),))
            if board_choice is not None:
                self._install_pinned((),board_choice.exits)
        return rank,install_groups

    def _feasible(self):
        rank,install_groups = self._prepare_wiring()
        order = sorted(self.plans,key=rank)
        original_scene,original_obstacles = self.scene,self.obstacles
        for variant in range(self.config.max_reorders+1):
            self.budget.restart()
            if self.obstacles is not original_obstacles:
                self._obstacle_cache.clear()
            self.scene,self.obstacles = original_scene,original_obstacles
            self.routes.clear()
            self.splices.clear()
            self.pinned.clear()
            self.prefixes.clear()
            self.fan_active.clear()
            self.fan_starts.clear()
            self.fan_seed.clear()
            self.fan_wires = ()
            self.fixed = self.stubs
            self.reindex()
            install_groups()
            if failure := self._place_loops(variant):
                cid,hit = failure
                result = RouteResult({}, {}, self._negotiation_failure(cid,hit), self.budget.work)
            else:
                result = self._negotiate(order)
                if result.failure is None:
                    return result
            # Change the priority of the first unresolved conductor between attempts.
            cid = result.failure.conductor_id
            ties = {k:self.rng.random() for k in order}
            order = sorted(order,key=lambda k:(rank(k)[0],k!=cid,*rank(k)[1:-1],ties[k],k))
        if self.budget.exhausted or self.budget.order_work>=self.budget.limit:
            result = replace(result,failure=replace(result.failure,kind='work_limit'))
        return result


def _axial_turn_length_lower_bound(chord_mm: float, forward_mm: float, radius_mm: float, turn_rad: float = 0.) -> float:
    """Bound length given displacement along one end heading and the angle to the other."""
    # The tilt from the initial heading is bounded by min(s/R, turn+(L-s)/R).
    # Integrate its cosine while the maximum envelope is <= pi. The
    # resulting sine restricts L to a short or a long branch.
    lower = max(0.,chord_mm-EPS,radius_mm*turn_rad-EPS)
    span = 2*radius_mm
    height = ((forward_mm+EPS)/radius_mm+sin(turn_rad))/2
    centre = radius_mm*turn_rad
    if height >= 1.:
        return lower
    if height < 0.:
        return max(lower,pi*span-centre-EPS)
    short = span*asin(height)
    return lower if lower <= short-centre+EPS else max(lower,pi*span-short-centre-EPS)


def _factory_length_failures(scene: Scene) -> tuple[RouteFailure,...]:
    """Certified stock obstructions at the selected terminals; absence is not a pass."""
    holds.require_clear()
    try:
        r = _Router(scene,RouteConfig(0,0,0,(),0),0)
    except _Refusal:
        return ()
    return tuple(h for p in r.plans.values() if (h := r._factory_length_failure(p)) is not None)


def _fixed_passage_failure(scene: Scene, *, permitted: Mapping[ID, Collection[ID]] | None = None) -> RouteFailure | None:
    """Return a certified obstruction to a compulsory axial passage; None proves nothing."""
    holds.require_clear()
    try:
        r = _Router(scene,RouteConfig(0,0,0,(),0),0)
    except _Refusal:
        return None

    def slices(plan, piece):
        lanes = tuple(s for w in plan.passages for s in r._lane_intervals(plan,w,piece))
        yield from r._piece_wires(plan,piece,lanes)

    fixed = Spatial()
    for plan in r.plans.values():
        for i,piece in enumerate(r._stubs(plan)):
            for wire in slices(r._end_plan(plan,i),piece):
                fixed.add(bounds(wire.piece),wire,wire.radius)
    for plan in r.plans.values():
        if permitted is not None:
            r.permissions[plan.id].update(permitted.get(plan.id, ()))
        for w in plan.passages:
            piece = w.line()
            if hit := r.hits_solid(plan,piece,terminals=(),certified_only=True):
                return RouteFailure('no_path',plan.id,(hit.blocker,),hit.where,f'mandatory passage {w.key}: {hit.text()}')
            for wire in slices(plan,piece):
                box = bounds(wire.piece)
                if hit := r._wires_near(wire,fixed,box,certified_only=True):
                    return RouteFailure('no_path',plan.id,(hit.blocker,),hit.where,f'mandatory passage {w.key}: {hit.text()}')
                fixed.add(box,wire,wire.radius)
    return None


def _bend_traps(scene: Scene, permitted: Mapping[ID, Collection[ID]] | None):
    holds.require_clear()
    try:
        router = _Router(scene, RouteConfig(0, 0, 0, (), 0), 0)
    except _Refusal:
        return
    for plan in router.plans.values():
        if permitted is not None:
            router.permissions[plan.id].update(permitted.get(plan.id, ()))
        ends = tuple(router._end_plan(plan,i) for i in (0,1))
        yield from router._bend_traps(plan,router._stubs(plan),ends)


def _bend_trap_failure(scene: Scene, *, permitted: Mapping[ID, Collection[ID]] | None = None) -> RouteFailure | None:
    """First certified bend obstruction; absence proves nothing about route feasibility."""
    return next(_bend_traps(scene,permitted),None)


def _bend_trap_failures(scene: Scene, *, permitted: Mapping[ID, Collection[ID]] | None = None) -> tuple[RouteFailure,...]:
    """Batch certified exit obstructions for placement repair without running path search."""
    return tuple(_bend_traps(scene,permitted))


def _preflight_failures(scene: Scene) -> tuple[RouteFailure,...]:
    """All proved static refusals, including compulsory straights and fixed stock."""
    holds.require_clear()
    try:
        r = _Router(scene,RouteConfig(0,0,0,(),0),0)
    except _Refusal:
        return ()
    return tuple(r._preflight_failures(certified_only=True))


@dataclass(frozen=True,slots=True)
class RouteDiagnostic:
    routed_count: int
    preflight_ok: bool
    failure: RouteFailure | None
    work: int


def _check_config(config):
    if (config.max_expansions < 0 or min(config.max_reorders, config.max_ripups) < 0 or
        config.candidate_limit < 1 or not config.grid_pitches_mm or
        any(not isfinite(p) or p <= 0. for p in config.grid_pitches_mm)):
        raise ValueError('invalid route work budget')


@dataclass(frozen=True,slots=True)
class IsolationResult:
    total: int
    preflight_ok: bool
    isolated: tuple[ID,...]
    failures: tuple[RouteFailure,...]
    work: int
    untested: tuple[ID,...]
    proofs: Mapping[ID,IsolationProof]
    reused: tuple[ID,...]


def _route_isolated(inputs: Inputs,placement: Placement,config: RouteConfig,seed: int, *,
                    max_misses: int | None = None, field_only: bool = False,
                    prior: Mapping[ID,IsolationProof] | None = None) -> IsolationResult:
    """Certify paths individually, not as a layout; search only missing and invalidated paths."""
    holds.require_clear()
    _check_config(config)
    if max_misses is not None and (type(max_misses) is not int or max_misses<1):
        raise ValueError('max_misses must be a positive integer')
    conductors = inputs.schedule.conductors
    r = None

    def result(pass_screen,proofs=None,failures=(),reused=()):
        proofs = {} if proofs is None else dict(sorted(proofs.items()))
        tried = proofs.keys() | {h.conductor_id for h in failures}
        return IsolationResult(len(conductors),pass_screen,tuple(proofs),tuple(failures),
                               0 if r is None else r.budget.work,tuple(sorted(conductors.keys()-tried)),
                               proofs,tuple(sorted(reused)))
    try:
        if any(c.role.value is None for c in inputs.schedule.conductors.values()):
            raise _Refusal('invalid_scene','schedule has an unresolved conductor role')
        r = _Router(build_scene(inputs,placement,{}),config,seed)
        rank,install_groups = r._prepare_wiring()
        install_groups()
        if blocked := r._place_loops(0):
            cid,hit = blocked
            failure = r._negotiation_failure(cid,hit)
            if r.budget.exhausted:
                failure = replace(failure,kind='work_limit')
            return result(True,failures=(failure,))
    except _Refusal as e:
        return result(r is not None and r.preflight_ok,failures=(e.failure,))
    except SchemaError as e:
        failure = RouteFailure('invalid_scene',None,(),None,str(e))
        return result(r is not None and r.preflight_ok,failures=(failure,))

    r.bank_seed = r.rng.getrandbits(64)
    serial = count()
    if proof := r._finish():
        cid,hit = proof
        return result(True,failures=(r._negotiation_failure(cid,hit),))
    trials = _IsolationTrials(r)
    proofs = {cid:(q,None) for cid,q in r.routes.items()}
    reused,failed = [],[]
    if prior:
        for cid in sorted((r.plans.keys() & prior.keys()) - proofs.keys()):
            if proof := trials.replay(cid,prior[cid]):
                proofs[cid] = proof
                reused.append(cid)
    order = sorted(r.plans.keys()-proofs.keys(),key=rank)
    for i,cid in enumerate(order):
        remaining = r.budget.limit-r.budget.order_work
        if remaining<=0:
            break
        share = max(1,remaining//(len(order)-i))
        bank = []
        start = r.budget.order_work
        failure = r._grow_bank(cid,bank,serial,share,1,field_only=field_only)
        for option in bank:
            if (hit := trials.check(option.route,option.splice)) is None:
                proofs[cid] = option.route,option.splice
                break
            failure = r._negotiation_failure(cid,hit[1])
        else:
            if r.budget.order_work-start>=share and not bank:
                failure = replace(failure,kind='work_limit')
            failed.append(failure)
            if max_misses is not None and len(failed)>=max_misses:
                break
    return result(True,proofs,failed,reused)


def _route_diagnostic(inputs: Inputs, placement: Placement, config: RouteConfig, seed: int) -> RouteDiagnostic:
    """Report peak installed wires and the final witness, without exporting a partial layout."""
    holds.require_clear()
    _check_config(config)
    r = None
    try:
        if any(c.role.value is None for c in inputs.schedule.conductors.values()):
            raise _Refusal('invalid_scene','schedule has an unresolved conductor role')
        r = _Router(build_scene(inputs,placement,{}),config,seed)
        failure = r._feasible().failure
    except _Refusal as e:
        failure = e.failure
    except SchemaError as e:
        failure = RouteFailure('invalid_scene',None,(),None,str(e))
    return (RouteDiagnostic(0,False,failure,0) if r is None else
            RouteDiagnostic(r.routed_peak,r.preflight_ok,failure,r.budget.work))


def _routing_inputs(frozen: FrozenInputs) -> Inputs:
    identity = codec.run_identity(frozen)
    inputs = frozen.inputs
    if (not inputs.approval.frozen or inputs.approval.open_ids or
        (identity.catalogue_sha256, identity.schedule_sha256, identity.rules_sha256) !=
        (inputs.catalogue_sha256, inputs.schedule_sha256, inputs.rules_sha256)):
        raise ApprovalError('routing requires current frozen input digests and approval')
    return inputs


def route_layout(frozen: FrozenInputs, placement: Placement, config: RouteConfig, seed: int) -> RouteResult:
    holds.require_clear()
    inputs = _routing_inputs(frozen)
    _check_config(config)
    router = None
    try:
        if any(c.role.value is None for c in inputs.schedule.conductors.values()):
            raise _Refusal('invalid_scene', 'schedule has an unresolved conductor role')
        scene = build_scene(inputs, placement, {})
        router = _Router(scene, config, seed)
        return router.solve()
    except _Refusal as error:
        return RouteResult({}, {}, error.failure, 0 if router is None else router.budget.work)
    except SchemaError as error:
        return RouteResult({}, {}, RouteFailure('invalid_scene', None, (), None, str(error)), 0)
