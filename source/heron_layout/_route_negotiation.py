"""Static path banks and negotiated congestion for an entire placement."""
from __future__ import annotations

from collections import Counter
from itertools import chain, combinations, count, islice
from math import ceil, dist, floor
from random import Random
from typing import NamedTuple

from scipy.spatial import cKDTree

from .geometry import bounds, length, point
from .model import Box, Route, RouteFailure, RouteResult, SplicePlacement
from .scene import add_splices
from ._route_clearance import ZERO, Spatial, box_far, local, motion_bounds
from ._route_price import PriceField
from ._route_motion import _Hit, _Wire
from ._route_plan import _port
from ._route_search import crossing_detours, fillet, offset_corridors
from ._route_hardware import _hardware_clear
from ._route_stock import local_stock_paths
from ._route_part_paths import _compatible_fans, _joint_choices
 
 
_BANK_SIZE = 24
_MAX_ROUNDS = 60
_STAGNANT_ROUNDS = 12
_PRICE_PITCH = 12.
_AXIAL_NEIGHBOURS = ((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))


def _cell(point,pitch=_PRICE_PITCH):
    return tuple(floor(x/pitch) for x in point)


def _cells(piece):
    steps = max(1,ceil(length(piece)/(_PRICE_PITCH/2)))
    return {_cell(point(piece,i/steps)) for i in range(steps+1)}


def _envelope(boxes):
    return Box(tuple(min(b.lo_mm[i] for b in boxes) for i in range(3)),
               tuple(max(b.hi_mm[i] for b in boxes) for i in range(3)))


class _Option(NamedTuple):
    serial: int
    route: Route
    splice: SplicePlacement | None
    cost: float
    cells: frozenset
    entries: tuple
    rest: Spatial
    stroke: Spatial
    hardware: tuple
    box: Box
    radius: float

    @property
    def id(self):
        return self.route.conductor_id


class _Guide:
    def __init__(self,field,cid,radius,present):
        self.field,self.cid,self.radius,self.present = field,cid,radius,present
        self.sample = field.sampler(radius,cid,present)
        self.pieces = {}
        self.rasters = {}

    def __call__(self,piece):
        if piece not in self.pieces:
            size = length(piece)
            steps = max(1,ceil(size/4.))
            total = sum(self.sample(point(piece,(i+.5)/steps)) for i in range(steps))
            self.pieces[piece] = total*size/(steps*_PRICE_PITCH)
        return self.pieces[piece]

    def for_radius(self,radius):
        if radius==self.radius:
            return self
        return _Guide(self.field,self.cid,radius,self.present)

    def raster(self,lo,hi,grid):
        key = lo,hi,grid
        if key not in self.rasters:
            self.rasters[key] = self.field.raster(self.radius,self.cid,lo,hi,self.present,grid=grid)
        return self.rasters[key]


class _Congestion:
    def __init__(self, router, selected):
        self.router = router
        self.cache = {}
        self.samples = {}
        self.history = Counter()
        self.banned = set()
        self.field = PriceField(router.gap,_PRICE_PITCH,selected)

    def overlaps(self,a,b):
        key = tuple(sorted((a.serial,b.serial)))
        if key not in self.cache:
            self.cache[key] = self._overlaps(a,b)
        return self.cache[key]

    def _samples(self,option):
        if option.serial not in self.samples:
            positions,wires = [],[]
            for w in option.entries:
                steps = max(1,ceil(length(w.piece)/8.))
                positions.extend(point(w.piece,i/steps) for i in range(steps+1))
                wires.extend((w,)*(steps+1))
            self.samples[option.serial] = cKDTree(positions),positions,wires
        return self.samples[option.serial]

    def _sampled_hits(self,a,b):
        ai,ap,aw = self._samples(a)
        bi,bp,bw = self._samples(b)
        gap = self.router.gap
        for i,near in enumerate(ai.query_ball_tree(bi,a.radius+b.radius+gap)):
            first = aw[i]
            for j in near:
                second = bw[j]
                shared = first.bundle and second.bundle and not first.bundle.isdisjoint(second.bundle)
                upper = dist(ap[i],bp[j])-first.radius-second.radius-(0. if shared else gap)+1.e-8
                if upper<0.:
                    yield _Hit(b.id,'sampled wire tube overlap',ap[i],upper)

    def _overlaps(self,a,b):
        r = self.router
        if box_far(a.box,b.box,a.radius+b.radius+r.gap):
            return ()
        hits = {}
        def record(h):
            cell = _cell(h.where)
            previous = hits.get(cell)
            if previous is None or _severity(h)>_severity(previous):
                hits[cell] = h
        # A sample may price a collision; samples never establish clearance.
        # Only compute tight distance bounds when no definite overlap was sampled.
        for hit in self._sampled_hits(a,b):
            record(hit)
        if hits:
            return tuple(sorted(hits.items()))
        group = r.plans[a.id].loops
        for hit in r._indexed_contacts(a.entries,group[0].id if group else None,b.rest,b.stroke,probes=16):
            record(hit)
        for left,right in ((a,b),(b,a)):
            for box,v in left.hardware:
                for area,w in right.rest.near(box,0.):
                    if w.shift_a==w.shift_b==ZERO and not box_far(box,area,w.radius):
                        if h := r._sweep_constraint(w.piece,ZERO,ZERO,w.radius,v):
                            record(_Hit(right.id,'splice body or reserve against wire',*h))
                for area,w in right.stroke.near(box,0.):
                    if not box_far(box,area,w.radius):
                        if h := r._sweep_constraint(w.piece,w.shift_a,w.shift_b,w.radius,v):
                            record(_Hit(right.id,'splice body or reserve against wire stroke',*h))
        for x,v in a.hardware:
            for y,w in b.hardware:
                if not _hardware_clear(v,x,w,y,r.splice_body_gaps):
                    record(_Hit(b.id,'splice bodies or reserves have no certified separation',v.frame.origin_mm))
        return tuple(sorted(hits.items()))

    def edges(self,options):
        visits = tuple(options.values())
        return {(a.id,b.id):hits for i,a in enumerate(visits) for b in visits[i+1:]
                if (hits:=self.overlaps(a,b))}

    def score(self,option,selected,present):
        sites = sum(_severity(h) for other in selected.values() if other.id!=option.id
                    for _,h in self.overlaps(option,other))
        return option.cost+present*sites+sum(self.history.get(c,0.) for c in sorted(option.cells)),sites,option.serial

    def remember(self,edges):
        for hits in edges.values():
            for key,h in hits:
                for delta in _AXIAL_NEIGHBOURS:
                    cell = tuple(x+d for x,d in zip(key,delta))
                    fee = 4.*_severity(h) if delta==(0,0,0) else _severity(h)
                    self.history[cell] += fee
                    self.field.remember(cell,fee)

    def guide(self,cid,present,field=None):
        return _Guide(self.field if field is None else field,cid,self.router.plans[cid].radius,present)

    def swap_pair(self,edge,banks,chosen,present):
        """Move two colliding paths together when either move alone is too costly."""
        a,b = edge
        rest = {k:o for k,o in chosen.items() if k not in edge}
        def finalists(cid):
            bank = ((self.score(o,rest,present),o) for o in banks[cid] if o.serial not in self.banned)
            return sorted(bank,key=lambda row:row[0])[:6]
        def joint(x,y):
            cost = sum(_severity(h) for _,h in self.overlaps(x[1],y[1]))
            return x[0][0]+y[0][0]+present*cost,x[0][1]+y[0][1]+cost
        aa = self.score(chosen[a],rest,present),chosen[a]
        bb = self.score(chosen[b],rest,present),chosen[b]
        trial = min(((joint(x,y),x[1],y[1]) for x in finalists(a) for y in finalists(b)),
                    default=None,key=lambda row:(row[0],row[1].serial,row[2].serial))
        if trial and trial[0]<joint(aa,bb):
            return trial[1:]
        return ()


def _severity(hit):
    return 1.+min(4.,max(0.,-(hit.upper or 0.)))


class _NegotiatedPaths:
    def _option(self,route,serial,splice=None,world=None):
        previous = self.scene
        if world is not None:
            self.scene = world
        try:
            entries = tuple(self.entries(self.plans[route.conductor_id],route))
            hardware = () if splice is None else tuple((bounds(v),v) for v in world.solids.values()
                                                           if v.owner==splice.id and v.kind not in ('cutout','hot_zone','bundle_lane'))
        finally:
            self.scene = previous
        rest,stroke = Spatial(),Spatial()
        for w in entries:
            area = bounds(w.piece)
            rest.add(area,w,w.radius)
            if w.shift_a!=ZERO or w.shift_b!=ZERO:
                stroke.add(motion_bounds(area,w.shift_a,w.shift_b),w,w.radius)
        box = _envelope(tuple(b for source in (rest.entries,stroke.entries,hardware) for b,_ in source))
        cells = frozenset(c for span in route.spans for piece in span.pieces for c in _cells(piece))
        cost = sum(length(p)+2. for s in route.spans for p in s.pieces)+180.*len(route.splice_ids)
        return _Option(serial,route,splice,cost,cells,entries,rest,stroke,hardware,box,max(w.radius for w in entries))

    def _bank_signature(self,route,splice):
        geometry = tuple(tuple(_cell(point(p,t),3.) for p in s.pieces for t in (0.,.5,1.)) for s in route.spans)
        return geometry,splice

    def _nudge(self,plan,option,witness):
        if plan.passages or plan.loops or option.splice is not None:
            return
        a,b = _port(plan.a,self.surplus),_port(plan.b,self.surplus)
        path = option.route.spans[0].pieces
        if len(path)==1 and witness is not None:
            corners = crossing_detours(a,b,plan.bend,witness.where,2*plan.radius+self.gap)
        else:
            corners = chain.from_iterable(islice(offset_corridors(path,a,b,step,local_first=True),28)
                                         for step in (.18,.45,min(1.,plan.radius/2),plan.radius+self.gap))
        for vertices in corners:
            if not self.budget.spend():
                return
            if (pieces:=fillet(vertices,a,b,plan.bend,self.turn)) and (route:=self._path_candidate(plan,pieces,())):
                yield route

    def _grow_bank(self,cid,options,serial,allowance,target,*,nudge=None,price=None,field_only=False):
        plan = self.plans[cid]
        signatures = {self._bank_signature(o.route,o.splice) for o in options}
        start = self.budget.order_work
        ceiling = min(start+allowance,self.budget.limit)
        self.best,self.hits = None,{}
        self.search_price = price
        self.stock_field_blocked = False
        original_rng = self.rng
        self.rng = Random(f'{self.bank_seed}:{cid}:{len(options)}:{start if price is not None else 0}')
        self.wide_search = True
        self.graph_share = max(64,allowance)
        self.graph_end = self.budget.probe_stop = ceiling
        self.candidate_limit = max(_BANK_SIZE,self.config.candidate_limit)
        eligible = plan.can_splice
        initial = len(options)
        stroke_checked = {}

        def collect(route,splice=None,world=None,*,exact_geometry=False):
            key = self._bank_signature(route,splice)
            if not exact_geometry and key in signatures:
                return False
            if exact_geometry and any(o.route==route and o.splice==splice for o in options):
                return True
            signatures.add(key)
            if plan.loops:
                span = route.spans[0]
                h = self._sweep_self(plan,route,0,span)
                if h is None:
                    for j,p in enumerate(span.pieces):
                        da,db = self._motion(plan,route,0,j)
                        if da==db==ZERO:
                            continue
                        wire = _Wire(cid,plan.radius,p,None,da,db)
                        if wire not in stroke_checked:
                            stroke_checked[wire] = self._sweep_wire(plan,wire)
                        if h := stroke_checked[wire]:
                            break
                if h is not None:
                    self.record(h)
                    return False
            options.append(self._option(route,next(serial),splice,world))
            return True

        try:
            if self._fan_link(plan):
                for route,splice,world in self._fan_continuations(plan,ceiling,field_only=field_only):
                    if collect(route,splice,world,exact_geometry=price is not None) and len(options)-initial>=target:
                        break
                return None if options else self._negotiation_failure(cid,self.best)
            stocked = any(x is not None and x.available_mm.value is not None for x in plan.leads)
            connectors = all(self.scene.inputs.schedule.instances[t.ref.instance_id].role=='factory_connector'
                             for t in (plan.a,plan.b))
            if price is None and (stocked or connectors) and not plan.passages and not plan.loops:
                # Preserve short analytic paths exposed to placement by the
                # reach cells, even if a quantized bend would exceed stock.
                self.budget.probe_stop = min(ceiling,start+max(16,min(144,allowance//3)))
                stock_paths,_,_ = local_stock_paths(self,(cid,),limit=1,bank_size=1,spend=self.budget.spend,
                                                    allow_uncapped=connectors)
                self.budget.probe_stop = ceiling
                for ((route,_),) in stock_paths:
                    if collect(route) and (field_only or target==1):
                        return None
            if field_only:
                if any(collect(route) for route in self._candidates(plan,field_only=True)):
                    return None
                if eligible and any(collect(route,splice,world)
                                    for route,splice,world in self._splice_candidates(plan,field_only=True)):
                    return None
                return self._negotiation_failure(cid,self.best)
            field_found = False
            if price is not None:
                # The lattice owns a full solve, bounded only by the layout's
                # remaining work, not the smaller budget of a tree proposal.
                self.graph_end = self.budget.probe_stop = self.budget.limit
                for route in self._candidates(plan,field_only=True):
                    if collect(route,exact_geometry=True):
                        field_found = True
                        break
                if eligible and (self.stock_field_blocked or not plan.direct) and not field_found:
                    # A direct field that exceeds stock is solved as two
                    # priced fields, not by launching another tangent tree.
                    for route,splice,world in self._splice_candidates(plan,field_only=True):
                        if collect(route,splice,world,exact_geometry=True):
                            break
                    return self._negotiation_failure(cid,self.best) if not options else None
                self.graph_end = self.budget.probe_stop = ceiling
            if nudge is not None:
                for route in self._nudge(plan,*nudge):
                    # A sub-millimetre repair normally occupies the same
                    # coarse signature as the colliding path it repairs.
                    collect(route,exact_geometry=True)
            if eligible and (not options or price is not None):
                stop = start+allowance*(2 if price is not None else 3)//4
                self.graph_end = self.budget.probe_stop = min(stop,ceiling)
            if price is None and target>len(options)-initial and ceiling-self.budget.order_work>=160:
                for route in self._candidates(plan,field_only=True):
                    if collect(route):
                        field_found = True
                        break
            if not field_found and len(options)-initial<target:
                for route in self._candidates(plan):
                    collect(route)
                    if len(options)-initial>=target:
                        break
            if eligible and not field_found and (not options or price is not None and len(options)-initial<target):
                self.graph_end = self.budget.probe_stop = ceiling
                for route,splice,world in self._splice_candidates(plan):
                    collect(route,splice,world)
                    if len(options)-initial>=min(target,4):
                        break
        finally:
            self.rng = original_rng
            self.search_price = None
            self.budget.probe_stop = None
            self.candidate_limit = self.config.candidate_limit
        return self._negotiation_failure(cid, self.best) if not options else None

    def _negotiation_failure(self,cid,hit):
        plan = self.plans[cid]
        if hit is None:
            return RouteFailure('no_path',cid,(plan.a.ref.instance_id,plan.b.ref.instance_id),plan.a.point_mm,
                                'no candidate preserved the required straights, heading and minimum bend radius; bounded search only')
        frequent = sorted((k for k in self.hits if k in self.scene.solids),key=lambda k:(-self.hits[k],k))
        return RouteFailure('no_path',cid,tuple(dict.fromkeys((hit.blocker,*hit.others,*frequent[:3]))),hit.where,
                            hit.text()+'; bounded search only')

    def _install_choice(self,selected,base):
        self.routes = {cid:o.route for cid,o in selected.items()}
        self.splices = {o.splice.id:o.splice for o in selected.values() if o.splice is not None}
        self._use_scene(add_splices(base,self.splices) if self.splices else base)
        self.reindex()

    def _repair_edge(self,edge,hits,chosen,locked,prices,base,serial):
        """Try exact local alternatives in two lifted installations, not soft costs."""
        if any(self._fan_link(self.plans[k]) or chosen[k].splice is not None for k in edge):
            return ()
        saved = self.scene,self.obstacles,self.routes,self.splices,self.wires,self.withdrawals
        flags = self.graph_end,self.budget.probe_stop,self.best,self.hits,self.stock_field_blocked
        witness = max((h for _,h in hits),key=_severity)
        rest = {k:o for k,o in chosen.items() if k not in edge}

        def alternatives(cid,held,pitches):
            self._install_choice(held,base)
            self.best,self.hits = None,{}
            self.graph_end = self.budget.probe_stop = min(self.budget.limit,self.budget.order_work+384)
            p = self.plans[cid]
            nudges = self._nudge(p,chosen[cid],witness)
            field = (r for pitch in pitches for r in self._candidates(p,field_only=True,pitch=pitch))
            for route in chain(nudges,field):
                option = self._option(route,next(serial))
                if option.route != chosen[cid].route and not any(prices.overlaps(option,other) for other in held.values()):
                    yield option

        try:
            if all(k not in locked and not self.plans[k].passages and any(self.plans[k].leads) for k in edge):
                self._install_choice(rest,base)
                self.best,self.hits = None,{}
                options,_,_ = local_stock_paths(self,edge,bank_size=48,spend=self.budget.spend)
                for jointly in options:
                    choice = tuple(self._option(route,next(serial)) for route,_ in jointly)
                    if all(not prices.overlaps(o,other) for o in choice for other in rest.values()):
                        return choice
            directions = tuple(pair for pair in (edge,edge[::-1]) if pair[0] not in locked)
            for cid,partner in directions:
                for option in alternatives(cid,{**rest,partner:chosen[partner]},(6.,4.)):
                    return (option,)
            for cid,partner in directions:
                if partner in locked:
                    continue
                # Save at most three first-wire proposals; each second-wire
                # solve changes the hard-wired environment and its caches.
                for first in tuple(islice(alternatives(cid,rest,(6.,)),3)):
                    for second in alternatives(partner,{**rest,cid:first},(6.,4.)):
                        return first,second
            return ()
        finally:
            self.scene,self.obstacles,self.routes,self.splices,self.wires,self.withdrawals = saved
            self.graph_end,self.budget.probe_stop,self.best,self.hits,self.stock_field_blocked = flags
            self._obstacle_cache.clear()

    def _initial_banks(self,order,serial,share):
        banks,failures = {},{}
        for cid in order:
            options = banks[cid] = self.fan_seed.get(cid,[])
            if cid in self.routes:
                route = self.routes[cid]
                splice = self.splices[route.splice_ids[0]] if route.splice_ids else None
                options.append(self._option(route,next(serial),splice,self.scene if splice else None))
            elif not options and (failure := self._grow_bank(cid,options,serial,share,_BANK_SIZE)):
                failures[cid] = failure
        return banks,failures

    def _seed_fans(self,base,order,serial,share):
        variants = self._fan_variants(base)
        if not variants:
            return {}
        states = _joint_choices(self,variants)
        stop = self.budget.order_work+min(self.budget.limit//5,24_000)
        coverage = Counter()
        for groups in states:
            n = len(groups)
            if n==0 or self.budget.order_work+48>=stop:
                break
            if coverage[n]>=3:
                continue
            coverage[n] += 1
            options = {}
            self._fan_apply(groups,base)
            members = tuple(k for k in order if self._fan_link(self.plans[k]))
            for cid in members:
                allowance = min(share,1200,(stop-self.budget.order_work)//max(1,len(members)-len(options)))
                if allowance<48:
                    break
                bank = options[cid] = []
                if self._grow_bank(cid,bank,serial,allowance,1,field_only=True):
                    break
            if len(options)==len(members) and all(options.values()):
                self.fan_seed = options
                return variants
        self._fan_apply({},base)
        return {}

    def _renegotiate_fans(self,chosen,banks,edges,prices,present,base,serial,share,variants,positions):
        if not self.fan_active:
            return
        affected = Counter(k for pair in edges for k in pair)
        active_owners = sorted(self.fan_active,key=lambda owner:(-sum(affected[k] for k in self.fan_active[owner].members),owner))
        for owner in active_owners:
            old = self.fan_active[owner]
            members = old.members
            if not any(affected[k] for k in members) or not all(k in chosen for k in members):
                continue
            rest = {k:o for k,o in chosen.items() if k not in members}
            prior = self.fan_active.copy()
            others = tuple(g for k,g in prior.items() if k!=owner)
            def cost(rows):
                hits = chain(combinations(rows,2),((a,b) for a in rows for b in rest.values()))
                return sum(_severity(h) for a,b in hits for _,h in prices.overlaps(a,b)),sum(o.cost for o in rows)
            baseline = cost(tuple(chosen[k] for k in members))
            pool = variants[owner]
            for _ in range(min(2,len(pool))):
                group = pool[positions[owner]%len(pool)]
                positions[owner] += 1
                if group is old or any(not _compatible_fans(self,group,g) for g in others):
                    continue
                # A loop may have been repacked during negotiation. Check the
                # candidate against current fixed geometry without its old fan.
                without = {k:g for k,g in prior.items() if k!=owner}
                self._fan_apply(without,base)
                if any(self._wires_near(w,self.fixed,box) for row in group.rows for box,w in row.wires):
                    continue
                if any(not self._splice_space((v for _,v in row.hardware),row.launch.conductor_id) for row in group.rows):
                    continue
                self._fan_apply({**without,owner:group},base)
                field = PriceField(self.gap,_PRICE_PITCH,rest)
                field.history = prices.field.history
                new = {}
                for cid in members:
                    allowance = min(share,960,(self.budget.limit-self.budget.order_work)//(len(members)+3))
                    if allowance<48:
                        break
                    bank = new[cid] = []
                    if self._grow_bank(cid,bank,serial,allowance,1,price=prices.guide(cid,present,field)):
                        break
                    field.choose(bank[0])
                if len(new)!=len(members) or not all(new.values()):
                    continue
                rows = tuple(new[k][0] for k in members)
                if cost(rows)<baseline:
                    for o in rows:
                        chosen[o.id] = o
                        prices.field.choose(o)
                    banks.update(new)
                    return
            self._fan_apply(prior,base)
            break

    def _change_loop_banks(self,banks,failures,order,serial,share):
        for loop in sorted(self.rules.loops.values(),key=lambda x:x.id):
            members = tuple(k for k in order if k in loop.members.value)
            missing = tuple(k for k in members if k in failures)
            if not missing or any(k in self.routes for k in members):
                continue
            left = self.budget.limit*4//5-self.budget.order_work
            room = min(share,left//(len(members)+2))
            if room<128:
                continue
            previous = {k:self.loop_shapes[k] for k in members}
            fixed = self.fixed
            self.budget.probe_stop = self.budget.order_work+room
            try:
                changed = self._retry_loop(loop,0,len(members),departure=True)
            finally:
                self.budget.probe_stop = None
            if not changed:
                continue
            available = {}
            local_failures = {}
            for cid in (*missing,*(k for k in members if k not in failures)):
                options = available[cid] = []
                if failure := self._grow_bank(cid,options,serial,room,max(4,_BANK_SIZE//2)):
                    local_failures[cid] = failure
                    if len(local_failures)>=len(missing):
                        break
            if len(available)==len(members) and len(local_failures)<len(missing):
                banks.update(available)
                for cid in members:
                    failures.pop(cid,None)
                failures.update(local_failures)
            else:
                self.loop_shapes.update(previous)
                self.fixed = fixed

    def _renegotiate_loop(self,chosen,banks,edges,prices,present,order,serial,share):
        """Replace an entire loop shape only if all its members have new paths."""
        pressure = Counter()
        layouts = {}
        for pair,hits in edges.items():
            for cid in pair:
                plan = self.plans[cid]
                if not plan.loops:
                    continue
                loop = plan.loops[0]
                _,reserve = self._loop_space(plan,loop)
                for _,hit in hits:
                    p = local(reserve.frame,hit.where)
                    if all(x-5.<=y<=z+5. for x,y,z in zip(reserve.solid.lo_mm,p,reserve.solid.hi_mm)):
                        pressure[loop.id] += _severity(hit)
                        layouts[loop.id] = loop
        for id in sorted(pressure,key=lambda k:(-pressure[k],k)):
            loop = layouts[id]
            members = tuple(k for k in order if k in loop.members.value)
            if not members or any(k not in chosen or k in self.routes for k in members):
                continue
            budget_left = self.budget.limit-self.budget.order_work
            if budget_left<192*len(members):
                return
            indexes = self.fixed,self.wires,self.withdrawals
            old = {k:self.loop_shapes[k] for k in members}
            allowed = max(256,min(share,budget_left//(2*len(members))))
            self.budget.probe_stop = self.budget.order_work+allowed
            try:
                changed = self._retry_loop(loop,len(self.rounds),len(members),departure=True)
            finally:
                self.budget.probe_stop = None
            if not changed:
                continue
            others = {k:o for k,o in chosen.items() if k not in old}
            active = PriceField(self.gap,_PRICE_PITCH,others)
            active.history = prices.field.history
            options = {}
            trial = dict(others)
            for cid in members:
                bank = options[cid] = []
                if self._grow_bank(cid,bank,serial,allowed,1,price=prices.guide(cid,present,active)):
                    break
                pick = min(bank,key=lambda x:prices.score(x,trial,present))
                active.choose(pick)
                trial[cid] = pick
            if len(trial)==len(chosen):
                def score(selection):
                    rest = tuple(selection[k] for k in selection if k not in old)
                    group = tuple(selection[k] for k in members)
                    contacts = sum(_severity(h) for i,a in enumerate(group) for b in (*rest,*group[:i])
                                   for _,h in prices.overlaps(a,b))
                    return contacts,sum(x.cost for x in group)
                if score(trial)<score(chosen):
                    for cid in members:
                        chosen[cid] = trial[cid]
                        prices.field.choose(trial[cid])
                    banks.update(options)
                    return
            self.loop_shapes.update(old)
            self.fixed,self.wires,self.withdrawals = indexes
            break

    def _nonoverlap(self,chosen,edges,locked):
        retained = set(chosen)
        pending = list(edges)
        while pending:
            counts = Counter(c for edge in pending for c in edge if c not in locked)
            if not counts:
                retained.difference_update(c for edge in pending for c in edge)
                break
            victim = max(counts,key=lambda c:(counts[c],c))
            retained.remove(victim)
            pending = [edge for edge in pending if victim not in edge]
        self.routed_peak = max(self.routed_peak,len(retained))
        return retained

    def _negotiate(self,order):
        base,obstacles = self.scene,self.obstacles
        locked = dict(self.routes)
        locked_splices = dict(self.splices)
        self.pinned.update(locked)
        self.bank_seed = self.rng.getrandbits(64)
        share = max(1,self.budget.limit*2//(5*max(1,len(order)-len(locked))))
        serial = count()
        variants = self._seed_fans(base,order,serial,share)
        fan_positions = Counter()
        banks,failures = self._initial_banks(order,serial,share)
        self.fan_seed.clear()
        serial = count(max((o.serial for options in banks.values() for o in options),default=-1)+1)
        self.alone = sum(bool(bank) for bank in banks.values())
        self.isolation_failures = tuple(failures.values())
        if failures:
            self._change_loop_banks(banks,failures,order,serial,share)
            for cid in tuple(failures):
                left = self.budget.limit*4//5-self.budget.order_work
                allowance = left//len(failures)
                if allowance>share:
                    failure = self._grow_bank(cid,banks[cid],serial,allowance,_BANK_SIZE)
                    if failure:
                        failures[cid] = failure
                    else:
                        del failures[cid]
            self.alone = sum(bool(bank) for bank in banks.values())
            self.isolation_failures = tuple(failures.values())

        chosen = {cid:min(bank,key=lambda o:(o.cost,o.serial)) for cid,bank in banks.items() if bank}
        prices = _Congestion(self,chosen)
        self.rounds.clear()
        rank = {cid:i for i,cid in enumerate(order)}
        best_score,best_edges,best_round = None,{},0
        proof_failure = None
        limit = min(self.config.max_ripups,_MAX_ROUNDS)
        for completed in range(limit+1):
            edges = prices.edges(chosen)
            affected = Counter(c for edge in edges for c in edge)
            self._nonoverlap(chosen,edges,locked)
            sites = sum(map(len,edges.values()))
            self.rounds.append((len(edges),sites))
            final_hit = None
            if not edges:
                self._install_choice(chosen,base)
                if proof := self._finish():
                    cid,final_hit = proof
                    proof_failure = self._negotiation_failure(cid,final_hit)
                    if final_hit.blocker in chosen and final_hit.detail.startswith('withdrawing'):
                        cid = final_hit.blocker
                    affected[cid] = 1
                    prices.banned.add(chosen[cid].serial)
                else:
                    self.certified_peak = max(self.certified_peak,len(chosen))
                    if not failures:
                        self.pinned.update(cid for cid,_ in self.fan_starts)
                        self.wide_search = False
                        return RouteResult(dict(sorted(self.routes.items())),dict(sorted(self.splices.items())),None,self.budget.work)
                self.routes = locked.copy()
                if not self.fan_active:
                    self.scene,self.obstacles,self.splices = base,obstacles,locked_splices
                    self._obstacle_cache.clear()
                else:
                    self._fan_apply(self.fan_active,base)
                self.reindex()
                if final_hit is None:
                    break

            depth = sum(_severity(hit)-1. for hits in edges.values() for _,hit in hits)
            score = (len(edges),sites,round(depth,2)) if edges else (1,1,round(_severity(final_hit)-1.,2))
            if best_score is None or score<best_score:
                best_score,best_edges,best_round = score,edges,completed
            if completed==limit or completed-best_round>=_STAGNANT_ROUNDS or self.budget.order_work>=self.budget.limit:
                break

            active = sorted((cid for cid in affected if cid not in locked),
                            key=lambda c:(-self.plans[c].bend if completed==0 else 0.,-affected[c],rank[c]))
            if not active:
                break
            prices.remember(edges)
            present = 30.*(completed+2)**1.4
            if 0<len(edges)<=3 and completed-best_round in (2,6,10):
                edge = min(edges,key=lambda e:(max(affected[k] for k in e),e))
                if repaired := self._repair_edge(edge,edges[edge],chosen,locked,prices,base,serial):
                    for option in repaired:
                        banks[option.id].append(option)
                        chosen[option.id] = option
                        prices.field.choose(option)
                    continue
            for cid in active:
                current = chosen[cid]
                options = banks[cid]
                remaining = self.budget.limit-self.budget.order_work
                if remaining>0:
                    allowance = min(max(256,share),max(1,remaining//len(active)))
                    witness = next((h for edge,hits in edges.items() if cid in edge for _,h in hits),None)
                    small_hit = len(edges)<=4 and witness is not None and witness.upper is not None and witness.upper>-.5
                    self._grow_bank(cid,options,serial,allowance,2 if small_hit else 1,
                                    nudge=(current,witness) if small_hit else None,price=prices.guide(cid,present))
                ranked = ((prices.score(o,chosen,present),o) for o in options if o.serial not in prices.banned)
                _,other = min(ranked,default=(None,None),key=lambda row:row[0])
                if other is not None and other.serial!=current.serial:
                    chosen[cid] = other
                    prices.field.choose(other)
            if completed-best_round>=2:
                if (completed+1)%4==0:
                    self._renegotiate_loop(chosen,banks,edges,prices,present,order,serial,share)
                    if variants:
                        self._renegotiate_fans(chosen,banks,edges,prices,present,base,serial,share,variants,fan_positions)
                pairs = (edge for edge in edges if all(k not in locked for k in edge))
                for edge in islice(pairs,3):
                    for option in prices.swap_pair(edge,banks,chosen,present):
                        chosen[option.id] = option
                        prices.field.choose(option)
        if failures:
            failure = next(iter(failures.values()))
        elif best_edges:
            (a,b),hits = next(iter(best_edges.items()))
            h = max((h for _,h in hits),key=_severity)
            failure = RouteFailure('no_path',a,(b,),h.where,h.text()+' after bounded congestion negotiation')
        else:
            failure = proof_failure
        return RouteResult({}, {}, failure, self.budget.work)
