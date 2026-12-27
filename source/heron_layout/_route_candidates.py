"""Deterministic centreline proposals and staged search tactics."""
from __future__ import annotations

from itertools import chain, islice
from math import dist, inf

from .geometry import length, point, tangent
from .model import LoopWitness, RouteInterval, Straight
from ._route_clearance import scale, shifted
from ._route_field import _lattice_pitch, find_field
from ._route_motion import _Hit
from ._route_plan import _loop_interval, _port, _reversed
from ._route_rrt import tangent_tree
from ._route_search import (EPS, Port, bypasses, corridors, direct, fillet, inclined_layers, interleave, join,
                            layers, offset_corridors, return_corridors, transverse_return, visibility)
from ._route_stock import stock_slews
from ._route_unfused import short_corners, slant_prefixes


_STIFF_BEND_MM = 18.


class _CandidatePaths:
    def _companions(self, plan, a, b):
        """Paths beside an installed wire between the same parts, or into the same service loop."""
        if a.point != plan.a.point_mm or not plan.loops and (b.point != plan.b.point_mm or plan.passages):
            return
        a_owner,b_owner = plan.a.ref.instance_id,plan.b.ref.instance_id
        for cid in sorted(self.routes):
            route, other = self.routes[cid], self.plans[cid]
            if len(route.spans) != 1:
                continue
            pieces = route.spans[0].pieces
            if other.reverse:
                pieces = tuple(_reversed(p) for p in reversed(pieces))
            if plan.loops:
                if other.loops != plan.loops or other.a.ref.instance_id != a_owner:
                    continue
                group = route.loop_witnesses[0].translating_piece_indices
                pieces = pieces[:len(pieces)-1-group[-1] if other.reverse else group[0]]
            elif other.passages or {other.a.ref.instance_id,other.b.ref.instance_id} != {a_owner,b_owner}:
                continue
            elif other.a.ref.instance_id != a_owner:
                pieces = tuple(_reversed(p) for p in reversed(pieces))
            if dist(tangent(pieces[0],0.),a.axis) > EPS or dist(tangent(pieces[-1],1.),scale(b.axis,-1.)) > EPS:
                continue
            separation = plan.radius+other.radius+self.gap+.5
            yield from offset_corridors(pieces,a,b,separation)

    def _connection_limit(self,plan,a,b):
        if not plan.direct:
            return None
        lead_limit = self._unfused_segment_limit(plan,a,b)
        prefix = suffix = ()
        pa,pb = plan.a.point_mm,plan.b.point_mm
        if plan is self.plans[plan.id] and self._fan_link(plan):
            left,prefix = self._fan_end(plan,0)
            right,suffix = self._fan_end(plan,1)
            pa,pb = left.point,right.point
        if a.point==pa and b.point==pb and not plan.passages:
            known = [lead.available_mm.value for lead in plan.leads if lead is not None and lead.available_mm.value is not None]
            if known:
                lead_limit = (min(known)-plan.a.stock_mm-plan.b.stock_mm-self._lead_allowance(plan,plan.a,plan.b)
                              -sum(map(length,chain(prefix,suffix))))
                lower = self._straight_length_bound(plan,a,b)
                if lower>lead_limit:
                    self.record(_Hit(plan.id, f'factory lead routing length has lower bound {lower:.9g} mm '
                                     f'and only {lead_limit:.9g} mm available after stock', a.point, lead_limit-lower))
                    return None
        return lead_limit

    def connections(self,plan,a,b,*,graph=True,templates=True,work_end=None):
        seen = set()
        supplied = 0
        lead_limit = self._connection_limit(plan,a,b)
        if lead_limit is None:
            return
        pitch = self.config.grid_pitches_mm[0]
        lo = tuple(min(self.inner_lo[i], a.point[i]-pitch, b.point[i]-pitch) for i in range(3))
        hi = tuple(max(self.inner_hi[i], a.point[i]+pitch, b.point[i]+pitch) for i in range(3))
        passes = ()
        if templates:
            simple = direct(a,b,plan.bend,self.turn)
            if self.wide_search or lead_limit<inf:
                simple = chain(simple,transverse_return(a,b,plan.bend,self.turn))
                if lead_limit<inf:
                    simple = chain(simple,short_corners(a,b,plan.bend))
            passes = (simple,self._companions(plan,a,b),corridors(a,b,plan.bend,pitch),
                      bypasses(a,b,plan.bend,pitch),return_corridors(a,b,plan.bend,pitch),
                      layers(a,b,plan.bend,pitch,lo,hi))
            if self.wide_search:
                mid = max(a.point[2],b.point[2])
                tops = tuple(sorted({box.hi_mm[2]+plan.radius+1. for box,obj in self.obstacles.entries
                                     if obj.kind!='shell' and mid<box.hi_mm[2]<self.inner_hi[2]-plan.bend})[-4:])
                passes = (passes[0],interleave(*passes[1:],inclined_layers(a,b,plan.bend,pitch,lo,hi,tops)))
        cache = {}
        start_work = self.budget.order_work
        near = []
        near_checks = 0
        fixed_stock = lead_limit<inf and not plan.passages
        graph_stop = self.graph_end if work_end is None else min(self.graph_end,work_end)
        template_limit = max(24,(graph_stop-start_work)//3) if graph else max(64,min(900,self.graph_share//2))
        template_stop = start_work+template_limit
        def hit(p):
            if p not in cache:
                cache[p] = self._blocked(plan,p)
                if cache[p]:
                    self.record(cache[p])
            return cache[p]
        def clear(p):
            return hit(p) is None
        for candidates in passes:
            if self.wide_search and self.budget.order_work>=template_stop:
                break
            for corners in candidates:
                if self.wide_search and self.budget.order_work>=template_stop:
                    break
                pieces = fillet(corners, a, b, plan.bend, self.turn)
                if not pieces or pieces in seen:
                    continue
                if work_end is not None and self.budget.order_work >= work_end or not self.budget.spend():
                    return
                seen.add(pieces)
                n = sum(map(length,pieces))
                if n > lead_limit:
                    portion = 'in-box unfused segment' if plan.spec.role.value == 'battery_positive' else 'factory lead'
                    self.record(_Hit(plan.id,f'{portion} candidate needs {n:.9g} mm of {lead_limit:.9g} mm available',
                                     a.point,lead_limit-n))
                    continue
                clash = next((h for p in pieces if (h:=hit(p))),None)
                if not clash:
                    if h := self._self(plan,pieces):
                        self.record(h)
                        continue
                    yield pieces
                    supplied += 1
                    if supplied>=self.candidate_limit:
                        return
                elif fixed_stock and clash.upper is not None and clash.upper>-.8 and near_checks<120:
                    near_checks += 1
                    contacts = tuple(h for p in pieces if (h:=hit(p)))
                    if all(h.upper is not None and h.upper>-.8 for h in contacts):
                        near.append((max(-h.upper for h in contacts),n,len(contacts),len(near),pieces))
        if near:
            local_stop = min(graph_stop,self.budget.order_work+280)
            ordered = tuple(row[-1] for row in sorted(near)[:6])
            for paths in interleave(*(self._stock_nudges(p,a,b,plan,lead_limit,clear,seen,local_stop) for p in ordered)):
                yield paths
                supplied += 1
                if supplied>=self.candidate_limit:
                    return
        if not graph:
            return
        if fixed_stock and graph_stop-self.budget.order_work>=64:
            for pieces in islice(stock_slews(a,b,plan.bend,self.turn,lead_limit),320):
                if self.budget.order_work>=graph_stop or not self.budget.spend():
                    return
                if pieces in seen:
                    continue
                seen.add(pieces)
                if all(clear(p) for p in pieces) and self._self(plan,pieces) is None:
                    yield pieces
                    supplied += 1
                    if supplied>=self.candidate_limit:
                        return
        tree_first = plan.bend>=_STIFF_BEND_MM and self.wide_search
        def tree(stop):
            for pieces in self._tree_paths(plan,((a,()),),((b,()),),lo,hi,stop,clear,length_limit=lead_limit):
                if (pieces not in seen and sum(map(length,pieces)) <= lead_limit
                    and self._self(plan,pieces) is None):
                    seen.add(pieces)
                    yield pieces
        if tree_first:
            current = self.budget.order_work
            for pieces in tree(current+2*max(0,graph_stop-current)//3):
                yield pieces
                supplied += 1
                if supplied>=self.candidate_limit:
                    return
        pad = plan.radius+.5
        extra = tuple(tuple(sorted({value for box, _ in self.obstacles.entries
                                    for value in (box.lo_mm[i]-pad, box.hi_mm[i]+pad)},
                                   key=lambda x: (min(abs(x-a.point[i]), abs(x-b.point[i])), x))[:12]) for i in range(3))
        # Do not spend the entire allowance on the first cardinal expansion:
        # the other end and off-axis first bends can each have the only opening.
        cardinal = tuple((step,False) for step in self.config.grid_pitches_mm)
        grids = ((pitch,True),*cardinal) if self.wide_search else (*cardinal,(pitch,True))
        tree_at = graph_stop
        if self.wide_search and not tree_first:
            tree_at = self.budget.order_work+(graph_stop-self.budget.order_work)//2
        phases = tuple((step,diagonal,start,end,reverse) for step,diagonal in grids
                       for start,end,reverse in ((a,b,False),(b,a,True)))
        for i,(step,diagonal,start,end,reverse) in enumerate(phases):
            current = self.budget.order_work
            ceiling = min(self.graph_end,tree_at) if self.wide_search else graph_stop
            if current >= ceiling:
                break
            share = max(1,(ceiling-current)//max(2,len(phases)-i-2))
            stop = current+share if self.wide_search and i<len(phases)-1 else ceiling
            def spend():
                return self.budget.order_work < min(stop,self.graph_end) and self.budget.spend()
            for pieces in visibility(start,end,plan.bend,self.turn,lo,hi,step,extra,spend,clear,
                                     diagonal=diagonal,length_limit=lead_limit,price=self.search_price):
                if reverse:
                    pieces = tuple(_reversed(p) for p in reversed(pieces))
                if (pieces not in seen and sum(map(length,pieces)) <= lead_limit
                        and self._self(plan, pieces) is None):
                    yield pieces
                    supplied += 1
                    if supplied >= self.candidate_limit:
                        return
            if self.budget.exhausted or (not self.wide_search and not reverse and self.budget.order_work-current<64
                                         and any(k in self.routes for k in self.hits)):
                return
        if self.wide_search and not tree_first:
            for pieces in tree(graph_stop):
                yield pieces
                supplied += 1
                if supplied>=self.candidate_limit:
                    return

    def _stock_nudges(self,route,a,b,plan,limit,clear,seen,stop):
        for delta in (.05,.25,.8,1.6,3.2):
            for corners in islice(offset_corridors(route,a,b,delta),15):
                pieces = fillet(corners,a,b,plan.bend,self.turn)
                if not pieces or pieces in seen:
                    continue
                if self.budget.order_work>=stop or not self.budget.spend():
                    return
                seen.add(pieces)
                if sum(map(length,pieces))<=limit and all(clear(p) for p in pieces) and self._self(plan,pieces) is None:
                    yield pieces

    def _field_connections(self,plan,a,b,*,graph=True,templates=True,work_end=None,pitch=6.):
        limit = self._connection_limit(plan,a,b)
        if limit is None:
            return
        if templates and (not graph or self.search_price is None):
            for corners in islice(direct(a,b,plan.bend,self.turn),8):
                pieces = fillet(corners,a,b,plan.bend,self.turn)
                if not pieces or sum(map(length,pieces))>limit:
                    continue
                if not self.budget.spend():
                    return
                if all(self._clear_search(plan,p) for p in pieces) and self._self(plan,pieces) is None:
                    yield pieces
                    break
        if graph:
            stop = self.graph_end if work_end is None else min(self.graph_end,work_end)
            if pieces := self._field_connection(plan,a,b,stop,limit,pitch=pitch):
                yield pieces

    def _field_connection(self,plan,a,b,stop,lead_limit=inf,*,extra_ends=(),pitch=6.):
        available = stop-self.budget.order_work
        if available<=0:
            return ()
        def spend():
            return self.budget.order_work<stop and self.budget.spend()
        def accepts(path):
            if not all(self._clear_search(plan,p) for p in path):
                return False
            if hit := self._self(plan,path):
                self.record(hit)
                return False
            return True
        result = find_field(self.field_workspace,plan,a,b,spend=spend,clear=lambda p:self._clear_search(plan,p),
                            limit_mm=lead_limit,sweep_limit=min(96,available),price=self.search_price,
                            extra_ends=extra_ends,pitch=pitch,accept=accepts)
        if (result.stock_exhausted and not plan.passages and
            a==_port(plan.a,self.surplus) and b==_port(plan.b,self.surplus)):
            self.stock_field_blocked = True
        if result.pieces:
            return result.pieces
        if self.best is None and result.settled:
            step = _lattice_pitch(plan.bend,pitch)
            self.record(_Hit(plan.b.ref.instance_id,
                             f'no usable {step:.7g} mm lattice path; one tested grid had '
                             f'{result.starts} launch and {result.ends} landing states',
                             b.point,others=(plan.a.ref.instance_id,)))
        return ()

    def _tree_paths(self,plan,a,b,lo,hi,stop,clear,*,length_limit=inf):
        end = min(stop,self.graph_end,self.budget.limit)
        if self.budget.probe_stop is not None:
            end = min(end,self.budget.probe_stop)
        steps = min(14000,end-self.budget.order_work)
        if steps<1:
            return
        def spend():
            return self.budget.order_work<min(stop,self.graph_end) and self.budget.spend()
        yield from tangent_tree(a,b,plan.bend,self.turn,lo,hi,self.rng,steps,spend,clear,
                                length_limit=length_limit,price=self.search_price)

    def _regular_paths(self,plan,connect):
        a,prefix = self._fan_end(plan,0)
        b,suffix = self._fan_end(plan,1)
        tail = tuple(_reversed(p) for p in reversed(suffix))
        if not plan.passages:
            for path in connect(plan,a,b):
                yield (join((*prefix,*path,*tail)) if prefix or tail else path),()
            return
        stages = []
        for w in plan.passages:
            stages.append((a,Port(w.centre,scale(w.axis,-1.),w.before)))
            a = Port(w.centre,w.axis,w.after)
        stages.append((a,b))
        order = tuple(range(len(stages)))
        if plan.spec.role.value == 'battery_positive' and plan.b.ref.instance_id == self.rules.protection.main_holder_instance_id:
            # The short in-box unfused segment is harder than its outside
            # tail. No outside candidate can rescue an empty inside search.
            order = order[::-1]
        candidates = tuple(connect(plan,*ports) for ports in stages)
        cached = [[] for _ in stages]
        chosen = [() for _ in stages]
        impossible = False

        def choices(i):
            yield from cached[i]
            for path in candidates[i]:
                cached[i].append(path)
                yield path

        def extend(n):
            nonlocal impossible
            if n == len(stages):
                yield join((*prefix,*(p for path in chosen for p in path),*tail)),()
                return
            i = order[n]
            any_path = False
            for path in choices(i):
                any_path = True
                chosen[i] = path
                yield from extend(n+1)
                if impossible:
                    return
            if not any_path:
                impossible = True

        yield from extend(0)

    def _preferred_paths(self,plan,connect):
        left = self.prefixes.get((plan.id,0),())
        right = self.prefixes.get((plan.id,1),())
        if not left and not right:
            return
        options = ((left,right),(left,()),((),right)) if left and right else ((left,right),)
        limit = self.budget.order_work+min(256,self.graph_share//4)
        for i,(first,last) in enumerate(options):
            left_work = limit-self.budget.order_work
            if left_work <= 0:
                return
            ports = tuple(Port(point(lead[-1],1.),tangent(lead[-1],1.),.002) if lead else _port(t,self.surplus)
                          for lead,t in ((first,plan.a),(last,plan.b)))
            stop = self.budget.order_work+max(1,left_work//(len(options)-i))
            suffix = tuple(_reversed(p) for p in reversed(last))
            for middle in connect(plan,*ports,work_end=stop):
                yield (*first,*middle,*suffix),()

    def _battery_return_paths(self,plan):
        if plan.spec.role.value!='return' or len(plan.passages)!=1:
            return
        passage, = plan.passages
        if not passage.shell or self.scene.inputs.schedule.instances[passage.owner].role!='gland_bat':
            return
        side = next((i for i in (0,1) if (plan.id,i) in self.prefixes),None)
        if side is None:
            return
        prefix = self.prefixes[plan.id,side]
        b,landing = self._fan_end(plan,1-side)
        suffix = tuple(_reversed(p) for p in reversed(landing))
        work = self.budget.order_work
        stop = min(work+2*self.graph_share,self.budget.limit)
        if stop<=work:
            return
        self.graph_end = max(self.graph_end,stop)
        alternatives = []
        for candidate in slant_prefixes(prefix,b.point,self.turn):
            if self._blocked(plan,candidate[-1]):
                continue
            arc = candidate[-1]
            a = Port(point(arc,1.),tangent(arc,1.),.002)
            if not self._bend_trap(plan,Straight(shifted(a.point,a.axis,-1.),a.point),b.point):
                alternatives.append((candidate,a))
        if not alternatives:
            return
        # A return can have to rise away from its destination to cross the
        # pinned positive. Spend on distinct exit headings before deepening.
        upward = sorted(alternatives,key=lambda item:(-item[1].axis[2],-item[1].point[2]))
        first = tuple(dict.fromkeys(interleave(alternatives,upward)))
        deep = tuple(dict.fromkeys(interleave(alternatives[:8],upward[:8])))
        middle = min(stop,work+max(len(first),self.graph_share//2))
        for options,ceiling,graph in ((first,middle,False),(deep,stop,True)):
            for i,(candidate,a) in enumerate(options):
                current = self.budget.order_work
                if current>=ceiling or self.budget.exhausted:
                    break
                portion = max(1,(ceiling-current)//(len(options)-i))
                for tail in self.connections(plan,a,b,graph=graph,work_end=current+portion):
                    path = join((*candidate,*tail,*suffix)) if suffix else (*candidate,*tail)
                    yield (tuple(_reversed(p) for p in reversed(path)) if side else path),()
        if not self.budget.exhausted:
            p = passage.line().b_mm if side==0 else passage.line().a_mm
            lo = tuple(max(v+plan.radius,min(x,y)-2*plan.bend) if i!=2 else v+plan.radius
                       for i,(v,x,y) in enumerate(zip(self.inner_lo,p,b.point)))
            hi = tuple(min(v-plan.radius,max(x,y)+4*plan.bend) if i!=2 else v-plan.radius
                       for i,(v,x,y) in enumerate(zip(self.inner_hi,p,b.point)))
            room = max(2*self.graph_share,self.config.max_expansions//12)
            stop = min(self.budget.order_work+room,self.budget.limit)
            self.graph_end = max(self.graph_end,stop)
            starts = tuple((a,candidate) for candidate,a in first)
            cache = {}
            def clear(piece):
                if piece not in cache:
                    cache[piece] = self._clear_search(plan,piece)
                return cache[piece]
            for path in self._tree_paths(plan,starts,((b,()),),lo,hi,stop,clear):
                full = join((*path,*suffix)) if suffix else path
                yield (tuple(_reversed(p) for p in reversed(full)) if side else full),()

    def _paths(self,plan,*,field_only=False,pitch=6.):
        def field_connect(*args,**kwargs):
            return self._field_connections(*args,**kwargs,pitch=pitch)
        connect = field_connect if field_only else self.connections
        if not plan.loops:
            if not self._fan_link(plan):
                yield from self._preferred_paths(plan,connect)
            if not field_only:
                yield from self._battery_return_paths(plan)
            yield from self._regular_paths(plan,connect)
            return
        loop = plan.loops[0]
        w, reserve = self._loop_space(plan, loop)
        entry, first, bridge, second, _ = self.loop_shapes[plan.id]
        ext_a = Port(w.centre, w.axis, w.after)
        ext_b = _port(plan.b, self.surplus)
        if pinned := self.fanouts.get(plan.id):
            tails = (pinned,)
        else:
            plain = tuple(islice(connect(plan,ext_a,ext_b,graph=False),4))
            if field_only and self.search_price is not None:
                priced = tuple(islice(connect(plan,ext_a,ext_b),1))
                tails = tuple(dict.fromkeys((*priced,*plain)))
            else:
                tails = plain or tuple(islice(connect(plan,ext_a,ext_b),1))
        if not tails:
            return
        g = self._withdrawal(plan, w)
        front = reserve.solid.lo_mm[2]
        loop_part = (first, bridge, second, Straight(point(second, 1.), w.centre))
        pockets = []
        for step in range(6):
            back = step*(plan.radius+self.gap)
            if front-back-plan.bend < plan.radius:
                break
            p = shifted(entry.a_mm,g,back)
            if not step or self._clear_search(plan,Straight(p,entry.a_mm)):
                pockets.append(p)
        inner,prefix = self._fan_end(plan,0)

        def complete(nose,p):
            for tail in tails:
                result = join((*prefix,*nose,Straight(p,entry.b_mm),*loop_part,*tail))
                i = result.index(first)
                group = (i,i+1,i+2)
                s0,s1,_ = _loop_interval(result,group,reserve)
                yield result,(LoopWitness(RouteInterval(loop.id,0,s0,s1),
                                          loop.min_recoverable_mm.value,g,group,i+3),)

        phases = (True,) if field_only and self.search_price is not None else (False,True)
        for graph in phases:
            if graph and field_only:
                if pockets:
                    ports = tuple(Port(p,g,0.) for p in pockets)
                    if nose := self._field_connection(plan,inner,ports[0],self.graph_end,extra_ends=ports[1:],pitch=pitch):
                        yield from complete(nose,point(nose[-1],1.))
                continue
            for i,p in enumerate(pockets):
                entry_port = Port(p,g,0.)
                if graph:
                    # Start the lattice at each clear loop end without
                    # re-spending its slice of work on the simple proposals.
                    stop = self.budget.order_work+max(0,self.graph_end-self.budget.order_work)//(len(pockets)-i)
                    paths = (tuple(_reversed(q) for q in reversed(ps))
                             for ps in self.connections(plan,entry_port,inner,templates=False,work_end=stop))
                else:
                    paths = connect(plan,inner,entry_port,graph=False)
                for nose in paths:
                    yield from complete(nose,p)
