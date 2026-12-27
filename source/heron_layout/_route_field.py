"""Six-heading lattice relaxation over conservative tube-clearance masks."""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass,replace
from itertools import product
from math import acos, ceil, floor, hypot, inf, isfinite, pi, sqrt, tan
from typing import NamedTuple
from weakref import proxy

import numpy as np

from .geometry import bounds, length, point
from .model import Arc, Box, Convex, Cylinder, Straight, Vec3
from ._route_clearance import AXES, ZERO, add, cross, dot, scale, shifted, sub
from ._route_plan import _reversed
from ._route_search import EPS, Port, SHORT, _arc, direct, fillet, join


_DIRECTIONS = (*AXES,*(scale(d,-1.) for d in AXES))
_SAMPLE = 3.
_FINE_SUBSTEPS = 3
_FIELD_CACHE_BYTES = 384*1024*1024
_RADIUS_PAD = 1.e-6


def _round(x):
    return floor(x+.5)


def _slice(lo,hi):
    return tuple(slice(a,b) for a,b in zip(lo,hi))


@dataclass(frozen=True,slots=True)
class _FineGrid:
    pitch: float
    phase: Vec3

    def cover(self,lo,hi,pad):
        return (tuple(floor((x-o-pad)/self.pitch) for x,o in zip(lo,self.phase)),
                tuple(ceil((x-o+pad)/self.pitch)+1 for x,o in zip(hi,self.phase)))

    def coordinates(self,lo,hi):
        return tuple(x*self.pitch+o for x,o in zip(np.ogrid[_slice(lo,hi)],self.phase))


_DEFAULT_FINE = _FineGrid(2.,ZERO)


def _lattice_pitch(bend,preferred):
    smallest,largest = max(1,ceil(bend/6.)),floor(bend/4.)
    if smallest>largest:
        return min(6.,max(4.,preferred))
    k = min(range(smallest,largest+1),key=lambda n:(abs(bend/n-preferred),n))
    return (bend+_RADIUS_PAD)/k


def _origins(a,b,pitch):
    # Congruent endpoint anchors describe exactly the same grid.
    delta = tuple(x/pitch for x in sub(b,a))
    return (a,) if all(abs(x-_round(x))*pitch<=EPS for x in delta) else (a,b)


def _arc_path(axis,side,radius,pitch):
    # Two splice halves share a pitch even when their bend radii differ.
    # Align the transition by spending any remainder on tangents, not by
    # inflating the circular bend.
    cells = radius/pitch
    extra = 0. if abs(cells-_round(cells))*pitch<=EPS else ceil(cells)*pitch-radius
    start = scale(axis,extra)
    centre = shifted(start,side,radius)
    end = add(start,scale(add(axis,side),radius))
    path = Arc(centre,scale(side,-1.),axis,radius,pi/2),Straight(end,shifted(end,side,pitch+extra))
    return (Straight(ZERO,start),*path) if extra else path


def _placed(pieces,at):
    return tuple(Straight(add(p.a_mm,at),add(p.b_mm,at)) if isinstance(p,Straight)
                 else Arc(add(p.centre_mm,at),p.radial0,p.tangent0,p.radius_mm,p.sweep_rad) for p in pieces)


def _rotated(pieces,u,v):
    w = cross(u,v)
    def rotate(p):
        return add(add(scale(u,p[0]),scale(v,p[1])),scale(w,p[2]))
    return tuple(Straight(rotate(p.a_mm),rotate(p.b_mm)) if isinstance(p,Straight)
                 else Arc(rotate(p.centre_mm),rotate(p.radial0),rotate(p.tangent0),p.radius_mm,p.sweep_rad) for p in pieces)


def _jog(radius,pitch,turn):
    for n in range(2,8):
        a = Port(ZERO,AXES[0],0.)
        b = Port((n*pitch,pitch,0.),scale(AXES[0],-1.),0.)
        for corners in direct(a,b,radius,turn):
            if path := fillet(corners,a,b,radius,turn):
                return path
    return ()


def _motions(radius,pitch,turn):
    jog = _jog(radius,pitch,turn)
    for i,axis in enumerate(_DIRECTIONS):
        yield i,i,(Straight(ZERO,scale(axis,pitch)),)
        for j,side in enumerate(_DIRECTIONS):
            if dot(axis,side)!=0.:
                continue
            if turn>=pi/2:
                yield i,j,_arc_path(axis,side,radius,pitch)
            if jog:
                yield i,i,_rotated(jog,axis,side)


class _Transition(NamedTuple):
    source: int
    sink: int
    delta: tuple
    a: tuple
    b: tuple
    clear: np.ndarray
    weight: float
    pieces: tuple
    samples: tuple


@dataclass(frozen=True,slots=True)
class FieldResult:
    pieces: tuple
    starts: int
    ends: int
    sweeps: int
    settled: bool
    limit_mm: float
    best_mm: float
    stock_exhausted: bool = False


class _Labels(NamedTuple):
    values: np.ndarray
    start_costs: dict
    weights: dict
    sweeps: int
    settled: bool
    travel_mm: np.ndarray | None


def priced_launches(bank,price,length_weight=1.,limit_mm=inf):
    chosen = {}
    for key,rows in bank.items():
        if price is None:
            row = rows[0] if rows[0][0]<=limit_mm else None
        else:
            row = min((row for row in rows if row[0]<=limit_mm),
                      key=lambda row:length_weight*row[0]+sum(map(price,row[1])),default=None)
        if row is not None:
            chosen[key] = row
    return chosen


class FieldWorkspace:
    """Raster caches are local to one fixed scene and reusable across wire radii."""
    def __init__(self,router):
        self.router = proxy(router)
        self.obstacles = router.obstacles
        self.masks = None
        self.prepared = OrderedDict()
        self.prepared_bytes = 0

    def network(self,plan,starts,ends,pitch,origin,clear,window=None):
        r = self.router
        key = r.obstacles,r.fixed,r.wires,plan.id,plan.radius,plan.bend,starts,ends,pitch,origin,window
        if (cached:=self.prepared.get(key)) is not None:
            self.prepared.move_to_end(key)
            return cached[0]
        field = _Field(r,plan,(*starts,*ends),pitch,origin,window)
        def collect(ports,reverse):
            bank = {}
            for port in ports:
                for (h,*index),rows in field.launches(port,plan,clear,r.turn,alternatives=True).items():
                    k = ((h+3)%6 if reverse else h),*index
                    bank.setdefault(k,[]).extend(rows)
            return {k:tuple(sorted(dict.fromkeys(rows),key=lambda row:row[0])[:4]) for k,rows in bank.items()}
        launch,land = collect(starts,False),collect(ends,True)
        if launch and land:
            field.prepare(self,plan)
        return self._keep(key,(field,launch,land))

    def splice_half(self,plan,a,b,pitch,clear,*,origin,forward,repair=False):
        r = self.router
        key = r.obstacles,r.fixed,r.wires,plan.id,plan.radius,plan.bend,a,b,pitch,origin,forward,repair
        if (cached:=self.prepared.get(key)) is not None:
            self.prepared.move_to_end(key)
            return cached[0]
        field = _Field(r,plan,(a,b),pitch,origin)
        seeds = field.launches(a if forward else b,plan,clear,r.turn,alternatives=True)
        if not forward:
            seeds = {((h+3)%6,*index):rows for (h,*index),rows in seeds.items()}
        if seeds:
            field.prepare(self,plan,repair=repair)
        return self._keep(key,(field,seeds))

    def _keep(self,key,result):
        field = result[0]
        size = sum(t.clear.nbytes for t in field.transitions)
        if size<=_FIELD_CACHE_BYTES:
            while self.prepared and (len(self.prepared)>=128 or self.prepared_bytes+size>_FIELD_CACHE_BYTES):
                _,(_,old) = self.prepared.popitem(last=False)
                self.prepared_bytes -= old
            self.prepared[key] = result,size
            self.prepared_bytes += size
        return result

    def _volume_masks(self):
        if self.obstacles is not self.router.obstacles:
            self.masks = None
            self.obstacles = self.router.obstacles
        if self.masks is None:
            self.masks = tuple(_MaskVolume(v,box) for box,v in self.obstacles.entries)
        return self.masks

    def clearance(self,plan,lo,hi,grid):
        r = self.router
        # Nearest-cell snap and the unsampled half-interval both contribute.
        cutoff = plan.radius+grid.pitch*sqrt(3.)/2+_SAMPLE/2+1.01e-5
        free = np.full(tuple(b-a for a,b in zip(lo,hi)),cutoff,dtype=np.float32)

        def window(box,pad):
            a,b = grid.cover(box.lo_mm,box.hi_mm,pad)
            a = tuple(max(x,y) for x,y in zip(lo,a))
            b = tuple(min(x,y) for x,y in zip(hi,b))
            if all(y>x for x,y in zip(a,b)):
                tile = free[_slice(tuple(y-x for x,y in zip(lo,a)),tuple(y-x for x,y in zip(lo,b)))]
                return a,b,tile
            return None

        for layer in self._volume_masks():
            v = layer.volume
            if v.key in r.permissions[plan.id] or r._own_relief(plan,v) or r._own_fanout(plan,v):
                continue
            if patch := window(layer.box,cutoff):
                a,b,tile = patch
                np.minimum(tile,layer.distance(a,b,grid),out=tile)
        for index in (r.fixed,r.wires):
            for box,w in index.entries:
                if w.conductor != plan.id and (patch := window(box,cutoff+w.radius+r.gap)):
                    a,b,tile = patch
                    np.minimum(tile,_tube_distance(w.piece,a,b,grid)-w.radius-r.gap,out=tile)
        return free


def _tube_distance(piece,lo,hi,grid):
    spans = max(1,ceil(length(piece)/8.)) if isinstance(piece,Arc) else 1
    points = tuple(point(piece,k/spans) for k in range(spans+1))
    slack = piece.radius_mm*(piece.sweep_rad/spans)**2/8 if isinstance(piece,Arc) else 0.
    coords = grid.coordinates(lo,hi)
    nearest = np.full(tuple(b-a for a,b in zip(lo,hi)),np.inf)
    for a,b in zip(points,points[1:]):
        u = sub(b,a)
        d = tuple(x-y for x,y in zip(coords,a))
        den = dot(u,u)
        t = np.clip(sum(x*y for x,y in zip(d,u) if y)/den,0.,1.) if den else 0.
        np.minimum(nearest,sum((x-t*y)**2 for x,y in zip(d,u)),out=nearest)
    np.sqrt(nearest,out=nearest)
    return nearest-slack


class _MaskVolume:
    __slots__ = ('volume','box','tiles','planes')
    def __init__(self,volume,box):
        self.volume,self.box = volume,box
        self.tiles = {}
        self.planes = self._planes(volume) if isinstance(volume.solid,Convex) else ()

    @staticmethod
    def _planes(volume):
        points = volume.solid.vertices_mm
        centre = tuple(sum(axis)/len(points) for axis in zip(*points))
        result = []
        for face in volume.solid.faces:
            anchor = points[face[0]]
            for j,k in zip(face[1:],face[2:]):
                raw = cross(sub(points[j],anchor),sub(points[k],anchor))
                size = hypot(*raw)
                if size>EPS:
                    outward = scale(raw,(1. if dot(raw,sub(anchor,centre))>0. else -1.)/size)
                    offset = max(dot(p,outward) for p in points)+sum(abs(v)*x for v,x in zip(outward,volume.inflate_mm))
                    result.append((outward,offset))
                    break
        return tuple(result)

    def distance(self,lo,hi,grid):
        key = grid,lo,hi
        if key in self.tiles:
            return self.tiles[key]
        v = self.volume
        world = tuple(p-x for p,x in zip(grid.coordinates(lo,hi),v.frame.origin_mm))
        xyz = tuple(sum(world[i]*d[i] for i in range(3) if d[i]) for d in v.frame.basis)
        shape = tuple(b-a for a,b in zip(lo,hi))
        if isinstance(v.solid,Box):
            distance = sum(np.maximum(0.,np.maximum(a-x-e,x-b-e))**2
                           for x,a,b,e in zip(xyz,v.solid.lo_mm,v.solid.hi_mm,v.inflate_mm))
            lower = np.broadcast_to(np.sqrt(distance),shape)
        elif isinstance(v.solid,Cylinder):
            t = tuple(x-a for x,a in zip(xyz,v.solid.a_mm))
            direction = sub(v.solid.b_mm,v.solid.a_mm)
            run = hypot(*direction)
            axis = scale(direction,1/run)
            axial = sum(x*c for x,c in zip(t,axis) if c)
            radial = np.sqrt(sum((x-axial*c)**2 for x,c in zip(t,axis)))
            inflate = hypot(*v.inflate_mm)
            lower = np.hypot(np.maximum(0.,radial-v.solid.radius_mm-inflate),
                             np.maximum(0.,np.maximum(-inflate-axial,axial-run-inflate)))
        else:
            lower = np.zeros(shape)
            for axis,offset in self.planes:
                separation = sum(x*d for x,d in zip(xyz,axis) if d)-offset
                np.maximum(lower,separation,out=lower)
        if len(self.tiles)>=4:
            self.tiles.clear()
        self.tiles[key] = lower
        return lower


class _Field:
    def __init__(self,router,plan,ports,pitch,origin,window=None):
        self.pitch = pitch
        self.radius = plan.bend+_RADIUS_PAD
        self.origin = origin
        self.grid = _FineGrid(pitch/_FINE_SUBSTEPS,origin)
        self.transitions = ()
        self.shortest_mm = None
        self.rejected = 0
        coords = tuple(zip(*(p.point for p in ports)))
        lo,hi = (router.inner_lo,router.inner_hi) if window is None else (window.lo_mm,window.hi_mm)
        self.lo = tuple(floor((min(x,*values)-o-pitch)/pitch) for x,o,values in zip(lo,origin,coords))
        self.hi = tuple(ceil((max(x,*values)-o+pitch)/pitch)+1 for x,o,values in zip(hi,origin,coords))
        self.shape = tuple(z-x for x,z in zip(self.lo,self.hi))
        self.base = self.where((0,0,0))

    def prepare(self,workspace,plan,*,repair=False):
        r,pitch = workspace.router,self.pitch
        # A separate proposal graph may cross the snap-margin band. Its
        # decoded edges are checked in trace(), not admitted by this mask.
        band = 2.5 if repair else 0.
        grid = self.grid
        stride = _FINE_SUBSTEPS
        inset = max(self.radius+pitch,7*pitch)+grid.pitch
        end = tuple(x+pitch*(n-1) for x,n in zip(self.base,self.shape))
        fine_lo,fine_hi = self.fine_limits = grid.cover(self.base,end,inset)
        fine = workspace.clearance(plan,fine_lo,fine_hi,grid)
        transitions = []
        for h,j,pieces in _motions(self.radius,pitch,r.turn):
            delta = tuple(_round(x/pitch) for x in point(pieces[-1],1.))
            left = tuple(max(0,-x) for x in delta)
            right = tuple(n-max(0,x) for n,x in zip(self.shape,delta))
            count = tuple(y-x for x,y in zip(left,right))
            if min(count)<1:
                continue
            first = self.where(left)
            clear = np.ones(count,dtype=bool)
            probes,samples = {},[]
            for piece in pieces:
                size = length(piece)
                segments = max(1,ceil(size/_SAMPLE))
                for k in range(segments+1):
                    offset = sub(add(first,point(piece,k/segments)),grid.phase)
                    required = plan.radius+size/segments/2+1.e-6
                    pos = tuple(_round(x/grid.pitch)-l for x,l in zip(offset,fine_lo))
                    snap = hypot(*(x-(y+l)*grid.pitch for x,y,l in zip(offset,pos,fine_lo)))
                    probes[pos] = max(probes.get(pos,0.),plan.radius*.75,required+snap-band)
            for pos,required in probes.items():
                key = tuple(slice(x,x+n*stride,stride) for x,n in zip(pos,count))
                clear &= fine[key]>=required
                samples.append(key)
            if not clear.any():
                continue
            start = (h,*_slice(left,right))
            stop = (j,*_slice(tuple(x+d for x,d in zip(left,delta)),tuple(y+d for y,d in zip(right,delta))))
            cost = sum(map(length,pieces))
            transitions.append(_Transition(h,j,delta,start,stop,clear,cost,pieces,tuple(samples)))
        self.transitions = tuple(transitions)
        self.outgoing = tuple(tuple(t for t in transitions if t.source==h) for h in range(6))
        self.incoming = tuple(tuple(t for t in transitions if t.sink==h) for h in range(6))

    def where(self,index):
        return tuple(x+(y+k)*self.pitch for x,y,k in zip(self.origin,self.lo,index))

    def key(self,at):
        return tuple(_round((x-y)/self.pitch)-k for x,y,k in zip(at,self.origin,self.lo))

    def launches(self,port,plan,clear,turn,*,alternatives=False):
        found,filtered,targets = {},{},{}
        def admits(path):
            for p in path:
                if p not in filtered:
                    filtered[p] = clear(p)
                if not filtered[p]:
                    return False
            return True

        def lands(h,axis,nxt,prefix,depths):
            if not admits(prefix):
                return
            orth = tuple(i for i,c in enumerate(axis) if c==0.)
            prefix_cost = sum(map(length,prefix))
            reverse = scale(axis,-1.)
            for ahead in depths:
                at = shifted(nxt.point,axis,nxt.relief+ahead)
                cells = self.key(at)
                for diagonal in ((0,0),(1,0),(-1,0),(0,1),(0,-1)):
                    index = list(cells)
                    for i,change in zip(orth,diagonal):
                        index[i] += change
                    index = tuple(index)
                    if not all(0<=x<n for x,n in zip(index,self.shape)):
                        continue
                    key = h,*index
                    if (target:=targets.get(key)) is None:
                        target = targets[key] = Port(self.where(index),reverse,0.)
                    if dot(sub(target.point,nxt.point),axis)<nxt.relief:
                        continue
                    for corners in direct(nxt,target,plan.bend,turn):
                        tail = fillet(corners,nxt,target,plan.bend,turn)
                        if not tail:
                            continue
                        cost = prefix_cost+sum(map(length,tail))
                        if not alternatives:
                            if cost<found.get(key,(inf,()))[0] and admits(tail):
                                found[key] = cost,(*prefix,*tail)
                                break
                            continue
                        rows = found.get(key,())
                        if len(rows)==4 and cost>=rows[-1][0]:
                            continue
                        full = (*prefix,*tail)
                        if not any(full==p for _,p in rows) and admits(tail):
                            found[key] = tuple(sorted((*rows,(cost,full)),key=lambda row:row[0])[:4])
                            break

        def corner(port,out,extra):
            sweep = acos(max(-1.,min(1.,dot(port.axis,out))))
            if not EPS<sweep<=turn:
                return (),port
            start = shifted(port.point,port.axis,port.relief+extra)
            trim = plan.bend*tan(sweep/2)
            arc = _arc(shifted(start,port.axis,trim),port.axis,out,plan.bend,sweep,trim)
            return (Straight(port.point,start),arc),Port(point(arc,1.),out,SHORT)

        for h,axis in enumerate(_DIRECTIONS):
            angle = acos(max(-1.,min(1.,dot(port.axis,axis))))
            if angle>turn:
                continue
            if angle<=EPS:
                lands(h,axis,port,(),(SHORT,3.,8.,14.,22.,32.,42.,56.))
                continue
            for run in (SHORT,2.,6.,12.,22.,34.):
                prefix,nxt = corner(port,axis,run)
                lands(h,axis,nxt,prefix,(SHORT,4.,9.,16.,25.,36.))

        if len(found)<4:
            for h,axis in enumerate(_DIRECTIONS):
                # Split an almost orthogonal launch so its first bend can
                # climb or slide past the flank of the terminal pocket.
                span = cross(port.axis,axis)
                size = hypot(*span)
                if size<EPS or dot(port.axis,axis)<-.5:
                    continue
                normal = scale(span,1/size)
                shoulder = add(port.axis,axis)
                for roll,run,bridge in product((.6,-.6,1.25,-1.25,0.),(SHORT,4.,10.),(SHORT,5.)):
                    diag = add(shoulder,scale(normal,roll))
                    mid = scale(diag,1/hypot(*diag))
                    prefix,tip = corner(port,mid,run)
                    if not prefix or not admits(prefix):
                        continue
                    next_,tail = corner(tip,axis,bridge)
                    if next_:
                        lands(h,axis,tail,(*prefix,*next_),(SHORT,5.,12.,22.,34.))
                    if len(found)>=16:
                        break
        return found

    def relax(self,seeds,spend,sweep_limit,price=None,length_weight=1.,*,forward=False,length_limit=inf):
        values = np.full((6,*self.shape),np.inf,dtype=np.float32)
        old = np.empty_like(values)
        scratch = np.empty(self.shape,dtype=np.float32)
        track = np.full_like(values,np.inf) if price is not None and np.isfinite(length_limit) else None
        if track is not None:
            moved = np.empty_like(scratch)
            better = np.empty(self.shape,dtype=bool)
            legal = np.empty_like(better)
        fine_price = None if price is None else price.raster(*self.fine_limits,self.grid)
        def weights(t):
            if fine_price is None:
                return np.where(t.clear,np.float32(t.weight),np.float32(np.inf))
            total = np.zeros(t.clear.shape,dtype=np.float32)
            for tile in t.samples:
                total += fine_price[tile]
            total *= t.weight/(len(t.samples)*12.)
            total += t.weight*length_weight
            total[~t.clear] = np.inf
            return total
        work = tuple((t,tuple(slice(0,n) for n in t.clear.shape),weights(t)) for t in self.transitions)
        charged = {id(t):weight for t,_,weight in work}
        def on_end(row):
            cost,pieces = row
            return cost if price is None else length_weight*cost+sum(map(price,pieces))
        costs = {k:on_end(row) for k,row in seeds.items()}
        for key,cost in costs.items():
            values[key] = cost
            if track is not None:
                track[key] = seeds[key][0]
        settled = False
        sweep = 0
        for sweep in range(1,sweep_limit+1):
            if not spend():
                break
            np.copyto(old,values)
            for t,region,weight in work:
                source,sink = (t.b,t.a) if forward else (t.a,t.b)
                temp = scratch[region]
                np.add(values[sink],weight,out=temp)
                view = values[source]
                if track is None:
                    np.minimum(view,temp,out=view)
                else:
                    length_guess,win,within = moved[region],better[region],legal[region]
                    np.add(track[sink],t.weight,out=length_guess)
                    np.less(temp,view,out=win)
                    np.less_equal(length_guess,length_limit+1.e-4,out=within)
                    np.logical_and(win,within,out=win)
                    np.copyto(view,temp,where=win)
                    np.copyto(track[source],length_guess,where=win)
            if np.array_equal(values,old):
                settled = True
                break
        return _Labels(values,costs,charged,sweep,settled,track)

    def trace(self,labels,seeds,key,*,forward=False,check=None):
        values = labels.values
        parts = []
        while True:
            h,*index = key
            target = seeds.get(key)
            cost = labels.start_costs.get(key)
            previous = float(values[key])
            travel = labels.travel_mm
            limit = float(travel[key])+1.e-3 if travel is not None else inf
            if target and target[0]<=limit and cost<=previous+max(1.e-4,abs(cost)*1.e-7):
                if forward:
                    return join((*target[1],*(p for group in reversed(parts) for p in group)))
                return join((*(p for group in parts for p in group),*(_reversed(p) for p in reversed(target[1]))))
            step = None
            for t in (self.incoming[h] if forward else self.outgoing[h]):
                start = tuple(x-d for x,d in zip(index,t.delta)) if forward else index
                local = tuple(x-s.start for x,s in zip(start,t.a[1:]))
                if not all(0<=x<n for x,n in zip(local,t.clear.shape)) or not t.clear[local]:
                    continue
                k = (t.source,*start) if forward else (t.sink,*(a+d for a,d in zip(index,t.delta)))
                weight = labels.weights[id(t)]
                cost = float(weight[local])+float(values[k])
                if ((travel is None or float(travel[k])+t.weight<=limit) and
                    float(values[k])<previous and (step is None or cost<step[0])):
                    step = cost,k,t,start,local
            if step is None:
                return ()
            _,key,t,start,local = step
            path = _placed(t.pieces,self.where(start))
            if check is not None and not all(map(check,path)):
                t.clear[local] = False
                self.rejected += 1
                return ()
            parts.append(path)

    def solve(self,starts,ends,spend,limit_mm,sweep_limit,price=None,length_weight=1.):
        if not starts or not ends:
            return FieldResult((),len(starts),len(ends),0,True,limit_mm,inf)
        starts = priced_launches(starts,price,length_weight)
        ends = priced_launches(ends,price,length_weight)
        labels = self.relax(ends,spend,sweep_limit,price,length_weight)
        def cost(key):
            distance,launch = starts[key]
            return (distance if price is None else length_weight*distance+sum(map(price,launch)))+float(labels.values[key])
        source = min(starts,key=lambda key:(cost(key),key))
        best = cost(source)
        if price is None and labels.settled:
            self.shortest_mm = best
        result = ()
        if np.isfinite(best) and (price is not None or best<=limit_mm+1.e-4):
            if tail := self.trace(labels,ends,source):
                result = join((*starts[source][1],*tail))
                if sum(map(length,result))>limit_mm:
                    result = ()
        return FieldResult(result,len(starts),len(ends),labels.sweeps,labels.settled,limit_mm,best,
                           self.stock_exhausted(limit_mm))

    def stock_exhausted(self,limit_mm):
        # Guard against accumulated float32 label rounding. This is a lower
        # bound on this fixed lattice only, not on arbitrary spatial routes.
        shortest = self.shortest_mm
        return (shortest is not None and isfinite(limit_mm) and
                shortest>limit_mm+max(.01,limit_mm*1.e-5))


def _solve_origin(workspace,plan,starts,ends,pitch,origin,spend,clear,limit_mm,sweep_limit,price,window):
    field,launch,land = workspace.network(plan,starts,ends,pitch,origin,clear,window)
    if price is not None and launch and land and np.isfinite(limit_mm):
        if field.shortest_mm is None:
            shortest = field.solve(launch,land,spend,limit_mm,sweep_limit)
            if shortest.stock_exhausted:
                return shortest
        elif field.stock_exhausted(limit_mm):
            return FieldResult((),len(launch),len(land),0,True,limit_mm,field.shortest_mm,True)
    result = field.solve(launch,land,spend,limit_mm,sweep_limit,price)
    if not result.pieces and price is not None and result.settled and np.isfinite(result.best_mm):
        for weight in (3.,9.):
            result = field.solve(launch,land,spend,limit_mm,sweep_limit,price,length_weight=weight)
            if result.pieces or not result.settled:
                break
    return result


def find_field(workspace,plan,a,b,*,spend,clear,limit_mm=inf,pitch=6.,sweep_limit=128,price=None,
               extra_starts=(),extra_ends=(),origin=None,accept=None,window=None):
    """Find a path on one of the endpoint-anchored graphs, not a global obstruction."""
    starts,ends = (a,*extra_starts),(b,*extra_ends)
    pitch = _lattice_pitch(plan.bend,pitch)
    if window is not None:
        pitch *= .5
    origins = _origins(a.point,b.point,pitch) if origin is None else (origin,)

    def solve(anchor):
        result = _solve_origin(workspace,plan,starts,ends,pitch,anchor,spend,clear,limit_mm,sweep_limit,price,window)
        if result.pieces and accept is not None and not accept(result.pieces):
            return replace(result,pieces=())
        return result

    first = solve(origins[0])
    if len(origins)==1:
        return first
    if first.pieces:
        if price is None:
            return first
        surcharge = sum(map(price,first.pieces))
        if surcharge<=EPS:
            return first
    if first.stock_exhausted and all(hypot(*sub(x.point,y.point))>limit_mm for x in starts for y in ends):
        return first

    second = solve(origins[1])
    sweeps = first.sweeps+second.sweeps
    if first.pieces and second.pieces:
        other_cost = sum(map(length,second.pieces))+sum(map(price,second.pieces))
        result = first if sum(map(length,first.pieces))+surcharge<=other_cost else second
    elif first.pieces or second.pieces:
        result = first if first.pieces else second
    else:
        result = min((first,second),key=lambda row:(row.best_mm,-min(row.starts,row.ends)))
        return replace(result,sweeps=sweeps,settled=first.settled and second.settled,
                       stock_exhausted=first.stock_exhausted and second.stock_exhausted)
    return replace(result,sweeps=sweeps)
