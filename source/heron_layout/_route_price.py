"""Sparse fine-grid occupancy shared by all priced paths within one placement."""
from __future__ import annotations

from bisect import bisect_left
from collections import OrderedDict
from itertools import product
from math import ceil, floor

import numpy as np

from .geometry import bounds
from ._route_field import _DEFAULT_FINE, _slice, _tube_distance


_TILE = 16
_SHAPE = (_TILE,)*3
_STAMP_BYTES = 64*1024*1024


def _extent(lo,hi):
    return product(*(range(a//_TILE,(b-1)//_TILE+1) for a,b in zip(lo,hi)))


def _overlap(tile,lo,hi):
    corner = tuple(x*_TILE for x in tile)
    a = tuple(max(x,y) for x,y in zip(lo,corner))
    b = tuple(min(x,y+_TILE) for x,y in zip(hi,corner))
    if any(x>=y for x,y in zip(a,b)):
        return None
    def relative(origin):
        return _slice(tuple(x-z for x,z in zip(a,origin)),tuple(y-z for y,z in zip(b,origin)))
    return relative(lo),relative(corner)


def _around(route,radius,gap,grid):
    tiles = {}
    for wire in route.entries:
        box = bounds(wire.piece)
        cover = radius+wire.radius+gap
        lo,hi = grid.cover(box.lo_mm,box.hi_mm,cover)
        mask = _tube_distance(wire.piece,lo,hi,grid)<=cover
        for tile in _extent(lo,hi):
            source,target = _overlap(tile,lo,hi)
            source_mask = mask[source]
            if not source_mask.any():
                continue
            if tile not in tiles:
                tiles[tile] = np.zeros(_SHAPE,dtype=bool)
            tiles[tile][target] |= source_mask
    return tuple((k,np.flatnonzero(v).astype(np.uint16)) for k,v in sorted(tiles.items()))


class PriceField:
    """Occupancy counts each wire once per cell. Replacements update only their tiles."""
    def __init__(self,gap,history_pitch,selected):
        self.gap,self.pitch = gap,history_pitch
        self.selected = dict(selected)
        self.layers = {}
        self.history = {}
        self.stamps = OrderedDict()
        self.stamp_bytes = 0

    def _stamp(self,option,radius,grid=_DEFAULT_FINE):
        key = option.serial,radius,grid
        if (cached := self.stamps.get(key)) is not None:
            self.stamps.move_to_end(key)
            return cached[0]
        shape = _around(option,radius,self.gap,grid)
        size = sum(v.nbytes for _,v in shape)
        if size<=_STAMP_BYTES:
            while self.stamps and (self.stamp_bytes+size>_STAMP_BYTES or len(self.stamps)>=4096):
                _,(_,old) = self.stamps.popitem(last=False)
                self.stamp_bytes -= old
            self.stamps[key] = shape,size
            self.stamp_bytes += size
        return shape

    def _put(self,layer,option,radius,step,grid=_DEFAULT_FINE):
        for tile,stencil in self._stamp(option,radius,grid):
            if tile not in layer:
                layer[tile] = np.zeros(_SHAPE,dtype=np.int16)
            target = layer[tile].ravel()
            target[stencil] += step
            if step<0 and not target.any():
                del layer[tile]

    def choose(self,option):
        old = self.selected.get(option.id)
        if old is option:
            return
        for radius,layer in self.layers.items():
            if old is not None:
                self._put(layer,old,radius,-1)
            self._put(layer,option,radius,1)
        self.selected[option.id] = option

    def remember(self,cell,fee):
        self.history[cell] = self.history.get(cell,0.)+fee

    def _layer(self,radius):
        if radius not in self.layers:
            layer = self.layers[radius] = {}
            for option in self.selected.values():
                self._put(layer,option,radius,1)
        return self.layers[radius]

    def sampler(self,radius,cid,present):
        layer = self._layer(radius)
        own = self.selected.get(cid)
        stencil = dict(self._stamp(own,radius)) if own is not None else {}
        history = self.history
        def at(p):
            cell = tuple(floor(x/_DEFAULT_FINE.pitch+.5) for x in p)
            tile = tuple(x//_TILE for x in cell)
            i,j,k = (x%_TILE for x in cell)
            index = (i,j,k)
            price = history.get(tuple(floor(x/self.pitch) for x in p),0.)
            volume = layer.get(tile)
            if volume is not None:
                count = int(volume[index])
                if (own_tile := stencil.get(tile)) is not None:
                    address = (i*_TILE+j)*_TILE+k
                    pos = bisect_left(own_tile,address)
                    count -= pos<len(own_tile) and int(own_tile[pos])==address
                price += present*count
            return price
        return at

    def raster(self,radius,cid,lo,hi,present,*,grid=_DEFAULT_FINE):
        if grid==_DEFAULT_FINE:
            layer = self._layer(radius)
            own = self.selected.get(cid)
            stencil = dict(self._stamp(own,radius)) if own is not None else {}
        else:
            # Fixed-grid pieces still use the incrementally maintained global
            # layer. A wire's phase-specific raster is assembled only on demand.
            layer,stencil = {},{}
            for owner,option in self.selected.items():
                if owner!=cid:
                    self._put(layer,option,radius,1,grid)
        result = np.zeros(tuple(b-a for a,b in zip(lo,hi)),dtype=np.float32)
        for tile,value in layer.items():
            if overlap := _overlap(tile,lo,hi):
                into,source = overlap
                target = result[into]
                omit = stencil.get(tile)
                if omit is None:
                    np.multiply(value[source],present,out=target)
                else:
                    flat = value.ravel()
                    flat[omit] -= 1
                    try:
                        np.multiply(value[source],present,out=target)
                    finally:
                        flat[omit] += 1
        for cell,fee in self.history.items():
            a = tuple(max(l,ceil((x*self.pitch-o)/grid.pitch)) for x,o,l in zip(cell,grid.phase,lo))
            b = tuple(min(h,ceil(((x+1)*self.pitch-o)/grid.pitch)) for x,o,h in zip(cell,grid.phase,hi))
            if all(x<y for x,y in zip(a,b)):
                result[_slice(tuple(x-l for x,l in zip(a,lo)),tuple(y-l for y,l in zip(b,lo)))] += fee
        return result
