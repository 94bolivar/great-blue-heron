"""Join stock-limited and extension fields at certified inline-splice sites."""
from __future__ import annotations

from itertools import chain, zip_longest
from typing import NamedTuple

import numpy as np

from .geometry import length
from .model import Straight
from ._route_clearance import add, shifted
from ._route_field import _DIRECTIONS, _slice, priced_launches
from ._route_search import join


class SpliceJump(NamedTuple):
    heading: int
    cells: tuple
    offset: tuple
    frames: tuple


def splice_links(workspace,front,extension,a,b,*,before_mm,stock_mm,jumps,
                 spend,clear_front,clear_extension,place,pitch,origin,price=None,site_limit=128,repair=False):
    """Two fields use different profiles; only the factory field carries the stock cap.

    The priced factory field carries a separate physical-length label and
    cannot propagate an overstock path. Stock is checked again after decoding.
    """
    budget = stock_mm-before_mm
    if budget<=0.:
        return
    source,launch = workspace.splice_half(front,a,b,pitch,clear_front,origin=origin,forward=True,repair=repair)
    sink,land = workspace.splice_half(extension,a,b,pitch,clear_extension,origin=origin,forward=False)
    stock_price = price.for_radius(front.radius) if hasattr(price,'for_radius') else price
    tail_price = price.for_radius(extension.radius) if hasattr(price,'for_radius') else price
    starts = priced_launches(launch,stock_price,limit_mm=budget)
    ends = priced_launches(land,tail_price)
    if not starts or not ends:
        return
    tail = sink.relax(ends,spend,96,tail_price)
    for _ in range(4 if repair else 1):
        before = source.rejected
        factory = source.relax(starts,spend,96,stock_price,forward=True,length_limit=budget)
        yield from _sites(source,sink,factory,tail,starts,ends,budget,before_mm,stock_mm,jumps,
                          spend,place,site_limit,min(12,site_limit) if repair else None,
                          clear_front if repair else None)
        if source.rejected==before:
            break


def _sites(source,sink,factory,tail,starts,ends,budget,before_mm,stock_mm,jumps,spend,
           place,site_limit,repair_edges,check):
    before = source.rejected
    wire_length = factory.values if factory.travel_mm is None else factory.travel_mm
    candidates,diverse = [],[]
    cell_group = max(1,round(24./source.pitch))
    for j,link in enumerate(jumps):
        h,delta = link.heading,link.cells
        lo = tuple(max(0,-d) for d in delta)
        hi = tuple(n-max(0,d) for n,d in zip(source.shape,delta))
        if any(a>=b for a,b in zip(lo,hi)):
            continue
        lead = factory.values[h,*_slice(lo,hi)]
        exit = tail.values[h,*_slice(tuple(a+d for a,d in zip(lo,delta)),tuple(b+d for b,d in zip(hi,delta)))]
        costs = lead+exit
        valid = np.flatnonzero(np.isfinite(costs) & (wire_length[h,*_slice(lo,hi)]<=budget+1.e-4))
        take = min(site_limit,valid.size)
        if not take:
            continue
        flat = costs.ravel()
        scores = flat[valid]
        selected = valid[np.lexsort((valid,scores))[:take]]
        candidates.extend((float(flat[i]),j,int(i),lo,costs.shape) for i in selected)
        # The cheapest cells often sit beside the same obstacle. Also try the
        # cheapest in each height/position block before exhausting the site budget.
        blocks = tuple(i//cell_group for i in np.unravel_index(valid,costs.shape))
        rank = np.lexsort((valid,scores,*reversed(blocks)))
        group = np.stack(blocks)[:,rank]
        first = np.r_[True,np.any(group[:,1:]!=group[:,:-1],axis=0)]
        diverse.extend((float(flat[i]),j,int(i),lo,costs.shape) for i in valid[rank[first]])
    primary = sorted(candidates)[:site_limit]
    distributed = sorted(diverse)[:4*site_limit]
    for candidate in dict.fromkeys(chain.from_iterable(zip_longest(primary,distributed))):
        if candidate is None:
            continue
        _,j,i,lo,shape = candidate
        index = tuple(a+int(k) for a,k in zip(lo,np.unravel_index(i,shape)))
        q = tuple(a+d for a,d in zip(index,jumps[j].cells))
        if not spend():
            return
        link = jumps[j]
        h = link.heading
        p = source.where(index)
        near = shifted(p,_DIRECTIONS[h],before_mm)
        far = add(near,link.offset)
        sites = iter(place(link,near))
        first = next(sites,None)
        if first is None:
            continue
        prefix = source.trace(factory,starts,(h,*index),forward=True,check=check)
        if not prefix:
            if repair_edges is not None and source.rejected-before>=repair_edges:
                return
            continue
        suffix = sink.trace(tail,ends,(h,*q))
        if not suffix:
            continue
        left = join((*prefix,Straight(p,near)))
        right = join((Straight(far,sink.where(q)),*suffix))
        if sum(map(length,left))<=stock_mm:
            for site in chain((first,),sites):
                yield site,left,right
