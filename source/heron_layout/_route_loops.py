"""Joint service-loop shapes for one gland, in the frame of its loop space.

Each member runs straight through the gland, makes one U-bend and returns towards the
wall (ARCHITECTURE K18). Depth is the third coordinate and grows into the box. In a
payout stroke every U-bend moves out by the same half payout. Between two members the
legs then only get shorter in the frame that moves with the bends, so a pair that is
clear at rest stays clear for the whole stroke. The router still sweeps the result.
"""
from __future__ import annotations

from collections.abc import Callable, Collection
from functools import lru_cache
from math import cos, pi, sin
from typing import NamedTuple

import numpy as np

from .model import Arc, Straight, Vec3
from ._route_clearance import pair_contact

BRIDGE = .01  # Pieces must alternate, so a short straight joins the two quarter bends.
_STEPS = 360
_NODES = 6000
_SLACK = .02  # Sampled distances only propose; every accepted pair is certified.
_ARC = np.linspace(0., pi, 49)


class Lane(NamedTuple):
    u: float
    v: float
    radius: float
    bend: float
    straight: float  # least depth where a bend may start while the loop is at rest


class Turn(NamedTuple):
    azimuth: float
    bend: float
    depth: float
    bridge: float = BRIDGE
    outer_bend: float | None = None


def loop_pieces(lane: Lane, turn: Turn, front: float):
    """Return leg from depth `front`, quarter bend, bridge, quarter bend, gland leg back to `front`."""
    e = cos(turn.azimuth), sin(turn.azimuth)
    r,z = turn.bend,turn.depth
    outer = r if turn.outer_bend is None else turn.outer_bend
    peak,width = z+r,r+outer+turn.bridge
    exit_depth = z if turn.outer_bend is None else peak-outer

    def at(s, depth) -> Vec3:
        return lane.u+s*e[0], lane.v+s*e[1], depth
    out, back, deeper = (e[0], e[1], 0.), (-e[0], -e[1], 0.), (0., 0., 1.)
    return (Straight(at(width, front), at(width, z)),
            Arc(at(width-r, z), out, deeper, r, pi/2),
            Straight(at(width-r,peak),at(outer,peak)),
            Arc(at(outer,exit_depth),deeper,back,outer,pi/2),
            Straight(at(0.,exit_depth),at(0.,front)))


class _Options:
    """Every turn on the search grid that fits one member alone, best first."""

    def __init__(self,lane,lo,hi,extra,payout,heading,bridges,asymmetric):
        r, tiny = lane.radius, 1e-6
        first = max(lane.straight, lo[2]+payout/2+r)+tiny
        last = hi[2]-r-tiny
        rows = []
        radii = np.arange(lane.bend,last-first+tiny,1.2)
        for bend in radii:
            for outer in radii if asymmetric else (bend,):
                low = max(first+max(bend,outer),lo[2]+(extra+(2-pi/2)*(bend+outer))/2+tiny)
                if low <= last:
                    rows.extend((bend,outer,peak-bend) for peak in np.unique(np.linspace(low,last,3)))
        rows.sort(key=lambda row:(row[0]+row[1],abs(row[0]-row[1]),row[2]))
        rows = np.array([(bend,outer,depth,bridge) for bend,outer,depth in rows[:40 if asymmetric else 30]
                         for bridge in bridges]).reshape(-1,4)
        offset = np.arange(_STEPS)*(2*pi/_STEPS)
        offset = np.where(offset > pi, offset-2*pi, offset)
        grid = tuple(np.repeat(rows[:,i],_STEPS) for i in range(4))
        turnby = np.tile(offset, len(rows))
        theta = heading+turnby
        width = grid[0]+grid[1]+grid[3]
        u, v = lane.u+width*np.cos(theta), lane.v+width*np.sin(theta)
        pad = r+tiny
        keep = ((u >= lo[0]+pad) & (u <= hi[0]-pad) & (v >= lo[1]+pad) & (v <= hi[1]-pad))
        if not (lo[0]+pad <= lane.u <= hi[0]-pad and lo[1]+pad <= lane.v <= hi[1]-pad):
            keep[:] = False
        # Prefer the heading, then tight bends, then shallow ones; ties keep grid order.
        order = np.lexsort((grid[2],grid[3],grid[0]+grid[1],np.round(np.abs(turnby),9)))
        order = order[keep[order]]
        self.lane = lane
        self.theta = theta[order]
        self.bend,self.outer,self.depth,self.bridge = (g[order] for g in grid)
        self.bridged = asymmetric or bridges != (BRIDGE,)
        self.e = np.stack((np.cos(self.theta),np.sin(self.theta)),1)
        across = self.bend+self.outer+self.bridge
        left = _ARC <= pi/2
        wave = np.where(left,self.outer[:,None],self.bend[:,None])
        s = np.where(left,wave*(1-np.cos(_ARC)),across[:,None]-wave*(1+np.cos(_ARC)))
        peak = self.depth+self.bend
        self.points = np.stack((lane.u+s*self.e[:, :1],lane.v+s*self.e[:, 1:],
                                peak[:,None]-wave*(1-np.sin(_ARC))),2)
        self.ends = np.stack((np.broadcast_to((lane.u,lane.v),self.e.shape),
                              (lane.u,lane.v)+across[:,None]*self.e),1)

    def turn(self,k):
        bend,outer = float(self.bend[k]),float(self.outer[k])
        return Turn(float(self.theta[k]),bend,float(self.depth[k]),float(self.bridge[k]),outer if outer != bend else None)

    def distance(self, points, k=slice(None)):
        """Exact distance from each point to these loops with endless legs."""
        e, bend, depth = self.e[k], self.bend[k], self.depth[k]
        du, dv = points[..., 0]-self.lane.u, points[..., 1]-self.lane.v
        s, side = du*e[..., :1]+dv*e[..., 1:], dv*e[..., :1]-du*e[..., 1:]
        bend, rise = bend[..., None], points[..., 2]-depth[..., None]
        if not self.bridged:
            curved = np.abs(np.hypot(s-bend,rise)-bend)
            legs = np.minimum(np.abs(s),np.abs(s-2*bend))
            return np.hypot(np.where(rise >= 0.,curved,legs),side).min(-1)
        bridge,outer = self.bridge[k][...,None],self.outer[k][...,None]
        outer_rise = rise-bend+outer

        def quarter(q,dy,r):
            endpoints = np.minimum(np.hypot(q-r,dy),np.hypot(q,dy-r))
            return np.where((q >= 0.) & (dy >= 0.),np.abs(np.hypot(q,dy)-r),endpoints)

        legs = np.minimum(np.hypot(s,np.maximum(outer_rise,0.)),
                          np.hypot(s-bend-outer-bridge,np.maximum(rise,0.)))
        crossbar = np.hypot(np.maximum(0.,np.maximum(outer-s,s-outer-bridge)),rise-bend)
        distance = np.minimum(np.minimum(quarter(outer-s,outer_rise,outer),quarter(s-outer-bridge,rise,bend)),
                              np.minimum(legs,crossbar))
        return np.hypot(distance,side).min(-1)


def _clear_of(one: _Options, k, other: _Options, need):
    legs = one.ends[k][None, :, None]-other.ends[:, None]
    clear = np.hypot(legs[..., 0], legs[..., 1]).min((1, 2)) >= need
    clear &= other.distance(one.points[k][None]) >= need
    index = np.flatnonzero(clear)
    clear[index] = one.distance(other.points[index], slice(k, k+1)) >= need
    return clear


def _certified(a: Lane, one: Turn, b: Lane, two: Turn, front, gap):
    required = a.radius+b.radius+gap
    return all(pair_contact(p, q, required) is None
               for p in loop_pieces(a, one, front) for q in loop_pieces(b, two, front))


@lru_cache(maxsize=64)
def solve_loops(lanes: tuple[Lane, ...], lo: Vec3, hi: Vec3, extra: float, payout: float, gap: float,
                heading: float) -> tuple[Turn, ...] | None:
    """An obstacle-independent joint proposal, reusable across placements."""
    return fit_loops(lanes,lo,hi,extra,payout,gap,heading)


def _fits(lane,turn,lo,hi,extra,payout):
    outer = turn.outer_bend or turn.bend
    peak = turn.depth+turn.bend
    width = turn.bend+outer+turn.bridge
    free_end = lane.u+width*cos(turn.azimuth),lane.v+width*sin(turn.azimuth)
    first = max(lane.straight,lo[2]+payout/2+lane.radius)
    excess = 2*(peak-lo[2])+(pi/2-2)*(turn.bend+outer)
    return (peak<hi[2]-lane.radius and peak>first+max(turn.bend,outer) and excess>=extra and
            all(a+lane.radius<x<b-lane.radius for a,x,b in zip(lo,free_end,hi)))


@lru_cache(maxsize=48)
def loop_variants(lanes: tuple[Lane,...], lo: Vec3, hi: Vec3, extra: float, payout: float,
                  gap: float) -> tuple[tuple[Turn,...],...]:
    """Intrinsic alternatives: whole certified groups, not independent wire turns."""
    banks = {}
    for k in range(8):
        heading = k*pi/4
        dx,dy = cos(heading),sin(heading)
        if not any(lo[0]+l.radius<l.u+dx*2*l.bend<hi[0]-l.radius and
                   lo[1]+l.radius<l.v+dy*2*l.bend<hi[1]-l.radius for l in lanes):
            continue
        base = solve_loops(lanes,lo,hi,extra,payout,gap,heading)
        if base is None or base in banks:
            continue
        banks[base] = None
        added = 0
        # Spread exit headings first, then use the available depth and bridge
        # slack. Only the changed member needs new pair certificates.
        for delta,depth,bridge in ((pi/36,0.,0.),(-pi/36,0.,0.),(0.,3.,0.),(0.,-2.,0.),
                                   (0.,0.,1.8),(pi/72,1.5,1.),(-pi/72,.8,1.),
                                   (pi/120,0.,0.),(-pi/120,0.,0.),(0.,1.1,0.),
                                   (0.,-.6,0.),(0.,0.,.7)):
            for i,(lane,t) in enumerate(zip(lanes,base)):
                turn = t._replace(azimuth=t.azimuth+delta,depth=t.depth+depth,bridge=t.bridge+bridge)
                if not _fits(lane,turn,lo,hi,extra,payout):
                    continue
                if not all(_certified(lane,turn,other,q,lo[2],gap)
                           for j,(other,q) in enumerate(zip(lanes,base)) if j!=i):
                    continue
                candidate = (*base[:i],turn,*base[i+1:])
                if candidate not in banks:
                    banks[candidate] = None
                    added += 1
            if added>=12 or len(banks)>=40:
                break
        if len(banks)>=40:
            break
    return tuple(banks)[:40]


def fit_loops(lanes: tuple[Lane, ...], lo: Vec3, hi: Vec3, extra: float, payout: float, gap: float,
              heading: float, *, permits: Callable[[int, Turn], bool] | None = None,
              spend: Callable[[], bool] | None = None, bridges: tuple[float, ...] = (BRIDGE,),
              asymmetric: bool = False, phase: int = 0, excluded: Collection[tuple[Turn, ...]] = ()) -> tuple[Turn, ...] | None:
    """Backtrack over individual turns, including the prescribed obstacles for this gland."""
    options = [_Options(lane,lo,hi,extra,payout,heading,bridges,asymmetric) for lane in lanes]
    start = [np.ones(len(o.theta), bool) for o in options]
    chosen: dict[int, int] = {}
    seen = {}
    allowed = {}
    nodes = 0

    def clear_of(i, k, j):
        if (i, k, j) not in seen:
            seen[i, k, j] = _clear_of(options[i], k, options[j], lanes[i].radius+lanes[j].radius+gap+_SLACK)
        return seen[i, k, j]

    def place(open_masks):
        nonlocal nodes
        if not open_masks:
            return not excluded or tuple(options[i].turn(chosen[i]) for i in range(len(lanes))) not in excluded
        if permits is None:
            i = min(open_masks,key=lambda j:(-lanes[j].bend,int(open_masks[j].sum()),j))
        else:
            i = min(open_masks,key=lambda j:(int(open_masks[j].sum()),-lanes[j].bend,(j-phase)%len(lanes)))
        for k in np.flatnonzero(open_masks[i]).tolist():
            nodes += 1
            if nodes > _NODES or spend is not None and not spend():
                return False
            if permits is not None:
                if (i,k) not in allowed:
                    allowed[i,k] = permits(i,options[i].turn(k))
                if not allowed[i,k]:
                    continue
            rest = {j: mask & clear_of(i, k, j) for j, mask in open_masks.items() if j != i}
            if not all(mask.any() for mask in rest.values()):
                continue
            if not all(_certified(lanes[i], options[i].turn(k), lanes[j], options[j].turn(m), lo[2], gap)
                       for j, m in chosen.items()):
                continue
            chosen[i] = k
            if place(rest):
                return True
            del chosen[i]
        return False

    if not place(dict(enumerate(start))):
        return None
    return tuple(options[i].turn(chosen[i]) for i in range(len(lanes)))
