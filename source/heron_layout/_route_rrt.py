"""Diversify a blocked lattice with a bounded bidirectional tangent tree."""
from __future__ import annotations

from itertools import chain
from math import cos,dist,hypot,inf,pi,sin,tan
from typing import NamedTuple

import numpy as np

from .geometry import length,point,tangent
from .model import Piece,Straight,Vec3
from ._route_clearance import AXES,add,cross,dot,scale,shifted,sub,unit
from ._route_plan import _reversed
from ._route_search import EPS,Port,SHORT,_arc,_turn,fillet,join


class _Node(NamedTuple):
    corner: Vec3
    axis: Vec3
    head: Vec3
    relief: float
    previous: _Node | None
    edge: tuple[Piece,...]
    used: float
    fee: float


def _launches(port,before,target,radius,limit,clear):
    yield port,before
    head = shifted(port.point,port.axis,port.relief+SHORT)
    lead = Straight(port.point,head)
    if not clear(lead):
        return
    n = unit(cross(port.axis,min(AXES,key=lambda x:abs(dot(port.axis,x)))))
    m = cross(port.axis,n)
    for angle in (pi/6,pi/3,pi/2):
        if angle>limit:
            break
        trim = radius*tan(angle/2)
        corner = shifted(head,port.axis,trim)
        for i in range(8):
            roll = i*pi/4
            radial = add(scale(n,cos(roll)),scale(m,sin(roll)))
            axis = add(scale(port.axis,cos(angle)),scale(radial,sin(angle)))
            arc = _arc(corner,port.axis,axis,radius,angle,trim)
            if clear(arc):
                yield Port(point(arc,1.),tangent(arc,1.),SHORT),(*before,lead,arc)
    if target is None or dot(sub(target.point,port.point),port.axis)>=0. or limit<pi/2:
        return
    # A port can face away from a long corridor. Start the turn in the
    # available departure pocket instead of relying on a random second corner.
    start = shifted(head,port.axis,radius+SHORT)
    for lateral in (n,scale(n,-1.),m,scale(m,-1.)):
        end = shifted(start,lateral,2*radius+4*SHORT)
        tail = shifted(end,port.axis,-radius-4*SHORT)
        tip = Port(tail,port.axis,SHORT)
        path = fillet((port.point,start,end,tail),port,tip,radius,limit)
        if path and all(clear(p) for p in path):
            yield Port(tip.point,scale(port.axis,-1.),SHORT),(*before,*path)


class _Tree:
    def __init__(self,roots,opposite,capacity,radius,max_turn,clear,limit,price):
        self.limit = limit
        self.price = price
        self.goal = opposite[0][0] if limit<inf and len(opposite)==1 and not opposite[0][1] else None
        self.nodes = []
        target = opposite[0][0] if len(opposite)==1 else None
        for root,before in roots:
            launches = _launches(root,before,target,radius,max_turn,clear) if len(roots)==1 else ((root,before),)
            for port,prefix in launches:
                used = sum(map(length,prefix)) if limit<inf else 0.
                if not self.in_range(used,port.point):
                    continue
                fee = sum(map(price,prefix)) if price is not None else 0.
                for room in (.02,.25*radius,.5*radius,.75*radius,radius,1.5*radius,2*radius):
                    corner = shifted(port.point,port.axis,port.relief+room)
                    if not clear(Straight(port.point,corner)):
                        break
                    self.nodes.append(_Node(corner,port.axis,port.point,port.relief,None,prefix,used,fee))
        size = len(self.nodes)+capacity
        self.points = np.empty((size,3))
        self.axes = np.empty((size,3))
        self.cosines = np.empty(size)
        self.fees = np.empty(size) if price is not None else None
        self.radius = radius
        self.min_cosine = cos(max_turn)
        for i,n in enumerate(self.nodes):
            self.store(i,n)
        self.tried = set()

    def in_range(self,used,head):
        if self.goal is None:
            return used<=self.limit
        goal = shifted(self.goal.point,self.goal.axis,self.goal.relief)
        return used+dist(head,goal)+self.goal.relief<=self.limit+SHORT

    def cosine(self,node):
        room = max(0.,dist(node.head,node.corner)-node.relief-SHORT)/self.radius
        r2 = room*room
        return max(self.min_cosine,(1.-r2)/(1.+r2))

    def store(self,index,node):
        self.points[index] = node.corner
        self.axes[index] = node.axis
        self.cosines[index] = self.cosine(node)
        if self.fees is not None:
            self.fees[index] = node.fee

    def near(self,point_,limit,opposite=None):
        ids = len(self.nodes)
        delta = self.points[:ids]-point_
        d2 = np.einsum('ij,ij->i',delta,delta)
        distances = np.sqrt(d2)
        reachable = -np.einsum('ij,ij->i',delta,self.axes[:ids])+EPS>=distances*self.cosines[:ids]
        if opposite is not None:
            reachable &= np.einsum('ij,j->i',delta,opposite.axis)+EPS>=distances*self.cosine(opposite)
        indices, = np.nonzero(reachable)
        if not indices.size:
            return ()
        n = min(limit,len(indices))
        cost = d2 if self.fees is None else distances+.25*self.fees[:ids]
        found = indices[np.argpartition(cost[indices],n-1)[:n]]
        return sorted(found,key=lambda i:(cost[i],i))

    def extend(self,destination,radius,max_turn,clear):
        bucket = tuple(round(x/4.) for x in destination)
        for index in self.near(destination,20):
            key = index,bucket
            if key in self.tried:
                continue
            self.tried.add(key)
            n = self.nodes[index]
            delta = sub(destination,n.corner)
            run = hypot(*delta)
            if run<SHORT:
                continue
            heading = scale(delta,1/run)
            turn = _turn(n.axis,heading,radius,max_turn)
            if turn is None or dist(n.head,n.corner)<n.relief+turn[1]+SHORT or run<turn[1]+2.:
                continue
            arc = _arc(n.corner,n.axis,heading,radius,*turn)
            head,tail = point(arc,0.),point(arc,1.)
            lead = Straight(n.head,head)
            used = n.used+length(lead)+length(arc) if self.limit<inf else 0.
            if not self.in_range(used,tail) or not clear(lead) or not clear(arc):
                continue
            for step in dict.fromkeys(min(run-turn[1],x) for x in (2*radius,1.1*radius,.45*radius)):
                corner = shifted(tail,heading,step)
                if not clear(Straight(tail,corner)):
                    continue
                fee = n.fee+self.price(lead)+self.price(arc) if self.price is not None else 0.
                new = _Node(corner,heading,tail,SHORT,n,(lead,arc),used,fee)
                self.store(len(self.nodes),new)
                self.nodes.append(new)
                return new
        return None


def _edges(node):
    groups = []
    while node is not None:
        groups.append(node.edge)
        node = node.previous
    return groups


def tangent_tree(starts,ends,radius,max_turn,lower,upper,rng,steps,spend,clear,*,length_limit=inf,price=None):
    """Yield exact centreline candidates; no result is a proof of infeasibility."""
    if steps<1 or any(a>=b for a,b in zip(lower,upper)):
        return
    trees = tuple(_Tree(p,q,steps//2+1,radius,max_turn,clear,length_limit,price) for p,q in ((starts,ends),(ends,starts)))
    if not all(t.nodes for t in trees):
        return
    for i in range(steps):
        if not spend():
            return
        side = i%2
        own,other = trees[side],trees[1-side]
        dest = (rng.choice(other.nodes).corner if i%3==0 else
                tuple(rng.uniform(a,b) for a,b in zip(lower,upper)))
        if (n := own.extend(dest,radius,max_turn,clear)) is None:
            continue
        for j in other.near(n.corner,32,n):
            q = other.nodes[j]
            left,right = (q,n) if side else (n,q)
            a,b = (Port(s.head,s.axis,s.relief) for s in (left,right))
            if left.used+right.used+dist(a.point,b.point)>length_limit+SHORT:
                continue
            middle = fillet((a.point,left.corner,right.corner,b.point),a,b,radius,max_turn)
            if (middle and (length_limit==inf or left.used+right.used+sum(map(length,middle))<=length_limit+SHORT)
                and all(clear(x) for x in middle)):
                prefix = chain.from_iterable(reversed(_edges(left)))
                suffix = (_reversed(x) for group in _edges(right) for x in reversed(group))
                yield join((*prefix,*middle,*suffix))
