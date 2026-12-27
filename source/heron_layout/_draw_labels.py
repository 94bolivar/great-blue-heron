"""Label placement on a grid of the sheet: a label never covers a wire or another label."""

from __future__ import annotations

from math import ceil, hypot
from typing import NamedTuple

import numpy as np

from ._draw_sheet import Area

_CELL = 0.5
_GAP = 0.5
_TRIED = 128


class Spot(NamedTuple):
    """Where a label goes, and its leader from the box edge to the thing it names."""
    area: Area
    start: tuple[float, float]
    end: tuple[float, float]


class Placer:
    def __init__(self, area):
        self._area = area
        shape = ceil((area.y1-area.y0)/_CELL)+1, ceil((area.x1-area.x0)/_CELL)+1
        # What a label box may not touch, what a leader may not cross, and what is merely better left clear.
        self._closed = np.zeros(shape, bool)
        self._written = np.zeros(shape, bool)
        self._busy = np.zeros(shape, np.float32)

    def _cells(self, area):
        x0, y0 = self._area[:2]
        rows = slice(max(0, int((area.y0-y0)//_CELL)), max(0, ceil((area.y1-y0)/_CELL)))
        return rows, slice(max(0, int((area.x0-x0)//_CELL)), max(0, ceil((area.x1-x0)/_CELL)))

    def _index(self, points):
        rows = np.rint((points[:, 1]-self._area.y0)/_CELL).astype(int)
        cols = np.rint((points[:, 0]-self._area.x0)/_CELL).astype(int)
        inside = (rows >= 0) & (cols >= 0) & (rows < self._closed.shape[0]) & (cols < self._closed.shape[1])
        return rows[inside], cols[inside]

    def close(self, area):
        """Keep labels and leaders out of an area."""
        self._closed[self._cells(area)] = True
        self._written[self._cells(area)] = True

    def close_tube(self, points, radius):
        """Keep labels, but not leaders, off a wire given by close centreline points."""
        reach = ceil((radius+_GAP)/_CELL)
        step = np.arange(-reach, reach+1)*_CELL
        dx, dy = np.meshgrid(step, step)
        near = np.hypot(dx, dy) <= radius+_GAP
        offsets = np.stack((dx[near], dy[near]), 1)
        self._closed[self._index((points[:, None]+offsets[None]).reshape(-1, 2))] = True

    def discourage(self, points, weight):
        """Prefer not to cover a line."""
        self._busy[self._index(np.asarray(points, float))] = weight

    def _line(self, a, b):
        n = max(1, ceil(hypot(b[0]-a[0], b[1]-a[1])/(_CELL/2)))
        t = np.linspace(0., 1., n+1)[:, None]
        return np.asarray(a, float)*(1-t)+np.asarray(b, float)*t

    def place(self, wide, high, anchors, *, near=0., within=None):
        """The best free box for a label that points at one of the anchors, or None.

        near is a distance the box should keep from its anchor so a short leader stays visible.
        """
        within = self._area if within is None else within
        points = np.asarray(anchors, float)
        for margin in (20., 45., 90., 180., 900.):
            window = Area(max(within.x0, points[:, 0].min()-margin), max(within.y0, points[:, 1].min()-margin),
                          min(within.x1, points[:, 0].max()+margin), min(within.y1, points[:, 1].max()+margin))
            spot = self._search(window, wide, high, points, near)
            if spot is not None:
                self._take(spot)
                return spot
        return None

    def _search(self, window, wide, high, points, near):
        rows, cols = self._cells(window)
        rows, cols = slice(rows.start+1, rows.stop-1), slice(cols.start+1, cols.stop-1)
        h, w = ceil((high+2*_GAP)/_CELL), ceil((wide+2*_GAP)/_CELL)
        closed = self._closed[rows, cols]
        if closed.shape[0] < h or closed.shape[1] < w:
            return None

        def total(grid):
            table = np.zeros((grid.shape[0]+1, grid.shape[1]+1), np.float32)
            table[1:, 1:] = grid.cumsum(0, dtype=np.float64).cumsum(1)
            return table[h:, w:]-table[:-h, w:]-table[h:, :-w]+table[:-h, :-w]

        free = np.argwhere(total(closed) < .5)
        if not len(free):
            return None
        x0 = self._area.x0+(cols.start+free[:, 1])*_CELL+_GAP
        y0 = self._area.y0+(rows.start+free[:, 0])*_CELL+_GAP
        dx = np.maximum(np.maximum(x0[:, None]-points[None, :, 0], points[None, :, 0]-x0[:, None]-wide), 0.)
        dy = np.maximum(np.maximum(y0[:, None]-points[None, :, 1], points[None, :, 1]-y0[:, None]-high), 0.)
        gap = np.hypot(dx, dy)
        which = gap.argmin(1)
        away = gap[np.arange(len(free)), which]
        cost = np.where(away < near, 2*near-away, away)+total(self._busy[rows, cols])[free[:, 0], free[:, 1]]
        order = np.argsort(cost, kind="stable")
        for first in range(0, min(len(order), 6*_TRIED), _TRIED):
            best = self._cheapest(order[first:first+_TRIED], x0, y0, wide, high, points[which], cost)
            if best is not None:
                return best
        return None

    def _cheapest(self, some, x0, y0, wide, high, ends, cost):
        """Of the given boxes the one with the best leader. A leader may cross a wire, but a longer clear way is better."""
        left, top, ends = x0[some], y0[some], ends[some]
        starts = np.stack((np.clip(ends[:, 0], left, left+wide), np.clip(ends[:, 1], top, top+high)), 1)
        length = np.hypot(*(ends-starts).T)
        t = np.linspace(0., 1., max(2, ceil(length.max()/(_CELL/2))+1))[None, :, None]
        line = starts[:, None]*(1-t)+ends[:, None]*t
        rows = np.clip(np.rint((line[..., 1]-self._area.y0)/_CELL).astype(int), 0, self._closed.shape[0]-1)
        cols = np.clip(np.rint((line[..., 0]-self._area.x0)/_CELL).astype(int), 0, self._closed.shape[1]-1)
        price = cost[some]+.5*length*self._closed[rows, cols].mean(1)
        price[self._written[rows, cols].any(1)] = np.inf
        i = int(price.argmin())
        if price[i] == np.inf:
            return None
        x, y = float(left[i]), float(top[i])
        return Spot(Area(x, y, x+wide, y+high), tuple(map(float, starts[i])), tuple(map(float, ends[i])))

    def _take(self, spot):
        self.close(spot.area.grown(_GAP/2))
        line = self._line(spot.start, spot.end)
        self.close_tube(line, 0.)
        self._busy[self._index(line)] = 4.
