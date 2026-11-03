"""Occupancy grids, rasterizing and path planning for the world generator."""

import heapq
import math

import numpy as np
from scipy import ndimage


class Grid:
    """A regular grid over the world's x-y plane; arrays are indexed [row=y, col=x]."""

    def __init__(self, xmin, ymin, xmax, ymax, res):
        self.res = res
        self.x0 = xmin
        self.y0 = ymin
        self.nx = int(math.ceil((xmax - xmin) / res))
        self.ny = int(math.ceil((ymax - ymin) / res))
        self.shape = (self.ny, self.nx)

    def zeros(self, dtype=bool):
        return np.zeros(self.shape, dtype=dtype)

    def cell(self, x, y):
        return int((y - self.y0) / self.res), int((x - self.x0) / self.res)

    def center(self, r, c):
        return self.x0 + (c + 0.5) * self.res, self.y0 + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.ny and 0 <= c < self.nx

    def value_at(self, arr, x, y, default=False):
        r, c = self.cell(x, y)
        return arr[r, c] if self.inside(r, c) else default

    def _window(self, xmin, ymin, xmax, ymax):
        c0 = max(0, int((xmin - self.x0) / self.res))
        c1 = min(self.nx, int(math.ceil((xmax - self.x0) / self.res)) + 1)
        r0 = max(0, int((ymin - self.y0) / self.res))
        r1 = min(self.ny, int(math.ceil((ymax - self.y0) / self.res)) + 1)
        if c0 >= c1 or r0 >= r1:
            return None
        xs = self.x0 + (np.arange(c0, c1) + 0.5) * self.res
        ys = self.y0 + (np.arange(r0, r1) + 0.5) * self.res
        gx, gy = np.meshgrid(xs, ys)
        return (slice(r0, r1), slice(c0, c1)), gx, gy

    def footprint_mask(self, footprint, pad=None):
        """(slices, mask) of the cells whose centres lie in a footprint grown
        by pad, or None if it is off the grid.

        footprint: ('box', cx, cy, yaw, sx, sy) or ('circle', cx, cy, r).
        pad defaults to half a cell, so thin things (walls, chair legs)
        always mark at least one cell.
        """
        pad = self.res * 0.5 if pad is None else pad
        if footprint[0] == 'box':
            _, cx, cy, yaw, sx, sy = footprint
            hx, hy = sx / 2 + pad, sy / 2 + pad
            ext = math.hypot(hx, hy)
            w = self._window(cx - ext, cy - ext, cx + ext, cy + ext)
            if w is None:
                return None
            sl, gx, gy = w
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = gx - cx, gy - cy
            return sl, (np.abs(c * dx + s * dy) <= hx) & (np.abs(-s * dx + c * dy) <= hy)
        _, cx, cy, r = footprint
        r = r + pad
        w = self._window(cx - r, cy - r, cx + r, cy + r)
        if w is None:
            return None
        sl, gx, gy = w
        return sl, (gx - cx) ** 2 + (gy - cy) ** 2 <= r * r

    def fill(self, arr, footprint, pad=None):
        """Marks a footprint's cells in arr (see footprint_mask)."""
        fm = self.footprint_mask(footprint, pad)
        if fm is not None:
            arr[fm[0]] |= fm[1]

    def overlaps(self, arr, footprint, pad=None):
        fm = self.footprint_mask(footprint, pad)
        return fm is not None and bool((arr[fm[0]] & fm[1]).any())


def clearance(grid, blocked):
    """Distance (m) from each cell to the nearest blocked cell."""
    return ndimage.distance_transform_edt(~blocked) * grid.res


def largest_component(mask, seed=None):
    """The connected part of mask containing seed (r, c), or the largest."""
    labels, n = ndimage.label(mask, structure=np.ones((3, 3)))
    if n == 0:
        return mask & False
    if seed is not None:
        if labels[seed] > 0:
            return labels == labels[seed]
        rows, cols = np.nonzero(labels)  # the part nearest the seed
        j = int(np.argmin((rows - seed[0]) ** 2 + (cols - seed[1]) ** 2))
        return labels == labels[rows[j], cols[j]]
    sizes = ndimage.sum(mask, labels, index=np.arange(1, n + 1))
    return labels == (1 + int(np.argmax(sizes)))


_NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def astar(walkable, cost, start, goal):
    """8-connected A* on a boolean grid; cost >= 1 per cell multiplies steps.

    Returns the list of (r, c) cells from start to goal, or None.
    """
    if not (walkable[start] and walkable[goal]):
        return None
    ny, nx = walkable.shape
    g = {start: 0.0}
    came = {}
    sq2 = math.sqrt(2.0)

    def h(rc):
        dr, dc = abs(rc[0] - goal[0]), abs(rc[1] - goal[1])
        return (dr + dc) + (sq2 - 2.0) * min(dr, dc)

    heap = [(h(start), start)]
    closed = set()
    while heap:
        _, cur = heapq.heappop(heap)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return path[::-1]
        if cur in closed:
            continue
        closed.add(cur)
        r, c = cur
        for dr, dc in _NEIGHBOURS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < ny and 0 <= nc < nx) or not walkable[nr, nc]:
                continue
            if dr and dc and not (walkable[r, nc] and walkable[nr, c]):
                continue  # no corner cutting
            step = (sq2 if dr and dc else 1.0) * cost[nr, nc]
            ng = g[cur] + step
            nxt = (nr, nc)
            if ng < g.get(nxt, math.inf):
                g[nxt] = ng
                came[nxt] = cur
                heapq.heappush(heap, (ng + h(nxt), nxt))
    return None


def line_free(grid, walkable, a, b):
    """True if the straight segment a-b (world x, y) stays on walkable cells."""
    n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (grid.res * 0.5)) + 1)
    for t in np.linspace(0.0, 1.0, n):
        r, c = grid.cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not grid.inside(r, c) or not walkable[r, c]:
            return False
    return True


def plan(grid, walkable, cost, a, b):
    """Shortest walkable polyline from a to b (world x, y), shortcut where
    the straight line stays walkable. None if b is unreachable."""
    cells = astar(walkable, cost, grid.cell(*a), grid.cell(*b))
    if cells is None:
        return None
    pts = [a] + [grid.center(r, c) for r, c in cells[1:-1]] + [b]
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not line_free(grid, walkable, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def resample(polyline, speed, dt, t0=0.0, accel=0.8):
    """Times and positions along a polyline at a constant speed with
    acceleration ramps at both ends. Returns (t, xy) arrays."""
    p = np.asarray(polyline, dtype=float)
    seg = np.hypot(*np.diff(p, axis=0).T)
    s_total = float(seg.sum())
    if s_total < 1e-6:
        return np.array([t0]), p[:1].copy()
    # Trapezoidal speed profile
    t_ramp = speed / accel
    s_ramp = 0.5 * accel * t_ramp ** 2
    if 2 * s_ramp > s_total:
        t_ramp = math.sqrt(s_total / accel)
        s_ramp = s_total / 2
        v_top = accel * t_ramp
        t_cruise = 0.0
    else:
        v_top = speed
        t_cruise = (s_total - 2 * s_ramp) / speed
    t_total = 2 * t_ramp + t_cruise
    ts = np.arange(0.0, t_total, dt)
    ts = np.append(ts, t_total)
    s = np.where(
        ts < t_ramp, 0.5 * accel * ts ** 2,
        np.where(ts < t_ramp + t_cruise, s_ramp + v_top * (ts - t_ramp),
                 s_total - 0.5 * accel * np.clip(t_total - ts, 0, None) ** 2))
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    xy = np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)
    return ts + t0, xy


def headings(xy, fallback=0.0, smooth=3):
    """Heading of motion at each sample, held while standing."""
    d = np.gradient(xy, axis=0) if len(xy) > 1 else np.zeros_like(xy)
    if smooth > 1 and len(xy) > smooth:
        k = np.ones(smooth) / smooth
        d = np.stack([np.convolve(d[:, 0], k, 'same'), np.convolve(d[:, 1], k, 'same')], axis=1)
    yaw = np.empty(len(xy))
    last = fallback
    for i, (dx, dy) in enumerate(d):
        if dx * dx + dy * dy > 1e-8:
            last = math.atan2(dy, dx)
        yaw[i] = last
    return yaw
