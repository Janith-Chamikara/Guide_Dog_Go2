"""Environment layouts: each family builds a randomized Scene.

Generated families are rooms in a rectangular building from (0, 0) to
(W, H), furnished from furniture.py. `floor15` extrudes the real office map
the robot uses; `depot` and `nav2_warehouse` include free Gazebo Fuel
buildings and use the Nav2 maps made for them.
"""

import math
import os
from dataclasses import dataclass, field

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

from . import furniture as F
from .geometry import Grid

HALF_PI = math.pi / 2


@dataclass
class Scene:
    family: str
    bounds: tuple  # xmin, ymin, xmax, ymax (m)
    objects: list = field(default_factory=list)
    includes: list = field(default_factory=list)  # raw SDF (Fuel includes)
    fixed_map: str = None  # map yaml used as is (else rasterized from objects)
    free_from_map: bool = False  # walkable space = the fixed map's free cells
    seats: list = field(default_factory=list)  # (x, y, yaw) chairs to sit on
    licenses: list = field(default_factory=list)
    attrs: dict = field(default_factory=dict)


class Placer:
    """Keeps objects from overlapping (with clearance) inside the building."""

    def __init__(self, scene, res=0.05, margin=0.0):
        xmin, ymin, xmax, ymax = scene.bounds
        self.scene = scene
        self.grid = Grid(xmin, ymin, xmax, ymax, res)
        self.occ = self.grid.zeros()
        self.margin = margin
        self.n = 0
        for o in scene.objects:
            self._mark(o)

    def _mark(self, obj):
        for fp in obj.footprints():
            self.grid.fill(self.occ, fp)

    def name(self, kind):
        self.n += 1
        return f'{kind}_{self.n:03d}'

    def fits(self, obj, clearance=0.0):
        xmin, ymin, xmax, ymax = self.scene.bounds
        r = obj.radius()
        if obj.x - r < xmin or obj.x + r > xmax or obj.y - r < ymin or obj.y + r > ymax:
            # Rough check, then exact per footprint
            for fp in obj.footprints():
                if fp[0] == 'circle':
                    ex = ey = fp[3]
                else:
                    c, s = abs(math.cos(fp[3])), abs(math.sin(fp[3]))
                    ex = c * fp[4] / 2 + s * fp[5] / 2
                    ey = s * fp[4] / 2 + c * fp[5] / 2
                if fp[1] - ex < xmin - 1e-6 or fp[1] + ex > xmax + 1e-6 or \
                        fp[2] - ey < ymin - 1e-6 or fp[2] + ey > ymax + 1e-6:
                    return False
        return not any(self.grid.overlaps(self.occ, fp, clearance) for fp in obj.footprints())

    def add(self, obj, clearance=0.0, force=False):
        if not force and not self.fits(obj, clearance):
            return False
        self.scene.objects.append(obj)
        self._mark(obj)
        return True

    def scatter(self, make, count, rng, area=None, clearance=0.3, tries=40):
        """Places up to count objects from make(name, x, y, yaw) at random."""
        xmin, ymin, xmax, ymax = area or self.scene.bounds
        placed = []
        for _ in range(count):
            for _ in range(tries):
                x, y = rng.uniform(xmin + 0.3, xmax - 0.3), rng.uniform(ymin + 0.3, ymax - 0.3)
                obj = make(self.name('o'), x, y, rng.uniform(-math.pi, math.pi))
                if self.add(obj, clearance):
                    placed.append(obj)
                    break
        return placed

    def along_walls(self, make, count, rng, depth, clearance=0.4, tries=40, inset=0.12):
        """Places objects against the building's walls, facing inwards."""
        xmin, ymin, xmax, ymax = self.scene.bounds
        placed = []
        for _ in range(count):
            for _ in range(tries):
                side = rng.integers(4)
                d = inset + depth / 2
                if side == 0:
                    x, y, yaw = rng.uniform(xmin + 1, xmax - 1), ymin + d, HALF_PI
                elif side == 1:
                    x, y, yaw = rng.uniform(xmin + 1, xmax - 1), ymax - d, -HALF_PI
                elif side == 2:
                    x, y, yaw = xmin + d, rng.uniform(ymin + 1, ymax - 1), 0.0
                else:
                    x, y, yaw = xmax - d, rng.uniform(ymin + 1, ymax - 1), math.pi
                obj = make(self.name('w'), x, y, yaw)
                if self.add(obj, clearance):
                    placed.append(obj)
                    break
        return placed


def wall_with_gaps(name, x0, y0, x1, y1, gaps=(), **kw):
    """Wall segments from (x0, y0) to (x1, y1) with door gaps (centre
    distance along the wall, width)."""
    length = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    cuts = sorted((max(0.0, s - w / 2), min(length, s + w / 2)) for s, w in gaps)
    out, start, k = [], 0.0, 0
    for a, b in cuts + [(length, length)]:
        if a - start > 0.2:
            out.append(F.wall(f'{name}_{k}', x0 + ux * start, y0 + uy * start,
                              x0 + ux * a, y0 + uy * a, **kw))
            k += 1
        start = max(start, b)
    return out


def shell(scene, W, H, rng, doors=None):
    """Outer walls with entrance gaps; returns the door positions."""
    doors = doors if doors is not None else [(int(rng.integers(4)), rng.uniform(0.25, 0.75), rng.uniform(1.2, 2.5))]
    by_side = {s: [] for s in range(4)}
    for side, frac, width in doors:
        by_side[side].append((frac * (W if side < 2 else H), width))
    t = 0.15
    walls = [
        wall_with_gaps('wall_s', 0, -t / 2, W, -t / 2, by_side[0]),
        wall_with_gaps('wall_n', 0, H + t / 2, W, H + t / 2, by_side[1]),
        wall_with_gaps('wall_w', -t / 2, 0, -t / 2, H, by_side[2]),
        wall_with_gaps('wall_e', W + t / 2, 0, W + t / 2, H, by_side[3]),
    ]
    for ws in walls:
        scene.objects.extend(ws)
    return doors


def seat_chairs(pl, rng, tx, ty, positions, mapped_p=0.1, simple=True):
    """Chairs at (x, y, yaw) facing a table; records them as seats."""
    for x, y, yaw in positions:
        x += rng.normal(0, 0.06)
        y += rng.normal(0, 0.06)
        yaw += rng.normal(0, 0.25)
        make = F.simple_chair if simple else F.chair
        c = make(pl.name('chair'), x, y, yaw, rng, mapped=rng.random() < mapped_p)
        if pl.add(c, 0.02):
            pl.scene.seats.append((c.x, c.y, c.yaw))


# ---------------------------------------------------------------- families
def open_office(rng):
    W, H = rng.uniform(16, 26), rng.uniform(12, 18)
    sc = Scene('open_office', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.2, 0.8), 1.8)])
    pl = Placer(sc)
    # Meeting rooms along the north wall
    depth = rng.uniform(3.5, 4.5)
    yr = H - depth
    x = 0.0
    room_end = W * rng.uniform(0.45, 0.7)
    gaps = []
    while x + 3.5 < room_end:
        w = rng.uniform(3.5, 5.0)
        gaps.append((x + rng.uniform(0.8, w - 0.8), 1.0))
        if x > 0:
            sc.objects.extend(wall_with_gaps(pl.name('rwall'), x, yr, x, H))
        tx, ty = x + w / 2, yr + depth / 2
        pl_t = F.table_rect(pl.name('mtable'), tx, ty, 0.0, rng, sx=min(2.4, w - 1.6), sy=1.0)
        pl.add(pl_t, force=True)
        hx = pl_t.parts[0].size[0] / 2
        seat_chairs(pl, rng, tx, ty, [(tx + dx, ty + s * 0.85, -s * HALF_PI)
                                      for dx in np.linspace(-hx + 0.4, hx - 0.4, 3) for s in (-1, 1)],
                    simple=False)
        x += w
    sc.objects.extend(wall_with_gaps(pl.name('rwall'), x, yr, x, H))
    sc.objects.extend(wall_with_gaps(pl.name('rfront'), 0, yr, x, yr, gaps, thickness=0.1))
    pl = Placer(sc)
    pl.n = 100
    # Desk pods: two facing rows of k desks, chairs outside
    k = int(rng.integers(2, 4))
    dw, dd = 1.4, 0.7
    pod_x, pod_y = k * dw, 2 * dd
    sx, sy = pod_x + rng.uniform(1.6, 2.4), pod_y + 1.8 + rng.uniform(1.2, 1.8)
    for cx in np.arange(1.2 + pod_x / 2, W - pod_x / 2 - 0.8, sx):
        for cy in np.arange(1.4 + pod_y / 2 + 0.9, yr - pod_y / 2 - 1.3, sy):
            probe = F.Obj('probe', 'probe', cx, cy, 0.0, [F.box(0, 0, 0, pod_x + 0.2, pod_y + 1.6, 1.0, F.WALL)])
            if not pl.fits(probe, 0.2):
                continue
            panel = rng.random() < 0.5
            for j in range(k):
                x = cx - pod_x / 2 + (j + 0.5) * dw
                for s in (-1, 1):
                    pl.add(F.desk(pl.name('desk'), x, cy + s * dd / 2, s * HALF_PI, rng, w=dw, d=dd,
                                  panel=panel), force=True)
                    if rng.random() < 0.9:
                        c = F.chair(pl.name('chair'), x + rng.normal(0, 0.15), cy + s * (dd + 0.35 + rng.uniform(0, 0.25)),
                                    -s * HALF_PI + rng.normal(0, 0.5), rng, mapped=rng.random() < 0.15)
                        if pl.add(c, 0.02):
                            sc.seats.append((c.x, c.y, c.yaw))
                    if rng.random() < 0.3:
                        pl.add(F.bin_(pl.name('bin'), x + 0.45, cy + s * (dd + 0.15), rng), 0.0)
            if rng.random() < 0.4:
                pl.add(F.partition(pl.name('partition'), cx, cy, 0.0, pod_x, rng, height=rng.uniform(1.15, 1.4)),
                       force=True)
    # Pillars where the pods left room
    for px in np.arange(rng.uniform(5, 8), W - 3, rng.uniform(6.5, 8.5)):
        for py in np.arange(rng.uniform(4, 6), yr - 2, rng.uniform(5.5, 7.5)):
            pl.add(F.pillar(pl.name('pillar'), px, py, rng, round_=False), 0.3)
    pl.along_walls(lambda n, x, y, yaw: F.cabinet(n, x, y, yaw, rng), int(rng.integers(2, 6)), rng, 0.5)
    pl.along_walls(lambda n, x, y, yaw: F.printer(n, x, y, yaw, rng), 1, rng, 0.6)
    pl.along_walls(lambda n, x, y, yaw: F.water_cooler(n, x, y, yaw, rng), 1, rng, 0.32)
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(3, 8)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.coat_rack(n, x, y, rng), int(rng.integers(0, 3)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.whiteboard(n, x, y, yaw, rng), int(rng.integers(0, 2)), rng, clearance=0.6)
    return sc


def corridor(rng):
    L, Hb = rng.uniform(30, 45), rng.uniform(12, 16)
    cw = rng.uniform(2.0, 3.0)
    sc = Scene('corridor', (0, 0, L, Hb))
    y0, y1 = Hb / 2 - cw / 2, Hb / 2 + cw / 2
    shell(sc, L, Hb, rng, [(2, 0.5, cw - 0.4), (3, 0.5, cw - 0.4)])
    pl = Placer(sc)
    hall = rng.uniform(5, 8)  # open hall at one end, both sides
    hall_x = 0.0 if rng.random() < 0.5 else L - hall
    for side, (ya, yb) in ((0, (0, y0)), (1, (y1, Hb))):
        gaps = []
        x = 0.0
        while x < L - 0.5:
            if hall_x <= x < hall_x + hall:
                x = hall_x + hall
                if x < L - 0.5:
                    sc.objects.extend(wall_with_gaps(pl.name('rwall'), x, ya, x, yb))
                continue
            w = min(rng.uniform(3.5, 5.5), L - x)
            if hall_x > x and x + w > hall_x:
                w = hall_x - x
            if w < 2.0:
                x += w
                continue
            gaps.append((x + rng.uniform(0.7, w - 0.7), 1.0))
            if x > 0:
                sc.objects.extend(wall_with_gaps(pl.name('rwall'), x, ya, x, yb))
            kind = rng.choice(['office', 'office', 'meeting', 'storage', 'empty'])
            cx, cy = x + w / 2, (ya + yb) / 2
            inner = (x + 0.2, ya + 0.2, x + w - 0.2, yb - 0.2)
            if kind == 'office':
                for _ in range(int(rng.integers(1, 3))):
                    for _ in range(20):
                        dx, dy = rng.uniform(inner[0] + 0.8, inner[2] - 0.8), rng.uniform(inner[1] + 0.8, inner[3] - 0.8)
                        d = F.desk(pl.name('desk'), dx, dy, rng.choice([0, HALF_PI, math.pi, -HALF_PI]), rng)
                        if pl.add(d, 0.3):
                            c = F.chair(pl.name('chair'), dx + 0.7 * math.cos(d.yaw), dy + 0.7 * math.sin(d.yaw),
                                        d.yaw + math.pi + rng.normal(0, 0.4), rng)
                            if pl.add(c, 0.02):
                                sc.seats.append((c.x, c.y, c.yaw))
                            break
                pl.scatter(lambda n, xx, yy, yaw: F.cabinet(n, xx, yy, yaw, rng), 1, rng, inner, 0.3)
            elif kind == 'meeting':
                t = F.table_round(pl.name('table'), cx, cy, rng, r=min(0.6, (w - 2) / 2))
                if pl.add(t, 0.3):
                    r = t.parts[0].size[0] + 0.4
                    seat_chairs(pl, rng, cx, cy, [(cx + r * math.cos(a), cy + r * math.sin(a), a + math.pi)
                                                  for a in np.linspace(0, 2 * math.pi, 5)[:-1]])
            elif kind == 'storage':
                pl.scatter(lambda n, xx, yy, yaw: F.shelf(n, xx, yy, yaw, rng), int(rng.integers(1, 4)), rng, inner, 0.4)
            x += w
        wy = y0 if side == 0 else y1
        if hall_x > 0:
            gaps = [g for g in gaps if g[0] < hall_x]
            sc.objects.extend(wall_with_gaps(pl.name('cwall'), 0, wy, hall_x, wy, gaps))
        if hall_x + hall < L:
            gaps2 = [(g[0] - hall_x - hall, g[1]) for g in gaps if g[0] > hall_x + hall]
            sc.objects.extend(wall_with_gaps(pl.name('cwall'), hall_x + hall, wy, L, wy, gaps2))
    pl = Placer(sc)
    pl.n = 300
    # Corridor clutter against the corridor walls (leaves ~1.2 m+)
    for _ in range(int(rng.integers(3, 8))):
        for _ in range(30):
            x = rng.uniform(1, L - 1)
            s = rng.choice([-1, 1])
            kind = rng.choice(['bin', 'plant', 'cooler', 'sign', 'cart'])
            y = Hb / 2 + s * (cw / 2 - 0.35)
            make = {'bin': lambda: F.bin_(pl.name('bin'), x, y, rng),
                    'plant': lambda: F.plant(pl.name('plant'), x, y, rng),
                    'cooler': lambda: F.water_cooler(pl.name('cooler'), x, y, -s * HALF_PI, rng),
                    'sign': lambda: F.sign_stand(pl.name('sign'), x, y, 0.0, rng),
                    'cart': lambda: F.cart(pl.name('cart'), x, Hb / 2 + s * (cw / 2 - 0.45), 0.0, rng)}[kind]
            if pl.add(make(), 0.15):
                break
    # The open hall
    area = (hall_x + 0.5, 0.5, hall_x + hall - 0.5, Hb - 0.5)
    pl.scatter(lambda n, x, y, yaw: F.sofa(n, x, y, yaw, rng), int(rng.integers(0, 3)), rng, area, 0.6)
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(1, 4)), rng, area, 0.5)
    sc.attrs['corridor_y'] = (y0, y1)
    return sc


def lobby(rng):
    W, H = rng.uniform(18, 28), rng.uniform(14, 22)
    sc = Scene('lobby', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.3, 0.7), rng.uniform(2.5, 4.0)), (3, rng.uniform(0.3, 0.7), 1.5)])
    pl = Placer(sc)
    nx, ny = int(rng.integers(2, 4)), int(rng.integers(2, 3))
    rp = rng.random() < 0.6
    for px in np.linspace(W * 0.25, W * 0.75, nx):
        for py in np.linspace(H * 0.3, H * 0.7, ny):
            pl.add(F.pillar(pl.name('pillar'), px, py, rng, round_=rp, size=0.35 if rp else 0.6), 0.3)
    # Reception (L-shaped counter)
    cx = rng.uniform(4, W - 4)
    ln = rng.uniform(3.5, 6)
    pl.add(F.counter(pl.name('counter'), cx, H - 2.5, HALF_PI, rng, length=ln, depth=0.7), force=True)
    pl.add(F.counter(pl.name('counter'), cx + ln / 2 - 0.35, H - 1.6, 0.0, rng, length=1.4, depth=0.7), force=True)
    pl.add(F.chair(pl.name('chair'), cx, H - 1.7, -HALF_PI, rng), 0.05)
    # Sofa groups: two sofas facing over a low table
    for _ in range(int(rng.integers(2, 5))):
        for _ in range(30):
            x, y, yaw = rng.uniform(2, W - 2), rng.uniform(2, H - 3.5), rng.choice([0.0, HALF_PI])
            c, s = math.cos(yaw), math.sin(yaw)
            group = [F.sofa(pl.name('sofa'), x - 1.0 * c, y - 1.0 * s, yaw, rng, length=2.0),
                     F.sofa(pl.name('sofa'), x + 1.0 * c, y + 1.0 * s, yaw + math.pi, rng, length=2.0),
                     F.low_table(pl.name('ltable'), x, y, yaw, rng)]
            if all(pl.fits(o, 0.5) for o in group):
                for o in group:
                    pl.add(o, force=True)
                break
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(4, 9)), rng, clearance=0.6)
    pl.scatter(lambda n, x, y, yaw: F.sign_stand(n, x, y, yaw, rng), int(rng.integers(1, 4)), rng, clearance=0.8)
    pl.scatter(lambda n, x, y, yaw: F.coat_rack(n, x, y, rng), int(rng.integers(0, 3)), rng, clearance=0.6)
    pl.scatter(lambda n, x, y, yaw: F.table_round(n, x, y, rng, r=0.35, h=1.08, mapped=False),
               int(rng.integers(1, 4)), rng, clearance=0.8)
    pl.scatter(lambda n, x, y, yaw: F.bin_(n, x, y, rng), int(rng.integers(2, 5)), rng, clearance=0.5)
    return sc


def cafeteria(rng):
    W, H = rng.uniform(14, 22), rng.uniform(10, 16)
    sc = Scene('cafeteria', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.2, 0.8), 2.0)])
    pl = Placer(sc)
    ln = W * rng.uniform(0.4, 0.6)
    pl.add(F.counter(pl.name('counter'), W / 2, H - 1.0, HALF_PI, rng, length=ln, depth=0.8), force=True)
    for i in range(int(rng.integers(1, 4))):
        pl.add(F.cabinet(pl.name('fridge'), W / 2 + ln / 2 + 0.6 + i * 1.1, H - 0.4, -HALF_PI, rng, height=1.9), 0.05)
    sp = rng.uniform(2.3, 2.9)
    for x in np.arange(1.6, W - 1.4, sp):
        for y in np.arange(1.6, H - 2.8, sp):
            x2, y2 = x + rng.normal(0, 0.15), y + rng.normal(0, 0.15)
            if rng.random() < 0.5:
                t = F.table_round(pl.name('table'), x2, y2, rng, r=rng.uniform(0.4, 0.5))
                if pl.add(t, 0.3):
                    r = t.parts[0].size[0] + 0.35
                    n = int(rng.integers(2, 5))
                    a0 = rng.uniform(0, 2 * math.pi)
                    seat_chairs(pl, rng, x2, y2, [(x2 + r * math.cos(a0 + i * 2 * math.pi / n),
                                                   y2 + r * math.sin(a0 + i * 2 * math.pi / n),
                                                   a0 + i * 2 * math.pi / n + math.pi) for i in range(n)])
            else:
                t = F.table_rect(pl.name('table'), x2, y2, 0.0, rng, sx=0.8, sy=1.2)
                if pl.add(t, 0.3):
                    seat_chairs(pl, rng, x2, y2, [(x2 + s * 0.65, y2 + dy, math.pi if s > 0 else 0.0)
                                                  for s in (-1, 1) for dy in (-0.3, 0.3)])
    pl.scatter(lambda n, x, y, yaw: F.bin_(n, x, y, rng), int(rng.integers(2, 5)), rng, clearance=0.4)
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(1, 4)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.pillar(n, x, y, rng), int(rng.integers(0, 3)), rng, clearance=0.6)
    return sc


def warehouse(rng):
    W, H = rng.uniform(26, 40), rng.uniform(18, 28)
    sc = Scene('warehouse', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.2, 0.8), 4.0), (0, rng.uniform(0.2, 0.8), 1.2)])
    pl = Placer(sc)
    load = rng.uniform(5, 8)  # loading area along the south wall
    depth = 1.1
    cross = rng.uniform(3.0, 4.5)
    x_mid = W * rng.uniform(0.4, 0.6)
    aisle = rng.uniform(2.6, 3.4)
    y = load
    single = True  # first row is against nothing: single
    while y + depth < H - 0.3:
        rows = 1 if single or y + 2 * depth > H - 0.3 else 2
        for xa, xb in ((1.0, x_mid - cross / 2), (x_mid + cross / 2, W - 1.0)):
            ln = xb - xa
            if ln < 3:
                continue
            h = rng.uniform(3.0, 4.5)
            for r in range(rows):
                yy = y + depth / 2 + r * depth
                pl.add(F.rack(pl.name('rack'), (xa + xb) / 2, yy, HALF_PI, rng, ln, depth, h), force=True)
        y += rows * depth + aisle
        single = False
    area = (0.5, 0.5, W - 0.5, load - 0.5)
    pl.scatter(lambda n, x, y, yaw: F.pallet_stack(n, x, y, yaw, rng), int(rng.integers(4, 10)), rng, area, 0.6)
    pl.scatter(lambda n, x, y, yaw: F.cart(n, x, y, yaw, rng), int(rng.integers(1, 4)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.Obj(n, 'forklift', x, y, yaw,
                                          [F.box(0, 0, 0, 2.2, 1.1, 1.2, (0.9, 0.7, 0.1)),
                                           F.box(-0.3, 0, 1.2, 0.9, 1.0, 0.9, (0.2, 0.2, 0.2))],
                                          mapped=rng.random() < 0.3),
               int(rng.integers(0, 2)), rng, area, 0.8)
    pl.scatter(lambda n, x, y, yaw: F.pallet_stack(n, x, y, yaw, rng), int(rng.integers(1, 5)), rng, clearance=1.2)
    return sc


def classroom(rng):
    W, H = rng.uniform(9, 14), rng.uniform(8, 12)
    sc = Scene('classroom', (0, 0, W, H))
    shell(sc, W, H, rng, [(1, 0.15, 1.0), (1, 0.85, 1.0)])
    pl = Placer(sc)
    pl.add(F.whiteboard(pl.name('board'), 0.35, H / 2, 0.0, rng), force=True)
    pl.add(F.desk(pl.name('tdesk'), 1.6, H / 2 + rng.uniform(-1.5, 1.5), math.pi, rng), 0.2)
    cols = int(rng.integers(2, 4))
    aisle = rng.uniform(1.0, 1.3)
    dw = 1.2
    total = cols * dw + (cols - 1) * aisle
    ys = [H / 2 - total / 2 + dw / 2 + i * (dw + aisle) for i in range(cols)]
    for x in np.arange(3.2, W - 1.6, rng.uniform(1.4, 1.7)):
        for yc in ys:
            if pl.add(F.desk(pl.name('desk'), x, yc, math.pi, rng, w=dw, d=0.6, panel=True), 0.1):
                seat_chairs(pl, rng, x, yc, [(x + 0.6, yc + dy, math.pi) for dy in (-0.3, 0.3)])
    pl.along_walls(lambda n, x, y, yaw: F.cabinet(n, x, y, yaw, rng), int(rng.integers(1, 4)), rng, 0.5)
    pl.scatter(lambda n, x, y, yaw: F.coat_rack(n, x, y, rng), int(rng.integers(0, 2)), rng, clearance=0.5)
    return sc


def lab(rng):
    W, H = rng.uniform(10, 16), rng.uniform(8, 14)
    sc = Scene('lab', (0, 0, W, H))
    shell(sc, W, H, rng, [(2, rng.uniform(0.3, 0.7), 1.2)])
    pl = Placer(sc)
    for ywall, yaw in ((0.12 + 0.375, HALF_PI), (H - 0.12 - 0.375, -HALF_PI)):
        x = 1.5
        while x < W - 1.5:
            ln = min(rng.uniform(2.5, 4.5), W - 1.0 - x)
            if ln > 1.2:
                pl.add(F.bench(pl.name('bench'), x + ln / 2, ywall, yaw, rng, ln), force=True)
            x += ln + rng.uniform(0.8, 2.0)
    for _ in range(int(rng.integers(1, 4))):
        for _ in range(30):
            ln = rng.uniform(2.5, 4.5)
            x, y = rng.uniform(2, W - 2), rng.uniform(2.5, H - 2.5)
            b = F.bench(pl.name('island'), x, y, HALF_PI, rng, ln, depth=1.4, solid=rng.random() < 0.7)
            if pl.add(b, 1.1):
                for k in range(int(rng.integers(1, 4))):
                    pl.add(F.stool(pl.name('stool'), x - ln / 2 + rng.uniform(0.3, ln - 0.3),
                                   y + rng.choice([-1, 1]) * rng.uniform(0.95, 1.2), rng), 0.05)
                break
    pl.along_walls(lambda n, x, y, yaw: F.cabinet(n, x, y, yaw, rng, height=1.95), int(rng.integers(1, 4)), rng, 0.5)
    pl.along_walls(lambda n, x, y, yaw: F.Obj(n, 'fume_hood', x, y, yaw,
                                              [F.box(0, 0, 0, 0.9, 1.6, 2.3, (0.8, 0.8, 0.85))]), 1, rng, 0.9)
    pl.scatter(lambda n, x, y, yaw: F.cart(n, x, y, yaw, rng), int(rng.integers(0, 3)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.stool(n, x, y, rng), int(rng.integers(1, 4)), rng, clearance=0.4)
    return sc


def library(rng):
    W, H = rng.uniform(16, 24), rng.uniform(12, 18)
    sc = Scene('library', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.6, 0.85), 2.0)])
    pl = Placer(sc)
    split = W * rng.uniform(0.45, 0.6)
    aisle = rng.uniform(1.2, 1.6)
    ln = rng.uniform(3, 5)
    for x in np.arange(1.0 + 0.3, split - 0.5, 0.6 + aisle):
        for y in np.arange(1.2 + ln / 2, H - 1.0 - ln / 2, ln + rng.uniform(1.4, 2.0)):
            pl.add(F.shelf(pl.name('stack'), x, y, 0.0, rng, length=ln, double=True), 0.1)
    pl.along_walls(lambda n, x, y, yaw: F.shelf(n, x, y, yaw, rng, length=rng.uniform(1.5, 3)),
                   int(rng.integers(3, 7)), rng, 0.4)
    for x in np.arange(split + 1.8, W - 1.5, rng.uniform(2.6, 3.2)):
        for y in np.arange(2.0, H - 1.8, rng.uniform(2.6, 3.2)):
            t = F.table_rect(pl.name('table'), x, y, 0.0, rng, sx=0.9, sy=1.8)
            if pl.add(t, 0.3):
                seat_chairs(pl, rng, x, y, [(x + s * 0.7, y + dy, math.pi if s > 0 else 0.0)
                                            for s in (-1, 1) for dy in (-0.5, 0.5)])
    pl.add(F.counter(pl.name('desk'), W - 2.0, 1.2, 0.0, rng, length=2.5), 0.3)
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(2, 5)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.sign_stand(n, x, y, yaw, rng), int(rng.integers(0, 2)), rng, clearance=0.6)
    return sc


def retail(rng):
    W, H = rng.uniform(16, 26), rng.uniform(12, 20)
    sc = Scene('retail', (0, 0, W, H))
    shell(sc, W, H, rng, [(0, rng.uniform(0.2, 0.4), 3.0), (0, rng.uniform(0.7, 0.85), 1.5)])
    pl = Placer(sc)
    front = rng.uniform(4, 6)
    aisle = rng.uniform(1.8, 2.2)
    ln = rng.uniform(5, 9)
    for x in np.arange(1.5, W - 1.0, 0.9 + aisle):
        for y in np.arange(front + ln / 2, H - 1.2 - ln / 2 + 0.01, ln + rng.uniform(1.8, 2.6)):
            pl.add(F.gondola(pl.name('gondola'), x, y, 0.0, rng, ln), 0.2)
    for i in range(int(rng.integers(2, 5))):
        pl.add(F.counter(pl.name('checkout'), W - 2.0 - i * 2.0, 2.0, 0.0, rng, length=1.8, depth=0.6), 0.2)
    area = (0.5, 0.5, W - 0.5, front)
    pl.scatter(lambda n, x, y, yaw: F.clothes_rack(n, x, y, yaw, rng), int(rng.integers(1, 4)), rng, area, 0.6)
    n_mq = int(rng.integers(1, 4))
    pl.scatter(lambda n, x, y, yaw: F.mannequin(n, x, y, yaw, rng), n_mq, rng, area, 0.6)
    pl.scatter(lambda n, x, y, yaw: F.sign_stand(n, x, y, yaw, rng), int(rng.integers(1, 3)), rng, clearance=0.6)
    pl.scatter(lambda n, x, y, yaw: F.plant(n, x, y, rng), int(rng.integers(1, 3)), rng, clearance=0.5)
    pl.scatter(lambda n, x, y, yaw: F.cart(n, x, y, yaw, rng), int(rng.integers(1, 4)), rng, clearance=0.5)
    return sc


# ------------------------------------------------------------- real maps
def _read_map(yaml_path):
    with open(yaml_path) as f:
        info = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), info['image'])).convert('L'))
    return info, img[::-1]  # row 0 = lowest y


def _rectangles(mask):
    """Greedy cover of a boolean mask by axis-aligned rectangles
    (row runs merged downwards): [(r0, c0, r1, c1)] inclusive-exclusive."""
    rects = []
    open_runs = {}
    for r in range(mask.shape[0] + 1):
        runs = set()
        if r < mask.shape[0]:
            row = np.concatenate([[False], mask[r], [False]])
            d = np.diff(row.astype(np.int8))
            starts, ends = np.where(d == 1)[0], np.where(d == -1)[0]
            runs = set(zip(starts.tolist(), ends.tolist()))
        nxt = {}
        for run, r0 in open_runs.items():
            if run in runs:
                nxt[run] = r0
            else:
                rects.append((r0, run[0], r, run[1]))
        for run in runs:
            if run not in nxt:
                nxt[run] = r
        open_runs = nxt
    return rects


def floor15(rng, data_dir):
    """The robot's real office floor (floor_15): occupied map cells extruded.

    Long components become 2.6 m walls; small ones furniture 0.75-1.1 m high
    (the map does not say which is which). The map is the real map as is.
    """
    yaml_path = os.path.join(data_dir, 'floor_15.yaml')
    info, img = _read_map(yaml_path)
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    occ = img < 100
    free = img > 250
    rows, cols = np.where(occ | free)
    sc = Scene('floor15', (ox + cols.min() * res - 0.5, oy + rows.min() * res - 0.5,
                           ox + (cols.max() + 1) * res + 0.5, oy + (rows.max() + 1) * res + 0.5))
    sc.fixed_map = yaml_path
    sc.free_from_map = True
    # Geometry on a 0.1 m grid (2 x 2 cells pooled), without specks of 1-2
    # cells (SLAM noise, much of it seen through windows): ~4x fewer boxes.
    # The map keeps them.
    labels, n = ndimage.label(occ, structure=np.ones((3, 3)))
    sizes = ndimage.sum(occ, labels, index=np.arange(1, n + 1))
    occ = np.isin(labels, 1 + np.where(sizes >= 3)[0])
    ny, nx = (occ.shape[0] + 1) // 2 * 2, (occ.shape[1] + 1) // 2 * 2
    padded = np.zeros((ny, nx), bool)
    padded[:occ.shape[0], :occ.shape[1]] = occ
    occ = padded.reshape(ny // 2, 2, nx // 2, 2).any(axis=(1, 3))
    res *= 2
    labels, n = ndimage.label(occ, structure=np.ones((3, 3)))
    boxes = ndimage.find_objects(labels)
    walls = []
    furn = []
    for i, sl in enumerate(boxes):
        comp = labels[sl] == i + 1
        ext = max(comp.shape) * res
        tall = ext > 2.0
        h = 2.6 if tall else float(rng.uniform(0.75, 1.1))
        col = F.WALL if tall else F.WOOD[rng.integers(len(F.WOOD))]
        for r0, c0, r1, c1 in _rectangles(comp):
            x = ox + (sl[1].start + (c0 + c1) / 2) * res
            y = oy + (sl[0].start + (r0 + r1) / 2) * res
            (walls if tall else furn).append(F.box(x, y, 0, (c1 - c0) * res, (r1 - r0) * res, h, col))
    sc.objects.append(F.Obj('map_walls', 'wall', 0.0, 0.0, 0.0, walls))
    sc.objects.append(F.Obj('map_furniture', 'furniture', 0.0, 0.0, 0.0, furn))
    sc.attrs['map_boxes'] = len(walls) + len(furn)
    _clutter_free_space(sc, rng, img, info, int(rng.integers(10, 25)))
    return sc


def _clutter_free_space(sc, rng, img, info, count):
    """Unmapped clutter (chairs, bins, plants, carts) in a fixed map's free space."""
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    free = ndimage.binary_erosion(img > 250, iterations=int(0.6 / res))
    rows, cols = np.where(free)
    if len(rows) == 0:
        return
    pl = Placer(sc, res=0.1)
    pl.n = 500
    makers = [lambda n, x, y, yaw: F.chair(n, x, y, yaw, rng),
              lambda n, x, y, yaw: F.bin_(n, x, y, rng),
              lambda n, x, y, yaw: F.plant(n, x, y, rng, mapped=False),
              lambda n, x, y, yaw: F.cart(n, x, y, yaw, rng),
              lambda n, x, y, yaw: F.coat_rack(n, x, y, rng),
              lambda n, x, y, yaw: F.sign_stand(n, x, y, yaw, rng)]
    for _ in range(count):
        for _ in range(30):
            i = rng.integers(len(rows))
            x, y = ox + (cols[i] + 0.5) * res, oy + (rows[i] + 0.5) * res
            make = makers[rng.integers(len(makers))]
            if pl.add(make(pl.name('clutter'), x, y, rng.uniform(-math.pi, math.pi)), 0.4):
                break


def _built_map(family, nav2_yaml, maps_dir, use_built):
    """The map build_map made with the simulated LiDAR, else the Nav2 map."""
    built = os.path.join(maps_dir, family, 'map.yaml') if maps_dir else None
    if use_built and built and os.path.exists(built):
        return built
    return nav2_yaml


def depot(rng, nav2_maps, maps_dir=None, use_built=True):
    """The Gazebo Fuel Depot (CC-BY 4.0), placed at x = +8 m so that the
    world frame is the Nav2 depot map's frame (that map was made with the
    TurtleBot spawned at x = -8: the model at the origin matched it best
    shifted by 8.02, 0.02 m, 0.3 deg). Its map is the one build_map made
    with the simulated LiDAR (94 % of the slice points on its walls, 83 %
    on the aligned Nav2 map's); the Nav2 map gives the building's extent."""
    nav2_yaml = os.path.join(nav2_maps, 'depot.yaml')
    info, img = _read_map(nav2_yaml)
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    sc = Scene('depot', (ox, oy, ox + img.shape[1] * res, oy + img.shape[0] * res))
    sc.fixed_map = _built_map('depot', nav2_yaml, maps_dir, use_built)
    sc.free_from_map = True
    sc.includes.append(
        '<include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot</uri>'
        '<name>depot</name><pose>8.0 0 0 0 0 0</pose>'
        '<experimental:params xmlns:experimental="http://sdformat.org/schemas/experimental">'
        '<visual element_id="Fan1::visual" action="remove"/>'
        '<visual element_id="Fan2::visual" action="remove"/>'
        '<visual element_id="main::ROOF_visual" action="remove"/>'
        '<visual element_id="main::FANS_visual" action="remove"/>'
        '</experimental:params></include>')
    sc.licenses.append('Depot: OpenRobotics, Gazebo Fuel, CC-BY 4.0')
    minfo, mimg = _read_map(sc.fixed_map)
    _clutter_free_space(sc, rng, mimg, minfo, int(rng.integers(4, 12)))
    return sc


def nav2_warehouse(rng, nav2_maps, maps_dir=None, use_built=True):
    """The Gazebo Fuel Warehouse. CC-BY-NC-ND 4.0 (shelves by MovAi also NC):
    needs a licence review before results are published. Experimental: the
    Nav2 warehouse map's frame was not checked against the model (the depot's
    was 8 m off); run build_map and look at the map before using it."""
    nav2_yaml = os.path.join(nav2_maps, 'warehouse.yaml')
    info, img = _read_map(nav2_yaml)
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    sc = Scene('nav2_warehouse', (ox, oy, ox + img.shape[1] * res, oy + img.shape[0] * res))
    sc.fixed_map = _built_map('nav2_warehouse', nav2_yaml, maps_dir, use_built)
    sc.free_from_map = True
    sc.includes.append(
        '<include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Warehouse</uri>'
        '<name>warehouse</name><pose>0 0 -0.09 0 0 0</pose></include>')
    sc.licenses.append('Warehouse: OpenRobotics, Gazebo Fuel, CC-BY-NC-ND 4.0 (review before publishing)')
    minfo, mimg = _read_map(sc.fixed_map)
    _clutter_free_space(sc, rng, mimg, minfo, int(rng.integers(4, 12)))
    return sc


def building(rng, entry, maps_dir):
    """An open (third-party) building from the manifest (buildings.py). Its
    map is the one build_map made by exploring it with the simulated LiDAR;
    people and the robot use that map's free space around the seed point."""
    reg = entry['region']
    sc = Scene('bld_' + entry['name'], (reg[0], reg[1], reg[2], reg[3]))
    sc.includes.append(entry['include_sdf'])
    sc.fixed_map = os.path.join(maps_dir, entry['name'], 'map.yaml')
    sc.free_from_map = True
    sc.licenses.append(f"{entry.get('title', entry['name'])}: {entry.get('license', 'licence not given')}. "
                       f"{entry.get('attribution', '')}")
    sc.attrs['seed_xy'] = tuple(entry['seed'])
    sc.attrs['resource_paths'] = list(entry.get('resource_paths', []))
    minfo, mimg = _read_map(sc.fixed_map)
    _clutter_free_space(sc, rng, mimg, minfo, int(rng.integers(3, 10)))
    return sc


GENERATED = {
    'open_office': open_office,
    'corridor': corridor,
    'lobby': lobby,
    'cafeteria': cafeteria,
    'warehouse': warehouse,
    'classroom': classroom,
    'lab': lab,
    'library': library,
    'retail': retail,
}
