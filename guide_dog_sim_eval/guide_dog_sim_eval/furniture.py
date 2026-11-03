"""Objects of the generated worlds, built from boxes, cylinders and spheres.

An object knows its parts in its own frame (x forward, z up from the floor),
whether the static map has it (`mapped`), where the map has it if it was
moved after mapping (`map_pose`), and whether people and the robot can pass
through it (`blocks`, e.g. not a high shelf above head height).

The map is built from a thin slice like the real one (floor_15 came from
/scan_loc, ~0.5-0.9 m above the floor), so a mapped object only appears in
the map where it has parts in that slice: low tables and boxes never do.
"""

import math
from dataclasses import dataclass, field

from . import sdf

MAP_SLICE = (0.5, 1.0)  # m above the floor, as the tracker's map match band
BLOCK_HEIGHT = 1.9  # parts starting below this block walking


@dataclass
class Part:
    shape: str  # box, cyl, sphere
    pos: tuple  # centre (x, y, z) in the object frame
    size: tuple  # box (sx, sy, sz); cyl (r, h); sphere (r,)
    rgb: tuple
    yaw: float = 0.0  # boxes only, about the part's centre

    def z_range(self):
        z = self.pos[2]
        if self.shape == 'box':
            return z - self.size[2] / 2, z + self.size[2] / 2
        if self.shape == 'cyl':
            return z - self.size[1] / 2, z + self.size[1] / 2
        return z - self.size[0], z + self.size[0]


@dataclass
class Obj:
    name: str
    kind: str
    x: float
    y: float
    yaw: float
    parts: list
    mapped: bool = True
    blocks: bool = True
    map_pose: tuple = None  # (x, y, yaw) in the map if moved after mapping
    person_like: bool = False  # person-sized distractor (plant, coat rack, ...)
    extra: dict = field(default_factory=dict)
    # A Gazebo Fuel model instead of parts: its URI, and its bounding box's
    # centre and bottom in the model frame (parts then hold just that box)
    uri: str = None
    origin_offset: tuple = (0.0, 0.0, 0.0)

    def footprints(self, pose=None, zmin=-1.0, zmax=99.0):
        """World footprints of the parts overlapping zmin-zmax."""
        x, y, yaw = pose if pose is not None else (self.x, self.y, self.yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for p in self.parts:
            z0, z1 = p.z_range()
            if z1 < zmin or z0 > zmax:
                continue
            px, py = x + c * p.pos[0] - s * p.pos[1], y + s * p.pos[0] + c * p.pos[1]
            if p.shape == 'box':
                out.append(('box', px, py, yaw + p.yaw, p.size[0], p.size[1]))
            else:
                out.append(('circle', px, py, p.size[0]))
        return out

    def map_footprints(self):
        pose = self.map_pose if self.map_pose is not None else None
        return self.footprints(pose, *MAP_SLICE)

    def block_footprints(self):
        return self.footprints(None, -1.0, BLOCK_HEIGHT)

    def radius(self):
        r = 0.0
        for p in self.parts:
            ext = math.hypot(p.size[0], p.size[1]) / 2 if p.shape == 'box' else p.size[0]
            r = max(r, math.hypot(p.pos[0], p.pos[1]) + ext)
        return r

    def to_sdf(self, pose=None):
        x, y, yaw = pose if pose is not None else (self.x, self.y, self.yaw)
        if self.uri:
            cx, cy, min_z = self.origin_offset
            c, s = math.cos(yaw), math.sin(yaw)
            return sdf.include(self.uri, self.name, (x - c * cx + s * cy, y - s * cx - c * cy, -min_z, yaw))
        vis = []
        for i, p in enumerate(self.parts):
            if p.shape == 'box':
                vis.append(sdf.box_visual(f'v{i}', p.size, (*p.pos, 0, 0, p.yaw), p.rgb))
            elif p.shape == 'cyl':
                vis.append(sdf.cylinder_visual(f'v{i}', p.size[0], p.size[1], p.pos, p.rgb))
            else:
                vis.append(sdf.sphere_visual(f'v{i}', p.size[0], p.pos, p.rgb))
        return sdf.static_model(self.name, (x, y, yaw), vis)


def box(x, y, z0, sx, sy, sz, rgb, yaw=0.0):
    """A box part by its bottom height."""
    return Part('box', (x, y, z0 + sz / 2), (sx, sy, sz), rgb, yaw)


def cyl(x, y, z0, r, h, rgb):
    return Part('cyl', (x, y, z0 + h / 2), (r, h), rgb)


def sphere(x, y, z, r, rgb):
    return Part('sphere', (x, y, z), (r,), rgb)


# ---- Colours ----
WALL = (0.92, 0.91, 0.88)
WOOD = [(0.55, 0.40, 0.25), (0.70, 0.55, 0.38), (0.45, 0.32, 0.22), (0.85, 0.82, 0.76)]
METAL = [(0.35, 0.36, 0.40), (0.6, 0.6, 0.62), (0.2, 0.2, 0.22)]
FABRIC = [(0.2, 0.25, 0.45), (0.45, 0.15, 0.15), (0.25, 0.4, 0.3), (0.3, 0.3, 0.32), (0.6, 0.5, 0.3)]
GREEN = (0.2, 0.45, 0.2)
SHIRTS = [(0.15, 0.25, 0.6), (0.7, 0.15, 0.15), (0.9, 0.9, 0.9), (0.1, 0.1, 0.1), (0.2, 0.5, 0.3),
          (0.8, 0.6, 0.1), (0.5, 0.3, 0.6), (0.4, 0.6, 0.8)]
TROUSERS = [(0.12, 0.14, 0.25), (0.1, 0.1, 0.1), (0.35, 0.3, 0.25), (0.25, 0.25, 0.3), (0.6, 0.55, 0.45)]
SKIN = [(0.95, 0.8, 0.65), (0.8, 0.6, 0.45), (0.55, 0.38, 0.25), (0.35, 0.25, 0.18)]


# ---- Builders: each returns an Obj at (x, y, yaw) ----
def wall(name, x0, y0, x1, y1, thickness=0.15, height=2.8, rgb=WALL):
    length = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    return Obj(name, 'wall', (x0 + x1) / 2, (y0 + y1) / 2, yaw,
               [box(0, 0, 0, length + thickness, thickness, height, rgb)])


def pillar(name, x, y, rng, round_=None, size=None):
    round_ = rng.random() < 0.5 if round_ is None else round_
    if round_:
        r = size or rng.uniform(0.2, 0.35)
        parts = [cyl(0, 0, 0, r, 2.8, WALL)]
    else:
        s = size or rng.uniform(0.4, 0.6)
        parts = [box(0, 0, 0, s, s, 2.8, WALL)]
    return Obj(name, 'pillar', x, y, 0.0, parts)


def desk(name, x, y, yaw, rng, w=None, d=None, panel=None):
    w = w or rng.choice([1.2, 1.4, 1.6])
    d = d or rng.choice([0.7, 0.8])
    h = rng.uniform(0.72, 0.76)
    col = WOOD[rng.integers(len(WOOD))]
    leg = METAL[rng.integers(len(METAL))]
    parts = [box(0, 0, h - 0.03, d, w, 0.03, col)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box(sx * (d / 2 - 0.04), sy * (w / 2 - 0.04), 0, 0.05, 0.05, h - 0.03, leg))
    if panel if panel is not None else rng.random() < 0.5:
        parts.append(box(-d / 2 + 0.03, 0, 0.3, 0.02, w - 0.1, h - 0.33, col))
    if rng.random() < 0.6:  # monitor
        parts.append(box(-d / 4, rng.uniform(-w / 4, w / 4), h, 0.05, 0.55, 0.38, METAL[2]))
    return Obj(name, 'desk', x, y, yaw, parts)


def chair(name, x, y, yaw, rng, mapped=False):
    col = FABRIC[rng.integers(len(FABRIC))]
    parts = [cyl(0, 0, 0.0, 0.3, 0.05, METAL[2]),
             cyl(0, 0, 0.05, 0.03, 0.38, METAL[0]),
             box(0, 0, 0.43, 0.46, 0.46, 0.07, col),
             box(-0.22, 0, 0.5, 0.06, 0.44, rng.uniform(0.4, 0.55), col)]
    return Obj(name, 'chair', x, y, yaw, parts, mapped=mapped)


def simple_chair(name, x, y, yaw, rng, mapped=False):
    col = WOOD[rng.integers(len(WOOD))]
    parts = [box(0, 0, 0.42, 0.42, 0.42, 0.04, col), box(-0.19, 0, 0.46, 0.04, 0.42, 0.4, col)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box(sx * 0.18, sy * 0.18, 0, 0.035, 0.035, 0.42, col))
    return Obj(name, 'chair', x, y, yaw, parts, mapped=mapped)


def table_rect(name, x, y, yaw, rng, sx=None, sy=None, h=None, mapped=True):
    sx = sx or rng.choice([0.8, 0.9, 1.2])
    sy = sy or rng.choice([0.8, 1.2, 1.6])
    h = h or rng.uniform(0.72, 0.76)
    col = WOOD[rng.integers(len(WOOD))]
    parts = [box(0, 0, h - 0.03, sx, sy, 0.03, col)]
    for ix in (-1, 1):
        for iy in (-1, 1):
            parts.append(box(ix * (sx / 2 - 0.05), iy * (sy / 2 - 0.05), 0, 0.05, 0.05, h - 0.03, METAL[0]))
    return Obj(name, 'table', x, y, yaw, parts, mapped=mapped)


def table_round(name, x, y, rng, r=None, h=None, mapped=True):
    r = r or rng.uniform(0.4, 0.6)
    h = h or rng.uniform(0.72, 0.76)
    col = WOOD[rng.integers(len(WOOD))]
    parts = [cyl(0, 0, h - 0.03, r, 0.03, col), cyl(0, 0, 0.03, 0.05, h - 0.06, METAL[0]),
             cyl(0, 0, 0, 0.25, 0.03, METAL[0])]
    return Obj(name, 'table', x, y, 0.0, parts, mapped=mapped)


def low_table(name, x, y, yaw, rng):
    col = WOOD[rng.integers(len(WOOD))]
    sx, sy = rng.uniform(0.5, 0.7), rng.uniform(0.9, 1.3)
    return Obj(name, 'low_table', x, y, yaw, [box(0, 0, 0, sx, sy, 0.42, col)])


def sofa(name, x, y, yaw, rng, length=None):
    length = length or rng.uniform(1.6, 2.4)
    col = FABRIC[rng.integers(len(FABRIC))]
    parts = [box(0, 0, 0, 0.85, length, 0.42, col),
             box(-0.32, 0, 0.42, 0.2, length, 0.4, col),
             box(0, length / 2 - 0.1, 0.42, 0.85, 0.2, 0.2, col),
             box(0, -length / 2 + 0.1, 0.42, 0.85, 0.2, 0.2, col)]
    return Obj(name, 'sofa', x, y, yaw, parts)


def shelf(name, x, y, yaw, rng, length=None, depth=None, height=None, double=False):
    """Book or storage shelf, back panel along -x (double-sided: none)."""
    length = length or rng.uniform(0.9, 2.0)
    depth = depth or (0.6 if double else rng.uniform(0.35, 0.45))
    height = height or rng.uniform(1.8, 2.2)
    col = WOOD[rng.integers(len(WOOD))]
    parts = [box(0, -length / 2 + 0.01, 0, depth, 0.02, height, col),
             box(0, length / 2 - 0.01, 0, depth, 0.02, height, col)]
    if double:
        parts.append(box(0, 0, 0, 0.02, length, height, col))
    else:
        parts.append(box(-depth / 2 + 0.01, 0, 0, 0.02, length, height, col))
    levels = int(height / 0.38)
    for i in range(levels + 1):
        z = min(i * 0.38, height - 0.02)
        parts.append(box(0, 0, z, depth, length, 0.02, col))
        if i < levels:
            # Contents: books or boxes filling part of the board
            v = -length / 2 + 0.05
            while v < length / 2 - 0.15:
                w = rng.uniform(0.15, 0.5)
                if rng.random() < 0.75 and v + w < length / 2 - 0.03:
                    parts.append(box(0, v + w / 2, z + 0.02, depth * rng.uniform(0.6, 0.95), w,
                                     rng.uniform(0.18, 0.32), FABRIC[rng.integers(len(FABRIC))]))
                v += w + rng.uniform(0.0, 0.2)
    return Obj(name, 'shelf', x, y, yaw, parts)


def rack(name, x, y, yaw, rng, length, depth=1.1, height=None):
    """Warehouse pallet rack along y: uprights, beams, pallet loads."""
    height = height or rng.uniform(3.0, 4.5)
    bays = max(1, int(round(length / 2.7)))
    bay = length / bays
    orange, blue = (0.85, 0.45, 0.1), (0.15, 0.3, 0.6)
    parts = []
    for i in range(bays + 1):
        yy = -length / 2 + i * bay
        for sx in (-1, 1):
            parts.append(box(sx * (depth / 2 - 0.04), yy, 0, 0.08, 0.08, height, blue))
    levels = [0.0] + [lv for lv in (1.5, 3.0) if lv < height - 0.6]
    for lv in levels[1:]:
        for sx in (-1, 1):
            parts.append(box(sx * (depth / 2 - 0.04), 0, lv - 0.12, 0.06, length, 0.12, orange))
    for lv in levels:
        for i in range(bays):
            for k in range(2):
                if rng.random() < 0.3:
                    continue  # empty slot
                yy = -length / 2 + i * bay + (k + 0.5) * bay / 2
                h = rng.uniform(0.5, 1.2)
                parts.append(box(0, yy, lv, depth * 0.9, bay / 2 - 0.15, 0.14, WOOD[1]))
                parts.append(box(0, yy, lv + 0.14, depth * rng.uniform(0.7, 0.9), bay / 2 - 0.2,
                                 h, (0.75, 0.6, 0.4)))
    return Obj(name, 'rack', x, y, yaw, parts)


def counter(name, x, y, yaw, rng, length=None, depth=0.7, height=None):
    length = length or rng.uniform(2.0, 4.0)
    height = height or rng.uniform(0.95, 1.1)
    col = WOOD[rng.integers(len(WOOD))]
    return Obj(name, 'counter', x, y, yaw, [box(0, 0, 0, depth, length, height, col)])


def cabinet(name, x, y, yaw, rng, height=None):
    height = height or rng.choice([0.75, 1.1, 1.9])
    col = METAL[rng.integers(len(METAL))]
    return Obj(name, 'cabinet', x, y, yaw, [box(0, 0, 0, 0.5, rng.uniform(0.8, 1.2), height, col)])


def plant(name, x, y, rng, mapped=None):
    """Potted plant: often the size of a person (a classic false positive)."""
    top = rng.uniform(0.9, 1.8)
    r = rng.uniform(0.25, 0.42)
    parts = [cyl(0, 0, 0, rng.uniform(0.17, 0.25), 0.4, (0.5, 0.35, 0.3)),
             cyl(0, 0, 0.4, 0.03, max(0.05, top - 0.4 - r), (0.3, 0.25, 0.15)),
             sphere(0, 0, top - r, r, GREEN)]
    mapped = rng.random() < 0.5 if mapped is None else mapped
    return Obj(name, 'plant', x, y, 0.0, parts, mapped=mapped, person_like=top > 1.2)


def coat_rack(name, x, y, rng):
    parts = [cyl(0, 0, 0, 0.25, 0.03, METAL[2]), cyl(0, 0, 0.03, 0.025, 1.75, METAL[2])]
    if rng.random() < 0.7:  # coats hanging
        parts.append(cyl(0.12, 0, 0.9, 0.12, 0.8, FABRIC[rng.integers(len(FABRIC))]))
        parts.append(cyl(-0.1, 0.05, 1.0, 0.11, 0.7, FABRIC[rng.integers(len(FABRIC))]))
    return Obj(name, 'coat_rack', x, y, rng.uniform(-math.pi, math.pi), parts,
               mapped=False, person_like=True)


def sign_stand(name, x, y, yaw, rng):
    parts = [box(0, 0, 0, 0.4, 0.5, 0.03, METAL[2]), box(0, 0, 0.03, 0.03, 0.03, 1.0, METAL[2]),
             box(0, 0, 1.0, 0.03, 0.6, 0.8, (0.9, 0.9, 0.95))]
    return Obj(name, 'sign', x, y, yaw, parts, mapped=False, person_like=True)


def bin_(name, x, y, rng):
    return Obj(name, 'bin', x, y, 0.0, [cyl(0, 0, 0, rng.uniform(0.15, 0.22), rng.uniform(0.5, 0.75),
                                             METAL[rng.integers(len(METAL))])], mapped=False)


def water_cooler(name, x, y, yaw, rng):
    parts = [box(0, 0, 0, 0.32, 0.32, 1.0, (0.9, 0.9, 0.9)), cyl(0, 0, 1.0, 0.13, 0.42, (0.6, 0.75, 0.9))]
    return Obj(name, 'water_cooler', x, y, yaw, parts, mapped=rng.random() < 0.5, person_like=True)


def printer(name, x, y, yaw, rng):
    return Obj(name, 'printer', x, y, yaw, [box(0, 0, 0, 0.6, 0.65, rng.uniform(0.9, 1.25), (0.85, 0.85, 0.85))])


def cart(name, x, y, yaw, rng):
    col = METAL[rng.integers(len(METAL))]
    parts = [box(0, 0, 0.15, 0.6, 1.0, 0.04, col), box(0, 0, 0.75, 0.6, 1.0, 0.04, col),
             box(0, -0.5, 0.15, 0.6, 0.03, 0.9, col)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box(sx * 0.27, sy * 0.47, 0.05, 0.03, 0.03, 0.75, col))
    if rng.random() < 0.6:
        parts.append(box(0, 0, 0.19, 0.5, 0.8, rng.uniform(0.2, 0.5), (0.75, 0.6, 0.4)))
    return Obj(name, 'cart', x, y, yaw, parts, mapped=False)


def pallet_stack(name, x, y, yaw, rng):
    h = rng.uniform(0.15, 1.7)
    parts = [box(0, 0, 0, 1.2, 1.0, 0.14, WOOD[1])]
    if h > 0.2:
        parts.append(box(0, 0, 0.14, rng.uniform(0.9, 1.2), rng.uniform(0.8, 1.0), h - 0.14, (0.75, 0.6, 0.4)))
    return Obj(name, 'pallet', x, y, yaw, parts, mapped=rng.random() < 0.3)


def bench(name, x, y, yaw, rng, length, depth=0.75, height=0.9, solid=True):
    """Lab bench: cupboards below a worktop."""
    col = (0.85, 0.85, 0.82)
    if solid:
        parts = [box(0, 0, 0, depth, length, height, col)]
    else:
        parts = [box(0, 0, height - 0.04, depth, length, 0.04, col)]
        for sy in (-1, 1):
            parts.append(box(0, sy * (length / 2 - 0.05), 0, depth, 0.05, height - 0.04, col))
    return Obj(name, 'bench', x, y, yaw, parts)


def stool(name, x, y, rng):
    return Obj(name, 'stool', x, y, 0.0, [cyl(0, 0, 0, 0.17, 0.65, METAL[rng.integers(len(METAL))])],
               mapped=False)


def whiteboard(name, x, y, yaw, rng):
    parts = [box(0, 0, 0.8, 0.04, 1.8, 1.1, (0.97, 0.97, 0.97)),
             box(0, -0.85, 0, 0.5, 0.04, 0.8, METAL[0]), box(0, 0.85, 0, 0.5, 0.04, 0.8, METAL[0])]
    return Obj(name, 'whiteboard', x, y, yaw, parts, mapped=rng.random() < 0.5, person_like=True)


def partition(name, x, y, yaw, length, rng, height=None):
    height = height or rng.uniform(1.1, 1.6)
    col = FABRIC[rng.integers(len(FABRIC))]
    return Obj(name, 'partition', x, y, yaw, [box(0, 0, 0.02, 0.05, length, height, col)])


def gondola(name, x, y, yaw, rng, length, height=None):
    """Retail double-sided shelf."""
    height = height or rng.uniform(1.35, 1.7)
    col = (0.9, 0.9, 0.9)
    parts = [box(0, 0, 0, 0.9, length, 0.12, col), box(0, 0, 0.12, 0.05, length, height - 0.12, col)]
    for lv in (0.5, 0.9, 1.3):
        if lv < height - 0.1:
            for sx in (-1, 1):
                parts.append(box(sx * 0.22, 0, lv, 0.4, length, 0.02, col))
                parts.append(box(sx * 0.22, 0, lv + 0.02, 0.35, length * rng.uniform(0.6, 0.95),
                                 rng.uniform(0.15, 0.3), FABRIC[rng.integers(len(FABRIC))]))
    return Obj(name, 'gondola', x, y, yaw, parts)


def clothes_rack(name, x, y, yaw, rng):
    """Garments hang 0.7-1.5 m: little below the hips, like a person's legs."""
    col = METAL[2]
    parts = [box(0, -0.6, 0, 0.45, 0.04, 0.03, col), box(0, 0.6, 0, 0.45, 0.04, 0.03, col),
             box(0, -0.6, 0.03, 0.03, 0.03, 1.5, col), box(0, 0.6, 0.03, 0.03, 0.03, 1.5, col),
             box(0, 0, 1.5, 0.03, 1.25, 0.03, col),
             box(0, 0, rng.uniform(0.6, 0.9), 0.45, 1.1, 0.8, FABRIC[rng.integers(len(FABRIC))])]
    return Obj(name, 'clothes_rack', x, y, yaw, parts, mapped=False, person_like=True)


def person_params(rng, child=False):
    """Body measurements of one person (m)."""
    height = rng.normal(1.70, 0.09) if not child else rng.uniform(1.15, 1.45)
    height = float(min(max(height, 1.5 if not child else 1.1), 1.95))
    return dict(
        height=height,
        hip_height=0.53 * height,
        hip_half_width=rng.uniform(0.08, 0.11),
        leg_radius=rng.uniform(0.06, 0.08),
        torso_width=rng.uniform(0.34, 0.44) * height / 1.7,
        torso_depth=rng.uniform(0.2, 0.3),
        shoulder_height=0.82 * height,
        head_radius=0.095 * height / 1.7 + 0.005,
        shirt=SHIRTS[rng.integers(len(SHIRTS))],
        trousers=TROUSERS[rng.integers(len(TROUSERS))],
        skin=SKIN[rng.integers(len(SKIN))],
    )


def mannequin(name, x, y, yaw, rng):
    """A static person-shaped display: a hard negative (retail only)."""
    p = person_params(rng)
    hip, sh = p['hip_height'], p['shoulder_height']
    tl = sh - hip + 0.08
    parts = [cyl(0, 0, 0, 0.2, 0.03, METAL[2]),
             cyl(0, 0.09, 0.03, 0.065, hip - 0.03, p['trousers']),
             cyl(0, -0.09, 0.03, 0.065, hip - 0.03, p['trousers']),
             box(0, 0, hip - 0.08, p['torso_depth'], p['torso_width'], tl, p['shirt']),
             sphere(0, 0, sh + 0.06 + p['head_radius'], p['head_radius'], (0.9, 0.9, 0.9))]
    return Obj(name, 'mannequin', x, y, yaw, parts, mapped=False, person_like=True)


# ---- Gazebo Fuel models instead of shapes ----
# Our kinds and the catalogue kinds that can stand in for them
FUEL_KINDS = {
    'chair': ('office_chair', 'chair'),
    'desk': ('desk', 'office_desk_drawers'),
    'table': ('round_table', 'table'),
    'low_table': ('coffee_table',),
    'sofa': ('sofa', 'armchair'),
    'shelf': ('bookshelf', 'shelf'),
    'counter': ('counter', 'kitchen_unit'),
    'cabinet': ('cabinet', 'fridge', 'vending_machine', 'kitchen_unit'),
    'bin': ('trash_bin',),
    'cart': ('cart',),
    'pallet': ('pallet', 'cardboard_boxes', 'barrel'),
    'sign': ('sign',),
}
# Movable objects may come out larger than the shape they replace (chairs
# up to 0.9 m across); fixed furniture must fit its place
GROW = {'chair': 1.6, 'bin': 1.5, 'cart': 1.4, 'sign': 1.6,
        'desk': 1.25, 'sofa': 1.25, 'table': 1.25, 'shelf': 1.25, 'cabinet': 1.25, 'counter': 1.25}
_FRONT_YAW = {'+x': 0.0, '-x': math.pi, '+y': -math.pi / 2, '-y': math.pi / 2}


def load_catalog(path):
    """Usable entries of a Fuel furniture catalogue, grouped by catalogue kind."""
    import yaml
    with open(path) as f:
        entries = yaml.safe_load(f) or []
    by_kind = {}
    for e in entries:
        if not e.get('loads_ok', True) or not e.get('size') or min(e['size']) <= 0:
            continue
        by_kind.setdefault(str(e['kind']), []).append(e)
    return by_kind


def _local_extent(obj):
    """Footprint size of an object along its own x and y."""
    xs, ys = [], []
    for p in obj.parts:
        if p.shape == 'box':
            c, s = abs(math.cos(p.yaw)), abs(math.sin(p.yaw))
            hx, hy = c * p.size[0] / 2 + s * p.size[1] / 2, s * p.size[0] / 2 + c * p.size[1] / 2
        else:
            hx = hy = p.size[0]
        xs += [p.pos[0] - hx, p.pos[0] + hx]
        ys += [p.pos[1] - hy, p.pos[1] + hy]
    return (max(xs) - min(xs), max(ys) - min(ys)) if xs else (0.0, 0.0)


def fuelize(objects, catalog, rng, probability=0.9, grow=1.1, shrink=0.5):  # noqa: C901
    """Replaces objects by catalogue models of the same kind that fit their
    footprint (at most `grow` larger, at least `shrink` as large, in the
    object's own frame, with the model turned to face the same way).
    Returns the number replaced; objects with no fitting model keep their
    shapes."""
    n = 0
    for i, o in enumerate(objects):
        kinds = FUEL_KINDS.get(o.kind)
        if not kinds or o.uri or rng.random() > probability:
            continue
        lx, ly = _local_extent(o)
        g = GROW.get(o.kind, grow)
        fits = []
        for k in kinds:
            for e in catalog.get(k, []):
                front = _FRONT_YAW.get(e.get('front') or '', None)
                # No known front: any quarter turn that fits
                turns = [front] if front is not None else [0.0, math.pi / 2, math.pi, -math.pi / 2]
                for turn in turns:
                    sx, sy = e['size'][0], e['size'][1]
                    if abs(math.sin(turn)) > 0.5:
                        sx, sy = sy, sx  # model x/y along the object's y/x
                    if sx <= lx * g and sy <= ly * g and max(sx, sy) >= shrink * max(lx, ly):
                        fits.append((e, turn))
        if not fits:
            continue
        e, turn = fits[int(rng.integers(len(fits)))]
        cx, cy = (e.get('center_offset') or [0.0, 0.0])[:2]
        sx, sy, sz = e['size']
        yaw = o.yaw + turn
        objects[i] = Obj(o.name, o.kind, o.x, o.y, yaw, [box(0, 0, 0, sx, sy, sz, (0.5, 0.5, 0.5))],
                         mapped=o.mapped, blocks=o.blocks, map_pose=o.map_pose,
                         person_like=bool(e.get('person_like')) or o.person_like,
                         extra=dict(o.extra, fuel=e['uri'], license=e.get('license'),
                                    attribution=e.get('attribution')),
                         uri=e['uri'], origin_offset=(cx, cy, e.get('min_z', 0.0)))
        if o.map_pose is not None:
            mx, my, myaw = o.map_pose
            objects[i].map_pose = (mx, my, myaw + turn)
        n += 1
    return n
