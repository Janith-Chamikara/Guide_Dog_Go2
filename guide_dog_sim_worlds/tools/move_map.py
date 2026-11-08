"""Moves a map with its building: the map's point (CX, CY) becomes the origin, and the map
turns by TURN degrees (a multiple of 90), so that a point p of the old map is
R(-TURN) (p - (CX, CY)) in the new one. Writes the map in place (image and yaml).

  python3 tools/move_map.py maps/<world>.yaml CX CY TURN

Use it when a building is moved by the same transform in its world: the map stays exactly
what the LiDAR saw, without rebuilding it. Each new cell takes the old cell under its
centre, which for a turn of a multiple of 90 deg is exactly one old cell.
"""
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image

path, cx, cy, turn = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
if turn % 90:
    sys.exit('TURN must be a multiple of 90')
with open(path) as f:
    text = f.read()
info = yaml.safe_load(text)
img_path = os.path.join(os.path.dirname(path), info['image'])
old = np.array(Image.open(img_path))
H, W = old.shape
r = float(info['resolution'])
ox, oy = info['origin'][:2]
phi = math.radians(turn)
c, s = round(math.cos(phi)), round(math.sin(phi))


def to_new(x, y):
    dx, dy = x - cx, y - cy
    return c * dx + s * dy, -s * dx + c * dy


corners = [to_new(ox + i * W * r, oy + j * H * r) for i in (0, 1) for j in (0, 1)]
nox, noy = min(p[0] for p in corners), min(p[1] for p in corners)
nW = int(round((max(p[0] for p in corners) - nox) / r))
nH = int(round((max(p[1] for p in corners) - noy) / r))
new = np.empty((nH, nW), old.dtype)
for jr in range(nH):                       # image row jr; row 0 is the top (largest y)
    qy = noy + (nH - 1 - jr + 0.5) * r
    qx = nox + (np.arange(nW) + 0.5) * r
    px, py = cx + c * qx - s * qy, cy + s * qx + c * qy
    i_old = np.floor((px - ox) / r).astype(int)
    j_old = H - 1 - np.floor((py - oy) / r).astype(int)
    new[jr] = old[j_old, i_old]
for v in (0, 254):
    a, b = int((old == v).sum()), int((new == v).sum())
    if a != b:
        sys.exit(f'cells of value {v}: {a} before, {b} after')
Image.fromarray(new).save(img_path)
info['origin'] = [round(nox, 3), round(noy, 3), 0.0]
header = ''.join(line + '\n' for line in text.splitlines() if line.startswith('#'))
with open(path, 'w') as f:
    f.write(header + f'# Moved with its building: the old point ({cx:g}, {cy:g}) is the origin, turned {turn} deg '
            f'(tools/move_map.py)\n')
    yaml.safe_dump(info, f, sort_keys=False)
print(f'{path}: {W}x{H} -> {nW}x{nH} cells, origin ({nox:.3f}, {noy:.3f})')
