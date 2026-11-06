"""Helpers shared by the world generators (make_<world>_world.py).

Maps: load a map, measure clearance, fit invisible box collisions to it.
Actors: scripted loops of walking (and standing) legs, checked against the map.
"""
import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage
from scipy.spatial import ConvexHull

STEP = 2.0   # m between waypoints on a straight (constant speed through the spline)
TURN = 1.0   # s to turn on the spot at a corner


def load_map(path):
    """(occupied, free, origin, resolution); arrays with row 0 at the map's bottom."""
    with open(path) as f:
        info = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(os.path.dirname(path), info['image'])))[::-1]
    occ = 1.0 - img.astype(float) / 255.0 > info['occupied_thresh']
    free = 1.0 - img.astype(float) / 255.0 < info['free_thresh']
    return occ, free, np.array(info['origin'][:2], float), float(info['resolution'])


def clearance(occ, origin, res, x, y):
    ys, xs = np.nonzero(occ)
    return float(np.hypot(origin[0] + (xs + 0.5) * res - x, origin[1] + (ys + 0.5) * res - y).min())


def min_area_rect(pts):
    """(cx, cy, yaw, length, width) of the smallest rectangle around 2D points."""
    if len(pts) < 3 or np.ptp(pts[:, 0]) < 1e-6 or np.ptp(pts[:, 1]) < 1e-6:
        lo, hi = pts.min(0), pts.max(0)
        c = (lo + hi) / 2
        return c[0], c[1], 0.0, hi[0] - lo[0], hi[1] - lo[1]
    hull = pts[ConvexHull(pts).vertices]
    best = None
    for a, b in zip(hull, np.roll(hull, -1, 0)):
        th = math.atan2(b[1] - a[1], b[0] - a[0])
        r = np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])
        q = hull @ r.T
        lo, hi = q.min(0), q.max(0)
        area = np.prod(hi - lo)
        if best is None or area < best[0]:
            c = r.T @ ((lo + hi) / 2)
            best = (area, c[0], c[1], th, hi[0] - lo[0], hi[1] - lo[1])
    return best[1:]


def hall_box_collisions(occ, free, origin, res, wall_t=0.3, wall_edge=0.15, margin=0.03):
    """For a single rectangular hall: wall boxes just outside its free space, and
    one rotated box per obstacle more than wall_edge inside the wall lines."""
    lab, n = ndimage.label(free)
    hall = lab == (np.argmax(np.bincount(lab.ravel())[1:]) + 1)
    ys, xs = np.nonzero(hall)
    x0, x1 = origin[0] + xs.min() * res, origin[0] + (xs.max() + 1) * res
    y0, y1 = origin[1] + ys.min() * res, origin[1] + (ys.max() + 1) * res
    boxes = [('wall_west', x0 - wall_t / 2, (y0 + y1) / 2, 0.0, wall_t, y1 - y0 + 2 * wall_t, 3.0),
             ('wall_east', x1 + wall_t / 2, (y0 + y1) / 2, 0.0, wall_t, y1 - y0 + 2 * wall_t, 3.0),
             ('wall_south', (x0 + x1) / 2, y0 - wall_t / 2, 0.0, x1 - x0, wall_t, 3.0),
             ('wall_north', (x0 + x1) / 2, y1 + wall_t / 2, 0.0, x1 - x0, wall_t, 3.0)]
    e = wall_edge
    cy, cx = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
    wx, wy = origin[0] + (cx + 0.5) * res, origin[1] + (cy + 0.5) * res
    inside = occ & (wx > x0 + e) & (wx < x1 - e) & (wy > y0 + e) & (wy < y1 - e)
    lab, n = ndimage.label(ndimage.binary_dilation(inside, iterations=1), structure=np.ones((3, 3)))
    for k in range(1, n + 1):
        sel = (lab == k) & inside
        if sel.sum() < 2:
            continue
        pts = np.column_stack((wx[sel], wy[sel]))
        # each cell is a res x res square: use its corners so the box covers it
        corners = np.concatenate([pts + [dx, dy] for dx in (-res / 2, res / 2) for dy in (-res / 2, res / 2)])
        bx, by, yaw, lx, ly = min_area_rect(corners)
        boxes.append((f'obstacle_{len(boxes) - 3:02d}', bx, by, yaw, lx + 2 * margin, ly + 2 * margin, 2.0))
    return boxes, (x0, y0, x1, y1)


def in_box(b, x, y, margin=0.0):
    _, bx, by, yaw, lx, ly, _ = b
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = c * (x - bx) + s * (y - by), -s * (x - bx) + c * (y - by)
    return abs(u) < lx / 2 + margin and abs(v) < ly / 2 + margin


def boxes_sdf(boxes):
    return '\n'.join(f'        <collision name="{n}"><pose>{bx:.3f} {by:.3f} {sz / 2:.2f} 0 0 {yaw:.4f}</pose>'
                     f'<geometry><box><size>{lx:.3f} {ly:.3f} {sz:.2f}</size></box></geometry></collision>'
                     for n, bx, by, yaw, lx, ly, sz in boxes)


def waypoints(corners, closed, speed, z):
    """Waypoints along the corners: a closed loop, or there and back. Turns on the
    spot at corners and, before the loop restarts, back to the first heading.
    Returns [(t, x, y, z, yaw)]."""
    pts = list(corners) + ([corners[0]] if closed else list(reversed(corners[:-1])))
    out = _open_path(pts, speed, z, None)
    t, yaw = out[-1][0], out[-1][4]
    first = out[0][4]
    if abs(math.remainder(first - yaw, 2 * math.pi)) > 1e-3:
        out.append((t + TURN, pts[0][0], pts[0][1], z, first))
    return out


def _wps_sdf(wps, indent='          '):
    return '\n'.join(f'{indent}<waypoint><time>{t:.2f}</time><pose>{x:.2f} {y:.2f} {zz:.2f} 0 0 {yaw:.4f}</pose></waypoint>'
                     for t, x, y, zz, yaw in wps)


def actor_sdf(name, mesh, z, speed, closed, corners, what, root_motion=False):
    """An actor walking a loop (closed) or there and back, with one walk animation."""
    wps = waypoints(corners, closed, speed, z)
    interp = '<interpolate_x>true</interpolate_x>' if root_motion else ''
    return f'''    <!-- {name}: {what}; {speed} m/s, {len(wps)} waypoints, {wps[-1][0]:.0f} s per cycle -->
    <actor name="{name}">
      <skin><filename>{mesh}</filename><scale>1.0</scale></skin>
      <animation name="walk"><filename>{mesh}</filename><scale>1.0</scale>{interp}</animation>
      <script>
        <loop>true</loop>
        <delay_start>0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walk">
{_wps_sdf(wps)}
        </trajectory>
      </script>
    </actor>'''


def actor_legs_sdf(name, skin, animations, legs, what):
    """An actor whose loop is a list of legs: ('walk', [points], speed) walks through
    the points (turning on the spot), ('stand', seconds, yaw) stands still with the
    stand animation. animations: {type: (file, z, interpolate_x)}. The loop must end
    where it starts."""
    trajs, yaw, total = [], None, 0.0
    for i, leg in enumerate(legs):
        if leg[0] == 'walk':
            _, pts, speed = leg
            wps = _open_path(pts, speed, animations['walk'][1], yaw)
            yaw = wps[-1][4]
            trajs.append(('walk', wps))
        else:
            _, seconds, face = leg
            z = animations['stand'][1]
            x, y = trajs[-1][1][-1][1:3] if trajs else legs[-1][1][-1]
            wps = [(0.0, x, y, z, yaw if face is None else face)]
            if face is not None and yaw is not None and abs(math.remainder(face - yaw, 2 * math.pi)) > 1e-3:
                wps = [(0.0, x, y, z, yaw), (TURN, x, y, z, face)]
            wps.append((wps[-1][0] + seconds, x, y, z, wps[-1][4]))
            yaw = wps[-1][4]
            trajs.append(('stand', wps))
        total += trajs[-1][1][-1][0]
    # turn on the spot back to the first heading before the loop restarts
    first, (kind, last) = trajs[0][1][0][4], trajs[-1]
    t, x, y, z, yaw = last[-1]
    if abs(math.remainder(first - yaw, 2 * math.pi)) > 1e-3:
        last.append((t + TURN, x, y, z, first))
        total += TURN
    anims ='\n'.join(f'      <animation name="{k}"><filename>{f}</filename><scale>1.0</scale>'
                      f'{"<interpolate_x>true</interpolate_x>" if ix else ""}</animation>'
                      for k, (f, _, ix) in animations.items())
    tr = '\n'.join(f'''        <trajectory id="{i}" type="{kind}">
{_wps_sdf(w)}
        </trajectory>''' for i, (kind, w) in enumerate(trajs))
    return f'''    <!-- {name}: {what}; {sum(len(w) for _, w in trajs)} waypoints, {total:.0f} s per cycle -->
    <actor name="{name}">
      <skin><filename>{skin}</filename><scale>1.0</scale></skin>
{anims}
      <script>
        <loop>true</loop>
        <delay_start>0</delay_start>
        <auto_start>true</auto_start>
{tr}
      </script>
    </actor>'''


def _open_path(pts, speed, z, yaw):
    """Waypoints from pts[0] through each point, turning on the spot, times from 0."""
    t = 0.0
    if yaw is None:
        yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    out = [(t, pts[0][0], pts[0][1], z, yaw)]
    for a, b in zip(pts, pts[1:]):
        new = math.atan2(b[1] - a[1], b[0] - a[0])
        if abs(math.remainder(new - yaw, 2 * math.pi)) > 1e-3:
            t += TURN
            out.append((t, a[0], a[1], z, new))
            yaw = new
        n = max(1, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / STEP)))
        for k in range(1, n + 1):
            t += math.hypot(b[0] - a[0], b[1] - a[1]) / n / speed
            out.append((t, a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, z, yaw))
    return out


def _pose_matrix(text, degrees=False):
    v = [float(x) for x in (text or '0 0 0 0 0 0').split()]
    v += [0.0] * (6 - len(v))
    r, p, y = (math.radians(a) for a in v[3:]) if degrees else v[3:]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = v[:3]
    return m


def _pose_text(m):
    pitch = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    roll = math.atan2(m[2, 1], m[2, 2])
    yaw = math.atan2(m[1, 0], m[0, 0])
    return f'{m[0, 3]:.4f} {m[1, 3]:.4f} {m[2, 3]:.4f} {roll:.5f} {pitch:.5f} {yaw:.5f}'


def _pose_of(el):
    p = el.find('pose')
    return _pose_matrix(p.text if p is not None else None, p is not None and p.get('degrees') == 'true')


def model_collisions(model_sdf_path):
    """[(link::collision id, pose matrix in the model frame, <collision> element)] of a model.sdf."""
    import xml.etree.ElementTree as ET
    root = ET.parse(model_sdf_path).getroot()
    model = root.find('model') if root.tag == 'sdf' else root
    out = []
    for link in model.findall('link'):
        lp = _pose_of(link)
        for c in link.findall('collision'):
            out.append((f'{link.get("name")}::{c.get("name")}', lp @ _pose_of(c), c))
    return out


def merged_collisions(includes, parent_pose, model_sdf_of):
    """One link's worth of <collision> elements made from the collisions of included
    models (in the world frame), and per include the experimental:params that remove
    the model's own collisions. Shapes of one link are never tested against each other,
    so many static models stay cheap; as separate models gz-sim tested them pairwise.
    includes: [(name, uri, pose text)]; parent_pose: the parent model's pose text."""
    import xml.etree.ElementTree as ET
    parent = _pose_matrix(parent_pose)
    cols, removes = [], {}
    for name, uri, pose in includes:
        ids = []
        for cid, m, c in model_collisions(model_sdf_of(uri)):
            ids.append(cid)
            el = ET.Element('collision', name=f'{name}__{cid.replace("::", "__")}')
            ET.SubElement(el, 'pose').text = _pose_text(parent @ _pose_matrix(pose) @ m)
            for child in c:
                if child.tag in ('geometry', 'surface'):
                    el.append(child)
            cols.append('        ' + ET.tostring(el, encoding='unicode').replace('\n', ' '))
        removes[name] = ids
    return '\n'.join(cols), removes


def remove_params(ids):
    if not ids:
        return ''
    return ('<experimental:params xmlns:experimental="http://sdformat.org/schemas/experimental">'
            + ''.join(f'<collision element_id="{i}" action="remove"/>' for i in ids) + '</experimental:params>')


def path_points(pts, closed, n=40):
    pts = list(pts) + ([pts[0]] if closed else [])
    return [(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
            for a, b in zip(pts, pts[1:]) for f in np.linspace(0, 1, n)]


def check_path(name, line, occ, origin, res, boxes=(), min_clear=0.55, box_margin=0.3):
    worst = min(clearance(occ, origin, res, x, y) for x, y in line)
    hit = [b[0] for b in boxes if any(in_box(b, x, y, box_margin) for x, y in line)]
    print(f'{name}: nearest mapped obstacle {worst:.2f} m'
          + (f', collision boxes within {box_margin} m: {hit or "none"}' if boxes else ''))
    assert worst > min_clear and not hit, name

def _cells_to_runs_boxes(keep, origin, res, height, margin, prefix, start=0):
    open_runs, rects = {}, []
    for r in range(keep.shape[0] + 1):
        runs = set()
        if r < keep.shape[0]:
            row = np.concatenate(([False], keep[r], [False]))
            d = np.diff(row.astype(int))
            runs = set(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0]))
        for run in list(open_runs):
            if run not in runs:
                rects.append((open_runs.pop(run), r, run[0], run[1]))
        for run in runs:
            open_runs.setdefault(run, r)
    out = []
    for r0, r1, c0, c1 in rects:
        x0, x1 = origin[0] + c0 * res, origin[0] + c1 * res
        y0, y1 = origin[1] + r0 * res, origin[1] + r1 * res
        out.append((f'{prefix}{start + len(out):04d}', (x0 + x1) / 2, (y0 + y1) / 2, 0.0,
                    x1 - x0 + 2 * margin, y1 - y0 + 2 * margin, height))
    return out


def map_box_collisions(occ, origin, res, height=2.0, margin=0.02, min_cells=3, close=2, fill=0.6, walls=True):
    """Boxes covering the map's occupied cells, for buildings of many rooms. Gaps up to
    `close` cells are filled (furniture mapped as a hatch of legs and edges becomes
    solid) and specks of fewer than min_cells cells dropped. Straight walls (diagonal
    ones too) found by a Hough transform are one rotated box each. Of the rest, a
    component that fills at least `fill` of its smallest enclosing rectangle (a piece
    of furniture) is that one rotated box; others are runs of cells merged row by row."""
    if close:
        occ = occ | ndimage.binary_closing(occ, structure=np.ones((3, 3)), iterations=close)
    cy, cx = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
    boxes = _wall_segment_boxes(occ, origin, res, height, margin) if walls else []
    covered = np.zeros_like(occ)
    for b in boxes:
        covered |= _cells_in_box(b, cx, cy, origin, res)
    rest = occ & ~covered
    lab, n = ndimage.label(rest, structure=np.ones((3, 3)))
    for k, sl in enumerate(ndimage.find_objects(lab), start=1):
        sel = lab[sl] == k
        cells = int(sel.sum())
        if cells < min_cells:
            continue
        xs = origin[0] + (cx[sl][sel] + 0.5) * res
        ys = origin[1] + (cy[sl][sel] + 0.5) * res
        pts = np.column_stack((xs, ys))
        corners = np.concatenate([pts + [dx, dy] for dx in (-res / 2, res / 2) for dy in (-res / 2, res / 2)])
        bx, by, yaw, lx, ly = min_area_rect(corners)
        if cells * res * res >= fill * lx * ly:
            boxes.append((f'box_{len(boxes):04d}', bx, by, yaw, lx + 2 * margin, ly + 2 * margin, height))
        else:
            sub = np.zeros_like(occ)
            sub[sl] = sel
            boxes += _cells_to_runs_boxes(sub, origin, res, height, margin, 'box_', len(boxes))
    return boxes

def _cells_in_box(b, cx, cy, origin, res):
    _, bx, by, yaw, lx, ly, _ = b
    x = origin[0] + (cx + 0.5) * res - bx
    y = origin[1] + (cy + 0.5) * res - by
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.abs(c * x + s * y) <= lx / 2) & (np.abs(-s * x + c * y) <= ly / 2)


def _wall_segment_boxes(occ, origin, res, height, margin, min_len=0.6, half_width=0.12):
    """One rotated box per straight run of wall: Hough segments, longest first, each
    covering the occupied cells within half_width of it that no longer segment took."""
    import cv2
    lines = cv2.HoughLinesP((occ * 255).astype(np.uint8), 1, np.pi / 360, threshold=int(min_len / res),
                            minLineLength=int(min_len / res), maxLineGap=int(0.15 / res))
    if lines is None:
        return []
    rows, cols = np.nonzero(occ)
    taken = np.zeros(len(rows), bool)
    w = half_width / res
    boxes = []
    for x1, y1, x2, y2 in sorted(lines[:, 0, :].astype(float), key=lambda l: -math.hypot(l[2] - l[0], l[3] - l[1])):
        length = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / length, (y2 - y1) / length
        px, py = cols + 0.5 - x1, rows + 0.5 - y1
        along = px * ux + py * uy
        across = -px * uy + py * ux
        sel = ~taken & (np.abs(across) <= w) & (along >= -w) & (along <= length + w)
        if sel.sum() < 0.8 * length:
            continue
        taken |= sel
        a0, a1 = along[sel].min() - 0.5, along[sel].max() + 0.5
        c0, c1 = across[sel].min() - 0.5, across[sel].max() + 0.5
        mx = x1 + ux * (a0 + a1) / 2 - uy * (c0 + c1) / 2
        my = y1 + uy * (a0 + a1) / 2 + ux * (c0 + c1) / 2
        boxes.append((f'wall_{len(boxes):04d}', origin[0] + mx * res, origin[1] + my * res, math.atan2(uy, ux),
                      (a1 - a0) * res + 2 * margin, (c1 - c0) * res + 2 * margin, height))
    return boxes
