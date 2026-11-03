#!/usr/bin/python3 -I
"""Minimal Open-RMF .building.yaml -> gz-sim model (our own code; it does not
run rmf_building_map_tools). Reference level only: walls become 0.1 m thick,
2.5 m high box visuals (the generator's defaults), furniture becomes
<include>s of local Fuel model copies, with the generator's transform
(reference_image: y flipped, scale = mean measurement distance / pixel
length). Doors, lifts, floors and robots/people/outdoor props are left out.

usage: rmf2sdf.py BUILDING.yaml OUT_MODELS_DIR MODEL_NAME [--models-dir DIR]
Writes OUT_MODELS_DIR/MODEL_NAME/{model.config,model.sdf} and prints the
walls' bounding box.
"""
import argparse
import math
import os
import re
import sys
from xml.sax.saxutils import escape

import yaml

DROP = re.compile(r'(Standing person|Visitor|Patient|Nurse$|Scrubs|OpScrubs|Teleport|MiR100|Coke|Pine Tree|'
                  r'Oak tree|Playground|SUV|Ambulance|Lamp Post|^OpenRobotics/Gazebo$|Construction Cone|Sesto|'
                  r'Magni|TinyRobot|DeliveryRobot)')
WALL_H, WALL_T = 2.5, 0.1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('building')
    ap.add_argument('out')
    ap.add_argument('name')
    ap.add_argument('--models-dir', required=True, help='local Fuel copies (dir names = model:// names)')
    a = ap.parse_args()
    y = yaml.safe_load(open(a.building))
    cs = y.get('coordinate_system', 'reference_image')
    flip = -1.0 if cs == 'reference_image' else 1.0
    ref = y.get('reference_level_name') or next(iter(y['levels']))
    L = y['levels'][ref]
    elev = float(L.get('elevation', 0.0))
    V = [(float(v[0]), float(v[1]) * flip) for v in L['vertices']]
    scale = 1.0
    if cs == 'reference_image':
        s = []
        for m in L.get('measurements', []):
            (x1, y1), (x2, y2) = V[m[0]], V[m[1]]
            s.append(float(m[2]['distance'][1]) / math.hypot(x2 - x1, y2 - y1))
        scale = sum(s) / len(s)
    P = [(x * scale, yy * scale) for x, yy in V]
    vis = []
    xs, ys = [], []
    for i, w in enumerate(L.get('walls', [])):
        (x1, y1), (x2, y2) = P[w[0]], P[w[1]]
        ln = math.hypot(x2 - x1, y2 - y1)
        if ln < 1e-3:
            continue
        xs += [x1, x2]
        ys += [y1, y2]
        cx, cy, yaw = (x1 + x2) / 2, (y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1)
        vis.append(f'<visual name="wall_{i}"><pose>{cx:.4f} {cy:.4f} {elev + WALL_H / 2:.4f} 0 0 {yaw:.5f}</pose>'
                   f'<geometry><box><size>{ln + WALL_T:.4f} {WALL_T} {WALL_H}</size></box></geometry>'
                   f'<material><ambient>0.85 0.85 0.82 1</ambient><diffuse>0.85 0.85 0.82 1</diffuse></material></visual>')
    inc, missing, dropped, names = [], set(), 0, set()
    local = {d.lower(): d for d in os.listdir(a.models_dir)}
    for m in L.get('models', []):
        mn = m['model_name']
        if DROP.search(mn):
            dropped += 1
            continue
        short = mn.split('/')[-1]
        d = local.get(short.lower()) or local.get(short.replace(' ', '_').lower())
        if d is None:
            missing.add(mn)
            continue
        x, yy = float(m['x']) * scale, float(m['y']) * flip * scale
        z = float(m.get('z', 0.0)) + elev
        nm = re.sub(r'[^A-Za-z0-9_]', '_', str(m.get('name') or short))
        base, k = nm, 1
        while nm in names:
            k += 1
            nm = f'{base}_{k}'
        names.add(nm)
        inc.append(f'<include><uri>model://{escape(d)}</uri><name>{nm}</name>'
                   f'<pose>{x:.4f} {yy:.4f} {z:.4f} 0 0 {float(m["yaw"]):.5f}</pose><static>true</static></include>')
    md = os.path.join(a.out, a.name)
    os.makedirs(md, exist_ok=True)
    with open(os.path.join(md, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{a.name}</name><version>1.0</version>'
                f'<sdf version="1.9">model.sdf</sdf><description>Generated from {os.path.basename(a.building)} '
                f'(level {ref}) by rmf2sdf.py</description></model>\n')
    with open(os.path.join(md, 'model.sdf'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<!-- Generated from {os.path.basename(a.building)} level {ref} by rmf2sdf.py'
                f' (scale {scale:.6f} m/px) -->\n<sdf version="1.9"><model name="{a.name}"><static>true</static>\n'
                f'<link name="walls">\n' + '\n'.join(vis) + '\n</link>\n' + '\n'.join(inc) + '\n</model></sdf>\n')
    print(f'{a.name}: level {ref} scale {scale:.5f} m/px, {len(vis)} walls, {len(inc)} models, '
          f'{dropped} dropped (people/robots/outdoor), missing {sorted(missing)}')
    print(f'walls bbox [{min(xs):.2f}, {min(ys):.2f}, {max(xs):.2f}, {max(ys):.2f}] '
          f'size {max(xs) - min(xs):.1f} x {max(ys) - min(ys):.1f}')


if __name__ == '__main__':
    main()
