"""The Go2's own visuals, from unitree_go2_description, for the LiDAR rig.

The worlds have no physics, so the robot cannot stand on its joints: the
description's links are posed once, standing (hip 0, knee back, the trunk at
sdf.BASE_HEIGHT), and every link's visual goes into the rig's one link. The
meshes are the description's (trunk, hips, thighs, calves, feet, the L1 on
the head, the VLP-16 puck at the LiDAR mount, the D455), referenced by
absolute path in the installed share directory.
"""

import functools
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

THIGH = 0.213  # m, unitree_go2_description const.xacro (thigh_length = calf_length)
FOOT_RADIUS = 0.02


def stand_angles(base_height):
    """(hip, thigh, knee) with the feet under the hips and the trunk at base_height."""
    a = math.acos(min(1.0, (base_height - FOOT_RADIUS) / (2.0 * THIGH)))
    return 0.0, a, -2.0 * a


@functools.lru_cache(maxsize=1)
def urdf():
    """The description's URDF (xacro run once on the installed package)."""
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('unitree_go2_description')
    out = subprocess.run(['xacro', os.path.join(share, 'urdf', 'unitree_go2_robot.xacro')],
                         capture_output=True, text=True, check=True)
    return out.stdout


def _rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF / SDF fixed-axis roll, pitch, yaw: R = Rz(y) Ry(p) Rx(r)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rot(axis, angle):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def _origin(el):
    o = el.find('origin') if el is not None else None
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    T = np.eye(4)
    T[:3, :3] = _rot(rpy)
    T[:3, 3] = xyz
    return T


def _rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])
    return math.atan2(-R[1, 2], R[1, 1]), p, 0.0


def link_poses(base_height):
    """{link: 4x4 pose in base_link} with the legs standing."""
    root = ET.fromstring(urdf())
    hip, thigh, knee = stand_angles(base_height)
    angle = {'hip': hip, 'upper_leg': thigh, 'lower_leg': knee}
    children = {}
    for j in root.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)
    poses = {'base_link': np.eye(4)}
    todo = ['base_link']
    while todo:
        parent = todo.pop()
        for j in children.get(parent, []):
            T = poses[parent] @ _origin(j)
            if j.get('type') in ('revolute', 'continuous'):
                part = j.get('name').split('_', 1)[1].rsplit('_joint', 1)[0]  # rf_upper_leg_joint -> upper_leg
                R = np.eye(4)
                R[:3, :3] = _axis_rot([float(v) for v in j.find('axis').get('xyz').split()], angle.get(part, 0.0))
                T = T @ R
            child = j.find('child').get('link')
            poses[child] = T
            todo.append(child)
    return poses


def visuals(base_height):
    """SDF <visual> elements of every link with a mesh or shape, in base_link."""
    root = ET.fromstring(urdf())
    poses = link_poses(base_height)
    out = []
    for link in root.findall('link'):
        name = link.get('name')
        if name not in poses:
            continue
        for i, v in enumerate(link.findall('visual')):
            g = v.find('geometry')
            if g is None or len(g) == 0:
                continue
            shape = g[0]
            if shape.tag == 'mesh':
                uri = shape.get('filename', '')
                path = uri[len('file://'):] if uri.startswith('file://') else uri
                if not os.path.isabs(path) or not os.path.exists(path):
                    continue  # a mesh from a package that is not installed
                scale = shape.get('scale', '1 1 1')
                geo = f'<mesh><uri>{path}</uri><scale>{scale}</scale></mesh>'
            elif shape.tag == 'box':
                geo = f'<box><size>{shape.get("size")}</size></box>'
            elif shape.tag == 'cylinder':
                geo = f'<cylinder><radius>{shape.get("radius")}</radius><length>{shape.get("length")}</length></cylinder>'
            elif shape.tag == 'sphere':
                if float(shape.get('radius')) < 0.005:
                    continue  # frame markers
                geo = f'<sphere><radius>{shape.get("radius")}</radius></sphere>'
            else:
                continue
            T = poses[name] @ _origin(v)
            r, p, y = _rpy(T[:3, :3])
            mat = ''
            m = v.find('material/color')
            if shape.tag != 'mesh' and m is not None:
                rgba = m.get('rgba')
                mat = f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>'
            out.append(f'<visual name="{name}_{i}"><pose>{T[0, 3]:.5f} {T[1, 3]:.5f} {T[2, 3]:.5f} '
                       f'{r:.5f} {p:.5f} {y:.5f}</pose><geometry>{geo}</geometry>{mat}</visual>')
    return out
