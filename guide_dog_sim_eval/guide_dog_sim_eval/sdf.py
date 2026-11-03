"""SDF text for the evaluation worlds (gz-sim 8, SDF 1.9).

Everything is kinematic: the TrajectoryMover system sets the poses of the
people and the LiDAR rig, and the world has no Physics system. Links have no
collisions; the GPU LiDAR renders visuals only.
"""

from xml.sax.saxutils import escape

# The real robot (guide_dog_tracking config): base_link ~0.30 m above the
# floor, Hesai XT16 at x +0.2, z +0.12 from base_link
BASE_HEIGHT = 0.30
LIDAR_XYZ = (0.2, 0.0, 0.12)
LIDAR_FRAME = 'hesai_lidar'


def _pose(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return f'<pose>{x:.4f} {y:.4f} {z:.4f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>'


def _material(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>'
            f'<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>')


def box_visual(name, size, pose, rgb):
    sx, sy, sz = size
    return (f'<visual name="{name}">{_pose(*pose)}<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}'
            f'</size></box></geometry>{_material(rgb)}</visual>')


def cylinder_visual(name, radius, length, pose, rgb):
    return (f'<visual name="{name}">{_pose(*pose)}<geometry><cylinder><radius>{radius:.4f}</radius>'
            f'<length>{length:.4f}</length></cylinder></geometry>{_material(rgb)}</visual>')


def sphere_visual(name, radius, pose, rgb):
    return (f'<visual name="{name}">{_pose(*pose)}<geometry><sphere><radius>{radius:.4f}</radius>'
            f'</sphere></geometry>{_material(rgb)}</visual>')


def static_model(name, pose, visuals):
    """A static model from visual snippets (x, y, yaw pose on the floor)."""
    x, y, yaw = pose
    return (f'<model name="{escape(name)}"><static>true</static>{_pose(x, y, 0, 0, 0, yaw)}'
            f'<link name="link">{"".join(visuals)}</link></model>')


def moving_model(name, visuals, pose=(0.0, 0.0, 0.0)):
    """A model the TrajectoryMover moves: not static, no gravity."""
    x, y, z = pose
    return (f'<model name="{escape(name)}">{_pose(x, y, z)}<link name="link">'
            f'<gravity>false</gravity>{"".join(visuals)}</link></model>')


def person_models(name, p, pose=(0.0, 0.0)):
    """A person as three moving models: body (torso, arms, head) and two legs.

    p: dict with hip_height, hip_half_width, leg_radius, torso_width,
    torso_depth, shoulder_height, head_radius, shirt, trousers, skin (rgb).
    The body model's origin is on the floor under the person's centre; each
    leg's origin is its hip. Returns (sdf, walker_row) where walker_row is
    (body, leg_left, leg_right, hip_height, hip_half_width).
    """
    hip = p['hip_height']
    sh = p['shoulder_height']
    tw, td = p['torso_width'], p['torso_depth']
    torso_len = sh - hip + 0.08
    arm_r = 0.045
    arm_len = sh - (hip - 0.05)
    head_r = p['head_radius']
    body = [
        box_visual('torso', (td, tw, torso_len), (0, 0, hip - 0.08 + torso_len / 2), p['shirt']),
        cylinder_visual('arm_l', arm_r, arm_len, (0, tw / 2 + arm_r, sh - arm_len / 2), p['shirt']),
        cylinder_visual('arm_r', arm_r, arm_len, (0, -tw / 2 - arm_r, sh - arm_len / 2), p['shirt']),
        cylinder_visual('neck', 0.05, 0.08, (0, 0, sh + 0.04), p['skin']),
        sphere_visual('head', head_r, (0.01, 0, sh + 0.06 + head_r), p['skin']),
    ]
    out = [moving_model(name, body, (pose[0], pose[1], 0.0))]
    legs = []
    for side, sign in (('l', 1.0), ('r', -1.0)):
        leg = f'{name}__leg_{side}'
        legs.append(leg)
        out.append(moving_model(
            leg,
            [cylinder_visual('leg', p['leg_radius'], hip, (0, 0, -hip / 2), p['trousers']),
             box_visual('foot', (0.24, 0.1, 0.07), (0.05, 0, -hip + 0.035), (0.15, 0.15, 0.15))],
            (pose[0], pose[1] + sign * p['hip_half_width'], hip)))
    return ''.join(out), (name, legs[0], legs[1], hip, p['hip_half_width'])


def seated_person_model(name, pose, p):
    """A seated person on a chair the caller places (top ~1.2-1.35 m). A
    moving model like the others: its single path row puts it in place."""
    seat = 0.46
    tw, td = p['torso_width'], p['torso_depth']
    torso_len = p['shoulder_height'] - p['hip_height'] + 0.08
    head_r = p['head_radius']
    vis = [
        box_visual('torso', (td, tw, torso_len), (-0.05, 0, seat + torso_len / 2), p['shirt']),
        box_visual('thighs', (0.45, tw * 0.9, 0.14), (0.15, 0, seat + 0.07), p['trousers']),
        box_visual('shins', (0.12, tw * 0.9, seat), (0.36, 0, seat / 2), p['trousers']),
        sphere_visual('head', head_r, (-0.04, 0, seat + torso_len + 0.06 + head_r), p['skin']),
    ]
    return moving_model(name, vis, (pose[0], pose[1], 0.0))


def rig_model(name='go2_rig', samples=1800, rings=16, fov_deg=15.0, min_range=0.3,
              max_range=30.0, noise_std=0.02, rate=10.0, topic='lidar'):
    """The LiDAR rig: a Go2-sized body and a Hesai XT16-like gpu_lidar.

    The model origin is base_link (put the path's z at BASE_HEIGHT). The
    LiDAR sees the body's own legs and head, as on the real robot; the
    tracker's body box removes them.
    """
    lx, ly, lz = LIDAR_XYZ
    grey, dark = (0.55, 0.55, 0.58), (0.2, 0.2, 0.22)
    vis = [box_visual('trunk', (0.38, 0.19, 0.11), (0, 0, 0), grey),
           box_visual('head', (0.12, 0.17, 0.09), (0.25, 0, 0.02), dark),
           cylinder_visual('lidar_body', 0.05, 0.07, (lx, ly, lz - 0.02), dark)]
    for i, (fx, fy) in enumerate(((0.19, 0.12), (0.19, -0.12), (-0.19, 0.12), (-0.19, -0.12))):
        vis.append(cylinder_visual(f'leg{i}', 0.025, BASE_HEIGHT, (fx, fy, -BASE_HEIGHT / 2), dark))
    fov = fov_deg * 3.141592653589793 / 180.0
    sensor = f'''<sensor name="xt16" type="gpu_lidar">{_pose(lx, ly, lz)}
  <topic>{topic}</topic><gz_frame_id>{LIDAR_FRAME}</gz_frame_id>
  <update_rate>{rate}</update_rate><always_on>true</always_on><visualize>false</visualize>
  <lidar>
    <scan>
      <horizontal><samples>{samples}</samples><resolution>1</resolution>
        <min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle></horizontal>
      <vertical><samples>{rings}</samples><resolution>1</resolution>
        <min_angle>{-fov:.6f}</min_angle><max_angle>{fov:.6f}</max_angle></vertical>
    </scan>
    <range><min>{min_range}</min><max>{max_range}</max><resolution>0.01</resolution></range>
    <noise><type>gaussian</type><mean>0</mean><stddev>{noise_std}</stddev></noise>
  </lidar>
</sensor>'''
    return (f'<model name="{name}">{_pose(0, 0, BASE_HEIGHT)}<link name="base_link">'
            f'<gravity>false</gravity>{"".join(vis)}{sensor}</link></model>')


def include(uri, name, pose=(0.0, 0.0, 0.0, 0.0), static=True):
    """<include> of a Fuel or local model; pose (x, y, z, yaw)."""
    x, y, z, yaw = pose
    return (f'<include><uri>{escape(uri)}</uri><name>{escape(name)}</name>'
            f'{_pose(x, y, z, 0, 0, yaw)}<static>{"true" if static else "false"}</static></include>')


def world(name, body, paths_csv, walkers_csv=None, step=0.01, rtf=1.0, render_engine='ogre2',
          ambient=(0.6, 0.6, 0.6)):
    """The whole world file around `body` (models and includes)."""
    walkers = f'<walkers>{escape(walkers_csv)}</walkers>' if walkers_csv else ''
    a = ' '.join(f'{v:.2f}' for v in ambient)
    return f'''<?xml version="1.0"?>
<!-- Generated by guide_dog_sim_eval; do not edit -->
<sdf version="1.9">
<world name="{escape(name)}">
  <physics name="kinematic" type="ignored">
    <max_step_size>{step}</max_step_size>
    <real_time_factor>{rtf}</real_time_factor>
  </physics>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>{render_engine}</render_engine>
  </plugin>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="guide_dog_trajectory_mover" name="guide_dog_sim_eval::TrajectoryMover">
    <paths>{escape(paths_csv)}</paths>{walkers}
  </plugin>
  <scene><ambient>{a} 1</ambient><background>0.8 0.85 0.9 1</background><grid>false</grid></scene>
  <light type="directional" name="sun">
    <cast_shadows>false</cast_shadows>{_pose(0, 0, 20, 0.3, 0.2, 0)}
    <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular>
    <direction>-0.4 0.2 -0.9</direction>
  </light>
  <model name="ground"><static>true</static><link name="link">
    <visual name="floor"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
      {_material((0.7, 0.68, 0.64))}</visual>
  </link></model>
{body}
</world>
</sdf>
'''
