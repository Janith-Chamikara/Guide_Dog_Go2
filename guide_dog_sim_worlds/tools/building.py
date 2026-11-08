"""Worlds made from a third-party building world (AWS RoboMaker style): its model
includes, placed by a parent pose, with every collision merged into one link, and the
robot spawning at the origin facing +x (slam.launch.py). Also the mission's person
(Sophie) and the check that guide_dog_mission's hardcoded points fit a world."""
import math
import os
import re
import subprocess
import sys

from worldgen import (_pose_matrix, _pose_text, actor_legs_sdf, check_path, clearance, load_map,
                      merged_collisions, model_collisions, path_points, remove_params)

FUEL_OR = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models'
FUEL_CACHE = os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/openrobotics/models')


def _norm_pose(text):
    return ' '.join(f'{float(v):.6g}' for v in text.split())


def world_includes(path, uri_of, skip=(), people=()):
    """The world's model includes as (name, uri, pose text), in either layout:
    <model name="N"><include><uri>..</uri><pose>..</pose></include></model> or
    <model name='N'><static>..</static><include><uri>..</uri></include><pose>..</pose></model>.
    uri_of(model) gives the URI to use; people get names person_*."""
    with open(path) as f:
        text = re.sub(r'<!--.*?-->', '', f.read(), flags=re.S)
    out = []
    for m in re.finditer(r'<model name=["\']([^"\']+)["\']>(.*?)</model>', text, re.S):
        name, body = m.group(1), m.group(2)
        inc = re.search(r'<include>(.*?)</include>', body, re.S)
        if not inc:
            continue
        model = re.search(r'<uri>model://([^<]+)</uri>', inc.group(1)).group(1).strip()
        if model in skip:
            continue
        ip = re.search(r'<pose[^>]*>([^<]+)</pose>', inc.group(1))
        wp = re.search(r'<pose[^>]*>([^<]+)</pose>', body[:inc.start()] + body[inc.end():])
        if ip and wp:
            pose = _pose_text(_pose_matrix(wp.group(1)) @ _pose_matrix(ip.group(1)))
        else:
            pose = _norm_pose((ip or wp).group(1)) if (ip or wp) else '0 0 0 0 0 0'
        if model in people:
            name = 'person_' + name
        out.append((name, uri_of(model), pose))
    return out


def fuel_uri_of(local_prefixes, versions):
    """uri_of() for worlds whose own models start with local_prefixes (found through the
    resource path) and whose other models are OpenRobotics Fuel models at pinned versions."""
    def uri_of(model):
        if model.startswith(tuple(local_prefixes)):
            return f'model://{model}'
        if model in versions:
            return f'{FUEL_OR}/{model}/{versions[model]}'
        raise SystemExit(f'{model}: not a local model and not in the pinned Fuel versions')
    return uri_of


def model_sdf_finder(local_models_dir):
    """model.sdf of an include: the local models folder's, or Gazebo's Fuel cache
    (downloaded if missing)."""
    def find(uri):
        if uri.startswith('model://'):
            return os.path.join(local_models_dir, uri[8:], 'model.sdf')
        name, ver = uri.rstrip('/').split('/')[-2:]
        path = os.path.join(FUEL_CACHE, name.lower(), ver, 'model.sdf')
        if not os.path.exists(path):
            subprocess.run(['gz', 'fuel', 'download', '-u', uri], check=True)
        return path
    return find


def check_walkers(map_yaml, walkers, min_clear=0.55):
    occ, _, origin, res = load_map(map_yaml)
    for name, _, _, legs, _ in walkers:
        pts = [p for leg in legs if leg[0] == 'walk' for p in leg[1]]
        check_path(name, path_points(pts, False), occ, origin, res, min_clear=min_clear)
    print(f'spawn clearance {clearance(occ, origin, res, 0.0, 0.0):.2f} m')


def world_head(header):
    """The world's start: header comment, plugins, physics, scene and sun."""
    return f'''<?xml version="1.0"?>
<!--
{header}
-->
<sdf version="1.9">
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.62 0.72 0.82 1</background>
      <shadows>1</shadows>
    </scene>
    <light name="sun" type="directional">
      <cast_shadows>1</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.85 0.85 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.25 -0.9</direction>
    </light>
'''


def building_world(header, label, source, parent, incs, model_sdf_of, extra='',
                   ground_z=-0.1, floor_models=(), walkers=()):
    """The world SDF. parent: (x, y, yaw) of the building; label names its two models
    (<label> and <label>_collision); source names the world it comes from. The ground
    plane is at ground_z. floor_models: includes (by name) whose collisions are removed
    but not merged, for floors whose collision is a flat sheet the ground plane replaces
    (on a sheet without thickness the Go2's feet went through it as it stood up).
    walkers: actors walking scripted legs (worldgen.actor_legs_sdf), none by default."""
    bx, by, byaw = parent
    floors = [i for i in incs if i[0] in floor_models]
    cols, removes = merged_collisions([i for i in incs if i[0] not in floor_models],
                                      f'{bx} {by} 0 0 0 {byaw}', model_sdf_of)
    for name, uri, _ in floors:
        removes[name] = [cid for cid, _, _ in model_collisions(model_sdf_of(uri))]
    print(f'{sum(map(len, removes.values()))} collisions merged into one link')
    # static as in the source world: some models are not static on their own, and
    # without their collisions (now in <label>_collision) they fell through the floor
    includes = '\n'.join(f'      <include><uri>{u}</uri><name>{n}</name><pose>{p}</pose><static>true</static>'
                         f'{remove_params(removes[n])}</include>'
                         for n, u, p in incs)
    actors = '\n'.join(actor_legs_sdf(n, skin, anims, legs, what) for n, skin, anims, legs, what in walkers)
    return world_head(header) + f'''    <!-- Every collision of the {label}'s models, in one link (see the header), and a ground plane -->
    <model name="{label}_collision">
      <static>true</static>
      <link name="link">
        <collision name="ground_plane"><pose>0 0 {ground_z:g} 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
{cols}
      </link>
    </model>

    <!-- The {label}, as {source} places its {len(incs)} models -->
    <model name="{label}">
      <static>true</static>
      <pose>{bx:g} {by:g} 0 0 0 {byaw:.6f}</pose>
{includes}
    </model>
{extra}
{actors}
  </world>
</sdf>
'''


def deg(rad):
    return f'{math.degrees(rad):g}'


# guide_dog_mission's hardcoded points, in the world frame: the spawn point (slam.launch.py),
# Sophie standing 3.5 m ahead of the robot (as in room_human_aligned.world) and the GUIDE
# destination (guide_state.cpp). The test worlds' buildings are placed so that these fit. The
# patrol waypoints (patrol_state.cpp) fit only some worlds; the robot sees Sophie as the
# patrol starts, which cancels the patrol goal.
MISSION_POINTS = {'spawn': (0.0, 0.0), 'Sophie': (3.5, 0.0), 'GUIDE destination': (8.5, -3.2)}
SOPHIE = '../actors/Sophie_red_charcoal/drinking_from_mug_with_right_hand-815/actor.dae'


def sophie_sdf():
    """Sophie (a HUMOTO actor in this package's actors/ folder, referred to relative to the
    world file) at the mission's person point, facing the robot (-x); her actor frame faces -y."""
    x, y = MISSION_POINTS['Sophie']
    return f'''
    <!-- Sophie (a HUMOTO motion on a Mixamo character), drinking from a mug in a loop, facing
         the robot (-x). The actor is in this package's actors/ folder (see the README), referred
         to relative to this file. Her actor frame faces -y. -->
    <actor name="human_standing">
      <pose>{x:g} {y:g} 0 0 0 -1.5708</pose>
      <skin><filename>{SOPHIE}</filename><scale>1.0</scale></skin>
      <animation name="motion"><filename>{SOPHIE}</filename><scale>1.0</scale><interpolate_x>false</interpolate_x></animation>
      <script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start></script>
    </actor>
'''


def check_mission_points(map_yaml, min_clear=0.5):
    """Exits unless each of the mission's points is at least min_clear from the map's obstacles."""
    occ, _, origin, res = load_map(map_yaml)
    for name, (x, y) in MISSION_POINTS.items():
        c = clearance(occ, origin, res, x, y)
        print(f'{name} ({x:g}, {y:g}): {c:.2f} m from the nearest obstacle')
        if c < min_clear:
            sys.exit(f'{name} is too close to an obstacle')
