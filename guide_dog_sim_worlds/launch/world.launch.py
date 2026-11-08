"""The Go2 simulation (unitree_go2_slam slam.launch.py) in one of this package's worlds.

  ros2 launch guide_dog_sim_worlds world.launch.py                 # world:=room_human_aligned
  ros2 launch guide_dog_sim_worlds world.launch.py world:=hospital
  ros2 launch guide_dog_sim_worlds world.launch.py headless:=true  # no Gazebo GUI, no RViz

Each world is worlds/<world>.sdf (or .world) with its Nav2 map maps/<world>.yaml
(same frame). The robot spawns at the origin facing +x, where AMCL starts. Worlds
that need third-party assets (config/assets.yaml) get them from the assets
folder (fetch_world_assets puts them there).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def _include_sim(context):
    share = get_package_share_directory('guide_dog_sim_worlds')
    name = LaunchConfiguration('world').perform(context)
    worlds = os.path.join(share, 'worlds')
    world = next((os.path.join(worlds, name + ext) for ext in ('.sdf', '.world')
                  if os.path.exists(os.path.join(worlds, name + ext))), None)
    world_map = os.path.join(share, 'maps', name + '.yaml')
    if world is None or not os.path.exists(world_map):
        raise RuntimeError(f'world {name!r}: worlds/{name}.sdf (or .world) and maps/{name}.yaml needed '
                           f'(worlds: {sorted(os.path.splitext(w)[0] for w in os.listdir(worlds))})')
    actions = []
    assets = os.path.expanduser(LaunchConfiguration('assets').perform(context))
    with open(os.path.join(share, 'config', 'assets.yaml')) as f:
        catalogue = yaml.safe_load(f) or {}
    paths = []
    for key, e in catalogue.items():
        if name not in e.get('worlds', []):
            continue
        for rel in e.get('resource_paths', []):
            p = os.path.join(assets, key, rel)
            if not os.path.isdir(p):
                raise RuntimeError(f'world {name} needs {p}: run `ros2 run guide_dog_sim_worlds '
                                   f'fetch_world_assets {key}` first')
            paths.append(p)
    if paths:
        actions.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(
            paths + [os.environ.get('GZ_SIM_RESOURCE_PATH', '')])))
    slam = os.path.join(get_package_share_directory('unitree_go2_slam'), 'launch', 'slam.launch.py')
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam),
        launch_arguments={'world': world, 'map': world_map,
                          'headless': LaunchConfiguration('headless').perform(context)}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='room_human_aligned',
                              description='world name (worlds/<world>.sdf or .world)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only (sensors still render) and no RViz'),
        DeclareLaunchArgument(
            'assets', default_value=os.environ.get('GUIDE_DOG_SIM_WORLDS_ASSETS', '~/.cache/guide_dog_sim_worlds'),
            description='folder with the third-party assets (fetch_world_assets)'),
        OpaqueFunction(function=_include_sim),
    ])
