"""The Go2 simulation (unitree_go2_slam slam.launch.py) in one of this package's worlds.

  ros2 launch guide_dog_sim_worlds world.launch.py                 # world:=depot
  ros2 launch guide_dog_sim_worlds world.launch.py world:=hospital
  ros2 launch guide_dog_sim_worlds world.launch.py headless:=true  # no Gazebo GUI, no RViz

Each world is worlds/<world>.sdf with its Nav2 map maps/<world>.yaml (same
frame). The robot spawns at the origin facing +x, where AMCL starts. Worlds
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
    world = os.path.join(share, 'worlds', name + '.sdf')
    world_map = os.path.join(share, 'maps', name + '.yaml')
    for f in (world, world_map):
        if not os.path.exists(f):
            raise RuntimeError(f'{f} not found (worlds: '
                               f'{sorted(w[:-4] for w in os.listdir(os.path.join(share, "worlds")))})')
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
        DeclareLaunchArgument('world', default_value='depot', description='world name (worlds/<world>.sdf)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only (sensors still render) and no RViz'),
        DeclareLaunchArgument(
            'assets', default_value=os.environ.get('GUIDE_DOG_SIM_WORLDS_ASSETS', '~/.cache/guide_dog_sim_worlds'),
            description='folder with the third-party assets (fetch_world_assets)'),
        OpaqueFunction(function=_include_sim),
    ])
