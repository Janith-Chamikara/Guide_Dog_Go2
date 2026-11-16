"""
LiDAR tracker (so far: map foreground filter).

Run it next to robot.launch.py. It needs /map and AMCL's map -> odom, so set
the initial pose first. RViz runs on the laptop, not here: see
src/laptop/README.md. /lidar_tracker/foreground should hold only people and
things that are not in the map, /lidar_tracker/background the walls and
fixed furniture.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('guide_dog_bringup')
    share = get_package_share_directory('guide_dog_tracking')

    return LaunchDescription([
        # Same DDS setup as robot.launch.py
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            'file://' + os.path.join(bringup_share, 'config', 'cyclonedds_eth.xml')),

        DeclareLaunchArgument(
            'tracker_params_file',
            default_value=os.path.join(share, 'config', 'lidar_tracker.yaml'),
            description='lidar_tracker parameters'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true when playing a bag with --clock'),

        Node(
            package='guide_dog_tracking',
            executable='lidar_tracker',
            name='lidar_tracker',
            output='both',
            parameters=[
                LaunchConfiguration('tracker_params_file'),
                {'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
        ),
    ])
