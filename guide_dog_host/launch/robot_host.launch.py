"""
The whole robot in host mode (src/plan.host_mode.md).

guide_dog_bringup base.launch.py (LiDAR, TF, cmd_vel bridge) +
guide_dog_navigation navigation.launch.py (AMCL + Nav2) + host_mission.launch.py
(the host FSM, tracker, camera, speech), the last started app_delay seconds
later so Nav2 is up first. The host-mode counterpart of
guide_dog_bringup/robot.launch.py; run one or the other.
Usage:
  ros2 launch guide_dog_host robot_host.launch.py [controller:=rpp] [perception:=person]
      [watch_only:=true]
Then set the initial pose (RViz on the laptop) and call /start_mission.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('guide_dog_host')
    bringup_share = get_package_share_directory('guide_dog_bringup')
    nav_share = get_package_share_directory('guide_dog_navigation')

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'base.launch.py')))

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'controller': LaunchConfiguration('controller'),
        }.items())

    host_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'host_mission.launch.py')),
        launch_arguments={
            'viewer_host': LaunchConfiguration('viewer_host'),
            'viewer_port': LaunchConfiguration('viewer_port'),
            'perception': LaunchConfiguration('perception'),
            'watch_only': LaunchConfiguration('watch_only'),
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(nav_share, 'maps', 'floor_15.yaml'),
            description='Map yaml (the station and destination are floor_15 coordinates)'),
        DeclareLaunchArgument(
            'controller',
            default_value=EnvironmentVariable('NAV2_CONTROLLER', default_value='dwb'),
            description='Nav2 controller: dwb or rpp (default: $NAV2_CONTROLLER, else dwb)'),
        DeclareLaunchArgument(
            'viewer_host', default_value='0.0.0.0',
            description='Host IP for Yasmin Viewer (an address of this Jetson)'),
        DeclareLaunchArgument(
            'viewer_port', default_value='8000', description='Port for Yasmin Viewer'),
        DeclareLaunchArgument(
            'perception', default_value='face', choices=['face', 'person'],
            description='face = face recognition (names); person = person detector only'),
        DeclareLaunchArgument(
            'watch_only', default_value='false',
            description='Rollout phase 1: WATCH only logs whom it would engage; no motion'),
        DeclareLaunchArgument(
            'app_delay', default_value='10.0',
            description='Seconds to wait for Nav2 before starting the host mission'),

        # Every node talks to the Go2 over eth0 through the CycloneDDS 0.10 RMW
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            'file://' + os.path.join(bringup_share, 'config', 'cyclonedds_eth.xml')),

        base_launch,
        navigation_launch,
        TimerAction(period=LaunchConfiguration('app_delay'), actions=[host_launch]),
    ])
