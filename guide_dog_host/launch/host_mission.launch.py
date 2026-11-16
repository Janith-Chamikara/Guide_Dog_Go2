"""
Host mode app layer (src/plan.host_mode.md): host_fsm and everything it needs.

Needs base + Nav2 already running (robot_host.launch.py starts it all). Starts
lidar_tracker, the RealSense driver with perception (face recognition by
default, publishing every person), tts_node, go2_rtc_keepalive, yasmin_viewer
and host_fsm. Do not run it next to guide_dog.launch.py: both FSMs offer
/start_mission.
Usage: ros2 launch guide_dog_host host_mission.launch.py [perception:=person] [watch_only:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('guide_dog_host')
    bringup_share = get_package_share_directory('guide_dog_bringup')
    tracking_share = get_package_share_directory('guide_dog_tracking')
    face_share = get_package_share_directory('guide_dog_face_recognition')

    return LaunchDescription([
        DeclareLaunchArgument(
            'viewer_host', default_value='0.0.0.0',
            description='Host IP for Yasmin Viewer (an address of this Jetson)'),
        DeclareLaunchArgument(
            'viewer_port', default_value='8000', description='Port for Yasmin Viewer'),
        DeclareLaunchArgument(
            'perception', default_value='face', choices=['face', 'person'],
            description='face = person detector + face recognition (names), every person '
                        'published; person = person detector only (no names)'),
        DeclareLaunchArgument(
            'watch_only', default_value='false',
            description='Rollout phase 1: WATCH only logs whom it would engage; the robot '
                        'does not move'),
        # Not "params_file": on Foxy launch arguments are global across
        # includes, and navigation.launch.py's params_file (the Nav2 yaml)
        # won, so host_fsm ran on its defaults (station (0, 0), 2026-11-03)
        DeclareLaunchArgument(
            'host_params_file',
            default_value=os.path.join(share, 'config', 'host_mission.yaml'),
            description='host_fsm parameters'),

        # Same DDS setup as robot.launch.py
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            'file://' + os.path.join(bringup_share, 'config', 'cyclonedds_eth.xml')),

        # output='both': on screen and in the launch log (~/.ros/log/<date>-.../launch.log).
        # 'screen' alone never reaches that file, and a node's own log file loses
        # its last lines when the node is killed (2026-11-12)
        Node(
            package='yasmin_viewer',
            executable='yasmin_viewer_node',
            name='yasmin_viewer',
            parameters=[{
                'host': LaunchConfiguration('viewer_host'),
                'port': LaunchConfiguration('viewer_port'),
            }]),

        # The LiDAR candidates
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tracking_share, 'launch', 'lidar_tracker.launch.py'))),

        # The camera and what checks it for people
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
            launch_arguments={'initial_reset': 'true'}.items()),
        Node(
            package='guide_dog_face_recognition',
            executable='face_recognition_node',
            name='face_recognition_node',
            output='both',
            parameters=[
                os.path.join(face_share, 'config', 'face_recognition_params.yaml'),
                # Every person, not only faces: ORIENT confirms people facing away too.
                # No per-frame log of names and times (plan section 14).
                {'publish_people': True, 'frame_log': False},
            ],
            condition=LaunchConfigurationEquals('perception', 'face')),
        Node(
            package='guide_dog_person_detector',
            executable='perception_node',
            name='guide_dog_person_detector',
            output='both',
            condition=LaunchConfigurationEquals('perception', 'person')),

        # Speech on the Go2 speaker, and the WebRTC session it needs
        Node(
            package='guide_dog_audio',
            executable='tts_node',
            name='guide_dog_audio',
            output='both'),
        Node(
            package='guide_dog_audio',
            executable='go2_rtc_keepalive',
            name='go2_rtc_keepalive',
            output='both'),

        Node(
            package='guide_dog_host',
            executable='host_fsm',
            name='guide_dog_host',
            output='both',
            parameters=[
                LaunchConfiguration('host_params_file'),
                {'watch_only': ParameterValue(
                    LaunchConfiguration('watch_only'), value_type=bool)},
            ]),
    ])
