"""
Face recognition on its own: RealSense + face_recognition_node, no robot or FSM.

For checking recognition and enrolling people at the desk:
    ros2 launch guide_dog_perception_extended face_recognition.launch.py [debug_image:=true]
    ros2 topic echo /detected_face
    ros2 run guide_dog_perception_extended enroll_faces camera <name>
camera:=false if the RealSense driver is already running. For the full
mission with face recognition use guide_dog_bringup robot_face_recognition.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = os.path.join(get_package_share_directory('guide_dog_perception_extended'),
                          'config', 'face_recognition_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='Start the RealSense driver (false if it already runs)'),
        DeclareLaunchArgument(
            'debug_image', default_value='false',
            description='Publish annotated frames on /face_recognition/debug_image'),

        # Same camera launch as the app layer, so the topic is
        # /camera/camera/color/image_raw here too
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={'initial_reset': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('camera'))
        ),

        Node(
            package='guide_dog_perception_extended',
            executable='face_recognition_node',
            name='face_recognition_node',
            output='screen',
            parameters=[params, {'debug_image': LaunchConfiguration('debug_image')}],
        ),
    ])
