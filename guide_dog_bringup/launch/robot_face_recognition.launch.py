"""Full mission with face recognition: robot.launch.py with camera:=true perception:=face.

Like robot_camera.launch.py, but face_recognition_node (guide_dog_perception_extended)
publishes /detected_face instead of perception_node: PATROL and SCAN stop only
for people enrolled with enroll_faces, and the detection carries their name.
Faces that match no one go out as "Unknown", which the FSM ignores.
Usage: ros2 launch guide_dog_bringup robot_face_recognition.launch.py [controller:=rpp]
Other robot.launch.py arguments (map, controller, viewer_host, viewer_port,
app_delay) pass through.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_share = get_package_share_directory('guide_dog_bringup')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'robot.launch.py')),
            launch_arguments={'camera': 'true', 'perception': 'face'}.items()
        ),
    ])
