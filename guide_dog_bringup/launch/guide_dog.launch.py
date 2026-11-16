from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import GroupAction, IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 1. Declare Launch Arguments (Allows overriding via command line)
    viewer_host_arg = DeclareLaunchArgument(
        'viewer_host',
        default_value='0.0.0.0',
        description='Host IP for Yasmin Viewer'
    )
    
    viewer_port_arg = DeclareLaunchArgument(
        'viewer_port',
        default_value='8000',
        description='Port for Yasmin Viewer'
    )

    camera_arg = DeclareLaunchArgument(
        'camera',
        default_value='false',
        description='Start the RealSense driver and the perception node'
    )

    perception_arg = DeclareLaunchArgument(
        'perception',
        default_value='person',
        choices=['person', 'face'],
        description='With camera:=true, what publishes /detected_face: person = any '
                    'person (guide_dog_person_detector), face = only enrolled people, by name '
                    '(guide_dog_face_recognition)'
    )

    perception_images_arg = DeclareLaunchArgument(
        'perception_images',
        default_value='0.0',
        description='Debug: perception saves an annotated frame every this many seconds '
                    '(0 = off) next to its per-frame log in ~/.ros/log/perception_*'
    )

    return LaunchDescription([
        viewer_host_arg,
        viewer_port_arg,
        camera_arg,
        perception_arg,
        perception_images_arg,

        # 2. Start Yasmin Viewer with custom host and port
        Node(
            package='yasmin_viewer',
            executable='yasmin_viewer_node',
            name='yasmin_viewer',
            parameters=[{
                'host': LaunchConfiguration('viewer_host'),
                'port': LaunchConfiguration('viewer_port')
            }]
        ),

        # 3. Start Realsense Camera (camera:=true). FindPackageShare is only
        # resolved when the condition holds, so camera:=false runs without it.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={'initial_reset': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('camera'))
        ),

        # 4. Start your custom perception (camera:=true); exactly one of the
        # two publishes /detected_face
        GroupAction(
            condition=IfCondition(LaunchConfiguration('camera')),
            actions=[
                # perception:=person: YOLOv8 person detector, any person
                Node(
                    package='guide_dog_person_detector',
                    executable='perception_node',
                    name='guide_dog_person_detector',
                    output='screen',
                    parameters=[{'debug_image_sec': LaunchConfiguration('perception_images')}],
                    condition=LaunchConfigurationEquals('perception', 'person')
                ),
                # perception:=face: person detector + face recognition, only
                # enrolled people (named), unknown faces as "Unknown"
                Node(
                    package='guide_dog_face_recognition',
                    executable='face_recognition_node',
                    name='face_recognition_node',
                    output='screen',
                    parameters=[PathJoinSubstitution([
                        FindPackageShare('guide_dog_face_recognition'),
                        'config', 'face_recognition_params.yaml'])],
                    condition=LaunchConfigurationEquals('perception', 'face')
                ),
            ]
        ),

        # 5. Start audio processing
        Node(
            package='guide_dog_audio',
            executable='tts_node',
            name='guide_dog_audio'
        ),

        # Keeps a WebRTC session open; without one the Go2 speaker stops each
        # clip after a fraction of a second (not a ROS node)
        Node(
            package='guide_dog_audio',
            executable='go2_rtc_keepalive',
            name='go2_rtc_keepalive',
            output='screen'
        ),

        # 6. Start the Yasmin state machine / mission control
        Node(
            package='guide_dog_patrol',
            executable='main_fsm', 
            name='guide_dog_patrol'
        )
    ])
