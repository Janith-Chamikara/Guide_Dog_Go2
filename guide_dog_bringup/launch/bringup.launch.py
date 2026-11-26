import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def workspace_root():
    # <ws>/install/guide_dog_person_detector/share/guide_dog_person_detector -> <ws>
    share = get_package_share_directory("guide_dog_person_detector")
    return os.path.abspath(os.path.join(share, "..", "..", "..", ".."))


def resolve_world(context):
    """Turns world:= and map:= into the files slam.launch.py needs.

    world:= is a world file, or the name of one in guide_dog_sim_worlds (depot gives
    worlds/depot.sdf, or .world). Without map:=, a guide_dog_sim_worlds world gets its own
    map (maps/<name>.yaml); another world file needs map:=.
    """
    worlds_pkg = get_package_share_directory("guide_dog_sim_worlds")
    worlds_dir = os.path.join(worlds_pkg, "worlds")
    world = LaunchConfiguration("world").perform(context)
    world_map = LaunchConfiguration("map").perform(context)

    if os.path.isfile(world):
        world = os.path.abspath(world)
        in_pkg = (os.path.realpath(os.path.dirname(world))
                  == os.path.realpath(worlds_dir))
        name = os.path.splitext(os.path.basename(world))[0] if in_pkg else None
    else:
        name = world
        world = next((os.path.join(worlds_dir, name + ext) for ext in (".sdf", ".world")
                      if os.path.isfile(os.path.join(worlds_dir, name + ext))), None)
        if world is None:
            known = sorted({os.path.splitext(w)[0] for w in os.listdir(worlds_dir)})
            raise RuntimeError(
                f"world {name!r}: no such file, and guide_dog_sim_worlds has no "
                f"worlds/{name}.sdf or .world (worlds: {', '.join(known)})")

    if not world_map:
        if name is None:
            raise RuntimeError(
                f"world {world!r} is not one of guide_dog_sim_worlds' worlds: give its map "
                "with map:=")
        world_map = os.path.join(worlds_pkg, "maps", name + ".yaml")
        if not os.path.isfile(world_map):
            raise RuntimeError(f"world {name!r}: no map {world_map}; give one with map:=")

    return [SetLaunchConfiguration("world", world),
            SetLaunchConfiguration("map", world_map)]


def launch_app_nodes(context):
    perception_dir = LaunchConfiguration("perception_dir").perform(context)
    venv = LaunchConfiguration("venv").perform(context)
    mission_delay = float(LaunchConfiguration("mission_delay").perform(context))

    # Make ultralytics and gTTS from the venv importable, as in README step 5.
    env = {}
    site_packages = glob.glob(os.path.join(venv, "lib", "python3*", "site-packages"))
    if site_packages:
        env["PYTHONPATH"] = os.pathsep.join(
            site_packages + [os.environ.get("PYTHONPATH", "")])

    perception = Node(
        package="guide_dog_person_detector",
        executable="perception_node",
        output="screen",
        cwd=perception_dir,  # the node loads yolov8n.pt from the CWD
        additional_env=env,
    )
    tts = Node(
        package="guide_dog_audio",
        executable="tts_node",
        output="screen",
        additional_env=env,
    )
    viewer = Node(
        package="yasmin_viewer",
        executable="yasmin_viewer_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("viewer")),
    )
    # Nav2 comes up about 30 s after slam.launch.py starts.
    mission = TimerAction(period=mission_delay, actions=[Node(
        package="guide_dog_patrol",
        executable="main_fsm",
        output="screen",
    )])
    start_mission = TimerAction(
        period=mission_delay + 5.0,
        condition=IfCondition(LaunchConfiguration("auto_start")),
        actions=[ExecuteProcess(
            cmd=["ros2", "service", "call", "/start_mission",
                 "std_srvs/srv/Trigger"],
            output="screen",
        )],
    )
    return [perception, tts, viewer, mission, start_mission]


def generate_launch_description():
    ws_root = workspace_root()
    perception_dir = os.path.join(ws_root, "src", "guide_dog_person_detector")
    slam_launch = os.path.join(
        get_package_share_directory("unitree_go2_slam"), "launch", "slam.launch.py")
    slam_pkg = get_package_share_directory("unitree_go2_slam")

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world", default_value="room_human_aligned",
            description="World name in guide_dog_sim_worlds (depot, hospital, ...) or a world file"),
        DeclareLaunchArgument(
            "map", default_value="",
            description="Nav2 map; empty: the guide_dog_sim_worlds world's own map"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(slam_pkg, "config", "nav2", "nav2_params.yaml")),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument(
            "perception_dir", default_value=perception_dir,
            description="Working directory for perception_node (holds yolov8n.pt)"),
        DeclareLaunchArgument(
            "venv", default_value=os.path.join(ws_root, "venv"),
            description="Python venv with ultralytics and gTTS"),
        DeclareLaunchArgument("viewer", default_value="true",
                              description="Start yasmin_viewer on http://localhost:5000"),
        DeclareLaunchArgument("mission_delay", default_value="35.0",
                              description="Seconds to wait for Nav2 before starting main_fsm"),
        DeclareLaunchArgument("auto_start", default_value="false",
                              description="Call /start_mission after main_fsm starts"),
        OpaqueFunction(function=resolve_world),  # before slam: it reads world and map
        slam,
        OpaqueFunction(function=launch_app_nodes),
    ])
