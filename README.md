# Guide Dog Go2 (simulation)

ROS 2 Jazzy + Gazebo Harmonic workspace for a Unitree Go2 "guide dog". The robot patrols waypoints, detects a person with YOLOv8, turns to face them, greets them through text to speech, and guides them to a goal with Nav2.

This README covers the [`sim-debian/gazebo`](https://github.com/Janith-Chamikara/Unitree-Go2-Guide-Dog/tree/sim-debian/gazebo) branch. The [`main`](https://github.com/Janith-Chamikara/Unitree-Go2-Guide-Dog/tree/main) branch targets the real robot.

## Demo

<p align="center">
  <a href="https://youtu.be/eWjkhkPrbl4?si=TRnIZPEfM5Kh16-V" target="_blank" rel="noopener noreferrer">
    <img src="https://img.youtube.com/vi/eWjkhkPrbl4/maxresdefault.jpg" alt="Guide Dog Go2: Gazebo simulation demo (click to watch on YouTube)" width="85%">
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/eWjkhkPrbl4?si=TRnIZPEfM5Kh16-V" target="_blank" rel="noopener noreferrer">
    <img src="https://img.shields.io/badge/YouTube-Watch%20Simulation%20Demo-FF0000?logo=youtube&logoColor=white" alt="Watch Simulation Demo on YouTube">
  </a>
</p>

<table>
  <tr>
    <td width="50%" valign="top">
      <img src="assets/sim_01_depot_gazebo.jpg" alt="Unitree Go2 approaching a visitor in the Gazebo Depot warehouse world" width="100%">
      <br>
      <b>Quadruped locomotion (<code>depot</code>)</b> — CHAMP quadruped controller driving the Go2 toward a visitor via <code>gz_ros2_control</code>.
    </td>
    <td width="50%" valign="top">
      <img src="assets/sim_02_split_gazebo_rviz.jpg" alt="Synchronized Gazebo and RViz split view with Nav2 path and local costmap" width="100%">
      <br>
      <b>Synchronized Gazebo &amp; RViz</b> — Live simulation paired with 3D LiDAR rings, local costmap inflation and the Nav2 global plan.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <img src="assets/sim_03_nav2_obstacle_avoidance.jpg" alt="RViz 3D LiDAR returns and Nav2 local costmap obstacle avoidance" width="100%">
      <br>
      <b>3D LiDAR &amp; obstacle avoidance</b> — Point cloud returns and costmap inflation routing the Nav2 trajectory around people and pillars.
    </td>
    <td width="50%" valign="top">
      <img src="assets/sim_04_tf_sensor_fusion.jpg" alt="Go2 full-body TF tree and 3D LiDAR scan rings in RViz" width="100%">
      <br>
      <b>Full-body TF &amp; sensor fusion</b> — Leg joint transforms, IMU body-tilt compensation (<code>body_tilt_tf</code>) and EKF odometry.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <img src="assets/sim_05_bookstore_yolov8.jpg" alt="3-panel view in Bookstore world with Gazebo, RViz and YOLOv8 person detection" width="100%">
      <br>
      <b>Multi-panel perception (<code>bookstore</code>)</b> — Gazebo world, RViz map and RealSense D455 feed with YOLOv8 person detection and alignment.
    </td>
    <td width="50%" valign="top">
      <img src="assets/sim_06_tight_aisle_costmap.jpg" alt="Go2 navigating tight bookstore aisles in RViz costmap" width="100%">
      <br>
      <b>Tight-aisle navigation</b> — High-density LiDAR shelf returns and clearance-aware costmap navigation between narrow aisles.
    </td>
  </tr>
  <tr>
    <td colspan="2" valign="top">
      <img src="assets/sim_07_gazebo_and_yasmin_viewer.png" alt="Gazebo simulation alongside the real-time YASMIN FSM browser viewer on http://localhost:5000" width="100%">
      <br>
      <b>Real-time FSM web viewer (<code>http://localhost:5000</code>)</b> — Gazebo running side-by-side with the live <code>Guide_Dog_FSM</code> state graph and transitions in the browser.
    </td>
  </tr>
</table>

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy ([install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))
- Gazebo Harmonic (installed with `ros-jazzy-ros-gz`)
- Python 3.12 (Ubuntu 24.04 default)

## 1. Clone

This repository holds the ROS packages only. Clone it **as the `src/` folder** of a colcon workspace:

```bash
mkdir -p ~/guide-dog-go2_ws
git clone -b sim-debian/gazebo https://github.com/Janith-Chamikara/Unitree-Go2-Guide-Dog.git ~/guide-dog-go2_ws/src
cd ~/guide-dog-go2_ws
```

The workspace root (`~/guide-dog-go2_ws`) is where you run `colcon build`. The `build/`, `install/` and `log/` folders are created there, outside the repo.

## 2. Install ROS dependencies

The easiest way is `rosdep`, which reads every `package.xml` in `src/`:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions
sudo rosdep init        # skip if already done
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Some launch-time dependencies are not declared in `package.xml`, so install them explicitly:

```bash
sudo apt install -y \
  ros-jazzy-yasmin ros-jazzy-yasmin-ros ros-jazzy-yasmin-viewer \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization \
  ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-realsense2-description \
  ros-jazzy-xacro ros-jazzy-cv-bridge \
  ros-jazzy-teleop-twist-keyboard \
  espeak-ng
```

If `ros-jazzy-yasmin*` is not available from apt on your machine, build it from source in `src/`:

```bash
cd src
git clone https://github.com/uleroboticsgroup/yasmin.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
```

> Missing YASMIN causes this build error in `guide_dog_patrol`:
> `Could not find a package configuration file provided by "yasmin"`.

## 3. Python dependencies (perception and audio)

`guide_dog_person_detector` needs `ultralytics` (YOLOv8), and `guide_dog_audio` needs `gTTS` (Google TTS, the voice the robot uses on `feat/host_mode`). Install them in one venv at the workspace root (outside the repo). First install `python3.12-venv`, which Ubuntu leaves out. Use `--system-site-packages` so the venv can still see `rclpy` and `cv_bridge`:

```bash
sudo apt install -y python3.12-venv
cd ~/guide-dog-go2_ws
python3 -m venv --system-site-packages venv
touch venv/COLCON_IGNORE      # stop colcon from scanning the venv
venv/bin/pip install ultralytics "gTTS==2.5.4" "numpy<2"
```

`numpy<2` keeps the venv compatible with the system `cv_bridge`, which is built against NumPy 1.x.

`tts_node` plays speech through this computer's speakers with `pw-play` (PipeWire, part of Ubuntu 24.04). gTTS needs internet and sends each phrase to Google (Google Translate's speech endpoint, not an official API), names included. Parameter `play:=false` makes it silent (headless runs).

## 4. Build

Always build from the workspace root, not from `src/`:

```bash
cd ~/guide-dog-go2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

To build a single package:

```bash
colcon build --packages-select guide_dog_patrol
```

## 5. Run

**All in one launch**

```bash
ros2 launch guide_dog_bringup bringup.launch.py               # then: ros2 service call /start_mission std_srvs/srv/Trigger
ros2 launch guide_dog_bringup bringup.launch.py auto_start:=true
ros2 launch guide_dog_bringup bringup.launch.py world:=hospital auto_start:=true   # in another world
```

This starts `slam.launch.py`, perception, text to speech, the YASMIN viewer (http://localhost:5000) and, after `mission_delay` (35 s), `main_fsm`. It sets the venv `PYTHONPATH` and the perception working directory for you.

- **`world:=`:** a world name from `guide_dog_sim_worlds` (`room_human_aligned`, the default, `room`, `depot`, `hospital`, `bookstore`, `house` or `office`), or the path to a world file.
- **`map:=`:** leave it out for a `guide_dog_sim_worlds` world, which then gets its own map. A world file from elsewhere needs `map:=<path>`.
- **Other arguments:** `params_file:=`, `headless:=true`, `viewer:=false`, `venv:=<path>`, `perception_dir:=<path>`.

> [!TIP]
> **View the FSM live in your browser:** open **[http://localhost:5000](http://localhost:5000)** while the simulation is running to watch `Guide_Dog_FSM` (`IDLE`, `PATROL`, `SCAN`, `ALIGN`, `GREET`, `GUIDE`, `ARRIVE`) and its active state transitions in real time (`bringup.launch.py` starts `yasmin_viewer` on port `5000` automatically unless `viewer:=false`).

**Or one terminal per command**

Open one terminal per command. Start each terminal with:

```bash
cd ~/guide-dog-go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

**Terminal 1: simulation, localization, Nav2 and RViz**

```bash
ros2 launch unitree_go2_slam slam.launch.py
```

Wait about 30 seconds. Controllers start at 20 to 25 s and Nav2 at 30 s. The robot's initial pose is set automatically, so you don't need to click "2D Pose Estimate".

Optional arguments: `world:=<path>`, `map:=<path>`, `params_file:=<path>`, `headless:=true` (no Gazebo GUI or RViz).

**Running with another world**

The worlds and their maps are in `guide_dog_sim_worlds`:
- the arena, as `room_human_aligned` (the default) and `room`;
- five test worlds: `depot`, `hospital`, `bookstore`, `house` and `office`.

The short way picks the world's map for you:

```bash
ros2 launch guide_dog_sim_worlds world.launch.py world:=hospital   # add headless:=true for no Gazebo GUI or RViz
```

For the whole mission in that world, use the all-in-one launch above with the same name: `ros2 launch guide_dog_bringup bringup.launch.py world:=hospital`.

Or give `slam.launch.py` the world and its map yourself, always as a pair from the same world:

```bash
share=$(ros2 pkg prefix guide_dog_sim_worlds)/share/guide_dog_sim_worlds
ros2 launch unitree_go2_slam slam.launch.py world:=$share/worlds/hospital.sdf map:=$share/maps/hospital.yaml
```

- **Third-party models:** the hospital, bookstore, house and office need models that aren't on Gazebo Fuel. Run `ros2 run guide_dog_sim_worlds fetch_world_assets` once, then `source install/setup.bash` again, so that Gazebo finds them.
- **File names:** the arena worlds are `.world` files and the test worlds are `.sdf` files.
- **More:** see `guide_dog_sim_worlds/README.md`.

**Terminal 2: perception**

The node loads `yolov8n.pt` from the current directory, and the venv must be on `PYTHONPATH`:

```bash
cd src/guide_dog_person_detector
export PYTHONPATH=$PWD/../../venv/lib/python3.12/site-packages:$PYTHONPATH
ros2 run guide_dog_person_detector perception_node
```

**Terminal 3: text to speech**

```bash
export PYTHONPATH=$PWD/venv/lib/python3.12/site-packages:$PYTHONPATH
ros2 run guide_dog_audio tts_node
```

**Terminal 4: mission state machine**

```bash
ros2 run guide_dog_patrol main_fsm
```

**Terminal 5: start the mission**

```bash
ros2 service call /start_mission std_srvs/srv/Trigger
```

### View the FSM in real time (browser)

The mission state machine (`Guide_Dog_FSM`: `IDLE → PATROL ↔ SCAN → ALIGN → GREET → GUIDE → ARRIVE → IDLE`) streams its live state graph and active transitions to the YASMIN web UI on port **`5000`**:

- **With `bringup.launch.py`:** `yasmin_viewer` starts automatically — open **[http://localhost:5000](http://localhost:5000)** in your browser.
- **With separate terminals:** start the viewer node in another terminal, then open **[http://localhost:5000](http://localhost:5000)** (override the port with `--ros-args -p port:=<port>` if `5000` is in use):

```bash
ros2 run yasmin_viewer yasmin_viewer_node
```

## Other tools

**Plain simulation, without SLAM or Nav2**

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true
```

Don't run this together with `slam.launch.py`. Both publish `/odom` and the `odom → base_footprint` transform.

**Drive the robot manually**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

CHAMP caps speed at 0.3 m/s forward, 0.25 m/s sideways and 0.5 rad/s.

**Make a new map**

Drive around with teleop while `slam.launch.py` runs, then:

```bash
ros2 run nav2_map_server map_saver_cli -f src/guide_dog_sim_worlds/maps/<world> \
  --ros-args -p use_sim_time:=true
```

**Debug pose jumps**

```bash
ros2 run unitree_go2_slam pose_logger      # Ctrl+C prints a summary
ros2 run unitree_go2_slam plot_pose_log
```

Output goes to `pose_logs/<timestamp>/` in the current directory.

## Tests

```bash
colcon test --packages-select guide_dog_audio
colcon test-result --verbose
```

## Troubleshooting

| Problem | Fix |
| --- | --- |
| `Could not find ... "yasmin"` | Install YASMIN (step 2). |
| colcon tries to build files inside `venv/` | Add `venv/COLCON_IGNORE` at the workspace root. |
| `ModuleNotFoundError: ultralytics` or `gtts` | Install them in the venv (step 3) and export the venv `PYTHONPATH` (step 5) in that terminal. |
| `tts_node`: `TTS failed ...` | gTTS needs internet. |
| `numpy` / `cv_bridge` import errors | Reinstall with `pip install "numpy<2"` in the venv. |
| Robot jumps or drifts in RViz | Make sure no nodes from `unitree_go2_sim` are still running. |
| Nav2 goals rejected right after launch | Wait about 30 s for Nav2 to come up. |
| Package not found after building | Run `source install/setup.bash` in that terminal. |

## Packages

| Package | Purpose |
| --- | --- |
| `unitree_go2_description` | URDF/xacro model of the Go2 with sensors |
| `unitree_go2_sim` | Gazebo launch for the plain simulation |
| `unitree_go2_slam` | Main bringup: Gazebo, CHAMP, EKF, Nav2, map, worlds, debug tools |
| `champ`, `champ_base`, `champ_msgs` | Vendored CHAMP quadruped controller |
| `guide_dog_interfaces` | `DetectedFace` message and `Speak` service |
| `guide_dog_person_detector` | YOLOv8 person detection on `/d455/image` |
| `guide_dog_audio` | `/speak` text to speech service |
| `guide_dog_patrol` | YASMIN state machine for the mission |
| `guide_dog_bringup` | One launch file that starts everything above |
