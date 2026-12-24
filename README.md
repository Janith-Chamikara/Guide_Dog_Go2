<p align="center">
  <img src="assets/readme.gif" alt="Guide Dog Go2: sees you coming, greets you, walks you there. Built on the Unitree Go2." width="100%">
</p>

<p align="center">
  <b>A robot host on the Unitree Go2.</b><br>
  <i>The LiDAR proposes, the camera confirms.</i>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros&logoColor=white" alt="ROS 2 Foxy">
  <img src="https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 20.04">
  <img src="https://img.shields.io/badge/NVIDIA-Jetson-76B900?logo=nvidia&logoColor=white" alt="NVIDIA Jetson">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17">
  <img src="https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white" alt="Python 3.8">
  <img src="https://img.shields.io/badge/Nav2-navigation-0A7BBB" alt="Nav2">
  <img src="https://img.shields.io/badge/YASMIN-state%20machines-6E40C9" alt="YASMIN">
</p>

<p align="center">
  <a href="#demo">Demo</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#simulation">Simulation</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#setup">Setup</a> ·
  <a href="#running">Running</a>
</p>

<table>
  <tr>
    <td width="33%" valign="top"><h3>👀 Sees you coming</h3>A 360° LiDAR tracker notices people walking up from any direction, even from behind, and ignores passers-by and furniture.</td>
    <td width="33%" valign="top"><h3>👋 Greets you</h3>The camera confirms it is a person and recognises enrolled faces. The robot turns to them, waves a paw and greets them by name.</td>
    <td width="33%" valign="top"><h3>🧭 Walks you there</h3>Nav2 guides them to the destination while the LiDAR checks they keep up. Then the robot walks back to its station.</td>
  </tr>
</table>

## About

The robot waits at a **station** on a mapped floor, notices people who come to it from any direction with its 360° **LiDAR**, turns to them, lets its **camera** confirm that they are a person, **recognises** enrolled people by face, greets them by name with a paw wave, **guides** them to a destination with Nav2, checks along the way that they **follow**, and walks back to its station. People walking past, furniture and people it does not know are left alone.

The short version of the approach: **the LiDAR proposes, the camera confirms.** The camera sees only about 35° to each side; the LiDAR sees all around but cannot tell a person from a coat stand. So the LiDAR finds who came, and the camera checks who it is.

Everything runs on the Go2's onboard Jetson (aarch64, Ubuntu 20.04, ROS 2 Foxy).

## Contents

- [Demo](#demo)
- [What it does](#what-it-does)
- [Architecture](#architecture)
- [Quick start](#quick-start)
- [Simulation](#simulation)
- [What is in this repository](#what-is-in-this-repository)
- [How it works](#how-it-works)
- [Setup](#setup)
- [Running](#running)
- [Enrolling a person](#enrolling-a-person)
- [Building a new map](#building-a-new-map)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)
- [Known limitations](#known-limitations)
- [Documentation](#documentation)
- [License](#license)

## Demo

<p align="center">
  <a href="https://youtu.be/V0BD3xujQf0?si=BCTBi37wfzLZYuz5" target="_blank" rel="noopener noreferrer">
    <img src="https://img.youtube.com/vi/V0BD3xujQf0/maxresdefault.jpg" alt="Guide Dog Go2: real robot demo on the Unitree Go2 (click to watch on YouTube)" width="85%">
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/V0BD3xujQf0?si=BCTBi37wfzLZYuz5" target="_blank" rel="noopener noreferrer">
    <img src="https://img.shields.io/badge/YouTube-Watch%20Real%20Robot%20Demo-FF0000?logo=youtube&logoColor=white" alt="Watch Real Robot Demo on YouTube">
  </a>
</p>

> [!IMPORTANT]
> **Running in your own area:** the demo uses the pre-recorded `floor_15` map. Before running in a new space, record your area with **SLAM Toolbox** (`ros2 run guide_dog_bringup start_mapping.sh`), save the generated `<name>.pgm` and `<name>.yaml` map files into `guide_dog_navigation/maps/`, and update the map path and mission coordinates in the navigation/host configs (`guide_dog_navigation/launch/navigation.launch.py` or `map:=<path>.yaml`, `guide_dog_navigation/config/`, and `guide_dog_host/config/host_mission.yaml`) — see [Building a new map](#building-a-new-map).

## What it does

There are two missions. Only one runs at a time (both offer `/start_mission` and both drive the robot).

| Mission | Package | What the robot does |
|---|---|---|
| **Host mode** (default) | `guide_dog_host` (`host_fsm`) | Waits at its station and watches all around with the LiDAR. Engages people who walk up and stop, walk towards it, or stop a few metres away. Turns to them, confirms with the camera, recognises enrolled faces, greets and guides them, checks that they follow, returns. Declines people it does not know |
| **Patrol** | `guide_dog_patrol` (`main_fsm`) | Walks three waypoints, spins 360° at each one looking for a person with the camera, turns to them, greets and guides them to a fixed destination |

Why two: the camera only sees ±35°, so with the camera alone the robot has to walk and spin to find anyone (patrol). With the LiDAR tracker it can stand still and see who comes from any direction (host mode).

## Architecture

The system in three [C4](https://c4model.com/) levels, each one zooming into the previous.

**Level 1: system context.** Who and what the robot deals with: the visitor, the operator, the Go2's body and Google Text-to-Speech.

<p align="center">
  <img src="assets/1_context_flow.gif" alt="C4 level 1, system context: the visitor and the operator interact with the ROS 2 workspace on the Go2's Jetson, which reads the Hesai XT16 LiDAR and the RealSense camera, drives the Unitree Go2 through its sport API and gets speech from Google Text-to-Speech." width="100%">
</p>

**Level 2: containers.** The ROS 2 nodes on the Jetson and the topics, services and actions between them.

<p align="center">
  <img src="assets/2_containers_flow.gif" alt="C4 level 2, containers: scan slices, Nav2 and AMCL, lidar_tracker, face_recognition_node, host_fsm, cmd_vel_bridge and tts_node, with the topics, services, actions and Go2 API calls between them." width="100%">
</p>

**Level 3: components.** Inside `host_fsm`: the 13 states of the host mission and the outcomes that move between them. Each state is described in [Host mode state machine](#host-mode-state-machine).

<p align="center">
  <img src="assets/3_components_flow.gif" alt="C4 level 3, inside host_fsm: the 13 states from IDLE through GO_HOME, WATCH, ORIENT, APPROACH, ALIGN, IDENTIFY, GREET, GUIDE, WAIT_FOR_PERSON, ARRIVE, DECLINE and RETURN, with the main flow, recoveries and the outcomes that end a visit." width="100%">
</p>

## Quick start

On the robot's Jetson, once the [setup](#setup) is done:

```bash
source ~/unitree_ros_ws/install/setup.bash
ros2 launch guide_dog_host robot_host.launch.py
```

Set the robot's position in RViz ("2D Pose Estimate"), then start the mission:

```bash
ros2 service call /start_mission std_srvs/srv/Trigger
```

The live state is at `http://<jetson-ip>:8000`.

> [!TIP]
> At a new station, start with `watch_only:=true`: the robot does not move and only logs whom it would engage.

## Simulation

A full Gazebo simulation lives on the [`sim-debian/gazebo`](https://github.com/Janith-Chamikara/Guide_Dog_Go2/tree/sim-debian/gazebo) branch, targeting **Ubuntu 24.04**, **ROS 2 Jazzy** and **Gazebo Harmonic** (no Unitree hardware required):

- **Quadruped simulation and navigation:** the Go2 model with simulated 3D LiDAR, RealSense camera and IMU, driven by the vendored [CHAMP](https://github.com/chvmp/champ) quadruped controller through `gz_ros2_control`, an EKF (`robot_localization`) and Nav2.
- **Mission stack:** YOLOv8 person detection (`guide_dog_person_detector`), speech output through the host speakers (`guide_dog_audio`), the YASMIN mission state machine and live web viewer, and a single `bringup.launch.py` entry point.
- **Multi-world environments (`guide_dog_sim_worlds`):** seven indoor worlds with pre-built Nav2 maps and human actors — the default 20 × 20 m arena (`room_human_aligned`, `room`) plus five test environments (`depot`, `hospital`, `bookstore`, `house`, `office`).
- **LiDAR tracker benchmark (`guide_dog_sim_eval`):** headless randomized worlds with exact ground-truth trajectories for evaluating `guide_dog_tracking`.

Clone the simulation branch into its own workspace:

```bash
mkdir -p ~/guide-dog-go2_ws
git clone -b sim-debian/gazebo https://github.com/Janith-Chamikara/Guide_Dog_Go2.git ~/guide-dog-go2_ws/src
```

Full setup instructions, multi-world launch commands and the [simulation demo video](https://youtu.be/eWjkhkPrbl4?si=TRnIZPEfM5Kh16-V) are in the [`sim-debian/gazebo` README](https://github.com/Janith-Chamikara/Guide_Dog_Go2/tree/sim-debian/gazebo#readme).

## What is in this repository

### Packages

| Package | Language | What it is | Used by | Docs |
|---|---|---|---|---|
| `guide_dog_host` | C++ | `host_fsm`: the host mission (13 states, YASMIN) | Host mode | [README](guide_dog_host/README.md), [OVERVIEW](guide_dog_host/OVERVIEW.md), [STATION](guide_dog_host/STATION.md), [ALGORITHMS](guide_dog_host/ALGORITHMS.md), [NAV2_GOALS](guide_dog_host/NAV2_GOALS.md) |
| `guide_dog_tracking` | C++ | `lidar_tracker`: 360° person-shaped candidates and tracks from the Hesai LiDAR, by geometry and the known map; no machine learning, 6-7 ms per scan | Host mode | [README](guide_dog_tracking/README.md), [OVERVIEW](guide_dog_tracking/OVERVIEW.md), [ALGORITHMS](guide_dog_tracking/ALGORITHMS.md) |
| `guide_dog_face_recognition` | Python | `face_recognition_node` (YOLOv8n person boxes, InsightFace faces; TensorRT on the Jetson's GPU by default) and `enroll_faces` | Host mode (default); patrol optional | [README](guide_dog_face_recognition/README.md), [GPU](guide_dog_face_recognition/GPU.md) |
| `guide_dog_person_detector` | Python | `perception_node`: YOLOv8n person detector on ONNX Runtime, CPU (model `yolov8n_384x640.onnx`), no names | Patrol; host mode with `perception:=person` | |
| `guide_dog_patrol` | C++ | `main_fsm`: the patrol mission (YASMIN) | Patrol | |
| `guide_dog_audio` | C++ / Python | `tts_node` (speech on the Go2's speaker), `go2_rtc_keepalive`, venv setup script | Both | |
| `guide_dog_interfaces` | msg / srv | `DetectedFace.msg`, `Speak.srv` | Both | |
| `guide_dog_base` | C++ | `cmd_vel_bridge`: `/cmd_vel` → Go2 sport API Move, with acceleration smoothing | Both | |
| `guide_dog_navigation` | Python / config | AMCL, Nav2 and SLAM launch files, Nav2 params (DWB and RPP), the `floor_15` map, helper nodes (`odom_to_tf`, `lowstate_to_joint_states`, `goal_pose_relay`, `save_map`, `rviz_click_logger`, `amcl_settle`) | Both | |
| `guide_dog_bringup` | launch / scripts | `robot.launch.py`, `base.launch.py`, `mapping.launch.py`, `guide_dog.launch.py`, start scripts, Hesai and CycloneDDS config | Both | |
| `guide_dog_monitor` | Python | `system_monitor`: uptime, load, memory, temperatures, network, Go2 battery and per-node CPU of a run, to CSV | Tool | |
| `laptop/` | config (not a package) | For the laptop that views the robot: CycloneDDS config, environment script, RViz configs | Tool | [README](laptop/README.md) |

### Third-party packages (included)

These are copied into this repository as plain files, so one clone has everything the robot builds. Exact versions, licences and local changes: [THIRD_PARTY.md](THIRD_PARTY.md).

| Directory | Source | Version | Needed for |
|---|---|---|---|
| `yasmin/` | https://github.com/uleroboticsgroup/yasmin | 6.1.1 (+1 commit, `0b42c472`) | Both state machines, the viewer |
| `realsense-ros/` | https://github.com/IntelRealSense/realsense-ros | 4.55.1 | Camera |
| `HesaiLidar_ROS_2.0/` | https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0 (clone with `--recursive` for the SDK submodule) | v2.0.11 (+6 commits, `96be4a1`) | LiDAR |
| `unitree_msgs/` | `unitree_api` and `unitree_go` from [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) (`cyclonedds_ws/src/unitree`) | must match the robot's SDK | Talking to the Go2 |
| `go2_description/` | Go2 URDF (`xacro/robot_VLP.xacro`), copied from `~/go2_desc_ws` on the robot | | TF, RViz |
| `nav2_behavior_tree/` | `nav2_behavior_tree/` from [navigation2](https://github.com/ros-navigation/navigation2) tag 0.4.7 (commit `a947ab5`), plus two local patches (`bt_action_node.hpp`, `pipeline_sequence.cpp`; see [THIRD_PARTY.md](THIRD_PARTY.md)) | 0.4.7, patched | Correct Nav2 goal results |

> [!IMPORTANT]
> Keep the `unitree_msgs` `.msg` files identical to the robot's SDK. DDS matches messages by their type definitions, so any difference breaks communication with the Go2.

<details>
<summary>Why the patched <code>nav2_behavior_tree</code></summary>

`nav2_behavior_tree` overrides the copy in `/opt/ros/foxy` (same version 0.4.7). The patch, backported from Humble, makes `BtActionNode` ignore results that arrive before the new goal's response. Without it, a late result for the previous goal (a cancelled FollowPath, an unfinished replan) became the new goal's result: Nav2 reported "arrived" at once, and an orphaned FollowPath kept driving the robot while the FSM was IDLE. A second patch makes `PipelineSequence` start again from its first child after a cancel, so the next goal no longer "succeeds" at once on the old path. `guide_dog_navigation` depends on it, so `colcon build --packages-up-to guide_dog_bringup` builds it. `bt_navigator` loads the BT plugins by name through `LD_LIBRARY_PATH`, so the override only applies when the workspace is sourced (the start scripts do this).

</details>

Models and data outside the repo:

| What | Where | Note |
|---|---|---|
| InsightFace `buffalo_l` (`det_10g.onnx`, `w600k_r50.onnx`) | `~/.insightface/models/buffalo_l/` | Downloaded on first use. **Non-commercial research licence** |
| TensorRT engines for the face node | built once per Jetson | `ros2 run guide_dog_face_recognition build_trt_engines.sh` |
| Enrolled faces | `~/.ros/guide_dog_face_db.npz` | Biometric data: never in this repository |

## How it works

### Host mode state machine

`guide_dog_host` is a [YASMIN](https://github.com/uleroboticsgroup/yasmin) state machine (C++), wired in `guide_dog_host/src/host_fsm.cpp`:

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> GO_HOME: START (/start_mission)
  GO_HOME --> WATCH: at the station
  GO_HOME --> IDLE: could not get there

  WATCH --> ORIENT: CANDIDATE

  ORIENT --> ALIGN: IN_VIEW
  ORIENT --> APPROACH: FAR
  ORIENT --> WATCH: NOT_CONFIRMED or LOST

  APPROACH --> ALIGN: REACHED
  APPROACH --> RETURN: NOT_CONFIRMED, LEFT or LOST

  ALIGN --> IDENTIFY: ALIGNED
  ALIGN --> ORIENT: LOST_FACE
  ALIGN --> RETURN: LOST

  IDENTIFY --> GREET: IDENTIFIED
  IDENTIFY --> DECLINE: NOT_IDENTIFIED
  IDENTIFY --> ORIENT: LOST_FACE
  IDENTIFY --> RETURN: LOST

  DECLINE --> WATCH: AT_STATION
  DECLINE --> RETURN: AWAY

  GREET --> GUIDE: SPOKEN or FAILED

  GUIDE --> ARRIVE: ARRIVED
  GUIDE --> WAIT_FOR_PERSON: LAGGING
  GUIDE --> RETURN: FAILED

  WAIT_FOR_PERSON --> GUIDE: BACK
  WAIT_FOR_PERSON --> RETURN: GAVE_UP

  ARRIVE --> RETURN: DONE
  RETURN --> WATCH: at the station
  RETURN --> IDLE: could not get there
```

| State | What it does |
|---|---|
| IDLE | Waits for `/start_mission` |
| GO_HOME, RETURN | Nav2 to the station, facing `station_yaw`; 3 tries |
| WATCH | Picks someone from the LiDAR tracks: a candidate within 6 m that walked at least 1 m and (1) walked up and stopped within 2.5 m, (2) is heading for the robot within 4 m (its straight path passes within 1 m), or (3) stopped within 5 m. Queue: rule, then waited longest, then nearest |
| ORIENT | Turns to the track; the camera must see a person at the track's heading (within 10°) |
| APPROACH | For someone further away: Nav2 goal 2 m in front of them, re-sent when they move; never more than 5 m from the station |
| ALIGN | Centres the person in the image (turns, then short pulses) |
| IDENTIFY | Waits up to 5 s for an enrolled name |
| DECLINE | Not enrolled: "Hmm, I am not looking for you. Have a nice day!"; not engaged again while tracked |
| GREET | Waves a front paw and greets by name through `/speak` |
| GUIDE | Nav2 to the destination; the guest's LiDAR track must stay within 3.5 m (checked after 4 s) |
| WAIT_FOR_PERSON | The guest fell behind: stops, turns to where they were, calls them; walks on when they are within 2 m, gives up after 30 s |
| ARRIVE | Says goodbye |

Four rules shape the graph: every visit ends back at the station; losing the camera is not losing the person (LOST_FACE goes back to ORIENT, no 360° search); only enrolled people are guided; the robot checks that its guest follows. Details per state, every spoken line, privacy notes: [guide_dog_host/README.md](guide_dog_host/README.md).

### Patrol mission state machine

`guide_dog_patrol`, the camera-only mission:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PATROL: START (/start_mission)
    PATROL --> SCAN: waypoint reached
    PATROL --> PATROL: abort (next waypoint)
    PATROL --> ALIGN: person seen (navigation cancelled)
    SCAN --> ALIGN: FACE_DETECTED
    SCAN --> PATROL: NO_FACE
    ALIGN --> GREET: ALIGNED
    ALIGN --> SCAN: LOST_FACE
    GREET --> GUIDE: SPOKEN / FAILED
    GUIDE --> ARRIVE: goal reached
    GUIDE --> IDLE: abort / cancel
    ARRIVE --> IDLE: DONE
```

| State | What it does |
|---|---|
| IDLE | Waits for `/start_mission` |
| PATROL | Sends the next patrol waypoint to Nav2; cancels navigation after 3 person detections in a row |
| SCAN | Turns in place 360° (IMU yaw from `/sportmodestate`) looking for a person with confidence > 0.75 |
| ALIGN | Turns to face the person. Each detection becomes a target heading in the IMU yaw frame, and a 50 Hz controller turns to it (see [Perception](#perception)). Coming from PATROL, it first waits for the robot to stop walking |
| GREET | Speaks a greeting through `/speak` |
| GUIDE | Navigates to the fixed destination |
| ARRIVE | Announces arrival |

Both state machines show live in the YASMIN viewer web UI.

### Data flow (host mode)

```mermaid
flowchart LR
  HES["Hesai XT16<br/>360°, 10 Hz"] -->|"/lidar_points"| TRK["lidar_tracker"]
  HES -->|"/lidar_points"| SLC["scan slices"]
  SLC -->|"/scan, /scan_loc"| NAV["AMCL + Nav2"]
  NAV -->|"map, AMCL pose, TF"| TRK
  TRK -->|"/lidar_tracker/tracks"| FSM["host_fsm"]
  RS["RealSense"] -->|"image"| PER["face_recognition_node"]
  PER -->|"/detected_face"| FSM
  IMU["Go2 /sportmodestate"] -->|"IMU yaw"| FSM
  FSM -->|"navigate_to_pose"| NAV
  NAV -->|"/cmd_vel"| BR["cmd_vel_bridge"]
  FSM -->|"/cmd_vel for turns"| BR
  BR -->|"sport API Move"| GO2["Go2"]
  FSM -->|"sport API Hello: the wave"| GO2
  FSM -->|"/speak, /announce"| TTS["tts_node"]
  TTS -->|"audio hub"| GO2
```

The patrol mission is the same without `lidar_tracker` and with `perception_node` in place of the face node.

<details>
<summary>All interfaces (topics, services, actions)</summary>

| Interface | Type | Producer → consumer |
|---|---|---|
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | RealSense → perception |
| `/detected_face` | `guide_dog_interfaces/DetectedFace` | perception → host: ORIENT, APPROACH, ALIGN, IDENTIFY; patrol: PATROL, SCAN, ALIGN |
| `/lidar_tracker/tracks` | `PointCloud2` (x y z rgb id vx vy state candidate moving, in `odom`) | `lidar_tracker` → `host_fsm` |
| `/speak` | `guide_dog_interfaces/srv/Speak` | GREET, DECLINE, WAIT_FOR_PERSON, ARRIVE → `tts_node` (returns once the phrase has played) |
| `/announce` | `std_msgs/String` | status lines → `tts_node` (fire and forget) |
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose` action | GO_HOME, APPROACH, GUIDE, RETURN (patrol: PATROL, GUIDE) → Nav2 |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2, and turning in place (host: ORIENT, APPROACH, ALIGN, IDENTIFY, WAIT_FOR_PERSON; patrol: SCAN, ALIGN) → `cmd_vel_bridge` |
| `/api/sport/request`, `/api/sport/response` | Go2 sport API | `cmd_vel_bridge` (Move), GREET (Hello) ↔ Go2 |
| `/lidar_points` → `/scan`, `/scan_loc` | `PointCloud2` → `LaserScan` | Hesai → costmaps (`/scan`), AMCL/SLAM (`/scan_loc`), and `lidar_tracker` |
| `/utlidar/robot_odom`, `/lowstate`, `/sportmodestate` | Go2 topics | robot → TF, joint states, turning (IMU yaw) |
| `/start_mission` | `std_srvs/Trigger` | operator → IDLE |

</details>

### LiDAR tracker

`lidar_tracker` turns each Hesai scan into tracks, in 6-7 ms on the Jetson's CPU:

```mermaid
flowchart LR
  A["~64,000 points"] --> B["Filter, deskew,<br/>10 cm voxels"]
  B --> C["Map match:<br/>fixes AMCL's pose<br/>every scan"]
  C --> D["Foreground:<br/>off the map's walls"]
  D --> E["Clusters,<br/>split merged ones"]
  E --> F["Shape filter:<br/>person-shaped =<br/>candidate"]
  F --> G["Kalman tracking,<br/>Hungarian pairing:<br/>IDs and velocities"]
```

It never calls anything a person: a track whose shape fits a person is a **candidate**, and the camera decides. The steps, parameters and measurements are in [guide_dog_tracking/README.md](guide_dog_tracking/README.md); and the maths in [guide_dog_tracking/ALGORITHMS.md](guide_dog_tracking/ALGORITHMS.md).

### Perception

Two nodes publish `DetectedFace` (`center_offset_x` in [-1, 1], positive means right of centre; the message `header` is the camera frame's capture time):

| Node | Package | What | Speed |
|---|---|---|---|
| `face_recognition_node` | `guide_dog_face_recognition` | Person boxes (YOLOv8n) and faces (InsightFace SCRFD + ArcFace). `name` is an enrolled name, `"Unknown"` (a face nobody enrolled) or `"Person"` (a body, no face) | TensorRT on the GPU by default, 9-35x faster than on the CPU; falls back to the CPU without the engines. `max_rate` 10 frames/s |
| `perception_node` | `guide_dog_person_detector` | The most confident COCO "person" (confidence > 0.5), as `name="Person"` | ONNX Runtime on the CPU, about 3.7 detections/s |

Host mode uses the face node (`perception:=face`, the default); the patrol mission uses `perception_node` (it treats any name other than `"Unknown"` as a target).

Detections arrive 0.2-0.45 s after the frame was taken, while the robot may be turning. So both missions turn by **IMU heading**, not by the image offset:

- Each detection becomes a heading: the `/sportmodestate` yaw at the frame's capture time, plus the person's bearing in the image (RealSense 1280x720, about ±35°).
- A 50 Hz controller turns the robot to that heading. The Go2 ignores slow turn commands, so host mode turns at 0.6-0.8 rad/s and does the last degrees in short pulses sized to the error.
- Host mode compares the camera's heading with the LiDAR track's heading: within 10°, the camera's person is that track.

Changing the `DetectedFace` fields or the meaning of `name` affects both missions. After changing the message, rebuild and restart the perception node and the state machine together.

### Speech

The Jetson has no speaker, so `tts_node` synthesizes each phrase to a WAV, uploads it to the Go2 audio hub over DDS once, and plays it by file ID. Uploaded clips stay on the robot, so only the first use of a new phrase is slow (about 5 to 9 s).

- The default voice is Google TTS (gTTS), which needs internet access. If Google is unreachable, the node falls back to espeak-ng for that phrase. Run with `engine:=espeak` to stay fully offline.
- The Go2 only plays a clip to the end while a WebRTC client is connected. `go2_rtc_keepalive` holds that session open, so **the Unitree mobile app cannot connect while the system is running**.

> [!CAUTION]
> **Privacy:** with the default gTTS engine, the text of every new phrase is sent to Google through an unofficial endpoint. In host mode that includes the greeting with an enrolled person's name, the first time it is said. Use `engine:=espeak`, or `speak_names: false` in `host_mission.yaml`, to keep names on the robot.

## Setup

### Hardware and network

| Device | Address |
|---|---|
| Go2 | `192.168.123.161` |
| Jetson (`eth0`) | `192.168.123.18` |
| Operator laptop | `192.168.123.100` |

Sensors: Hesai XT16 LiDAR on the back and Intel RealSense camera in front, both connected to the Jetson. gTTS reaches the internet through the laptop. The laptop's setup (CycloneDDS, RViz): [laptop/README.md](laptop/README.md).

### Prerequisites

- ROS 2 Foxy at `/opt/ros/foxy`
- `~/cyclonedds_ws`: CycloneDDS 0.10.2 and `rmw_cyclonedds_cpp`, built as described in the unitree_ros2 README. The Go2 only talks to this RMW version.
- ROS packages:
  ```bash
  sudo apt install ros-foxy-navigation2 ros-foxy-nav2-bringup \
      ros-foxy-nav2-regulated-pure-pursuit-controller ros-foxy-slam-toolbox \
      ros-foxy-pointcloud-to-laserscan ros-foxy-robot-state-publisher ros-foxy-xacro \
      ros-foxy-cv-bridge ros-foxy-tf2-geometry-msgs ros-foxy-velodyne-description
  ```
- System libraries: `libespeak-ng1`, `nlohmann-json3-dev`, `libssl-dev`, and librealsense2
- Person detection (`perception_node`): ONNX Runtime for the system Python 3.8 (`/usr/bin/python3 -m pip install --user onnxruntime==1.19.2`, the version on the robot). PyTorch and `ultralytics` are not needed.
- Face recognition (`face_recognition_node`, host mode):
  ```bash
  PYENV_VERSION=system /usr/bin/python3 -m pip install --user -r src/guide_dog_face_recognition/requirements.txt
  ```
  The InsightFace models download on first use; details in [its README](guide_dog_face_recognition/README.md#setup-once).
- Audio helpers: a Python 3.10 or newer (the setup script defaults to pyenv's 3.11.9)

### Workspace

```
~/unitree_ros_ws/
├── src/        this repository (third-party packages included)
└── venv/       Python venv for gTTS and the WebRTC keepalive (created below)
```

```bash
git clone https://github.com/Janith-Chamikara/Guide_Dog_Go2.git ~/unitree_ros_ws/src
```

### Build

Source the underlay first (the start scripts do this themselves):

```bash
source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Then build:

```bash
cd ~/unitree_ros_ws
colcon build --packages-up-to guide_dog_host       # host mode and everything it needs (includes the patrol mission's packages)
src/guide_dog_audio/scripts/setup_venv.sh          # once: creates venv/ (needs internet)
source install/setup.bash
ros2 run guide_dog_face_recognition build_trt_engines.sh   # once per Jetson: the face node's GPU engines
```

Notes:

- `guide_dog_host` depends on `guide_dog_bringup`, `guide_dog_tracking` and `guide_dog_face_recognition`, so `--packages-up-to guide_dog_host` builds the whole robot stack. For the patrol mission alone, `--packages-up-to guide_dog_bringup` is enough.
- Rebuild `guide_dog_interfaces` first after changing `.msg` or `.srv` files, and `unitree_msgs` before anything that uses `unitree_go` or `unitree_api`.
- The build also builds the patched `nav2_behavior_tree`. Add `--cmake-args -DBUILD_TESTING=OFF` to skip its tests.
- Launch files, parameter files and maps are installed copies. Rebuild the package after editing them (`guide_dog_host` for `host_mission.yaml`, `guide_dog_navigation` for Nav2 params and maps).
- The Jetson is slow. Avoid rebuilding `realsense-ros` and `yasmin` unless you changed them, for example:
  ```bash
  colcon build --packages-select guide_dog_interfaces guide_dog_tracking guide_dog_host guide_dog_face_recognition
  ```
- On the robot, `python3` is pyenv's 3.11, which has no `rclpy`. If `ros2` CLI tools fail, set `PYENV_VERSION=system`.

## Running

### Host mode

```bash
source ~/unitree_ros_ws/install/setup.bash
ros2 launch guide_dog_host robot_host.launch.py watch_only:=true   # first time at a new station: WATCH only logs, nothing moves
ros2 launch guide_dog_host robot_host.launch.py                    # the real thing
```

Then [set the initial pose and start](#start-a-mission).

| Launch file | Starts |
|---|---|
| `robot_host.launch.py` | Everything: `base.launch.py` (LiDAR, TF, `cmd_vel_bridge`), `navigation.launch.py` (AMCL, Nav2), then after `app_delay` (10 s) `host_mission.launch.py` |
| `host_mission.launch.py` | The app layer next to an already running base and Nav2: `lidar_tracker`, RealSense and perception, `tts_node`, `go2_rtc_keepalive`, `yasmin_viewer`, `host_fsm` |

| Argument | Default | Effect |
|---|---|---|
| `perception` | `face` | `face`: `face_recognition_node` (every person, names for enrolled faces). `person`: `perception_node` (no names, so nobody is guided) |
| `watch_only` | `false` | GO_HOME does not walk, and WATCH only logs whom it would engage. Use it first at a new station |
| `host_params_file` | `config/host_mission.yaml` | `host_fsm`'s parameters (not `params_file`, which Nav2's launch also uses) |
| `controller`, `map`, `viewer_host`, `viewer_port`, `app_delay` | as in `robot.launch.py` | |

> [!WARNING]
> Never run host mode and the patrol mission at the same time: both offer `/start_mission` and both drive `/cmd_vel` and Nav2.

### Patrol mission

```bash
ros2 run guide_dog_bringup start_robot.sh
```

This sources the workspaces, refuses to start if SLAM, Nav2 or the Hesai driver is already running, stops the old `go2-cmdvel-bridge` and `go2-odom-to-tf` systemd services if they are active, and runs `robot.launch.py`:

1. `base.launch.py`: Hesai driver, `robot_state_publisher`, joint states, `odom_to_tf`, static TFs, `cmd_vel_bridge`
2. `navigation.launch.py`: LiDAR scan slices, map server, AMCL, Nav2
3. `guide_dog.launch.py` after 10 s: YASMIN viewer, `tts_node`, `go2_rtc_keepalive`, `main_fsm`, and with `camera:=true` the RealSense driver and `perception_node`

| Option | Default | Effect |
|---|---|---|
| `camera:=true` | `false` | Also start the RealSense driver and person detection. Without it the robot only patrols: it never stops for a person |
| `NAV2_CONTROLLER=rpp` (env) or `controller:=rpp` | `dwb` | Use Regulated Pure Pursuit instead of DWB |
| `map:=<path to yaml>` | `floor_15.yaml` | Map to localize on. The patrol waypoints are `floor_15` coordinates |
| `app:=false` | `true` | Start only the base and Nav2 |
| `app_delay:=<seconds>` | `10.0` | Wait before starting the app layer |
| `monitor:=true` | `false` | Also log the run with `system_monitor` (see below) |

Example: `NAV2_CONTROLLER=rpp ros2 run guide_dog_bringup start_robot.sh camera:=true`

Two launch files fix the `camera` option, for use with `ros2 launch` (unlike `start_robot.sh`, they don't check for conflicting processes): `robot_patrol.launch.py` (patrol and 360° scans, no camera) and `robot_camera.launch.py` (the full patrol mission). The other `robot.launch.py` options pass through.

### Start a mission

AMCL starts without an initial pose (`set_initial_pose: false`), so set one with RViz's "2D Pose Estimate" on the laptop first. Then:

```bash
ros2 service call /start_mission std_srvs/srv/Trigger
```

### State viewer

Open http://192.168.123.18:8000 from the laptop. The viewer must bind to an address of the Jetson (`viewer_host`), not the laptop's.

### Parts on their own

| What | Command |
|---|---|
| Patrol app layer, base and Nav2 already running | `ros2 launch guide_dog_bringup guide_dog.launch.py viewer_host:=0.0.0.0 viewer_port:=8000` |
| LiDAR tracker, base and Nav2 already running (`start_robot.sh app:=false`) | `ros2 launch guide_dog_tracking lidar_tracker.launch.py`; RViz configs: `laptop/rviz/simple.rviz` or `laptop/rviz/tracking.rviz` |
| Face recognition with the camera | `ros2 launch guide_dog_face_recognition face_recognition.launch.py` (add `camera:=false debug_image:=true` next to a running camera) |
| Person detection only | `ros2 launch realsense2_camera rs_launch.py initial_reset:=true`, then `ros2 run guide_dog_person_detector perception_node` |

`perception_node` loads the ONNX model installed with `guide_dog_person_detector` (`share/guide_dog_person_detector/models/yolov8n_384x640.onnx`; override with `model_path`) and exits if the file is missing or not an `.onnx` file. It takes about 140 ms per frame on the CPU with `num_threads` 2 (the default, which leaves the other cores to Nav2). PyTorch was dropped because on the Jetson's CPU it took 0.7 to 1.4 s per frame. <details>
<summary>How the <code>.onnx</code> model was exported</summary>

The `.onnx` file was exported with ultralytics 8.3.168:

```python
# YOLO_AUTOINSTALL=false; ultralytics downloads yolov8n.pt
from ultralytics import YOLO
YOLO('yolov8n.pt').export(format='onnx', imgsz=[384, 640], opset=12, simplify=False)
```

</details>

### System monitor log

`system_monitor` (`guide_dog_monitor`) is off by default. Add `monitor:=true` to log a run (it is part of `base.launch.py`, so this works for the robot and mapping launches), or start it next to a running system:

```bash
ros2 run guide_dog_bringup start_robot.sh monitor:=true
ros2 run guide_dog_monitor system_monitor      # standalone: watches every --ros-args process
```

<details>
<summary>What each run logs</summary>

Each run gets a log directory `~/.ros/log/system_monitor_<date>-<time>/`:

| File | Contents |
|---|---|
| `info.txt` | The Jetson at start: model, L4T, power mode, cores, RAM, disk, boot time and uptime, load, code version (git commit of `src/`), launch command |
| `system.csv` | Every 5 s: uptime, load average, CPU (total, busiest core, clock), memory and swap, free disk, GPU, every thermal zone, `eth0` traffic and drops, the CPU (in cores) and memory of the whole launch, and from `/lf/lowstate` the battery (%, voltage, current, temperature, lowest cell) and the hottest motor |
| `processes.csv` | Every 5 s: CPU (% of one core, like `top`), memory and threads of each process of the launch, plus the busiest other processes |
| `events.log` | Nodes that start or exit, and warnings: load above the core count, under 1 GiB of memory, any zone above 85 °C, under 5 GB of disk, battery under 20 %, a motor above 70 °C, no `/lf/lowstate` for 3 s |
| `summary.txt` | Written on Ctrl-C: averages and peaks, battery used, and the CPU and memory of each node |

</details>

The console also gets one status line a minute. The thresholds, `period_sec` and `summary_sec` are parameters of the node. It uses about 2 % of one core at the default 5 s period.

## Enrolling a person

The robot recognises people by face only after they are enrolled. Host mode guides only enrolled people, and greets them by name; everyone else hears "Hmm, I am not looking for you". Full details, options and warnings: [`guide_dog_face_recognition/README.md`](guide_dog_face_recognition/README.md).

> [!IMPORTANT]
> **Ask first.** A face embedding is biometric data. Enrol only people who agreed, and tell them that it is stored on the robot (`~/.ros/guide_dog_face_db.npz`, never in this repository), that the robot says their name out loud, and that with the default voice (Google TTS) the greeting with their name is sent to Google the first time it is said.

1. Start only the camera (a running host mode would turn to the person and greet them):
   ```bash
   ros2 launch realsense2_camera rs_launch.py initial_reset:=true
   ```
2. Enrol, with the name the robot should say:
   ```bash
   ros2 run guide_dog_face_recognition enroll_faces camera "Alex"
   ```
   The person stands alone in front of the robot, 1.5-4 m away, looking at the camera and turning their head a little; the tool takes 10 samples and saves them. From photos instead: `enroll_faces photos <dir>` with one folder per person (`<dir>/Alex/*.jpg`).
3. For host mode, store their greeting on the robot for offline use: with the robot launch stopped and internet available, run `tools/host/cache_phrases.sh` from the workspace root.

A running `face_recognition_node` picks up the change within 2 s. To see who is enrolled, or to remove someone who no longer uses the robot or withdraws their agreement:

```bash
ros2 run guide_dog_face_recognition enroll_faces list
ros2 run guide_dog_face_recognition enroll_faces remove "Alex"
```

> [!NOTE]
> The face models (InsightFace `buffalo_l`) are licensed for non-commercial research only; check the terms before any other use.

## Building a new map

```bash
ros2 run guide_dog_bringup start_mapping.sh
```

This starts the base and SLAM Toolbox on `/scan_loc`, the same LiDAR slice AMCL uses. Walk the robot through the floor with the remote, then save `<name>.pgm` and `<name>.yaml` into `guide_dog_navigation/maps/` from another shell:

```bash
cd ~/unitree_ros_ws/src/guide_dog_navigation/maps
ros2 run guide_dog_navigation save_map <name>
```

Rebuild `guide_dog_navigation` (`colcon build --packages-select guide_dog_navigation`) to install the new `.pgm` and `.yaml` files, then pass `map:=<path to yaml>` at launch (or update the default `floor_15.yaml` path in `guide_dog_navigation/launch/navigation.launch.py` and `robot_host.launch.py` / `robot.launch.py`; Nav2 parameters live in `guide_dog_navigation/config/`). Finally, update the points that are in map coordinates: the station and destination in `guide_dog_host/config/host_mission.yaml`, and the patrol waypoints and guide destination of `guide_dog_patrol` (see [Configuration](#configuration)). The LiDAR tracker uses the same map, so a map that matches the floor well also matters for it.

## Configuration

| What | Where |
|---|---|
| **Host mode**: station, destination and its spoken name, WATCH rules, APPROACH, follow check, wave, names in greetings | `guide_dog_host/config/host_mission.yaml` (`map` frame coordinates) |
| What the robot says in host mode | `guide_dog_host/include/guide_dog_host/quotes.hpp` |
| LiDAR tracker parameters | `guide_dog_tracking/config/lidar_tracker.yaml` |
| Face recognition (thresholds, GPU, rate) | `face_recognition_node` parameters (`similarity_threshold`, `use_gpu`, `max_rate`); see its README |
| Patrol waypoints | `guide_dog_patrol/src/states/patrol_state.cpp` (`map` frame, `floor_15` coordinates) |
| Patrol guide destination | `guide_dog_patrol/src/states/guide_state.cpp` |
| Nav2 parameters | `guide_dog_navigation/config/nav2_params_dwb.yaml`, `nav2_params_rpp.yaml`. Keep them in sync outside `controller_server.FollowPath` and the local inflation layer |
| Patrol person-detection debounce | `min_detections_`, `max_detection_gap_sec_` in `guide_dog_patrol/include/guide_dog_patrol/states/patrol_state.hpp` |
| Patrol ALIGN controller (gain, yaw rate range, tolerances, settle time, timeouts, camera field of view) | `guide_dog_patrol/include/guide_dog_patrol/states/align_state.hpp` |
| YOLO model and CPU threads (`perception_node`) | parameters `model_path` (must be an `.onnx` file), `num_threads` (default 2) |
| Velocity limits and smoothing | `cmd_vel_bridge` parameters (`max_vx`, `max_vy`, `max_wz`, `accel_*`, `decel_*`, `smooth`) in `guide_dog_base/src/cmd_vel_bridge.cpp` |
| Speech engine and voice | `tts_node` parameters (`engine`, `gtts_lang`, `voice`, `rate_wpm`, `rtc_wait_sec`) |
| LiDAR mounting | `guide_dog_bringup/config/hesai_xt16.yaml` |
| DDS network setup | `guide_dog_bringup/config/cyclonedds_eth.xml` |

To add a state: a header in `include/<package>/states/`, a source in `src/states/`, add it to `add_executable` in `CMakeLists.txt`, and wire it up in `setup_state_machine()` (`host_fsm.cpp` for host mode, `main_fsm.cpp` for the patrol mission).

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| Phantom obstacles, AMCL jumps, DWB reports "Resulting plan has 0 poses" | The LiDAR cloud is not rotated. The Hesai driver must run with `guide_dog_bringup/config/hesai_xt16.yaml`, which rotates it by yaw 90°. The map, AMCL, costmaps and the tracker all expect that rotation |
| `lidar_tracker` logs "Foreground off" | It says why: no map yet, no initial pose (set it in RViz), or the scan does not match the map (AMCL's pose more than 0.4 m or 5° off, or too few points on walls). No foreground means no tracks |
| Host mode never engages anyone | People must be person-shaped candidates, within 6 m, and have walked at least 1 m since the tracker first saw them; someone already standing there when the robot arrives is not engaged until they move. Check `/lidar_tracker/tracks` in RViz, and run with `watch_only:=true` to see WATCH's reasons in the log |
| Host mode turns to people but always declines them | Nobody is enrolled, or the face is not recognised. `enroll_faces list`; see [Enrolling a person](#enrolling-a-person) |
| `host_fsm` sends GO_HOME to (0, 0) | It got the wrong parameter file. Use `host_params_file`, not `params_file` (launch arguments are global on Foxy). It logs an error at start when the station and destination are both (0, 0) |
| Two state machines answer `/start_mission` | Host mode and the patrol mission both running. Start only one |
| Two `/cmd_vel` bridges running (for example the old `go2-cmdvel-bridge` service) | Both would drive the robot. Only the one in `base.launch.py` should run; keep the systemd service disabled |
| Nothing moves the robot outside the launch files | Expected: `cmd_vel_bridge` only runs inside the robot and mapping launches |
| Speech stops after a fraction of a second | No WebRTC session is open. Check that `go2_rtc_keepalive` is running and that the Unitree app is not connected |
| First use of a phrase is slow | Expected: the phrase is generated and uploaded once (about 5 to 9 s), then cached on the robot. `tools/host/cache_phrases.sh` stores host mode's lines in advance |
| Nav2 aborts with "transform too old" | DDS multicast lag on `eth0`. Use the shipped `cyclonedds_eth.xml`, which limits multicast to discovery (`AllowMulticast=spdp`) |
| `ros2` CLI errors about `rclpy` | pyenv's Python is active. Set `PYENV_VERSION=system` |
| Nav2 reports a goal reached immediately, or the robot keeps driving while the FSM is IDLE | The patched `nav2_behavior_tree` is not loaded. Build it and source `~/unitree_ros_ws/install/setup.bash` before starting Nav2 (the start scripts do) |
| `perception_node` exits at startup | The model file is missing or is not an `.onnx` file. Rebuild `guide_dog_person_detector` or check `model_path` |
| Face recognition is slow | The TensorRT engines are missing, so it runs on the CPU. Build them: `ros2 run guide_dog_face_recognition build_trt_engines.sh` |

## Known limitations

- **Host mode**:
  - The station and destination are `floor_15` coordinates; set them in `host_mission.yaml` for another floor.
  - Nothing checks before GREET that the person is still close and not leaving, so someone who walked towards the robot and then on past it can still be greeted.
  - WATCH ignores served or declined people by track ID only; after a lost and new track, the same person can be engaged again.
  - Groups are served one person at a time; APPROACH walks at Nav2's speed; one station only.
- **Tracker**: the "moving" flag is unreliable while the robot itself moves (WATCH does not use it). Far static objects can become candidate tracks; WATCH's "walked 1 m" rule keeps them from being engaged.
- **Patrol mission**: waypoints and the guide destination are hardcoded for `floor_15`, without yaw. With `perception_node` there is no face recognition: any detected person is a target. The Go2 did not turn at commanded yaw rates up to about 0.3 rad/s, so patrol ALIGN (minimum 0.15 rad/s) can stop a few degrees off and alternate with SCAN; host mode solved this with pulses.
- **Tests**: there are no functional tests. The Python packages only have the standard ament lint tests. `colcon test` for `guide_dog_person_detector` crashes before running (the setuptools in `~/.local` ships a typeguard pytest plugin that the system pytest rejects), so run the linters directly:
  ```bash
  ament_flake8 src/guide_dog_person_detector && ament_pep257 src/guide_dog_person_detector
  ```
- **Licences**: the YOLOv8n person model is AGPL-3.0 and the InsightFace face models are non-commercial; see [License](#license).

## Documentation

| Document | What |
|---|---|
| [guide_dog_host/README.md](guide_dog_host/README.md) | Host mode: running, states, every spoken line, privacy |
| [guide_dog_host/OVERVIEW.md](guide_dog_host/OVERVIEW.md) | How the host code works, state by state |
| [guide_dog_host/STATION.md](guide_dog_host/STATION.md) | How the robot behaves at the station, and what it did on the robot |
| [guide_dog_host/ALGORITHMS.md](guide_dog_host/ALGORITHMS.md) | The host maths: track geometry, miss distance, camera-LiDAR matching, turning, APPROACH |
| [guide_dog_host/NAV2_GOALS.md](guide_dog_host/NAV2_GOALS.md) | Why APPROACH and GUIDE run their own Nav2 goal loop |
| [guide_dog_tracking/README.md](guide_dog_tracking/README.md), [OVERVIEW.md](guide_dog_tracking/OVERVIEW.md), [ALGORITHMS.md](guide_dog_tracking/ALGORITHMS.md) | The LiDAR tracker: pipeline and parameters with measurements, the plain-language story, the maths |
| [guide_dog_face_recognition/README.md](guide_dog_face_recognition/README.md), [GPU.md](guide_dog_face_recognition/GPU.md) | Face recognition, enrolling, the GPU engines |
| [laptop/README.md](laptop/README.md) | The operator laptop's setup |

## License

The `guide_dog_*` packages are licensed under the [Apache License 2.0](LICENSE).

The third-party folders keep their own licenses; see [THIRD_PARTY.md](THIRD_PARTY.md).

## Acknowledgements

Built with [ROS 2](https://docs.ros.org/en/foxy/), [Nav2](https://navigation.ros.org/), [YASMIN](https://github.com/uleroboticsgroup/yasmin), [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) and [InsightFace](https://github.com/deepinsight/insightface). The LiDAR tracker reuses ideas from Olson's real-time correlative scan matching (ICRA 2009) and from Kuhn's Hungarian method (1955); its code is written new.

<p align="center"><sub>Guide Dog Go2 · a robot host on the Unitree Go2</sub></p>
