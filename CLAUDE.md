# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

ROS 2 Jazzy + Gazebo Harmonic workspace for a Unitree Go2 "guide dog" robot. The robot patrols waypoints, detects a person with YOLOv8, turns to face them, greets them via TTS, and guides them to a goal using Nav2.

This directory (`src/`) is the git repo; the colcon workspace root is the parent directory (`~/dog_v1_ws`), where `build/`, `install/`, `log/` and `sim_results/` live. Branches: `simulation` (current, sim-only packages), `hardware` (real robot; sim-specific files removed), `main`, `demo_01`.

## Build and run

Run from the workspace root (`~/dog_v1_ws`), not `src/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build                                        # all packages
colcon build --packages-select guide_dog_mission    # single package
source install/setup.bash
```

`<ws>/venv/` (workspace root, outside the repo) is a Python venv with `ultralytics` and `gTTS` (pinned 2.5.4, as on `feat/host_mode`), created with `--system-site-packages`. It needs a `COLCON_IGNORE` file so colcon does not scan it.

Tests are the ament lint defaults only (flake8, pep257, copyright for Python packages; `ament_lint_auto` for C++ with copyright and cpplint disabled):

```bash
colcon test --packages-select guide_dog_audio && colcon test-result --verbose
```

`ros2 launch guide_dog_bringup bringup.launch.py` (args `auto_start:=true`, `viewer:=false`, `mission_delay:=35.0`, `venv:=`, `perception_dir:=`, plus the slam args) runs everything below in one launch. It sets the venv `PYTHONPATH` and the perception CWD itself, and delays `main_fsm` until Nav2 is up.

Manual bringup (each in its own sourced terminal):

```bash
ros2 launch unitree_go2_slam slam.launch.py          # Gazebo + CHAMP + EKF + Nav2 (with saved map) + RViz
                                                     # args: world:=, map:=, params_file:=, headless:=true (no GUI/RViz)
ros2 run guide_dog_perception perception_node        # needs ultralytics; loads yolov8n.pt from the CWD
ros2 run guide_dog_audio tts_node                    # gTTS (venv PYTHONPATH), plays with pw-play; -p play:=false for no sound
ros2 run guide_dog_mission main_fsm
ros2 service call /start_mission std_srvs/srv/Trigger   # IDLE -> PATROL
```

AMCL starts at the spawn pose (map origin) via `set_initial_pose` in the Nav2 params, so no "2D Pose Estimate" click is needed unless the robot is moved. Do not run `unitree_go2_sim` and `slam.launch.py` together (or leave nodes from one running): the plain sim's CHAMP EKF also publishes `/odom` and `odom -> base_footprint`. `unitree_go2_sim` (`unitree_go2_launch.py`, args `rviz:=true`, `world:=...`) is the plain sim without SLAM/Nav2. To make a new map, use `teleop_twist_keyboard`, then `ros2 run nav2_map_server map_saver_cli -f src/guide_dog_sim_worlds/maps/<world> --ros-args -p use_sim_time:=true`.

## Architecture

**Locomotion / sim stack** (`unitree_go2_description`, `unitree_go2_sim`, `unitree_go2_slam`, `champ`, `champ_base`, `champ_msgs`):
- `champ`/`champ_base` are the vendored CHAMP quadruped controller. `quadruped_controller_node` turns `/cmd_vel` into joint efforts via `gz_ros2_control`.
- `slam.launch.py` is the main bringup. It uses staged `TimerAction` delays (controller spawners at 20 s and 25 s, Nav2 at 30 s), so expect about 30 s before navigation is ready.
- Odometry is Gazebo ground truth (`/odom`, zero covariance) fed into a `robot_localization` EKF (`footprint_to_odom_ekf`) that fuses x, y **and yaw**. Without absolute yaw the EKF's heading variance grows without bound and gait sway flipped the heading by 100+ degrees. `/odom` must have exactly one publisher (the bridge).
- `body_tilt_tf` publishes `base_footprint -> base_link` from the bridged IMU: the trunk's real height (0.241 m standing, not the 0.375 m spawn height) plus roll and pitch. `pointcloud_to_laserscan` cuts `/scan` in the level `base_footprint` frame (0.15-1.5 m above the floor, `range_min` 0.45 m to drop the robot's own legs). Cutting it relative to a static, level `base_link` filled scans with floor hits whenever the trunk tilted.
- The VLP-16 sees nothing within 0.5 m of itself, so the costmaps never clear within 0.7 m of the robot centre (`raytrace_min_range`) and never treat empty beams as free.
- Launch args `world` (default `guide_dog_sim_worlds/worlds/room_human_aligned.world`: Sophie, a HUMOTO actor, stands at (3.5, 0) facing the robot, drinking from a mug; `room.world` there has a Fuel actor), `map` (default `guide_dog_sim_worlds/maps/room_human_aligned.yaml`, the arena) and `params_file` (default `config/nav2/nav2_params.yaml`). All worlds and maps live in `guide_dog_sim_worlds`; `slam.launch.py` looks that package up at run time without declaring it, because `guide_dog_sim_worlds`'s `world.launch.py` includes `slam.launch.py`.
- `config/nav2/nav2_params.yaml` is tuned from the Nav2 Jazzy defaults (changed lines are marked `Go2:`). CHAMP silently caps commands at 0.3 m/s forward, 0.25 m/s sideways and 0.5 rad/s (`config/gait/gait.yaml`), and the smoother, behaviors and controller all respect those caps. The controller is a rotation shim plus regulated pure pursuit at 10 Hz. MPPI lost in trials because trot sway in the velocity feedback made it weave. AMCL uses the omni motion model even for forward-only control, because the diff model turned gait sway into heading noise.
- Navigate-to-pose runs `config/nav2/navigate_to_pose_go2.xml`. It walks to the goal with any heading (`FollowPath` + `general_goal_checker`), then turns on the spot to the goal heading (`TurnToGoal` + `goal_heading_checker`), and stops replanning within `goal_reached_tol` (0.8 m) of the goal. Every new path resets the goal checker's and the rotation shim's separate "position reached" latches. Doing both in one `FollowPath` stalled whenever the two latches disagreed at the edge of the tolerance. With two goal checkers loaded, every `FollowPath` in a tree must set `goal_checker_id`; `navigate_through_poses_go2.xml` does, and ends with any heading. The mission's goals use yaw 0 (`patrol_state.cpp` leaves the orientation unset), so the robot turns to face +x at each waypoint.
- The physical robot runs ROS 2 Foxy, whose Nav2 has none of the rotation shim, velocity smoother, collision monitor, `IsPathValid`/`GlobalUpdatedGoal` BT nodes or plugin-style AMCL motion models used here; this params file needs a Foxy port before it can run on the robot.

**Mission layer** (`guide_dog_*`):
- `guide_dog_mission`: C++ YASMIN state machine in `main_fsm.cpp`. The transition table is defined in `setup_state_machine()`. One state class per file in `src/states/` plus a header in `include/guide_dog_mission/states/`; new states must also be added to `add_executable` in `CMakeLists.txt`. All states share one node (a non-owning `shared_ptr` to `this`). `main()` spins a `MultiThreadedExecutor` on a separate thread while `run()` blocks on `sm->execute()`, so state subscriptions receive callbacks during blocking execution. Monitor with `yasmin_viewer` (FSM name `Guide_Dog_FSM`).
- Flow: `IDLE` (`/start_mission` Trigger service) → `PATROL` (Nav2 `NavigateToPose` over hardcoded waypoints in `patrol_state.cpp`; a `/detected_face` message cancels the goal, giving `CANCEL` → `ALIGN`) → `SCAN` (360° spin on `/cmd_vel`, using `/odom` yaw) → `ALIGN` (P-controller on `center_offset_x`) → `GREET` (`/speak`) → `GUIDE` (Nav2 to the goal) → `ARRIVE` → `IDLE`.
- State subscriptions are created in constructors and stay alive for the whole run. `PatrolState` uses an `is_active_` flag so `/detected_face` is ignored when it is not executing; other states do not yet, so they still receive callbacks while inactive.
- `guide_dog_interfaces`: `msg/DetectedFace` (name, confidence, normalized `center_offset_x/y` in [-0.5, 0.5]) and `srv/Speak` (text → success).
- `guide_dog_perception`: subscribes `/d455/image` and publishes `/detected_face` for the highest-confidence COCO "person" (class 0, conf > 0.5). Despite the message name, it detects people, not faces.
- `guide_dog_audio`: `tts_node` speaks with Google TTS (gTTS, imported from the venv) on this computer's speakers (`pw-play`).
  - **Interface:** a `/speak` service (returns once played) and an `/announce` topic (host mode's status lines).
  - **Network:** gTTS needs internet and sends every phrase to Google.
  - **Simpler than the robot's node** on `feat/host_mode` by design: no WAV conversion, audio-hub upload or phrase cache, as those exist only for the Go2's speaker. It just plays each phrase locally.
- `guide_dog_host`: the host-mode mission (`host_fsm`), copied from `feat/host_mode` @ `670295e` together with that branch's `guide_dog_interfaces` (`DetectedFace` gained a `std_msgs/Header`). It builds here but needs `unitree_go` (source `~/unitree_ros2/install/local_setup.bash` first). Its launch files are for the robot (RealSense, Cyclone DDS, `guide_dog_tracking`, `guide_dog_perception_extended`, which are not on this branch).

Some state dependencies (`std_srvs`, `nav_msgs`) are used in code but not declared in `guide_dog_mission`'s `package.xml`/`CMakeLists.txt`. Declare them if you touch those files.

## Worlds (`guide_dog_sim_worlds`)

`ros2 launch guide_dog_sim_worlds world.launch.py [world:=room_human_aligned|room|depot|hospital|bookstore|house|office] [headless:=true]` runs `slam.launch.py` with `worlds/<world>.sdf` (or `.world`) and its map `maps/<world>.yaml`. The package holds every world: the mission's arena worlds (`room_human_aligned`, the default, and `room`), the actors (`actors/`), and five test worlds. The test worlds are hand-made, each a ready-made Gazebo environment (from Fuel or a pinned third-party repo). Since 2026-11-07 their only person is Sophie, and the mission runs in all of them (`guide_dog_mission_eval`). They are not the eval's generated worlds. See `guide_dog_sim_worlds/README.md`.
- **Worlds and speed with the robot on this laptop** (`room.world`: 0.60; measured with the people the worlds had then):
  - `depot`: the Fuel Depot. 0.55.
  - `hospital`: AWS RoboMaker hospital. 0.48.
  - `bookstore`: AWS RoboMaker bookstore. 0.41.
  - `house`: AWS small house, via EasyNavigation. 0.46.
  - `office`: Clearpath's office. 0.44.
  - Each building is placed so that the robot, spawned at the origin facing +x, starts somewhere sensible.
  - Since 2026-11-07 each building is turned (by a multiple of 90°) and moved to fit `guide_dog_mission`'s hardcoded points: Sophie 3.5 m ahead of the robot, and the GUIDE destination (8.5, -3.2) on open floor. So the mission runs in each, with `bringup.launch.py world:=<share>/worlds/<world>.sdf map:=<share>/maps/<world>.yaml`. Only some patrol waypoints fit; seeing Sophie at the start cancels the patrol. `building.py` has `MISSION_POINTS`, `sophie_sdf` and `check_mission_points`; `tools/move_map.py` moves a map with its building.
  - The D455 (level, about 0.30 m up) shows a whole head only from about 2.1 m, and host mode's `stop_range` is 2.5 m: keep that in mind when placing people.
- **Third-party assets:** they come from `fetch_world_assets` (pinned in `config/assets.yaml`, with sparse paths and text fixes, cloned to `~/.cache/guide_dog_sim_worlds`). An env hook adds their model folders to `GZ_SIM_RESOURCE_PATH` on `source install/setup.bash`, so plain `gz sim` finds them too.
- **Generators:** `tools/make_<world>_world.py` writes each world, with helpers in `tools/worldgen.py` and `tools/building.py` (which still have the actor helpers, for adding people again). Build the map first, then regenerate: the depot's and office's boxes are fitted to it, and every generator checks the mission's points against it.
- **Collisions:** check the real-time factor without the robot first.
  - Environments without collisions get invisible boxes fitted to the map (`hall_box_collisions` for the depot's single hall, `map_box_collisions` for the office: Hough wall segments plus furniture).
  - Buildings of many models get every model's collisions moved into one link (`merged_collisions`). As separate static models gz-sim tested them against each other: the hospital ran at 0.08 even without the robot.
  - Keep `<static>true</static>` on those includes: 46 hospital models are not static on their own and, without their collisions, fell through the floor.
  - Floors whose collision is a flat sheet (house), and whole-building meshes used as collision (office), stopped the Go2 standing or walking. Use a ground plane at floor height instead, and test standing and one Nav2 goal.
- **Maps:** `build_world_map` makes them with `guide_dog_sim_eval`'s LiDAR mapping, keeping points 0.15-1.5 m above the floor (the `/scan` slice) and at least 0.45 m from the LiDAR, which drops the rig's own legs. Give extra `--seed`s for rooms behind narrow aisles. It writes `free_thresh` 0.196, so that unknown cells (205) stay unknown; at 0.25 (the first maps) `map_server` loaded them as free.
- **HUMOTO people:**
  - Gazebo actors of HUMOTO motions on the Mixamo characters Sophie and Remy, exported with `~/Documents/cvpr_submission/tools/export_actor.py` (run with `~/miniconda3/envs/humoto/bin/python`, bpy 4.0). Export into a `<outfit>/<clip>/` folder: the exporter prefixes texture names with the parent folder's name, and Gazebo caches textures by file name.
  - They live in `guide_dog_sim_worlds/actors/<outfit>/<clip>/`, and worlds refer to them relative to the world file (`../actors/...`), so plain `gz sim` finds them too. Sophie is in `room_human_aligned` and the five test worlds. See its README.
  - Check the Mixamo and HUMOTO licences before sharing these files outside the team.
  - The exported actors face -y, so to face a direction θ use yaw θ + 90°. They need `<interpolate_x>false</interpolate_x>`.
- **Actors:** use `<interpolate_x>` only on walk clips with real root motion (the Mingfei walk). On the OpenRobotics Male visitor walk (1.5 cm per cycle), it stalled gz-sim 8 whenever a sensor rendered. Without it, gz-sim drops the clip's root (hip) height, so that actor's z is raised by 0.88 m. Check new actors' feet in a side-on render.

## Mission evaluation (`guide_dog_mission_eval`)

`ros2 run guide_dog_mission_eval run_missions --out <eval_dir> [--worlds ...] [--runs 3]` runs the whole mission (`guide_dog_bringup`, headless, `auto_start:=true`) in each `guide_dog_sim_worlds` world, records it (`mission_recorder`: ground-truth `/odom`, `/amcl_pose`, the FSM's state from `/fsm_viewer`, `/detected_face`, `/rosout`, CPU), and writes per-run `metrics.yaml`, `path.png` (the robot's path on the map, coloured by FSM state) and `timeline.png`, then `<eval_dir>/report/`. See its README.
- **Isolation:** each run has its own `GZ_PARTITION` and `ROS_DOMAIN_ID`. Afterwards every process with that partition in its environment is SIGKILLed, since `gz sim -s` survives SIGINT.
- **Stop conditions:** a run stops on ARRIVE (plus 12 s for the speech), a fall (tilt over 60° for 2 s), 300 s of sim time after PATROL, or 1200 s of wall time.
- **Mission copies:** `config/mission.yaml` copies the mission's hardcoded destination and patrol points. Keep them in step with `guide_state.cpp` and `patrol_state.cpp`.
- **Display:** perception's OpenCV window needs a display. The venv's OpenCV has only the Qt `xcb` plugin, and with `QT_QPA_PLATFORM=offscreen` the node crashed.
- **Data:** keep `<eval_dir>` outside the repo; `export_mission_results` copies the small files into `results/`.

## Simulation results

`../sim_results/` (outside the repo) holds per-run outputs: `csv/run_<ts>.csv` (`timestamp,x,y,event_type,event_label`) and `plots/run_<ts>/` (`trajectory_map.png`, `state_transitions.md`, `audio_log.txt`). The script that generates them is not in this repo.

## LiDAR tracker evaluation (`guide_dog_sim_eval`)

Randomized Gazebo worlds with exact ground truth for the LiDAR person tracker `guide_dog_tracking` (which lives on branch `fix/occlusions`, not here: build it from that branch into the same workspace). See `guide_dog_sim_eval/README.md`. In short: `gen_worlds` writes world folders (SDF, `paths.csv` ground truth, map, `scenario.yaml`), `run_sim` / `run_batch` run one `lidar_tracker` per variant in `config/trackers.yaml` on the same clouds, `aggregate` writes tables and plots. Keep world and result folders outside the repo.
- The `TrajectoryMover` world plugin (C++) moves the LiDAR rig and the people from `paths.csv`; the worlds have no physics. People are Gazebo Fuel models (`config/fuel_people.yaml`): walkers are actors whose trajectory pose and animation time the plugin sets (no `<script>`: scripts with hundreds of waypoints stall the render thread in `ActorTrajectoryAt` whenever a sensor renders), standers static models, seated people the sitting actor. Walk animations must have no root motion (the Mingfei `actor` walk moves its body up to 0.7 m off the path). The rig carries the Go2's own meshes from `unitree_go2_description`, standing (`go2.py`).
- When testing Gazebo by hand, `gz sim -s` ignores SIGTERM: run it under `timeout -s KILL`, or stray servers pile up and slow every later test.
- With conda active, its protobuf headers break the plugin build: build with conda off `PATH` and `--cmake-args -DCMAKE_IGNORE_PREFIX_PATH=$CONDA_PREFIX`.
- `run_sim` sets a Fast DDS profile with a 16 MB shared-memory segment (`config/fastdds_large_shm.xml`): the ~0.9 MB simulated clouds otherwise went over UDP fragments and the tracker's best-effort subscription lost 15-70 % of them.
- Result sets live in `guide_dog_sim_eval/results/<date>_<name>/` (tables, plots, per-run metrics, tracker commit in `versions.yaml`; written by `export_results`). Only the small files go in git: raw per-scan CSVs (~100 MB per set) and world files stay outside. `results/README.md` explains the approach and the results.
- The open set (`gen_worlds --set open`) uses third-party buildings from `config/open_buildings.yaml` (downloaded by `fetch_assets` into an assets folder outside the repo) and Fuel furniture from `config/fuel_furniture.yaml`; `build_map` makes their maps with the simulated LiDAR (exploring buildings from a seed point).

To debug pose jumps, run `ros2 run unitree_go2_slam pose_logger` next to the sim (Ctrl+C prints a summary that names the layer responsible: AMCL, odometry/EKF, Gazebo physics, TF stalls or TF conflicts), then `ros2 run unitree_go2_slam plot_pose_log`. Output goes to `pose_logs/<timestamp>/` under the current directory.
