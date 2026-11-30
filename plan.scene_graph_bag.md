# Scene graphs on a recorded bag: plan

Status on 2026-11-28: a proposal, nothing is built. This is the first step of [plan.scene_graph.md](plan.scene_graph.md): try existing scene graph methods offline, on one recorded bag, before anything runs on the robot. ConceptGraphs first, then HOV-SG and Hydra on the same data.

Facts about the three methods come from their READMEs as of 2026-11-28 (linked in [section 8](#8-other-methods-on-the-same-bag)). Research code changes often: check again before you install.

## 1. Why a bag first

- **Record once, run many times.** Every method, every setting, on exactly the same data, so the comparison is fair.
- **ConceptGraphs is offline anyway.** Its main branch is a batch pipeline over a folder of posed RGB-D images; it has no ROS loader.
- **It needs a desktop GPU.** Tested with Python 3.10.12, PyTorch 2.0.1 and CUDA 11.8, with SAM ViT-H and LLaVA-7B in the pipeline. That is a Linux workstation with an NVIDIA GPU, not the Jetson and not a Mac.
- **Nothing changes on the robot** except the camera settings for the recording.
- **Localization, not SLAM.** ConceptGraphs does not estimate camera poses; it needs them given (the "slam" in its script names is fusing frames with those poses). The poses come from AMCL on the existing `floor_15` map, which slam_toolbox built once, so nothing runs SLAM during the recording. That keeps every object in `floor_15` coordinates: the same frame as the test objects, Nav2, and the robot's later memory. SLAM is needed only on a floor without a map, or optionally offline from the recorded `/scan_loc` for smoother poses.

```mermaid
flowchart LR
  R["Robot<br/>record on the Jetson's disk"] -->|"copy"| X["Workstation<br/>export: bag → posed RGB-D folder"]
  X --> CG["ConceptGraphs"]
  X --> HS["HOV-SG"]
  R -->|"same bag, played back"| HY["Hydra (ROS 2 Jazzy)"]
  CG --> E["Same evaluation<br/>for every method"]
  HS --> E
  HY --> E
```

## 2. Before recording

| What | Why | How |
|---|---|---|
| Camera mount (`base_link → camera_link`) | Every pose depends on it, and there is no such transform in TF today. It is static, so the export adds it and the bag does not need it, as long as the mount does not move | A rough tape measurement is enough to start ([Camera mount](#camera-mount-assumed-for-now)); it is refined later from the same bag |
| Turn on aligned depth | ConceptGraphs needs depth in the colour image's pixels | `align_depth.enable:=true` |
| Lower resolution and rate | Disk space; the methods do not need more | `rgb_camera.color_profile:=640,480,15` and `depth_module.depth_profile:=640,480,15`; check the driver's log for the profile it actually opened |
| Synchronize colour and depth | One depth image per colour image | `enable_sync:=true` |
| Place test objects | Ground truth for the evaluation | About 10 objects: a red ball, a blue ball, a mug, a backpack, a bottle, a few things outside the COCO classes. Log each one's position in `map` by clicking it in RViz with "Publish Point" while `rviz_click_logger` (in `guide_dog_navigation`) runs, or with a tape measure from a wall |
| Check the Jetson's free disk | About 24 GB per 10 minutes with the LiDAR cloud ([section 3](#3-recording)) | `df -h` on the Jetson, then a 1-minute test recording ([Session](#session)) |
| Plan the route | Viewpoints decide what the camera sees | Mark them on the map ([How to drive](#how-to-drive)) |
| People | Frames with people, screens or documents are personal or confidential data | Record when the floor is empty, or tell people and keep them out of view. See [section 9](#9-risks) |

## 3. Recording

### Topics

| Topic | Why | Size |
|---|---|---|
| `/camera/camera/color/image_raw` | The images | 640x480 RGB at 15 Hz: 14 MB/s |
| `/camera/camera/aligned_depth_to_color/image_raw` | Depth in colour pixels (16-bit, mm) | 9 MB/s |
| `/camera/camera/color/camera_info`, `/camera/camera/aligned_depth_to_color/camera_info` | Intrinsics | Tiny |
| `/tf`, `/tf_static` | Poses: `map → odom` (AMCL), `odom → base_link`, the camera's own frames | Small |
| `/amcl_pose` | AMCL's estimate and covariance, to skip badly localized frames | Small |
| `/utlidar/robot_odom` | Raw odometry, to recompute poses later | Small |
| `/scan_loc` | The LiDAR slice AMCL uses: AMCL or slam_toolbox can be rerun offline for better poses without recording again | About 0.3 Mbit/s |
| `/lidar_points` | The full Hesai cloud: the tracker's map-matched pose (better than AMCL while walking), LiDAR input for Hydra, and LiDAR-based methods later | 1.66 MB at 10 Hz: 16.6 MB/s |

In total about 40 MB/s: 2.4 GB per minute, 24 GB per 10 minutes. The map itself is in the repository (`guide_dog_navigation/maps/floor_15.yaml`), so it does not need to be in the bag.

**Record on the Jetson's own disk, not on the laptop.** The Ethernet cable topped out at about 100 Mbit/s (12.5 MB/s), and raw clouds over it made Nav2 abort ([laptop/README.md](laptop/README.md#do-not)).

### Session

On the Jetson, inside `tmux` (or `screen`), so the recording keeps going if the cable or the ssh session drops. In this order: the recorder first, so it catches the static transforms that are published once at start (`/tf_static`).

```bash
tmux new -s rec

# 1. Recorder
ros2 bag record -o ~/go2_bags/sg_floor15_$(date +%Y%m%d_%H%M%S) \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /camera/camera/aligned_depth_to_color/camera_info \
  /lidar_points /tf /tf_static /amcl_pose /utlidar/robot_odom /scan_loc

# 2. Base, AMCL and Nav2 (new tmux window: Ctrl-b c)
ros2 run guide_dog_bringup start_robot.sh app:=false

# 3. Camera (another window)
ros2 launch realsense2_camera rs_launch.py initial_reset:=true enable_sync:=true \
  align_depth.enable:=true \
  rgb_camera.color_profile:=640,480,15 depth_module.depth_profile:=640,480,15
```

Stop the recorder with Ctrl-C in its window, so it closes the bag properly. (`app:=false` starts only the base, AMCL and Nav2: [README, Navigation only](README.md#navigation-only).)

**First, a 1-minute test.** Record a minute of standing and turning, stop, and run `ros2 bag info` on it: about 15 colour images, 15 depth images and 10 clouds per second, and some `/tf_static` messages. Fewer means the disk or the Jetson cannot keep up: look at `ros2 bag record --help` on the Jetson for cache and split options, or lower the camera to 6 Hz (`640,480,6`).

**The cable.** Plug it in to start everything and to set the pose in RViz; unplug it for the drive; plug it in again to stop. Everything keeps running on the Jetson because it runs in `tmux` (without `tmux`, a lost ssh session can take the recorder and AMCL with it). To stop, from a new ssh session, stop the recorder first:

```bash
tmux send-keys -t rec:0 C-c        # or: tmux attach -t rec, Ctrl-b 0, Ctrl-C
```

Wait until it has closed the bag, then stop the camera and the base in their windows, and run `ros2 bag info`. While the cable is plugged in, use `rviz/simple.rviz` only: do not view the camera images or `/lidar_points` over it. It cannot carry them, and Nav2 aborted when raw clouds went over it ([laptop/README.md](laptop/README.md#do-not)).

### How to drive

**With the Unitree remote**, as when the map was built. While nothing publishes `/cmd_vel`, `cmd_vel_bridge` goes quiet so the remote is not overridden. Nav2 goals are a poor fit here: the top speed is 0.5 m/s, the goal's heading is ignored (`yaw_goal_tolerance: 3.14`), and its spin turns at 0.4 rad/s or less, which the Go2 does not follow (it ignores turn rates below about 0.5 rad/s).

1. **Plan the route on the map first.** Viewpoints in every room, every 3-4 m along corridors, and 1.5-3 m from each test object, from at least two sides. Small things like a ball need to be seen from 1-2 m.
2. **Start standing.** Set the pose with "2D Pose Estimate", turn once slowly, and wait until the scan lies on the map's walls in RViz.
3. **At each viewpoint, stop and look.** Turn a full circle in steps of about 45°, holding still for 1-2 seconds after each step: 8 headings. The camera sees about 70° across, so the steps overlap, and the pauses give sharp frames with good poses. About 30 s per viewpoint.
4. **Between viewpoints, walk slowly and straight**: 0.3 m/s or less, no turning while walking (practise once and check the speed in the odometry). The body rocks while walking and AMCL lags 0.3-0.4 m at 0.6 m/s ([tracker README](guide_dog_tracking/README.md)), so the export prefers frames from the stops.
5. **The calibration look**: once, at a box at a measured spot, from three sides. It checks the camera mount and the whole pose chain.
6. **End where you started**, facing the same way. The first and last stops must overlap in the fused point cloud; where they do not, the poses drifted.

**The operator** walks behind the robot and will be in the frames during the turns. That is expected; leave person objects out of the evaluation.

**How long**: 15-20 viewpoints take about 15 minutes, about 36 GB. For the first try, one or two rooms are enough; record the whole floor once the pipeline works.

### Notes file

Next to the bag, a `notes.yaml`: date, floor and map, the camera mount as measured, the test objects with their `map` positions, the lighting, the route, anything that went wrong. Without it, the bag cannot be evaluated later.

Copy the bag off the robot with a USB drive or `scp` while Nav2 is not running.

## 4. Export: bag to a posed RGB-D folder

A new script, run on the laptop or the workstation with ROS 2 Jazzy's `rosbag2_py` (Jazzy reads the Foxy bags; `laptop/replay_rviz.sh` already plays them). It does not exist yet.

1. **Read `/tf` and `/tf_static`** into a tf2 buffer that holds the whole bag.
2. **Pick frames**: every third colour image (5 Hz), and for each, the depth image with the same stamp (within 20 ms, otherwise skip it).
3. **The camera pose at the colour image's stamp**, built like the tracker builds its poses:
   `map → odom` (AMCL, planar part only: x, y, yaw) × `odom → base_link` (full 3D, with the robot's pitch and roll) × `base_link → camera_link` (from `camera_mount.yaml`, added here; [below](#camera-mount-assumed-for-now)) × `camera_link → camera_color_optical_frame` (the driver's `/tf_static`).
   AMCL's full `map → odom` also undoes the robot's height and tilt ([approach.md](approach.md)), which is why only its planar part is used.
4. **Prefer the stops**: mostly frames taken while the robot stands still (from `/utlidar/robot_odom`), a few from walking; none from before AMCL settled, and no blurred ones.
5. **Write the Replica layout**, which ConceptGraphs reads with its `replica` loader:

   ```
   <root>/<scene>/results/frame000000.jpg     colour
   <root>/<scene>/results/depth000000.png     16-bit depth in mm, as the camera gives it
   <root>/<scene>/traj.txt                    one 4x4 camera-to-world matrix per line, 16 numbers, row by row
   <root>/<scene>/frames.csv                  frame, bag stamp, AMCL std (for tracing back)
   <root>/dataconfigs/go2_floor15.yaml        dataset_name: replica; camera_params: image_height, image_width,
                                              fx, fy, cx, cy (from camera_info), png_depth_scale: 1000.0
   ```

   The world frame is `map`, so every object ConceptGraphs finds comes out in `floor_15` coordinates, directly comparable with the test objects' positions.

   The camera frame is `camera_color_optical_frame` (x right, y down, z forward). ConceptGraphs' Replica loader applies no axis change, so the matrices go in as they are. Use the `replica` loader, not its `realsense` or `record3d` ones: those flip two axes for a different capture setup.

6. **Check the poses before anything else**: ConceptGraphs' `scripts/run_slam_rgb.py --visualize` fuses the frames into one point cloud. Walls must be single and sharp, not doubled. Doubled walls mean a wrong mount, a wrong stamp or a wrong axis convention.

### Camera mount: assumed for now

The export reads the mount from a file, so a rough value is enough for the first run, and a better one only needs a new export, not a new recording:

```yaml
# camera_mount.yaml: base_link → camera_link
# camera_link is the RealSense body frame: x forward, y left, z up.
# The driver's camera_link → camera_color_optical_frame comes from the bag.
status: assumed     # assumed | measured | calibrated
x: 0.0              # m, forward of base_link (the middle of the Go2's trunk)
y: 0.0              # m, left
z: 0.0              # m, up
roll: 0.0           # degrees
pitch: 0.0          # degrees, positive = looking down
yaw: 0.0            # degrees
```

Fill it in with a tape (from the trunk's middle to the middle of the camera's front glass) and a phone's level app for the tilt, and copy it into `notes.yaml`.

**What a wrong value does.** Everything seen from one spot shifts together, so an object seen from two sides lands in two places:

| Error in the mount | Shift at 3 m | Same object seen from opposite sides |
|---|---|---|
| 5 cm in x or y | 5 cm | Up to 10 cm apart |
| 2° in yaw | 10 cm | Up to 20 cm apart |
| 2° in pitch | 10 cm in height; the floor looks tilted | |

Within a few centimetres and 1-2°, objects stay inside the 0.3 m target ([section 6](#6-evaluation-the-same-for-every-method)).

**Refining it later, from the same bag:**

1. **The floor**: depth points on the floor must be at height 0 in `odom` (its z is height above the floor). That fixes height, pitch and roll.
2. **The LiDAR**: while the robot stands, align the depth cloud with the `/lidar_points` cloud from the same moment (ICP, for example with Open3D). LiDAR to `base_link` is known from the robot model (`go2_description/xacro/velodyne.xacro`), so this gives camera to `base_link`, including x, y and yaw. This is one more reason to record the LiDAR.
3. **Check**: the calibration box seen from three sides lands in one place, and walls in the fused cloud lie on the map's walls.

Then set `status: calibrated` and export again.

For Hydra's playback on the laptop, publish the same values (angles in radians):

```bash
ros2 run tf2_ros static_transform_publisher --x 0.0 --y 0.0 --z 0.0 \
  --roll 0.0 --pitch 0.0 --yaw 0.0 --frame-id base_link --child-frame-id camera_link
```

## 5. Running ConceptGraphs

Install as in its README (Python 3.10, PyTorch 2.0.1 with CUDA 11.8, gradslam `conceptfusion` branch, chamferdist, Grounded-SAM at the pinned commit). Run from `conceptgraph/` with `REPLICA_ROOT`, `REPLICA_CONFIG_PATH` and `SCENE_NAME` pointing at the export.

| Step | Command | Output |
|---|---|---|
| 0. Pose check | `python scripts/run_slam_rgb.py ... --stride 1 --visualize` | A fused point cloud ([step 6 above](#4-export-bag-to-a-posed-rgb-d-folder)) |
| 1. 2D masks and CLIP features | `python scripts/generate_gsa_results.py ... --class_set none` (class-agnostic SAM), or `--class_set ram ...` (ConceptGraphs-Detect: RAM tags, Grounding DINO boxes, SAM masks) | Per-frame detections next to the frames |
| 2. 3D object map | `python slam/cfslam_pipeline_batch.py ...` with the class-agnostic or Detect settings from the README | `pcd_saves/*_post.pkl.gz`: 3D objects, each with a point cloud and a CLIP feature |
| 3. Scene graph | `python scenegraph/build_scenegraph_cfslam.py --mode extract-node-captions`, then `refine-node-captions`, then `build-scenegraph` | `sg_cache/map/scene_map_cfslam_pruned.pkl.gz` and `sg_cache/cfslam_object_relations.json` |
| 4. Look and ask | `python scripts/visualize_cfslam_results.py --result_path ...` (add `--edge_file ...` for the graph) | Open3D viewer; press `f` and type "red ball" to colour objects by CLIP similarity |

Order:

1. **Class-agnostic first**: the fewest models, and steps 1, 2 and 4 already answer "where is the red ball" by CLIP similarity.
2. **Then ConceptGraphs-Detect**, for labels.
3. **The scene graph step last.** Its captions use LLaVA-7B locally and its refinement and relations use the OpenAI API (the README recommends GPT-4). That step sends data out of the building: check exactly what it sends, and get it approved, before running it on office data.

The README also has a lighter, newer detection script (`scripts/streamlined_detections.py`, YOLOv8l-World and MobileSAM). The YOLO-World weights come through Ultralytics (AGPL-3.0), fine for this research step, a problem for anything that ships.

## 6. Evaluation (the same for every method)

| Measure | How | Target |
|---|---|---|
| Found | Of the placed test objects, how many have their own node | All |
| Position | Distance from each node's centre to its measured position, in `map` | Within 0.3 m |
| Text query | 20 queries ("red ball", "blue mug", "backpack by the sofa"): is the right object first, or in the top 3 | Report top-1 and top-3 |
| Room | The node inside the right room polygon (rooms drawn on `floor_15`; ConceptGraphs has no rooms of its own) | All |
| Duplicates | Nodes per physical object | 1 |
| Relations | 20 edges checked by hand ("on", "next to") | Report the share that is right |
| Cost | Time and GPU memory per step | Report |

A small script loads each method's output and the `notes.yaml` and prints the table. For ConceptGraphs it reads the `.pkl.gz` map; check the object fields in the code before writing it.

## 7. Order of work

1. Measure the camera mount; place and log the test objects.
2. Plan the route; record a 1-minute test, then one or two rooms ([section 3](#3-recording)); check `ros2 bag info`, write `notes.yaml`, copy the bag off.
3. Write the export script; pass the pose check ([section 4](#4-export-bag-to-a-posed-rgb-d-folder), step 6).
4. ConceptGraphs class-agnostic, then Detect; evaluate.
5. The scene graph step, once its data flow is approved; evaluate the relations.
6. HOV-SG and Hydra on the same bag ([section 8](#8-other-methods-on-the-same-bag)); evaluate.
7. Pick what to bring to the robot; that feeds phases 1-3 of [plan.scene_graph.md](plan.scene_graph.md).

## 8. Other methods on the same bag

| | [ConceptGraphs](https://github.com/concept-graphs/concept-graphs) | [HOV-SG](https://github.com/hovsg/HOV-SG) | [Hydra](https://github.com/MIT-SPARK/Hydra) with [Hydra-ROS](https://github.com/MIT-SPARK/Hydra-ROS) |
|---|---|---|---|
| Graph | Objects and their relations | Floors, rooms, objects | Objects, places, rooms; built in real time |
| Open vocabulary | Yes (CLIP per object) | Yes (CLIP ViT-H-14, SAM ViT-H) | Closed set; open-set work is in [Clio](https://github.com/MIT-SPARK/Clio) (not checked yet) |
| Input | Posed RGB-D folders (Replica, ScanNet and others) | Posed RGB-D (HM3DSem, ScanNet, Replica layouts); no custom-data or ROS instructions | ROS 2: colour, depth, a closed-set semantic image (its `semantic_inference` package, TensorRT), camera info, poses from TF; LiDAR clouds optional |
| Runs on | Linux, NVIDIA GPU, offline | Linux, NVIDIA GPU, offline; query parsing uses the OpenAI API | ROS 2 Iron or Jazzy only (Ubuntu 22.04 or 24.04), NVIDIA GPU; will not build on Foxy |
| Licence | MIT; dependencies have their own | README: MIT for academic use; for commercial use, contact the authors | BSD-2-Clause |
| From our bag | The export in [section 4](#4-export-bag-to-a-posed-rgb-d-folder) | The same export, with HOV-SG's Replica file names (`rgb0000.png`, `depth0000.png`); its pose convention and depth scale are not documented, check its loader first | Play the bag on the laptop (Jazzy) on an isolated domain, like `laptop/replay_rviz.sh`, with the camera mount published as a static transform and `/tf_static` replayed as transient local (its docs show the QoS override) |
| Why try it | The simplest open-vocabulary objects | Rooms and floors, which "in the meeting room" needs | Closest to how it would run live on a robot |

Hydra not building on Foxy matters beyond this experiment: running any of these live means the laptop, a server, or a newer ROS on the Jetson.

## 9. Risks

- **Privacy and confidentiality.** A bag of an office holds people, screens, whiteboards and documents. Record when the floor is empty or with people's agreement, keep the bags on project storage with a set retention, and do not upload them to a cloud GPU or an API without approval. ConceptGraphs will also make objects out of any people it sees.
- **Licences.** ConceptGraphs is MIT, but its models are not all permissive (LLaVA weights, Ultralytics YOLO-World); HOV-SG limits commercial use. Fine for research; check before anything ships ([License](README.md#license)).
- **Poses.** Everything depends on the camera mount and AMCL. If the pose check fails, fix that first; no method fixes bad poses. Rerunning AMCL offline from `/scan_loc`, or using the tracker's map-matched pose from `/lidar_points`, are the fallbacks.
- **Research code.** Pinned old versions (PyTorch 2.0.1, CUDA 11.8), few maintainers. Budget time for installation, and keep each method in its own environment.
