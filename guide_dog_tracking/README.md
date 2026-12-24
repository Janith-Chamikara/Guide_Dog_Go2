# guide_dog_tracking

Finds people all around the Go2 with the Hesai XT16 LiDAR, using geometry only (no learned model). The LiDAR only proposes **candidates** in 360°: clusters and tracks that are person-shaped (footprint and height). It never calls anything a person; the camera (`guide_dog_person_detector`) is what confirms that a candidate is a person.

## Contents

- [Running](#running)
- [Pipeline](#pipeline)
  - [Step 1: preprocess](#step-1-preprocess-cloudpreprocessor)
  - [Step 2: map match and foreground](#step-2-map-match-and-foreground-mapmatcher-mapmask)
  - [Step 3: cluster](#step-3-cluster-clusterer)
  - [Step 3b: split merged clusters](#step-3b-split-merged-clusters-clustersplitter)
  - [Step 4: shape filter](#step-4-shape-filter-shapefilter)
  - [Step 5: track](#step-5-track-tracker)
- [Parameters](#parameters)
- [Code layout](#code-layout)

## Running

The tracker runs next to the robot stack, which provides the cloud, TF, the map and AMCL:

```bash
ros2 run guide_dog_bringup start_robot.sh app:=false          # or the full system
ros2 launch guide_dog_tracking lidar_tracker.launch.py        # second terminal
```

Then set the robot's pose with "2D Pose Estimate" in RViz. As soon as AMCL's pose is within 0.4 m and 5° of the truth, the tracker's map match corrects it and logs `Foreground on`. Until then it shows every point as background (see [step 2](#step-2-map-match-and-foreground-mapmatcher-mapmask)).

Launch arguments: `tracker_params_file` (default `config/lidar_tracker.yaml`; not `params_file`, which Nav2's `navigation.launch.py` also sets: on Foxy launch arguments are global across includes, so inside `guide_dog_host`'s launch the Nav2 yaml won), `use_sim_time` (for bags played with `--clock`).

RViz runs on the laptop, not on the Jetson: see [`laptop/README.md`](../laptop/README.md) for the DDS setup and the RViz configs (`laptop/rviz/simple.rviz`, `laptop/rviz/tracking.rviz`).

## Pipeline

```mermaid
flowchart TD
    A["/lidar_points<br/>Hesai XT16, 64,000 points, 10 Hz"] --> B["1. Preprocess (CloudPreprocessor)<br/>range, robot body, height band, voxel grid<br/>deskewed into odom"]
    B -->|"~3,000 voxels"| M["2a. Map match (MapMatcher)<br/>corrects AMCL's pose with the scan"]
    M --> C{"2b. Map foreground (MapMask)<br/>only while the scan matches the map"}
    C -->|"walls, mapped furniture, unknown space"| BG["~/background"]
    C -->|"~800 voxels"| D["3. Cluster (Clusterer)<br/>0.25 m in x-y"]
    D -->|"~15 clusters"| SP["3b. Split (ClusterSplitter)<br/>clusters two tracks overlap"]
    SP --> E["4. Shape filter (ShapeFilter)<br/>footprint, floor, height"]
    E --> CL["~/clusters (coloured by label)"]
    E -->|"~1-2 candidates"| CA["~/candidates"]
    E -->|"all clusters, labelled"| T["5. Track (Tracker)<br/>IDs, velocity, candidate and moving"]
    T --> TR["~/tracks"]
```

The numbers are typical per scan, measured live on 2026-10-20 with the robot standing. The whole pipeline takes 6-7 ms per cloud on the Jetson, about 3 ms of it the map match.

Everything runs once per cloud, in `odom`. Tracking runs in `odom` too, because it is continuous; `map` jumps when AMCL corrects, which would look like every object moving at once. `map` is only used for the mask lookup in step 2.

### Step 1: preprocess (`CloudPreprocessor`)

Turns the raw cloud into a few thousand points that could belong to a person. Filters, in order:

| Filter | Keeps | Parameters | Why |
|---|---|---|---|
| Valid | finite x, y, z | | The driver sends NaN and (0, 0, 0) for missing returns |
| Range | horizontal distance from the sensor 0.4-10 m | `min_range`, `max_range` | 0.4 m as in the scan slices. A person at 10 m still gives ~65 points |
| Robot body | outside a box around the robot, in `base_link` | `body_box_min`, `body_box_max` | Self-hits on legs and head |
| Move to `odom`, deskewed | | `deskew`, `deskew_step` | Each point with the robot pose at its own time (below) |
| Height band | 0.2-2.1 m above the floor (`odom` z) | `min_height`, `max_height` | Drops floor and ceiling. Starts at 0.2 m because a small roll/pitch error lifts the far floor (1° is 0.17 m at 10 m) |
| Voxel grid | one averaged point per 0.1 m cube | `voxel_size` | ~6x fewer points; also merges the XT16's dual returns |

**Deskewing.** The LiDAR takes 0.1 s per scan and the robot moves meanwhile. The Hesai stamps the cloud with its first point's time (`use_timestamp_type: 1`, receive time, Jetson clock) and gives every point an absolute `timestamp`; the last point comes ~0.1 s after the stamp. Turning at 0.9 rad/s (DWB's limit), the robot turns 5.2° in that time, which moves a wall 5 m away by 0.45 m, far past the mask's 0.2 m margin. So the node looks up `odom → base_link` every `deskew_step` (10 ms) across the scan and moves each point with the pose nearest its time (at most 5 ms off: 0.26° at 0.9 rad/s). It waits for TF to reach the last point, up to `tf_timeout`. In a synthetic scene turning at 0.9 rad/s with one person, this gave 1.0 candidate per scan; without it, 3.6 (pieces of smeared walls).

### Step 2: map match and foreground (`MapMatcher`, `MapMask`)

Everything the static map already knows (walls, pillars, fixed furniture) is background. What remains in the map's free space is a person, furniture the map does not have, or an open door. Unlike motion-based detectors, this keeps a person who stands still. It needs the robot's pose in the map to within the mask's 0.2 m margin, more precisely than AMCL gives it and with a check that does not depend on AMCL's covariance, so each scan is first matched to the map.

**The map match** (`MapMatcher`) corrects AMCL's pose for each scan. It takes the voxels between `match_min_height` and `match_max_height` (0.5-1.0 m, around the slice the map was built from; ~700 per scan), puts them in `map` with a start pose (below), and searches a window of ±`match_window_xy` (0.4 m) and ±`match_window_yaw_deg` (5°, about the robot) for the pose that puts most of them on walls: first in steps of 0.1 m and 1°, then 0.05 m and 0.25° around the best. Each map cell has a score from its distance to the nearest occupied cell (1 on a wall, 0 at `match_distance`, 0.2 m), precomputed with the mask; a point within half of that (0.1 m) is a *hit*. A slight pull towards the start pose (2 % of a perfect fit at the window's edge) keeps the pose where the walls do not pin it down, such as along a plain corridor. The corrected pose is used for that scan's mask lookup.

**The start pose** is the last good match, carried over through odometry, while it is at most `match_hold_time` (2 s) old and within `match_max_from_amcl` (1.0 m) and `match_max_from_amcl_deg` (10°) of AMCL's pose; otherwise it is AMCL's pose. Odometry is continuous over 0.1 s, so the last match is still right to a few cm, however far AMCL lags. Starting from AMCL every scan failed while the robot walked: at ~0.6 m/s AMCL lagged 0.3-0.4 m, the best pose landed on the window's edge, and foreground was off in 26-44 % of the scans. The guard against AMCL keeps a match that wandered off from carrying itself along.

**The gate.** Foreground is on only while all of these hold, otherwise every point goes to `~/background` and there are no clusters:

- the map has arrived and `map → odom` exists;
- the match had at least `match_min_points` (50) points;
- at least `match_min_hit_fraction` (30 %) of them are hits at the corrected pose;
- the best pose is not on the window's edge (the start pose may be further off than the window).

The gate used to be AMCL's covariance (std ≤ 0.2 m and 3°). That failed whenever the robot moved: while it walked and turned, AMCL's yaw std rose to 4-6°, foreground went off, and it stayed off after the robot stopped, because AMCL only updates after 0.1 m or 0.1 rad of motion and kept its last covariance (0.20 m / 6.2°). The scan itself fitted the map best 0.11 m and 1.2° from AMCL's pose at that time, so the pose was fine and only its reported spread was not. The match also absorbs what AMCL misses while standing: 20 minutes later, with the robot still in the same place and AMCL not updating, odometry had drifted and the correction had grown to 2.5°.

**The mask** is built once from `/map` (latched; the same `floor_15` map AMCL uses). A cell is foreground-eligible only if it is known free and at least `inflation_radius` (0.2 m) from every occupied cell. The margin covers what the match leaves and walls seen at heights the map did not record. Unknown cells and anything outside the map count as background. The mask is published on `~/mask` for RViz.

**The lookup** moves each voxel's x, y into `map` with the corrected pose and checks its cell. It uses only the planar part of `map → odom`: AMCL treats `base_link` as level at z = 0 in `map`, so its `map → odom` also undoes the robot's height and tilt. Through that full transform, a point 1.5-2 m up moved 0.1-0.16 m sideways when the robot leaned 5°, most of the 0.2 m margin.

The map was built from a thin slice, about 0.5-0.9 m above the floor (0.1-0.5 m above the LiDAR). Anything only below or above it (chair seats, bins, low cabinets, things on desks) is never in the map and always becomes foreground; step 4 deals with it.

### Step 3: cluster (`Clusterer`)

Foreground voxels closer than `cluster_tolerance` (0.25 m) to each other **in x-y** join one cluster; height is ignored, so a cluster is a column. In 3D, the XT16's rings (2° apart, 0.35 m at 10 m) would split a far person into one cluster per ring. Groups smaller than `cluster_min_points` (4 voxels) are noise and stay "unclustered".

For each cluster it computes the centroid, the main axis (2D PCA), the footprint along and across that axis, and the lowest and highest point. Footprints are measured between voxel centres, so they come out up to a voxel smaller than the object.

A grid of tolerance-sized cells limits each neighbour search to the 3 x 3 cells around a point; a few thousand points take well under a millisecond, without PCL.

### Step 3b: split merged clusters (`ClusterSplitter`)

Clustering joins anything closer than 0.25 m, so two people walking side by side, or a person passing close to furniture, become one cluster: its centre is wrong for both, it is "too large" for a person, and only one track can pair with it. The tracks, predicted to this scan, say where the objects should be, so such a cluster is cut between them before labelling and pairing:

1. A confirmed or coasting track **claims** a cluster when at least `split_claim_points` (3) of its points lie within the track's reach: half its average length + `split_margin` (0.15 m) + its position uncertainty.
2. The cluster is **cut** when, after dropping claiming tracks closer than `split_min_separation` (0.3 m) to a stronger one (two tracks on one object), at least two remain, the cluster is longer than each by `split_extra_length` (0.15 m), it is within `split_max_range` (6 m) of the LiDAR, and one of the tracks is a candidate track, moving, or a new track labelled candidate in most of its detections.
3. Each point goes to the nearest claiming track, measured in units of that track's reach; a track in still mode only takes points within its reach. Points far from all of them form a part of their own.
4. Each part (at least 4 voxels) becomes a cluster: centroid, PCA shape and height range recomputed; step 4 labels it.

The last two conditions in 2 came from the bags: without them, long furniture with several tracks along it was cut up to 4 times per scan, the pieces kept their tracks alive, and some became false candidate tracks; beyond 6 m the XT16's rings are too far apart to cut reliably. LV-DOT splits clusters the same way, with camera boxes instead of tracks.

### Step 4: shape filter (`ShapeFilter`)

Keeps person-shaped clusters as candidates. Shape alone does not make a cluster a person: a candidate is something the camera should look at. The checks run in this order, and the first one that fails gives the cluster its label:

| Check | Fails when | Label (colour in RViz) | Parameters | Typically catches |
|---|---|---|---|---|
| Not too large | length > 1.0 m or width > 0.8 m | too large (blue) | `shape_max_length`, `shape_max_width` | Wall pieces, rows of chairs, partitions |
| Not too thin | length < 0.15 m | too small (purple) | `shape_min_length` | Slivers at the edges of pillars and walls (3-8 cm wide) |
| Stands on the floor | lowest point > 0.8 m | floating (yellow) | `shape_max_bottom_height` | Things on top of mapped desks, door frames |
| Tall enough | highest point < required top (below) | too low (orange) | `shape_min_top_height`, `lidar_upper_fov_deg`, `lidar_fov_margin_deg` | Chairs, tables, boxes, benches |
| | all passed | **candidate** (green) | | People, and some person-sized objects |

The minimum footprint is 0.15 m, not 0.2, because a person seen side-on (~0.25 m deep) can measure under 0.2 m between voxel centres.

**Required top.** Far away a candidate must reach `shape_min_top_height` (1.2 m: chairs and low tables stop around 0.5-0.75 m, a seated person still reaches it). Near the robot the LiDAR cannot see that high, so there the cluster only has to reach about as high as the LiDAR sees in its direction:

```
required top = min(1.2 m, height of the 12° ring at the cluster's bearing and range)
```

The XT16's top ring is at +15° in the sensor frame; the filter uses 12° (`lidar_upper_fov_deg` − `lidar_fov_margin_deg`) because the top ring can pass just over a head. That ray is turned into `odom` with the LiDAR's pose from TF, so the robot's pitch and roll count. This matters: the Go2's stance changes (measured 5.2° nose-down at one time, level later), and a version that assumed a level LiDAR called a walking person "too low" in 32 % of scans, mostly in front of the robot.

Approximate required top (LiDAR ~0.40-0.43 m above the floor):

| Range | Robot level | 5° nose-down, ahead | 5° nose-down, behind |
|---|---|---|---|
| 1 m | 0.64 m | 0.52 m | 0.71 m |
| 2 m | 0.86 m | 0.64 m | 1.02 m |
| 3 m | 1.07 m | 0.76 m | 1.20 m |
| 4 m and more | 1.20 m | 0.88 m (1.20 m from ~6.7 m) | 1.20 m |

Each candidate is published on `~/candidates` at its centroid and top, pointing away from the robot.

The filter also stores, per cluster, how high the LiDAR sees at its range (`ring_top`): a cluster's top is the object's real top only below that, which step 5 uses.

### Step 5: track (`Tracker`)

Follows every cluster over scans, so the same object (a walking person, a chair) keeps an ID and gets a velocity. The design, with worked examples, is in [`plan.tracking.md`](../plan.tracking.md). Each scan:

1. **Predict** every track to the cloud's time with a nearly-constant-velocity Kalman filter (x and y independent; `track_accel_noise` 1.5 m/s² for how quickly people change velocity). The velocity fades towards zero (time constant `track_velocity_decay_time`, 1.5 s) and is capped at `track_max_speed` (2 m/s), so a track that is not seen slows down instead of running off. A track not seen for a while gets more uncertain, so its search area grows.
2. **Score** every track-cluster pair: the squared position distance in units of the track's uncertainty, plus `(Δlength / 0.20 m)²`, `(Δwidth / 0.15 m)²`, and `(Δtop / 0.25 m)²` when both tops were fully visible. Each feature is divided by how much it normally varies.
3. **Gate**: pairs with a position score above `track_gate` (9.21, 99 % of real matches in 2D) or further than `track_max_distance` (1.5 m) apart are ruled out.
4. **Pair one-to-one** with the lowest total score (Hungarian algorithm), each track may also stay unpaired. This is where it differs most from LV-DOT, whose detections each pick their favourite track, so two clusters can take the same one.
5. **Update** paired tracks; unpaired clusters start **tentative** tracks; a tentative track is **confirmed** after 3 detections in 5 scans and deleted after 3 misses in a row; a confirmed track **coasts** on prediction for up to `track_coast_time` (1 s) without a detection, then is deleted.

**Still mode**: a track that is **not** a candidate track and has been slower than 0.2 m/s for 2 s is treated as a standing object: the filter allows it only 0.05 m/s² of acceleration and 0.06 m of position noise (static objects' tracks jittered 0.03-0.07 m in the bags, against 0.12 m assumed for people), so its search area shrinks to about 0.2 m and a person walking close past cannot drag it off. It also coasts up to 3 s, e.g. while a passer-by hides it. Candidate tracks never go into still mode, so a person who stands and then walks off keeps their track. This is a simple form of a tracker with two motion models (standing, moving), with the label choosing between them.

**Candidate track**: a track is a candidate when its cluster was a candidate in at least 60 % of its last 20 detections, once it has 5. A walking person labelled "too low" in one scan stays a candidate track. Whether it is a person is for the camera to say.

**Moving**: faster than 0.3 m/s (Kalman velocity) for 1 s, or moved 0.5 m within 2 s. Both are track-level checks; there is no point-by-point displacement check like LV-DOT's yet (see [Known limitations](#known-limitations)).

Confirmed and coasting tracks are published on `~/tracks`. Tracking takes ~0.01 ms per cloud.
## Outputs

All clouds are in `odom` with the input cloud's stamp. They are built and sent only while something subscribes, so they cost nothing when nobody looks.

| Topic | Type | Content |
|---|---|---|
| `/lidar_tracker/foreground` | `sensor_msgs/PointCloud2` (x y z intensity) | Foreground voxels (step 2) |
| `/lidar_tracker/background` | `sensor_msgs/PointCloud2` (x y z intensity) | Everything else; every voxel while foreground is off |
| `/lidar_tracker/clusters` | `sensor_msgs/PointCloud2` (x y z rgb) | Foreground voxels coloured by their cluster's label: green candidate, orange too low, blue too large, purple too small, yellow floating, grey unclustered |
| `/lidar_tracker/candidates` | `geometry_msgs/PoseArray` | One pose per candidate: centroid x, y at the cluster's top, pointing away from the robot |
| `/lidar_tracker/mask` | `nav_msgs/OccupancyGrid` (latched, `map`) | The mask: 0 foreground-eligible, 50 inflation, 100 wall, -1 unknown |
| `/lidar_tracker/tracks` | `sensor_msgs/PointCloud2` (x y z rgb id vx vy state candidate moving, all FLOAT32) | One point per confirmed (state 1) or coasting (2) track at its position and top; rgb by ID, so ID switches show as colour changes |

There is no `MarkerArray`: `visualization_msgs/Marker` gained fields after Foxy, so the laptop's Jazzy RViz cannot read markers from the robot. `PointCloud2` and `PoseArray` did not change.

Inputs: `/lidar_points` (newest cloud only), `/map`, `/amcl_pose` (its covariance, for the status line only), and TF (`base_link → hesai_lidar`; `odom → base_link` every 10 ms over the scan, waiting up to `tf_timeout` for the last point's time; the latest `map → odom`).

## Parameters

All in [`config/lidar_tracker.yaml`](config/lidar_tracker.yaml), which also says why each value was chosen.

| Parameter | Default | Meaning |
|---|---|---|
| `cloud_topic`, `map_topic` | `/lidar_points`, `/map` | Inputs |
| `odom_frame`, `base_frame` | `odom`, `base_link` | Frames |
| `tf_timeout` | 0.1 s | Wait for `odom → base_link` at the cloud's last point |
| `min_range`, `max_range` | 0.4, 10.0 m | Horizontal distance from the sensor |
| `min_height`, `max_height` | 0.2, 2.1 m | Height band in `odom` |
| `body_box_min`, `body_box_max` | [-0.45, -0.25, -0.40], [0.45, 0.25, 0.35] m | Robot body in `base_link` |
| `voxel_size` | 0.1 m | Voxel grid; 0 keeps every point |
| `deskew`, `deskew_step` | true, 0.01 s | Move each point with the robot pose at its time, looked up every `deskew_step` |
| `map_match` | true | Correct AMCL's pose with each scan and gate foreground on the match; false: AMCL's pose as is, foreground always on |
| `match_min_height`, `match_max_height` | 0.5, 1.0 m | Voxels used for the match (`odom` z) |
| `match_distance` | 0.2 m | Wall score falls to 0 at this distance; a hit is within half of it |
| `match_window_xy`, `match_window_yaw_deg` | 0.4 m, 5.0° | Search window around AMCL's pose |
| `match_min_points`, `match_min_hit_fraction` | 50, 0.3 | Needed for foreground |
| `match_hold_time` | 2.0 s | Start from the last good match while it is this recent; 0 always starts from AMCL's pose |
| `match_max_from_amcl`, `match_max_from_amcl_deg` | 1.0 m, 10° | ... and while it is this close to AMCL's pose |
| `inflation_radius` | 0.2 m | Margin around occupied map cells |
| `occupied_threshold` | 65 | Map cells at or above this are occupied |
| `pose_topic` | `/amcl_pose` | AMCL's pose, for the status line |
| `cluster_tolerance` | 0.25 m | Clustering distance in x-y |
| `cluster_min_points` | 4 | Smaller groups are noise |
| `shape_max_length`, `shape_max_width` | 1.0, 0.8 m | Largest candidate footprint (a person's) |
| `shape_min_length` | 0.15 m | Thinnest candidate footprint |
| `shape_max_bottom_height` | 0.8 m | A candidate's lowest point is at most this high (stands on the floor) |
| `shape_min_top_height` | 1.2 m | A candidate reaches this high, unless the LiDAR cannot see that high there |
| `lidar_upper_fov_deg`, `lidar_fov_margin_deg` | 15°, 3° | XT16 top ring, and the margin below it |
| `track_gate`, `track_max_distance` | 9.21, 1.5 m | Largest position score and distance of a track-cluster pair |
| `track_position_noise`, `track_accel_noise`, `track_initial_speed_std` | 0.12 m, 1.5 m/s², 1.0 m/s | Kalman filter: cluster centre noise, people's acceleration, a new track's velocity uncertainty |
| `track_velocity_decay_time`, `track_max_speed` | 1.5 s, 2.0 m/s | Velocity fades towards zero with this time constant; speed limit |
| `track_still_speed`, `track_still_time` | 0.2 m/s, 2.0 s | A track that is not a candidate track goes into still mode when this slow for this long |
| `track_still_accel_noise`, `track_still_position_noise`, `track_still_coast_time` | 0.05 m/s², 0.06 m, 3.0 s | Still mode: acceleration and position noise allowed, and coasting |
| `split_merged` | true | Cut clusters that two or more tracks overlap (step 3b) |
| `split_claim_points`, `split_margin` | 3, 0.15 m | A track claims a cluster with this many points within its reach (half its length + margin + uncertainty) |
| `split_min_separation`, `split_extra_length`, `split_max_range` | 0.3 m, 0.15 m, 6.0 m | Cut only tracks this far apart, clusters this much longer than each, within this range |
| `track_length_scale`, `track_width_scale`, `track_height_scale` | 0.20, 0.15, 0.25 m | Size and top differences that count as normal |
| `track_size_smoothing` | 0.2 | How much one detection moves a track's average size and top |
| `track_confirm_hits`, `track_confirm_window`, `track_tentative_misses` | 3, 5, 3 | Tentative to confirmed; tentative deleted |
| `track_coast_time` | 1.0 s | A confirmed track kept without a detection |
| `track_candidate_window`, `track_candidate_fraction`, `track_candidate_min_votes` | 20, 0.6, 5 | Candidate vote |
| `track_moving_speed`, `track_moving_speed_time`, `track_moving_distance`, `track_moving_window` | 0.3 m/s, 1.0 s, 0.5 m, 2.0 s | Moving |

## Code layout

| File | Contents |
|---|---|
| `src/lidar_tracker.cpp` | The node: parameters, TF, localization gate, wiring of the steps, outputs, logs |
| `include/guide_dog_tracking/types.hpp` | Plain data shared by the steps: `CloudPoint`, configs, stats, `Cluster`, `ClusterLabel`, `Track`, `TrackState` |
| `cloud_preprocessor.hpp/.cpp` | Step 1, `CloudPreprocessor` (with deskewing) |
| `map_matcher.hpp/.cpp` | Step 2, `MapMatcher`: AMCL's pose corrected per scan |
| `map_mask.hpp/.cpp` | Step 2, `MapMask` |
| `clusterer.hpp/.cpp` | Step 3, `Clusterer` |
| `cluster_splitter.hpp/.cpp` | Step 3b, `ClusterSplitter` |
| `shape_filter.hpp/.cpp` | Step 4, `ShapeFilter` |
| `tracker.hpp/.cpp` | Step 5, `Tracker` |
| `config/lidar_tracker.yaml` | Parameters |
| `launch/lidar_tracker.launch.py` | Starts the node with the robot's DDS settings |
