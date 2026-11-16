# guide_dog_tracking

New here? [OVERVIEW.md](OVERVIEW.md) explains the approach and what was found and changed, in plain words; [ALGORITHMS.md](ALGORITHMS.md) gives the maths and algorithms of each step, built and planned.

Finds people all around the Go2 with the Hesai XT16 LiDAR, using geometry only (no learned model). The LiDAR only proposes **candidates** in 360°: clusters and tracks that are person-shaped (footprint and height). It never calls anything a person; the camera (`guide_dog_person_detector`) is what confirms that a candidate is a person (state ORIENT, planned).

Status: steps 1-5 of the plan in [`plan.new.md`](../plan.new.md) (section 3) are implemented in one node, `lidar_tracker`; step 5, tracking, follows [`plan.tracking.md`](../plan.tracking.md) and is tested on synthetic scenes only so far. The outputs are debug topics for RViz; nothing in the mission uses them yet.

## Contents

- [Running](#running)
- [Pipeline](#pipeline)
  - [Step 1: preprocess](#step-1-preprocess-cloudpreprocessor)
  - [Step 2: map match and foreground](#step-2-map-match-and-foreground-mapmatcher-mapmask)
  - [Step 3: cluster](#step-3-cluster-clusterer)
  - [Step 3b: split merged clusters](#step-3b-split-merged-clusters-clustersplitter)
  - [Step 4: shape filter](#step-4-shape-filter-shapefilter)
  - [Step 5: track](#step-5-track-tracker)
- [Outputs](#outputs)
- [Logs](#logs)
- [Parameters](#parameters)
- [Measured results](#measured-results)
- [Known limitations](#known-limitations)
- [Code layout](#code-layout)
- [Next steps](#next-steps)

## Running

The tracker runs next to the robot stack, which provides the cloud, TF, the map and AMCL:

```bash
ros2 run guide_dog_bringup start_robot.sh app:=false          # or the full system
ros2 launch guide_dog_tracking lidar_tracker.launch.py        # second terminal
```

Then set the robot's pose with "2D Pose Estimate" in RViz. As soon as AMCL's pose is within 0.4 m and 5° of the truth, the tracker's map match corrects it and logs `Foreground on`. Until then it shows every point as background (see [step 2](#step-2-map-match-and-foreground-mapmatcher-mapmask)).

Launch arguments: `tracker_params_file` (default `config/lidar_tracker.yaml`; not `params_file`, which Nav2's `navigation.launch.py` also sets: on Foxy launch arguments are global across includes, so inside `guide_dog_host`'s launch the Nav2 yaml won), `use_sim_time` (for bags played with `--clock`).

RViz runs on the laptop, not on the Jetson: see [`laptop/README.md`](../laptop/README.md) for the DDS setup and `laptop/rviz/lidar_tracker.rviz`.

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

## Logs

- At start: the main settings. When the map arrives: the mask size and build time (~9 ms for `floor_15`).
- `Foreground on (map match: ...)` / `Foreground off: <reason>`, each time it changes.
- Every 10 s, per cloud on average: points in, points left after each step (range and body, height band, voxels, foreground), clusters, candidates, processing time (mean and max) and the AMCL std. Then:
  - `Deskewed N clouds: the robot moved up to X m and Y deg in one`: how much deskewing had to correct.
  - `Map match ok in N of M clouds (K started from the last match): ...`: match points, hit fraction at the corrected pose and at the start pose, how far the corrected pose is from AMCL's (mean and max), and the match's time.
  - `Tracking: ...`: tracks per cloud (all, confirmed or coasting, still, candidate tracks, moving candidate tracks), tracks started and ended, clusters split, the oldest candidate track, and the time for the split and tracking.
  - If foreground was off: in how many clouds and why.
- `Cloud time went backwards or jumped (bag restarted?): N tracks dropped` when the clouds' time jumps more than 2 s or goes back.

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

## Measured results

Live on 2026-10-20, robot standing, AMCL std 0.12 m / 1.9°:

- A person walking a full loop around the robot at 1.0-3.5 m was a candidate in **124 of 129 scans (96 %)**; 4 too low, 1 too large.
- About 2 candidates per scan in total: the person, plus mostly one static object ~8 m away.
- 64,000 points per cloud, 3-5 ms per cloud (max ~11 ms), at 10 Hz.

Map match and deskewing (2026-10-20):

- **Live, robot standing** after a walk, AMCL std frozen at 0.20 m / 6.2° (the old gate had foreground off): match ok in 199 of 199 clouds, 63 % of ~665 points on walls (45 % at AMCL's pose), AMCL's pose corrected by 0.11 m and 2.5°; 6.4-6.8 ms per cloud, 2.8 ms of it the match; no clouds skipped for TF.
- **Recorded scans with the map moved** (bag replayed on an isolated domain): every injected error came back on top of the correction AMCL needed anyway (0.11 m, −1.2°): map moved 0.30 m → 0.35 m corrected; turned 3° → +1.8°; −0.2 m and −2° → −3.2°. Moved 1.0 m (outside the window): best pose on the edge in every cloud, foreground off. Hits were 63-64 % when matched, 43 % with the map 1 m off.
- **Synthetic turn at 0.9 rad/s** (scene raycast from `floor_15`, one person, AMCL-style error 0.14 m / 1.5°): with deskew and match, 1.0 cluster and 1.0 candidate per scan (the person), 97 % hits, error recovered exactly; without deskew, 8 clusters and 3.6 candidates; without either, 19 clusters and 9 candidates.
- **Live walk, 15:58** (before the start pose was carried over; 76 s, 759 scans): with the robot standing or walking straight, foreground was off in 11 % of the scans, all of them while it walked at ~0.6 m/s (26-44 % in those 10 s windows, AMCL lagging 0.3-0.4 m); turning at 20-60 °/s, 5 %; turning at 60-119 °/s (up to ~2 rad/s), 4 %. When foreground was on, a candidate was within 4 m in 88 % of the scans. Match 3.0-4.2 ms.
- **Synthetic AMCL lag** (AMCL's x error swinging 0.1 ± 0.45 m over 10 s): starting from AMCL, match ok in 64 % of the scans and the person a candidate in 52-64 %; carrying the last match, 100 % and 100 %. Map off by 1.0 m from the start: refused in every scan, nothing carried. Error swinging to 1.35 m: followed up to 0.99 m from AMCL, then back to AMCL's pose and refused until the error came back.
- **Not yet run on the robot while it walks with the start pose carried over.**

Tracking (2026-10-21, synthetic scenes from `tools/lidar_tracker/run_sim.sh`, 20-30 s each, scored against the scene's true positions with a 0.5 m radius):

| Scene | Each true person covered by a candidate track | IDs | Notes |
|---|---|---|---|
| One person walking a 1.5 m loop at 1 m/s | 99 % of clouds | 1, no switches | Mean position error 0.14 m (the centre of the visible side, not of the body) |
| Two people walking past each other 0.8 m apart | 99 % each | 1 each, no switches | |
| Loop, person hidden 0.8 s, later 1.5 s | 98 % of visible clouds | 2 | Same ID after 0.8 s (under the 1 s coast), new ID after 1.5 s, as designed |
| Loop, robot turning at 0.9 rad/s, AMCL lag ±0.45 m | 99 % | 1, no switches | |
| One person standing | 99 % | 1 | Never flagged moving |
| Loop past two chair-sized objects (not in the map), 0.1 m from the person as they pass | 99 % | 1, no switches | **Before still mode: 94 %, 3 IDs, 3 switches** (the chairs' tracks took the person) |
| Loop along a row of three chair-sized objects, merged ~1.3 s per pass | 99 % | 1, no switches | Still mode was enough here |
| Two people side by side (0.05 m apart) for ~1.3 s per pass | 99 % each | 1 each, no switches, in 5 of 7 runs | **Before the split (2026-10-22): 72-79 %, 11-13 IDs and ~25 switches each.** Re-run 2026-11-03 (7 runs, the code before and after the person → candidate rename): in 2 runs, one on each build, the two swapped IDs 4 times at 35.6-36.2 s and one got a new ID (97-99 %); same times and counts both times, so it depends on how the scans fall on the scene, not on the rename. Not investigated yet |

No false candidate tracks (candidate tracks away from every true person) in any of them. The scenes before still mode gave the same results with it.

Tracking on recorded bags (2026-10-21, `tools/lidar_tracker/replay_bag.sh`; map match ok in every logged cloud of all four, including two 20 m walks):

| Bag | Robot | What happened |
|---|---|---|
| `follow` (78 s) | Walked 20 m, turned ~690° in total | The person following ~1-3 m behind kept **one ID for 67 s** |
| `walk_around` (59 s) | Standing | The person walking around it got **3 IDs**: twice a static object's track (a chair 1.5 m away, another at 2.9 m) took their detections as they passed close by, while their own track coasted on with an overshot velocity (2.1 m/s) and ended. With still mode and the velocity limits: **2 IDs**, the first track holding 45 s instead of 18 s; the second break came where they walked through several objects close together 2-3 m behind the robot (see Known limitations). Other people walking past 5-10 m away were tracked too |
| `hide` (33 s) | Standing | Hidden 5.4 s and 3.0 s behind objects: a new ID after each, as designed (1 s coasting) |
| `empty` (101 s) | Walked 19 m | 22 candidate tracks, all static objects, almost all 7-11 m away (within 6 m: 2 scans); 7 % of scans had one flagged moving, none within 6 m. With still mode: 20 and 6 % |

`follow` and `hide` were unchanged by still mode (the follower kept one ID for 67 s).

With the split (2026-10-22): the person in `walk_around` kept **one ID for the whole 59 s**; a still person-sized object ~2.9 m behind-right of the robot, which before only flickered as a candidate track when the walker passed it, now keeps a candidate track. `follow`, `hide` and `empty` were unchanged (within 6 m in `empty`: still 2 scans with a candidate track).

Offline, the steps were checked with synthetic Hesai-format clouds on the real `floor_15` map and an isolated DDS domain, including a robot pitched 5.2° with an AMCL-style `map → odom`. Those scripts are not in the repository; `colcon test` runs the linters only.

## Known limitations

- **Static person-sized objects are candidates**, and so candidate tracks: a coat stand, a panel, sparse clusters next to walls far away. They are not flagged moving, but a person standing still is not either; that is why the camera has to confirm.
- **The split needs the tracks first**: people who were already merged when the robot first saw them (arriving together, someone standing against a cabinet) stay one cluster. Dense groups stay hard. Beyond 6 m nothing is split.
- **Far static objects become candidate tracks** (bag `empty`: ~13 per minute while walking, 7-11 m away; almost none within 6 m).
- **Moving is decided per track only** (Kalman speed, distance moved). While the robot walked, static objects were flagged moving in 7 % of scans, all of them more than 6 m away; LV-DOT's point-by-point displacement vote would catch these. Not added yet: within 6 m it did not happen.
- **A person hidden longer than 1 s gets a new ID**; keeping it needs re-identification.
- **A track's position is the centre of the visible side** of a person, about 0.14 m towards the robot from the centre of the body.
- **Where the LiDAR cannot see high** (near the robot, or ahead while the robot leans nose-down), a ~0.75 m table looks like a person's lower body. Footprint cannot separate them: a walking person's cluster was 0.63 x 0.39 m (median), 90 % within 0.75 x 0.58 m; a table was 0.92 x 0.55 m.
- **A person within 0.2 m of a wall** falls into the mask's margin, and **a person within 0.25 m of furniture** joins its cluster (often "too large").
- **No foreground without a map match**, by design: to start, AMCL's pose has to be within 0.4 m and 5° of the truth; after that the match carries itself, as long as AMCL stays within 1 m and 10°. Where the scan sees few walls in the 0.5-1.0 m band (open areas, glass), the hit fraction may fall under 30 %; the threshold was set from one place on floor 15 only. Along a corridor with no features, the match cannot see an error along it and keeps AMCL's value there.
- **Deskewing uses odometry**, which drifts slowly; it only matters within one 0.1 s scan.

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

Conventions: no C++ namespace (the package is the scope), plain structs in `types.hpp`, one class per header/source pair, ROS 2 (uncrustify) style. The package builds as `Release` unless a build type is given, because colcon passes none here (`-O0`).

## Next steps

From [`plan.new.md`](../plan.new.md):

1. **Tracking on real bags**: tune on the bags in [`plan.tracking.md`](../plan.tracking.md) section 9; decide whether a point-displacement check is needed for "moving".
2. **Static objects**: a saved background layer from an empty walk-through, and a "not a person" list in map coordinates for what the camera rejected.
3. **`/tracked_objects`**: new messages in `guide_dog_interfaces`, with range, bearing and radial velocity relative to the robot.
4. **Mission**: new states ORIENT (turn to a LiDAR candidate so the camera can confirm) and WAIT_FOR_PERSON (GUIDE lost the person), started with `tracking:=true`.
