# Guide Dog Go2: approach and architecture

Status on 2026-11-14. Describes the code on branch `feat/host_mode` at commit `44d034c` (host mode, with the follow check). Code paths are relative to the repository root.

**How to read this.** It starts with one picture of the idea, then zooms in step by step, the way a map app does:

| Level | Section | Question it answers |
|---|---|---|
| 0 | [The idea](#1-the-idea-in-one-picture) | What does the robot do, and what is the trick? |
| C4 level 1 | [System context](#2-c4-level-1-system-context) | Who and what does the robot deal with? |
| C4 level 2 | [Containers](#3-c4-level-2-containers) | Which programs run where, and what do they send each other? |
| C4 level 3 | [Components](#4-c4-level-3-components) | What is inside the two main programs? |
| C4 level 4 | [Code](#5-c4-level-4-code) | The mission's data structures, and the tracker's classes one by one |
| Runtime | [Behaviour](#6-runtime-the-state-machine-and-one-visit) | The state machine, and one visit from start to end |
| Deep | [Algorithms](#7-the-algorithms-with-examples) | Each algorithm, with a worked example |
| | [Deployment](#8-deployment), [Interfaces](#9-interfaces), [Design decisions](#10-design-decisions), [Words used](#11-words-used) | |

Diagrams are Mermaid, which GitHub and VS Code (Markdown Preview Enhanced) render. The C4 diagrams are drawn as flowcharts in the usual C4 colors:

```mermaid
flowchart LR
  P(["Person"]):::person
  S["Our software system"]:::system
  C["Container: a program"]:::container
  K["Component: part of a program"]:::component
  X["External system"]:::external
  D[("Data")]:::data
  classDef person fill:#08427b,stroke:#052e56,color:#ffffff
  classDef system fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef container fill:#438dd5,stroke:#2e6295,color:#ffffff
  classDef component fill:#85bbf0,stroke:#5d82a8,color:#000000
  classDef external fill:#999999,stroke:#6b6b6b,color:#ffffff
  classDef data fill:#f5f5f5,stroke:#999999,color:#000000
```

---

## 1. The idea in one picture

A Unitree Go2 waits at a station, like a receptionist. When someone comes to it, it turns to them, checks that they are a person, recognises them, greets them, walks them to a destination, checks along the way that they follow, and goes back to its station.

**The trick: the LiDAR proposes, the camera confirms.** The camera only sees about 35° to each side. The LiDAR on the robot's back sees all around, about 6 m, 10 times a second, but cannot tell a person from a coat stand. So each sensor answers the question it is good at:

```mermaid
flowchart LR
  L["Hesai XT16 LiDAR<br/>360°, 10 Hz"] --> T["LiDAR tracker<br/>person-shaped candidates<br/>with IDs and speeds"]
  T --> W{"WATCH<br/>did someone<br/>come to me?"}
  W -->|"yes: turn to them"| C{"Camera<br/>is it a person?"}
  C -->|"no"| W
  C -->|"yes"| F{"Face recognition<br/>is it someone<br/>I am looking for?"}
  F -->|"no: politely decline"| W
  F -->|"yes"| G["Greet, wave,<br/>guide to destination,<br/>check they follow"]
  G --> R["Back to the station"]
  R --> W
```

| Question | Sensor | State |
|---|---|---|
| Did someone come to me? | LiDAR tracks | WATCH |
| Is it a person? | Camera, person detector | ORIENT, APPROACH, ALIGN |
| Who is it? | Camera, face recognition | IDENTIFY |
| Are they still following me? | LiDAR tracks | GUIDE, WAIT_FOR_PERSON |

What each sensor sees, from above:

```
                              front
                     \       35° | 35°      /
                      \          |         /        camera: about ±35°
                       \         |        /
            · · · · · · \ · · · · · · · / · · · · · ·
         ·               \       |      /               ·
       ·                  \      |     /                  ·
      ·                     [  ROBOT  ]                    ·
       ·        V                                         ·
         ·   visitor at +106°:                          ·
            · invisible to the camera, seen by the LiDAR
                 · · · · · · · · · · · · · · · · · ·
                        LiDAR: all around, ~6 m
```

---

## 2. C4 level 1: system context

Who and what the robot deals with. The robot's own sensors and computer are inside the system; the Go2's body is outside, as a platform we control through its API.

```mermaid
flowchart TB
  VIS(["Visitor<br/>[Person]<br/>comes to the robot,<br/>is greeted and guided"]):::person
  PAS(["Passer-by<br/>[Person]<br/>walks past, must be ignored"]):::person
  OP(["Operator<br/>[Person]<br/>maps the floor, enrolls faces,<br/>starts the mission, watches"]):::person

  SYS["Guide Dog Host<br/>[Software system on the robot]<br/>waits at a station, notices visitors,<br/>confirms, recognises, greets, guides"]:::system

  GO2["Unitree Go2<br/>[External system]<br/>legs, IMU, odometry, speaker"]:::external
  MAP[("Building map<br/>[Data]<br/>2D occupancy grid from SLAM")]:::data
  FDB[("Enrolled faces<br/>[Data]<br/>one mean embedding per person")]:::data
  TTS["Google TTS<br/>[External system, optional]<br/>speech for new phrases;<br/>espeak-ng offline instead"]:::external

  VIS -->|"walks up, is greeted, follows"| SYS
  PAS -.->|"walks past"| SYS
  OP -->|"start, initial pose, monitoring"| SYS
  OP -->|"enrolls"| FDB
  MAP -->|"loaded at start"| SYS
  FDB -->|"loaded at start"| SYS
  SYS -->|"walk, turn, wave commands"| GO2
  GO2 -->|"IMU yaw, odometry"| SYS
  SYS -->|"phrases to play"| GO2
  SYS -.->|"text of new phrases"| TTS

  classDef person fill:#08427b,stroke:#052e56,color:#ffffff
  classDef system fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef external fill:#999999,stroke:#6b6b6b,color:#ffffff
  classDef data fill:#f5f5f5,stroke:#999999,color:#000000
```

---

## 3. C4 level 2: containers

The programs (ROS 2 nodes) and where they run. Arrows are labeled with the ROS topic, service or action.

```mermaid
flowchart LR
  subgraph JET["Jetson on the robot: Ubuntu 20.04, ROS 2 Foxy, CycloneDDS"]
    HES["Hesai driver<br/>[C++ node]<br/>3D cloud, 10 Hz"]:::container
    RSD["RealSense driver<br/>[node]<br/>colour image 1280x720"]:::container
    TRK["lidar_tracker<br/>[C++ node]<br/>candidates and tracks"]:::container
    PER["face_recognition_node<br/>[Python node, ONNX Runtime, CPU]<br/>person boxes and faces"]:::container
    FSM["host_fsm<br/>[C++ node, YASMIN]<br/>the mission"]:::container
    SLC["pointcloud_to_laserscan<br/>[node]<br/>2D scan slices"]:::container
    NAV["Navigation<br/>[Nav2, AMCL, map server]<br/>localisation and paths"]:::container
    BAS["Base bridge<br/>[cmd_vel_bridge, odom_to_tf,<br/>state publishers]"]:::container
    SPK["Speech<br/>[tts_node, go2_rtc_keepalive]"]:::container
    VWR["YASMIN viewer<br/>[web server]"]:::container
  end
  subgraph GO["Unitree Go2"]
    SPORT["Sport mode<br/>[firmware]<br/>walk, turn, wave"]:::external
    STATE["Robot state<br/>[firmware topics]<br/>IMU yaw, odometry"]:::external
    AUD["Audio hub<br/>[firmware]<br/>speaker"]:::external
  end
  subgraph LAP["Operator laptop"]
    RVIZ["RViz"]:::external
    WEB["Browser"]:::external
  end

  HES -->|"/lidar_points"| TRK
  HES -->|"/lidar_points"| SLC
  SLC -->|"/scan, /scan_loc"| NAV
  NAV -->|"/map, /amcl_pose, TF"| TRK
  TRK -->|"/lidar_tracker/tracks"| FSM
  RSD -->|"colour image"| PER
  PER -->|"/detected_face"| FSM
  STATE -->|"/sportmodestate"| FSM
  FSM -->|"navigate_to_pose"| NAV
  NAV -->|"/cmd_vel"| BAS
  FSM -->|"/cmd_vel for turns"| BAS
  STATE -->|"odometry"| BAS
  BAS -->|"TF odom to base_link"| NAV
  BAS -->|"sport API Move"| SPORT
  FSM -->|"sport API Hello: the wave"| SPORT
  FSM -->|"/speak, /announce"| SPK
  SPK -->|"WAV clips"| AUD
  FSM -->|"/fsm_viewer"| VWR
  VWR -->|"web page"| WEB
  TRK -.->|"debug clouds"| RVIZ
  NAV -.->|"map, paths"| RVIZ

  classDef container fill:#438dd5,stroke:#2e6295,color:#ffffff
  classDef external fill:#999999,stroke:#6b6b6b,color:#ffffff
```

Notes:

- `host_fsm` turns the robot itself (ORIENT, ALIGN) by publishing `/cmd_vel`; Nav2 publishes `/cmd_vel` while walking. They never do both at once: a state cancels its Nav2 goal before it turns.
- With `perception:=face`, `face_recognition_node` publishes both named faces and plain "Person" boxes on `/detected_face`. Without it, `perception_node` (YOLOv8n only) does.
- The older patrol mission (`guide_dog_mission`, `main_fsm`) is a different container in the same place. Only one of the two runs at a time.

---

## 4. C4 level 3: components

### 4.1 Inside `lidar_tracker`

One pass per LiDAR scan, 6-7 ms on the Jetson's CPU, no machine learning.

```mermaid
flowchart LR
  IN["/lidar_points<br/>~64,000 points"] --> PRE["CloudPreprocessor<br/>filters, deskew,<br/>10 cm voxels"]:::component
  MAPIN["/map, /amcl_pose, TF"] --> MM["MapMatcher<br/>fixes the pose<br/>every scan"]:::component
  MAPIN --> MSK["MapMask<br/>free space at least<br/>0.2 m from walls<br/>built once"]:::component
  PRE --> MM
  MM --> FG["Foreground test"]:::component
  MSK --> FG
  FG --> CL["Clusterer<br/>grid-hash flood fill,<br/>2D PCA shape"]:::component
  CL --> SP["ClusterSplitter<br/>cuts clusters that<br/>hold two tracks"]:::component
  SP --> SF["ShapeFilter<br/>size, on the floor,<br/>tall enough"]:::component
  SF --> TR["Tracker<br/>Kalman, gate, Hungarian,<br/>track life, votes, still mode"]:::component
  TR -.->|"predicted tracks"| SP
  TR --> OUT["~/tracks, ~/candidates,<br/>~/foreground, ~/clusters"]

  classDef component fill:#85bbf0,stroke:#5d82a8,color:#000000
```

| Component | File | Section in this doc |
|---|---|---|
| CloudPreprocessor | `guide_dog_tracking/src/cloud_preprocessor.cpp` | [7.2](#72-deskew) |
| MapMatcher | `guide_dog_tracking/src/map_matcher.cpp` | [7.3](#73-map-match) |
| MapMask | `guide_dog_tracking/src/map_mask.cpp` | [7.4](#74-foreground-clusters-and-shape) |
| Clusterer | `guide_dog_tracking/src/clusterer.cpp` | [7.4](#74-foreground-clusters-and-shape) |
| ClusterSplitter | `guide_dog_tracking/src/cluster_splitter.cpp` | [7.7](#77-splitting-merged-clusters) |
| ShapeFilter | `guide_dog_tracking/src/shape_filter.cpp` | [7.5](#75-shape-filter-and-ring-height) |
| Tracker | `guide_dog_tracking/src/tracker.cpp` | [7.6](#76-tracking) |

### 4.2 Inside `host_fsm`

One node, two threads: the ROS callbacks on a background thread, the state machine on the main thread. The states share six helpers through one `HostContext`.

```mermaid
flowchart TB
  subgraph ROS["ROS 2 interfaces"]
    TT["/lidar_tracker/tracks"]
    DF["/detected_face"]
    SM["/sportmodestate"]
    CV["/cmd_vel"]
    NA["navigate_to_pose"]
    SA["/api/sport/request<br/>and response"]
  end
  subgraph HOST["host_fsm"]
    MISSION["HostMission<br/>YASMIN state machine,<br/>13 states, blackboard"]:::component
    TW["TrackWatcher<br/>tracks relative to the robot"]:::component
    HC["HeadingController<br/>turning in place,<br/>IMU yaw history"]:::component
    PC["PersonCamera<br/>detections as headings"]:::component
    IL["IgnoreList<br/>whom not to engage"]:::component
    NG["NavGoal<br/>one Nav2 goal at a time"]:::component
    PW["PawWave<br/>the greeting wave"]:::component
  end
  TT --> TW
  DF --> PC
  SM --> HC
  HC -->|"yaw at frame time"| PC
  HC --> CV
  NG --> NA
  PW --> SA
  MISSION --> TW
  MISSION --> HC
  MISSION --> PC
  MISSION --> IL
  MISSION --> NG
  MISSION --> PW

  classDef component fill:#85bbf0,stroke:#5d82a8,color:#000000
```

Which state uses which helper (read from the code):

| State | TrackWatcher | HeadingController | PersonCamera | IgnoreList | NavGoal | PawWave | `/speak` |
|---|---|---|---|---|---|---|---|
| IDLE | | | | | | | |
| GO_HOME, RETURN (`StationState`) | | | | | Nav2 action state | | |
| WATCH | ✓ | | | ✓ | | | |
| ORIENT | ✓ | ✓ | ✓ | ✓ | | | |
| APPROACH | ✓ | ✓ | ✓ | ✓ | ✓ | | |
| ALIGN | ✓ | ✓ | ✓ | | | | |
| IDENTIFY | ✓ | ✓ | ✓ | | | | |
| DECLINE | | | | ✓ | | | ✓ |
| GREET | | | | ✓ | | ✓ | ✓ |
| GUIDE | ✓ | | | | ✓ | | |
| WAIT_FOR_PERSON | ✓ | ✓ | | ✓ | | | ✓ |
| ARRIVE | | | | | | | ✓ |

Short lines that need no answer go on `/announce`; `/speak` is used where the state waits until the words have played.

### 4.3 Inside `face_recognition_node`

```mermaid
flowchart LR
  IMG["Colour image<br/>1280x720"] --> YOLO["YOLOv8n<br/>ONNX, letterboxed<br/>to 384x640<br/>person boxes"]:::component
  IMG --> SCRFD["SCRFD-10G<br/>faces with<br/>5 landmarks"]:::component
  SCRFD --> ALN["Align the face<br/>from the landmarks"]:::component
  ALN --> ARC["ArcFace ResNet-50<br/>512-number embedding"]:::component
  ARC --> DB["FaceDB<br/>cosine similarity to each<br/>person's mean embedding"]:::component
  DB --> PICK["One detection per frame:<br/>a named face if there is one,<br/>otherwise Unknown or Person"]:::component
  YOLO --> PICK
  PICK --> OUT2["/detected_face<br/>name, confidence,<br/>centre offset, frame stamp"]

  classDef component fill:#85bbf0,stroke:#5d82a8,color:#000000
```

All on the CPU with ONNX Runtime (InsightFace `buffalo_l` models). A face is named when its similarity to that person's mean embedding is at least 0.45 (`similarity_threshold`).

---

## 5. C4 level 4: code

### 5.1 The mission's data structures

The structures every state works with (`guide_dog_host/include/guide_dog_host/`):

```mermaid
classDiagram
  class HostContext {
    +Node node
    +HostConfig config
    +TrackWatcher tracks
    +HeadingController heading
    +PersonCamera camera
    +IgnoreList ignore
  }
  class HostTrack {
    +uint32 id
    +bool candidate
    +bool moving
    +bool coasting
    +double range
    +double bearing
    +double speed
    +double closing_speed
    +double sideways_speed
    +double travelled
    +double slow_for
    +double age
    +double map_x
    +double map_y
    +double first_map_x
    +double first_map_y
  }
  class CameraPerson {
    +string name
    +double heading
    +double offset
    +double confidence
    +double received
  }
  HostContext --> TrackWatcher : tracks
  HostContext --> PersonCamera : camera
  TrackWatcher ..> HostTrack : gives
  PersonCamera ..> CameraPerson : gives
```

The states pass information on through YASMIN's blackboard:

| Key | Type | Written by | Read by |
|---|---|---|---|
| `target_track_id` | int | WATCH | the states after it |
| `person_confirmed` | bool | WATCH (false), ORIENT, APPROACH | ORIENT, APPROACH |
| `guest_name` | string | WATCH (""), IDENTIFY | GREET |
| `at_station` | bool | GO_HOME, RETURN | WATCH |
| `approached` | bool | APPROACH | DECLINE (back to WATCH, or RETURN) |
| `follower_seen`, `follower_x`, `follower_y` | bool, double | GUIDE | WAIT_FOR_PERSON (where to look) |
| `guide_resumed` | bool | WAIT_FOR_PERSON | GUIDE |

### 5.2 The tracker's classes, one by one

`lidar_tracker` is one ROS 2 node, `LidarTracker` (`guide_dog_tracking/src/lidar_tracker.cpp`), that owns seven plain C++ classes. The node does all the ROS work (topics, TF, parameters); the classes only compute, so each can be tested or replayed on its own. They share three habits:

- **One settings struct each**, in `include/guide_dog_tracking/types.hpp`, holding the parameter defaults (`PreprocessorConfig`, `MapMatcherConfig`, `ClustererConfig`, `SplitterConfig`, `ShapeFilterConfig`, `TrackerConfig`).
- **Buffers kept between scans**, so a scan allocates almost no memory.
- **No PCL and no machine learning**: grids, sorting and small matrices.

#### How they fit together

```mermaid
classDiagram
  class LidarTracker {
    ROS 2 node
    +onMap(grid)
    +onPose(amcl_pose)
    +onCloud(cloud)
    -matchMap(map_from_odom, odom_from_base) MapMatch
    -canCarry(amcl_pose, odom_from_base, stamp) bool
  }
  class CloudPreprocessor {
    +process(cloud, mount, poses, step, out, stats) bool
    +scanDuration(cloud, duration)$ bool
  }
  class MapMask {
    +build(grid, inflation_radius, occupied_threshold) MapMaskStats
    +isForeground(x, y) bool
    +toGrid(grid) OccupancyGrid
  }
  class MapMatcher {
    +build(grid, occupied_threshold) bool
    +match(points, center_x, center_y) MapMatch
  }
  class Clusterer {
    +cluster(points, clusters, point_cluster)
    +describe(points, members)$ Cluster
  }
  class ClusterSplitter {
    +split(tracks, points, sensor_x, sensor_y, clusters, point_cluster) size_t
  }
  class ShapeFilter {
    +classify(clusters, odom_from_sensor)
  }
  class Tracker {
    +predict(stamp, stats)
    +update(clusters, stats)
    +tracks() TrackList
    +reset()
  }
  LidarTracker *-- CloudPreprocessor
  LidarTracker *-- MapMask
  LidarTracker *-- MapMatcher
  LidarTracker *-- Clusterer
  LidarTracker *-- ClusterSplitter
  LidarTracker *-- ShapeFilter
  LidarTracker *-- Tracker
  ClusterSplitter ..> Clusterer : uses describe
  ClusterSplitter ..> Tracker : reads predicted tracks
```

The order the node calls them in, for every cloud (`LidarTracker::onCloud`):

```mermaid
sequenceDiagram
  participant N as LidarTracker
  participant P as CloudPreprocessor
  participant MM as MapMatcher
  participant MK as MapMask
  participant CL as Clusterer
  participant TR as Tracker
  participant SP as ClusterSplitter
  participant SF as ShapeFilter
  Note over N: a cloud arrives, 10 Hz
  N->>N: TF: the LiDAR mount, and the robot pose every 10 ms across the scan
  N->>P: process(cloud, mount, poses)
  P-->>N: about 3,000 voxels in odom
  N->>N: start pose: the last match if recent, else AMCL
  N->>MM: match(voxels 0.5-1.0 m high, robot position)
  MM-->>N: correction, hit fraction, ok or not
  loop every voxel
    N->>MK: isForeground(x, y in map)
  end
  N->>CL: cluster(foreground voxels)
  CL-->>N: clusters with centroid, PCA shape, height range
  N->>TR: predict(scan time)
  N->>SP: split(predicted tracks, clusters)
  N->>SF: classify(clusters, LiDAR pose in odom)
  N->>TR: update(labelled clusters)
  N->>N: publish, but only topics someone subscribes to
```

Two details matter here. The tracker **predicts before the splitter runs and updates after the shape filter**, because the splitter cuts clusters where the predicted tracks say the objects are. And `predict` and `update` run **every scan, even with foreground off**: with no clusters, every track simply coasts.

The data the classes pass along, all in `types.hpp`:

| Struct | What it is | Filled by |
|---|---|---|
| `CloudPoint` | x, y, z, intensity as floats: 16 bytes, so it copies straight into a `PointCloud2` | CloudPreprocessor |
| `MapMatch` | the correction (dx, dy, dyaw), hit fractions before and after, `at_edge`, `ok` | MapMatcher |
| `Cluster` | centroid, main axis, length, width, height range, point count; then range, ring top, required top and label | Clusterer, then ShapeFilter |
| `Track` | ID, state, Kalman state and covariances, average size and top, detection history, votes, moving and still flags | Tracker |

#### LidarTracker: the node

| | |
|---|---|
| Job | Owns the seven classes, does the ROS work, runs the steps in order |
| Reads | `/lidar_points` (the cloud), `/map` (latched: builds MapMask and MapMatcher once), `/amcl_pose` (only AMCL's reported spread, for the log), TF |
| Writes | `~/tracks` (the mission reads this), `~/candidates`, `~/foreground`, `~/background`, `~/clusters`, `~/mask` (latched, for RViz) |

Things it does itself, not in a class:

- **Poses for deskewing.** The Hesai stamps a cloud with its first point's time. The node reads the scan's length from the points' `timestamp` field, then looks up the robot's pose every `deskew_step` (0.01 s) across it. If the times look wrong (over 0.5 s), it does not deskew rather than deskew badly.
- **The planar map → odom.** AMCL's transform also undoes the robot's height and tilt. Applied to a point 1.5-2 m up, the standing Go2's ~5° pitch moved it 0.1-0.16 m sideways, most of the 0.2 m wall margin. So the node keeps only the planar part (x, y, yaw).
- **Choosing the map match's start pose** (`canCarry`): the last good match while it is at most 2 s old and within 1 m and 10° of AMCL, otherwise AMCL's pose.
- **Applying the correction** (`matchMap`): every point $p$ becomes $c + (dx, dy) + R(d\psi)\,(p - c)$, turning about the robot's position $c$.
- **Lazy publishing.** It only builds the messages someone subscribes to. That is why the mission's subscription to `~/tracks` is also what keeps the tracks coming.
- **Saying why foreground is off**: no map yet, no initial pose, too few points to match, best pose on the window's edge, or too few points on walls. Logged once per change.

#### CloudPreprocessor: raw cloud to a few thousand voxels

| | |
|---|---|
| Job | Turns one raw cloud into the points that could belong to people, in `odom` |
| Main call | `process(cloud, base_from_sensor, odom_from_base[], time_step, out, stats)` |
| Steps | 1. drop invalid points, points under 0.4 m or over 10 m away (horizontally), and hits on the robot's own body (a box in `base_link`). 2. move each point to `odom` with the robot pose nearest its own time. 3. keep 0.2-2.1 m above the floor. 4. average into 10 cm voxels |
| Voxel key | each axis's cell index packed into 21 bits of one 64-bit number, used in a hash map that is kept between scans |
| Reports | `PreprocessStats`: points in, in range, in the height band, out |

**Example.** A typical cloud: ~64,000 points in, ~3,000 voxels out. The voxel grid also merges the XT16's two returns per beam into one point.

#### MapMask: is this spot free space?

| | |
|---|---|
| Job | Decides whether a point in `map` is foreground |
| Main calls | `build(grid, inflation_radius = 0.2, occupied_threshold = 65)` once; `isForeground(x, y)` per voxel |
| How | One byte per map cell: 1 when the cell is known free and at least 0.2 m from every occupied cell, else 0. Built by stamping a 0.2 m disc around every occupied cell |
| Also | `toGrid` shows the mask in RViz: free 0, inflated 50, occupied 100, unknown −1 |

**Example.** A voxel 0.15 m from a wall: background. The same voxel 0.3 m from the wall, on a known free cell: foreground. A voxel outside the map or behind glass (unknown cells): background, because unknown never counts as free.

#### MapMatcher: correcting AMCL every scan

| | |
|---|---|
| Job | Finds the small shift and turn that put the scan on the map's walls, and says whether to trust it |
| Main calls | `build(grid)` once; `match(points, center_x, center_y)` per scan |
| Score field | per map cell: 100 on a wall, falling linearly to 0 at 0.2 m. A point scoring 50 or more (within 0.1 m) is a **hit** |
| Search | points turned into grid cells relative to the robot. Each yaw is applied once (`turn`), then the x, y shifts are whole-cell offsets (`sum`), which is why the search is fast. Coarse: yaw in 1° steps within ±5°, x and y every 2 cells (0.1 m on a 5 cm map) within ±0.4 m. Fine: ±0.5° in 0.25° steps and ±1 cell around the best |
| Value | mean score, minus a pull towards the start pose: weight 0.02 at the window's edge |
| Result | `MapMatch`: dx, dy, dyaw, hit fraction at the corrected and at the start pose, `at_edge`, `ok` (at least 50 points, at least 30 % hits, not on the edge) |

**Example (live, robot standing).** 63 % of ~665 points on walls after the match, against 45 % at AMCL's pose; AMCL's pose corrected by 0.11 m and 2.5°; 2.8 ms of the 6.4-6.8 ms per scan.

#### Clusterer: grouping foreground voxels

| | |
|---|---|
| Job | Groups foreground voxels into objects |
| Main calls | `cluster(points, clusters, point_cluster)`; `describe(points, members)` (static, also used by the splitter) |
| How | Each voxel gets a cell key on a 0.25 m grid; the list is sorted by key, and a hash map points from each cell to its run in that list. A flood fill from each unvisited voxel looks only in the 3 x 3 cells around it. Groups under 4 voxels are noise (`point_cluster` is −1 for them) |
| Why 2D | Height is ignored on purpose: the XT16's rings are 2° apart (0.35 m at 10 m), so joining in 3D would split a far person into slices |
| `describe` | centroid, main axis by 2D PCA, length along it, width across it (between voxel centres), lowest and highest point |

**Example (illustration).** Five voxels at (2.00, 1.00), (2.10, 1.05), (2.20, 1.10), (2.30, 1.10) and (3.00, 1.00). The first four are each within 0.25 m of the next, so they form one group; the fifth is 0.7 m away, alone, and under 4 voxels: noise.

#### ClusterSplitter: cutting clusters that hold two objects

| | |
|---|---|
| Job | Cuts a cluster that two or more tracks claim (two people side by side, a person brushing past a chair) |
| Main call | `split(tracks, points, sensor_x, sensor_y, clusters, point_cluster)`, with the tracks already predicted to this scan. Returns how many clusters it cut |
| Claimants | every confirmed or coasting track, with its reach $R = \tfrac12\bar\ell + 0.15 + \sigma$ ($\sigma$: its larger position standard deviation). A track claims a cluster when at least 3 of the cluster's voxels are within its reach |
| Cut when | at least two claimants remain after dropping any within 0.3 m of a stronger one (two tracks on one object); the cluster is longer than each of them by 0.15 m; it is within 6 m of the LiDAR; and at least one claimant is a candidate track, moving, or mostly labelled candidate |
| Cut how | each voxel goes to the claimant nearest in units of reach; a track in still mode only takes voxels inside its reach. Voxels more than 1.5 reaches from every claimant form a part of their own. Each part of at least 4 voxels becomes a new cluster through `Clusterer::describe` |

**Why the "candidate or moving" condition.** Without it, long furniture with several tracks along it was cut up to 4 times per scan in the recorded bags. The pieces kept their tracks alive, and some were person-sized, which added false candidate tracks.

#### ShapeFilter: is it person-shaped?

| | |
|---|---|
| Job | Labels each cluster; only `kCandidate` is person-shaped |
| Main call | `classify(clusters, odom_from_sensor)`, which sets `range`, `ring_top`, `required_top` and `label` |
| Checks, in order | longer than 1.0 m or wider than 0.8 m: `kTooLarge`. Shorter than 0.15 m: `kTooSmall` (the edge of a pillar). Lowest point above 0.8 m: `kFloating` (on top of mapped furniture). Top below `required_top`: `kTooLow`. Otherwise `kCandidate` |
| Ring top | the top ring's elevation (15° minus a 3° margin) at the cluster's bearing, turned by the LiDAR's real pose in `odom`, so the robot's pitch and roll count. `required_top` = the smaller of 1.2 m and the ring top |

**Example.** The standing Go2 leans about 5° nose-down, so at 3 m the LiDAR sees up to about 0.9 m in front and about 1.4 m behind. A person 3 m in front needs a top of 0.9 m; one 3 m behind needs 1.2 m (the cap). A chair (top ~0.9 m) 3 m behind: `kTooLow`.

#### Tracker: following every cluster over time

| | |
|---|---|
| Job | Gives every cluster an identity over time, with a velocity and flags |
| Main calls | `predict(stamp)` at the start of a scan; `update(clusters)` after the shape filter; `tracks()` in between (for the splitter) |
| Tracks everything | every cluster gets a track, not only candidates. Whether a track is a candidate is a vote over its last labels. This is what lets a person stay tracked through a scan where they looked "too low" |
| Time checks | if the cloud time goes backwards or jumps more than 2 s (a bag restarted), all tracks are dropped |

`update` step by step:

1. **Cost matrix.** Rows are tracks; columns are the clusters, then one "unpaired" column per track. Each cell is the pairing score, or $10^9$ when the pair is past the gate (squared Mahalanobis distance over 9.21, or more than 1.5 m apart). A track's own unpaired column costs $10^4$; other tracks' unpaired columns cost $10^9$.
2. **Hungarian assignment** (`assignMinCost`) picks the lowest total. Since every real pair costs less than $10^4$, it first pairs as many tracks as it can.
3. **Paired tracks** get the Kalman update, their average length and width move 20 % towards the new cluster, the top height too if the LiDAR saw the top, and a vote for the label.
4. **Unpaired tracks** count a miss and coast.
5. **Track life**: tentative becomes confirmed at 3 hits in the last 5 scans; tentative is deleted after 3 misses in a row; a reported track is deleted after 1 s unseen (3 s in still mode).
6. **New tracks** start from the clusters nobody took, at velocity 0.
7. **Flags**: candidate (at least 5 votes, at least 60 % of the last 20 candidate), moving, still mode.

**Example: the cost matrix (illustration).** Two tracks A and B, two clusters:

| | cluster 1 | cluster 2 | A unpaired | B unpaired |
|---|---|---|---|---|
| **A** | 1.0 | 2.0 | $10^4$ | $10^9$ |
| **B** | 1.5 | 8.0 | $10^9$ | $10^4$ |

The best total is A-2 + B-1 = 3.5. Now suppose B-1 were past the gate ($10^9$). B's choices are cluster 2 (8.0) or staying unpaired ($10^4$), so the best total is A-1 + B-2 = 9.0. Leaving B unpaired would cost at least $10^4$: the matrix prefers pairing everyone it can.

**Example: reading a track's history (illustration).** `recent` keeps the last scans as bits, newest lowest. `recent = 0b01011` reads, newest first: hit, hit, missed, hit, missed. That is 3 hits in the last 5 scans, so a tentative track becomes confirmed with this scan's hit. One scan earlier it had only 2.

---

## 6. Runtime: the state machine and one visit

### 6.1 The host state machine (13 states)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> GO_HOME: START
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

Four rules shape it:

1. **Every visit ends back at the station.** Once the robot has walked away, every way out goes through RETURN. Only when it cannot reach the station does it go to IDLE.
2. **Losing the camera is not losing the person.** If ALIGN or IDENTIFY lose the person in the image but the LiDAR still tracks them (LOST_FACE), it goes back to ORIENT and turns to the track. No 360° search.
3. **Only people it is looking for are guided.** A person the camera confirms but who is not enrolled is declined politely ("Hmm, I am not looking for you. Have a nice day!") and not engaged again while the tracker follows them.
4. **It checks that the guest follows.** GUIDE watches the guest's LiDAR track; if they fall behind, it stops and calls them (WAIT_FOR_PERSON).

### 6.2 One visit, step by step

Based on a real run (2026-11-03, run 3), with the follow check added since:

```mermaid
sequenceDiagram
  autonumber
  actor V as Visitor
  participant L as lidar_tracker
  participant F as host_fsm
  participant C as face_recognition_node
  participant N as Nav2
  participant G as Go2
  participant S as tts_node

  V->>L: walks towards the robot from +106 degrees
  L->>F: track 76, candidate, 2.3 m, walked 5.3 m
  Note over F: WATCH, rule 2, coming towards me
  F->>S: Is someone there?
  F->>G: turn towards the track (ORIENT)
  C->>F: Person, at a heading within 10 degrees of the track
  Note over F: confirmed, close, go to ALIGN
  F->>S: Hi there! Please look at me for a moment.
  F->>G: small turns to centre them (ALIGN)
  C->>F: an enrolled name
  Note over F: IDENTIFY, IDENTIFIED
  F->>G: Hello (wave)
  F->>S: Hello Alex! Please follow me...
  F->>N: goal at the destination (GUIDE)
  N->>G: walk
  L->>F: guest track stays within 3.5 m
  N-->>F: arrived
  F->>S: We have arrived... I am going back to my station.
  F->>N: goal at the station (RETURN)
  N-->>F: arrived
  Note over F: WATCH again
```

---

## 7. The algorithms, with examples

Real numbers come from the project's docs and logs (`guide_dog_tracking/ALGORITHMS.md`, `guide_dog_host/ALGORITHMS.md`, `guide_dog_host/STATION.md`). Examples marked **illustration** use made-up inputs to show how a formula behaves.

### 7.1 One scan through the tracker

```mermaid
flowchart TB
  A["Raw cloud<br/>~64,000 points, one scan takes 0.1 s"] --> B["Filter<br/>0.4-10 m away, 0.2-2.1 m high,<br/>outside the robot's body"]
  B --> C["Deskew<br/>each point moved with the pose<br/>at its own time"]
  C --> D["10 cm voxels<br/>~3,000 left"]
  D --> E["Map match<br/>~700 voxels 0.5-1.0 m high,<br/>about 3 ms"]
  E --> F["Foreground<br/>voxels in free space,<br/>off the map's walls"]
  F --> G["Clusters<br/>joined within 0.25 m,<br/>at least 4 voxels"]
  G --> H["Split merged clusters"]
  H --> I["Shape filter<br/>which clusters are<br/>person-shaped: candidates"]
  I --> J["Tracker<br/>IDs, velocities,<br/>candidate and moving flags"]
```

### 7.2 Deskew

**Problem.** A scan takes about 0.1 s. If the robot turns during it, the first and last points of the scan were measured from different poses, and a straight wall comes out bent.

**Method.** Look up the robot's pose at 11 evenly spaced times across the scan ($\Delta = 0.01$ s) and move each point with the pose nearest its own time:

$$
i_j = \operatorname{round}\!\left(\frac{t_j - t_0}{\Delta}\right),\qquad
p^{odom}_j = T_{odom\leftarrow base}(t_{i_j})\;T_{base\leftarrow sensor}\;p_j
$$

**Example.** The time error is at most $\Delta/2 = 5$ ms, which is 0.26° when turning at 0.9 rad/s. In a simulated turn at 0.9 rad/s with one person in the room: **19 clusters and 9 candidates per scan** with neither deskew nor map match, **8 and 3.6** with the map match only, **1 and 1** (the person) with both.

### 7.3 Map match

**Problem.** AMCL's pose is usually 0.1-0.3 m and 1-3° off, and the foreground test needs better than 0.2 m.

**Method.** Each map cell scores how close it is to a wall (100 on a wall, 0 at 0.2 m). Try small shifts and turns of the scan and keep the one that puts most points on walls, with a small pull back towards the start pose:

$$
J = \frac{1}{100N}\sum_{k=1}^{N} s(p'_k) \;-\; 0.02\left[\left(\tfrac{\Delta x}{0.4}\right)^2 + \left(\tfrac{\Delta y}{0.4}\right)^2 + \left(\tfrac{\Delta\theta}{5^\circ}\right)^2\right]
$$

```mermaid
flowchart TB
  S{"Last good match at most 2 s old<br/>and within 1 m and 10° of AMCL?"}
  S -->|"yes"| P1["Start from the last match,<br/>carried forward by odometry"]
  S -->|"no"| P2["Start from AMCL's pose"]
  P1 --> CO["Coarse search<br/>±5° in 1° steps, ±0.4 m in 0.1 m steps<br/>11 x 9 x 9 = 891 poses"]
  P2 --> CO
  CO --> FI["Fine search around the best<br/>±0.5° in 0.25° steps, ±0.05 m in 0.05 m steps<br/>5 x 3 x 3 = 45 poses"]
  FI --> GA{"At least 50 points, at least 30 % on walls,<br/>best pose not on the window's edge?"}
  GA -->|"yes"| USE["Use the corrected pose<br/>for this scan's foreground"]
  GA -->|"no"| SKIP["No foreground this scan"]
```

**Example (live, robot standing).** AMCL's pose was corrected by **0.11 m and 2.5°**; the share of points on walls rose from **45 % to 63 %**; the match took **2.8 ms** of the 6.4-6.8 ms per scan. With AMCL lagging (a simulated test), starting from the last match kept the match working in **100 %** of scans, against **64 %** when starting from AMCL each time.

### 7.4 Foreground, clusters and shape

**Foreground.** A voxel counts as foreground when its map cell is known free space at least 0.2 m from every wall. Walls and mapped furniture disappear; people, moved chairs and open doors remain. People who stand still remain too, which a motion-based detector would miss.

**Clusters.** Voxels within 0.25 m of each other (height ignored) form a cluster. A grid with 0.25 m cells means each voxel's neighbours are in the 3 x 3 cells around it, so a flood fill finds all clusters in well under 1 ms.

**Shape by PCA.** For each cluster, the main axis is

$$
\phi = \tfrac{1}{2}\operatorname{atan2}\!\left(2S_{xy},\; S_{xx} - S_{yy}\right),\qquad S_{xx} = \sum (x - \bar x)^2 \text{ and so on}
$$

and the cluster's **length** is its extent along that axis, its **width** across it.

**Example.** A walking person's footprint measured **0.63 x 0.39 m** (median); a table, **0.92 x 0.55 m**.

### 7.5 Shape filter and ring height

```mermaid
flowchart LR
  K["Cluster"] --> S1{"length ≤ 1.0 m<br/>and width ≤ 0.8 m?"}
  S1 -->|"no"| N1["too large"]
  S1 -->|"yes"| S2{"length ≥ 0.15 m?"}
  S2 -->|"no"| N2["too thin"]
  S2 -->|"yes"| S3{"bottom ≤ 0.8 m?<br/>stands on the floor"}
  S3 -->|"no"| N3["floating"]
  S3 -->|"yes"| S4{"top ≥ min of 1.2 m<br/>and the ring height?"}
  S4 -->|"no"| N4["too low"]
  S4 -->|"yes"| Y["candidate"]
```

**Ring height.** The LiDAR cannot see above its top ring (we use 12°). So "tall enough" only asks for what the LiDAR could have seen at that distance, with the robot's real tilt included:

$$
h_{ring} = z_{sensor} + \rho\,\frac{u_z}{\sqrt{u_x^2 + u_y^2}}
$$

where $u$ is the top ray's direction turned by the LiDAR's rotation and $\rho$ the cluster's distance.

**Example.** A level robot with the LiDAR 0.42 m up, a person 2 m away: $h_{ring} = 0.42 + 2\tan 12° \approx$ **0.85 m**. A 1.75 m person only shows up to 0.85 m, so the rule asks for 0.85 m, not 1.2 m. Ignoring the robot's tilt (it leans up to 5° nose-down) called a walking person "too low" in **32 %** of scans; with the tilt, a person walking a loop was a candidate in **124 of 129 scans (96 %)**.

### 7.6 Tracking

Every scan:

```mermaid
flowchart TB
  P["Predict every track<br/>to this scan's time"] --> SPL["Split clusters that<br/>two tracks claim"]
  SPL --> LAB["Label clusters<br/>candidate or not"]
  LAB --> COST["Pairing cost for every<br/>track and cluster,<br/>ruled out beyond the gate"]
  COST --> HUN["Hungarian assignment<br/>lowest total cost,<br/>one to one"]
  HUN --> UPD["Update paired tracks"]
  HUN --> NEW["Start tentative tracks<br/>from unpaired clusters"]
  HUN --> MISS["Unpaired tracks coast<br/>or are deleted"]
  UPD --> VOTE["Votes: candidate track,<br/>moving, still mode"]
  NEW --> VOTE
  MISS --> VOTE
  VOTE --> PUB["Publish confirmed<br/>and coasting tracks"]
```

**Kalman filter.** Per axis ($x$ and $y$ separately), the state is position and velocity. The velocity fades towards zero when a track is not seen ($\tau = 1.5$ s), so a hidden track slows down instead of running off:

$$
F = \begin{pmatrix} 1 & \Delta t \\ 0 & e^{-\Delta t/\tau} \end{pmatrix},\qquad
P \leftarrow F P F^\top + Q,\qquad
\mathbf{s} \leftarrow \mathbf{s} + K\,(z - p)
$$

People may change velocity at up to $\sigma_a = 1.5$ m/s²; detections are off by $\sigma_z = 0.12$ m; speed is capped at 2 m/s.

**The gate.** A cluster can only pair with a track if its squared Mahalanobis distance is at most 9.21 (a real match falls outside only 1 % of the time) and it is within 1.5 m:

$$
d^2 = \frac{(x_c - \hat x)^2}{P^x_{pp} + r} + \frac{(y_c - \hat y)^2}{P^y_{pp} + r} \le 9.21
$$

**Example (illustration).** A track predicted at (3.0, 1.0) with $P_{pp} = 0.03$ on both axes, and $r = 0.12^2 = 0.0144$, so each denominator is 0.0444:

| Cluster at | $d^2$ | Result |
|---|---|---|
| (3.3, 1.1) | (0.09 + 0.01) / 0.0444 = 2.3 | can pair |
| (3.6, 1.0) | 0.36 / 0.0444 = 8.1 | can pair |
| (3.7, 1.0) | 0.49 / 0.0444 = 11.0 | ruled out |

The gate's radius here is $\sqrt{9.21 \times 0.0444} = 0.64$ m. It grows while a track is unsure and shrinks after each good update.

**Hungarian assignment.** Pick pairs with the lowest total cost, each track and cluster used at most once. Taking the cheapest pair first can go badly wrong:

| Cost | Cluster 1 | Cluster 2 |
|---|---|---|
| Track A | 1.0 | 2.0 |
| Track B | 1.5 | 8.0 |

Cheapest first: A-1 (1.0), then B-2 (8.0), total **9.0**. The best total: A-2 + B-1 = **3.5**. The Hungarian algorithm finds the best total, in under 0.1 ms for about 20 tracks.

**Track life:**

```mermaid
stateDiagram-v2
  [*] --> Tentative: unpaired cluster
  Tentative --> Confirmed: seen in 3 of the last 5 scans
  Tentative --> [*]: missed 3 scans in a row
  Confirmed --> Coasting: missed
  Coasting --> Confirmed: seen again
  Coasting --> [*]: unseen for 1 s, or 3 s in still mode
```

- **Candidate track:** at least 5 detections, and at least 60 % of the last 20 were person-shaped.
- **Moving:** faster than 0.3 m/s for 1 s, or moved 0.5 m within 2 s.
- **Still mode:** a track that is not a candidate and has been slower than 0.2 m/s for 2 s is treated as furniture: tighter noise ($\sigma_a = 0.05$ m/s², $\sigma_z = 0.06$ m), so its gate shrinks to about 0.2 m. **Example (illustration):** with $P_{pp} = 0.001$ and $r = 0.06^2$, the radius is $\sqrt{9.21 \times 0.0046} \approx 0.21$ m. A person walking past a chair can no longer be pulled onto the chair's track. **Measured:** a loop past two chairs went from 94 % covered, 3 IDs and 3 switches to 99 % and 1 ID.

### 7.7 Splitting merged clusters

**Problem.** Two people side by side (closer than 0.25 m) become one cluster: its centre is wrong for both, it is "too large", and only one track can take it.

**Method.** Each nearby track gets a reach around its predicted position:

$$
R_k = \tfrac{1}{2}\bar\ell_k + 0.15 + \sqrt{\max(P^x_{pp,k}, P^y_{pp,k})}
$$

A track claims the cluster if at least 3 of its points are within reach. With two or more claimants (and the cluster longer than each of them, within 6 m, at least one claimant a candidate or moving), every point goes to the nearest track in units of reach:

$$
k^*(q) = \arg\min_k \frac{\lVert q - \hat{\mathbf{p}}_k \rVert}{R_k}
$$

```
     one cluster, two people side by side        after the cut

        . . : . . . : . .                       a a a a | b b b b
      . (  .  A  .  ) ( . B . ) .               a a a a | b b b b
        . . : . . . : . .                       a a a a | b b b b
            reach A    reach B
```

**Example (illustration).** A person with average length 0.63 m and $P_{pp} = 0.01$: $R = 0.315 + 0.15 + 0.1 = 0.565$ m. **Measured:** two people side by side went from **11-13 IDs each to 1 each**.

### 7.8 WATCH: whom to engage

For each track, 10 times a second, relative to the robot:

$$
r = \lVert d \rVert,\qquad v_r = -\frac{v \cdot d}{r}\ \text{(closing speed)},\qquad v_t = \sqrt{\lVert v\rVert^2 - v_r^2}\ \text{(sideways)}
$$

```mermaid
flowchart TB
  T["Track"] --> Q0{"candidate, within 6 m,<br/>walked at least 1 m,<br/>not ignored?"}
  Q0 -->|"no"| X0["not considered"]
  Q0 -->|"yes"| Q1{"within 2.5 m and<br/>slow for 1 s?"}
  Q1 -->|"yes"| R1["rule 1:<br/>walked up and stopped"]
  Q1 -->|"no"| Q2{"coming for 0.5 s<br/>and within 4 m?"}
  Q2 -->|"yes"| R2["rule 2:<br/>coming towards me"]
  Q2 -->|"no"| Q3{"within 5 m and<br/>slow for 2 s?"}
  Q3 -->|"yes"| R3["rule 3:<br/>stopped further away"]
  Q3 -->|"no"| X1["not yet"]
  R1 --> QU["Queue, sorted by<br/>rule, then waited longest,<br/>then nearest"]
  R2 --> QU
  R3 --> QU
  QU --> ENG["Engage the first: ORIENT"]
```

**"Walked at least 1 m"** is measured as the furthest distance from where the track was first seen, $s = \max_k \lVert p_k - p_0 \rVert$, not as path length: a chair's track jitters 0.03-0.07 m per scan, which adds up to metres of path in a minute while its furthest distance stays under half a metre.

**"Coming"** means closing faster than 0.3 m/s **and** walking on a line that passes within 1 m of the robot. That distance is the **miss distance**:

$$
m = \min_\tau \lVert d + v\tau \rVert = \frac{r\,v_t}{\lVert v \rVert}
$$

**Example (simulated pass-by).** Someone walks past from A to B:

```
     A ●───────────────●───────────────● B      a person walks from A to B
         \             |
     2.81 m \          | 2.35 m: the miss distance
              \        |
                 \     |
                    R                           R = the robot
```

At A: $r = 2.81$ m, $\lVert v\rVert = 0.80$ m/s, $v_r = 0.44$ m/s, $v_t = 0.67$ m/s. They are getting closer, but $m = 2.81 \times 0.67 / 0.80 = 2.35$ m, more than 1 m: **walking past, not engaged**. Someone walking straight at the robot has $v_t \approx 0$, so $m \approx 0$.

**Queue example (illustration):**

| Person | Rule | Qualified at | Range | Served |
|---|---|---|---|---|
| A | 3 | 10.0 s | 4.2 m | third |
| B | 1 | 12.5 s | 2.0 m | second |
| C | 1 | 11.0 s | 2.4 m | **first** (rule 1, waited longest) |

**Measured (65 simulated environments).** Visitors who walked up or came towards the robot were engaged **95-97 %** of the time, those who stopped 2.5-5 m away **76 %**. The "walked 1 m" rule cut 3.45 false candidate tracks per minute to **0.12 camera checks on nothing** per minute.

### 7.9 The camera confirms

The camera reports where a person is in the image as an offset $o$ from −1 (left edge) to +1 (right edge). With the image half-width over the focal length, $640 / 912 = 0.70$:

$$
\beta_c = -\arctan(0.70\,o)\qquad\text{(positive to the left, like the tracks)}
$$

**Problem.** A detection arrives 0.2-0.45 s after its frame was taken. Turning at 0.8 rad/s, the robot has turned 9-21° since: more than the 10° allowed for a match.

**Method.** Compare both as **headings in the IMU's yaw frame**, using the robot's yaw *when the frame was taken*:

$$
h_{camera} = \psi_{imu}(t_{frame}) + \beta_c,\qquad h_{track} = \psi_{imu}(\text{now}) + \beta_{track}
$$

```mermaid
sequenceDiagram
  participant R as Robot, turning left at 0.8 rad/s
  participant C as Camera and detector
  participant P as PersonCamera
  Note over R: t = 0, yaw 40.0 deg
  R->>C: frame taken, person at offset -0.20
  Note over C: 0.3 s of detection
  Note over R: t = 0.3 s, yaw 53.75 deg
  C->>P: detection arrives
  Note over P: camera heading = 40.0 + 8.0 = 48.0 deg
  Note over P: track heading = 53.75 - 5.75 = 48.0 deg
  Note over P: within 10 deg, same person
```

**Example (illustration).** The person is at heading 48°. At the frame, the robot faced 40°, so the person was 8° to the left ($o = -0.20$). The detection arrives 0.3 s later, when the robot faces 53.75°. Using the yaw at the frame: 40 + 8 = **48°**, a match. Using the yaw now instead: 53.75 + 8 = 61.75°, which is 13.75° off and would wrongly fail the 10° test.

Other rules: the track is in the image when its bearing is within 30°; within 5 m, 3 s in view without a person means "not a person" (ignored); further away the robot walks closer first, since the person may just be too small in the image.

### 7.10 Turning in place

The Go2 ignores slow turn commands: in a test, 0.4-0.5 rad/s nudged it a few degrees and stopped; 0.6 gave about 0.25 rad/s; 0.8 gave about 0.6 rad/s, starting 0.35 s late. So the controller uses four modes, one step every 20 ms:

```mermaid
stateDiagram-v2
  [*] --> Turn: error above 15 deg
  [*] --> Settle: error 15 deg or less
  Turn --> Settle: error down to 12 deg
  Settle --> Pulse: still, error above tolerance
  Settle --> Hold: still, error within tolerance
  Pulse --> Settle: after T seconds
  Hold --> Turn: target moved more than 15 deg
  Hold --> Pulse: target moved past tolerance
```

| Mode | Command |
|---|---|
| Turn | $\omega = \operatorname{sign}(e)\,\operatorname{clamp}(1.5\lvert e\rvert,\ 0.6,\ 0.8)$ rad/s |
| Settle | 0, for 0.8 s and until turning slower than 0.2 rad/s |
| Pulse | 0.8 rad/s for $T = \operatorname{clamp}(0.21 + \lvert e\rvert_{deg}/14.6,\ 0.35,\ 1.0)$ s |
| Hold | 0: done. Tolerance 10° in ORIENT, 5° in ALIGN and IDENTIFY |

**Example.** A visitor at +106°: Turn at 0.8 rad/s down to 12° off; Settle; 8° left, so one pulse of $T = 0.21 + 8/14.6 = 0.76$ s; Settle; Hold. **On the robot:** +106° → +91° → +70° → +32° in about 3 s of turning, then pulses; ALIGN centred the person in 7.1 s.

### 7.11 Walking up to someone (APPROACH)

When the person stopped further away, the robot walks to a point 2 m short of them, facing them, and re-sends the goal if they shift by 0.5 m (at most once a second):

$$
u = \frac{p - c}{\lVert p - c \rVert},\qquad g = p - 2u,\qquad \psi_g = \operatorname{atan2}(u_y, u_x)
$$

**Example (illustration).** Robot at $c = (0, 0)$, person at $p = (4, 3)$: distance 5 m, $u = (0.8, 0.6)$, goal $g = (2.4, 1.8)$, facing $\operatorname{atan2}(0.6, 0.8) = 36.9°$.

```
          ● p = (4, 3)   person
         /
        ◎ g = (2.4, 1.8) goal, 2 m short, facing the person
       /
      /
     R c = (0, 0)
```

It stops when within 2.5 m (and counts as there until 3.0 m), and gives up if the goal would be more than 5 m from the station, if the person walks away faster than 0.3 m/s for 3 s, if the track is lost for 2 s, or after 40 s.

### 7.12 Guiding and the follow check

```mermaid
flowchart TB
  START["GUIDE: walking to the destination"] --> GR{"first 4 s?"}
  GR -->|"yes: let them start walking"| START
  GR -->|"no"| SEEN{"guest's track seen?"}
  SEEN -->|"yes"| NEAR{"within 3.5 m?"}
  NEAR -->|"yes"| START
  NEAR -->|"no, for 1 s"| LAG["LAGGING:<br/>cancel the goal"]
  SEEN -->|"no, for 3 s"| LAG
  LAG --> WAIT["WAIT_FOR_PERSON:<br/>turn to where they were last seen,<br/>call them"]
  WAIT --> BACKQ{"same track, or a person-shaped<br/>track, within 2 m?"}
  BACKQ -->|"yes"| GO["Great, let's go!<br/>back to GUIDE"]
  BACKQ -->|"after 8 s"| NUDGE["call again"]
  NUDGE --> BACKQ
  BACKQ -->|"after 30 s"| GIVE["Okay, maybe next time!<br/>RETURN"]
```

A person-shaped track within 2 m is taken as the guest under a new track ID, since the tracker may have lost and re-found them. The lines it says are in `quotes.hpp`; parameters in `config/host_mission.yaml` (`follow_range` 3.5 m, `follow_lag_time` 1 s, `follow_lost_time` 3 s, `follow_grace` 4 s, `back_range` 2 m, `follow_nudge_after` 8 s, `follow_give_up` 30 s).

**Example (illustration).**

| Time in GUIDE | Guest | Robot |
|---|---|---|
| 0-4 s | starts walking | grace period, no check |
| 4-12 s | 1.5-2.5 m behind | walks on |
| 12.0 s | stops to read a sign, 3.6 m behind | starts counting |
| 13.0 s | still 3.6 m behind | LAGGING: stops, turns back, "Psst, this way!" |
| 16.5 s | walks up to 1.8 m | "Great, let's go!", walks on |

### 7.13 The ignore list

Two kinds of entries, neither on a timer:

- **Track IDs**: people served, declined, walked away, or rejected. Dropped when the track ends.
- **Rejected objects**: the map spot $o$ of something the camera said is not a person. A track matches it only if it first appeared inside the spot and is still there:

$$
\lVert f - o \rVert \le 0.6\ \text{m} \quad\text{and}\quad \lVert p - o \rVert \le 0.6\ \text{m}
$$

**Example.** A coat stand's track ends and restarts as a new ID, first seen 0.2 m from its spot: ignored. A person walks in from 3 m away and stands right next to it: they were first seen outside the spot, so they are checked as usual. The spot is forgotten once nothing has been within 0.6 m of it for 30 s (the stand was carried away).

### 7.14 Recognising a face

The face's 512-number embedding is compared with each enrolled person's mean embedding by the angle between them:

$$
\cos\theta = \frac{a \cdot b}{\lVert a \rVert\,\lVert b \rVert},\qquad \text{named if } \cos\theta \ge 0.45
$$

**Example (illustration, 3 numbers standing in for 512).** Enrolled mean $a = (0.6, 0.8, 0)$.

| New face | $\cos\theta$ | Result |
|---|---|---|
| $b = (0.5, 0.7, 0.5)$ | 0.86 / 0.995 = **0.86** | named |
| $c = (0, 0.3, 0.95)$ | 0.24 / 0.996 = **0.24** | Unknown, so DECLINE |

IDENTIFY waits up to 5 s for a named detection at the person's heading.

---

## 8. Deployment

```mermaid
flowchart LR
  subgraph ROBOT["On the robot"]
    subgraph JETSON["NVIDIA Jetson: aarch64, Ubuntu 20.04, ROS 2 Foxy"]
      NODES["All the nodes in section 3"]
    end
    HESAI["Hesai XT16 LiDAR<br/>on the back"]
    CAM["Intel RealSense<br/>in front"]
    GO2B["Go2 body<br/>sport mode, IMU, speaker"]
  end
  LAPTOP["Operator laptop<br/>RViz, browser"]
  NET["Internet<br/>gTTS only"]

  HESAI -->|"point clouds"| NODES
  CAM -->|"images"| NODES
  NODES <-->|"DDS: CycloneDDS 0.10.2"| GO2B
  NODES <-->|"DDS, web viewer"| LAPTOP
  LAPTOP -.->|"shares its connection"| NET
```

- The Go2 only talks to CycloneDDS 0.10.2, so the Jetson uses the same version, and the Go2's message definitions must match its firmware exactly.
- Perception runs on the Jetson's CPU with 2 threads, leaving the other cores to Nav2.
- In simulation (for evaluation), Gazebo Harmonic replaces the robot and sensors: a full-physics setup for the patrol mission (`guide_dog_mission_eval`), and a kinematic rig with an XT16-like LiDAR and exact ground truth for the tracker and host mission (`guide_dog_sim_eval`).

---

## 9. Interfaces

| Interface | Type | From → to | Rate |
|---|---|---|---|
| `/lidar_points` | `sensor_msgs/PointCloud2` | Hesai driver → `lidar_tracker`, scan slicer | 10 Hz |
| `/scan`, `/scan_loc` | `sensor_msgs/LaserScan` | scan slicer → costmaps, AMCL | 10 Hz |
| `/map`, `/amcl_pose`, TF | | map server, AMCL → `lidar_tracker`, `host_fsm` | |
| `/lidar_tracker/tracks` | `PointCloud2` with x y z rgb id vx vy state candidate moving, in `odom` | `lidar_tracker` → `host_fsm` | 10 Hz |
| `/detected_face` | `guide_dog_interfaces/DetectedFace`: header (frame time), name, confidence, centre offset x and y | perception → `host_fsm` | a few Hz |
| `/sportmodestate` | Go2 state (IMU yaw) | Go2 → `host_fsm` | |
| `/cmd_vel` | `geometry_msgs/Twist` | `host_fsm` (turns), Nav2 → `cmd_vel_bridge` | 50 Hz while turning |
| `navigate_to_pose` | Nav2 action | `host_fsm` → Nav2 | |
| `/speak` | `guide_dog_interfaces/srv/Speak`, returns once played | `host_fsm` → `tts_node` | |
| `/announce` | `std_msgs/String`, fire and forget | `host_fsm` → `tts_node` | |
| `/api/sport/request`, `/api/sport/response` | Go2 sport API | `cmd_vel_bridge` (Move), GREET (Hello) ↔ Go2 | |
| `/start_mission` | `std_srvs/Trigger` | operator → IDLE | |
| `/fsm_viewer` | YASMIN viewer | `host_fsm` → viewer | 4 Hz |

---

## 10. Design decisions

| Decision | Why | Alternative not taken |
|---|---|---|
| The LiDAR proposes, the camera confirms | The camera sees ±35°; the LiDAR sees all around but cannot tell a person from a coat stand | Patrolling and spinning 360° to search with the camera (version 1) |
| Use the known map to find foreground | The building is mapped, so whatever is not in the map is interesting. Keeps people who stand still; no training data needed | A learned LiDAR person detector; motion-only detection |
| Re-match the scan to the map every scan | AMCL is 0.1-0.3 m off; the foreground needs better than 0.2 m | Trusting AMCL |
| Engage by trajectory (miss distance), not by distance alone | Passers-by also get closer for a while | "Closer than X metres" |
| "Walked at least 1 m" before engaging | Furniture never walks, so false candidates almost never cost a camera check | Engaging every candidate |
| Compare camera and LiDAR as IMU headings | Detections arrive 0.2-0.45 s late while the robot turns | Comparing image offsets directly |
| Pulses for the last degrees of a turn | The Go2 ignores small turn rates | A plain proportional controller (it stalled a few degrees short) |
| Every visit ends at the station | Predictable; the robot is always findable | Staying where the visit ended |
| Decline people who are not enrolled | The robot is there for specific guests | Guiding everyone |
| Check that the guest follows | A guide that walks off alone is not guiding | Walking to the destination regardless |
| Shadow mode (`watch_only`) first | Log whom it would engage before it ever moves towards anyone | Going straight to full autonomy |

---

## 11. Words used

| Word | Meaning |
|---|---|
| Candidate | A LiDAR track with a person's shape. Not a person until the camera says so |
| Track | One object the tracker follows over time, with an ID and a velocity |
| Foreground | LiDAR points in the map's free space, away from walls |
| Station | Where the robot waits, facing where people come from |
| Bearing | A direction relative to the robot's front (positive = left) |
| Heading | A direction in the IMU's yaw frame; camera and LiDAR are compared as headings |
| Closing speed | The part of a track's velocity towards the robot |
| Miss distance | How close a track's straight path would pass the robot |
| Gate | The region around a track's prediction where a detection may pair with it |
| Still mode | A non-candidate track that stopped is treated as furniture: tighter gate |
| Served | A person greeted or declined; not engaged again while tracked |

## Sources

The project's own documents, which this summarises and which hold every number used here:

- [guide_dog_tracking/ALGORITHMS.md](guide_dog_tracking/ALGORITHMS.md), [OVERVIEW.md](guide_dog_tracking/OVERVIEW.md), [README.md](guide_dog_tracking/README.md)
- [guide_dog_host/ALGORITHMS.md](guide_dog_host/ALGORITHMS.md), [OVERVIEW.md](guide_dog_host/OVERVIEW.md), [STATION.md](guide_dog_host/STATION.md)
- [README.md](README.md) (hardware, data flow, perception)
- The state wiring in `guide_dog_host/src/host_fsm.cpp` and the follow check in `guide_dog_host/src/states/guide_state.cpp` and `wait_for_person_state.cpp` (newer than the docs above)
- Simulation results: `guide_dog_sim_eval/results/README.md` on branch `os/mac-os`
