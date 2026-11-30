# Scene graph memory: plan

Status on 2026-11-27: a proposal, nothing is built. It builds on the code as it is now: host mode (`guide_dog_host`), the LiDAR tracker, AMCL on the `floor_15` map, and Nav2.

First step: try existing methods (ConceptGraphs, then HOV-SG and Hydra) offline on one recorded bag: [plan.scene_graph_bag.md](plan.scene_graph_bag.md).

## 1. The goal

Ask the robot "Where is the red ball?" and get an answer from what it has seen:

> "I saw a red ball on the floor by the sofa in the lounge, 20 minutes ago. Shall I take you there?"

If asked, it walks there and checks that the ball is still there.

It is the project's idea one level up: **the memory proposes, the camera confirms.** The memory says where something was; the robot goes and looks before it says it is there now.

## 2. Short answer: no VPS, build on SLAM, AMCL and Nav2

A scene graph needs every object in one fixed frame that is the same every day. It does not need a new way to localize. What it needs, and what the robot has:

| The scene graph needs | What the robot has now | Enough? |
|---|---|---|
| A fixed frame, the same in every session | `map`: the `floor_15` map, built once with slam_toolbox; AMCL localizes in it at every start | Yes |
| The robot's pose when each image was taken | AMCL's `map → odom` plus odometry. Standing, AMCL was 0.11 m and 1.2-2.5° off the scan's best fit; walking at 0.6 m/s it lagged 0.3-0.4 m ([tracker README](guide_dog_tracking/README.md)) | Yes, for objects seen while standing or turning slowly (see [How accurate](#how-accurate)) |
| Where the camera sits on the robot | Nothing: there is no `base_link → camera` transform in TF. The missions turn by image bearing and IMU yaw, so they never needed one | **No: add it (phase 0)** |
| How far away each pixel is | The RealSense depth stream is on, but not aligned to the colour image (`align_depth.enable` is false by default) | **No: turn it on (phase 0)** |
| How high an object is | The map is 2D, but `odom` z is height above the floor, so depth and TF give object heights | Yes |

So the plan adds a layer on top of the existing stack. SLAM, AMCL and Nav2 stay as they are.

**What a VPS is for.** A visual positioning system localizes a camera image against a prebuilt visual map. It helps where there is no LiDAR, outdoors where GPS is poor, or across large sites. Indoors on one mapped floor, the LiDAR on a known map is the more robust choice: lighting, blank walls and people in front of the camera do not bother it, and the tracker's map match already keeps the pose to a few centimetres. A visual layer is worth adding only for:

- **Several floors or buildings**: a map per floor, and a way to know which floor the robot is on (visual place recognition, or simply the operator).
- **A lost robot**: recognizing a place from an image to recover when AMCL is lost.
- **A full 3D map**: shelves and objects at height, for example with RTAB-Map (RGB-D and LiDAR SLAM, with its own long-term memory). It would run instead of, or next to, slam_toolbox and AMCL: a large change, for later.

## 3. What the graph holds

```mermaid
flowchart TB
  F["Floor<br/>floor_15 (map, AMCL)"] --> R1["Room or area<br/>lounge (polygon on the map)"]
  F --> R2["Room or area<br/>meeting room 3"]
  R1 --> V1["Viewpoint<br/>where the robot can stand and look"]
  R1 --> O1["Object<br/>red ball #12"]
  R1 --> O2["Object<br/>sofa #4"]
  O1 -.->|"near (0.6 m)"| O2
  O1 --> S1["Sighting<br/>11:42, 2.1 m away, score 0.82"]
  O1 --> S2["Sighting<br/>11:58, not there"]
```

| Layer | What | Where it comes from |
|---|---|---|
| Floor | The map and its frame | slam_toolbox once; AMCL in every session |
| Rooms and areas | Named polygons: "lounge", "kitchen", "meeting room 3" | Drawn once on `floor_15`, kept in a YAML file. Automatic room segmentation can come later |
| Viewpoints | Free spots where the robot can stand to look at an object or a room | Picked from the map's free space, checked with Nav2's planner |
| Objects | One node per physical object: label, colour, position, room | The camera pipeline ([section 4](#4-how-objects-get-into-the-graph)) |
| Sightings | Every time the camera looked: seen or not, when, from where | The camera pipeline |
| Relations | in (a room), near (another object), on (furniture, later) | From positions: in = inside the polygon, near = within 1 m |

An object node:

| Field | Example | Note |
|---|---|---|
| `id`, `label` | 12, `sports ball` | |
| `attributes` | `colour: red` | From the pixels inside the box or mask |
| `embedding` | 512 numbers | Phase 2: an image embedding, so "red ball" matches without a fixed label |
| `x`, `y`, `z`, `std` | 4.2, -1.3, 0.1 m in `map`; 0.15 m | Mean of its sightings |
| `room` | lounge | |
| `first_seen`, `last_seen`, `seen`, `missed` | | For "last seen 20 minutes ago", and to notice when it is gone |
| `thumbnail` | path to a crop | Kept on the robot only |

**People are not objects.** The memory stores no person detections, no faces and no crops with people in them: people move, and storing them would be a record of who was where. Face recognition keeps its own enrolled database, as now.

## 4. How objects get into the graph

```mermaid
flowchart LR
  RS["RealSense<br/>colour + aligned depth"] --> DET["Detector<br/>box or mask, label, score"]
  DET --> P3["3D point<br/>median depth in the box"]
  TF["TF at the image's<br/>capture time"] --> P3
  P3 --> ASSOC["Match to a known object<br/>same label, within 0.5 m"]
  ASSOC --> DB[("Memory<br/>SQLite on the robot")]
  DB --> VIZ["RViz on the laptop<br/>PointCloud2 + laptop-side markers"]
```

### Steps

1. **Detect** in the colour image (which detector: [below](#which-detector)). One or two frames a second is enough; objects rarely move.
2. **3D point**: the median depth inside the box or mask, turned into a point in the camera frame.
3. **Into `map`**, with TF at the image's capture time (its header stamp), not at the time the detection arrives. Detections arrive 0.2-0.45 s late ([Perception](README.md#perception)); turning at 0.7 rad/s, 0.3 s is 12°, which puts an object 3 m away 0.6 m off. Like the tracker, go through `odom` with the full 3D transform (it has the robot's pitch and roll), then apply only the planar part of `map → odom`, because AMCL's `map → odom` also undoes the robot's tilt ([approach.md](approach.md)).
4. **Match**: same label (or a similar embedding) within 0.5 m of a known object updates that object's position (running mean) and `last_seen`. Anything else is a new object.
5. **Count misses**: when a known object's spot is in the image, within depth range and not hidden behind something nearer, and the detector does not find it, that is a miss. After a few misses the object is "gone": kept with its last sighting, so the robot can still say where it was.

### How accurate

An object's position is off by roughly the sum of:

| Source | Size | How to keep it small |
|---|---|---|
| Robot pose | 0.1 m standing; 0.3-0.4 m lag while walking at 0.6 m/s | Map while standing or turning slowly (a survey spin). Or publish the tracker's map-matched pose, which stays within a few cm while AMCL lags, and use it instead of AMCL's |
| Camera mount | 1° off is 5 cm at 3 m | Measure it, then check it against a box at a known spot |
| Timing | 0.6 m at 3 m if the wrong time is used ([step 3](#steps)) | Use the image's capture stamp |
| Depth | Grows with distance | Use sightings within about 3-4 m; measure on this camera |

Room-level answers ("in the lounge, by the sofa") need about 0.3 m, which the existing localization can deliver.

### Which detector

| Option | Finds | Runs on | Licence |
|---|---|---|---|
| A COCO detector, such as the YOLOv8n the robot already has, plus colour from the pixels | The 80 COCO classes, including `sports ball`, `cup`, `chair`, `laptop`, `backpack` | The Jetson, already set up for it | YOLOv8 weights are AGPL-3.0 ([License](README.md#license)); a permissively licensed detector avoids that |
| Open-vocabulary: a detector that takes text (OWL-ViT or OWLv2, Grounding DINO), plus an image embedding per object (CLIP) | Anything you can name: "red ball", "blue mug", "fire extinguisher" | Heavier: the laptop or a server GPU, or the Jetson at a low rate if it fits next to face recognition | Apache-2.0 (OWL-ViT, Grounding DINO) and MIT (CLIP); check each before use |

Start with the first (phase 1) to get the plumbing right; move to the second (phase 2) for free-form questions.

### When the robot looks

The camera sees only about ±35°, so the robot learns little while it stands at its station. Two ways:

- **A survey mission**: walk a list of viewpoints and spin 360° at each, like the patrol mission's PATROL and SCAN. Run it while the robot is idle (only one mission runs at a time).
- **On the way**: keep the mapper running during host mode's GUIDE and RETURN. Free sightings, but less accurate while walking ([How accurate](#how-accurate)).

## 5. Asking a question

**Input.** The robot has no speech recognition yet. Start with text: a ROS service, `/memory/ask`, called from a laptop command line or a web page. Add speech-to-text later (for example Whisper, MIT licence, on the Jetson or the laptop). Answers go out through `/speak`, as now.

**Two levels:**

1. **No language model.** Recognize "where is the <colour> <thing>" with simple rules, look it up, answer from a template. Works offline, and is enough to test phases 1 and 2.
2. **With a language model,** for free questions ("did you see my keys?", "what is in the meeting room?"). One Claude API request with the question and a few tools that run next to the memory:

   | Tool | Returns |
   |---|---|
   | `find_objects(text, room?)` | Matching objects: label, colour, room, what they are near, when last seen, how sure |
   | `list_rooms()` | Room names and what is in them |
   | `go_to_object(id)` | Starts "take me there" (below) |

   The model answers only from what the tools return; an empty result means "I have not seen one", never a guess. Use `claude-opus-5-5` at low effort for these short answers, and measure the time to answer on the robot's network. Only the question and the tools' text results (labels, rooms, times) leave the robot: no images and nothing about people. Have whoever approves data handling check this before the robot uses it with visitors.

**"Take me there".** A new mission, or new states in host mode: Nav2 to a viewpoint about 1 m from the object, facing it; the camera looks for it; then "Here it is", or "It is not here any more" (and the memory counts a miss). The memory proposes, the camera confirms.

## 6. Where it fits

```mermaid
flowchart LR
  subgraph JET["Jetson: ROS 2 Foxy"]
    RS["RealSense"] --> MAPR["object_mapper (new)"]
    TFN["TF: map, odom, base_link,<br/>camera (new)"] --> MAPR
    MAPR --> MEM["memory_server (new)<br/>SQLite"]
    MEM --> ASK["ask (new)<br/>rules or language model"]
    ASK -->|"/speak"| TTS["tts_node"]
    ASK -->|"go_to_object"| FSM["host_fsm or a new mission"]
    FSM -->|"navigate_to_pose"| NAV["Nav2 + AMCL"]
  end
  MEM -->|"PointCloud2"| LAP["Laptop: RViz<br/>+ laptop-side markers"]
```

A new package, `guide_dog_memory` (Python), with `object_mapper`, `memory_server` and the `ask` front end. For RViz it publishes `PointCloud2`, as the tracker does, not `MarkerArray`: Jazzy RViz cannot read Foxy markers ([laptop/README.md](laptop/README.md#do-not)). A laptop-side node like `laptop/kf_viz.py` can add labels.

## 7. Build order

| Phase | What | Done when |
|---|---|---|
| 0. Groundwork | Measure and publish `base_link → camera_link`; turn on `align_depth.enable`; check the Jetson's load; draw the rooms on `floor_15` | A box at a tape-measured spot shows up in RViz within 0.1 m, seen from three directions |
| 1. Fixed classes | `object_mapper` with a COCO detector and colour, the SQLite memory, a survey mission, the RViz view, the rule-based `/memory/ask` | 10 objects placed around the floor are each found after one survey, within 0.3 m and in the right room; a moved object is marked gone after the next survey |
| 2. Open vocabulary | Text-promptable detector and embeddings; duplicates merged by embedding | "Red ball" and "blue ball" told apart; objects outside the COCO classes found |
| 3. Questions | The language-model front end with the tools above; speech-to-text; "take me there" | 20 test questions answered correctly or with "I have not seen one"; the robot leads someone to an object and confirms it is there |
| 4. Only if needed | A 3D map (RTAB-Map), several floors, visual relocalization | |

## 8. Risks and open questions

- **ROS 2 Foxy is end-of-life** (since 2023). New perception packages target Humble or Jazzy; heavy models may be easier on the laptop (Jazzy) or in a container on the Jetson.
- **GPU budget.** Face recognition already uses the Jetson's GPU. Measure before adding a second model; run the mapper only while surveying, or move it off the robot.
- **Privacy.** A camera memory of an office becomes personal data as soon as it holds people, screens or documents. Store no people, keep images on the robot, decide how long sightings are kept and who may ask. Have it reviewed before the robot uses it with visitors.
- **Licences.** Check every model and package before it ships ([License](README.md#license)).
- **The world changes.** Objects move; furniture moves too, which also hurts AMCL. The memory always says when it last saw something, and the robot checks before it claims anything.
- **Small or far objects.** A ball 5 m away is a few pixels, and depth gets worse with distance. Answers are only as good as the last survey.

## 9. Related work

- Armeni et al., *3D Scene Graph*, ICCV 2019: the floor, room and object layers.
- Rosinol et al., *3D Dynamic Scene Graphs*, RSS 2020, and Hughes et al., *Hydra*, RSS 2022: scene graphs built in real time on a robot.
- Huang et al., *VLMaps*, ICRA 2023, and Chen et al., *NLMap*, ICRA 2023: maps that can be queried in natural language.
- Gu et al., *ConceptGraphs*, ICRA 2024, and Werby et al., *HOV-SG*, RSS 2024: open-vocabulary 3D scene graphs for navigation.
- Rana et al., *SayPlan*, CoRL 2023: a language model planning over a 3D scene graph.
- Labbé and Michaud, *RTAB-Map*, Journal of Field Robotics, 2019.
