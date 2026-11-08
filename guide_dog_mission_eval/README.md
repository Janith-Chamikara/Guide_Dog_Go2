# guide_dog_mission_eval

Runs the whole guide dog mission in every simulated world and reports whether it works there, how long each step takes, and how the robot moved. It runs the stack exactly as `guide_dog_bringup` starts it:
- Gazebo, CHAMP and Nav2 (`unitree_go2_slam`);
- the YOLO perception and the gTTS voice;
- `guide_dog_mission`'s FSM, started automatically.

Nothing in the mission is changed or mocked.

For each run it records the robot's ground-truth path, AMCL's estimate, the FSM's states, the detections and the logs. It then draws the robot's path on the world's map, coloured by FSM state.

## Run

From the workspace root, after `colcon build` and `source install/setup.bash`:

```bash
ros2 run guide_dog_mission_eval run_missions --out ~/guide-dog-go2_ws/mission_eval/<date>_<name> --runs 3
ros2 run guide_dog_mission_eval run_missions --out <eval_dir> --worlds house hospital --runs 1   # some worlds
ros2 run guide_dog_mission_eval mission_report <eval_dir> [--reevaluate]   # report again (after changing metrics)
ros2 run guide_dog_mission_eval export_mission_results <eval_dir> <date>_<name>   # small files into results/
```

- **Order and resuming:** runs go round the worlds (run 1 in every world, then run 2, ...). A run folder that already has `metrics.yaml` is skipped, so an interrupted evaluation continues where it stopped.
- **Time:** a run takes 3–5 minutes on a laptop with Intel UHD 620 graphics (real-time factor about 0.35). Three runs in each of the seven worlds take about 1.5–2 hours.
- **Isolation:** each run gets its own Gazebo partition and ROS domain, and every process it started is killed afterwards. `gz sim -s` ignores SIGINT and SIGTERM, so it has to be killed outright.
- **What you will notice:** the voice plays on the computer's speakers, and `perception_node`'s OpenCV window opens on the desktop. It needs a display: the venv's OpenCV has only Qt's `xcb` platform plugin, and with `QT_QPA_PLATFORM=offscreen` the node crashed.
- **Data:** keep `<eval_dir>` outside the repo, as each run's recordings are a few MB. Only `export_mission_results` output goes in `results/`.

## When a run ends

| End | When |
|---|---|
| `arrived` | The FSM reached ARRIVE. The runner waits 12 s more for the arrival speech, then stops. |
| `mission_ended` | The FSM went back to IDLE without arriving (GUIDE's goal aborted, for example). |
| `fell` | The robot's roll or pitch stayed above 60° for 2 s of sim time. |
| `mission_timeout` | 300 s of sim time after the mission started (PATROL) without arriving. |
| `wall_timeout` | 1200 s of wall time after the launch. |
| `launch_exited` | The bringup stopped by itself. |

The limits are in `config/mission.yaml`. That file also has copies of the mission's hardcoded points (the GUIDE destination and the patrol waypoints) and the person's position in each world. Update them if the mission's code changes.

## The worlds

The worlds are `guide_dog_sim_worlds`'s seven:
- **`room_human_aligned`** (the arena the mission was written for): Sophie stands 3.5 m ahead of the robot.
- **`room`:** the arena with a Fuel actor walking its own script, so there is no fixed person point.
- **The five test worlds:** each building is placed so that the mission's hardcoded points fit, with Sophie 3.5 m ahead of the robot.

## Outputs

Each run folder `<eval_dir>/<world>/run_<k>/` holds:

| File | What |
|---|---|
| `odom.csv` | Ground-truth pose (Gazebo's `/odom`; its frame is the map's, as the robot spawns at the map origin), 20 Hz |
| `amcl.csv` | AMCL's estimate (`/amcl_pose`) |
| `states.csv` | The FSM's current state, from the YASMIN viewer topic `/fsm_viewer`. The metrics use the mission node's log messages instead (in `log.csv`): each state logs one on entry, and the viewer topic, published a few times a second, misses states that last only a moment. |
| `faces.csv` | `/detected_face` messages |
| `log.csv` | `/rosout` of the mission, TTS, perception and Nav2 nodes, and errors of any node |
| `clock.csv`, `cpu.csv` | Sim time against wall time; CPU use of the machine, the perception node and Gazebo |
| `launch.log`, `meta.yaml` | The launch's output; the world, run, end reason and timings |
| `metrics.yaml` | The run's metrics (below) |
| `path.png` | The robot's path on the map, coloured by FSM state, with AMCL's estimate, Sophie, the start and the destination |
| `timeline.png` | The FSM states over time, the distance to Sophie, the speed and AMCL's error |

`<eval_dir>/report/` holds:
- `runs.csv`: every run's metrics.
- `summary.md`: per world, the runs that arrived, the other outcomes, and the medians over successful runs.
- `paths.png`: every run's path, per world.
- `phase_times.png`: median time in each state, per world.

## Metrics

Times are in sim seconds from the mission's start, when the FSM enters PATROL; bringup's `auto_start` calls `/start_mission`. The metrics cover the first mission, up to the FSM's return to IDLE. A run **succeeds** when the FSM reaches ARRIVE within 1.0 m of the destination (ground truth) and the robot has not fallen over.

| Metric | Meaning |
|---|---|
| `outcome` | `arrived`; `arrived <d> m off` (the FSM reached ARRIVE more than `arrive_radius_m`, 1.0 m, from the destination); `aborted in <state>` (the FSM went back to IDLE); `fell`; `timed out in <state>`; `not started` |
| `detect_s` | Mission start to ALIGN (the first detection cancels the patrol) |
| `patrol_s`, `scan_s`, `align_s`, `greet_s`, `guide_s`, `arrive_s` | Time in each state. `greet_s` includes the speech, because `/speak` returns once played. |
| `total_s` | Mission start to ARRIVE |
| `detection_distance_m`, `first_detection_conf` | Robot to Sophie at the first detection, and YOLO's confidence |
| `align_heading_error_deg` | At the end of ALIGN: the angle between the robot's heading and its bearing to Sophie |
| `greet_distance_m` | Robot to Sophie when it greets her |
| `guide_path_m`, `guide_straight_m`, `guide_efficiency` | Path length while guiding, straight-line distance to the destination, and their ratio |
| `guide_mean_speed` | Guide path length over guide time (m/s) |
| `guide_min_person_distance_m` | How close the robot passed Sophie while guiding |
| `final_error_m`, `final_yaw_error_deg` | Distance and heading (goal yaw 0) from the destination when the FSM entered ARRIVE |
| `path_m`, `min_clearance_m` | Whole path length from the mission start; closest the robot's centre came to a mapped obstacle |
| `amcl_error_mean_m`, `amcl_error_max_m`, `amcl_yaw_error_max_deg` | AMCL's estimate against the ground truth during the mission |
| `max_tilt_deg` | Largest roll or pitch over the run, stand-up included |
| `rtf` | Real-time factor during the mission |
| `cpu_total_pct`, `cpu_perception_pct`, `cpu_gazebo_pct` | Mean CPU use: the whole machine (%), and the perception node and Gazebo (100 % = one core) |
| `nav2_active_after_start_s` | When Nav2's navigation nodes became active, relative to the mission start. A positive value means the mission started before Nav2 could take goals. |
| `patrol_goals_sent` | Patrol goals the FSM sent. Hundreds mean it looped on goals that Nav2 rejected. |
| `nav2_recoveries`, `nav2_failed_goals`, `errors_logged` | Nav2 recovery behaviours and failed goals, and errors logged before the run was stopped |

## Results

`results/2026-11-08/` holds 3 runs in each of the arena, the depot and the hospital, with YOLO limited to 2 CPU threads. All 9 succeeded. The limit was a workaround for a laptop without a GPU. It was removed from `perception_node` after the evaluation, so `run_missions` now runs YOLO at ultralytics' default threads.

Its README compares them with the same worlds at YOLO's default 7 threads, where 6 of 9 succeeded:
- perception's CPU fell from 4–5 cores to under 2;
- stand-ups stayed under 17° of tilt;
- Nav2 was ready before the mission started.

The README also sums up the earlier all-worlds evaluation (2026-11-07, 16 of 21) and the issues still open in the mission code. That evaluation's files are outside the repo, in `~/guide-dog-go2_ws/mission_eval/2026-11-07_all_worlds`.

## Limits

- **Hardcoded points:** the mission's points are hardcoded in `guide_dog_mission`, so the worlds are placed around them (see `guide_dog_sim_worlds`). A world where they don't fit can't be evaluated without changing the mission.
- **The `room` world:** its person walks, so the person metrics are left out there.
- **Simulation, not the robot:** the people are actors without collisions, the odometry is ground truth fed to the EKF, and the timings are sim time at a real-time factor of about 0.35.
- **Speech time:** `greet_s` includes gTTS's request to Google, so it depends on the network.
