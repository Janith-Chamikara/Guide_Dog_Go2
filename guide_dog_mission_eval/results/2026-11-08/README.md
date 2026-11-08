# Mission evaluation, 2026-11-08: YOLO on 2 CPU threads

The whole guide dog mission ran 9 times: 3 runs in each of `room_human_aligned` (the arena), `depot` and `hospital`. It used `guide_dog_bringup` with `headless:=true auto_start:=true`, gTTS, and `perception_node` limiting YOLO to 2 CPU threads (`threads:=2`). The machine was a laptop with Intel UHD 620 graphics, 8 cores and no CUDA GPU (PyTorch is the CPU build). The source was branch `test/sim/lidar-tracker` at `3524fbc`, with uncommitted changes. The thread limit was removed from the code after this evaluation.

**All 9 runs succeeded:** the FSM reached ARRIVE within 1 m of the destination without the robot falling.

| World | Succeeded | Start to ARRIVE | End error | AMCL max error | Largest tilt | Real-time factor | Perception CPU |
|---|---|---|---|---|---|---|---|
| room_human_aligned | 3/3 | 41.5–46.3 s | 0.22–0.33 m | 0.16–0.23 m | 12.9–16.9° | 0.46–0.59 | 163–168 % |
| depot | 3/3 | 43.1–45.2 s | 0.22–0.38 m | 0.15–0.17 m | 13.4–15.8° | 0.46–0.55 | 155–161 % |
| hospital | 3/3 | 37.6–40.9 s | 0.22–0.26 m | 0.13–0.14 m | 11.0–12.2° | 0.36–0.37 | 128–136 % |

The paths are in `paths.png` and in each run's `path.png` and `timeline.png`. The medians are in `summary.md` and every metric is in `runs.csv`; the definitions are in the package README.

## Compared with YOLO's default threads

The same three worlds ran on 2026-11-07 with ultralytics' default of CPU count − 1 = 7 threads and nothing else different.

| | 7 threads (2026-11-07, 9 runs) | 2 threads (this set, 9 runs) |
|---|---|---|
| Succeeded | 6/9 | 9/9 |
| Failures | FSM hung in PATROL (arena); robot fell while guiding (hospital); arrived 2.1 m off after a stand-up stumble (depot) | none |
| Perception CPU (100 % = one core) | 374–453 % | 128–168 % |
| Gazebo CPU | 105–110 % | 144–154 % |
| Whole machine CPU | 87–97 % | 67–83 % |
| Real-time factor, hospital | 0.25–0.27 | 0.36–0.37 |
| Largest tilt while standing up | 8.3–60.1° | 8.4–16.9° |
| Nav2 active, relative to the mission start | 0.1–1.8 s after | 0.2–1.9 s before |
| Patrol goals sent before Sophie was seen | 1–330 | 1 |
| Start to ARRIVE, successful runs | 40.1–60.7 s | 37.6–46.3 s |
| Guide path efficiency (straight / path), successful runs | 0.55–0.86 | 0.76–0.92 |

**What the thread limit changed:**
- **The simulation got its CPU back.** With YOLO on 2 threads the machine had headroom, Gazebo's share rose by about 40 points, and the heaviest world, the hospital, ran about 40 % faster.
- **Steadier stand-ups.** The largest tilt while standing up stayed under 17°, where before one stand-up reached 60°. That stumble had turned the robot 41° off its start heading. AMCL starts from the spawn heading and never corrected the error in the open depot hall, so the FSM announced the arrival 2.1 m from the destination.
- **No falls.** In this set the robot neither fell nor came close (largest tilt 16.9°). With 7 threads it fell twice in 21 runs, each time with the machine at 99.6–99.7 % CPU.
- **Nav2 was ready before the mission started.** The patrol sent a single goal each time. With 7 threads, Nav2 was still starting in all 9 runs, and in 7 of them the FSM retried its rejected patrol goals in a tight loop (46–330 goals).
  - The loop hung the FSM once: a goal sent mid-activation was never answered, so the robot stood still for 300 s.
  - Another time, a patrol goal accepted late drove the robot 1.7 m during the greeting.

## Still open

These issues weren't hit in this set but are still in the code:
- **Mission start races Nav2.** bringup starts the mission after a fixed delay (`mission_delay`, 35 s). The lighter CPU load moved Nav2's start ahead of the mission's here, but a slower start (a heavier world, a busy machine, the robot's computer) can bring the race back. Starting the mission once `navigate_to_pose` is active, and backing off after a rejected goal, would remove it.
- **AMCL can't recover a wrong start heading in open spaces.** AMCL starts at the spawn pose (`set_initial_pose`), so any turn during stand-up becomes a heading error.
- **GUIDE gives up silently.** An aborted goal sends the FSM to IDLE with no retry and no message to the person.
- **The thread limit was a workaround and is gone from the code.** It was there only for this evaluation, on a laptop without a GPU. After it, it was removed from `perception_node`, which runs YOLO at ultralytics' default threads again.
  - To reproduce these results on a machine like this one, limit YOLO's threads again: after its first prediction, call `torch.set_num_threads(2)`, since ultralytics overrides `OMP_NUM_THREADS`.
  - With CUDA PyTorch and a GPU, YOLO leaves the CPU alone and the limit isn't needed.

## The earlier evaluation (2026-11-07, 7 threads, all seven worlds)

21 runs, 3 in each of the seven worlds, of which 16 succeeded:

| World | Succeeded | Failed run |
|---|---|---|
| room_human_aligned | 2/3 | FSM hung in PATROL (the startup race) |
| room | 2/3 | fell while standing up, at 99.6 % CPU |
| depot | 2/3 | arrived 2.1 m off (AMCL heading after a stand-up stumble) |
| hospital | 2/3 | fell while guiding, at 99.7 % CPU |
| bookstore | 2/3 | GUIDE aborted: Sophie at the end of the aisle blocked the path |
| house | 3/3 | |
| office | 3/3 | |

Its recordings, figures and report are in `~/guide-dog-go2_ws/mission_eval/2026-11-07_all_worlds`, outside the repo. `export_mission_results` can export them again.

Raw recordings of this set: `~/guide-dog-go2_ws/mission_eval/2026-11-08_yolo2`.
