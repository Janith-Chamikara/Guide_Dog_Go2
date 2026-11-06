# Simulation results: LiDAR person tracker

This folder holds the results of evaluating the LiDAR person tracker (`guide_dog_tracking`) in simulated indoor environments, with the approach behind them. Each result set has its own folder with tables, plots, per-run metrics and the exact tracker commit it used. The tracker will keep changing, so a new run gets a new folder (see [Adding a result set](#adding-a-result-set)).

| Set | Folder | Worlds | Tracker (`guide_dog_tracking`) | Machine |
|---|---|---|---|---|
| Set 1 | [`2026-11-03_set1_generated/`](2026-11-03_set1_generated/) | 38 generated: 9 room families × 3, the real `floor_15` office × 6, the Fuel Depot × 5 | `fix/occlusions` @ `07a2278` | laptop, i7-10510U, Intel UHD 620 |
| Set 2 | [`2026-11-03_set2_open/`](2026-11-03_set2_open/) | 40, each a different environment: 16 open third-party buildings + 24 new layouts furnished with free Gazebo Fuel models | `fix/occlusions` @ `07a2278` | same laptop |
| Host mode | [`2026-11-03_host_mode/`](2026-11-03_host_mode/) | 65 different environments: set 2 again + set 3 (25 more: 2 open buildings, `floor_15` and the Depot with Fuel furniture, 21 new Fuel-furnished layouts) | `full` (`07a2278`) against `host_mode` (`feat/host_mode` @ `670295e`) | same laptop |
| Host mission | [`2026-11-04_host_floor15/`](2026-11-04_host_floor15/) | 105 closed-loop trials of the whole mission on `floor_15`: 10 stations, 7 scenarios × 15 | `host_mode` (`670295e`) with `guide_dog_host` @ `670295e` | same laptop |

Sets 1 and 2 together: 78 runs in 69 different environments (set 1 repeats `floor_15` and the Depot with different furniture, people and robot paths). The `guide_dog_tracking` package last changed in `d6c9407`, so `07a2278` and `d6c9407` give the same tracker.

## Approach

**Why simulation.** The recorded bags show the tracker on one floor with a handful of people, and have no ground truth. Simulation gives exact positions and identities for every person in every LiDAR scan, in many layouts and conditions, and lets several tracker variants process the very same scans.

**Worlds.** `gen_worlds` builds each world from a seed:

- *Layout*, set 1: one of 9 room families (open office, corridor with rooms, lobby, cafeteria, warehouse, classroom, lab, library, retail store) with randomized size and furniture, the real `floor_15` map extruded to 3D, or the free Gazebo Fuel Depot building.
- *Layout*, set 2: every open indoor building we found that loads in Gazebo Harmonic, each used once (offices, a hospital, a clinic, a hotel, an airport terminal, a museum, a café, a bookstore, homes, a warehouse; see [Data and licences](#data-and-licences)), with extra clutter. Then 24 new layouts from the 9 families, with about 84 % of their furniture replaced by free Fuel models (81 models: chairs, desks, tables, sofas, shelves, counters, cabinets, bins, carts, pallets, signs) that fit the footprint.
- *People* (2-18 per world): walkers (goal to goal, 0.5-1.8 m/s), stop-and-go walkers, people standing (with small weight shifts), groups of 2-3 walking side by side, people crossing close in front of the robot, seated people, and in guide mode a person following the robot. Routes are planned on a 0.1 m grid that keeps people 0.3 m from obstacles. Walking people swing their legs with a gait phase driven by distance: the LiDAR sits 0.42 m above the floor and mostly sees legs.
- *Robot*: static, turning in place, patrolling at the Go2's 0.25-0.3 m/s, or guiding a person; with trot sway and a nose-down stance of −1° to 5°.
- *Distractors*: chairs, bins, stools, carts, plants, coat racks, signs, water coolers, mannequins (retail), most of them not in the map.
- *Factors*, balanced over each set: robot motion, crowd density (0.02-0.07 people/m²), localization error (AMCL-like, std 0 to 0.3 m and 4°), and furniture moved since mapping (0-30 %).

**Simulation.** Gazebo Harmonic runs headless with a `gpu_lidar` modelled on the Hesai XT16 (16 rings over ±15°, 1800 points per ring, 10 Hz, 2 cm noise) at the Go2's mounting. A world plugin moves the robot and every person along their planned paths each step, so the ground truth is the path file itself; there is no physics. A scenario node plays the rest of the robot stack: the static map on `/map`, `odom → base_link` (true pose), `map → odom` and `/amcl_pose` with the injected localization error.

**Map.** As on the robot, the map is a 2D occupancy grid of the 0.5-1.0 m slice: furniture that only exists below or above it (low tables, chair seats) is not in the map, and moved furniture stays where it was mapped. Set 1's generated layouts get their map from the layout geometry. Every other map is built with the simulated LiDAR (`build_map`), with no people or clutter. The Depot and set 2's layouts are scanned from viewpoints over their free space. The buildings, which come without a usable map, are explored from a seed point (frontier exploration, then a coverage pass).

**Tracker variants**, run side by side on the same scans (one `lidar_tracker` node each; parameters in each run's `params/`):

| Variant | Change from the method |
|---|---|
| `full` | the method (`fix/occlusions`) |
| `no_split` | no cutting of merged clusters, no still footprints (step 3b) |
| `no_still` | no still mode for static objects' tracks |
| `no_map_match` | AMCL's (perturbed) pose used as is; foreground always on |
| `host_mode` | the tracker on `feat/host_mode` (`670295e`), built from its own checkout (`install:` in `config/trackers.yaml`). It branched before `d6c9407`, the occlusion fix on `fix/occlusions`, and renames the person flag to `candidate` |

**Metrics** (all in `metrics.py`, defaults there):

- A person must be tracked in a scan when at least 5 LiDAR points fall on them and they are within 6 m of the LiDAR (the range the mission acts on). Hidden or far people are "don't care": tracks on them are neither hits nor false positives.
- Hypotheses are the published person tracks. CLEAR-MOT (MOTA, MOTP, ID switches) matches at 0.5 m. IDF1 is over whole identities.
- Also: mostly tracked / mostly lost (≥ 80 % / ≤ 20 % of their visible scans), false person tracks per scan, velocity error, and identity kept through short occlusions. The moving flag is scored on people and on objects.
- **Subsets**: walking / standing people, and people whose upper body the LiDAR sees ("upper visible") versus people partly hidden behind something nearer (tables, counters, other people). Only recall-type numbers are given per subset; MOTA, precision and IDF1 are for all people.
- **Host mission WATCH, replayed** (`watch.py`). `guide_dog_host` waits at a station and engages a candidate track within 6 m that has walked at least 1 m since it was first seen and walked up and stopped (within 2.5 m, slower than 0.3 m/s for 1 s), is coming towards the robot (within 4 m, closing faster than 0.3 m/s for 0.5 s on a path that passes within 1 m), or stopped further away (within 5 m for 2 s). The camera then confirms or rejects it. These rules (`watch_state.cpp`, `track_watcher.cpp`, `ignore_list.cpp` at `670295e`) are replayed on each tracker's recorded tracks. Each track ID that qualifies is one *camera check*. It counts as a person when one is within 0.5 m, as *false* when nobody is within 1 m. *Visitors* are the people the same rules engage with perfect tracking (the ground truth). *Visitors engaged* is the share of them the tracker gets engaged. *Engaged again* counts a person engaged again under a new track ID.
- **Paired comparison.** `aggregate --compare A,B` gives B − A for each measure with a 95 % interval from a bootstrap over worlds. Both variants process the same scans in each run, so a world's difference has no scene-to-scene variance. Run to run, Gazebo's timing changes the scans a little: `full` re-run on set 2 moved single worlds by a median of 0.5 MOTA points (pooled: 23.50 % against 23.53 %).
- **Pooling.** Counts are summed over all runs before dividing (as in MOTChallenge), so busy and long runs weigh more. Single worlds vary a lot (MOTA from −652 % to 97 % for `full`), so compare pooled numbers.

**Validity checks made on the way** (each one changed the results; all are fixed in the package):

- **Cloud delivery.** A simulated cloud is ~0.9 MB. With Fast DDS defaults, the tracker's best-effort subscription lost 15-70 % of the clouds. Runs now use a Fast DDS profile with a 16 MB shared-memory segment, and the trackers process 100 of 100 clouds per 10 s.
- **Localization error model.** It was first applied about the map origin, which moved the robot by up to 0.4 m. It now acts at the robot, as AMCL's error does.
- **Depot frame.** The Nav2 depot map is offset 8.0 m from the Fuel model. The model is now placed in the map's frame, and its map is built with the simulated LiDAR: 94 % of the slice points fall on its walls.
- **Low recall on walkers in the lab.** This was real occlusion, not a bug: open benches hide the upper body from the upper rings. That led to the "upper visible" / "partly hidden" split.
- **People who never walked.** In the first runs, about 17 % of the people meant to walk never moved. Their routes were planned on a coarse 0.2 m grid with too much clearance, and in tight layouts no route was found. Routes are now planned on a 0.1 m grid. Every walking person must cover at least 5 m, otherwise they are placed again, and some starts are delayed. Both sets were regenerated and re-run; all numbers here are from the re-run.
- **Exploring buildings.** Exploration that needed 0.45 m of clearance stopped at Willow Garage's doorways. It now needs 0.3 m, and all buildings were explored again.

## Set 1: 38 generated worlds

120 s per world, 4 variants, ~117,000 person-scans to track. Run on the laptop, 2 worlds at a time (real-time factor ~0.99; the `floor_15` worlds 0.6-0.67).

**Overall** (pooled over 38 worlds):

| Variant | MOTA % | IDF1 % | Recall % | Precision % | MOTP (m) | ID sw./min | False people / scan | MT | ML | False moving / min |
|---|---|---|---|---|---|---|---|---|---|---|
| full | 35.9 | 52.4 | 83.6 | 63.9 | 0.09 | 6.87 | 1.25 | 208 | 11 | 19.7 |
| no_split | 36.1 | 49.0 | 81.0 | 64.6 | 0.10 | 7.77 | 1.17 | 199 | 17 | 26.5 |
| no_still | 34.1 | 52.2 | 83.7 | 63.0 | 0.09 | 6.63 | 1.30 | 209 | 12 | 41.8 |
| no_map_match | −22.6 | 40.0 | 82.9 | 44.1 | 0.10 | 7.86 | 2.77 | 205 | 11 | 107.2 |

**By environment family** (MOTA % per variant; other columns for `full`):

| Family | Worlds | full | no_split | no_still | no_map_match | IDF1 % | Recall % | Precision % | False people / scan |
|---|---|---|---|---|---|---|---|---|---|
| cafeteria | 3 | −59.2 | −54.2 | −59.6 | −82.7 | 27.6 | 74.6 | 35.9 | 4.13 |
| classroom | 3 | −27.9 | −11.0 | −46.4 | −75.3 | 37.3 | 84.0 | 43.0 | 2.42 |
| corridor | 3 | −32.5 | −31.9 | −34.8 | −161.9 | 46.4 | 78.8 | 41.5 | 1.68 |
| depot | 5 | 87.0 | 82.7 | 87.1 | 80.6 | 66.8 | 89.7 | 97.5 | 0.09 |
| floor15 (real office) | 6 | 64.2 | 61.6 | 64.0 | −109.8 | 65.7 | 91.0 | 77.4 | 0.89 |
| lab | 3 | 20.8 | 26.1 | 15.9 | 12.4 | 37.1 | 73.1 | 58.5 | 0.84 |
| library | 3 | 58.8 | 57.3 | 57.7 | 41.4 | 62.1 | 88.9 | 75.4 | 0.38 |
| lobby | 3 | 46.8 | 46.7 | 47.3 | 40.7 | 56.4 | 81.2 | 70.5 | 1.29 |
| open_office | 3 | −10.1 | −14.7 | −9.2 | −110.0 | 36.1 | 65.3 | 46.6 | 1.34 |
| retail | 3 | 6.5 | 6.0 | −5.7 | −52.7 | 49.9 | 90.0 | 52.0 | 1.23 |
| warehouse | 3 | 63.6 | 63.7 | 66.3 | 47.5 | 62.2 | 80.3 | 83.3 | 0.56 |

![MOTA and IDF1 by family, set 1](2026-11-03_set1_generated/summary/mota_idf1_by_family.png)

**Recall of the full method** by distance: 97.0 % within 2 m, 86.5 % at 2-4 m, 77.0 % at 4-6 m. By role: following person 99.0 %, stop-and-go 89.3 %, walking 87.7 %, crossing 82.2 %, standing 81.0 %, seated 61.6 %, in a group 54.6 %. By visibility: upper body visible 87.5 %, partly hidden 29.2 %. Velocity error of walking people: 0.26 m/s RMS.

![Recall by range, set 1](2026-11-03_set1_generated/summary/recall_by_range.png)

## Set 2: 40 open environments

Same protocol as set 1: 120 s per world, 4 variants, ~102,000 person-scans, real-time factor ~1.0. Each of the 40 environments appears once.

**Overall** (pooled over 40 worlds):

| Variant | MOTA % | IDF1 % | Recall % | Precision % | MOTP (m) | ID sw./min | False people / scan | MT | ML | False moving / min |
|---|---|---|---|---|---|---|---|---|---|---|
| full | 23.5 | 48.2 | 85.5 | 58.1 | 0.09 | 5.01 | 1.35 | 207 | 9 | 27.7 |
| no_split | 23.0 | 47.1 | 83.5 | 58.2 | 0.09 | 5.71 | 1.32 | 203 | 14 | 30.6 |
| no_still | 23.1 | 49.2 | 85.5 | 57.9 | 0.09 | 4.77 | 1.36 | 209 | 10 | 42.5 |
| no_map_match | −47.3 | 36.1 | 83.6 | 39.1 | 0.10 | 6.10 | 2.86 | 199 | 9 | 155.1 |

**Open buildings versus new layouts** (pooled):

| Part | Worlds | Person-scans | full MOTA % | full IDF1 % | full Recall % | full Precision % | False people / scan | no_map_match MOTA % |
|---|---|---|---|---|---|---|---|---|
| open buildings | 16 | 47,162 | 44.1 | 54.9 | 86.5 | 67.3 | 1.06 | −27.3 |
| new layouts, Fuel furniture | 24 | 55,281 | 6.0 | 43.3 | 84.7 | 52.0 | 1.54 | −64.3 |

**Each building** (one run each; `full` unless noted):

| Building | People | Robot | Loc. error | MOTA % | no_map_match MOTA % | IDF1 % | Recall % | Precision % |
|---|---|---|---|---|---|---|---|---|
| AWS bookstore | 5 | static | medium | −16.1 | −65.7 | 19.0 | 19.6 | 35.5 |
| AWS hospital | 18 | patrol | medium | 89.6 | 60.1 | 89.3 | 95.3 | 94.4 |
| AWS small house | 3 | guide | medium | 0.1 | −77.0 | 35.0 | 94.0 | 50.1 |
| AWS small warehouse | 12 | rotate | high | 46.3 | −178.4 | 48.4 | 94.5 | 66.5 |
| Clearpath office | 17 | rotate | none | 96.8 | 96.8 | 78.0 | 97.9 | 99.1 |
| Gazebo café | 9 | patrol | low | 36.1 | 35.4 | 48.0 | 97.4 | 61.5 |
| ISCAS museum | 6 | guide | low | 23.2 | 23.2 | 47.2 | 84.8 | 58.1 |
| PAL home | 7 | static | none | −16.7 | −16.7 | 42.5 | 83.7 | 45.6 |
| PAL office (few people in range) | 7 | rotate | low | 97.1 | 97.1 | 80.2 | 98.6 | 98.8 |
| PAL small office | 3 | patrol | high | −162.4 | −541.5 | 25.7 | 89.0 | 26.2 |
| Open-RMF airport terminal | 18 | guide | medium | 67.6 | 68.8 | 57.1 | 92.5 | 78.9 |
| Open-RMF clinic | 18 | rotate | high | 93.0 | 30.1 | 67.3 | 94.5 | 98.9 |
| Open-RMF hotel | 18 | guide | low | 83.8 | 83.6 | 74.8 | 92.7 | 91.4 |
| Open-RMF office | 3 | rotate | high | −233.4 | −1327.6 | 13.6 | 61.9 | 17.4 |
| TurtleBot3 house | 5 | static | low | −96.3 | −96.3 | 16.6 | 19.5 | 14.4 |
| Willow Garage | 18 | rotate | medium | 90.3 | 25.4 | 77.8 | 92.8 | 97.8 |

**New layouts by family** (MOTA % per variant; other columns for `full`):

| Family | Worlds | full | no_split | no_still | no_map_match | IDF1 % | Recall % | Precision % | False people / scan |
|---|---|---|---|---|---|---|---|---|---|
| cafeteria | 3 | −186.8 | −186.8 | −187.3 | −188.1 | 21.2 | 78.4 | 22.9 | 4.68 |
| classroom | 3 | 21.8 | 21.7 | 21.4 | −115.9 | 33.3 | 53.7 | 63.0 | 0.33 |
| corridor | 3 | 14.9 | 14.5 | 14.6 | −85.2 | 53.6 | 80.0 | 55.3 | 1.17 |
| lab | 2 | 8.4 | 11.8 | 8.1 | −83.9 | 30.8 | 74.5 | 53.2 | 1.24 |
| library | 2 | −60.1 | −70.4 | −59.8 | −63.7 | 28.8 | 91.7 | 37.7 | 1.96 |
| lobby | 3 | 57.8 | 55.5 | 58.1 | 21.7 | 62.5 | 89.2 | 74.2 | 1.11 |
| open_office | 3 | 18.0 | 21.0 | 20.9 | −10.5 | 41.3 | 92.0 | 55.6 | 1.86 |
| retail | 2 | 10.9 | 32.7 | 3.5 | −36.3 | 44.4 | 96.3 | 53.2 | 0.77 |
| warehouse | 3 | 69.0 | 66.3 | 68.6 | −119.0 | 61.1 | 92.3 | 80.2 | 0.52 |

![MOTA and IDF1 by building and family, set 2](2026-11-03_set2_open/summary/mota_idf1_by_family.png)

Bars below −200 % are cut there and labelled with their value.

**Recall of the full method** by distance: 97.7 % within 2 m, 92.6 % at 2-4 m, 75.4 % at 4-6 m. By role: following person 97.8 %, stop-and-go 90.8 %, standing 89.0 %, crossing 88.5 %, walking 87.9 %, in a group 47.0 %, seated 9.8 % (only 1.5 % of the person-scans). By visibility: upper body visible 89.5 %, partly hidden 22.7 %. Velocity error of walking people: 0.25 m/s RMS.

## Sets 1 and 2 together

Pooled over all 78 runs (~220,000 person-scans), and over the 67 runs left when the repeated `floor_15` and Depot runs are dropped (67 different environments):

| Variant | MOTA %, 78 runs | IDF1 % | Recall % | Precision % | MOTA %, 67 environments | IDF1 % | Recall % | Precision % |
|---|---|---|---|---|---|---|---|---|
| full | 30.1 | 50.4 | 84.5 | 61.0 | 18.1 | 46.9 | 82.9 | 56.3 |
| no_split | 30.0 | 48.1 | 82.2 | 61.4 | 18.8 | 45.4 | 80.9 | 56.8 |
| no_still | 28.9 | 50.7 | 84.6 | 60.5 | 16.6 | 47.4 | 83.0 | 55.7 |
| no_map_match | −34.1 | 38.1 | 83.3 | 41.6 | −39.0 | 36.7 | 81.6 | 40.5 |

## Host mode tracker: 65 environments

The host mission on `feat/host_mode` treats LiDAR tracks as *candidates*. The camera confirms one as a person before the robot greets them. A person the LiDAR misses cannot be recovered by the camera, so candidate recall caps the system. A false candidate costs a turn and a camera check of up to 3 s. The branch's tracker (`host_mode`) ran next to `full` on set 2 again and on set 3. Set 3 adds 25 more environments: the open buildings kitchen and dining room and distribution warehouse, `floor_15` and the Depot furnished with Fuel models (once each), and 21 new Fuel-furnished layouts (`w40`-`w64`, seed 2028). The spare Husarion office was left out: with 22 m² of free floor it had room for one person. Each of the 65 is a different environment. 120 s per world, ~172,000 person-scans, all 130 tracker runs processed every scan.

**Paired comparison** (pooled over 65 worlds; `summary/compare_full_host_mode.csv`):

| Measure | full | host_mode | host_mode − full | 95 % interval |
|---|---|---|---|---|
| Recall % | 86.2 | 86.3 | +0.10 | [−0.03, +0.25] |
| Precision % | 60.6 | 60.6 | +0.04 | [−0.07, +0.15] |
| MOTA % | 29.8 | 29.9 | +0.14 | [−0.13, +0.42] |
| IDF1 % | 51.2 | 51.3 | +0.08 | [−0.39, +0.61] |
| ID switches / min | 4.86 | 4.70 | −0.16 | [−0.30, −0.04] |
| False candidate tracks / min | 3.45 | 3.53 | +0.08 | [−0.06, +0.25] |
| False moving / min | 23.6 | 40.1 | +16.5 | [+8.1, +26.5] |
| Velocity error, walking people (m/s RMS) | 0.24 | 0.28 | +0.04 | [+0.03, +0.05] |
| WATCH: visitors engaged % | 85.8 | 86.1 | +0.36 | [0.00, +1.16] |
| WATCH: camera checks on nothing / min | 0.12 | 0.09 | −0.02 | [−0.08, +0.03] |
| WATCH: person engaged again / min | 0.88 | 0.86 | −0.02 | [−0.07, +0.05] |

**WATCH replay by rule** (281 visitors in 127 minutes):

| Visitor | Visitors | full: engaged % | host_mode: engaged % |
|---|---|---|---|
| walked up and stopped within 2.5 m | 43 | 95.3 | 95.3 |
| coming towards the robot | 94 | 96.8 | 96.8 |
| stopped 2.5-5 m away | 144 | 75.7 | 76.4 |
| all | 281 | 85.8 | 86.1 |

**False moving flags by robot motion** (per minute, `full` / `host_mode`): static 1.1 / 0.8, turning in place 30.0 / 54.6, patrolling 32.4 / 46.4, guiding 32.3 / 60.9.

What this says:

1. **For finding people, the two trackers are the same.** Recall, precision, MOTA, IDF1 and false candidates differ by less than 0.3 points, and each interval includes 0. Set 2 and set 3 alone give the same picture (differences within 0.35 points). MOTA is higher with `host_mode` in 28 worlds and lower in 34. `host_mode` has slightly fewer ID switches (−3 %).
2. **`host_mode` is worse on motion.** It has 70 % more false moving flags, the extra ones all while the robot moves, and 0.04 m/s more velocity error. This is what `d6c9407` changed (the occlusion rule for the moving flag), and `feat/host_mode` branched before it. WATCH does not read the moving flag. Its 0.3 m/s thresholds are far above the speed noise of standing people (`full`: median 0.02 m/s; 1.3 % of samples above 0.3 m/s), so WATCH is unaffected. GUIDE's follow check would be affected if it uses the moving flag, because the robot moves then. Merging `d6c9407` into `feat/host_mode` would keep the person-finding numbers and remove the extra false moving flags; this should be reviewed and re-run before it is relied on.
3. **WATCH's 1 m walking rule removes almost all false candidates.** The tracker makes 3.45 false candidate tracks per minute, but WATCH engages 0.12 per minute: one camera check on nothing every ~8 minutes (0.03 per minute in the static-robot worlds). Person-sized furniture, the main error in sets 1 and 2, stays put, so its tracks never walk 1 m.
4. **People who walk up to the robot are engaged 95-97 % of the time; people who stop 2.5-5 m away, 76 %.** Of the 38 missed visitors (`full`), 33 stopped 2.5-5 m away, and 24 of all 38 were 4 m or further. In the 3 s after WATCH would have engaged them with perfect tracking, 19 had no track on them, 8 had a new track ID that had not yet walked 1 m (WATCH's distance walked restarts with the ID), 6 were not flagged as candidates, and 5 still read ≥ 0.3 m/s.
5. **The same person is engaged again under a new track ID** 0.88 times per minute (30 % of engagements of people), with either tracker. WATCH ignores a served or rejected person by track ID only. This does not matter once the robot leaves to guide someone. It does when someone walks away from an approach, and in `watch_only` logging.

## Host mission on floor_15: 105 closed-loop trials

The WATCH replay above applies WATCH's rules to recorded tracks. Here the whole mission runs. `host_fsm` from `feat/host_mode` @ `670295e` runs unchanged, with its tracker, Nav2 and a simulated camera, on the `floor_15` map furnished with Fuel models. The robot walks to its station (GO_HOME) and watches. It turns to a candidate, walks to far visitors (APPROACH), checks with the camera, centres them (ALIGN), tries to recognise them (IDENTIFY) and greets them. A trial ends 2 s after GREET's "Hello ... follow me". GUIDE is not tested here. Folder: [`2026-11-04_host_floor15/`](2026-11-04_host_floor15/).

**What is the robot's code and what is simulated.**
- **The robot's code (under test):** `host_fsm` with `host_mission.yaml` (the trial's station and destination). Also the `feat/host_mode` tracker on simulated clouds, Nav2 with the robot's DWB values (`config/host_nav2.yaml`, a Jazzy port of the Foxy file), and `pointcloud_to_laserscan` with the robot's settings.
- **The robot:** a kinematic model driven by `/cmd_vel` (`host_sim_node`). It has 0.2 s dead time, acceleration limits, 0.5 m/s, 0.15 m/s sideways and 1.0 rad/s, and stops at the map's walls. It publishes odometry, TF and `/sportmodestate`. Localization is exact.
- **The camera and face recognition:** `host_camera.py` publishes `/detected_face` from the ground truth, making the node's one-detection-per-frame choice.
  - Rates: 6 Hz, 0.25 s latency, 35° each side, hidden by walls and nearer people.
  - A person is detected 97 % of the time up to 4 m, falling to 50 % at 8 m.
  - A face 0.8-3.2 m away and facing within 60° is seen 90 % of the time.
  - An enrolled face is named 85 % of the time; an unenrolled face is given an enrolled name in 0.5 % of frames.
- **The speaker:** `/speak` is answered at once and recorded.

**Trials.** 7 scenarios × 15 = 105, at 10 stations: the real one in `host_mission.yaml` and 9 others with open floor in front. Each scenario visits different stations. The robot starts 0.6-1.5 m from the station, facing anywhere. 0-2 background people walk between spots at least 7 m from the station; their paths can pass close by. Half of the visitors are enrolled. People do not react to the robot.

| Scenario | People | Success |
|---|---|---|
| walk_up | a visitor walks up from in front and stops 1.2-2.3 m away | the visitor greeted |
| from_side | the same from the side or behind, 1.4-2.3 m away | the visitor greeted |
| far_stop | the visitor stops 3.0-4.6 m away in front | the visitor greeted (after APPROACH) |
| busy | walk_up among 3-5 passers-by | the visitor greeted |
| two_visitors | one walks up, a second stops further away 4+ s later | the first greeted |
| pass_by | 2-4 people walk past at 0.9-3.8 m without stopping | no one greeted |
| standing | 1-2 people stand 1.6-4 m away all along | no one greeted |

**Results** (`summary/host_results.md`, 95 % Wilson intervals):

| Scenario | Scored | Success | % | 95 % interval | Not a success | Time to greet (s, median) |
|---|---|---|---|---|---|---|
| walk_up | 15 | 13 | 87 | 62-96 | 2 greeted someone else | 7.9 |
| from_side | 14 | 14 | 100 | 78-100 | - | 6.2 |
| far_stop | 15 | 14 | 93 | 70-99 | 1 greeted someone else | 10.1 |
| busy | 14 | 12 | 86 | 60-96 | 2 greeted someone else | 7.1 |
| two_visitors | 14 | 14 | 100 | 78-100 | - | 9.4 |
| pass_by | 15 | 13 | 87 | 62-96 | 2 greeted a passer-by | - |
| standing | 15 | 14 | 93 | 70-99 | 1 greeted a stander | - |
| **visitor trials** | 72 | 67 | **93** | 85-97 | 5 | 7.9 |
| **no-visitor trials** | 30 | 27 | **90** | 74-97 | 3 | - |
| **all** | 102 | 94 | **92** | 85-96 | 8 | |

Three trials are not scored. In each, GO_HOME stalled (finding 5) and the robot reached its station after the visitor had arrived. Time to greet counts from the moment the visitor stopped. The first 49 trials (7 per scenario, the size of a 50-trial set) give 42 of 47 (89 %, 77-95). That is the same picture, with per-scenario intervals about twice as wide.

What this says:

1. **The mission greets the visitor in 93 % of visitor trials and never engaged a ghost.** WATCH engaged 99 times in 102 trials, and every time the track was on a person. Visitors were engaged a median 0.4 s before they stopped: 34 of 67 by "is coming towards me", 23 by "walked up and stopped" and 10 by "stopped further away". They were greeted a median 7.9 s after they stopped (10-90 %: 2.4-12.6 s). far_stop took longest, 10.1 s, because the robot walks to them. ALIGN centred the person in a median 1.1 s (71 times) and gave up after 10 s 6 times.
2. **The main failure is greeting someone who is walking away.** 7 of the 8 wrong greetings went to a person the rule "is coming towards me" engaged at about 3.9 m, who then walked on past the robot. They were greeted 1.7-10.8 m away, walking away at 0.8-1.3 m/s (`summary/host_results.md`, "Greetings to someone else"). ALIGN and IDENTIFY only check that the camera still sees a person near the track's bearing, and IDENTIFY greets without a name after 5 s. Nothing checks that the person is still close or still coming. All 67 right greetings went to a visitor standing still (65) or still approaching (2), within 2.5 m. A check before GREET, and possibly in ALIGN and IDENTIFY, could separate the two groups in these trials: for example, that the target track is within ~3 m and not moving away (range rate below +0.2 m/s). Review it and test it on the robot before relying on it.
3. **One wrong greeting followed a tracker ID switch.** In `h027_standing`, a track that had followed a background walker passed 0.36 m from a person standing still and stayed on them. To WATCH it was someone who had walked 5.4 m and stopped 3.8 m away (rule 3). The robot walked to the stander and greeted them. WATCH's distance walked belongs to the track, not the person.
4. **Names.** Enrolled visitors were greeted by the right name in 32 of 33 successes; the other was greeted without a name. Unenrolled visitors were given an enrolled name in 7 of 34. This number comes from the camera model's assumed false-match rate (0.5 % per frame, a guess), compounded by IDENTIFY taking the first frame that carries a name. Over IDENTIFY's 5 s at 6 Hz, a per-frame rate p becomes about 1 − (1 − p)^30 per guest (14 % at 0.5 %). The rate on the robot depends on `face_recognition_node`'s real false-match rate. Asking for the same name in more than one independent recognition would lower it.
5. **Nav2 stalled in 3 of 105 GO_HOMEs, for 67-75 s each**, from starts 1-1.5 m from the station. DWB turned on the spot or alternated ±0.04 rad/s. The progress checker (0.03 m in 15 s, the robot's values) counts only position, so it aborted 4 times before a recovery got the robot moving. The same could happen in RETURN, when the station is behind the robot. Watch for it on the robot.
6. **Turn deadband.** `heading_controller.hpp` says the Go2 stops turning below about 0.5 rad/s. I re-ran one trial per scenario with turns on the spot slower than 0.45 rad/s ignored (`deadband_0.45/`). All 7 gave the same results as the main run: 7 GO_HOMEs and 2 RETURNs, with no Nav2 stall. The mission's own turning (ORIENT, ALIGN, IDENTIFY) always commands at least 0.6 rad/s. DWB turned while moving forward or sideways, which the model does not count as turning on the spot. In the pilot, with an earlier version of this setup, RETURN did stall with the deadband. DWB raises a turn on the spot from zero in steps of about 0.06 rad/s, all of them below the deadband. So check on the robot how the Go2 handles a slow turn combined with a small sideways command.
7. **Safety, within what is modelled.** The robot never ran into a wall. In 22 trials someone came within 0.5 m of the robot's centre, but each time the robot was standing still and a scripted person walked through it. People here do not avoid the robot, so this says nothing about the real robot's clearance.

**Fixed during the run (in the test setup, not the mission).**
- The first scoring read the states from `/fsm_viewer`. At 4 Hz it misses WATCH → ORIENT → ALIGN when the camera already sees the person, so 10 right greetings were scored as wrong and 2 late starts as setup failures. The scorer now reads the transitions from `host_fsm`'s log.
- 5 robot starts lay among single-cell specks of the map that the generator's 0.1 m grid did not see, so Nav2 could not move the robot. Starts now keep 0.6 m from every occupied map cell. The 13 trials whose definition changed were run again, and all 13 ran.

**Limitations.**
- **The camera is a model.** The camera, face recognition and their rates are computed from the ground truth, not taken from the RealSense and the node. The people are the LiDAR shapes of the tracker evaluation.
- **The robot is simplified.** It is kinematic (no gait, sway or slip) and localization is exact. Nav2 is Jazzy with the robot's values, not the robot's Foxy build. The simulation ran at a median 0.64× real time.
- **People follow scripts.** They do not react to the robot, its voice or each other, and visitors stand still while they wait.
- **Small sample.** One floor and 10 stations, with 15 trials per scenario (an interval of about ±15-20 points per scenario).
- **Ends at GREET.** GUIDE and the follow check are not tested.

## What the results say (sets 1 and 2)

1. **The method finds people reliably across environments.** Recall is 83.6 % in set 1 and 85.5 % in set 2, 97-98 % within 2 m and 75-77 % at 4-6 m, and only 11 of 387 people (set 1) and 9 of 361 (set 2) mostly lost. Recall in the open buildings (86.5 %) is as high as in set 2's new layouts (84.7 %). What varies between environments is precision, that is, false people.
2. **The map match is the component that matters most.** Without it, MOTA drops by 58 points in set 1 and 71 in set 2, and false people per scan double (1.25 to 2.77; 1.35 to 2.86). The controlled view is the gap between `full` and `no_map_match` within each localization error level, since both see the same scans. It grows with the error. With no error it is 0 (set 1: −0.1, set 2: 0.3), and at low error (0.05 m, 1°) 0.5 and 0.7. At medium error (0.15 m, 2.5°) it is 50 and 65 points, at high error (0.3 m, 4°) 180 and 186. The same holds in real and third-party buildings: on `floor_15` 64 % against −110 %, in Willow Garage 90 % against 25 %, in the Open-RMF clinic 93 % against 30 %.
3. **Cutting merged clusters (step 3b) is now about neutral on MOTA and helps everything else.** It finds more people (recall +2.6 and +2.0 points), leaves fewer people mostly lost (11 against 17; 9 against 14) and fewer ID switches. It also raises IDF1 by 3.4 and 1.1 points. Groups walking together are found 55 % / 47 % of the time instead of 32 % / 29 %. MOTA changes by −0.2 and +0.5 points, but it depends on the environment: +4.3 in the Depot, −16.9 in set 1's classrooms, −21.8 in set 2's retail layouts, where the cuts make extra false people.
4. **Still mode halves the false "moving" flags** on static objects (20 against 42 per minute in set 1; 28 against 43 in set 2) and is otherwise neutral.
5. **The main error is person-sized objects near the robot.** Within ~2 m, the person filter only asks for a top as high as the LiDAR can see there (e.g. 0.86 m at 2 m), so chair backs, bins, stools and water coolers pass as people. This gives the negative MOTA in the cafeterias (4.1-4.7 false people per scan) and the worlds with many chairs along the robot's path. The generated layouts have more of them than the buildings, with primitive or Fuel furniture alike (1.54 false people per scan in set 1's 27 layouts and in set 2's 24, against 1.06 in the buildings). In small worlds with few people, a single object tracked as a person for the whole run drives MOTA far below zero: the Open-RMF office (746 person-scans in total), PAL small office, TurtleBot3 house and bookstore. The camera confirmation the mission relies on is meant to remove these. A LiDAR-side fix that is not tested yet would be a height requirement that relaxes less near the robot, or one that asks for a person-height top or motion at least once.
6. **Partly hidden people are mostly missed** (29 % and 23 % recall). Seen only below a table top or counter, they are labelled "too low". Groups of people walking together merge into one cluster too often.
7. **Identities are kept** at 5-7 ID switches per minute with up to 18 people, and through 48-57 % of short occlusions (0.3-3 s).

### Limitations

- **People.** They are rigid shapes with swinging legs: no arm swing or clothes, and seated people are static. The LiDAR is a single-return ray model with Gaussian noise: no dual returns, no dropouts, and glass is solid. Odometry has no drift.
- **Factor tables are not controlled comparisons.** In `results.md`, the tables by robot motion, density, localization error and map change compare different worlds, so a factor's effect is mixed with layout and crowd. Comparisons between variants within a level are controlled. For a factor itself, use `run_batch --loc-error sweep` (same worlds at every level).
- **Small samples.** Each building has one run (one crowd, one robot path), and each generated family 2-3 worlds per set.
- **Outliers not fully explained.** In the bookstore, a person standing 4.8 m away with ~38 points and the upper body visible is tracked for the whole run but never labelled a person, in every variant, and the group there has only 12-13 points per scan. Seated people in set 2 are found 9.8 % of the time, against 62 % in set 1; this is not diagnosed yet.
- **The WATCH replay is not the mission.** The camera is not simulated: an engagement within 0.5 m of a person counts as confirmed and anything else as rejected, so the camera's own misses, false detections and 10° match are left out. Every qualifying track counts as if WATCH could engage several at once. The crowds were made for tracking, not for visiting a station, and in half of the worlds the robot moves, while WATCH runs standing at the station. The 17 static-robot worlds give the same picture (80 % of 65 visitors engaged, 0.03 checks on nothing per minute, with either tracker). [Host mission on floor_15](#host-mission-on-floor_15-105-closed-loop-trials) runs WATCH, APPROACH, ALIGN and IDENTIFY in closed loop with scripted visitors; GUIDE is not tested yet.
- **Simulation does not replace the robot.** These results complement the recorded-bag evaluation on the real robot; they do not replace it.

## Reproducing

```bash
# Workspace with guide_dog_tracking (fix/occlusions @ 07a2278) and guide_dog_sim_eval; see ../README.md
# Set 1
ros2 run guide_dog_sim_eval gen_worlds --out ~/sim_eval/worlds --seed 2026 --duration 120
ros2 run guide_dog_sim_eval run_batch --worlds ~/sim_eval/worlds --results ~/sim_eval/results --jobs 2
ros2 run guide_dog_sim_eval aggregate ~/sim_eval/results
# Set 2: download the buildings and Fuel models once (~1.1 GB), then generate (explores the buildings with the LiDAR)
ros2 run guide_dog_sim_eval fetch_assets --assets ~/sim_eval/assets
ros2 run guide_dog_sim_eval gen_worlds --set open --out ~/sim_eval/worlds_open --assets ~/sim_eval/assets --seed 2027 --duration 120
ros2 run guide_dog_sim_eval run_batch --worlds ~/sim_eval/worlds_open --results ~/sim_eval/results_open --jobs 2
ros2 run guide_dog_sim_eval aggregate ~/sim_eval/results_open
# Host mode: build guide_dog_tracking at 670295e (feat/host_mode) into its own install, outside the workspace
mkdir -p ~/sim_eval/trackers/host_mode_670295e/src
git -C src archive 670295e guide_dog_tracking | tar -x -C ~/sim_eval/trackers/host_mode_670295e/src
(cd ~/sim_eval/trackers/host_mode_670295e && colcon build --base-paths src)
export GUIDE_DOG_HOST_TRACKER=~/sim_eval/trackers/host_mode_670295e/install
# Set 3, then both trackers on sets 2 and 3, pooled (world names do not clash: set 3 starts at w40)
ros2 run guide_dog_sim_eval gen_worlds --set open --out ~/sim_eval/worlds_set3 --assets ~/sim_eval/assets \
    --seed 2028 --start-index 40 --count 25 --duration 120 --buildings distribution_warehouse,kitchen_dining \
    --families floor15,depot,open_office,corridor,lobby,cafeteria,warehouse,classroom,lab,library,retail,open_office,corridor,lobby,cafeteria,warehouse,classroom,lab,library,retail,lab,library,retail
for s in worlds_open:results_set2_hm worlds_set3:results_set3; do
  ros2 run guide_dog_sim_eval run_batch --worlds ~/sim_eval/${s%%:*} --results ~/sim_eval/${s##*:} \
      --configs full,host_mode --jobs 2 --assets ~/sim_eval/assets
done
mkdir -p ~/sim_eval/results_pooled_hm && ln -s ~/sim_eval/results_set2_hm/w* ~/sim_eval/results_set3/w* ~/sim_eval/results_pooled_hm/
ros2 run guide_dog_sim_eval aggregate ~/sim_eval/results_pooled_hm --compare full,host_mode
# Host mission trials: build guide_dog_host and guide_dog_interfaces at 670295e outside the workspace
# (needs unitree_go from unitree_ros2, sourced from ~/unitree_ros2/install)
mkdir -p ~/sim_eval/host/host_670295e/src
git -C src archive 670295e guide_dog_host guide_dog_interfaces | tar -x -C ~/sim_eval/host/host_670295e/src
(cd ~/sim_eval/host/host_670295e && colcon build --base-paths src)
export GUIDE_DOG_HOST_INSTALL=~/sim_eval/host/host_670295e/install
ros2 run guide_dog_sim_eval gen_host_trials --out ~/sim_eval/host_trials --count 105 --seed 2029 --fuel
ros2 run guide_dog_sim_eval run_host_batch --trials ~/sim_eval/host_trials --results ~/sim_eval/host_results --jobs 2
ros2 run guide_dog_sim_eval host_report ~/sim_eval/host_results --trials ~/sim_eval/host_trials
# Turn-deadband check: one trial per scenario with slow turns on the spot ignored
ros2 run guide_dog_sim_eval run_host_batch --trials ~/sim_eval/host_trials --results ~/sim_eval/host_results_deadband \
    --jobs 2 --turn-deadband 0.45 --only h000,h001,h002,h003,h004,h005,h006
ros2 run guide_dog_sim_eval host_report ~/sim_eval/host_results_deadband --trials ~/sim_eval/host_trials
```

Each set's `versions.yaml` records the tracker commit, software versions, machine and the generation command. A world can be checked against its `worlds/<name>/scenario.yaml` and `preview.png`.

## Adding a result set

After changing the tracker, run a batch and export it next to the others:

```bash
ros2 run guide_dog_sim_eval export_results --results ~/sim_eval/results --worlds ~/sim_eval/worlds \
    --dest src/guide_dog_sim_eval/results/<date>_<name> --tracker-commit <commit> --name "<what changed>"
```

With trackers built from different commits, give one `--tracker-commit VARIANT=COMMIT` each. Worlds already exported with an earlier set can be left out of `--worlds` and named with `--worlds-in` (the host mode export does this for set 2's worlds).

This copies the tables and plots (`summary/`), each run's `metrics.yaml`, `run.yaml`, `status.yaml` and tracker parameters (`runs/`), and each world's `scenario.yaml` and `preview.png` (`worlds/`), about 8 MB per set. The raw per-scan CSVs (~100 MB per set), logs and world files stay out of git; the worlds can be regenerated from the seed.

Host mission trials have their own export:

```bash
ros2 run guide_dog_sim_eval export_host_results --results ~/sim_eval/host_results --trials ~/sim_eval/host_trials \
    --dest src/guide_dog_sim_eval/results/<date>_host_<name> --host-commit <commit> --tracker-commit <commit> \
    [--extra deadband_0.45=~/sim_eval/host_results_deadband]
```

It copies `host_report`'s tables (`summary/`), each trial's `outcome.yaml`, `run.yaml`, `status.yaml` and `scenario.yaml` (`trials/`), and the `preview.png` of each trial that was not a success. The recorded CSVs, logs and world files stay out of git.

## Data and licences

Have the licences reviewed before publishing figures or worlds. CC BY items need the attribution in publications.

- The `floor15` worlds and their previews are derived from the robot's map of the real office (internal WSO2 data). So are the host mission trials in `2026-11-04_host_floor15/` (stations, scenarios, previews).
- The Depot model is by Open Robotics (Gazebo Fuel, CC BY 4.0): "Depot" by OpenRobotics, https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot.
- Sets 2 and 3's furniture: 81 free Gazebo Fuel models (66 CC BY 4.0, 15 CC0 1.0), listed with owner and licence in `config/fuel_furniture.yaml`. Each world's `scenario.yaml` lists, under `licenses`, the building and every model it uses, with attribution.
- Sets 2 and 3's buildings (sources, pinned commits and licence evidence in `config/open_buildings.yaml`; they are downloaded by `fetch_assets`, not stored here):

| Building | Licence | Attribution |
|---|---|---|
| AWS small house | MIT-0 | AWS RoboMaker Small House World, Copyright Amazon.com, Inc. or its affiliates; Gazebo Harmonic port from EasyNavigation easynav_playgrounds (Intelligent Robotics Lab, URJC) |
| AWS bookstore | MIT-0 | AWS RoboMaker Bookstore World, Copyright Amazon.com, Inc. or its affiliates |
| AWS hospital | MIT-0 + CC BY 4.0 (31 Fuel models) | AWS RoboMaker Hospital World, Copyright Amazon.com, Inc. or its affiliates; hospital furniture models by Open Robotics, Gazebo Fuel |
| AWS small warehouse | CC BY 4.0 | Industrial warehouse world and models, Open Robotics, Gazebo Fuel, from the AWS RoboMaker Small Warehouse World (Amazon.com, Inc., MIT-0) |
| Clearpath office | BSD-3-Clause | Office world from clearpath_simulator (clearpath_gz), Clearpath Robotics |
| Willow Garage | CC0 1.0 | Willow Garage model, Open Robotics, Gazebo Fuel |
| PAL small office, PAL home, PAL office | Apache-2.0 | small_office, home and pal_office worlds from pal_gazebo_worlds, PAL Robotics |
| ISCAS museum | CC BY 4.0 | iscas_museum model, Open Robotics, Gazebo Fuel |
| Open-RMF clinic, hotel, office, airport terminal | Apache-2.0 (maps) + CC BY 4.0 / CC0 (Fuel models) | maps from Open-RMF rmf_demos (rmf_demos_maps); furniture models by Open Robotics, Gazebo Fuel |
| Gazebo café | CC0 1.0 | Cafe model, Open Robotics, Gazebo Fuel |
| TurtleBot3 house | Apache-2.0 | turtlebot3_house from turtlebot3_simulations, ROBOTIS |
| Gazebo kitchen and dining room (set 3) | CC0 1.0 | Kitchen and Dining model, Open Robotics, Gazebo Fuel |
| Gazebo distribution warehouse (set 3) | CC BY 4.0 | Distribution_Warehouse model, Open Robotics, Gazebo Fuel |
