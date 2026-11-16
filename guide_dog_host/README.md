# guide_dog_host: host mode

The robot waits at a **station**, finds people with the **LiDAR**, lets the **camera** confirm that they are people, **recognises** enrolled faces, and **guides** them to a fixed destination. Then it walks back and waits again. The design is in [`src/plan.host_mode.md`](../plan.host_mode.md); this package is its first version.

How the code works, state by state, with the key code: [OVERVIEW.md](OVERVIEW.md). How the robot behaves at the station, and what it did in the first runs on the robot: [STATION.md](STATION.md). The maths (track geometry, the miss distance, camera-LiDAR matching, turning, the APPROACH goal): [ALGORITHMS.md](ALGORITHMS.md). Why APPROACH and GUIDE run their own Nav2 loop instead of yasmin's `ActionState`: [NAV2_GOALS.md](NAV2_GOALS.md).

It has the same structure as `guide_dog_mission`: one `yasmin` state machine, one shared node, one header and one source per state, spoken lines through `/announce` and `/speak`. It runs **instead of** `guide_dog_mission` (both offer `/start_mission`), never next to it.

## Running

```bash
source ~/unitree_ros_ws/install/setup.bash
ros2 launch guide_dog_host robot_host.launch.py watch_only:=true   # first: WATCH only logs, nothing moves
ros2 launch guide_dog_host robot_host.launch.py                    # the real thing
```

Then set the initial pose in RViz on the laptop and start:

```bash
ros2 service call /start_mission std_srvs/srv/Trigger
```

| Launch file | Starts |
|---|---|
| `robot_host.launch.py` | Everything: `guide_dog_bringup/base.launch.py` (LiDAR, TF, `cmd_vel_bridge`), `guide_dog_navigation/navigation.launch.py` (AMCL, Nav2), then after `app_delay` (10 s) `host_mission.launch.py` |
| `host_mission.launch.py` | The app layer, next to an already running base + Nav2: `lidar_tracker`, RealSense + perception, `tts_node`, `go2_rtc_keepalive`, `yasmin_viewer`, `host_fsm` |

| Argument | Default | |
|---|---|---|
| `perception` | `face` | `face`: `face_recognition_node` with `publish_people` on (every person, names for enrolled faces) and its per-frame log off. `person`: `perception_node` (no names) |
| `watch_only` | `false` | Rollout phase 1: GO_HOME does not walk and WATCH only logs whom it would engage (`WATCH (watch_only): would engage track 7, which walked up and stopped: 2.2 m at -16 deg ...`) |
| `host_params_file` | `config/host_mission.yaml` | `host_fsm`'s parameters. Not called `params_file`: Nav2's `navigation.launch.py` sets that one, launch arguments are global on Foxy, and on 2026-11-03 `host_fsm` got the Nav2 yaml, ran on its defaults and sent GO_HOME to (0, 0). It now logs an error at start when the station and destination are both (0, 0) |
| `controller`, `map`, `viewer_host`, `viewer_port`, `app_delay` | as in `robot.launch.py` | |

Parameters: [`config/host_mission.yaml`](config/host_mission.yaml). **The station is a placeholder** (patrol waypoint 1) until it is chosen (plan decision 1). The destination (the goal) is `guide_dog_mission`'s, with the name the robot says for it: `destination_name` ("the lab"; it follows "to" and "at").

## The states

```
IDLE → GO_HOME → WATCH → ORIENT → (APPROACH) → ALIGN → IDENTIFY → GREET → GUIDE → ARRIVE → RETURN → WATCH
                                                                                  ↕ WAIT_FOR_PERSON (the person fell behind)
                                                             └→ DECLINE (not enrolled) → WATCH, or RETURN after APPROACH
```

| State | Does | Outcomes → next |
|---|---|---|
| IDLE | Waits for `/start_mission` | START → GO_HOME |
| GO_HOME | Nav2 to the station, facing `station_yaw`; 3 tries | succeeded → WATCH; aborted → IDLE |
| WATCH | Picks someone from the LiDAR tracks: a candidate within 6 m that walked at least 1 m and (1) walked up and stopped within 2.5 m, (2) is heading for the robot within 4 m, or (3) stopped within 5 m. Queue: rule, then waiting longest, then nearest. Skips the ignore list | CANDIDATE → ORIENT |
| ORIENT | Turns to the track (LiDAR bearing at 10 Hz); the camera must see a person at the track's heading | IN_VIEW (person, ≤ 2.5 m) → ALIGN; FAR → APPROACH; NOT_CONFIRMED (3 s in view, ≤ 5 m, no person: object ignored) → WATCH; LOST → WATCH |
| APPROACH | Nav2 goal 2 m in front of them, re-sent when they move 0.5 m (at most 1/s); camera keeps checking | REACHED → ALIGN; NOT_CONFIRMED, LEFT (walking away 3 s, or > 5 m from the station), LOST → RETURN |
| ALIGN | Centres the person in the image (`guide_dog_mission`'s turn-and-pulse control) | ALIGNED → IDENTIFY; LOST_FACE → ORIENT; LOST → RETURN |
| IDENTIFY | Keeps facing them, waits up to 5 s for an enrolled name | IDENTIFIED → GREET; NOT_IDENTIFIED → DECLINE; LOST_FACE → ORIENT; LOST → RETURN |
| DECLINE | Not an enrolled person (since 2026-11-12, the user's choice): says so through `/speak`, ignores the track while it is tracked | AT_STATION (only turned) → WATCH; AWAY (APPROACH walked) → RETURN |
| GREET | `/speak`; the name only with `speak_names` (see Privacy); the track is now served. With `greet_wave` (on, being tried since 2026-11-05) it also waves a front paw (sport API Hello) and waits for the robot's reply that the wave is over (~4.7 s, at most `wave_timeout` 8 s) plus `wave_settle` 1 s before GUIDE; on the robot 2026-11-05: 4 of 4 visits, reply after 4.7-4.8 s, the person kept their track ID | SPOKEN / FAILED → GUIDE |
| GUIDE | Nav2 to the destination; with `follow_check` (on since 2026-11-12) the greeted person's LiDAR track must stay within 3.5 m (checked after 4 s; 8 s was tried on 2026-11-12 and felt too long) | ARRIVED → ARRIVE; LAGGING (over 3.5 m for 1 s, or not seen for 3 s) → WAIT_FOR_PERSON; FAILED (Nav2 failed twice) → RETURN |
| WAIT_FOR_PERSON | Stops, turns to where it last saw them (or looks back) and calls them; after 8 s calls again (no wave since 2026-11-12: it looked odd while waiting); never walks towards them. A person-shaped track within 2 m counts as them if theirs is gone | BACK (within 2 m) → GUIDE, which walks on without its line; GAVE_UP (30 s) → RETURN |
| ARRIVE | `/speak` goodbye | DONE → RETURN |
| RETURN | Same as GO_HOME | succeeded → WATCH; aborted → IDLE |

Shared helpers, used by several states: `TrackWatcher` (reads `/lidar_tracker/tracks`: range, bearing, closing speed, distance walked, time slow, per track), `HeadingController` (turns in place to an IMU heading; the ALIGN controller from `guide_dog_mission`), `PersonCamera` (places each `/detected_face` as a heading, so it can be matched with a LiDAR track), `IgnoreList` (served tracks; objects the camera rejected, while they stay where they are).

## What the robot says

All lines are in [`include/guide_dog_host/quotes.hpp`](include/guide_dog_host/quotes.hpp), so they can be changed in one place. `{destination}` becomes `destination_name` and `{name}` the recognised name.

| State | Line |
|---|---|
| IDLE | "I am ready. Send the start request and I will go to my station." |
| GO_HOME | "I am going to my station." |
| GO_HOME / RETURN failed | "I cannot reach my station. Please help me, I will wait here." |
| WATCH (on arriving at the station) | "I am at my station. Come to me if you would like me to take you to {destination}." |
| ORIENT | "Is someone there?" (neutral: it may still be a coat stand) |
| APPROACH (once the camera sees a person) | "Hello! I am coming to you." |
| ALIGN | "Hi there! Please look at me for a moment." (helps the face check) |
| IDENTIFY | "Let me see if I know you." (people should know their face is checked) |
| DECLINE | "Hmm, I am not looking for you. Have a nice day!" |
| GREET | Recognised: "Hello {name}! Please follow me, I will take you to {destination}. Stay close behind me." With `speak_names` off: "Hello! Please follow me, I will take you to {destination}. Stay close behind me." |
| GUIDE | "Follow me!" (short: GREET has just said where to; not again when it walks on after WAIT_FOR_PERSON) |
| WAIT_FOR_PERSON | On stopping, in turn: "Psst, this way!" / "Hey, follow me, not the other way round!". After 8 s: "Come on, I do not bite!" Back: "Great, let's go!" Giving up: "Okay, maybe next time!" (shortened 2026-11-12) |
| ARRIVE | "We have arrived at {destination}. Have a nice day! I am going back to my station." |
| RETURN | "I am going back to my station." |

States without a line of their own clear the waiting one, so an old line never plays late.

## Privacy

- **`speak_names` is on** (2026-11-03): the robot greets enrolled people by name. `tts_node`'s default voice (gTTS) **sends each new line's text to Google**, so the greeting with the name goes to Google the first time it is said for that person. The clip then stays on the robot, and `tts_node` logs the text it speaks (`Speaking: 'Hello <name>! ...'`). Enrolment consent should cover this. To keep names on the robot: `tts_node`'s offline voice (`engine:=espeak`), or `speak_names: false` (greets without names).
- `host_fsm` itself writes no names to its log ("IDENTIFY: an enrolled person"). The face node's per-frame log (names with times) is off in this launch.
- Face embeddings are biometric data: enrol only people who agreed (`enroll_faces`). The face models (InsightFace `buffalo_l`) have a non-commercial licence; see the plan, section 14.

## Tested so far (2026-11-03)

Only **WATCH**, offline: the real `lidar_tracker` on synthetic scenes (`tools/host/watch_sim.sh`, domain 77, outside the repo), `host_fsm` with `watch_only`:

| Scene | WATCH |
|---|---|
| `walkup`: walks towards the robot and stops ~2 m away | "is coming towards me" at 3.0 m, then "walked up and stopped" at 2.2 m |
| `farstop`: walks in and stops ~4 m away | "stopped further away" at 3.9 m |
| `queue`: one stops at 3.9 m, then a second walks up | the second ranks first ("walked up and stopped" over "stopped further away"); both queued |
| `passby`: walks back and forth across the view at ~2.4 m | never engaged. The first rule ("more towards the robot than sideways") engaged them at the start of each pass; replaced by "the straight path passes within 1 m of the robot" (`approach_miss`) |
| `static`: someone already standing there | never engaged (has not walked 1 m: by design) |

**On the robot:** every state ran on 2026-11-03 except APPROACH (2 complete visits, from the front and from +106°); APPROACH ran once on 2026-11-05 and walked to the person, but GUIDE then "arrived" without walking because of a Foxy Nav2 bug, fixed in the patched `src/nav2_behavior_tree` and not yet retried. Runs, numbers and open problems: [STATION.md](STATION.md).

## Not built yet

- Groups as one visit (plan 7.2): each candidate is served on its own
- Walking slower than Nav2's 0.5 m/s in APPROACH (`/guide/speed_scale` in `cmd_vel_bridge`)
- Resting the camera in WATCH; several stations
- `/tracked_objects` messages: `TrackWatcher` reads `/lidar_tracker/tracks` directly
