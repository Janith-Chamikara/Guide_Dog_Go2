# At the station: how the robot behaves, and what it did on the robot

The first part describes what the robot does while it waits at its station, in plain language. The second part is what it actually detected and did in the first runs on the robot (Monday 2026-11-03, floor 15), taken from its logs. How the code works is in [OVERVIEW.md](OVERVIEW.md); how to run it is in [README.md](README.md).

## Contents

1. [In short](#1-in-short)
2. [What the robot does at the station](#2-what-the-robot-does-at-the-station)
3. [How it reacts to you](#3-how-it-reacts-to-you)
4. [How to walk up so it sees you](#4-how-to-walk-up-so-it-sees-you)
5. [What it needs to see people](#5-what-it-needs-to-see-people)
6. [What happened on the robot (2026-11-03)](#6-what-happened-on-the-robot-2026-11-03)
7. [Problems found, and what changed](#7-problems-found-and-what-changed)
8. [What to test next](#8-what-to-test-next)

## 1. In short

- The robot stands at its station, facing where people come from, and **watches all around with the LiDAR**. The camera is not needed for that.
- It reacts to people who **come to it**: who walk up and stop, who walk towards it, or who stop a few metres away. It does not react to people walking past, or to furniture.
- When someone qualifies, it **turns to them**, asks "Is someone there?", and lets the **camera check** that it is a person. Then it asks them to look at it, **recognises** enrolled faces, **greets** them (by name if it knows them), **guides** them to the fridge, and **walks back** to the station.
- On the robot: **two complete visits worked**, one from the front and one from the side (+106°, almost behind it). The problems found are listed in section 7; most are fixed.

## 2. What the robot does at the station

**Arriving.** After `/start_mission` (and after every visit) it walks to the station (`station_x`, `station_y` in `config/host_mission.yaml`) and turns to `station_yaw_deg`. On arrival it says: *"I am at my station. Come to me if you would like me to take you to the fridge."*

**Waiting.** It stands still. Ten times a second it looks at every object the LiDAR tracker follows within 6 m, in every direction, including behind it. For each it knows: how far, in which direction, how fast it moves, whether it is coming closer, how far it has walked since it was first seen, how long it has been standing still, and whether its shape is person-like (a **candidate**). It says nothing while waiting.

**Who it engages.** Only candidates that have **walked at least 1 m** since the tracker first saw them (furniture never walks), and that then do one of three things:

| Rule | You | Distance | For |
|---|---|---|---|
| 1 | walk up to the robot and stop | within 2.5 m | 1 s |
| 2 | walk towards it, heading for it (your path passes within 1 m of it) | within 4 m | 0.5 s |
| 3 | walk in and stop a little further away | within 5 m | 2 s |

**Who it ignores.**

| Who | Why |
|---|---|
| People walking past | Their path does not lead to the robot (it misses it by more than 1 m) |
| Furniture, coat stands, things that never moved | They never walked 1 m |
| Someone who was already standing there when the robot arrived | Same rule: until they walk 1 m |
| Someone it has already guided | Marked "served" while the tracker keeps following them (section 7) |
| Someone it did not recognise | Told "I am not looking for you" once, then ignored while the tracker keeps following them |
| Something the camera said is not a person | Ignored while it stays where it is; anyone who walks to that spot is checked again |
| Someone who walked away from it, or that it could not turn to | Ignored while the tracker follows them |

**More than one person.** They wait in a queue: rule 1 first, then 2, then 3; then whoever has waited longest; then the nearest. After a visit the robot serves the next one who is still there.

## 3. How it reacts to you

| You | The robot | It says |
|---|---|---|
| Walk up and stop within 2.5 m, from any side | After ~1 s turns to you (turns up to 180°, ~0.6-0.8 rad/s, the last degrees in short pulses) | "Is someone there?" |
| | The camera checks for a person where the LiDAR sees you | |
| | Centres you in the image | "Hi there! Please look at me for a moment." |
| | Looks for a known face, up to 5 s | "Let me see if I know you." |
| | If it does not know your face (not enrolled, or not seen in 5 s): says so, then watches again (or walks back to the station if it had walked to you), and ignores you while the LiDAR keeps following you | "Hmm, I am not looking for you. Have a nice day!" |
| | Greets you and waves a front paw (`greet_wave`, being tried); it starts walking only once the paw is down (~5 s) | "Hello Alex! Please follow me, I will take you to the fridge. Stay close behind me." (no name if it does not know you) |
| | Walks to the fridge | "Follow me!" |
| | If you fall more than 3.5 m behind, or it loses you for 3 s: stops, turns to you and calls you; after 8 s calls again; walks on once you are within 2 m; after 30 s gives up and walks back to the station | "Psst, this way!" or "Hey, follow me, not the other way round!" … "Come on, I do not bite!" … "Great, let's go!" (or "Okay, maybe next time!") |
| | At the fridge | "We have arrived at the fridge. Have a nice day! I am going back to my station." |
| | Walks back to the station, waits again | "I am going back to my station." … "I am at my station. …" |
| Walk towards it | Turns to you while you are still coming (after 0.5 s), then as above | "Is someone there?" |
| Stop 2.5-5 m away for 2 s | Turns to you; once the camera sees you, walks to 2 m in front of you (it never follows you if you walk away, and never goes more than 5 m from the station) | "Hello! I am coming to you." |
| Walk past | Nothing | |
| Something person-shaped that is not a person (e.g. a coat stand that seemed to move) | Turns to it; after 3 s in view without a person, ignores it and goes back to watching | "Is someone there?" only |

## 4. How to walk up so it sees you

### The picture

Seen from above. The robot is at its station; you can come from any side, the LiDAR on its back sees all around.

```
                 start here: 3-5 m away, on open floor
                                   O  you
                                   |
                                   |  walk straight at the robot,
                                   |  normal walking pace
                                   v
                                   O  stop here, about 2 m away,
                                   :  stand still, look at its head
                                   :
                               +---^---+  <- its head, with the camera: it first
                               | robot |     turns so this faces you
                               |   *   |  <- LiDAR on its back: sees all around,
                               +-------+     up to ~6 m
```

### Step by step

1. **Start 3-5 m away, where the robot can see you.** It only reacts to someone who has *walked at least 1 m* since the LiDAR first saw them; standing next to it from the start does not count. Start on open floor, not right next to a wall, a desk or a cupboard (see "What does not work").
2. **Walk straight at the robot**, at a normal pace, as if you wanted to talk to it. Aim at its body, not past it: the robot treats you as "coming towards me" only if your walking line passes within 1 m of it. Any direction works: front, side or behind.
3. **Stop about 2 m away and stand still for a second or two.** "Walked up and stopped" needs you within 2.5 m and slower than 0.3 m/s for 1 s. Standing normally is fine; walking in small circles is not.
4. **The robot turns to you** (it can turn right round) and says *"Is someone there?"*. While it turns, stay where you are.
5. **Face its head and look at it.** The camera is in the front of its head, low down, so stay about 2 m away: closer than about 1 m it only sees your body, not your face. It says *"Hi there! Please look at me for a moment."*, then *"Let me see if I know you."*
6. It greets you (by name if your face is enrolled) and walks to the fridge: **follow it, about 1-2 m behind.**

**Or stop further away:** stop 2.5-5 m from it and stand still for 2 s. It turns to you, says *"Hello! I am coming to you."* and walks to about 2 m in front of you (worked on the robot on 2026-11-05: from 3.8 m to 2.5 m in 3 s).

### How you know it has seen you

| Where | What you see |
|---|---|
| The robot | It turns towards you and says "Is someone there?" (within about a second of you stopping) |
| RViz on the laptop (`simple.rviz`) | A coloured ball on you is your track (the same colour while it keeps you); a **green square** under it means person-shaped (a candidate). WATCH only considers you once the square is there |
| The launch terminal | `WATCH: track 76 walked up and stopped: 2.0 m at +42 deg ...`, then `ORIENT: the camera sees a person at track 76 ...` |
| The FSM page, `http://192.168.123.18:8000` | The current state: WATCH, then ORIENT, ALIGN, ... |

If the robot does not react, check the terminal first: no `WATCH:` line means the LiDAR did not count you (see below); `ORIENT: no person at track ...` means the LiDAR did, but the camera did not confirm you, and the line says what the camera saw instead.

### What does not work

| If you | The robot | Because |
|---|---|---|
| Walk past it, even close | Does nothing | Your walking line does not lead to it |
| Are already standing near it when it arrives | Does nothing until you walk 1 m | Furniture never moves, so standing still from the start looks like furniture |
| Walk along a wall, or close past desks, chairs and cupboards (within about 30 cm) | May not see you, or loses you | Points within 0.2 m of anything on the map are ignored (that is how it tells people from walls), and you merge with furniture closer than 0.25 m |
| Come with someone else, side by side | Treats you as one visitor | Two people closer than 0.25 m look like one object |
| Crouch, sit, or carry something big (a large box, a trolley) | May not count you | It needs a standing, person-sized shape (about 0.15-1.0 m wide, reaching about 1.2 m high, or as high as the LiDAR can see that close) |
| Come again right after it has guided you | Ignores you | You are still the "served" track. Walk out of its sight (behind a wall or a door, or more than about 10 m away) for a few seconds first, so the tracker gives you a new ID |
| Stand still more than 5 m away | Does nothing | Too far for any of the three rules |
| Walk up while it is guiding or walking back | Notices you only once it is back at the station, if you are still standing near it then | It serves one visitor at a time and does not watch while walking |
| Approach while its position on the map is poor | Turns to you and then loses you | Section 5: with a poor map match it sees nobody. Set the pose carefully first |

## 5. What it needs to see people

- **A good position on the map.** Set the initial pose carefully. Each LiDAR scan is matched to the map's walls, and people are only looked for while at least 30 % of the scan's wall points land on mapped walls (the tracker's status line: `Map match ok in N of M clouds, X % on walls`). With a poor pose this match fails, and the robot sees **nobody** (section 6, run 1).
- **Walls in view at the station.** At the current station (patrol waypoint 1, a placeholder) the match was 69-85 % once the pose was good: plenty.
- **Standing.** If the robot is lying down it cannot turn; it now gives up on that person after 20 s (it used to try again for ever).
- **Internet, once per new line.** Every line is made by Google the first time and kept on the robot. All host-mode lines and the greetings of the 3 enrolled people are already stored, so the robot can talk without internet (`tools/host/cache_phrases.sh` after changing the destination name or enrolling someone).
- **The WebRTC session** (`go2_rtc_keepalive`), or the Go2 cuts every line after half a second (section 7).

## 6. What happened on the robot (2026-11-03, 2026-11-05, 2026-11-12)

Three runs on 2026-11-03 and one on 2026-11-05 of `robot_host.launch.py` at the placeholder station on floor 15. Distances and directions are as the robot logged them (direction: 0° straight ahead, + to its left, ±180° behind).

### Run 1 (15:33-15:36): poor position on the map, people lost while turning

| Time | WATCH saw | Then |
|---|---|---|
| 15:35:38 | track 346 coming towards it, 1.2 m, +156° (behind) | turned; the track was lost after 6 s |
| 15:35:47 | track 320 stopped further away, 2.5 m, −165° (behind) | turned; lost after 5 s |
| 15:35:56 | track 351 stopped further away, 5.0 m, +53° | turned; lost after 2 s |
| 15:36:05 | track 595 walked up and stopped, 2.2 m, +68° | the run was stopped |

**Why:** the map match was poor the whole time: 14-30 % of the wall points on walls, often "best pose on the edge of the window" (AMCL's pose more than 0.4 m or 5° off). So foreground was off in 62-100 % of the scans. With no foreground there are no people to follow, so tracks ended a second later. The robot detected people from behind, but could not keep them. After 15:35:48 the match improved (33-40 %), but the run was stopped.

### Run 2 (15:43-15:55): a full visit, a missed one, and a loop

| Time | WATCH saw | Then |
|---|---|---|
| 15:47:45 | track 113 coming towards it, 1.8 m, +4° (in front) | camera: a person at once (confidence 0.91); centred and recognised at once; greeted by name; guided to the fridge in 13 s; back at the station at 15:48:27. **Complete visit, 42 s** |
| 15:49:56 | track 308 walked up and stopped, 2.0 m, +42° (probably you, from the side) | turned from +42° to +5° in 2 s and held, facing them at 1.9 m; **the camera reported no person there in 3 s**, so it ignored them and went back to watching, silently |
| 15:50:16 | track 415 stopped further away, 3.6 m, +47° | the robot had been put down and could not turn; after 20 s it gave up, then picked the same track again, six times (fixed since) |

The map match was 69-85 % on walls, and every scan matched except in the first seconds after the pose was set.

### Run 3 (15:56-16:03): a full visit from the side

| Time | Step |
|---|---|
| 15:57:22 | WATCH: track 76 coming towards it, 2.3 m, **+106°** (side, slightly behind), walked 5.3 m |
| 15:57:22-25 | ORIENT turned: +106° → +91° → +70° → +32°; at 15:57:25 the camera saw a person there (confidence 0.90) |
| 15:57:33 | ALIGN centred them (7.1 s, pulses); IDENTIFY: an enrolled person at once |
| 15:57:33 | GREET by name (took 9 s: speech waited 10 s for the missing WebRTC session) |
| 15:57:42-56 | GUIDE to the fridge, 14 s; ARRIVE |
| 15:58:02 | RETURN to the station, then WATCH |
| after | You came from behind: **not engaged**. You were still track 76: the tracker had followed you the whole way to the fridge and back without losing you, and track 76 was "served". As designed, but see section 7 |

The map match was 71-85 % on walls, and every scan matched except in the first seconds after the pose was set.

### 2026-11-05 10:12: APPROACH works, GUIDE did not walk

| Time | Step |
|---|---|
| up to 10:12:09 | APPROACH: the robot walked to someone who stopped further away, from 3.8 m to 2.5 m, then cancelled its Nav2 goal (close enough). **First APPROACH on the robot** |
| 10:12:26 | GREET done; GUIDE sent the goal at the fridge and said it was walking there |
| 10:12:27 | Nav2 reported "reached" after 1 s; ARRIVE said "We have arrived at the fridge" though the robot had not moved |

**Why:** a bug in Foxy's Nav2 (section 7): the goal APPROACH cancelled left Nav2 halfway through its steps, so GUIDE's goal followed APPROACH's old, finished path. Fixed in the patched Nav2 copy; not yet tried on the robot.

### 2026-11-05 15:30-15:32: four visits with the wave

| Visit | Track | Track started before the wave | Wave (request → reply) | GUIDE to the fridge | Same track seen after the wave ended |
|---|---|---|---|---|---|
| 1 | 174 (walked up and stopped, behind) | 19 s | 4.8 s | 12.8 s | 44 s later, back at the station |
| 2 | 440 (coming, behind) | 16 s | 4.8 s | 11.0 s | 44 s later, back at the station |
| 3 | 714 (coming, behind) | 18 s | 4.7 s | 11.0 s | 43 s later, back at the station |
| 4 | 1002 (coming, behind) | 14 s | 4.8 s | 11.0 s | 19 s later, at the fridge |

Every greeting by name, every visit APPROACH or ORIENT then the wave, and GUIDE really walked (the Nav2 fix, first time on the robot). **The wave did not change anyone's track ID**: the tracker's status line every 10 s names the oldest candidate track and when it started, and each guided track was still the same one (same start time) after the wave and GUIDE. IDs are never reused, so this shows no ID change; it cannot rule out a track jumping to someone standing right next to them. Each new visit was a new track that started 6-11 s before WATCH picked it (walking out of view and back). The first RETURN after visit 2 was refused by Nav2 60 ms after the goal (`send_goal failed` in `bt_navigator`); the second try worked.

### 2026-11-12 09:58: the first follow check

From `tts_node`'s lines in the launch log (`host_fsm`'s own lines were lost, see below). Times from the greeting:

| Time | Robot said | Meaning |
|---|---|---|
| 0 s | the greeting by name, with the wave | GREET |
| 8 s | "Please follow me to the fridge." | GUIDE |
| 14 s | the first lag line | stopped: more than 3.5 m away, or not seen |
| 22 s | "Come on, I do not bite. I only beep." | the wave while waiting |
| 28 s | "Great, let's go!" | back within 2 m |
| 32 s | the second lag line | stopped again, 4 s after walking on |
| 40 s | "Come on, I do not bite. I only beep." | the wave again |
| 62 s | "Okay, maybe next time!" | gave up after 30 s; RETURN |

The wave while waiting looked like the robot sitting down and standing up on its own, so it was removed and the lines were shortened (the user's choice, same day). It stopped soon after starting and after walking on; why (distance or not seen) is unknown, because `host_fsm`'s lines never reached the launch log: it had `output='screen'`, and its own log file lost its last lines when it had to be killed at Ctrl-C (after 5 s; alone, it stops in 0.15 s, so on the robot a state was stuck). All host nodes now log with `output='both'`.

### 2026-11-12 10:18: the follow check with the short lines

From the launch log, which now has `host_fsm`'s lines too. Times from the start of the run:

| Time | What happened |
|---|---|
| 53-62 s | Track 130 coming from behind, 4.0 m; turned, the camera saw a person at 2.8 m; APPROACH walked to 2.5 m |
| 62-82 s | ALIGN centred them in 8.7 s; recognised at once; greeted by name with the wave (4.9 s) |
| 87.5 s | GUIDE stopped **5 s after starting**: track 130 was 3.9 m away. "Psst, this way!", "Come on, I do not bite!" 8 s later; back within 2 m after 21 s; "Great, let's go!" |
| 120.7 s | At the fridge; back at the station at 143.6 s |
| 185-209 s | Track 534 walked up from the side (+102°), 2.0 m; ALIGN could not centre them in 10 s and went on; recognised, greeted with the wave |
| 213.1 s | GUIDE: track 534 **not seen since GUIDE started** (4 s), so it looked back: "Hey, follow me, not the other way round!" |
| 229.0 s | Track 534 gone; took track 672, 2.0 m away, for them (most likely the same person, new ID); walked on |
| 238.5 s | Stopped again, 9.5 s after walking on: 3.9 m away; not back in 30 s: "Okay, maybe next time!", RETURN |
| 319.6 s | Ctrl-C: `host_fsm` stopped cleanly this time |

The follow check, the shorter lines and the new logging worked. All three stops came 4-10 s after GUIDE started or walked on (whether some were deliberate tests is not recorded); if not deliberate, `follow_grace` (4 s) is likely too short while the robot turns and walks off. In visit 2 the track was lost between GREET and GUIDE (around the wave), unlike the 4 visits on 2026-11-05. GREET's and GUIDE's lines both said "follow me" and the destination, so GUIDE's became "Follow me!".

### 2026-11-12 10:56: one visit, with the system monitor (`monitor:=true`)

Track 130 walked up from behind-left (1.9 m); the camera confirmed them in 4 s, ALIGN centred them in 4.4 s, greeted by name with the wave (4.7 s), GUIDE said "Follow me!". With `follow_grace` at 8 s, they were already 5.2 m away when the check started and did not come back: "Psst, this way!", "Come on, I do not bite!", gave up after 30 s, RETURN. Ctrl-C: `host_fsm` stopped cleanly.

System load over the 3 min (`~/.ros/log/system_monitor_2026-11-12-10-56-26/`), power mode MAXN:

| | |
|---|---|
| CPU | 66 % of 8 cores on average, 99 % at peaks; load 5.4 average, 8.4 at the worst (8 cores) |
| Biggest users (% of one core, average) | `face_recognition_node` 192, `lowstate_to_joint_states` 78, RealSense 42, `odom_to_tf` 28, Hesai driver 27, `host_fsm` 19, controller 12, `robot_state_publisher` 12, the two scan slicers 10 each, `lidar_tracker` 10, planner 6 (40 at peaks) |
| GPU | 7 % on average, 18 % at most: the vision models run on the CPU |
| Memory | at least 9.0 of 15.4 GB free, no swap |
| Temperature | 72.6 °C at most (junction) |
| Network (`eth0`) | 43 Mbit/s in on average, 53 at most, no drops |
| Running late | tracker 0 of 1595 clouds skipped (5.6 ms average, 20 ms worst); Nav2 controller never late; planner late 6 times |

Busy but coping. The largest savings: face recognition on the GPU (TensorRT: YOLOv8n 3.6 ms per frame against ~140 ms on the CPU, measured with `trtexec` on 2026-11-12), and `lowstate_to_joint_states`, which spends 0.8 core decoding the 500 Hz `/lowstate` only for the leg joints shown in RViz.

### 2026-11-12 11:34: two visits with face recognition on the GPU

| Time | Visit 1 (track 141, from behind) | Visit 2 (track 521, from the side, +97°) |
|---|---|---|
| Picked, camera confirmed | 3.9 m, confirmed at 3.3 m after 4.7 s; APPROACH to 2.5 m; recognised during APPROACH | 2.6 m, confirmed after 2.7 s |
| ALIGN, IDENTIFY, GREET + wave | 5.5 s, at once, 4.9 s | 4.4 s, at once, 4.8 s |
| GUIDE stops | 9 s after starting (4.6 m away); back after 26 s | 5 s after starting (4.8 m); back after 18 s; 7 s after walking on again (5.0 m); their track gone, took track 765 at 2.0 m; back after 18 s |
| At the fridge | yes | yes |

The face models ran on the GPU (`GPU.md`): the face node used 26 % of one core instead of 192 %, the whole launch 2.96 cores instead of 4.70. Every GUIDE stop came 5-9 s after GUIDE started or walked on, with the person 4.6-5.0 m away. The tester was busy with the laptop's Ethernet cable (it came out), so they were late following; `follow_range` stays 3.5 m (the user's call).

### Measured

| | |
|---|---|
| Complete visits | 2 (from the front, and from +106° at the side) |
| WATCH engaged someone | 8 different tracks (4 in run 1, 3 in run 2, 1 in run 3); track 415 six times in a row while the robot was lying down |
| Camera confirmed the person | 2 of 3 times the robot faced someone with a good map match (113, 76 yes; 308 no) |
| Turn to someone 106° away | ~3 s |
| Centring (ALIGN) | 0 s (already in front) and 7.1 s |
| Recognition (IDENTIFY) | immediate both times |
| Greeting | ~9 s, mostly waiting for the WebRTC session |
| Station → fridge, and back | 13-14 s each way |
| One person followed through a whole visit | yes: track 76 kept its ID from walk-up to back at the station |

## 7. Problems found, and what changed

| Problem | Cause | Status |
|---|---|---|
| GO_HOME walked towards (0, 0) | The launch gave `host_fsm` Nav2's parameter file (`params_file` is shared between included launch files on Foxy) | **Fixed**: own argument names; `host_fsm` logs an error when the station is (0, 0) |
| Speech cut after half a second | `go2_rtc_keepalive` cannot connect: the Go2's WebRTC handshake changed (`data2: 2`), which `go2-webrtc-connect` 0.2.1 cannot read | **Fixed** 2026-11-05: the keepalive now uses `unitree_webrtc_connect` 2.2.0 (in the venv); its session opened and a test sentence played in full. Not yet heard in a full host-mode launch |
| A robotic voice between the Google ones | When Google was unreachable, `tts_node` fell back to espeak-ng | **Fixed**: no fallback; every host line and the 3 named greetings are stored on the robot |
| Track 308 (side, 2 m) not confirmed by the camera | Not known: the camera's detections at that moment were not logged | **Diagnostics added**: when the camera does not confirm, the log now says what it last saw and how many degrees from the track. The side approach in run 3 worked |
| The robot looped on one track while lying down | ORIENT gave up after 20 s and WATCH picked the same track again | **Fixed**: a track ORIENT gives up on is ignored |
| People lost while the robot turned (run 1) | Poor position on the map → map match failed → no foreground | Set the initial pose carefully; check `Map match ok in N of M clouds` (should be all, with 30 % or more on walls) |
| A guided person is never engaged again while the tracker follows them | By design (so nobody is greeted twice), but it also blocks someone who comes back for help | **Proposed**: forget "served" once the person has left the area (more than 6 m away, or out of sight) |
| Ctrl-C made `host_fsm` cycle through its states | The yasmin state machine could not be cancelled when started with `execute()` | **Fixed** |
| The wave while waiting for a follower looked odd (2026-11-12) | The Hello wave sits the robot back on its hind legs | **Removed**; WAIT_FOR_PERSON only talks and turns, with shorter lines |
| `host_fsm`'s log missing from the launch log (2026-11-12) | `output='screen'` never reaches `launch.log`; its own log file loses its last lines when it is killed | **Fixed**: every host node `output='both'` |
| `host_fsm` needs SIGTERM at Ctrl-C (2026-11-05, 2026-11-12) | Some state does not return at shutdown (alone it stops in 0.15 s) | **Open**: the next run's log should show which |
| GUIDE stopped 4-10 s after starting and after walking on (2026-11-12, both runs) | The 10:18 log: the person 3.9 m away (or not seen) right after `follow_grace` (4 s) ran out, while the robot turned and walked off | **Kept at 4 s**: 8 s was tried at 10:56 and felt too long (the user's choice) |
| After APPROACH, GUIDE "arrived" in 1 s without walking (2026-11-05) | A bug in Foxy's Nav2: after a cancelled goal (APPROACH cancels its last one), the next goal followed the old path before the new one was planned, and "reached" it at once. Can also hit patrol mode after PATROL's cancel | **Fixed** in the patched Nav2 copy (`src/nav2_behavior_tree`, `PipelineSequence::halt`), with a unit test that fails without the fix; not yet tried on the robot |

## 8. What to test next

1. Approach from behind as a **new** person (out of the LiDAR's sight for a few seconds first), and from the side again, to see whether the camera confirms every time; read the new camera line in the log when it does not.
2. ~~Stop 3-5 m away for 2 s again, and check that GUIDE now really walks to the fridge afterwards (the Nav2 fix).~~ Done 2026-11-05 15:30: walked every time.
3. Walk past at 2-3 m: the robot should not react.
4. Two people at once: one walks up, one stops further away.
5. A person-shaped object near the station (a coat stand) that you move once: it should be checked and then ignored.
6. After the WebRTC fix: that every line is heard in full.
7. The wave at GREET (`greet_wave`): 4 of 4 visits worked on 2026-11-05 (see section 6). Still to check: AMCL's pose before and after the wave, and phantom obstacles at the robot's nose. `greet_wave: false` in `config/host_mission.yaml` turns it off.
8. Someone not enrolled (since 2026-11-12): walk up close (the robot only turns), then stop 3-5 m away (it walks to you): it should say "Hmm, I am not looking for you. Have a nice day!", then watch again, or walk back to the station after walking to you, and not pick you again while you stay in view. Also check that an enrolled person who looks at the robot is still recognised within the 5 s.
9. Following (since 2026-11-12): walk behind the robot to the fridge; once stop for ~10 s halfway (it should stop, turn to you, say a lag line, and call again after 8 s, without waving; walk up to within 2 m and it says "Great, let's go!" and walks on); once walk away (it gives up after 30 s with "Okay, maybe next time!" and walks back to the station). Watch for false stops when someone walks beside it or behind a door. `follow_check: false` in `config/host_mission.yaml` turns it off.
