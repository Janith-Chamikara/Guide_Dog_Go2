# Host mode: how the code works

Status on 2026-11-05: built and lint-clean; WATCH tested offline (synthetic scenes) and every state on the robot (APPROACH once; see [STATION.md](STATION.md)). How to run it, the parameters and the test results are in [README.md](README.md); the design and the reasons behind it in [`plan.host_mode.md`](../plan.host_mode.md); the equations in [ALGORITHMS.md](ALGORITHMS.md).

## Contents

1. [In short](#1-in-short)
2. [The big picture](#2-the-big-picture)
3. [How the code is laid out](#3-how-the-code-is-laid-out)
4. [The shared helpers](#4-the-shared-helpers)
5. [The states, one by one](#5-the-states-one-by-one)
6. [The blackboard](#6-the-blackboard)
7. [Special things worth knowing](#7-special-things-worth-knowing)
8. [Changing things](#8-changing-things)
9. [Words used](#9-words-used)

## 1. In short

The robot does not patrol. It **waits at a station**, and the LiDAR tells it when someone comes. Then three checks happen in order, each by the sensor that is good at it:

| Check | Sensor | State | Answers |
|---|---|---|---|
| Did someone come to me? | LiDAR tracks (`lidar_tracker`) | WATCH | "Something person-shaped walked up and stopped 2 m away, at 140°" |
| Is it a person? | Camera, person detector | ORIENT (and APPROACH) | "Yes, there is a person in the image where the LiDAR says" |
| Who is it? | Camera, face recognition | IDENTIFY | "An enrolled person, named ..." or "nobody I know" |

Only the first two have to say yes for a visit: a person nobody knows is still greeted and guided, just without a name.

## 2. The big picture

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> GO_HOME: START
    GO_HOME --> WATCH: at the station
    GO_HOME --> IDLE: 3 tries failed

    WATCH --> ORIENT: CANDIDATE

    ORIENT --> ALIGN: IN_VIEW (a person, close)
    ORIENT --> APPROACH: FAR
    ORIENT --> WATCH: NOT_CONFIRMED / LOST

    APPROACH --> ALIGN: REACHED
    APPROACH --> RETURN: NOT_CONFIRMED / LEFT / LOST

    ALIGN --> IDENTIFY: ALIGNED
    ALIGN --> ORIENT: LOST_FACE
    ALIGN --> RETURN: LOST

    IDENTIFY --> GREET: IDENTIFIED
    IDENTIFY --> DECLINE: NOT_IDENTIFIED
    IDENTIFY --> ORIENT: LOST_FACE
    IDENTIFY --> RETURN: LOST

    DECLINE --> WATCH: AT_STATION
    DECLINE --> RETURN: AWAY (after APPROACH)

    GREET --> GUIDE: SPOKEN / FAILED
    GUIDE --> ARRIVE: ARRIVED
    GUIDE --> WAIT_FOR_PERSON: LAGGING
    GUIDE --> RETURN: FAILED
    WAIT_FOR_PERSON --> GUIDE: BACK
    WAIT_FOR_PERSON --> RETURN: GAVE_UP
    ARRIVE --> RETURN: DONE

    RETURN --> WATCH: at the station
    RETURN --> IDLE: 3 tries failed
```

The wiring is in `src/host_fsm.cpp`, `HostMission::setup_state_machine()`, one `add_state` per state with its outcomes:

```cpp
sm_->add_state(
  "ORIENT", std::make_shared<OrientState>(context_), {
    {"IN_VIEW", "ALIGN"},            // a person, close: centre them
    {"FAR", "APPROACH"},             // further away: walk to them
    {"NOT_CONFIRMED", "WATCH"},      // not a person: ignored, keep watching
    {"LOST", "WATCH"},
  });
```

Two rules shape the graph:

- **Every visit ends back at the station.** Once the robot has walked away (APPROACH, GUIDE), every way out goes through RETURN. Only when it cannot reach the station at all does it go to IDLE and ask for help.
- **Losing the camera is not losing the person.** If ALIGN or IDENTIFY stop seeing the person but the LiDAR still tracks them (LOST_FACE), it goes back to ORIENT and turns to the track, instead of searching with a 360° spin like the patrol's SCAN.

## 3. How the code is laid out

The same structure as `guide_dog_mission`: one header and one source per state, and a few shared helpers.

```
guide_dog_host/
├── include/guide_dog_host/
│   ├── host_fsm.hpp            the node: builds the helpers and the state machine
│   ├── context.hpp             HostContext: what every state gets
│   ├── types.hpp               plain structs: HostConfig, HostTrack, CameraPerson, ...; blackboard keys
│   ├── quotes.hpp              every line the robot says
│   ├── announce.hpp            /announce helpers (as in guide_dog_mission)
│   ├── track_watcher.hpp       LiDAR tracks relative to the robot
│   ├── heading_controller.hpp  turning in place (ALIGN's controller)
│   ├── person_camera.hpp       camera detections as headings
│   ├── ignore_list.hpp         whom not to engage
│   └── states/                 one header per state
├── src/                        the matching sources, states/ one per state
├── config/host_mission.yaml    parameters
└── launch/                     host_mission.launch.py, robot_host.launch.py
```

### One node, two threads

Like `main_fsm`, there is **one node**, shared by every state and helper. `main()` spins it on a background thread, while the state machine runs on the main thread:

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
std::thread spin_thread([&executor]() {executor.spin();});
node->run();   // the state machine: blocks until it ends
```

So a state's `execute()` can block, loop and wait (`rclcpp::Rate`, `future.wait_for`), while the callbacks (tracks, IMU, camera, Nav2 results) keep arriving on the other thread. The data they share is behind a mutex in each helper. **A state must never spin the node** (`spin_until_future_complete`): the executor already does.

### What every state gets

Instead of a long constructor, each state takes one `HostContext`:

```cpp
struct HostContext
{
  rclcpp::Node::SharedPtr node;
  HostConfig config;                           // the parameters
  std::shared_ptr<TrackWatcher> tracks;        // LiDAR
  std::shared_ptr<HeadingController> heading;  // turning
  std::shared_ptr<PersonCamera> camera;        // camera
  std::shared_ptr<IgnoreList> ignore;          // whom not to engage
  std::shared_ptr<PawWave> wave;               // the front-paw wave (GREET)
};
```

The helpers exist once and are shared, because two states never run at the same time. The parameters are read once at start (`declare_config` in `host_fsm.cpp`); angles are given in degrees in the yaml and kept in radians.

## 4. The shared helpers

### TrackWatcher: the LiDAR, relative to the robot

Subscribes to `/lidar_tracker/tracks` (one point per track in `odom`: position, velocity, ID, `candidate`, `moving`). The tracker only builds that topic while someone subscribes, so this subscription also keeps it running.

For each track it remembers where it was **first seen**, the **furthest it has been** from there (`travelled`) and **since when it has been slow** (`slow_since`). When a state asks, it turns each track into what the states need, using the robot's pose from TF:

```cpp
out.range = std::hypot(dx, dy);                              // how far
out.bearing = wrap_angle(std::atan2(dy, dx) - odom.yaw);     // which way, + = left
out.speed = std::hypot(t.vx, t.vy);
if (out.range > 1e-3) {
  out.closing_speed = -(t.vx * dx + t.vy * dy) / out.range;  // + = coming closer
}
out.sideways_speed = std::sqrt(
  std::max(0.0, out.speed * out.speed - out.closing_speed * out.closing_speed));
```

It also gives every position in the `map` frame (the station and the ignore list are in `map`). Like the tracker, it uses only the planar part of AMCL's `map → odom`: AMCL's own transform also carries the robot's height and tilt.

### HeadingController: turning in place

Turns the robot to a heading in the IMU's yaw frame (`/sportmodestate`). It is `guide_dog_mission`'s ALIGN controller taken out of the state, so ORIENT, APPROACH, ALIGN and IDENTIFY all turn the same way. The Go2 does not follow small turn rates (below ~0.5 rad/s it nudges and stops), so it turns in three ways:

```cpp
if (now < pulse_end_) {
  cmd.angular.z = pulse_cmd_;                      // a pulse is running: let it finish
} else if (turning_ ? std::abs(error) > turn_stop_error_ : std::abs(error) > turn_start_error_) {
  turning_ = true;                                 // far off (> 15 deg): turn continuously,
  const double wz = k_yaw_ * error;                // at least 0.6 rad/s
  cmd.angular.z = std::copysign(std::clamp(std::abs(wz), min_yaw_rate_, max_yaw_rate_), wz);
} else if (turning_ || now < settle_end_ || std::abs(rate) > settled_rate_) {
  ...                                              // stop and let the heading settle
} else if (std::abs(error) > tolerance) {
  ...                                              // a few degrees off: one pulse sized to the error
} else {
  done = true;                                     // there
}
```

A state calls `step(target, tolerance)` 50 times a second. The target can change between calls (the person moves), and the controller simply follows. It also keeps two seconds of IMU yaw history, which the camera needs (next helper), and `wait_until_still()` holds the robot still after Nav2 has stopped it, so it never brakes and turns at once.

### PersonCamera: where the camera saw a person

The camera's detections (`/detected_face`) arrive 0.2-0.5 s after the frame was taken, while the robot may be turning. So each detection becomes a **heading in the IMU frame**: the yaw when the frame was taken, plus the person's angle in the image:

```cpp
// Positive offset = right of center = clockwise
person.heading = std::remainder(
  heading_->yaw_at(stamp) - std::atan(msg->center_offset_x * tan_half_fov_), 2.0 * M_PI);
```

A LiDAR track's heading in the same frame is `heading.yaw() + track.bearing`. If the two are within 10° (`camera_match_deg`), the camera's person **is** that track. This is how "is it a person?" works: the camera must see a person **where the LiDAR candidate is**, not just anywhere.

Every name counts as a person: "Person" (no face found), "Unknown" (a face that matches no one) and enrolled names. With `perception:=face`, the face node publishes "Person" boxes too (`publish_people`, on in this package's launch file), so someone facing away can still be confirmed.

### IgnoreList: whom not to engage

Two kinds of entries, neither with a timer:

- **Track IDs**: people already served, people who walked away, objects the camera rejected. Dropped when the track ends.
- **Rejected objects**: the map spot of something the camera said is not a person (a coat stand). It matches a track only if that track **first appeared inside the spot and is still there**:

```cpp
for (const IgnoredObject & o : objects_) {
  if (at(o, track.first_map_x, track.first_map_y) && at(o, track.map_x, track.map_y)) {
    return true;
  }
}
```

That is the coat stand again, after its track restarted with a new ID. A person who **walks in** and stands right next to it started outside the spot, so they are checked as usual. The entry is dropped once nothing has been at the spot for 30 s (the coat stand was carried away).

### NavGoal: one Nav2 goal from a state's own loop

APPROACH and GUIDE watch the person while they walk, and may re-send or cancel the goal, so they are not yasmin `ActionState`s (one goal per state). `NavGoal` sends a `NavigateToPose` goal, keeps results **by goal ID** (a late result for an earlier goal never counts) and cancels safely. A yasmin `ActionState` was not used for GUIDE: it keeps its goal handle after the result, so a cancel just after arriving would cancel a finished goal, which Foxy's action client answers with an exception. The options compared and the reasons: [NAV2_GOALS.md](NAV2_GOALS.md).

### PawWave: the front-paw wave

The sport API's Hello (api 1016), used by GREET and WAIT_FOR_PERSON: `start()` waits until the `/cmd_vel` bridge has sent no `Move` for 0.5 s, then sends the request with its own ID; `finish()` waits for the robot's reply on `/api/sport/response` (it comes when the wave is over, ~4.7 s), then `wave_settle`. See GREET.

## 5. The states, one by one

Each state: what it does, its outcomes, and what it says (all lines are in `quotes.hpp`).

### IDLE

Waits for the `/start_mission` service. Says its line once `tts_node` is listening (a line sent before that is lost). **START** → GO_HOME.

> "I am ready. Send the start request and I will go to my station."

### GO_HOME and RETURN (`StationState`)

One class used twice, with a different line. A `yasmin_ros::ActionState` that sends Nav2 a goal to the station, **with a heading** (`station_yaw_deg`), so the robot ends up facing where people come from. If Nav2 fails it tries again, up to `station_tries` (3):

```cpp
for (int attempt = 1; rclcpp::ok(); ++attempt) {
  const std::string outcome =
    yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>::execute(blackboard);
  if (outcome == yasmin_ros::basic_outcomes::SUCCEED) {
    blackboard->set<bool>(kAtStationKey, true);
    return outcome;
  }
  ...
}
```

**succeeded** → WATCH; **aborted** (all tries failed) → IDLE, saying "I cannot reach my station. Please help me, I will wait here." With `watch_only` it does not move at all and returns succeeded at once.

> GO_HOME: "I am going to my station." RETURN: "I am going back to my station."

### WATCH

Stands still and checks the LiDAR tracks 10 times a second. The camera plays no part here. Each track goes through `qualify()`, which returns which rule it meets, or 0:

```cpp
if (!track.candidate || track.range > config.engage_range ||
  track.travelled < config.min_travel || context_->ignore->ignored(track))
{
  return 0;                                        // not person-shaped, too far, never moved, or ignored
}
const double miss = track.speed > 1e-3 ?
  track.range * track.sideways_speed / track.speed : track.range;
const bool coming = track.closing_speed > config.approach_speed &&
  miss <= config.approach_miss;                    // heading for the robot

if (track.range <= config.stop_range && track.slow_for >= config.stop_time) {
  return 1;                                        // walked up and stopped (2.5 m, 1 s)
}
if (coming && track.range <= config.approach_range &&
  now - closing_since_[track.id] >= config.approach_time)
{
  return 2;                                        // coming towards me (4 m, 0.5 s)
}
if (track.range <= config.far_stop_range && track.slow_for >= config.far_stop_time) {
  return 3;                                        // stopped further away (5 m, 2 s)
}
```

Things worth knowing:

- **"Has moved at least 1 m"** keeps furniture out: a static object's track never walks anywhere. The price: someone who was already standing there when the robot arrived is not engaged until they move.
- **`miss`: are they heading for the robot, or walking past?** Someone walking past also gets closer for a while:

  ```
     A ●───────────────●───────────────● B     a person walks from A to B
         \             |
     3.0 m \           | 2.4 m
             \         |  (closest)
               \       |
                 \     |
                    R                          R = the robot
  ```

  From A to the middle their distance drops from 3.0 m to 2.4 m, so at A they are "coming closer" (about 0.45 m/s) although they only walk past. A first version asked "closer faster than half the sideways speed?": at A, 0.45 m/s against 0.7 m/s sideways passed that test, and in the synthetic `passby` scene this person was taken as "coming towards me" at the start of every pass. Now WATCH extends their walking direction into a straight line (the line A-B) and asks how close that line passes the robot: `miss` = distance × sideways speed ÷ speed. For this person it is 2.4 m, so they are walking past. Someone who comes to the robot walks at it, and their line passes within 1 m (`approach_miss`).
- **The queue.** Several people can qualify at once. Each keeps the time it first qualified, and the best is picked by rule, then waiting time, then distance:

```cpp
const auto key = std::make_tuple(rule, since, t.range);
if (!best || key < best_key) {
  best = &t;
  ...
}
```

  A person who stops qualifying (walked away) leaves the queue. After a visit, WATCH starts again and the person who waited near the station still qualifies, with their old waiting time: they are next.

**CANDIDATE** → ORIENT, with the track ID on the blackboard. In `watch_only` mode it never leaves; it logs whom it would engage instead.

> On arriving at the station only: "I am at my station. Come to me if you would like me to take you to {destination}."

### ORIENT

Turns to the track: the target heading is `heading.yaw() + track.bearing`, updated 50 times a second from the LiDAR, so the turn follows a person who moves. As soon as the track is in the camera's view (within 30° of the front), it looks for a person at the track's heading. Then it decides:

```cpp
if (confirmed && t.range <= config.greet_range) {
  return "IN_VIEW";                    // a person, close: ALIGN
}
if (facing && (confirmed || t.range > config.camera_trust_range)) {
  return "FAR";                        // further away: APPROACH
}
if (in_view && t.range <= config.camera_trust_range) {
  ...                                  // in view 3 s, no person: NOT_CONFIRMED
}
```

The `camera_trust_range` (5 m) matters: closer than that, if the camera sees no person for 3 s, it is not one (the object goes on the ignore list, back to WATCH). Further away a "no person" does not count yet, because the person may just be too small in the image, so it walks closer (FAR) and the camera keeps looking. **LOST** if the track is gone for 2 s.

> "Is someone there?" (neutral on purpose: it may still be a coat stand). Not said again when coming back from ALIGN with a confirmed person.

### APPROACH

The person stopped a few metres away, so the robot goes to them. It is **not** a `yasmin_ros::ActionState`: those send one goal per state, and here the goal moves with the person. It uses its own Nav2 action client:

```cpp
// The goal: approach_stop short of the person, facing them
const double dx = t.map_x - robot.x;
const double dy = t.map_y - robot.y;
const double d = std::max(std::hypot(dx, dy), 1e-3);
const double gx = t.map_x - dx / d * config.approach_stop;
const double gy = t.map_y - dy / d * config.approach_stop;
...
const bool moved = std::isnan(goal_px) ||
  std::hypot(t.map_x - goal_px, t.map_y - goal_py) >= config.retarget_distance;
if ((resend || moved) && now - last_send >= config.retarget_period) {
  send_goal(gx, gy, std::atan2(dy, dx));   // at most once a second, when they moved 0.5 m
  ...
}
```

Nav2 plans around furniture and stops for obstacles; the goal is 2 m in front of the person, facing them. Its outcomes:

| Outcome | When | Next |
|---|---|---|
| REACHED | within 2.5 m and the camera has seen a person | ALIGN |
| NOT_CONFIRMED | within 5 m, in view for 3 s, no person: the object is ignored | RETURN |
| LEFT | walking away for 3 s, the goal would be more than 5 m from the station, or 40 s without getting there | RETURN |
| LOST | the track is gone for 2 s, or Nav2 failed twice | RETURN |

**It never follows anyone.** Someone who walks away is let go, and the robot never goes more than `max_leave` (5 m) from the station.

> "Hello! I am coming to you." Said only once the camera has seen a person (at the start if ORIENT already confirmed them).

### ALIGN

Centres the person in the image so the face is large and in the middle. Each camera detection near the track becomes the target heading; while the camera has none, it turns to the LiDAR track instead. First it waits until the robot has stopped walking (`wait_until_still`, after APPROACH).

**ALIGNED** (heading within 5°, a fresh frame with the person near the centre, the robot no longer turning; or after 10 s if still seen) → IDENTIFY. **LOST_FACE** (no detection for 2.5 s, track still there) → ORIENT. **LOST** (neither) → RETURN.

> "Hi there! Please look at me for a moment." (people looking at the camera are easier to recognise)

### IDENTIFY

Keeps facing the person and waits up to `identify_timeout` (5 s) for a detection at their heading with an **enrolled name** (not "Person", not "Unknown"). The name goes on the blackboard; the log only says "an enrolled person":

```cpp
if (enrolled(person.name)) {
  // The name stays out of the log (it is personal data)
  RCLCPP_INFO(logger, "IDENTIFY: an enrolled person, after %.1f s.", now - start);
  blackboard->set<std::string>(kGuestNameKey, person.name);
  return "IDENTIFIED";
}
```

**IDENTIFIED** → GREET; **NOT_IDENTIFIED** (5 s without an enrolled name) → DECLINE; **LOST_FACE** → ORIENT; **LOST** → RETURN.

> "Let me see if I know you." (people should know their face is being checked)

### DECLINE

Since 2026-11-12 (the user's choice) the robot guides only enrolled people. For anyone else it says so through `/speak` (which returns once the words have played, so it does not walk off mid-sentence) and puts the track on the ignore list, so WATCH does not pick them again while the tracker follows them. Where it goes next depends on whether APPROACH walked it away from the station: APPROACH sets `approached` on the blackboard, WATCH clears it.

```cpp
context_->ignore->add_track(id);
const bool approached = blackboard->contains(kApproachedKey) &&
  blackboard->get<bool>(kApproachedKey);
// ... /speak kDeclineQuote, waiting until it has played ...
return approached ? "AWAY" : "AT_STATION";
```

**AT_STATION** (it only turned to them) → WATCH; **AWAY** → RETURN. NOT_IDENTIFIED also covers an enrolled person whose face was not seen or recognised within `identify_timeout` (5 s), e.g. someone who did not look at the robot: they are turned away too. Tested offline (`tools/host/greet_wave_test/decline_test.cpp`, the real state against a fake `/speak` on domain 77: both outcomes, the line played in full, the track ignored); not yet on the robot.

> "Hmm, I am not looking for you. Have a nice day!"

### GREET

Speaks through `/speak`, which returns once the words have played. From here on the track is **served**: it goes on the ignore list, so the robot never greets the same person again when they walk past later. The name is used when `speak_names` is on, which it is in `host_mission.yaml` (see section 7). **SPOKEN** or **FAILED** (no audio) → GUIDE.

**The wave** (`greet_wave`, on since 2026-11-05, being tried). Before `/speak` it waits until the `/cmd_vel` bridge has sent no `Move` for 0.5 s (a `Move` after the wave could cut it short; at most 3 s, else no wave), then publishes the sport API's Hello (api 1016) on `/api/sport/request` with its own request id. After the words it waits for the robot's reply on `/api/sport/response`, then `wave_settle` (1 s) so the costmap clears the raised paw. `mode` and `progress` in `/sportmodestate` stay 0 on this firmware, so the reply is the only signal that the wave is over (measured with `tools/emote`: it comes 0.03 s after the last motion, ~4.7 s after the request).

```cpp
const bool waving = config.greet_wave && context_->wave->start("GREET");  // first, with the words
// ... /speak, as before ...
if (waving) {
  context_->wave->finish("GREET", config.wave_timeout, config.wave_settle);
}
```

Subscribing to `unitree_api` messages in C++ on Foxy needs `unitree_api_stats.hpp` (their header has no stamp). Tested offline (`tools/host/greet_wave_test`, the real `GreetState` against a fake robot on domain 77): bridge busy → waves 0.5 s after it goes quiet; reply after 4.7 s → GUIDE after max(words, wave) + 1 s; no reply → 8 s + 1 s; bridge never quiet → no wave after 3 s; `greet_wave` off → as before. On the robot (2026-11-05 15:30): 4 of 4 visits, reply 4.7-4.8 s after the request, GUIDE started 1.05 s later.

> Recognised: "Hello {name}! Please follow me, I will take you to {destination}. Stay close behind me." With `speak_names` off: "Hello! Please follow me, I will take you to {destination}. Stay close behind me."

### GUIDE

Nav2 to the destination (`destination_x/y/yaw_deg`) through `NavGoal`, and, with `follow_check` (on since 2026-11-12, the user's choice; plan phase 6), a check at 20 Hz that the greeted person follows: their LiDAR track (`target_track_id`) must stay within `follow_range` (3.5 m) of the robot, in any direction, since people also walk beside it. The check starts after `follow_grace` (4 s: they need a moment to start walking behind a robot that has just turned away from them; 8 s was tried on 2026-11-12 and felt too long):

```cpp
if (found) {
  if (t.range <= config.follow_range) {
    far_since = -1.0;
  } else if (far_since < 0.0) {
    far_since = now;
  } else if (now - far_since >= config.follow_lag_time) {   // 1 s
    // "N m away"
  }
} else if (now - last_seen > config.follow_lost_time) {       // 3 s
  // "not seen for N s"
}
```

Then it cancels the goal and stores where it last saw them (`follower_x/y`). **ARRIVED** → ARRIVE; **LAGGING** → WAIT_FOR_PERSON; **FAILED** (Nav2 aborted twice; the first abort sends the goal again) → RETURN. After WAIT_FOR_PERSON (`guide_resumed`) it walks on without its line, and without clearing the waiting one: that is WAIT_FOR_PERSON's "Great, let's go!", which a clear would drop if the lag line were still playing (`tts_node` keeps only the newest waiting line; the offline test showed the clear 0 ms after it). Tested offline (`tools/host/follow_test`, the real GUIDE and WAIT_FOR_PERSON against a fake robot, Nav2 and follower on domain 77): follows → arrived without stopping; stops 10 s → stopped at 4.0 m, lag line, back after 6 s, walked on, arrived; never comes back → second line after 8 s (no wave since 2026-11-12, re-run), gave up after 30 s; hidden 8 s and back under a new ID → stopped after 3 s unseen, took the new track 1.5 m away, walked on, arrived. Not yet on the robot.

> "Follow me!" (GREET has just said where to and to stay close)

### WAIT_FOR_PERSON

The person stopped following (the user's choices, 2026-11-12). The robot holds still until Nav2's walk has stopped, says one of the lag lines (in turn) and turns to where the LiDAR last saw them, or looks back if it never saw them while walking. It never walks towards them. If their track is gone, the nearest person-shaped track within `back_range` (2 m) is taken for them and served too (a track can get a new ID behind a door; a bystander that close could be taken instead). After `follow_nudge_after` (8 s) it calls them again. It also waved then, until the first robot run (2026-11-12): sitting back to raise a paw while waiting looked odd, so that was removed (the user's choice), and the lines were shortened. **BACK** (their track within 2 m) → "Great, let's go!", GUIDE; **GAVE_UP** (after `follow_give_up`, 30 s) → "Okay, maybe next time!" through `/speak`, then RETURN (which says it goes back to the station).

> "Psst, this way!" / "Hey, follow me, not the other way round!" / "Come on, I do not bite!" / "Great, let's go!" / "Okay, maybe next time!"

### ARRIVE

Says goodbye through `/speak`. **DONE** → RETURN.

> "We have arrived at {destination}. Have a nice day! I am going back to my station."

## 6. The blackboard

The states hand information on through yasmin's blackboard. The keys are in `types.hpp`:

| Key | Type | Written by | Read by |
|---|---|---|---|
| `target_track_id` | int | WATCH | ORIENT, APPROACH, ALIGN, IDENTIFY, GREET |
| `person_confirmed` | bool | WATCH (false), ORIENT, APPROACH | ORIENT (to skip its line), APPROACH |
| `guest_name` | string | WATCH (""), IDENTIFY | GREET |
| `at_station` | bool | GO_HOME, RETURN | WATCH (to say its line only on arrival) |
| `approached` | bool | WATCH (false), APPROACH (true) | DECLINE (back to the station or not) |
| `follower_seen`, `follower_x`, `follower_y` | bool, double | GUIDE | WAIT_FOR_PERSON (where to look) |
| `guide_resumed` | bool | WAIT_FOR_PERSON (true), GUIDE (false) | GUIDE (no line when walking on) |

## 7. Special things worth knowing

**Stopping cleanly (Ctrl-C).** Once ROS shuts down, every state's loop ends at once (`rclcpp::ok()` is false) and returns an outcome, so the state machine would run from state to state for ever: in the first test it wrote 165,000 log lines in 2 seconds. So `main()` cancels the state machine on shutdown:

```cpp
rclcpp::on_shutdown([node]() {node->stop();});   // stop() calls sm_->cancel_state_machine()
```

and `run()` starts it with `(*sm_)(blackboard)`, not `sm_->execute(blackboard)`: yasmin only marks a state machine as running, which cancelling needs, when it is started with `operator()`. `main_fsm` in `guide_dog_mission` uses `execute()`.

**Nav2 goals in APPROACH.** A new goal makes Nav2 abort the previous one, and that abort arrives as a result too. So results are stored by goal ID and only the current goal's result counts:

```cpp
options.result_callback = [this](const GoalHandle::WrappedResult & result) {
    std::lock_guard<std::mutex> lock(results_mutex_);
    results_[result.goal_id] = result.code;
  };
...
const auto it = results_.find(goal_handle_->get_goal_id());
```

Leaving APPROACH always cancels the current goal first (`finish()`), so Nav2 never keeps driving while ALIGN turns.

**TF on Foxy.** `TrackWatcher` creates its `TransformListener` with only the buffer, which gives the listener a node and thread of its own. A listener on the shared node would try to add that node to a second executor, which Foxy refuses.

**Shadow mode (`watch_only`).** GO_HOME and RETURN do not move and WATCH only logs. This is rollout phase 1: leave the robot at the station for an hour and read whom it would have engaged, before it ever moves towards anyone.

**Privacy.** `speak_names` is on, so the greeting says the name. `tts_node`'s default voice (gTTS) sends each new line's text to Google, so the greeting with the name goes to Google the first time it is said for that person; `tts_node` also logs the text it speaks. `host_fsm` itself writes no names to its log, and the face node's per-frame log (names with times) is turned off in `host_mission.launch.py`. The other lines hold no personal data. `speak_names: false`, or `tts_node`'s offline voice (`engine:=espeak`), keeps names on the robot.

**The lines are templates.** `{destination}` and `{name}` in `quotes.hpp` are filled in by `fill_quote()`:

```cpp
request->text =
  fill_quote(say_name ? kGreetNamed : kGreetUnnamed, config.destination_name, name);
```

**Lines never play late.** A state with no line of its own calls `clear_announcement()`, and GREET and ARRIVE clear the waiting line before `/speak`. `tts_node` keeps one waiting line and plays it before a waiting `/speak`, so without this an old line ("Let me see if I know you") would play after the greeting.

**Only one FSM at a time.** `host_fsm` and `main_fsm` both offer `/start_mission` and both drive `/cmd_vel` and Nav2. Use `robot_host.launch.py` or `guide_dog_bringup`'s `robot.launch.py`, never both.

## 8. Changing things

| To change | Where |
|---|---|
| What the robot says | `include/guide_dog_host/quotes.hpp` (`{destination}`, `{name}` are filled in) |
| The destination's spoken name | `destination_name` in `config/host_mission.yaml` |
| The station or destination, distances, times | `config/host_mission.yaml` (rebuild the package: it is an installed copy) |
| Who gets engaged | `WatchState::qualify()` and its parameters |
| How the robot turns | `HeadingController` (shared by four states) |
| A new state | a header in `include/guide_dog_host/states/`, a source in `src/states/`, `add_executable` in `CMakeLists.txt`, and `add_state` in `HostMission::setup_state_machine()` |

Rebuild with `colcon build --packages-select guide_dog_host`; `colcon test --packages-select guide_dog_host` runs the linters (the code follows the ROS 2 style, `ament_uncrustify --reformat` fixes the layout).

## 9. Words used

| Word | Meaning |
|---|---|
| Candidate | A LiDAR track with a person's shape. Not a person until the camera says so |
| Track | One object the LiDAR tracker follows over time, with an ID and a velocity |
| Station | Where the robot waits (the start location), facing where people come from |
| Heading | A direction in the IMU's yaw frame; camera and LiDAR are compared as headings |
| Bearing | A direction relative to the robot's front (+ = left) |
| Closing speed | The part of a track's velocity towards the robot |
| Miss | How close a track's straight path would pass the robot |
| Served | A person who was greeted; never engaged again |
| Shadow mode | `watch_only`: logs only, no motion |
