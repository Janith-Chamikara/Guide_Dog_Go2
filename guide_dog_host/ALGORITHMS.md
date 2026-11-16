# The maths and algorithms in host mode

Status on 2026-11-05. Each section gives the problem, the method with its equations, the values we use, and where it is in the code. For the plain-language story see [OVERVIEW.md](OVERVIEW.md); for the behaviour at the station and the robot runs, [STATION.md](STATION.md); for the LiDAR tracker underneath (Kalman filter, Hungarian assignment, map match), the tracker's own [ALGORITHMS.md](../guide_dog_tracking/ALGORITHMS.md).

Notation: positions in metres, angles in radians unless written in degrees, $t$ is time in seconds. $\mathrm{wrap}(a)$ brings an angle into $(-\pi, \pi]$ (`std::remainder(a, 2π)`). $R(\theta)$ is the 2D rotation by $\theta$. Values in `code font` are parameters in `config/host_mission.yaml`.

## Contents

| # | Part | Methods | Tested |
|---|---|---|---|
| 1 | [Where things are](#1-where-things-are) | Planar poses, the planar part of `map → odom` | On the robot |
| 2 | [A track seen from the robot](#2-a-track-seen-from-the-robot) | Range, bearing, closing and sideways speed | On the robot |
| 3 | [Distance walked, time standing](#3-distance-walked-time-standing) | Furthest distance from the first position, timers | Synthetic scenes, robot |
| 4 | [Who to engage](#4-who-to-engage) | Three rules, the miss distance of a straight path, a lexicographic queue | Synthetic scenes, robot |
| 5 | [Camera and LiDAR agree](#5-camera-and-lidar-agree) | Pinhole bearing, headings in the IMU frame, latency compensation | Robot: 2 of 3 |
| 6 | [Turning in place](#6-turning-in-place) | Hysteresis turn, error-sized pulses, settling | Robot (ORIENT, ALIGN) |
| 7 | [Walking to someone](#7-walking-to-someone) | Goal short of the person, re-targeting, leave rules | Robot, once (2026-11-05) |
| 8 | [The ignore list](#8-the-ignore-list) | ID set, object spots with an entry test | Robot (served IDs, one rejected object) |
| 9 | [Small pieces](#9-small-pieces) | Yaw to quaternion, angle wrapping, IMU yaw history | |

## 1. Where things are

`src/track_watcher.cpp` (`TrackWatcher::snapshot`)

The tracker gives every track in `odom`; the station, the destination and the ignore list are in `map`. From TF we take two planar poses of the robot (`base_link`), its position and yaw only:

$$
(t_o, \psi_o) \text{ in } \texttt{odom}, \qquad (t_m, \psi_m) \text{ in } \texttt{map}
$$

A point in `odom` is moved to `map` by going through the robot:

$$
p^{map} = R(\psi_m - \psi_o)\,\bigl(p^{odom} - t_o\bigr) + t_m
$$

**Why not AMCL's `map → odom` as it is:** AMCL puts `base_link` level at height 0 in `map`, so its `map → odom` also carries the inverse of the robot's height and tilt. The tracker found the same; only the planar part (position and yaw) is used (tracker ALGORITHMS.md, section 3).

## 2. A track seen from the robot

`src/track_watcher.cpp`

For a track at $p$ with velocity $v$ (both in `odom`, $v$ from the tracker's Kalman filter), relative to the robot:

$$
d = p - t_o, \qquad r = \lVert d \rVert, \qquad \beta = \mathrm{wrap}\bigl(\operatorname{atan2}(d_y, d_x) - \psi_o\bigr)
$$

$r$ is the range, $\beta$ the bearing (0 straight ahead, positive to the left, $\pm\pi$ behind). The track's own velocity splits into a part towards the robot and the rest:

$$
v_r = -\frac{v \cdot d}{r} \quad \text{(closing speed, positive when coming closer)}, \qquad
v_t = \sqrt{\max\bigl(0,\ \lVert v\rVert^2 - v_r^2\bigr)} \quad \text{(sideways)}
$$

$v$ is the person's own velocity, not relative to the robot. So while the robot walks towards someone (APPROACH), they do not count as "coming closer", and "walking away" (section 7) means they really walk away.

## 3. Distance walked, time standing

`src/track_watcher.cpp` (`TrackWatcher::on_tracks`)

**Distance walked.** For each track ID, the position where it was first seen, $p_0$, and the furthest it has been from it:

$$
s = \max_{k} \bigl\lVert p_k - p_0 \bigr\rVert
$$

Not the path length $\sum_k \lVert p_k - p_{k-1}\rVert$: a static object's track jitters by 0.03-0.07 m per scan (tracker README), which over a minute sums to metres. The furthest distance stays small: two static objects in the bag `walk_around` stayed within 0.39 m and 0.41 m of where they were first seen over 30-59 s (measured on their cluster centres, which jitter more than the tracks). The people WATCH engaged on the robot had walked 1.0-8.5 m.

**Time standing.** $t_s$ is the first scan since which the track has been slower than `stop_speed` (0.3 m/s) without a break; the time standing is

$$
T_{slow}(t) = \begin{cases} t - t_s & \lVert v \rVert < v_{stop} \text{ since } t_s \\ 0 & \text{otherwise} \end{cases}
$$

Both use the clouds' stamps, so they do not depend on when WATCH looks.

## 4. Who to engage

`src/states/watch_state.cpp` (`WatchState::qualify`)

**Who is considered.** A track is considered only if it is a candidate (person-shaped), $r \le 6$ (`engage_range`), $s \ge 1$ (`min_travel`), and it is not on the ignore list (section 8). Then one of three rules, checked in this order:

| Rule | Condition |
|---|---|
| 1 Walked up and stopped | $r \le 2.5$ and $T_{slow} \ge 1$ |
| 2 Coming towards the robot | "coming" for at least 0.5 s, and $r \le 4$ |
| 3 Stopped further away | $r \le 5$ and $T_{slow} \ge 2$ |

**"Coming": does their path lead to the robot?** Extend the person's walking direction into a straight line, $q(\tau) = d + v\tau$ (relative to the robot). How close that line passes the robot is the miss distance

$$
m = \min_\tau \lVert d + v\tau \rVert = \frac{\lvert d \times v \rvert}{\lVert v \rVert}, \qquad d \times v = d_x v_y - d_y v_x
$$

With $\alpha$ the angle between $d$ and $v$, $\lvert d \times v\rvert = r\,\lVert v\rVert \sin\alpha$ and $v_t = \lVert v\rVert \sin\alpha$, so

$$
m = \frac{r\,v_t}{\lVert v \rVert}
$$

which is what the code computes from section 2. A track is coming when $v_r > 0.3$ (`approach_speed`) and $m \le 1.0$ (`approach_miss`).

**Worked example (synthetic scene `passby`).** Someone walks a straight line past the robot; at the start of a pass: $r = 2.81$, $\lVert v\rVert = 0.80$, $v_r = 0.44$, $v_t = 0.67$.

- The first test, "closing faster than half the sideways speed", $v_r \ge 0.5\,v_t$: $0.44 \ge 0.34$, so it engaged them, every pass.
- The miss distance: $m = 2.81 \times 0.67 / 0.80 = 2.35$ m $> 1$: walking past, not engaged.
- Someone walking straight at the robot has $v_t \approx 0$, so $m \approx 0$.

**The queue.** Every qualifying track keeps the time $t_q$ when it first qualified (forgotten when it stops qualifying). The one served is the smallest key, compared element by element:

$$
\bigl(\text{rule},\ t_q,\ r\bigr)
$$

so rule 1 before 2 before 3; at the same rule, whoever has waited longest; then the nearest.

## 5. Camera and LiDAR agree

`src/person_camera.cpp`, `src/states/orient_state.cpp`, `src/states/approach_state.cpp`

The question: is the person the camera sees the same as the LiDAR track the robot turned to?

**Camera bearing.** A detection gives the box centre as an offset $o \in [-1, 1]$ of the image half-width (positive = right). For a pinhole camera with focal length $f_x$ and image width $W$, the angle off the optical axis is $\arctan\bigl(o \cdot \tfrac{W/2}{f_x}\bigr)$. The RealSense colour stream is $W = 1280$, $f_x \approx 912$, so $\tfrac{W/2}{f_x} = 640/912 = 0.70$ (35° each side). Right of centre is clockwise, a negative bearing:

$$
\beta_c = -\arctan(0.70\,o)
$$

**Why headings.** A detection arrives 0.2-0.45 s after its frame was taken. Turning at 0.8 rad/s, the robot turns 9-21° in that time, more than the 10° we allow. So both are turned into **headings in the IMU yaw frame** (`/sportmodestate`):

$$
h_c = \psi_{imu}(t_f) + \beta_c, \qquad h_l = \psi_{imu}(t_{now}) + \beta
$$

$t_f$ is the image's capture stamp, and $\psi_{imu}(t)$ is the yaw the robot had then (section 9). The camera's heading uses the yaw when the frame was taken, the LiDAR's the yaw now, so the robot's turn in between cancels out. (The code assumes the camera looks along the robot's forward axis, like the LiDAR's bearing. A mounting offset would show up as a constant difference between $h_c$ and $h_l$, which the 10° tolerance has to absorb; it has not been measured.)

**The test.** The camera confirms the track when the newest detection is at most 0.6 s old and

$$
\bigl\lvert \mathrm{wrap}(h_c - h_l) \bigr\rvert \le 10° \quad (\texttt{camera\_match\_deg})
$$

Every name counts as a person ("Person", "Unknown", an enrolled name). ALIGN and IDENTIFY allow $1.5 \times 10° = 15°$, since they also follow a person who shifts.

**In view, facing, trusted.** The track is in the image when $\lvert\beta\rvert \le 30°$ (`camera_half_fov_deg`, the camera sees 35°); the robot faces it when $\lvert\beta\rvert \le 15°$. A "no person" counts only within $r \le 5$ (`camera_trust_range`): if the track has been in view for 3 s (`confirm_time`) and the camera has not confirmed it, it is not a person. Further away the person may just be too small in the image, so the robot walks closer (APPROACH) and keeps checking.

## 6. Turning in place

`src/heading_controller.cpp` (the ALIGN controller from `guide_dog_mission`)

The Go2 does not follow small turn rates: in a turn test through `cmd_vel_bridge` (2026-10-09), 0.4-0.5 rad/s nudged it a few degrees and stopped, 0.6 gave ~0.25 rad/s, 0.8 gave ~0.6 rad/s, starting ~0.35 s after the command and coasting 0-10° after it. So the controller has four modes, one step every 20 ms. With the target heading $h^*$ and the IMU yaw $\psi$:

$$
e = \mathrm{wrap}(h^* - \psi)
$$

| Mode | When | Command $\omega$ (rad/s) |
|---|---|---|
| Turn | $\lvert e\rvert > 15°$, and while turning until $\lvert e\rvert \le 12°$ (hysteresis) | $\mathrm{sign}(e)\,\mathrm{clamp}\bigl(1.5\lvert e\rvert,\ 0.6,\ 0.8\bigr)$ |
| Settle | for 0.8 s after a turn or a pulse, and while $\lvert\dot\psi\rvert > 0.2$ | 0 |
| Pulse | settled and $\lvert e\rvert >$ tolerance | $0.8\,\mathrm{sign}(e)$ for $T$ seconds, then settle |
| Hold | settled and $\lvert e\rvert \le$ tolerance | 0: done |

The pulse length comes from the turn test, where an 0.8 rad/s pulse turned about $14.6°/\mathrm{s} \times (T - 0.21\,\mathrm{s})$:

$$
T = \mathrm{clamp}\!\left(0.21 + \frac{\lvert e\rvert_{deg}}{14.6},\ 0.35,\ 1.0\right)\ \mathrm{s}
$$

For example, 8° off gives $T = 0.21 + 0.55 = 0.76$ s. The measured turn rate is $\dot\psi = \mathrm{wrap}\bigl(\psi(t) - \psi(t - 0.1)\bigr)/0.1$. Tolerance: 10° in ORIENT, 5° in ALIGN and IDENTIFY.

On the robot (run 3): from +106° to +32° in about 3 s (turn mode), then pulses; ALIGN centred the person in 7.1 s.

## 7. Walking to someone

`src/states/approach_state.cpp`

**The goal.** With the person at $p$ and the robot at $c$ (both in `map`):

$$
u = \frac{p - c}{\lVert p - c \rVert}, \qquad g = p - d_s\,u, \qquad \psi_g = \operatorname{atan2}(u_y, u_x)
$$

$d_s = 2.0$ (`approach_stop`): a point 2 m short of the person on the line from the robot, facing them. Nav2 plans the path there.

**Following a person who shifts.** The goal is sent again when the person has moved since the last goal and enough time has passed, or when the last goal ended:

$$
\lVert p - p_{sent} \rVert \ge 0.5 \ (\texttt{retarget\_distance}) \quad\text{and}\quad t - t_{sent} \ge 1\ \mathrm{s}\ (\texttt{retarget\_period})
$$

A new goal makes Nav2 abort the previous one, and that abort also arrives as a result. So results are kept by goal ID and only the current goal's counts.

**Stopping and giving up.**

| | Condition |
|---|---|
| There | $r \le d_s + 0.5$; once there, it stays there up to $r \le d_s + 1.0$ (hysteresis, so a small step back does not start a new goal) |
| Too far from the station | $\lVert g - s \rVert > 5$ (`max_leave`), with $s$ the station: never goes there |
| Walking away | $v_r < -0.3$ (`leave_speed`) for 3 s (`leave_time`): never follows |
| Lost | no track for 2 s (`lost_time`), or Nav2 failed twice |
| Timeout | 40 s (`approach_timeout`) |

## 8. The ignore list

`src/ignore_list.cpp`

**IDs.** A set of track IDs (served, walked away, could not be faced, rejected by the camera), each dropped when its track ends.

**Rejected objects.** When the camera says a track is not a person, the robot keeps its map position $o$. A later track with first-seen position $f$ (section 3, in `map`) and current position $p$ matches it if

$$
\lVert f - o \rVert \le R \quad\text{and}\quad \lVert p - o \rVert \le R, \qquad R = 0.6 \ (\texttt{ignore\_radius})
$$

that is: it appeared inside the spot and is still there. That is the same object after its track restarted with a new ID. A person who walks to the spot started outside it, so $\lVert f - o\rVert > R$ and they are checked as usual. The entry is dropped once no track has been within $R$ of $o$ for 30 s (`object_gone_time`): the object was moved away. There is no other timer.

## 9. Small pieces

**Yaw to quaternion** (station, destination and APPROACH goals): a rotation by $\psi$ about the vertical axis,

$$
q = \bigl(0,\ 0,\ \sin\tfrac{\psi}{2},\ \cos\tfrac{\psi}{2}\bigr)
$$

**Angle wrapping.** Every difference of angles goes through $\mathrm{wrap}$, so 350° and −10° are the same direction and the shortest turn is taken.

**IMU yaw at a past time.** `HeadingController` keeps the last 2 s of `/sportmodestate` yaw, keyed by the time each message arrived (the Go2's own clock is about 11 minutes off the Jetson's). $\psi_{imu}(t)$ is the newest sample received at or before $t$ (or the oldest one, if $t$ is older than the history).
