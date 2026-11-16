# LiDAR candidate tracking: how it works and what we have done

Status on 2026-10-21. For the maths behind each step see [ALGORITHMS.md](ALGORITHMS.md); for the parameters and every measurement, [README.md](README.md); for the original plans, [`plan.new.md`](../plan.new.md) and [`plan.tracking.md`](../plan.tracking.md).

## Contents

1. [In short](#1-in-short)
2. [The big picture](#2-the-big-picture)
3. [Step by step](#3-step-by-step)
4. [What went wrong, and what we changed](#4-what-went-wrong-and-what-we-changed)
5. [Where we stand](#5-where-we-stand)
6. [What is still open](#6-what-is-still-open)
7. [Next steps](#7-next-steps)
8. [How we test](#8-how-we-test)
9. [Where things are](#9-where-things-are)
10. [Words used](#10-words-used)

## 1. In short

The robot's camera only sees about 35° to each side, so it misses people beside and behind the robot. The Hesai LiDAR on its back sees all around, 10 times a second. The node `lidar_tracker` uses it to find **candidates** (things in the room that are person-shaped and not in the map) and to **follow them over time**, with an ID, a speed and a "candidate" and "moving" flag for each.

**The LiDAR proposes, the camera confirms.** Having a person's shape does not make something a person: a coat stand or a panel can pass the same checks. So the LiDAR never calls anything a person; it only says "this is person-shaped, look here". The robot then turns so the camera can check whether the candidate really is a person (state ORIENT, planned).

No machine learning is used on the LiDAR: everything comes from the map, geometry and motion. Nothing in the mission uses the tracker yet; today it publishes topics you can view in RViz.

## 2. The big picture

Every scan goes through these steps, in about 6-7 ms on the Jetson:

```mermaid
flowchart TD
    A["Hesai scan<br/>64,000 points, 10 per second"] --> B["1. Clean up and deskew<br/>~3,000 small boxes of points"]
    B --> C["2. Where exactly am I?<br/>match the scan to the map"]
    C --> D["3. What is not in the map?<br/>~800 points left"]
    D --> E["4. Group nearby points<br/>~15 groups"]
    E --> F["5. Is a group person-shaped?<br/>~1-2 candidates"]
    F --> G["6. Follow groups over time<br/>tracks with IDs"]
```

The numbers are typical for one scan with the robot standing on floor 15.

## 3. Step by step

### Step 1: clean up the scan, and deskew it

**What:** drop points that cannot be a person: too close (< 0.4 m) or too far (> 10 m), hits on the robot's own legs and body, the floor and ceiling (keep 0.2-2.1 m above the floor). Then merge points into 10 cm boxes ("voxels"), which leaves about 3,000 instead of 64,000.

**Deskewing:** one scan takes 0.1 s, and the robot moves during it. Turning at 0.9 rad/s, it turns 5.2° in one scan, so a wall 5 m away would appear 0.45 m off. Each point carries its own time, so we move each point with the robot's position *at that time* (looked up every 10 ms).

> In a test scene turning at 0.9 rad/s with one person: with deskewing, 1.0 candidate per scan (the person); without, 3.6 (pieces of smeared walls).

### Step 2: where exactly am I? (map match)

To know what is new in the room, we compare the scan with the map, and for that we need the robot's position on the map very precisely. AMCL (the robot's localization) gives it, but typically 0.1-0.3 m and 1-3° off. That is enough to put a wall 5 m away into "free space".

So for each scan we **slide the scan over the map** a little, up to 0.4 m and 5°, and keep the position where most points land on walls (like lining up a tracing over a floor plan). That corrected position is used for this scan. Each scan starts from where the last one matched, because odometry tells us exactly how the robot moved in 0.1 s.

**The safety check:** if fewer than 30 % of the points land within 10 cm of a wall, or the best position is at the edge of the search area, we do not trust the position and switch the next step off for that scan. A wrong position would turn walls into fake candidates.

### Step 3: what is not in the map? (mask)

A point is **foreground** (maybe part of a person) only if it lands on known free floor in the map, at least 0.2 m from any wall. Walls, pillars, mapped furniture and unknown space are background. Unlike detecting motion, this also finds a person who stands still.

### Step 4: group nearby points (clusters)

Foreground points within 0.25 m of each other (from above, ignoring height) form one **cluster**. A person is usually one cluster; so is a chair.

**Cutting merged clusters.** Two people walking side by side, or a person passing close to furniture, become one cluster. Since the tracker (step 6) knows where each of them should be, such a cluster is cut between them: each point goes to the nearest track, a still piece of furniture keeps only its own footprint, and each part is measured and labelled on its own. It only cuts within 6 m, and only when one of the tracks is a candidate track or is moving, so a long piece of furniture is never chopped into person-sized pieces.

### Step 5: is it person-shaped? (shape filter)

A cluster is a **candidate** (person-shaped; not yet a person) if:

- its footprint is at most 1.0 x 0.8 m and at least 0.15 m long;
- its lowest point is at most 0.8 m up (it stands on the floor);
- its top reaches 1.2 m, or, close to the robot, as high as the LiDAR can see there. The LiDAR's top beam rises at 15°, so 2 m away it only sees about 0.9 m high. The robot's tilt counts too (it often leans 5° nose-down).

> Chairs, tables and boxes usually fail the height check ("too low"). With the robot standing, a person walking around it was a candidate in 124 of 129 scans (96 %).

### Step 6: follow over time (tracker)

Each scan gives a new set of clusters; the tracker connects them to the clusters of earlier scans, so the same object (a person walking, a chair) keeps the same **ID** and gets a **velocity**. It tracks every cluster, not only candidates. Each scan:

1. **Predict:** move each track forward by its velocity. A person at (2.0, 1.0) m walking 1 m/s is expected at (2.1, 1.0) m next scan.
2. **Score** each track-cluster pair: how far the cluster is from the prediction, compared to how sure the track is, plus small terms for different size and height. Smaller is more alike.
3. **Rule out** pairs that are too far apart.
4. **Pair them one-to-one** with the lowest total score (the Hungarian algorithm), so two clusters can never take the same track.
5. **Update** each paired track. A cluster with no track starts a new one. A track with no cluster **coasts** on its prediction for up to 1 s (someone behind a pillar), then ends.

On top of that:

- **Confirmed:** a new track is only reported after it was seen in 3 of 5 scans, so one-off noise never shows up.
- **Candidate track:** a track is a candidate when its cluster was a candidate in at least 60 % of its last 20 scans. A walking person called "too low" in one scan stays a candidate track. Whether it is a person is for the camera to say.
- **Moving:** faster than 0.3 m/s for 1 s, or moved 0.5 m within 2 s.
- **Velocity fades and is capped:** a coasting track slows down (time constant 1.5 s) and no track goes above 2 m/s, so a track that loses its person does not run off.
- **Still mode:** a track that is *not* a candidate track and has stood still for 2 s is treated as furniture. Its search area shrinks to about 0.2 m, so a person walking close past cannot drag it off. Candidate tracks never go still, so someone who stands and then walks keeps their track.

**Output for RViz:** `/lidar_tracker/tracks`, one dot per track, one colour per ID. When a colour changes, the ID changed.

## 4. What went wrong, and what we changed

| # | What we saw | Why | What we changed | Result |
|---|---|---|---|---|
| 1 | Candidates vanished as soon as the robot walked | Foreground was only on while AMCL was "sure" (spread under 3°). Walking, AMCL's spread grew to 4-6° and stayed there after stopping, although its position was only about 1° off | Replaced that check by the map match (step 2), which looks at the scan itself | Foreground stays on while walking and after stopping |
| 2 | While turning, walls smeared into fake clusters | The robot turns up to 5° during one scan, and every point was placed with the robot's position at the start | Deskewing (step 1) | 1.0 instead of 3.6 candidates per scan in a turning test |
| 3 | Walking straight, foreground dropped out in 26-44 % of scans | AMCL lagged 0.3-0.4 m behind the walking robot, at the edge of the match's search area | Each scan's match starts from the last match, not from AMCL | 0 scans out of 2,963 with foreground off, walking up to 0.9 m/s and turning up to 2 rad/s, while AMCL was up to 0.47 m off |
| 4 | No identity or speed for anyone | Each scan was handled on its own | The tracker (step 6) | One ID per person in all test scenes |
| 5 | Walking close past a chair, a person lost their ID | The chair's track took the person's points, and the person's track coasted off too fast (2.1 m/s) | Velocity fades and is capped; still mode for furniture | Test scene: 3 IDs → 1; recorded walk: 3 IDs → 2 |
| 6 | Two people side by side, or a person walking through clutter, swapped or lost IDs | Their points merged into one cluster, which only one track could take | Cut such clusters between the tracks (step 4), within 6 m and only when a candidate or moving track is involved | Test scene, two people side by side: 11-13 IDs each → 1 each; recorded walk: 2 IDs → 1 |

The fixes are standard methods, each checked the same way: first reproduce the problem in a test scene, then fix it, then rerun every scene and every recorded bag to make sure nothing else got worse.

## 5. Where we stand

**Test scenes** (made up from the floor_15 map, so we know where everyone really is):

| Scene | True person covered by a candidate track | IDs |
|---|---|---|
| One person walking a circle at 1 m/s | 99 % of scans | 1 |
| Two people walking past each other 0.8 m apart | 99 % each | 1 each |
| The circle while the robot turns at 0.9 rad/s, AMCL lagging ±0.45 m | 99 % | 1 |
| One person standing | 99 % | 1, never "moving" |
| Walking close past two chairs | 99 % | 1 (3 before still mode) |
| Walking along a row of chairs | 99 % | 1 |
| Two people side by side for ~1.3 s per pass | 99 % each | 1 each (11-13 each before the split) |
| Hidden 0.8 s, later 1.5 s | 98 % | same ID after 0.8 s, new ID after 1.5 s, as designed |

**Recorded bags** (2026-10-21, replayed offline):

| Bag | Robot | Result |
|---|---|---|
| `follow` | Walked 20 m with turns | The person following kept **one ID for 67 s** |
| `walk_around` | Standing | The person walking around kept **one ID for the whole 59 s** (3 IDs at first, 2 with still mode, 1 with the split). A still person-sized object ~2.9 m behind the robot is also a candidate track |
| `hide` | Standing | Hidden 3-5 s, then a new ID each time (as designed) |
| `empty` | Walked 19 m | 20 false candidate tracks, all furniture 7-11 m away; within 6 m, only 2 scans |

In all four bags, the map match worked in every scan.

## 6. What is still open

- **Merged before we saw them:** cutting needs the tracks first. People who were already merged when the robot first saw them (arriving together, someone standing against a cabinet) stay one cluster, and dense groups stay hard.
- **Far furniture becomes a candidate:** person-sized objects 7-11 m away pass the checks. Within 6 m it almost never happened. For now, only use candidate tracks within 6 m; later, learn the room's furniture (section 7).
- **Hidden more than 1 s gives a new ID:** keeping the ID needs "re-identification" (the same height and place where someone disappeared).
- **Moving is decided per track:** while the robot walked, far furniture was flagged moving in 6 % of scans (never within 6 m). LV-DOT adds a point-by-point check; not needed yet.
- **A person within 0.2 m of a wall** is hidden by the wall margin.
- **Not recorded yet:** `approach`, `crossing` (two people), `patrol_people`, `chairs`.

## 7. Next steps

1. **Record the remaining bags**, `crossing` first.
2. **Learn the room's furniture:** a saved layer from an empty walk-through, plus a "not a person" list for what the camera rejected.
3. **`/tracked_objects`** message for the mission, then the mission changes: turn to a LiDAR candidate so the camera can look, and check that the guided person is still following.

## 8. How we test

The test tools live outside the git repository, in `~/unitree_ros_ws/tools/lidar_tracker/` (see its README):

| Tool | What it does |
|---|---|
| `record_bag.sh` | Records the robot's LiDAR, TF and AMCL into `~/bags` |
| `check_bag.py` | Checks a recording: no gaps, AMCL had a pose, how the robot moved |
| `replay_bag.sh` | Plays a recording through the tracker, offline, on a separate network domain so nothing reaches the robot |
| `run_sim.sh` | Makes up a scene from the floor_15 map (walking people, chairs, a turning robot, AMCL errors) and knows where everyone really is |
| `watch_candidates.py` | Live monitor: what the tracker found in each scan |
| `candidate_tracks.py` | Candidate tracks of a recorded bag, relative to the robot |
| `analyze_run.py`, `analyze_tracks.py` | Summaries: foreground on or off, candidates, IDs, switches, false candidate tracks |

Example: replay a recording and get the summary.

```bash
cd ~/unitree_ros_ws
tools/lidar_tracker/replay_bag.sh ~/bags/follow_20261021_144301 ~/tracker_runs/follow
```

## 9. Where things are

| Part | File |
|---|---|
| The node (wires the steps, topics, logs) | `src/lidar_tracker.cpp` |
| Step 1, clean up and deskew | `src/cloud_preprocessor.cpp` |
| Step 2, map match | `src/map_matcher.cpp` |
| Step 3, mask | `src/map_mask.cpp` |
| Step 4, clusters | `src/clusterer.cpp` |
| Cutting merged clusters | `src/cluster_splitter.cpp` |
| Step 5, shape filter | `src/shape_filter.cpp` |
| Step 6, tracker | `src/tracker.cpp` |
| Shared data (settings, clusters, tracks) | `include/guide_dog_tracking/types.hpp` |
| Settings, with why each value was chosen | `config/lidar_tracker.yaml` |
| Start it | `ros2 launch guide_dog_tracking lidar_tracker.launch.py` |

## 10. Words used

| Word | Meaning |
|---|---|
| AMCL | The robot's localization: where it is on the map |
| Odometry (`odom`) | The robot's own sense of how it moved; smooth, but drifts slowly |
| Deskewing | Placing each point with the robot's position at the moment it was measured |
| Map match | Sliding the scan over the map to correct AMCL's position for that scan |
| Foreground | Points in free floor space, away from walls: possibly part of a person |
| Cluster | A group of foreground points close together |
| Candidate | A cluster that is person-shaped in one scan; the camera has to confirm it is a person |
| Track | One object followed over many scans, with an ID |
| Candidate track | A track whose cluster was a candidate in most of its recent scans |
| Person | Only what the camera has confirmed (planned, state ORIENT); the LiDAR alone never decides this |
| Coasting | Keeping a track alive on its prediction for a short time, without a detection |
| Still mode | Furniture-like tracks that cannot be dragged off by a passing person |
| Bag | A recording of the robot's topics, replayed later as if live |
