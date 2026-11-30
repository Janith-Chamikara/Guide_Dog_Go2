# Laptop side: RViz over the Ethernet cable

This folder is for watching the robot in RViz from a laptop, outside the robot:
the laptop's ROS 2 and CycloneDDS settings and the RViz configs. The laptop
needs only this folder, not the rest of the repository. Nothing here runs on
the Jetson, and this folder is not a ROS package.

In this approach the laptop and the robot are on the same network, connected
by an Ethernet cable: the laptop is 192.168.123.100 and the robot
192.168.123.18.

| File | What |
|---|---|
| `setup.bash` | Source in each terminal: ROS 2, CycloneDDS, domain 0, Ethernet only |
| `cyclonedds_laptop.xml` | CycloneDDS config, same settings as the robot's `cyclonedds_eth.xml` |
| `rviz/simple.rviz` | **Start here.** Just the map, the walls the LiDAR sees (grey), a ball per tracked object (same colour = same ID) and a green square under each candidate (person-shaped; the camera has to confirm it is a person) |
| `rviz/tracking.rviz` | The full view for debugging: also clusters by label, moving, trails, the mask, a 1 m grid around the robot |
| `rviz/lidar_tracker.rviz` | The older, smaller view: map, foreground mask, clusters, candidates |
| `rviz/tracking_kalman.rviz` | Candidates only: the map, the walls, and the Kalman overlay from `kf_viz.py` for each candidate track (standing figure in its ID colour, 99 % gate, velocity, prediction against measurement). The displays that show every track (clusters, green squares, spheres, trails) are off; tick them in Displays to see everything |
| `kf_viz.py` | Laptop-side node for the Kalman overlay: reads `/lidar_tracker/tracks`, publishes `/lidar_tracker_viz/markers`. Draws only candidates (person-shaped tracks the LiDAR proposes); `-p candidates_only:=false` draws moving tracks too and labels the rest. Its constants must match `guide_dog_tracking/config/lidar_tracker.yaml` |
| `replay_rviz.sh` | Replays a recorded bag through `lidar_tracker` on the laptop, shown in `tracking_kalman.rviz`. Isolated from the robot (see [Replaying a bag](#replaying-a-bag)) |

The robot runs ROS 2 Foxy and the laptop Jazzy. Mixing distros is not officially
supported. Standard messages (`PointCloud2`, `OccupancyGrid`, TF, `/initialpose`)
usually work between them with CycloneDDS on both sides, but this setup has not
been tested yet.

## One-time setup

```bash
# 1. CycloneDDS for ROS 2 (Jazzy ships Fast DDS by default)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

# 2. Put this laptop/ folder on the laptop (only this folder), e.g. at ~/laptop

# 3. Optional: let CycloneDDS get its 10 MB receive buffer (until reboot)
sudo sysctl -w net.core.rmem_max=10485760
```

If a firewall is on (`sudo ufw status`), allow the robot's network:
`sudo ufw allow from 192.168.123.0/24`.

## Each session

On the Jetson (ssh `unitree@192.168.123.18`):

```bash
ros2 run guide_dog_bringup start_robot.sh app:=false
ros2 launch guide_dog_tracking lidar_tracker.launch.py     # second terminal
```

On the laptop:

```bash
cd ~/laptop                                    # where you put this folder
source setup.bash
ping -c 2 192.168.123.18
ros2 topic list | grep -E "lidar_tracker|^/map$"           # robot topics visible?
ros2 topic hz /lidar_tracker/foreground                    # ~10 Hz while subscribed
rviz2 -d rviz/simple.rviz                     # or rviz/tracking.rviz for everything
```

In RViz, set the robot's pose with "2D Pose Estimate" first. The tracker then
matches each scan to the map near AMCL's pose (within 0.4 m and 5°) and shows
foreground only while that match is good; with a wrong pose, walls and pillars
would land in free space. So the click has to be roughly right; AMCL's
ellipse does not have to be small. If the Jetson log says `Foreground off:
map match: best pose on the edge of the window`, the click was too far off:
click again more carefully.

The tracker logs `Foreground on` / `Foreground off: <reason>` when that changes.

What the displays show (`tracking.rviz`; the older config has the first part):

| Display | Meaning |
|---|---|
| Tracks, spheres | One per tracked object, one colour per ID: when someone's colour changes, their ID changed. Click one with the Select tool to read `id`, `vx`, `vy`, `state` (1 confirmed, 2 coasting), `candidate`, `moving` |
| Candidates (green square) | Under each candidate track: person-shaped in most recent scans. Not a confirmed person; only the camera can say that |
| Moving (orange square, off) | Under each track that is moving |
| Track trails (off) | Where the tracks were in the last 5 s |
| 1 m grid around the robot | Moves with the robot; 6 m to each side, the range the mission will act on |
| Scan (AMCL slice, off) | The 2D scan AMCL and the map match use |
| Clusters, green | person-shaped: candidate, the camera still has to confirm |
| Clusters, orange | too low for a person at that range (chairs, tables, boxes) |
| Clusters, blue | footprint too large (> 1.0 x 0.8 m) |
| Clusters, purple | footprint too thin (< 0.15 m): edges of pillars and walls |
| Clusters, yellow | floating: lowest point above 0.8 m (on top of mapped furniture, door frames) |
| Clusters, grey | foreground too sparse to be a cluster |
| Candidates | arrow at the top of each candidate, pointing away from the robot |
| Background | everything else (all points while foreground is off) |
| Foreground mask | where foreground is possible: clear; walls and the 0.2 m around them tinted |

## Kalman overlay

To see the Kalman overlay live, also run `python3 kf_viz.py` (in a terminal
where `setup.bash` was sourced) and open `rviz/tracking_kalman.rviz`. It
publishes its `MarkerArray` on the laptop itself, so the Foxy/Jazzy marker
problem under [Do not](#do-not) does not apply.

What the Kalman overlay shows, per candidate track (a human-shaped candidate is
what the LiDAR proposes; only the camera can say it is a person):

| Mark | Meaning |
|---|---|
| Standing figure | The candidate, in its ID colour. A symbol, not its real size |
| `#3` | Track ID. When someone's number and colour change, the tracker lost them and started a new track |
| `human-shaped candidate` | Its cluster was person-shaped (footprint and height) in at least 60 % of its last 20 detections |
| `moving` | Faster than 0.3 m/s for 1 s, or moved 0.5 m within 2 s |
| `coasting` | Not seen in this scan: its position is predicted. Deleted after 1 s of coasting. The gate circle is drawn thicker |
| `0.80 m/s` | Its speed, from the Kalman filter |
| `gate 0.60 m`, circle | Where the next scan's detection has to land (99 %) to stay this track. Grows while coasting, at most 1.5 m |
| Arrow | Velocity: the tip is where it will be in 1 s |
| Orange dot, grey dot, orange line | Where the filter predicted it, where the LiDAR saw it, and the correction between them. Short line: the filter is tracking well |

### After the LiDAR: the camera checks

A human-shaped candidate is only a proposal: a coat stand can be one. In host
mode, `host_fsm` checks a candidate with the camera before it acts on it:

1. **WATCH** decides whom to look at, with the LiDAR only. A candidate counts
   only if it is **within 6 m** and has got **at least 1 m from where its
   track started**, in any direction.
   Furniture never moves, so it never counts (nor does someone who was
   already standing there, until they move). A candidate that counts is
   picked when one of these happens:
   - **It stopped close**: within 2.5 m, stopped for 1 s.
   - **It walks straight at the robot**: within 4 m, for 0.5 s. "Straight at"
     means: extend the direction it is walking now as a straight line; that
     line passes within 1 m of the robot, and it gets closer faster than
     0.3 m/s. Someone walking past also gets closer for a while, but their
     line misses the robot by more, so they are left alone.
   - **It stopped further away**: within 5 m, stopped for 2 s.

   The two stop rules only look at where they stopped, not which way they
   walked: towards the robot, away from it or sideways all count. Only the
   middle rule needs them coming towards the robot. All three work all around
   the robot, behind it too; ORIENT then turns the robot to face them. People
   the robot has just served, or who walked away during a visit, are ignored
   while their track lasts.

   If several are picked at once: the first rule above wins, then whoever
   waited longest, then the nearest.
2. **ORIENT** turns the robot to the track and asks "Is someone there?". The
   camera (YOLOv8n person boxes, InsightFace faces) has to see a person at the
   track's heading, within 10°. Then:
   - **A person, within 2.5 m**: ALIGN, IDENTIFY (face), then GREET and GUIDE,
     or DECLINE if they are not enrolled.
   - **A person further away, or more than 5 m away** (too small in the image
     to say no yet): APPROACH walks closer and the camera keeps looking.
   - **Within 5 m, in view for 3 s, no person**: not a person. Its track and
     its spot on the map go on the ignore list, and the robot goes back to
     WATCH. If the same object gets a new track ID, it stays ignored; the spot
     is forgotten once nothing has been there for 30 s.
   - **Track gone for 2 s**: back to WATCH.

The overlay shows only what the LiDAR proposes, not the camera's verdict; the
current state shows in the YASMIN viewer. Details:
[guide_dog_host/OVERVIEW.md](../guide_dog_host/OVERVIEW.md) (WATCH, ORIENT,
IgnoreList).

## Replaying a bag

`replay_rviz.sh` runs `lidar_tracker` on the laptop itself, so for this the
laptop does need `guide_dog_tracking` built for Jazzy, and `nav2_map_server`
for the map:

```bash
# Once, in a Jazzy workspace with this repository in src/
# (default ~/guide-dog-go2_ws; set GUIDE_DOG_WS for another one)
source /opt/ros/jazzy/setup.bash && cd ~/guide-dog-go2_ws && colcon build --packages-select guide_dog_tracking

./replay_rviz.sh ~/go2_bags/<bag dir>         # optional 2nd argument: rate, e.g. 0.5
```

It runs on its own DDS domain (88), on this computer only, so nothing reaches
the robot, even in a terminal where `setup.bash` was sourced. The bag loops;
close the RViz window to stop everything. Logs go to a temporary folder whose
path is printed at the start.

## Do not

- **Run the simulation, or anything else that publishes `/cmd_vel`, `/map` or
  `/tf`, in a terminal set up with `setup.bash`.** Its messages would reach the
  real robot: the robot's `cmd_vel_bridge` would drive the Go2 from simulated
  commands. Run the simulation in a fresh terminal with another domain
  (`export ROS_DOMAIN_ID=42`), or unplug the cable.
- **View `/lidar_points` (or other raw clouds) from the laptop.** It is 1.66 MB
  at 10 Hz (~133 Mbit/s), and the robot's Ethernet was measured topping out
  at ~100 Mbit/s: scans arrived seconds late and Nav2 aborted. The tracker's
  clouds are small (background ~6 Mbit/s; foreground, clusters and tracks
  almost nothing).
- **Use `MarkerArray` for anything coming from the robot.** Its message
  definition gained fields after Foxy, so Jazzy RViz cannot read Foxy
  markers. The tracker uses `PointCloud2` and `PoseArray` instead, which did not
  change.

## Troubleshooting

- `ros2 topic list` shows only `/parameter_events` and `/rosout`: check
  `echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID` (should be `rmw_cyclonedds_cpp 0`),
  run `ros2 daemon stop`, and check the cable with `ping`.
- Error about the network interface at startup: no interface has a
  192.168.123.x address (cable unplugged, or the laptop is not set to
  192.168.123.100).
- Topics listed but RViz shows nothing: the fixed frame is `map`, so AMCL must
  have a pose. Check `ros2 topic echo /tf --once` for `map` → `odom`.
