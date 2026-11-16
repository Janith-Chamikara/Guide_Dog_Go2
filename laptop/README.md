# Laptop side: RViz over the Ethernet cable

Files for the laptop that views the robot. Nothing here runs on the Jetson, and
this folder is not a ROS package.

| File | What |
|---|---|
| `setup.bash` | Source in each terminal: ROS 2, CycloneDDS, domain 0, Ethernet only |
| `cyclonedds_laptop.xml` | CycloneDDS config, same settings as the robot's `cyclonedds_eth.xml` |
| `rviz/simple.rviz` | **Start here.** Just the map, the walls the LiDAR sees (grey), a ball per tracked object (same colour = same ID) and a green square under each candidate (person-shaped; the camera has to confirm it is a person) |
| `rviz/tracking.rviz` | The full view for debugging: also clusters by label, moving, trails, the mask, a 1 m grid around the robot |
| `rviz/lidar_tracker.rviz` | The older, smaller view: map, foreground mask, clusters, candidates |

The robot runs ROS 2 Foxy and the laptop Jazzy. Mixing distros is not officially
supported. Standard messages (`PointCloud2`, `OccupancyGrid`, TF, `/initialpose`)
usually work between them with CycloneDDS on both sides, but this setup has not
been tested yet.

## One-time setup

```bash
# 1. CycloneDDS for ROS 2 (Jazzy ships Fast DDS by default)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

# 2. Copy this folder from the robot
scp -r unitree@192.168.123.18:~/unitree_ros_ws/src/laptop ~/go2_laptop

# 3. The Ethernet port needs 192.168.123.100/24 (skip if it already has it)
ip -4 addr | grep 192.168.123                  # already set?
nmcli device status                            # find the Ethernet device, e.g. enp3s0
sudo nmcli con add type ethernet ifname enp3s0 con-name go2 \
  ipv4.method manual ipv4.addresses 192.168.123.100/24
sudo nmcli con up go2

# 4. Optional: let CycloneDDS get its 10 MB receive buffer (until reboot)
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
source ~/go2_laptop/setup.bash
ping -c 2 192.168.123.18
ros2 topic list | grep -E "lidar_tracker|^/map$"           # robot topics visible?
ros2 topic hz /lidar_tracker/foreground                    # ~10 Hz while subscribed
rviz2 -d ~/go2_laptop/rviz/simple.rviz        # or tracking.rviz for everything
```

After `git pull` or a change on the robot, copy the files again to get new
configs. Copy the contents, not the folder: step 2 again would put a second
copy in `~/go2_laptop/laptop`.

```bash
scp -r 'unitree@192.168.123.18:~/unitree_ros_ws/src/laptop/*' ~/go2_laptop/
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
  192.168.123.x address (cable unplugged, or step 3 not done).
- Topics listed but RViz shows nothing: the fixed frame is `map`, so AMCL must
  have a pose. Check `ros2 topic echo /tf --once` for `map` → `odom`.
