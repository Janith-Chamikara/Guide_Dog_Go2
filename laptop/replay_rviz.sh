#!/usr/bin/env bash
# Replays a recorded bag through lidar_tracker on the laptop and shows it in
# RViz (rviz/tracking_kalman.rviz) with the Kalman overlay (kf_viz.py),
# looping. Nothing reaches the robot: it runs on its own DDS domain (88),
# localhost only, also in a terminal where setup.bash was sourced.
# Close the RViz window to stop everything.
#
# Usage: replay_rviz.sh [bag dir] [rate]
#   bag dir  default ~/go2_bags/walk_around_20261021_143200
#   rate     playback speed, default 1.0 (0.5: half speed)
# Needs guide_dog_tracking built for Jazzy in GUIDE_DOG_WS (default
# ~/guide-dog-go2_ws), and nav2_map_server for the map.

BAG="${1:-$HOME/go2_bags/walk_around_20261021_143200}"
RATE="${2:-1.0}"
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="${GUIDE_DOG_WS:-$HOME/guide-dog-go2_ws}"
MAP="${MAP:-$WS/src/guide_dog_navigation/maps/floor_15.yaml}"
PARAMS="$WS/src/guide_dog_tracking/config/lidar_tracker.yaml"
TRACKER="$WS/install/guide_dog_tracking/lib/guide_dog_tracking/lidar_tracker"

if [ ! -x "$TRACKER" ]; then
  echo "guide_dog_tracking is not built in $WS. Build it once:"
  echo "  source /opt/ros/jazzy/setup.bash && cd $WS && colcon build --packages-select guide_dog_tracking"
  exit 1
fi
for f in "$BAG/metadata.yaml" "$MAP" "$PARAMS" "$HERE/rviz/tracking_kalman.rviz" "$HERE/kf_viz.py"; do
  if [ ! -e "$f" ]; then echo "Missing: $f"; exit 1; fi
done

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
# Isolated from the robot: own domain, this computer only, default RMW
export ROS_DOMAIN_ID=88
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI RMW_IMPLEMENTATION
LOG="$(mktemp -d -t go2_replay.XXXXXX)"
echo "Logs: $LOG"

pids=()
# Background jobs of a script ignore Ctrl-C, so they are stopped with SIGTERM
# (then SIGKILL), also when the script is interrupted or its terminal closes.
# With SIGINT only, a bag player survived a Ctrl-C and kept publishing.
cleanup() {
  trap - EXIT INT TERM HUP
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  sleep 1
  for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done
}
trap cleanup EXIT INT TERM HUP

/opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -p yaml_filename:="$MAP" \
  -p use_sim_time:=true > "$LOG/map_server.log" 2>&1 & pids+=($!)
# base.launch.py publishes velodyne -> hesai_lidar; the bags hold it only once, at their start
/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --frame-id velodyne --child-frame-id hesai_lidar \
  --ros-args -p use_sim_time:=true > "$LOG/static_tf.log" 2>&1 & pids+=($!)
sleep 2
timeout 30 /opt/ros/jazzy/lib/nav2_util/lifecycle_bringup map_server > "$LOG/lifecycle.log" 2>&1
"$TRACKER" --ros-args --params-file "$PARAMS" -p use_sim_time:=true > "$LOG/tracker.log" 2>&1 & pids+=($!)
python3 "$HERE/kf_viz.py" --ros-args -p use_sim_time:=true > "$LOG/kf_viz.log" 2>&1 & pids+=($!)
ros2 bag play "$BAG" --clock 100 --loop --rate "$RATE" --delay 3 \
  --topics /lidar_points /tf /tf_static /amcl_pose > "$LOG/play.log" 2>&1 & pids+=($!)
rviz2 -d "$HERE/rviz/tracking_kalman.rviz" --ros-args -p use_sim_time:=true > "$LOG/rviz.log" 2>&1
