#include "guide_dog_host/track_watcher.hpp"

#include <tf2/exceptions.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace
{
// A track ID not in a message for this long is forgotten (the tracker keeps
// a track at most 3 s without a detection, and never reuses an ID)
constexpr double kForgetSec = 5.0;

double wrap_angle(double a) {return std::remainder(a, 2.0 * M_PI);}

// Planar part of a transform from TF
bool lookup_planar(
  const tf2_ros::Buffer & buffer, const std::string & target, const std::string & source,
  RobotPose & out)
{
  geometry_msgs::msg::TransformStamped t;
  try {
    t = buffer.lookupTransform(target, source, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }
  const auto & q = t.transform.rotation;
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  out.x = t.transform.translation.x;
  out.y = t.transform.translation.y;
  out.yaw = yaw;
  return true;
}

float read_float(const sensor_msgs::msg::PointCloud2 & msg, std::size_t point, int offset)
{
  float v;
  std::memcpy(&v, &msg.data[point * msg.point_step + offset], sizeof(v));
  return v;
}
}  // namespace

TrackWatcher::TrackWatcher(const rclcpp::Node::SharedPtr & node, double slow_speed)
: node_(node), slow_speed_(slow_speed)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  // Its own node and thread: on Foxy a listener on this node would try to add
  // the node to a second executor
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/lidar_tracker/tracks", 10,
    std::bind(&TrackWatcher::on_tracks, this, std::placeholders::_1));
}

void TrackWatcher::on_tracks(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::map<std::string, int> offsets;
  for (const auto & f : msg->fields) {
    if (f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      offsets[f.name] = static_cast<int>(f.offset);
    }
  }
  // Trackers built before 2026-11-03 call the candidate flag "person"
  if (!offsets.count("candidate") && offsets.count("person")) {
    offsets["candidate"] = offsets["person"];
  }
  for (const char * name : {"x", "y", "id", "vx", "vy", "state", "candidate", "moving"}) {
    if (!offsets.count(name)) {
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 10000,
        "/lidar_tracker/tracks has no float32 field '%s'", name);
      return;
    }
  }

  const std::size_t n = static_cast<std::size_t>(msg->width) * msg->height;
  std::vector<LidarTrack> tracks(n);
  for (std::size_t i = 0; i < n; ++i) {
    LidarTrack & t = tracks[i];
    t.id = static_cast<std::uint32_t>(read_float(*msg, i, offsets["id"]));
    t.x = read_float(*msg, i, offsets["x"]);
    t.y = read_float(*msg, i, offsets["y"]);
    t.vx = read_float(*msg, i, offsets["vx"]);
    t.vy = read_float(*msg, i, offsets["vy"]);
    t.coasting = read_float(*msg, i, offsets["state"]) > 1.5f;
    t.candidate = read_float(*msg, i, offsets["candidate"]) > 0.5f;
    t.moving = read_float(*msg, i, offsets["moving"]) > 0.5f;
  }
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();

  std::lock_guard<std::mutex> lock(mutex_);
  for (const LidarTrack & t : tracks) {
    auto it = history_.find(t.id);
    if (it == history_.end()) {
      TrackHistory h;
      h.first_x = t.x;
      h.first_y = t.y;
      h.first_stamp = stamp;
      it = history_.emplace(t.id, h).first;
    }
    TrackHistory & h = it->second;
    h.travelled = std::max(h.travelled, std::hypot(t.x - h.first_x, t.y - h.first_y));
    if (std::hypot(t.vx, t.vy) < slow_speed_) {
      if (h.slow_since < 0.0) {
        h.slow_since = stamp;
      }
    } else {
      h.slow_since = -1.0;
    }
    h.last_stamp = stamp;
  }
  for (auto it = history_.begin(); it != history_.end(); ) {
    it = stamp - it->second.last_stamp > kForgetSec ? history_.erase(it) : std::next(it);
  }
  latest_ = std::move(tracks);
  latest_stamp_ = stamp;
  received_ = node_->now();
}

bool TrackWatcher::robot_poses(RobotPose & in_odom, RobotPose & in_map) const
{
  if (!lookup_planar(*tf_buffer_, "odom", "base_link", in_odom) ||
    !lookup_planar(*tf_buffer_, "map", "base_link", in_map))
  {
    return false;
  }
  return true;
}

bool TrackWatcher::snapshot(std::vector<HostTrack> & tracks, RobotPose & robot)
{
  tracks.clear();
  RobotPose odom;
  if (!robot_poses(odom, robot)) {
    return false;
  }
  // map from odom, planar: the robot's pose in map and in odom give it
  // (AMCL's own map -> odom also carries base_link's tilt)
  const double turn = wrap_angle(robot.yaw - odom.yaw);
  const double c = std::cos(turn);
  const double s = std::sin(turn);
  const auto to_map = [&](double x, double y, double & mx, double & my) {
      const double dx = x - odom.x;
      const double dy = y - odom.y;
      mx = robot.x + c * dx - s * dy;
      my = robot.y + s * dx + c * dy;
    };

  std::lock_guard<std::mutex> lock(mutex_);
  if (latest_stamp_ < 0.0) {
    return false;
  }
  for (const LidarTrack & t : latest_) {
    const auto h = history_.find(t.id);
    if (h == history_.end()) {
      continue;
    }
    HostTrack out;
    out.id = t.id;
    out.candidate = t.candidate;
    out.moving = t.moving;
    out.coasting = t.coasting;
    to_map(t.x, t.y, out.map_x, out.map_y);
    to_map(h->second.first_x, h->second.first_y, out.first_map_x, out.first_map_y);
    const double dx = t.x - odom.x;
    const double dy = t.y - odom.y;
    out.range = std::hypot(dx, dy);
    out.bearing = wrap_angle(std::atan2(dy, dx) - odom.yaw);
    out.speed = std::hypot(t.vx, t.vy);
    if (out.range > 1e-3) {
      out.closing_speed = -(t.vx * dx + t.vy * dy) / out.range;
    }
    out.sideways_speed = std::sqrt(
      std::max(0.0, out.speed * out.speed - out.closing_speed * out.closing_speed));
    out.travelled = h->second.travelled;
    out.age = latest_stamp_ - h->second.first_stamp;
    out.slow_for = h->second.slow_since < 0.0 ? 0.0 : latest_stamp_ - h->second.slow_since;
    tracks.push_back(out);
  }
  return true;
}

bool TrackWatcher::find(std::uint32_t id, HostTrack & track, RobotPose & robot)
{
  std::vector<HostTrack> tracks;
  if (!snapshot(tracks, robot)) {
    return false;
  }
  for (const HostTrack & t : tracks) {
    if (t.id == id) {
      track = t;
      return true;
    }
  }
  return false;
}

double TrackWatcher::age() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (latest_stamp_ < 0.0) {
    return 1e9;
  }
  return (node_->now() - received_).seconds();
}
