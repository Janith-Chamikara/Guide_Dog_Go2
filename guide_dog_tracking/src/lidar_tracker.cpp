// LiDAR tracker (plan.new.md, section 3): 360 deg person candidates for the
// camera to confirm. The LiDAR only says what has a person's shape; whether
// it is a person is the camera's call.
//
// Steps:
//   1. CloudPreprocessor: crop, move to odom with the robot pose at each
//      point's time (deskewing), height band, voxel grid
//   2. MapMatcher + MapMask: AMCL's pose is corrected for each scan by
//      matching it to the map; then points on free map space away from
//      walls are foreground (people, furniture the map does not have, open
//      doors). Only while the scan matches the map: with a wrong pose, walls
//      and pillars land in free space.
//   3. Clusterer: foreground points grouped into columns
//   3b. ClusterSplitter: clusters that two or more tracks claim (people side
//      by side, a person against furniture) are cut between them
//   4. ShapeFilter: clusters with a person's shape are candidates
//      (footprint, and tall enough for what the LiDAR sees at that range)
//   5. Tracker: every cluster followed over scans with an ID and velocity;
//      a track is a candidate by a vote over its labels
//      (src/plan.tracking.md)
// Tracking runs in odom, which is continuous; map is only used for the mask
// lookup and the map match, through the latest map -> odom from AMCL.
//
// Outputs for RViz on the laptop (src/laptop), built only while subscribed:
//   ~/foreground  PointCloud2 in odom
//   ~/background  PointCloud2 in odom (every point while foreground is off)
//   ~/clusters    PointCloud2 in odom, rgb: candidate green, too low orange,
//                 too large blue, too small purple, floating yellow,
//                 unclustered grey
//   ~/candidates  PoseArray in odom: top of each candidate, pointing away
//                 from the robot
//   ~/tracks      PointCloud2 in odom: one point per confirmed or coasting
//                 track (x y z=top, rgb by ID, id, vx, vy, state,
//                 candidate, moving)
//   ~/mask        OccupancyGrid in map, latched: foreground-eligible 0,
//                 inflation 50, walls 100, unknown -1
// Not MarkerArray: visualization_msgs/Marker gained fields after Foxy, so
// the laptop's Jazzy RViz cannot read Foxy markers.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/buffer_interface.h>
#include <tf2_ros/transform_listener.h>

#include "guide_dog_tracking/cloud_preprocessor.hpp"
#include "guide_dog_tracking/cluster_splitter.hpp"
#include "guide_dog_tracking/clusterer.hpp"
#include "guide_dog_tracking/map_mask.hpp"
#include "guide_dog_tracking/map_matcher.hpp"
#include "guide_dog_tracking/shape_filter.hpp"
#include "guide_dog_tracking/tracker.hpp"
#include "guide_dog_tracking/types.hpp"

using namespace std::chrono_literals;

static constexpr std::uint32_t kUnclusteredColor = 0x909090;
// Point times further than this after the stamp are not on its clock (s)
static constexpr double kMaxScanDuration = 0.5;

static std::uint32_t labelColor(ClusterLabel label)
{
  switch (label) {
    case ClusterLabel::kCandidate:
      return 0x30e030;
    case ClusterLabel::kTooLow:
      return 0xff9020;
    case ClusterLabel::kTooLarge:
      return 0x4080ff;
    case ClusterLabel::kTooSmall:
      return 0xc050ff;
    case ClusterLabel::kFloating:
      return 0xffe040;
  }
  return kUnclusteredColor;
}

// x, y and yaw of a transform: the part a 2D map can use
static tf2::Transform planar(const tf2::Transform & t)
{
  double roll;
  double pitch;
  double yaw;
  t.getBasis().getRPY(roll, pitch, yaw);
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(t.getOrigin().x(), t.getOrigin().y(), 0.0));
}

static double yawOf(const tf2::Transform & t)
{
  double roll;
  double pitch;
  double yaw;
  t.getBasis().getRPY(roll, pitch, yaw);
  return yaw;
}

// How far apart two planar map -> odom transforms put the robot (m, rad)
static void poseDifference(
  const tf2::Transform & a, const tf2::Transform & b, const tf2::Transform & odom_from_base,
  double & shift, double & turn)
{
  const tf2::Transform base = planar(odom_from_base);
  const tf2::Transform pa = a * base;
  const tf2::Transform pb = b * base;
  shift = std::hypot(
    pa.getOrigin().x() - pb.getOrigin().x(), pa.getOrigin().y() - pb.getOrigin().y());
  turn = std::abs(std::remainder(yawOf(pa) - yawOf(pb), 2.0 * M_PI));
}

static std::array<double, 3> declareVector3(
  rclcpp::Node & node, const std::string & name, const std::array<double, 3> & default_value)
{
  const auto v = node.declare_parameter<std::vector<double>>(
    name, std::vector<double>(default_value.begin(), default_value.end()));
  if (v.size() != 3) {
    throw std::invalid_argument(name + " must have 3 values [x, y, z]");
  }
  return {{v[0], v[1], v[2]}};
}

static PreprocessorConfig declarePreprocessorConfig(rclcpp::Node & node)
{
  PreprocessorConfig c;
  c.min_range = node.declare_parameter<double>("min_range", c.min_range);
  c.max_range = node.declare_parameter<double>("max_range", c.max_range);
  c.min_height = node.declare_parameter<double>("min_height", c.min_height);
  c.max_height = node.declare_parameter<double>("max_height", c.max_height);
  c.body_min = declareVector3(node, "body_box_min", c.body_min);
  c.body_max = declareVector3(node, "body_box_max", c.body_max);
  c.voxel_size = node.declare_parameter<double>("voxel_size", c.voxel_size);
  return c;
}

static MapMatcherConfig declareMapMatcherConfig(rclcpp::Node & node)
{
  MapMatcherConfig c;
  c.match_distance = node.declare_parameter<double>("match_distance", c.match_distance);
  c.window_xy = node.declare_parameter<double>("match_window_xy", c.window_xy);
  c.window_yaw_deg = node.declare_parameter<double>("match_window_yaw_deg", c.window_yaw_deg);
  const std::int64_t min_points = node.declare_parameter<std::int64_t>(
    "match_min_points", static_cast<std::int64_t>(c.min_points));
  c.min_points = static_cast<std::size_t>(std::max<std::int64_t>(0, min_points));
  c.min_hit_fraction =
    node.declare_parameter<double>("match_min_hit_fraction", c.min_hit_fraction);
  return c;
}

static ClustererConfig declareClustererConfig(rclcpp::Node & node)
{
  ClustererConfig c;
  c.tolerance = node.declare_parameter<double>("cluster_tolerance", c.tolerance);
  const std::int64_t min_points = node.declare_parameter<std::int64_t>(
    "cluster_min_points", static_cast<std::int64_t>(c.min_points));
  c.min_points = static_cast<std::size_t>(std::max<std::int64_t>(0, min_points));
  return c;
}

static SplitterConfig declareSplitterConfig(rclcpp::Node & node)
{
  SplitterConfig c;
  c.enabled = node.declare_parameter<bool>("split_merged", c.enabled);
  const std::int64_t claim_points = node.declare_parameter<std::int64_t>(
    "split_claim_points", static_cast<std::int64_t>(c.claim_points));
  c.claim_points = static_cast<std::size_t>(std::max<std::int64_t>(1, claim_points));
  c.margin = node.declare_parameter<double>("split_margin", c.margin);
  c.min_separation = node.declare_parameter<double>("split_min_separation", c.min_separation);
  c.extra_length = node.declare_parameter<double>("split_extra_length", c.extra_length);
  c.max_range = node.declare_parameter<double>("split_max_range", c.max_range);
  return c;
}

static ShapeFilterConfig declareShapeFilterConfig(rclcpp::Node & node)
{
  ShapeFilterConfig c;
  c.min_top_height = node.declare_parameter<double>("shape_min_top_height", c.min_top_height);
  c.max_length = node.declare_parameter<double>("shape_max_length", c.max_length);
  c.max_width = node.declare_parameter<double>("shape_max_width", c.max_width);
  c.min_length = node.declare_parameter<double>("shape_min_length", c.min_length);
  c.max_bottom_height =
    node.declare_parameter<double>("shape_max_bottom_height", c.max_bottom_height);
  c.upper_fov_deg = node.declare_parameter<double>("lidar_upper_fov_deg", c.upper_fov_deg);
  c.fov_margin_deg = node.declare_parameter<double>("lidar_fov_margin_deg", c.fov_margin_deg);
  return c;
}

static TrackerConfig declareTrackerConfig(rclcpp::Node & node)
{
  TrackerConfig c;
  c.gate = node.declare_parameter<double>("track_gate", c.gate);
  c.max_distance = node.declare_parameter<double>("track_max_distance", c.max_distance);
  c.position_noise = node.declare_parameter<double>("track_position_noise", c.position_noise);
  c.accel_noise = node.declare_parameter<double>("track_accel_noise", c.accel_noise);
  c.initial_speed_std =
    node.declare_parameter<double>("track_initial_speed_std", c.initial_speed_std);
  c.velocity_decay_time =
    node.declare_parameter<double>("track_velocity_decay_time", c.velocity_decay_time);
  c.max_speed = node.declare_parameter<double>("track_max_speed", c.max_speed);
  c.still_speed = node.declare_parameter<double>("track_still_speed", c.still_speed);
  c.still_time = node.declare_parameter<double>("track_still_time", c.still_time);
  c.still_accel_noise =
    node.declare_parameter<double>("track_still_accel_noise", c.still_accel_noise);
  c.still_position_noise =
    node.declare_parameter<double>("track_still_position_noise", c.still_position_noise);
  c.still_coast_time =
    node.declare_parameter<double>("track_still_coast_time", c.still_coast_time);
  c.length_scale = node.declare_parameter<double>("track_length_scale", c.length_scale);
  c.width_scale = node.declare_parameter<double>("track_width_scale", c.width_scale);
  c.height_scale = node.declare_parameter<double>("track_height_scale", c.height_scale);
  c.size_smoothing = node.declare_parameter<double>("track_size_smoothing", c.size_smoothing);
  c.confirm_hits = static_cast<int>(
    node.declare_parameter<std::int64_t>("track_confirm_hits", c.confirm_hits));
  c.confirm_window = static_cast<int>(
    node.declare_parameter<std::int64_t>("track_confirm_window", c.confirm_window));
  c.tentative_misses = static_cast<int>(
    node.declare_parameter<std::int64_t>("track_tentative_misses", c.tentative_misses));
  c.coast_time = node.declare_parameter<double>("track_coast_time", c.coast_time);
  c.candidate_window = static_cast<int>(
    node.declare_parameter<std::int64_t>("track_candidate_window", c.candidate_window));
  c.candidate_fraction =
    node.declare_parameter<double>("track_candidate_fraction", c.candidate_fraction);
  c.candidate_min_votes = static_cast<int>(
    node.declare_parameter<std::int64_t>("track_candidate_min_votes", c.candidate_min_votes));
  c.moving_speed = node.declare_parameter<double>("track_moving_speed", c.moving_speed);
  c.moving_speed_time =
    node.declare_parameter<double>("track_moving_speed_time", c.moving_speed_time);
  c.moving_distance = node.declare_parameter<double>("track_moving_distance", c.moving_distance);
  c.moving_window = node.declare_parameter<double>("track_moving_window", c.moving_window);
  return c;
}

class LidarTracker : public rclcpp::Node
{
public:
  LidarTracker()
  : Node("lidar_tracker"),
    preprocessor_(declarePreprocessorConfig(*this)),
    matcher_(declareMapMatcherConfig(*this)),
    clusterer_(declareClustererConfig(*this)),
    splitter_(declareSplitterConfig(*this), clusterer_.config().min_points),
    shape_filter_(declareShapeFilterConfig(*this)),
    tracker_(declareTrackerConfig(*this))
  {
    const std::string cloud_topic = declare_parameter<std::string>("cloud_topic", "/lidar_points");
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    // How long to wait for odom -> base_link at the cloud's last point (s)
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.1);
    // Move each point with the robot pose at its own time, looked up every
    // deskew_step (s) over the scan
    deskew_ = declare_parameter<bool>("deskew", true);
    deskew_step_ = declare_parameter<double>("deskew_step", 0.01);
    inflation_radius_ = declare_parameter<double>("inflation_radius", 0.2);
    occupied_threshold_ = static_cast<int>(declare_parameter<int>("occupied_threshold", 65));
    // Correct AMCL's pose with each scan, and use the mask only while the
    // scan matches the map. false: AMCL's pose as is, mask always on.
    map_match_ = declare_parameter<bool>("map_match", true);
    match_min_height_ = declare_parameter<double>("match_min_height", 0.5);
    match_max_height_ = declare_parameter<double>("match_max_height", 1.0);
    // Start each match from the last good one while it is at most
    // match_hold_time (s) old and within match_max_from_amcl (m, deg) of
    // AMCL's pose; otherwise from AMCL's pose
    match_hold_time_ = declare_parameter<double>("match_hold_time", 2.0);
    match_max_from_amcl_ = declare_parameter<double>("match_max_from_amcl", 1.0);
    match_max_from_amcl_yaw_ =
      declare_parameter<double>("match_max_from_amcl_deg", 10.0) * M_PI / 180.0;
    // AMCL's covariance, for the status line only
    const std::string pose_topic = declare_parameter<std::string>("pose_topic", "/amcl_pose");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    foreground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/foreground", 1);
    background_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/background", 1);
    clusters_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/clusters", 1);
    candidates_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("~/candidates", 1);
    tracks_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/tracks", 1);
    mask_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "~/mask", rclcpp::QoS(1).transient_local());

    // map_server publishes the map once, latched
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).transient_local(),
      std::bind(&LidarTracker::onMap, this, std::placeholders::_1));
    // AMCL latches its pose. It publishes only on a filter update (after
    // moving, or /request_nomotion_update), so a standing robot keeps the
    // covariance it had.
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic, rclcpp::QoS(1).transient_local(),
      std::bind(&LidarTracker::onPose, this, std::placeholders::_1));
    // Newest cloud only: after a slow callback, skip to the latest scan
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&LidarTracker::onCloud, this, std::placeholders::_1));

    status_timer_ = create_wall_timer(10s, std::bind(&LidarTracker::logStatus, this));

    const PreprocessorConfig & c = preprocessor_.config();
    const MapMatcherConfig & m = matcher_.config();
    const ShapeFilterConfig & p = shape_filter_.config();
    RCLCPP_INFO(
      get_logger(),
      "Filtering %s: range %.2f-%.1f m, height %.2f-%.2f m in %s, deskew %s, voxel %.2f m, "
      "map match %s (points %.2f-%.2f m high, within %.2f m / %.1f deg of AMCL's pose, "
      "%.0f %% hits), map inflation %.2f m, clusters %.2f m apart; candidates %.2f-%.1f x %.1f m, "
      "from below %.2f m up to %.2f m (less when near). Waiting for %s",
      cloud_topic.c_str(), c.min_range, c.max_range, c.min_height, c.max_height,
      odom_frame_.c_str(), deskew_ ? "on" : "off", c.voxel_size, map_match_ ? "on" : "off",
      match_min_height_, match_max_height_, m.window_xy, m.window_yaw_deg,
      100.0 * m.min_hit_fraction, inflation_radius_, clusterer_.config().tolerance,
      p.min_length, p.max_length, p.max_width, p.max_bottom_height, p.min_top_height,
      map_topic_.c_str());
  }

private:
  void onMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
  {
    const auto start = std::chrono::steady_clock::now();
    const MapMaskStats s = mask_.build(*msg, inflation_radius_, occupied_threshold_);
    matcher_.build(*msg, occupied_threshold_);
    have_last_match_ = false;
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    if (!mask_.ready() || !matcher_.ready()) {
      RCLCPP_ERROR(
        get_logger(), "Map on %s is invalid (%u x %u at %.3f m, %zu cells), no mask",
        map_topic_.c_str(), msg->info.width, msg->info.height, msg->info.resolution,
        msg->data.size());
      return;
    }
    RCLCPP_INFO(
      get_logger(),
      "Mask from %s (%s, %d x %d at %.3f m): %zu occupied, %zu free, %zu foreground cells "
      "after %.2f m inflation; mask and match scores built in %.0f ms",
      map_topic_.c_str(), mask_.frame_id().c_str(), s.width, s.height, s.resolution,
      s.occupied_cells, s.free_cells, s.foreground_cells, inflation_radius_, ms);
    mask_pub_->publish(mask_.toGrid(*msg));
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
  {
    const auto & cov = msg->pose.covariance;
    position_std_ = std::sqrt(std::max(cov[0], cov[7]));
    yaw_std_ = std::sqrt(cov[35]);
  }

  // odom -> base_link over the scan into odom_from_base_, at the stamp +
  // i * step. Returns false (error set) without TF.
  bool lookupScanPoses(
    const sensor_msgs::msg::PointCloud2 & msg, double & step, std::string & error)
  {
    // The Hesai stamps a cloud with its first point's time, and the points
    // come over the next 0.1 s (2026-10-20, use_timestamp_type 1: receive
    // time, Jetson clock)
    double duration = 0.0;
    if (deskew_) {
      if (!CloudPreprocessor::scanDuration(msg, duration)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 30000,
          "Not deskewing: the cloud has no FLOAT64 timestamp field");
        duration = 0.0;
      } else if (duration < 0.0 || duration > kMaxScanDuration) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 30000,
          "Not deskewing: the last point is %.3f s after the cloud's stamp, "
          "the point times are not on its clock", duration);
        duration = 0.0;
      }
    }
    const int steps = deskew_step_ > 0.0 && duration > 0.0 ?
      static_cast<int>(std::ceil(duration / deskew_step_)) : 0;
    step = steps > 0 ? duration / steps : 0.0;
    odom_from_base_.resize(static_cast<std::size_t>(steps) + 1);
    const tf2::TimePoint stamp = tf2_ros::fromMsg(msg.header.stamp);
    // The last first: it waits for TF to get there, then the others are in
    // the buffer
    for (int i = steps; i >= 0; --i) {
      if (!lookup(
          odom_frame_, base_frame_, stamp + tf2::durationFromSec(i * step),
          i == steps ? tf_timeout_ : 0.0, odom_from_base_[i], error))
      {
        return false;
      }
    }
    return true;
  }

  // True when the last good match can be this scan's start pose: at most
  // match_hold_time old, and still within match_max_from_amcl of AMCL's pose
  // (so a match that wandered off is dropped)
  bool canCarry(
    const tf2::Transform & amcl_2d, const tf2::Transform & odom_from_base,
    const rclcpp::Time & stamp) const
  {
    if (!have_last_match_) {
      return false;
    }
    const double age = (stamp - last_match_stamp_).seconds();
    if (age < 0.0 || age > match_hold_time_) {
      return false;
    }
    double shift;
    double turn;
    poseDifference(last_match_, amcl_2d, odom_from_base, shift, turn);
    return shift <= match_max_from_amcl_ && turn <= match_max_from_amcl_yaw_;
  }

  // Corrects map_from_odom_2d (a planar start pose: AMCL's or the last
  // match) with the scan: shifted and turned about the robot to put the
  // scan's points on the map's walls
  MapMatch matchMap(tf2::Transform & map_from_odom_2d, const tf2::Transform & odom_from_base)
  {
    match_points_.clear();
    for (const CloudPoint & p : points_) {
      if (p.z < match_min_height_ || p.z > match_max_height_) {
        continue;
      }
      const tf2::Vector3 m = map_from_odom_2d * tf2::Vector3(p.x, p.y, 0.0);
      match_points_.push_back(
        {static_cast<float>(m.x()), static_cast<float>(m.y()), p.z, p.intensity});
    }
    const tf2::Vector3 robot = map_from_odom_2d *
      tf2::Vector3(odom_from_base.getOrigin().x(), odom_from_base.getOrigin().y(), 0.0);
    const MapMatch m = matcher_.match(match_points_, robot.x(), robot.y());
    if (m.ok) {
      // p -> robot + (dx, dy) + R(dyaw) (p - robot)
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, m.dyaw);
      const tf2::Vector3 center(robot.x(), robot.y(), 0.0);
      const tf2::Transform correction(
        q, center + tf2::Vector3(m.dx, m.dy, 0.0) - tf2::Transform(q) * center);
      map_from_odom_2d = correction * map_from_odom_2d;
    }
    return m;
  }

  // Why a failed match turns the mask off
  std::string matchFailure(const MapMatch & m) const
  {
    const MapMatcherConfig & c = matcher_.config();
    char text[300];
    if (m.points < c.min_points) {
      std::snprintf(
        text, sizeof(text), "map match: %zu points %.2f-%.2f m high, need %zu",
        m.points, match_min_height_, match_max_height_, c.min_points);
    } else if (m.at_edge) {
      std::snprintf(
        text, sizeof(text),
        "map match: best pose on the edge of the window (%.2f m, %.1f deg from the start "
        "pose), AMCL may be further off: check the pose", c.window_xy, c.window_yaw_deg);
    } else {
      std::snprintf(
        text, sizeof(text), "map match: %.0f %% of %zu points on walls, need %.0f %%",
        100.0 * m.hit_fraction, m.points, 100.0 * c.min_hit_fraction);
    }
    return text;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    // The mount is static. The robot pose is the one at each point's time
    // (deskewing). map -> odom changes slowly, so the latest is fine; AMCL
    // publishes it once per scan.
    tf2::Transform base_from_sensor;
    double step = 0.0;
    std::string error;
    const bool have_tf = lookup(
      base_frame_, msg->header.frame_id, tf2::TimePointZero, 0.0, base_from_sensor, error) &&
      lookupScanPoses(*msg, step, error);
    if (!have_tf) {
      ++skipped_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Skipping clouds without TF: %s", error.c_str());
      return;
    }
    // The robot now: for map -> odom, the matching, and the shape filter
    const tf2::Transform & odom_from_base = odom_from_base_.back();

    const auto start = std::chrono::steady_clock::now();
    PreprocessStats pre;
    if (!preprocessor_.process(*msg, base_from_sensor, odom_from_base_, step, points_, pre)) {
      ++skipped_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Skipping clouds without float32 x/y/z or with short data");
      return;
    }

    // Foreground needs the mask, map -> odom, and a scan that matches the map
    tf2::Transform map_from_odom;
    tf2::Transform map_from_odom_2d;
    const std::string & map_frame = mask_.frame_id();
    std::string off_reason;
    bool use_mask = false;
    MapMatch match;
    bool matched = false;
    bool carried = false;
    double match_ms = 0.0;
    double amcl_shift = 0.0;
    double amcl_turn = 0.0;
    if (!mask_.ready()) {
      off_reason = "waiting for the map on " + map_topic_;
    } else if (!lookup(map_frame, odom_frame_, tf2::TimePointZero, 0.0, map_from_odom, error)) {
      off_reason = "no " + map_frame + " -> " + odom_frame_ + " (set the initial pose): " + error;
    } else {
      // AMCL's map -> odom also undoes base_link's height and tilt (it puts
      // base_link level at z 0 in map). Applied to a point 1.5-2 m up, the
      // standing Go2's ~5 deg pitch moved it 0.1-0.16 m sideways, most of
      // the wall margin. The mask is 2D, so only the planar part is used:
      // base_link's x, y, yaw in map and in odom.
      const tf2::Transform amcl_2d =
        planar(map_from_odom * odom_from_base) * planar(odom_from_base).inverse();
      map_from_odom_2d = amcl_2d;
      if (!map_match_) {
        use_mask = true;
      } else {
        // Start from the last good match while it is recent: odom is
        // continuous, so it is still right to a few cm, while AMCL's pose
        // lagged 0.3-0.4 m behind the walking robot (2026-10-20), past the
        // window's edge in up to 44 % of the scans
        const rclcpp::Time stamp(msg->header.stamp);
        carried = canCarry(amcl_2d, odom_from_base, stamp);
        if (carried) {
          map_from_odom_2d = last_match_;
        }
        const auto match_start = std::chrono::steady_clock::now();
        match = matchMap(map_from_odom_2d, odom_from_base);
        match_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - match_start).count();
        matched = true;
        use_mask = match.ok;
        if (match.ok) {
          last_match_ = map_from_odom_2d;
          last_match_stamp_ = stamp;
          have_last_match_ = true;
        } else {
          off_reason = matchFailure(match);
        }
        poseDifference(map_from_odom_2d, amcl_2d, odom_from_base, amcl_shift, amcl_turn);
      }
    }
    if (!mask_state_logged_ || use_mask != mask_on_) {
      mask_state_logged_ = true;
      if (use_mask && matched) {
        RCLCPP_INFO(
          get_logger(),
          "Foreground on (map match: %.0f %% of %zu points on walls, %.2f m and %.1f deg "
          "from AMCL's pose)", 100.0 * match.hit_fraction, match.points, amcl_shift,
          amcl_turn * 180.0 / M_PI);
      } else if (use_mask) {
        RCLCPP_INFO(get_logger(), "Foreground on (map_match off: AMCL's pose as is)");
      } else {
        RCLCPP_WARN(get_logger(), "Foreground off: %s", off_reason.c_str());
      }
      mask_on_ = use_mask;
    }
    if (!use_mask) {
      ++mask_off_clouds_;
      last_off_reason_ = off_reason;
    }

    const bool want_background = background_pub_->get_subscription_count() > 0;
    foreground_.clear();
    background_.clear();
    for (const CloudPoint & p : points_) {
      bool is_foreground = false;
      if (use_mask) {
        const tf2::Vector3 m = map_from_odom_2d * tf2::Vector3(p.x, p.y, 0.0);
        is_foreground = mask_.isForeground(static_cast<float>(m.x()), static_cast<float>(m.y()));
      }
      if (is_foreground) {
        foreground_.push_back(p);
      } else if (want_background) {
        background_.push_back(p);
      }
    }

    clusterer_.cluster(foreground_, clusters_, point_cluster_);

    // Tracks predicted to this scan; clusters that two or more of them claim
    // are cut between them before labelling and pairing. Every scan, also
    // with foreground off (no clusters): tracks coast.
    const auto track_start = std::chrono::steady_clock::now();
    TrackerStats track_stats;
    tracker_.predict(rclcpp::Time(msg->header.stamp).seconds(), track_stats);
    const tf2::Transform odom_from_sensor = odom_from_base * base_from_sensor;
    const std::size_t split = splitter_.split(
      tracker_.tracks(), foreground_, odom_from_sensor.getOrigin().x(),
      odom_from_sensor.getOrigin().y(), clusters_, point_cluster_);
    double track_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - track_start).count();

    const tf2::Vector3 sensor = odom_from_sensor.getOrigin();
    shape_filter_.classify(clusters_, odom_from_sensor);
    const std::size_t candidates = static_cast<std::size_t>(
      std::count_if(
        clusters_.begin(), clusters_.end(),
        [](const Cluster & c) {return c.label == ClusterLabel::kCandidate;}));

    if (foreground_pub_->get_subscription_count() > 0) {
      publishCloud(*foreground_pub_, foreground_, msg->header.stamp);
    }
    if (want_background) {
      publishCloud(*background_pub_, background_, msg->header.stamp);
    }
    if (clusters_pub_->get_subscription_count() > 0) {
      publishClusters(msg->header.stamp);
    }
    if (candidates_pub_->get_subscription_count() > 0) {
      publishCandidates(msg->header.stamp, sensor);
    }

    const auto update_start = std::chrono::steady_clock::now();
    tracker_.update(clusters_, track_stats);
    track_ms += std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - update_start).count();
    if (track_stats.reset) {
      RCLCPP_WARN(
        get_logger(), "Cloud time went backwards or jumped (bag restarted?): %zu tracks dropped",
        track_stats.deleted);
    }
    if (tracks_pub_->get_subscription_count() > 0) {
      publishTracks(msg->header.stamp);
    }

    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    ++clouds_;
    sum_input_ += pre.input;
    sum_in_range_ += pre.in_range;
    sum_in_band_ += pre.in_band;
    sum_output_ += pre.output;
    sum_foreground_ += foreground_.size();
    sum_clusters_ += clusters_.size();
    sum_candidates_ += candidates;
    sum_ms_ += ms;
    max_ms_ = std::max(max_ms_, ms);
    sum_tracks_ += track_stats.tracks;
    sum_reported_ += track_stats.reported;
    sum_candidate_tracks_ += track_stats.candidates;
    sum_moving_ += track_stats.moving;
    sum_still_ += track_stats.still;
    tracks_created_ += track_stats.created;
    clusters_split_ += split;
    tracks_deleted_ += track_stats.deleted;
    sum_track_ms_ += track_ms;

    // How far the robot moved during the scan: what deskewing corrected
    if (odom_from_base_.size() > 1) {
      ++deskewed_;
      const tf2::Transform & first = odom_from_base_.front();
      const double turn = std::abs(
        std::remainder(yawOf(odom_from_base) - yawOf(first), 2.0 * M_PI));
      const double shift = std::hypot(
        odom_from_base.getOrigin().x() - first.getOrigin().x(),
        odom_from_base.getOrigin().y() - first.getOrigin().y());
      max_scan_turn_ = std::max(max_scan_turn_, turn);
      max_scan_shift_ = std::max(max_scan_shift_, shift);
    }
    if (matched) {
      ++matched_;
      sum_match_points_ += match.points;
      sum_hits_ += match.hit_fraction;
      sum_prior_hits_ += match.prior_hit_fraction;
      sum_match_ms_ += match_ms;
      carried_ += carried ? 1 : 0;
      if (match.ok) {
        ++match_ok_;
        sum_correction_shift_ += amcl_shift;
        sum_correction_turn_ += amcl_turn;
        max_correction_shift_ = std::max(max_correction_shift_, amcl_shift);
        max_correction_turn_ = std::max(max_correction_turn_, amcl_turn);
      }
    }
  }

  bool lookup(
    const std::string & target, const std::string & source, const tf2::TimePoint & time,
    double timeout, tf2::Transform & out, std::string & error)
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(target, source, time, tf2::durationFromSec(timeout));
    } catch (const tf2::TransformException & e) {
      error = e.what();
      return false;
    }
    const auto & tr = t.transform.translation;
    const auto & q = t.transform.rotation;
    out = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(tr.x, tr.y, tr.z));
    return true;
  }

  void publishCloud(
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2> & pub,
    const std::vector<CloudPoint> & points, const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = odom_frame_;
    msg.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());
    msg.is_dense = true;
    if (!points.empty()) {
      std::memcpy(msg.data.data(), points.data(), points.size() * sizeof(CloudPoint));
    }
    pub.publish(msg);
  }

  // Foreground points coloured by their cluster's label (RViz: RGB8)
  void publishClusters(const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = odom_frame_;
    msg.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(foreground_.size());
    msg.is_dense = true;
    for (std::size_t i = 0; i < foreground_.size(); ++i) {
      const int c = point_cluster_[i];
      const std::uint32_t rgb = c < 0 ? kUnclusteredColor : labelColor(clusters_[c].label);
      std::uint8_t * out = &msg.data[i * msg.point_step];
      std::memcpy(out, &foreground_[i], 3 * sizeof(float));
      std::memcpy(out + 3 * sizeof(float), &rgb, sizeof(rgb));
    }
    clusters_pub_->publish(msg);
  }

  void publishCandidates(const builtin_interfaces::msg::Time & stamp, const tf2::Vector3 & sensor)
  {
    geometry_msgs::msg::PoseArray msg;
    msg.header.frame_id = odom_frame_;
    msg.header.stamp = stamp;
    for (const Cluster & c : clusters_) {
      if (c.label != ClusterLabel::kCandidate) {
        continue;
      }
      geometry_msgs::msg::Pose pose;
      pose.position.x = c.x;
      pose.position.y = c.y;
      pose.position.z = c.max_z;
      const double bearing = std::atan2(c.y - sensor.y(), c.x - sensor.x());
      pose.orientation.z = std::sin(bearing / 2.0);
      pose.orientation.w = std::cos(bearing / 2.0);
      msg.poses.push_back(pose);
    }
    candidates_pub_->publish(msg);
  }

  // Confirmed and coasting tracks (RViz: colour by rgb, one colour per ID)
  void publishTracks(const builtin_interfaces::msg::Time & stamp)
  {
    static constexpr std::array<std::uint32_t, 12> kPalette{{
      0xe6194b, 0x3cb44b, 0xffe119, 0x4363d8, 0xf58231, 0x911eb4,
      0x46f0f0, 0xf032e6, 0xbcf60c, 0xfabebe, 0x008080, 0xe6beff}};
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = odom_frame_;
    msg.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(
      10,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "rgb", 1, sensor_msgs::msg::PointField::FLOAT32,
      "id", 1, sensor_msgs::msg::PointField::FLOAT32,
      "vx", 1, sensor_msgs::msg::PointField::FLOAT32,
      "vy", 1, sensor_msgs::msg::PointField::FLOAT32,
      "state", 1, sensor_msgs::msg::PointField::FLOAT32,
      "candidate", 1, sensor_msgs::msg::PointField::FLOAT32,
      "moving", 1, sensor_msgs::msg::PointField::FLOAT32);
    std::size_t n = 0;
    for (const Track & t : tracker_.tracks()) {
      n += t.state == TrackState::kTentative ? 0 : 1;
    }
    modifier.resize(n);
    msg.is_dense = true;
    std::size_t i = 0;
    for (const Track & t : tracker_.tracks()) {
      if (t.state == TrackState::kTentative) {
        continue;
      }
      const std::uint32_t rgb = kPalette[t.id % kPalette.size()];
      float rgb_float;
      std::memcpy(&rgb_float, &rgb, sizeof(rgb_float));
      const std::array<float, 10> values{{
        static_cast<float>(t.x), static_cast<float>(t.y), t.top_known ? t.top : 1.0f,
        rgb_float, static_cast<float>(t.id), static_cast<float>(t.vx), static_cast<float>(t.vy),
        t.state == TrackState::kConfirmed ? 1.0f : 2.0f, t.candidate ? 1.0f : 0.0f,
        t.moving ? 1.0f : 0.0f}};
      std::memcpy(&msg.data[i * msg.point_step], values.data(), sizeof(values));
      ++i;
    }
    tracks_pub_->publish(msg);
  }

  void logStatus()
  {
    if (clouds_ == 0) {
      RCLCPP_INFO(get_logger(), "No clouds processed in the last 10 s, %zu skipped", skipped_);
    } else {
      const double n = static_cast<double>(clouds_);
      RCLCPP_INFO(
        get_logger(),
        "%zu clouds in 10 s, %zu skipped. Per cloud: %.0f points, %.0f in range, "
        "%.0f in height band, %.0f voxels, %.0f foreground, %.1f clusters, %.2f candidates; "
        "%.1f ms mean, %.1f ms max. AMCL std %.2f m, %.1f deg",
        clouds_, skipped_, sum_input_ / n, sum_in_range_ / n, sum_in_band_ / n,
        sum_output_ / n, sum_foreground_ / n, sum_clusters_ / n, sum_candidates_ / n,
        sum_ms_ / n, max_ms_, position_std_, yaw_std_ * 180.0 / M_PI);
      if (deskewed_ > 0) {
        RCLCPP_INFO(
          get_logger(), "Deskewed %zu clouds: the robot moved up to %.2f m and %.1f deg in one",
          deskewed_, max_scan_shift_, max_scan_turn_ * 180.0 / M_PI);
      }
      if (matched_ > 0) {
        const double m = static_cast<double>(matched_);
        const double ok = static_cast<double>(std::max<std::size_t>(match_ok_, 1));
        RCLCPP_INFO(
          get_logger(),
          "Map match ok in %zu of %zu clouds (%zu started from the last match): %.0f points, "
          "%.0f %% on walls (%.0f %% at the start pose); %.2f m, %.1f deg from AMCL's pose mean "
          "(max %.2f m, %.1f deg); %.1f ms", match_ok_, matched_, carried_,
          sum_match_points_ / m, 100.0 * sum_hits_ / m,
          100.0 * sum_prior_hits_ / m, sum_correction_shift_ / ok,
          sum_correction_turn_ / ok * 180.0 / M_PI, max_correction_shift_,
          max_correction_turn_ * 180.0 / M_PI, sum_match_ms_ / m);
      }
      double oldest_candidate = 0.0;
      std::uint32_t oldest_candidate_id = 0;
      for (const Track & t : tracker_.tracks()) {
        if (t.candidate && t.state != TrackState::kTentative &&
          t.last_seen - t.first_seen > oldest_candidate)
        {
          oldest_candidate = t.last_seen - t.first_seen;
          oldest_candidate_id = t.id;
        }
      }
      RCLCPP_INFO(
        get_logger(),
        "Tracking: %.1f tracks per cloud (%.1f confirmed or coasting, %.1f still, %.2f candidate "
        "tracks, %.2f of them moving), %zu started and %zu ended and %zu clusters split in 10 s, "
        "oldest candidate track %.1f s (id %u); %.2f ms",
        sum_tracks_ / n, sum_reported_ / n, sum_still_ / n, sum_candidate_tracks_ / n,
        sum_moving_ / n, tracks_created_, tracks_deleted_, clusters_split_, oldest_candidate,
        oldest_candidate_id, sum_track_ms_ / n);
      if (mask_off_clouds_ > 0) {
        RCLCPP_WARN(
          get_logger(), "Foreground off in %zu of %zu clouds: %s", mask_off_clouds_, clouds_,
          last_off_reason_.c_str());
      }
    }
    clouds_ = 0;
    skipped_ = 0;
    mask_off_clouds_ = 0;
    sum_input_ = sum_in_range_ = sum_in_band_ = sum_output_ = sum_foreground_ = 0.0;
    sum_clusters_ = sum_candidates_ = 0.0;
    sum_ms_ = max_ms_ = 0.0;
    deskewed_ = 0;
    max_scan_shift_ = max_scan_turn_ = 0.0;
    matched_ = match_ok_ = carried_ = 0;
    sum_match_points_ = sum_hits_ = sum_prior_hits_ = sum_match_ms_ = 0.0;
    sum_correction_shift_ = sum_correction_turn_ = 0.0;
    max_correction_shift_ = max_correction_turn_ = 0.0;
    sum_tracks_ = sum_reported_ = sum_candidate_tracks_ = sum_moving_ = sum_still_ = 0.0;
    sum_track_ms_ = 0.0;
    tracks_created_ = tracks_deleted_ = clusters_split_ = 0;
  }

  CloudPreprocessor preprocessor_;
  MapMatcher matcher_;
  Clusterer clusterer_;
  ClusterSplitter splitter_;
  ShapeFilter shape_filter_;
  Tracker tracker_;
  MapMask mask_;
  std::string map_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  double tf_timeout_;
  bool deskew_;
  double deskew_step_;
  double inflation_radius_;
  int occupied_threshold_;
  bool map_match_;
  double match_min_height_;
  double match_max_height_;
  double match_hold_time_;
  double match_max_from_amcl_;
  double match_max_from_amcl_yaw_;  // rad

  // The last good match: corrected planar map -> odom, and its cloud's stamp
  bool have_last_match_ = false;
  tf2::Transform last_match_;
  rclcpp::Time last_match_stamp_;

  double position_std_ = 0.0;
  double yaw_std_ = 0.0;
  bool mask_on_ = false;
  bool mask_state_logged_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr foreground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr background_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clusters_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr candidates_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tracks_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr mask_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // Reused between clouds
  std::vector<tf2::Transform> odom_from_base_;
  std::vector<CloudPoint> points_;
  std::vector<CloudPoint> match_points_;
  std::vector<CloudPoint> foreground_;
  std::vector<CloudPoint> background_;
  std::vector<Cluster> clusters_;
  std::vector<int> point_cluster_;

  // Status since the last log
  std::size_t clouds_ = 0;
  std::size_t skipped_ = 0;
  std::size_t mask_off_clouds_ = 0;
  std::string last_off_reason_;
  double sum_input_ = 0.0;
  double sum_in_range_ = 0.0;
  double sum_in_band_ = 0.0;
  double sum_output_ = 0.0;
  double sum_foreground_ = 0.0;
  double sum_clusters_ = 0.0;
  double sum_candidates_ = 0.0;
  double sum_ms_ = 0.0;
  double max_ms_ = 0.0;
  std::size_t deskewed_ = 0;
  double max_scan_shift_ = 0.0;
  double max_scan_turn_ = 0.0;  // rad
  std::size_t matched_ = 0;
  std::size_t match_ok_ = 0;
  std::size_t carried_ = 0;
  double sum_tracks_ = 0.0;
  double sum_reported_ = 0.0;
  double sum_candidate_tracks_ = 0.0;
  double sum_moving_ = 0.0;
  double sum_still_ = 0.0;
  double sum_track_ms_ = 0.0;
  std::size_t tracks_created_ = 0;
  std::size_t tracks_deleted_ = 0;
  std::size_t clusters_split_ = 0;
  double sum_match_points_ = 0.0;
  double sum_hits_ = 0.0;
  double sum_prior_hits_ = 0.0;
  double sum_match_ms_ = 0.0;
  double sum_correction_shift_ = 0.0;
  double sum_correction_turn_ = 0.0;  // rad
  double max_correction_shift_ = 0.0;
  double max_correction_turn_ = 0.0;  // rad
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarTracker>());
  rclcpp::shutdown();
  return 0;
}
