#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

#include "guide_dog_host/types.hpp"

// Reads the LiDAR tracker's tracks (/lidar_tracker/tracks, PointCloud2 in
// odom: x y z rgb id vx vy state candidate moving) and gives the states each
// track relative to the robot now: range, bearing, how fast it comes closer,
// how far it has walked since it was first seen, how long it has been slow.
// One instance, shared by the states. The tracker builds the topic only while
// something subscribes, so this subscription also keeps it running.
class TrackWatcher
{
public:
  TrackWatcher(const rclcpp::Node::SharedPtr & node, double slow_speed);

  // Every track in the latest message, and the robot's pose in map. False
  // before the first message, or without TF (map -> odom -> base_link).
  bool snapshot(std::vector<HostTrack> & tracks, RobotPose & robot);
  // One track by ID; false if it is not in the latest message (or no TF)
  bool find(std::uint32_t id, HostTrack & track, RobotPose & robot);
  // Seconds since the latest message arrived (large before the first)
  double age() const;

private:
  void on_tracks(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  // Robot in odom and map, planar; false without TF
  bool robot_poses(RobotPose & in_odom, RobotPose & in_map) const;

  rclcpp::Node::SharedPtr node_;
  double slow_speed_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

  // Written by the callback (executor thread), read by the states
  mutable std::mutex mutex_;
  std::vector<LidarTrack> latest_;
  double latest_stamp_ = -1.0;     // cloud stamp (s)
  rclcpp::Time received_{0, 0, RCL_ROS_TIME};
  std::map<std::uint32_t, TrackHistory> history_;
};
