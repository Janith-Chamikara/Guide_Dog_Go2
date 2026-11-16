#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <unitree_go/msg/sport_mode_state.hpp>

#include <deque>
#include <mutex>
#include <utility>

// Turns the robot in place to a heading in the IMU yaw frame
// (/sportmodestate), and keeps the IMU yaw history the camera needs to place
// a detection (its frame was taken 0.2-0.5 s before it arrives). One
// instance, shared by ORIENT, APPROACH, ALIGN and IDENTIFY.
//
// The control is guide_dog_mission's ALIGN controller, taken out of the state.
// The Go2 does not follow small yaw rates (in-place test 2026-10-09, through
// the cmd_vel bridge): at 0.4-0.5 rad/s it nudges a few degrees and stops;
// 0.6 gives ~0.25 rad/s, 0.7 ~0.4, 0.8 ~0.6 after about a second. It starts
// ~0.35 s after the command and coasts 0-6 deg (up to 10) after it. So large
// errors are turned continuously at 0.6-0.8 rad/s, and the last degrees in
// short pulses sized to the error, each followed by a pause until the
// heading has settled.
class HeadingController
{
public:
  explicit HeadingController(const rclcpp::Node::SharedPtr & node);

  // No turn or pulse in progress (call when a state starts using it)
  void reset();
  // One control step (call at ~50 Hz) towards target_yaw (IMU yaw frame,
  // rad); publishes /cmd_vel. True once the heading is within tolerance and
  // the robot has stopped turning.
  bool step(double target_yaw, double tolerance);
  // Publishes zero velocity
  void stop();
  // Holds zero velocity until the robot has stopped walking (Nav2 just
  // stopped it) and half a second more, at most 1.5 s, so it never brakes
  // and turns at once
  void wait_until_still();

  bool has_yaw() const;  // /sportmodestate is fresh
  double yaw() const;
  double yaw_at(const rclcpp::Time & stamp) const;  // IMU yaw when a camera frame was taken
  const char * mode() const {return mode_;}

private:
  void on_state(const unitree_go::msg::SportModeState::SharedPtr msg);
  double yaw_at_locked(const rclcpp::Time & stamp) const;
  double turn_rate() const;  // rad/s over the last 0.1 s

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr state_sub_;

  // As in ALIGN (guide_dog_mission/align_state.hpp)
  const double k_yaw_ = 1.5;               // rad/s per rad of heading error
  const double min_yaw_rate_ = 0.6;        // rad/s; below ~0.5 the Go2 stops turning
  const double max_yaw_rate_ = 0.8;
  const double turn_start_error_ = 0.26;   // rad (15 deg): turn continuously above this
  const double turn_stop_error_ = 0.21;    // rad (12 deg): until this (the coast does the rest)
  const double pulse_rate_ = 0.8;          // rad/s
  const double pulse_deg_per_sec_ = 14.6;  // a pulse turns about this * (length - pulse_dead_sec_)
  const double pulse_dead_sec_ = 0.21;
  const double min_pulse_sec_ = 0.35;
  const double max_pulse_sec_ = 1.0;
  const double settle_sec_ = 0.8;          // hold still this long after a pulse or a turn
  const double settled_rate_ = 0.2;        // rad/s: the robot has stopped turning
  const double state_timeout_sec_ = 0.5;   // /sportmodestate older than this: hold still
  const double stopped_speed_ = 0.1;       // m/s: no longer walking
  const double still_hold_sec_ = 0.5;
  const double max_still_sec_ = 1.5;

  // Controller state (the state thread only)
  bool turning_ = false;
  double pulse_cmd_ = 0.0;
  rclcpp::Time pulse_end_{0, 0, RCL_ROS_TIME};
  rclcpp::Time settle_end_{0, 0, RCL_ROS_TIME};
  const char * mode_ = "idle";

  // From the callback (executor thread)
  mutable std::mutex mutex_;
  std::deque<std::pair<rclcpp::Time, double>> yaw_history_;  // (receive time, yaw)
  double yaw_ = 0.0;
  double speed_ = 0.0;
  rclcpp::Time state_time_{0, 0, RCL_ROS_TIME};
};
