#include "guide_dog_host/heading_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace
{
double wrap_angle(double a) {return std::remainder(a, 2.0 * M_PI);}
}  // namespace

HeadingController::HeadingController(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  state_sub_ = node_->create_subscription<unitree_go::msg::SportModeState>(
    "/sportmodestate", 10, std::bind(&HeadingController::on_state, this, std::placeholders::_1));
}

void HeadingController::reset()
{
  const rclcpp::Time now = node_->now();
  turning_ = false;
  pulse_cmd_ = 0.0;
  pulse_end_ = now;
  settle_end_ = now;
  mode_ = "idle";
}

bool HeadingController::step(double target_yaw, double tolerance)
{
  const rclcpp::Time now = node_->now();
  geometry_msgs::msg::Twist cmd;
  if (!has_yaw()) {
    // No IMU yaw, so no heading to steer by: hold still
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000, "No /sportmodestate, cannot turn.");
    turning_ = false;
    pulse_end_ = now;
    settle_end_ = now + rclcpp::Duration::from_seconds(settle_sec_);
    mode_ = "no yaw";
    cmd_vel_pub_->publish(cmd);
    return false;
  }

  // Positive error = target to the left = positive (counterclockwise) yaw rate
  const double error = wrap_angle(target_yaw - yaw());
  const double rate = turn_rate();
  bool done = false;
  if (now < pulse_end_) {
    // A pulse is running: let it finish
    cmd.angular.z = pulse_cmd_;
    mode_ = "pulse";
  } else if (turning_ ? std::abs(error) > turn_stop_error_ : std::abs(error) > turn_start_error_) {
    // Far off: turn continuously, at least min_yaw_rate_ so the Go2 turns at all
    turning_ = true;
    const double wz = k_yaw_ * error;
    cmd.angular.z = std::copysign(std::clamp(std::abs(wz), min_yaw_rate_, max_yaw_rate_), wz);
    mode_ = "turn";
  } else if (turning_ || now < settle_end_ || std::abs(rate) > settled_rate_) {
    // Stop and let the heading settle (coast, spring-back) before measuring again
    if (turning_) {
      turning_ = false;
      settle_end_ = now + rclcpp::Duration::from_seconds(settle_sec_);
    }
    mode_ = "settle";
  } else if (std::abs(error) > tolerance) {
    // A few degrees off: one pulse sized to the error, then settle
    const double sec = std::clamp(
      pulse_dead_sec_ + std::abs(error) * 180.0 / M_PI / pulse_deg_per_sec_,
      min_pulse_sec_, max_pulse_sec_);
    pulse_cmd_ = std::copysign(pulse_rate_, error);
    pulse_end_ = now + rclcpp::Duration::from_seconds(sec);
    settle_end_ = pulse_end_ + rclcpp::Duration::from_seconds(settle_sec_);
    cmd.angular.z = pulse_cmd_;
    mode_ = "pulse";
  } else {
    mode_ = "hold";
    done = true;
  }
  cmd_vel_pub_->publish(cmd);
  return done;
}

void HeadingController::stop()
{
  cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
  turning_ = false;
  mode_ = "idle";
}

void HeadingController::wait_until_still()
{
  rclcpp::Rate rate(50);
  const rclcpp::Time entry = node_->now();
  bool was_walking = false;
  rclcpp::Time stopped_since = entry;
  while (rclcpp::ok()) {
    const rclcpp::Time now = node_->now();
    double speed;
    rclcpp::Time state_time;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      speed = speed_;
      state_time = state_time_;
    }
    // Without /sportmodestate there is no telling: wait the full time
    if ((now - state_time).seconds() > state_timeout_sec_ || speed > stopped_speed_) {
      was_walking = true;
      stopped_since = now;
    }
    if (!was_walking || (now - stopped_since).seconds() >= still_hold_sec_ ||
      (now - entry).seconds() >= max_still_sec_)
    {
      break;
    }
    stop();
    rate.sleep();
  }
}

bool HeadingController::has_yaw() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return (node_->now() - state_time_).seconds() <= state_timeout_sec_;
}

double HeadingController::yaw() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return yaw_;
}

double HeadingController::yaw_at(const rclcpp::Time & stamp) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return yaw_at_locked(stamp);
}

double HeadingController::yaw_at_locked(const rclcpp::Time & stamp) const
{
  // Latest sample at or before stamp
  for (auto it = yaw_history_.rbegin(); it != yaw_history_.rend(); ++it) {
    if (it->first <= stamp) {
      return it->second;
    }
  }
  return yaw_history_.empty() ? yaw_ : yaw_history_.front().second;
}

double HeadingController::turn_rate() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const rclcpp::Time now = node_->now();
  return wrap_angle(
    yaw_ - yaw_at_locked(now - rclcpp::Duration(std::chrono::milliseconds(100)))) / 0.1;
}

void HeadingController::on_state(const unitree_go::msg::SportModeState::SharedPtr msg)
{
  // The robot's clock is minutes off the Jetson's (camera) clock, so the
  // history is keyed by receive time
  const rclcpp::Time now = node_->now();
  std::lock_guard<std::mutex> lock(mutex_);
  yaw_ = msg->imu_state.rpy[2];
  speed_ = std::hypot(msg->velocity[0], msg->velocity[1]);
  state_time_ = now;
  yaw_history_.emplace_back(now, yaw_);
  // Detections arrive up to ~0.5 s after their frame
  while ((now - yaw_history_.front().first).seconds() > 2.0) {
    yaw_history_.pop_front();
  }
}
