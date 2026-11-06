#include "guide_dog_host/person_camera.hpp"

#include <cmath>
#include <cstdio>
#include <string>

PersonCamera::PersonCamera(
  const rclcpp::Node::SharedPtr & node, std::shared_ptr<HeadingController> heading)
: node_(node), heading_(std::move(heading))
{
  sub_ = node_->create_subscription<guide_dog_interfaces::msg::DetectedFace>(
    "/detected_face", 10, std::bind(&PersonCamera::on_detection, this, std::placeholders::_1));
}

void PersonCamera::on_detection(const guide_dog_interfaces::msg::DetectedFace::SharedPtr msg)
{
  const rclcpp::Time now = node_->now();
  rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  if (stamp.nanoseconds() == 0) {
    stamp = now;  // unstamped: assume no delay
  }
  CameraPerson person;
  person.name = msg->name;
  person.offset = msg->center_offset_x;
  person.confidence = msg->confidence;
  person.received = now.seconds();
  // Positive offset = right of center = clockwise
  person.heading = std::remainder(
    heading_->yaw_at(stamp) - std::atan(msg->center_offset_x * tan_half_fov_), 2.0 * M_PI);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = person;
  have_ = true;
}

bool PersonCamera::latest(double max_age, CameraPerson & person) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_ || node_->now().seconds() - latest_.received > max_age) {
    return false;
  }
  person = latest_;
  return true;
}

std::string PersonCamera::describe(double heading) const
{
  CameraPerson p;
  if (!latest(1e9, p)) {
    return "camera: no detection since start";
  }
  const bool enrolled = p.name != "Person" && p.name != "Unknown";
  const char * kind = enrolled ? "an enrolled name" : p.name.c_str();  // never the name itself
  char text[160];
  std::snprintf(
    text, sizeof(text), "camera: last %s %.1f s ago, %+.0f deg from the track, confidence %.2f",
    kind, node_->now().seconds() - p.received,
    std::remainder(p.heading - heading, 2.0 * M_PI) * 180.0 / M_PI, p.confidence);
  return text;
}

bool PersonCamera::near(
  double heading, double tolerance, double max_age, CameraPerson & person) const
{
  CameraPerson p;
  if (!latest(max_age, p) ||
    std::abs(std::remainder(p.heading - heading, 2.0 * M_PI)) > tolerance)
  {
    return false;
  }
  person = p;
  return true;
}
