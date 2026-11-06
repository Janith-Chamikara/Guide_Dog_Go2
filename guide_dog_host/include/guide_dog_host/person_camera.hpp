#pragma once

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <mutex>
#include <string>

#include "guide_dog_host/heading_controller.hpp"
#include "guide_dog_host/types.hpp"
#include "guide_dog_interfaces/msg/detected_face.hpp"

// The camera's person detections (/detected_face), each placed as a heading
// in the IMU yaw frame: the robot's yaw when the frame was taken plus the
// person's bearing in the image. A LiDAR track's heading (yaw now + its
// bearing) can then be compared with it although the robot turned since.
// Every name counts as a person: "Person", "Unknown" (a face that matches no
// one) and enrolled names. One instance, shared by the states.
class PersonCamera
{
public:
  PersonCamera(
    const rclcpp::Node::SharedPtr & node, std::shared_ptr<HeadingController> heading);

  // The newest detection, if at most max_age (s) old
  bool latest(double max_age, CameraPerson & person) const;
  // The newest detection, if at most max_age old and within tolerance (rad)
  // of heading (IMU yaw frame)
  bool near(double heading, double tolerance, double max_age, CameraPerson & person) const;
  // For the log: what the camera last saw compared with heading (no names)
  std::string describe(double heading) const;

private:
  void on_detection(const guide_dog_interfaces::msg::DetectedFace::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<HeadingController> heading_;
  rclcpp::Subscription<guide_dog_interfaces::msg::DetectedFace>::SharedPtr sub_;

  // RealSense color 1280x720, fx 912: tan(half HFOV) = 640 / 912 (35 deg each
  // side), as in ALIGN. Turns center_offset_x into a bearing.
  const double tan_half_fov_ = 0.70;

  mutable std::mutex mutex_;
  CameraPerson latest_;
  bool have_ = false;
};
