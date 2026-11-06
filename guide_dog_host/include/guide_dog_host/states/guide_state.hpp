#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin_ros/action_state.hpp>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Walks to the destination (destination_x/y/yaw) with Nav2. Not yet: the
// LiDAR check that the person follows, and WAIT_FOR_PERSON (plan phase 6).
class GuideState : public yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>
{
public:
  explicit GuideState(HostContextPtr context);

private:
  nav2_msgs::action::NavigateToPose::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);

  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
};
