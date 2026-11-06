#include "guide_dog_host/states/guide_state.hpp"

#include <cmath>

#include "guide_dog_host/quotes.hpp"

GuideState::GuideState(HostContextPtr context)
: yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>(
    "/navigate_to_pose", std::bind(&GuideState::create_goal, this, std::placeholders::_1)),
  context_(std::move(context))
{
  announce_pub_ = create_announce_publisher(context_->node);
}

nav2_msgs::action::NavigateToPose::Goal GuideState::create_goal(
  yasmin::Blackboard::SharedPtr /*blackboard*/)
{
  const auto & config = context_->config;
  RCLCPP_INFO(
    context_->node->get_logger(), "GUIDE: walking to %s (%.2f, %.2f).",
    config.destination_name.c_str(), config.destination_x, config.destination_y);
  announce(announce_pub_, fill_quote(kGuideQuote, config.destination_name));
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = context_->node->now();
  goal.pose.pose.position.x = config.destination_x;
  goal.pose.pose.position.y = config.destination_y;
  goal.pose.pose.orientation.z = std::sin(config.destination_yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(config.destination_yaw / 2.0);
  return goal;
}
