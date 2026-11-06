#include "guide_dog_host/states/station_state.hpp"

#include <yasmin_ros/basic_outcomes.hpp>

#include <chrono>
#include <cmath>
#include <thread>

#include "guide_dog_host/quotes.hpp"

StationState::StationState(HostContextPtr context, const std::string & quote)
: yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>(
    "/navigate_to_pose", std::bind(&StationState::create_goal, this, std::placeholders::_1)),
  context_(std::move(context)), quote_(quote)
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string StationState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  if (config.watch_only) {
    RCLCPP_INFO(context_->node->get_logger(), "watch_only: not walking to the station.");
    clear_announcement(announce_pub_);
    blackboard->set<bool>(kAtStationKey, true);
    return yasmin_ros::basic_outcomes::SUCCEED;
  }
  announce(announce_pub_, quote_);
  for (int attempt = 1; rclcpp::ok(); ++attempt) {
    const std::string outcome =
      yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>::execute(blackboard);
    if (outcome == yasmin_ros::basic_outcomes::SUCCEED) {
      blackboard->set<bool>(kAtStationKey, true);
      return outcome;
    }
    if (attempt >= config.station_tries) {
      break;
    }
    RCLCPP_WARN(
      context_->node->get_logger(), "Station not reached (%s), trying again (%d of %d).",
      outcome.c_str(), attempt + 1, config.station_tries);
    std::this_thread::sleep_for(std::chrono::seconds(2));
  }
  RCLCPP_ERROR(
    context_->node->get_logger(), "Could not reach the station after %d tries.",
    config.station_tries);
  announce(announce_pub_, kStationFailedQuote);
  return yasmin_ros::basic_outcomes::ABORT;
}

nav2_msgs::action::NavigateToPose::Goal StationState::create_goal(
  yasmin::Blackboard::SharedPtr /*blackboard*/)
{
  const auto & config = context_->config;
  RCLCPP_INFO(
    context_->node->get_logger(), "Walking to the station (%.2f, %.2f, %.0f deg).",
    config.station_x, config.station_y, config.station_yaw * 180.0 / M_PI);
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = context_->node->now();
  goal.pose.pose.position.x = config.station_x;
  goal.pose.pose.position.y = config.station_y;
  goal.pose.pose.orientation.z = std::sin(config.station_yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(config.station_yaw / 2.0);
  return goal;
}
