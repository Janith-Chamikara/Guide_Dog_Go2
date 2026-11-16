#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin_ros/action_state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// GO_HOME and RETURN: walks to the station (station_x/y/yaw) with Nav2 and
// ends facing the watch direction. The same state twice, with its own line.
// Retries station_tries times, then ABORT (to IDLE, with a call for help).
// With watch_only it does not move at all.
class StationState : public yasmin_ros::ActionState<nav2_msgs::action::NavigateToPose>
{
public:
  StationState(HostContextPtr context, const std::string & quote);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  nav2_msgs::action::NavigateToPose::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);

  HostContextPtr context_;
  std::string quote_;
  AnnouncePublisher::SharedPtr announce_pub_;
};
