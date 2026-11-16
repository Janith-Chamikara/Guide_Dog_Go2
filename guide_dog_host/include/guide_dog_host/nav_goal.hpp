#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <chrono>
#include <future>
#include <map>
#include <mutex>

// One Nav2 NavigateToPose goal at a time, driven from a state's own loop
// (APPROACH, GUIDE). Unlike a yasmin ActionState, the state can re-send or
// cancel the goal while it watches the person: ActionState keeps its goal
// handle after the result, so a cancel just after arriving would cancel a
// finished goal. Results are kept by goal ID, so a late result for an earlier
// goal never counts for the current one. Call from the state's thread only;
// the executor thread delivers the results.
class NavGoal
{
public:
  explicit NavGoal(const rclcpp::Node::SharedPtr & node);
  // Forgets any earlier goal (call when a state starts)
  void reset();
  bool wait_for_server(std::chrono::seconds timeout);
  // A goal in the map frame; Nav2 aborts the previous one
  void send(double x, double y, double yaw);
  // True once the current goal has a result (code); a rejected goal counts as aborted
  bool finished(rclcpp_action::ResultCode & code);
  // Cancels the current goal, if any (waits up to 1 s)
  void cancel();

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::shared_future<GoalHandle::SharedPtr> goal_future_;
  GoalHandle::SharedPtr goal_handle_;
  bool goal_pending_ = false;  // sent, not yet accepted or rejected
  // Results by goal ID, from the result callback (executor thread)
  std::mutex results_mutex_;
  std::map<rclcpp_action::GoalUUID, rclcpp_action::ResultCode> results_;
};
