#include "guide_dog_host/nav_goal.hpp"

#include <cmath>

NavGoal::NavGoal(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  client_ = rclcpp_action::create_client<NavigateToPose>(node_, "/navigate_to_pose");
}

void NavGoal::reset()
{
  goal_handle_ = nullptr;
  goal_pending_ = false;
  std::lock_guard<std::mutex> lock(results_mutex_);
  results_.clear();
}

bool NavGoal::wait_for_server(std::chrono::seconds timeout)
{
  return client_->wait_for_action_server(timeout);
}

void NavGoal::send(double x, double y, double yaw)
{
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = node_->now();
  goal.pose.pose.position.x = x;
  goal.pose.pose.position.y = y;
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);
  auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  // Nav2 aborts the previous goal when a new one comes; results are kept by
  // goal ID, so only the current goal's counts
  options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      std::lock_guard<std::mutex> lock(results_mutex_);
      results_[result.goal_id] = result.code;
    };
  goal_future_ = client_->async_send_goal(goal, options);
  goal_pending_ = true;
  goal_handle_ = nullptr;
}

bool NavGoal::finished(rclcpp_action::ResultCode & code)
{
  if (goal_pending_) {
    if (goal_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return false;
    }
    goal_pending_ = false;
    goal_handle_ = goal_future_.get();
    if (!goal_handle_) {
      code = rclcpp_action::ResultCode::ABORTED;  // rejected
      return true;
    }
  }
  if (!goal_handle_) {
    return false;
  }
  std::lock_guard<std::mutex> lock(results_mutex_);
  const auto it = results_.find(goal_handle_->get_goal_id());
  if (it == results_.end()) {
    return false;
  }
  code = it->second;
  results_.erase(it);
  goal_handle_ = nullptr;
  return true;
}

void NavGoal::cancel()
{
  if (goal_pending_ &&
    goal_future_.wait_for(std::chrono::seconds(1)) == std::future_status::ready)
  {
    goal_handle_ = goal_future_.get();
  }
  goal_pending_ = false;
  if (!goal_handle_) {
    return;
  }
  try {
    auto cancelled = client_->async_cancel_goal(goal_handle_);
    cancelled.wait_for(std::chrono::seconds(1));
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
    // already finished
  }
  goal_handle_ = nullptr;
}
