#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <future>
#include <map>
#include <mutex>
#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Walks to a person who stopped further away and stops approach_stop in front
// of them, facing them (plan section 6, APPROACH). A Nav2 goal 2 m short of
// the person, sent again when they move retarget_distance (at most once per
// retarget_period), so Nav2 plans around furniture and stops for obstacles.
// Not a yasmin ActionState: that sends one goal per state. The camera keeps
// checking on the way. It never follows anyone. Outcomes:
//   REACHED        close enough and a person: ALIGN
//   NOT_CONFIRMED  close enough to trust the camera, in view for
//                  confirm_time, no person: ignored; RETURN
//   LEFT           walking away for leave_time, the goal would be more than
//                  max_leave from the station, or approach_timeout: RETURN
//   LOST           the track is gone for lost_time, or Nav2 failed twice: RETURN
class ApproachState : public yasmin::State
{
public:
  explicit ApproachState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void send_goal(double x, double y, double yaw);
  // True once the current goal has a result (code); a rejected goal counts as aborted
  bool goal_finished(rclcpp_action::ResultCode & code);
  void cancel_goal();
  std::string finish(const std::string & outcome);

  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::shared_future<GoalHandle::SharedPtr> goal_future_;
  GoalHandle::SharedPtr goal_handle_;
  bool goal_pending_ = false;  // sent, not yet accepted or rejected
  // Results by goal ID, from the result callback (executor thread)
  std::mutex results_mutex_;
  std::map<rclcpp_action::GoalUUID, rclcpp_action::ResultCode> results_;

  const double reached_margin_ = 0.5;  // within approach_stop + this: there
};
