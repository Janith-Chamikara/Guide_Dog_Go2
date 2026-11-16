#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"
#include "guide_dog_host/nav_goal.hpp"

// Walks to the destination (destination_x/y/yaw) with Nav2 and, with
// follow_check on, checks with the LiDAR that the greeted person follows
// (plan phase 6). After follow_grace (they need a moment to start walking),
// their track further than follow_range for follow_lag_time, or not seen for
// follow_lost_time, cancels the walk. Not a yasmin ActionState, so it can
// watch the person and cancel the goal from its own loop (NavGoal). Outcomes:
//   ARRIVED  at the destination: ARRIVE
//   LAGGING  the person fell behind: WAIT_FOR_PERSON, which comes back here
//            (a new goal, no line) once they are close again
//   FAILED   Nav2 failed twice or is not there: RETURN
class GuideState : public yasmin::State
{
public:
  explicit GuideState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  NavGoal nav_;
};
