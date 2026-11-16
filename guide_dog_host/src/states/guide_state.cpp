#include "guide_dog_host/states/guide_state.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>

#include "guide_dog_host/quotes.hpp"

GuideState::GuideState(HostContextPtr context)
: yasmin::State({"ARRIVED", "LAGGING", "FAILED"}), context_(std::move(context)),
  nav_(context_->node)
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string GuideState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  // Walking on after WAIT_FOR_PERSON: no line of its own, and no clearing
  // either, since the waiting line is its "Great, let's go!" (tts_node keeps
  // only the newest waiting line, so a clear would drop it)
  const bool resumed = blackboard->contains(kResumedKey) && blackboard->get<bool>(kResumedKey);
  blackboard->set<bool>(kResumedKey, false);
  if (!resumed) {
    announce(announce_pub_, fill_quote(kGuideQuote, config.destination_name));
  }
  RCLCPP_INFO(
    logger, "GUIDE: %s to %s (%.2f, %.2f).", resumed ? "walking on" : "walking",
    config.destination_name.c_str(), config.destination_x, config.destination_y);

  nav_.reset();
  if (!nav_.wait_for_server(std::chrono::seconds(2))) {
    RCLCPP_ERROR(logger, "GUIDE: Nav2 (/navigate_to_pose) is not available.");
    return "FAILED";
  }
  nav_.send(config.destination_x, config.destination_y, config.destination_yaw);

  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  blackboard->set<bool>(kFollowerSeenKey, false);
  const double start = context_->node->now().seconds();
  double last_seen = start;
  double far_since = -1.0;
  int aborts = 0;
  HostTrack t;
  RobotPose robot;
  rclcpp::Rate rate(20);
  while (rclcpp::ok()) {
    rate.sleep();
    const double now = context_->node->now().seconds();

    rclcpp_action::ResultCode code;
    if (nav_.finished(code)) {
      if (code == rclcpp_action::ResultCode::SUCCEEDED) {
        return "ARRIVED";
      }
      if (code == rclcpp_action::ResultCode::ABORTED && ++aborts < 2) {
        RCLCPP_WARN(logger, "GUIDE: Nav2 aborted, sending the goal again.");
        nav_.send(config.destination_x, config.destination_y, config.destination_yaw);
        continue;
      }
      RCLCPP_WARN(
        logger, "GUIDE: Nav2 %s, going back.",
        code == rclcpp_action::ResultCode::ABORTED ? "failed twice" : "cancelled the walk");
      return "FAILED";
    }
    if (!config.follow_check) {
      continue;
    }

    // Is the person following?
    const bool found = context_->tracks->find(id, t, robot);
    if (found) {
      last_seen = now;
      blackboard->set<bool>(kFollowerSeenKey, true);
      blackboard->set<double>(kFollowerXKey, t.map_x);
      blackboard->set<double>(kFollowerYKey, t.map_y);
    }
    if (now - start < config.follow_grace) {
      continue;
    }
    char why[64] = "";
    if (found) {
      if (t.range <= config.follow_range) {
        far_since = -1.0;
      } else if (far_since < 0.0) {
        far_since = now;
      } else if (now - far_since >= config.follow_lag_time) {
        std::snprintf(why, sizeof(why), "%.1f m away", t.range);
      }
    } else if (now - last_seen > config.follow_lost_time) {
      std::snprintf(why, sizeof(why), "not seen for %.0f s", now - last_seen);
    }
    if (why[0] != '\0') {
      RCLCPP_INFO(logger, "GUIDE: track %u is %s: waiting for them.", id, why);
      nav_.cancel();
      return "LAGGING";
    }
    if (found) {
      RCLCPP_INFO_THROTTLE(
        logger, *context_->node->get_clock(), 2000, "GUIDE: track %u %.1f m at %+.0f deg.", id,
        t.range, t.bearing * 180.0 / M_PI);
    }
  }
  nav_.cancel();
  return "FAILED";
}
