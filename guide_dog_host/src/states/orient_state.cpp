#include "guide_dog_host/states/orient_state.hpp"

#include <cmath>

#include "guide_dog_host/quotes.hpp"

OrientState::OrientState(HostContextPtr context)
: yasmin::State({"IN_VIEW", "FAR", "NOT_CONFIRMED", "LOST"}), context_(std::move(context))
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string OrientState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  bool confirmed = blackboard->get<bool>(kConfirmedKey);
  // Back from ALIGN or IDENTIFY with a confirmed person: no need to ask again
  if (confirmed) {
    clear_announcement(announce_pub_);
  } else {
    announce(announce_pub_, kOrientQuote);
  }
  RCLCPP_INFO(logger, "ORIENT: turning to track %u.", id);

  auto & heading = *context_->heading;
  heading.reset();
  const double start = context_->node->now().seconds();
  double last_seen = start;
  double last_target = heading.yaw();
  double in_view_since = -1.0;
  HostTrack t;
  RobotPose robot;
  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    const double now = context_->node->now().seconds();
    if (now - start > timeout_) {
      // Ignored from now on: WATCH would pick it again at once and loop
      // (2026-11-03, the robot lying down could not turn: 6 x 20 s)
      RCLCPP_WARN(
        logger, "ORIENT: not faced track %u after %.0f s (can the robot turn?); ignoring it.",
        id, timeout_);
      context_->ignore->add_track(id);
      heading.stop();
      return "LOST";
    }
    if (!context_->tracks->find(id, t, robot)) {
      if (now - last_seen > config.lost_time) {
        RCLCPP_INFO(logger, "ORIENT: track %u gone.", id);
        heading.stop();
        return "LOST";
      }
      heading.step(last_target, config.camera_match);  // keep turning where it was
      rate.sleep();
      continue;
    }
    last_seen = now;
    last_target = heading.yaw() + t.bearing;
    heading.step(last_target, config.camera_match);

    const bool in_view = std::abs(t.bearing) <= config.camera_half_fov;
    CameraPerson person;
    if (in_view && !confirmed &&
      context_->camera->near(last_target, config.camera_match, 0.6, person))
    {
      confirmed = true;
      RCLCPP_INFO(
        logger, "ORIENT: the camera sees a person at track %u (%.1f m, confidence %.2f).",
        id, t.range, person.confidence);
    }
    const bool facing = std::abs(t.bearing) <= facing_;

    if (confirmed && t.range <= config.greet_range) {
      blackboard->set<bool>(kConfirmedKey, true);
      heading.stop();
      return "IN_VIEW";
    }
    if (facing && (confirmed || t.range > config.camera_trust_range)) {
      RCLCPP_INFO(
        logger, "ORIENT: track %u is %.1f m away, going to them (%s).", id, t.range,
        confirmed ? "a person" : "too far to tell yet");
      blackboard->set<bool>(kConfirmedKey, confirmed);
      heading.stop();
      return "FAR";
    }
    if (in_view && t.range <= config.camera_trust_range) {
      if (in_view_since < 0.0) {
        in_view_since = now;
      } else if (now - in_view_since >= config.confirm_time) {
        RCLCPP_INFO(
          logger, "ORIENT: no person at track %u after %.0f s in view (%.1f m): ignoring it; %s.",
          id, config.confirm_time, t.range, context_->camera->describe(last_target).c_str());
        context_->ignore->add_object(t);
        context_->ignore->add_track(id);
        heading.stop();
        return "NOT_CONFIRMED";
      }
    } else {
      in_view_since = -1.0;
    }
    RCLCPP_INFO_THROTTLE(
      logger, *context_->node->get_clock(), 1000,
      "ORIENT %s: track %u at %+.0f deg, %.1f m%s; %s", heading.mode(), id,
      t.bearing * 180.0 / M_PI, t.range, confirmed ? ", a person" : "",
      context_->camera->describe(last_target).c_str());
    rate.sleep();
  }
  heading.stop();
  return "LOST";
}
