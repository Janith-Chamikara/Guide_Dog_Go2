#include "guide_dog_host/states/align_state.hpp"

#include <cmath>

#include "guide_dog_host/quotes.hpp"

AlignState::AlignState(HostContextPtr context)
: yasmin::State({"ALIGNED", "LOST_FACE", "LOST"}), context_(std::move(context))
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string AlignState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  announce(announce_pub_, kAlignQuote);

  auto & heading = *context_->heading;
  heading.wait_until_still();  // APPROACH may have just stopped walking
  heading.reset();
  const double start = context_->node->now().seconds();
  double last_seen = start;
  HostTrack t;
  RobotPose robot;
  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    rate.sleep();
    const double now = context_->node->now().seconds();
    const bool have_track = context_->tracks->find(id, t, robot);
    CameraPerson person;
    const bool seen = have_track ?
      context_->camera->near(
      heading.yaw() + t.bearing, 1.5 * config.camera_match, stale_sec_, person) :
      context_->camera->latest(stale_sec_, person);
    double target = heading.yaw();
    if (seen) {
      last_seen = now;
      target = person.heading;
    } else if (have_track) {
      target = heading.yaw() + t.bearing;
    }
    if (now - last_seen > timeout_sec_) {
      RCLCPP_INFO(logger, "ALIGN: no detection for %.1f s.", now - last_seen);
      heading.stop();
      return have_track ? "LOST_FACE" : "LOST";
    }
    const bool settled = heading.step(target, heading_tol_);
    if (settled && seen && std::abs(person.offset) <= offset_tol_) {
      RCLCPP_INFO(
        logger, "ALIGN: centred (offset %.2f) after %.1f s.", person.offset, now - start);
      heading.stop();
      return "ALIGNED";
    }
    if (now - start > max_align_sec_) {
      heading.stop();
      if (seen) {
        RCLCPP_WARN(logger, "ALIGN: not centred after %.0f s, going on.", max_align_sec_);
        return "ALIGNED";
      }
      return have_track ? "LOST_FACE" : "LOST";
    }
    RCLCPP_INFO_THROTTLE(
      logger, *context_->node->get_clock(), 500, "ALIGN %s: offset %+.2f, seen %.1f s ago",
      heading.mode(), seen ? person.offset : 0.0, now - last_seen);
  }
  heading.stop();
  return "LOST";
}
