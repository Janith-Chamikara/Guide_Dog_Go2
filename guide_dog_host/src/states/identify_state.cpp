#include "guide_dog_host/states/identify_state.hpp"

#include "guide_dog_host/quotes.hpp"

namespace
{
// "Person" (face not checked) and "Unknown" (face matches no one) are not names
bool enrolled(const std::string & name)
{
  return !name.empty() && name != "Person" && name != "Unknown";
}
}  // namespace

IdentifyState::IdentifyState(HostContextPtr context)
: yasmin::State({"IDENTIFIED", "NOT_IDENTIFIED", "LOST_FACE", "LOST"}),
  context_(std::move(context))
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string IdentifyState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  announce(announce_pub_, kIdentifyQuote);
  blackboard->set<std::string>(kGuestNameKey, "");

  auto & heading = *context_->heading;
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
      if (enrolled(person.name)) {
        // The name stays out of the log (it is personal data)
        RCLCPP_INFO(logger, "IDENTIFY: an enrolled person, after %.1f s.", now - start);
        blackboard->set<std::string>(kGuestNameKey, person.name);
        heading.stop();
        return "IDENTIFIED";
      }
    } else if (have_track) {
      target = heading.yaw() + t.bearing;
    }
    if (now - last_seen > timeout_sec_) {
      RCLCPP_INFO(logger, "IDENTIFY: no detection for %.1f s.", now - last_seen);
      heading.stop();
      return have_track ? "LOST_FACE" : "LOST";
    }
    if (now - start >= config.identify_timeout) {
      RCLCPP_INFO(
        logger, "IDENTIFY: no enrolled face in %.0f s, greeting without a name.",
        config.identify_timeout);
      heading.stop();
      return "NOT_IDENTIFIED";
    }
    heading.step(target, heading_tol_);  // keep facing them
  }
  heading.stop();
  return "LOST";
}
