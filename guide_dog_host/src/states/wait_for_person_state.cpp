#include "guide_dog_host/states/wait_for_person_state.hpp"

#include <chrono>
#include <cmath>
#include <iterator>
#include <vector>

#include "guide_dog_host/quotes.hpp"

WaitForPersonState::WaitForPersonState(HostContextPtr context)
: yasmin::State({"BACK", "GAVE_UP"}), context_(std::move(context))
{
  tts_client_ = context_->node->create_client<guide_dog_interfaces::srv::Speak>("/speak");
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string WaitForPersonState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  auto & heading = *context_->heading;
  heading.reset();
  heading.wait_until_still();  // Nav2 has just stopped the walk

  announce(
    announce_pub_, fill_quote(kLagQuotes[next_line_], config.destination_name));
  next_line_ = (next_line_ + 1) % std::size(kLagQuotes);

  auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  bool seen = blackboard->get<bool>(kFollowerSeenKey);
  double px = seen ? blackboard->get<double>(kFollowerXKey) : 0.0;
  double py = seen ? blackboard->get<double>(kFollowerYKey) : 0.0;
  // Never seen during GUIDE: look back along the way it came
  const double look_back = std::remainder(heading.yaw() + M_PI, 2.0 * M_PI);
  RCLCPP_INFO(
    logger, "WAIT_FOR_PERSON: waiting for track %u%s.", id,
    seen ? "" : " (not seen while walking: looking back)");

  const double start = context_->node->now().seconds();
  bool nudged = false;
  std::vector<HostTrack> tracks;
  RobotPose robot;
  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    rate.sleep();
    const double now = context_->node->now().seconds();

    double target = look_back;
    if (context_->tracks->snapshot(tracks, robot)) {
      const HostTrack * person = nullptr;
      for (const HostTrack & tr : tracks) {
        if (tr.id == id) {
          person = &tr;
        }
      }
      if (!person) {
        // Someone person-shaped close by: most likely them under a new ID
        for (const HostTrack & tr : tracks) {
          if (tr.candidate && tr.range <= config.back_range &&
            (!person || tr.range < person->range))
          {
            person = &tr;
          }
        }
        if (person) {
          RCLCPP_INFO(
            logger, "WAIT_FOR_PERSON: track %u is gone; taking track %u, %.1f m away, for them.",
            id, person->id, person->range);
          id = person->id;
          blackboard->set<int>(kTargetTrackKey, static_cast<int>(id));
          context_->ignore->add_track(id);  // served, like the first one
        }
      }
      if (person) {
        seen = true;
        px = person->map_x;
        py = person->map_y;
        if (person->range <= config.back_range) {
          heading.stop();
          announce(announce_pub_, kBackQuote);
          blackboard->set<bool>(kResumedKey, true);
          RCLCPP_INFO(
            logger, "WAIT_FOR_PERSON: track %u is back (%.1f m) after %.0f s.", id,
            person->range, now - start);
          return "BACK";
        }
      }
      if (seen) {
        target = std::remainder(
          heading.yaw() + std::atan2(py - robot.y, px - robot.x) - robot.yaw, 2.0 * M_PI);
      }
    }

    if (now - start >= config.follow_give_up) {
      heading.stop();
      RCLCPP_INFO(
        logger, "WAIT_FOR_PERSON: track %u did not come back in %.0f s, giving up.", id,
        config.follow_give_up);
      if (tts_client_->wait_for_service(std::chrono::seconds(3))) {
        auto request = std::make_shared<guide_dog_interfaces::srv::Speak::Request>();
        request->text = kGiveUpQuote;
        auto future = tts_client_->async_send_request(request);
        // The executor thread handles the reply; never spin here
        while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
          if (!rclcpp::ok()) {
            break;
          }
        }
      }
      return "GAVE_UP";
    }

    if (!nudged && now - start >= config.follow_nudge_after) {
      nudged = true;
      announce(announce_pub_, kNudgeQuote);
      RCLCPP_INFO(logger, "WAIT_FOR_PERSON: calling track %u again.", id);
    }

    // Face them (or look back) while waiting
    heading.step(target, config.camera_match);
    if (seen) {
      RCLCPP_INFO_THROTTLE(
        logger, *context_->node->get_clock(), 2000,
        "WAIT_FOR_PERSON %s: track %u, %.0f s.", heading.mode(), id, now - start);
    }
  }
  heading.stop();
  return "GAVE_UP";
}
