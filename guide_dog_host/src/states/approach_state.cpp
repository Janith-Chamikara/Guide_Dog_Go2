#include "guide_dog_host/states/approach_state.hpp"

#include <chrono>
#include <cmath>
#include <limits>

#include "guide_dog_host/quotes.hpp"

ApproachState::ApproachState(HostContextPtr context)
: yasmin::State({"REACHED", "NOT_CONFIRMED", "LEFT", "LOST"}), context_(std::move(context)),
  nav_(context_->node)
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string ApproachState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  bool confirmed = blackboard->get<bool>(kConfirmedKey);
  if (confirmed) {
    announce(announce_pub_, kApproachQuote);
  } else {
    clear_announcement(announce_pub_);  // said once the camera sees a person
  }
  nav_.reset();
  if (!nav_.wait_for_server(std::chrono::seconds(2))) {
    RCLCPP_ERROR(logger, "APPROACH: Nav2 (/navigate_to_pose) is not available.");
    return "LOST";
  }
  RCLCPP_INFO(logger, "APPROACH: walking to track %u.", id);
  blackboard->set<bool>(kApproachedKey, true);  // DECLINE then goes back to the station

  auto & heading = *context_->heading;
  heading.reset();
  const double start = context_->node->now().seconds();
  double last_seen = start;
  double last_send = -1e9;
  double away_since = -1.0;
  double in_view_since = -1.0;
  double goal_px = std::numeric_limits<double>::quiet_NaN();  // the person when the goal was sent
  double goal_py = 0.0;
  bool resend = false;
  bool close = false;
  int aborts = 0;
  HostTrack t;
  RobotPose robot;
  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    rate.sleep();
    const double now = context_->node->now().seconds();
    if (now - start > config.approach_timeout) {
      RCLCPP_WARN(logger, "APPROACH: not there after %.0f s, giving up.", config.approach_timeout);
      context_->ignore->add_track(id);
      return finish("LEFT");
    }
    if (!context_->tracks->find(id, t, robot)) {
      if (now - last_seen > config.lost_time) {
        RCLCPP_INFO(logger, "APPROACH: track %u gone.", id);
        return finish("LOST");
      }
      continue;
    }
    last_seen = now;
    const double target_heading = heading.yaw() + t.bearing;
    const bool in_view = std::abs(t.bearing) <= config.camera_half_fov;

    // The camera keeps checking on the way
    CameraPerson person;
    if (in_view && !confirmed &&
      context_->camera->near(target_heading, config.camera_match, 0.6, person))
    {
      confirmed = true;
      announce(announce_pub_, kApproachQuote);
      RCLCPP_INFO(
        logger, "APPROACH: the camera sees a person at track %u (%.1f m, confidence %.2f).",
        id, t.range, person.confidence);
    }

    // Never follow anyone who walks away
    if (t.closing_speed < -config.leave_speed) {
      if (away_since < 0.0) {
        away_since = now;
      } else if (now - away_since >= config.leave_time) {
        RCLCPP_INFO(logger, "APPROACH: track %u is walking away, not following.", id);
        context_->ignore->add_track(id);
        return finish("LEFT");
      }
    } else {
      away_since = -1.0;
    }

    // Close enough to trust the camera and still no person: not one
    if (!confirmed && in_view && t.range <= config.camera_trust_range) {
      if (in_view_since < 0.0) {
        in_view_since = now;
      } else if (now - in_view_since >= config.confirm_time) {
        RCLCPP_INFO(
          logger, "APPROACH: no person at track %u after %.0f s in view (%.1f m): ignoring it; %s.",
          id, config.confirm_time, t.range, context_->camera->describe(target_heading).c_str());
        context_->ignore->add_object(t);
        context_->ignore->add_track(id);
        return finish("NOT_CONFIRMED");
      }
    } else {
      in_view_since = -1.0;
    }

    // There (a small step back once there still counts): stop and face them
    // while the camera looks
    if (t.range <= config.approach_stop + (close ? 2.0 : 1.0) * reached_margin_) {
      if (!close) {
        close = true;
        nav_.cancel();
        heading.reset();
        RCLCPP_INFO(logger, "APPROACH: %.1f m from track %u.", t.range, id);
      }
      if (confirmed) {
        blackboard->set<bool>(kConfirmedKey, true);
        return finish("REACHED");
      }
      heading.step(target_heading, config.camera_match);
      continue;
    }
    close = false;

    // The goal: approach_stop short of the person, facing them
    const double dx = t.map_x - robot.x;
    const double dy = t.map_y - robot.y;
    const double d = std::max(std::hypot(dx, dy), 1e-3);
    const double gx = t.map_x - dx / d * config.approach_stop;
    const double gy = t.map_y - dy / d * config.approach_stop;
    if (std::hypot(gx - config.station_x, gy - config.station_y) > config.max_leave) {
      RCLCPP_INFO(
        logger, "APPROACH: track %u is more than %.1f m from the station, not going there.",
        id, config.max_leave);
      context_->ignore->add_track(id);
      return finish("LEFT");
    }
    rclcpp_action::ResultCode code;
    if (nav_.finished(code)) {
      if (code == rclcpp_action::ResultCode::ABORTED && ++aborts >= 2) {
        RCLCPP_WARN(logger, "APPROACH: Nav2 failed twice, giving up.");
        return finish("LOST");
      }
      resend = true;  // done (they moved) or failed once: send again
    }
    const bool moved = std::isnan(goal_px) ||
      std::hypot(t.map_x - goal_px, t.map_y - goal_py) >= config.retarget_distance;
    if ((resend || moved) && now - last_send >= config.retarget_period) {
      nav_.send(gx, gy, std::atan2(dy, dx));
      goal_px = t.map_x;
      goal_py = t.map_y;
      last_send = now;
      resend = false;
    }
    RCLCPP_INFO_THROTTLE(
      logger, *context_->node->get_clock(), 1000,
      "APPROACH: track %u %.1f m at %+.0f deg, closing %+.2f m/s%s", id, t.range,
      t.bearing * 180.0 / M_PI, t.closing_speed, confirmed ? ", a person" : "");
  }
  return finish("LOST");
}

std::string ApproachState::finish(const std::string & outcome)
{
  nav_.cancel();
  context_->heading->stop();
  return outcome;
}
