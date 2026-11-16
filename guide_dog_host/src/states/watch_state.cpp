#include "guide_dog_host/states/watch_state.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

#include "guide_dog_host/quotes.hpp"

namespace
{
const char * const kRuleNames[] = {
  "", "walked up and stopped", "is coming towards me", "stopped further away"};
}  // namespace

WatchState::WatchState(HostContextPtr context)
: yasmin::State({"CANDIDATE"}), context_(std::move(context))
{
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string WatchState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto & config = context_->config;
  const auto logger = context_->node->get_logger();
  // The line only on arriving at the station, not after a false alarm
  if (blackboard->contains(kAtStationKey) && blackboard->get<bool>(kAtStationKey)) {
    announce(announce_pub_, fill_quote(kWatchQuote, config.destination_name));
    blackboard->set<bool>(kAtStationKey, false);
  } else {
    clear_announcement(announce_pub_);
  }
  blackboard->set<int>(kTargetTrackKey, -1);
  blackboard->set<bool>(kConfirmedKey, false);
  blackboard->set<std::string>(kGuestNameKey, "");
  blackboard->set<bool>(kApproachedKey, false);
  RCLCPP_INFO(
    logger, "WATCH: waiting for someone to come%s.", config.watch_only ?
    " (watch_only: only logging)" : "");

  std::vector<HostTrack> tracks;
  RobotPose robot;
  std::uint32_t shown_id = 0;  // watch_only: the choice last logged
  int shown_rule = 0;
  rclcpp::Rate rate(10);
  while (rclcpp::ok()) {
    rate.sleep();
    const double now = context_->node->now().seconds();
    if (!context_->tracks->snapshot(tracks, robot)) {
      RCLCPP_WARN_THROTTLE(
        logger, *context_->node->get_clock(), 10000,
        "WATCH: no LiDAR tracks or no map -> base_link (last tracks %.1f s ago). Is "
        "lidar_tracker running and the initial pose set?", context_->tracks->age());
      continue;
    }
    context_->ignore->update(tracks, now);

    // The best: lowest rule, then waiting longest, then nearest
    const HostTrack * best = nullptr;
    int best_rule = 0;
    std::tuple<int, double, double> best_key;
    std::size_t queued = 0;
    std::map<std::uint32_t, double> still_qualified;
    for (const HostTrack & t : tracks) {
      const int rule = qualify(t, now);
      if (rule == 0) {
        continue;
      }
      const auto it = qualified_since_.find(t.id);
      const double since = it == qualified_since_.end() ? now : it->second;
      still_qualified[t.id] = since;
      ++queued;
      const auto key = std::make_tuple(rule, since, t.range);
      if (!best || key < best_key) {
        best = &t;
        best_rule = rule;
        best_key = key;
      }
    }
    qualified_since_ = still_qualified;  // leaving the queue: no longer qualifying
    for (auto it = closing_since_.begin(); it != closing_since_.end(); ) {
      const std::uint32_t id = it->first;
      const bool alive = std::any_of(
        tracks.begin(), tracks.end(), [id](const HostTrack & t) {return t.id == id;});
      it = alive ? std::next(it) : closing_since_.erase(it);
    }

    if (!best) {
      if (config.watch_only && shown_id != 0) {
        RCLCPP_INFO(logger, "WATCH (watch_only): nobody to engage now.");
        shown_id = 0;
      }
      continue;
    }
    if (config.watch_only) {
      if (best->id != shown_id || best_rule != shown_rule) {
        RCLCPP_INFO(
          logger, "WATCH (watch_only): would engage track %u, which %s: %.1f m at %+.0f deg, "
          "walked %.1f m, closing %.2f m/s; %zu in the queue.", best->id, kRuleNames[best_rule],
          best->range, best->bearing * 180.0 / M_PI, best->travelled, best->closing_speed, queued);
        shown_id = best->id;
        shown_rule = best_rule;
      }
      continue;
    }
    RCLCPP_INFO(
      logger, "WATCH: track %u %s: %.1f m at %+.0f deg, walked %.1f m; %zu in the queue.",
      best->id, kRuleNames[best_rule], best->range, best->bearing * 180.0 / M_PI,
      best->travelled, queued);
    blackboard->set<int>(kTargetTrackKey, static_cast<int>(best->id));
    return "CANDIDATE";
  }
  return "CANDIDATE";  // shutting down
}

int WatchState::qualify(const HostTrack & track, double now)
{
  const auto & config = context_->config;
  if (!track.candidate || track.range > config.engage_range ||
    track.travelled < config.min_travel || context_->ignore->ignored(track))
  {
    closing_since_.erase(track.id);
    return 0;
  }
  // Coming closer, heading for the robot: its straight path passes within
  // approach_miss. "More towards it than sideways" was not enough: walking a
  // straight line past at 2.4 m, the start of each pass closes in at ~0.45
  // m/s against ~0.7 m/s sideways (synthetic scene passby), yet the path
  // misses the robot by 2.3 m.
  const double miss = track.speed > 1e-3 ?
    track.range * track.sideways_speed / track.speed : track.range;
  const bool coming = track.closing_speed > config.approach_speed &&
    miss <= config.approach_miss;
  if (coming) {
    closing_since_.emplace(track.id, now);
  } else {
    closing_since_.erase(track.id);
  }

  if (track.range <= config.stop_range && track.slow_for >= config.stop_time) {
    return 1;
  }
  if (coming && track.range <= config.approach_range &&
    now - closing_since_[track.id] >= config.approach_time)
  {
    return 2;
  }
  if (track.range <= config.far_stop_range && track.slow_for >= config.far_stop_time) {
    return 3;
  }
  return 0;
}
