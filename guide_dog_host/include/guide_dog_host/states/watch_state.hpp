#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <cstdint>
#include <map>
#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Stands at the station and watches the LiDAR tracks for someone to serve
// (plan section 7). A track qualifies when it is a candidate (person-shaped)
// within engage_range, has moved at least min_travel since it was first seen
// (furniture never does), is not on the ignore list, and:
//   1. walked up and stopped within stop_range, or
//   2. is coming towards the robot (closing faster than approach_speed, on a
//      path passing within approach_miss of it) within approach_range, or
//   3. stopped further away, within far_stop_range.
// Of those it takes the lowest number, then the one waiting longest, then the
// nearest; the others keep their place in the queue (the time they first
// qualified) while they still qualify. Writes the track ID to the blackboard
// and returns CANDIDATE. The camera plays no part here.
class WatchState : public yasmin::State
{
public:
  explicit WatchState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  // 0 if the track does not qualify, else its rule (1-3 above)
  int qualify(const HostTrack & track, double now);

  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  std::map<std::uint32_t, double> closing_since_;    // when it started coming closer (s)
  std::map<std::uint32_t, double> qualified_since_;  // when it first qualified: the queue
};
