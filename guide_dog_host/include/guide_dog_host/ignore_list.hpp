#pragma once

#include <cstdint>
#include <set>
#include <vector>

#include "guide_dog_host/types.hpp"

// Whom WATCH does not engage (plan section 7.4). It ignores objects, not
// places, and has no timers: an entry lasts as long as its reason.
//  - Track IDs (served, walked away, rejected) until the track ends.
//  - Objects the camera rejected (a coat stand): their map spot. Matches only
//    a track that first appeared inside that spot and is still there, which
//    is the same object after its track restarted. A track that walked in
//    from outside is never matched, so a person standing next to the coat
//    stand is checked as usual. Dropped once nothing has been at the spot
//    for gone_time (the object was moved away).
// Used by the states only (one thread), so no lock.
class IgnoreList
{
public:
  IgnoreList(double radius, double gone_time);

  void add_track(std::uint32_t id);
  void add_object(const HostTrack & track);
  bool ignored(const HostTrack & track) const;
  // Forgets ended tracks and objects that are gone; now in s
  void update(const std::vector<HostTrack> & tracks, double now);

private:
  bool at(const IgnoredObject & object, double x, double y) const;

  double radius_;
  double gone_time_;
  std::set<std::uint32_t> ids_;
  std::vector<IgnoredObject> objects_;
};
