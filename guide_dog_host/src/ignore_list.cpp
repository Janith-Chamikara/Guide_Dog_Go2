#include "guide_dog_host/ignore_list.hpp"

#include <algorithm>
#include <cmath>

IgnoreList::IgnoreList(double radius, double gone_time)
: radius_(radius), gone_time_(gone_time)
{
}

void IgnoreList::add_track(std::uint32_t id)
{
  ids_.insert(id);
}

void IgnoreList::add_object(const HostTrack & track)
{
  IgnoredObject object;
  object.x = track.map_x;
  object.y = track.map_y;
  objects_.push_back(object);
}

bool IgnoreList::at(const IgnoredObject & object, double x, double y) const
{
  return std::hypot(x - object.x, y - object.y) <= radius_;
}

bool IgnoreList::ignored(const HostTrack & track) const
{
  if (ids_.count(track.id)) {
    return true;
  }
  for (const IgnoredObject & o : objects_) {
    if (at(o, track.first_map_x, track.first_map_y) && at(o, track.map_x, track.map_y)) {
      return true;
    }
  }
  return false;
}

void IgnoreList::update(const std::vector<HostTrack> & tracks, double now)
{
  for (auto it = ids_.begin(); it != ids_.end(); ) {
    const std::uint32_t id = *it;
    const bool alive = std::any_of(
      tracks.begin(), tracks.end(), [id](const HostTrack & t) {return t.id == id;});
    it = alive ? std::next(it) : ids_.erase(it);
  }
  for (IgnoredObject & o : objects_) {
    const bool occupied = std::any_of(
      tracks.begin(), tracks.end(), [&](const HostTrack & t) {return at(o, t.map_x, t.map_y);});
    if (occupied) {
      o.empty_since = -1.0;
    } else if (o.empty_since < 0.0) {
      o.empty_since = now;
    }
  }
  objects_.erase(
    std::remove_if(
      objects_.begin(), objects_.end(),
      [&](const IgnoredObject & o) {
        return o.empty_since >= 0.0 && now - o.empty_since > gone_time_;
      }),
    objects_.end());
}
