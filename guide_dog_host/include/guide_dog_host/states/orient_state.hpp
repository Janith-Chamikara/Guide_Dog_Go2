#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Turns in place to the chosen LiDAR track and lets the camera check that it
// is a person: a camera detection at the track's heading (within
// camera_match). The heading comes from the LiDAR at 10 Hz, so the turn
// follows a person who moves. Outcomes:
//   IN_VIEW        a person, within greet_range: ALIGN
//   FAR            further away, now faced: APPROACH. Either the camera saw a
//                  person, or the track is beyond camera_trust_range, where a
//                  "no person" from the camera does not count yet.
//   NOT_CONFIRMED  in view for confirm_time within camera_trust_range and no
//                  person: the object goes on the ignore list; WATCH
//   LOST           the track is gone for lost_time: WATCH
class OrientState : public yasmin::State
{
public:
  explicit OrientState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  const double facing_ = 0.26;     // rad (15 deg): the robot faces the track
  const double timeout_ = 20.0;    // s: give up turning after this
};
