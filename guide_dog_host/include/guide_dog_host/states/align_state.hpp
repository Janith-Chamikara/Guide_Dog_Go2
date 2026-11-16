#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Centres the confirmed person in the camera image, like guide_dog_mission's
// ALIGN: each detection becomes a heading in the IMU yaw frame and the
// HeadingController turns to it. It takes the detection at the LiDAR
// track's heading (any detection once the track is gone), and turns to the
// track while the camera has none. Outcomes:
//   ALIGNED    heading within 5 deg, a fresh frame with the person near the
//              center (or still seen after max_align_sec_): IDENTIFY
//   LOST_FACE  no detection for timeout_sec_, the track still there: ORIENT
//   LOST       no detection and no track: RETURN
class AlignState : public yasmin::State
{
public:
  explicit AlignState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  const double heading_tol_ = 0.09;   // rad (5 deg), as in guide_dog_mission
  const double offset_tol_ = 0.15;    // a fresh frame this close to the center confirms it
  const double stale_sec_ = 0.6;      // older detections do not count
  const double timeout_sec_ = 2.5;    // no detection this long: lost
  const double max_align_sec_ = 10.0; // stop following a moving person after this
};
