#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Keeps facing the person and waits for face recognition to name them
// (perception:=face publishes enrolled names on /detected_face). Writes the
// name to the blackboard (guest_name) but not to the log. Outcomes:
//   IDENTIFIED      an enrolled name at the person's heading: GREET
//   NOT_IDENTIFIED  none within identify_timeout: GREET, without a name
//   LOST_FACE       no detection for timeout_sec_, the track still there: ORIENT
//   LOST            no detection and no track: RETURN
class IdentifyState : public yasmin::State
{
public:
  explicit IdentifyState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  AnnouncePublisher::SharedPtr announce_pub_;
  const double heading_tol_ = 0.09;  // rad (5 deg)
  const double stale_sec_ = 0.6;
  const double timeout_sec_ = 2.5;
};
