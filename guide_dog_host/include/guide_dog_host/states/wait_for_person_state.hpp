#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <cstddef>
#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"
#include "guide_dog_interfaces/srv/speak.hpp"

// The person stopped following during GUIDE (plan phase 6, the user's
// choices 2026-11-12). The robot stands still, turns to where the LiDAR last
// saw them (or looks back) and calls them with one of kLagQuotes in turn;
// after follow_nudge_after it says kNudgeQuote (no wave: on the robot it
// looked odd while waiting, 2026-11-12). It never walks
// towards them. If their track is gone, the nearest candidate within
// back_range is taken for them (a track can get a new ID behind a door).
// Outcomes:
//   BACK     within back_range: "Great, let's go!", GUIDE walks on
//   GAVE_UP  not back after follow_give_up: "Okay, maybe next time!", RETURN
class WaitForPersonState : public yasmin::State
{
public:
  explicit WaitForPersonState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  rclcpp::Client<guide_dog_interfaces::srv::Speak>::SharedPtr tts_client_;
  AnnouncePublisher::SharedPtr announce_pub_;
  std::size_t next_line_ = 0;  // kLagQuotes in turn, over visits too
};
