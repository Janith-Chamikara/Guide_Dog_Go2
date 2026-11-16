#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"
#include "guide_dog_interfaces/srv/speak.hpp"

// IDENTIFY found no enrolled face: the robot is not looking for this person.
// Says so through /speak (returns once the words have played, so it does not
// walk off mid-sentence) and ignores the track while the tracker follows it.
// AWAY → RETURN if APPROACH walked it away from the station, else AT_STATION
// → WATCH.
class DeclineState : public yasmin::State
{
public:
  explicit DeclineState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  rclcpp::Client<guide_dog_interfaces::srv::Speak>::SharedPtr tts_client_;
  AnnouncePublisher::SharedPtr announce_pub_;
};
