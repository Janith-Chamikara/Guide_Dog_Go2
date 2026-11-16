#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"
#include "guide_dog_interfaces/srv/speak.hpp"

// Greets the person through /speak (returns once the words have played),
// naming the destination. Says the recognised name only with speak_names on:
// tts_node's default voice sends each new line's text, the name included, to
// Google. From here on the track is served: WATCH never engages it again.
//
// With greet_wave on, the robot also waves a front paw (PawWave) while it
// speaks, and GUIDE walks only once the wave is over.
class GreetState : public yasmin::State
{
public:
  explicit GreetState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  rclcpp::Client<guide_dog_interfaces::srv::Speak>::SharedPtr tts_client_;
  AnnouncePublisher::SharedPtr announce_pub_;
};
