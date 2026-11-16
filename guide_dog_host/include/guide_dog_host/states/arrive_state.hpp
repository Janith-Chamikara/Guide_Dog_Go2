#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"
#include "guide_dog_interfaces/srv/speak.hpp"

// Says goodbye at the destination (/speak), then RETURN
class ArriveState : public yasmin::State
{
public:
  explicit ArriveState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  HostContextPtr context_;
  rclcpp::Client<guide_dog_interfaces::srv::Speak>::SharedPtr tts_client_;
  AnnouncePublisher::SharedPtr announce_pub_;
};
