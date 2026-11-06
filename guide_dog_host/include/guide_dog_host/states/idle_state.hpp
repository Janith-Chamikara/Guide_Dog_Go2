#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>

#include <atomic>
#include <memory>
#include <string>

#include "guide_dog_host/announce.hpp"
#include "guide_dog_host/context.hpp"

// Waits for /start_mission. Only one FSM may run: main_fsm (patrol) offers
// the same service.
class IdleState : public yasmin::State
{
public:
  explicit IdleState(HostContextPtr context);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  void on_start(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  HostContextPtr context_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
  AnnouncePublisher::SharedPtr announce_pub_;
  std::atomic<bool> start_requested_{false};
};
