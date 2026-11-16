#include "guide_dog_host/states/idle_state.hpp"

#include <chrono>
#include <thread>

#include "guide_dog_host/quotes.hpp"

IdleState::IdleState(HostContextPtr context)
: yasmin::State({"START"}), context_(std::move(context))
{
  service_ = context_->node->create_service<std_srvs::srv::Trigger>(
    "/start_mission",
    std::bind(&IdleState::on_start, this, std::placeholders::_1, std::placeholders::_2));
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string IdleState::execute(yasmin::Blackboard::SharedPtr /*blackboard*/)
{
  RCLCPP_INFO(context_->node->get_logger(), "IDLE: waiting for /start_mission.");
  start_requested_ = false;
  bool announced = false;
  while (rclcpp::ok() && !start_requested_) {
    // At launch tts_node may not be up yet, and an unheard line is lost
    if (!announced && announce_pub_->get_subscription_count() > 0) {
      announce(announce_pub_, kIdleQuote);
      announced = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!rclcpp::ok()) {
    return "START";  // shutting down: the state machine is being cancelled
  }
  RCLCPP_INFO(context_->node->get_logger(), "IDLE: start received, going to the station.");
  return "START";
}

void IdleState::on_start(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>/*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  start_requested_ = true;
  response->success = true;
  response->message = "Host mode started: going to the station.";
}
