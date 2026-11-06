#include "guide_dog_host/states/arrive_state.hpp"

#include <chrono>

#include "guide_dog_host/quotes.hpp"

ArriveState::ArriveState(HostContextPtr context)
: yasmin::State({"DONE"}), context_(std::move(context))
{
  tts_client_ = context_->node->create_client<guide_dog_interfaces::srv::Speak>("/speak");
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string ArriveState::execute(yasmin::Blackboard::SharedPtr /*blackboard*/)
{
  const auto logger = context_->node->get_logger();
  RCLCPP_INFO(logger, "ARRIVE: at the destination.");
  clear_announcement(announce_pub_);  // a waiting GUIDE line must not play after this

  if (!tts_client_->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_WARN(logger, "ARRIVE: /speak is not available.");
    return "DONE";
  }
  auto request = std::make_shared<guide_dog_interfaces::srv::Speak::Request>();
  request->text = fill_quote(kArriveQuote, context_->config.destination_name);
  auto future = tts_client_->async_send_request(request);
  while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      break;
    }
  }
  return "DONE";
}
