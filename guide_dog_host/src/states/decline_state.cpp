#include "guide_dog_host/states/decline_state.hpp"

#include <chrono>

#include "guide_dog_host/quotes.hpp"

DeclineState::DeclineState(HostContextPtr context)
: yasmin::State({"AT_STATION", "AWAY"}), context_(std::move(context))
{
  tts_client_ = context_->node->create_client<guide_dog_interfaces::srv::Speak>("/speak");
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string DeclineState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto logger = context_->node->get_logger();
  // A waiting IDENTIFY line would otherwise play before this one
  clear_announcement(announce_pub_);
  const auto id = static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey));
  // Not engaged again while the tracker follows them
  context_->ignore->add_track(id);
  const bool approached = blackboard->contains(kApproachedKey) &&
    blackboard->get<bool>(kApproachedKey);
  RCLCPP_INFO(
    logger, "DECLINE: track %u is not an enrolled person; %s.", id,
    approached ? "going back to the station" : "watching again");

  if (!tts_client_->wait_for_service(std::chrono::seconds(3))) {
    RCLCPP_ERROR(logger, "DECLINE: /speak is not available.");
  } else {
    auto request = std::make_shared<guide_dog_interfaces::srv::Speak::Request>();
    request->text = kDeclineQuote;
    auto future = tts_client_->async_send_request(request);
    // The executor thread handles the reply; never spin here
    while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
      if (!rclcpp::ok()) {
        return "AT_STATION";
      }
    }
    if (!future.get()->success) {
      RCLCPP_WARN(logger, "DECLINE: tts_node reported a failure.");
    }
  }
  return approached ? "AWAY" : "AT_STATION";
}
