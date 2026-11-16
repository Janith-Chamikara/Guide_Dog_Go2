#include "guide_dog_host/states/greet_state.hpp"

#include <chrono>

#include "guide_dog_host/quotes.hpp"

GreetState::GreetState(HostContextPtr context)
: yasmin::State({"SPOKEN", "FAILED"}), context_(std::move(context))
{
  tts_client_ = context_->node->create_client<guide_dog_interfaces::srv::Speak>("/speak");
  announce_pub_ = create_announce_publisher(context_->node);
}

std::string GreetState::execute(yasmin::Blackboard::SharedPtr blackboard)
{
  const auto logger = context_->node->get_logger();
  // A waiting IDENTIFY line would otherwise play before the greeting
  clear_announcement(announce_pub_);
  context_->ignore->add_track(static_cast<std::uint32_t>(blackboard->get<int>(kTargetTrackKey)));

  const auto & config = context_->config;
  const std::string name = blackboard->get<std::string>(kGuestNameKey);
  const bool say_name = !name.empty() && config.speak_names;
  auto request = std::make_shared<guide_dog_interfaces::srv::Speak::Request>();
  request->text =
    fill_quote(say_name ? kGreetNamed : kGreetUnnamed, config.destination_name, name);
  RCLCPP_INFO(
    logger, "GREET: greeting %s.", say_name ? "by name" :
    (name.empty() ? "without a name" : "without the name (speak_names off)"));

  // First, so the paw goes up with the words
  const bool waving = config.greet_wave && context_->wave->start("GREET");

  std::string outcome = "SPOKEN";
  if (!tts_client_->wait_for_service(std::chrono::seconds(3))) {
    RCLCPP_ERROR(logger, "GREET: /speak is not available, guiding without a greeting.");
    outcome = "FAILED";
  } else {
    auto future = tts_client_->async_send_request(request);
    // The executor thread handles the reply; never spin here
    while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
      if (!rclcpp::ok()) {
        return "FAILED";
      }
    }
    if (!future.get()->success) {
      RCLCPP_WARN(logger, "GREET: tts_node reported a failure.");
      outcome = "FAILED";
    }
  }
  // GUIDE must not walk while the paw is still up
  if (waving) {
    context_->wave->finish("GREET", config.wave_timeout, config.wave_settle);
  }
  return outcome;
}
