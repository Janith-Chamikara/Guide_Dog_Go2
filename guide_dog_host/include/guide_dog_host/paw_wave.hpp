#pragma once

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cstdint>
#include <string>

#include "guide_dog_host/unitree_api_stats.hpp"

// The Go2's front-paw wave (the sport API's Hello, api 1016), used by GREET
// (WAIT_FOR_PERSON waved too until 2026-11-12). Measured 2026-11-05
// (tools/emote): the robot replies on /api/sport/response when the wave is
// over, ~4.7 s after the request, and mode/progress in /sportmodestate stay
// 0, so the reply is the only end signal. While the paw is up the robot
// pitches ~17 deg and its own legs show in /scan at 0.25-0.36 m.
class PawWave
{
public:
  explicit PawWave(const rclcpp::Node::SharedPtr & node);
  // Sends the wave once the cmd_vel bridge has been quiet; false if it was
  // not sent. who: the state, for the log
  bool start(const std::string & who);
  // Waits for the robot's reply to the wave (at most timeout s), then settle
  // s so the costmap clears the raised paw
  void finish(const std::string & who, double timeout, double settle);

private:
  void on_request(const unitree_api::msg::Request::SharedPtr msg);
  void on_response(const unitree_api::msg::Response::SharedPtr msg);
  double now() const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_pub_;
  rclcpp::Subscription<unitree_api::msg::Request>::SharedPtr request_sub_;
  rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr response_sub_;

  // Written by the executor thread, read by the state's thread
  std::atomic<double> last_move_{-1e9};      // when the bridge last sent Move (s)
  std::atomic<std::int64_t> wave_id_{-1};    // the wave waiting for its reply, -1 none
  std::atomic<bool> wave_done_{false};
  std::atomic<double> wave_reply_time_{0.0};
  std::atomic<std::int64_t> wave_reply_id_{0};
  std::atomic<std::int32_t> wave_reply_code_{0};
  double wave_sent_ = 0.0;
};
