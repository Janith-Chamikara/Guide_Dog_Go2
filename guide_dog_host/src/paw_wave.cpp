#include "guide_dog_host/paw_wave.hpp"

namespace
{
const std::int64_t kHelloApi = 1016;  // sport API: wave a front paw
const std::int64_t kMoveApi = 1008;   // the cmd_vel bridge's Move
// The bridge sends Move until 0.25 s after the last /cmd_vel. One arriving
// after the wave request could cut the wave short, so wave only once it has
// been quiet this long, waiting at most kQuietWaitSec.
const double kQuietSec = 0.5;
const double kQuietWaitSec = 3.0;
}  // namespace

PawWave::PawWave(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  sport_pub_ = node_->create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);
  request_sub_ = node_->create_subscription<unitree_api::msg::Request>(
    "/api/sport/request", 50, std::bind(&PawWave::on_request, this, std::placeholders::_1));
  response_sub_ = node_->create_subscription<unitree_api::msg::Response>(
    "/api/sport/response", 10, std::bind(&PawWave::on_response, this, std::placeholders::_1));
}

double PawWave::now() const
{
  return node_->now().seconds();
}

void PawWave::on_request(const unitree_api::msg::Request::SharedPtr msg)
{
  if (msg->header.identity.api_id == kMoveApi) {
    last_move_ = now();
  }
}

void PawWave::on_response(const unitree_api::msg::Response::SharedPtr msg)
{
  if (msg->header.identity.api_id != kHelloApi || wave_id_ < 0 || wave_done_) {
    return;
  }
  wave_reply_time_ = now();
  wave_reply_id_ = msg->header.identity.id;
  wave_reply_code_ = msg->header.status.code;
  wave_done_ = true;
}

bool PawWave::start(const std::string & who)
{
  const auto logger = node_->get_logger();
  const double start = now();
  rclcpp::Rate rate(20);
  while (now() - last_move_ < kQuietSec) {
    if (!rclcpp::ok()) {
      return false;
    }
    if (now() - start > kQuietWaitSec) {
      RCLCPP_WARN(
        logger, "%s: the cmd_vel bridge is still sending Move after %.0f s, not waving.",
        who.c_str(), kQuietWaitSec);
      return false;
    }
    rate.sleep();
  }
  unitree_api::msg::Request request;
  // Unique, to tell the reply to this wave from any other
  const std::int64_t id = node_->get_clock()->now().nanoseconds();
  request.header.identity.id = id;
  request.header.identity.api_id = kHelloApi;
  wave_done_ = false;
  wave_id_ = id;
  wave_sent_ = now();
  sport_pub_->publish(request);
  RCLCPP_INFO(logger, "%s: waving (sport API Hello).", who.c_str());
  return true;
}

void PawWave::finish(const std::string & who, double timeout, double settle)
{
  const auto logger = node_->get_logger();
  rclcpp::Rate rate(20);
  while (rclcpp::ok() && !wave_done_) {
    if (now() - wave_sent_ > timeout) {
      RCLCPP_WARN(logger, "%s: no reply to the wave after %.0f s; going on.", who.c_str(), timeout);
      break;
    }
    rate.sleep();
  }
  if (wave_done_) {
    const std::int32_t code = wave_reply_code_;
    RCLCPP_INFO(
      logger, "%s: the wave ended %.1f s after the request (reply code %d%s).", who.c_str(),
      wave_reply_time_ - wave_sent_, code,
      wave_reply_id_ == wave_id_ ? "" : ", for another request id");
    if (code != 0) {
      RCLCPP_WARN(logger, "%s: the robot refused the wave (code %d).", who.c_str(), code);
    }
  }
  wave_id_ = -1;
  // The raised paw shows in /scan; a few level scans clear it from the costmap
  const double settle_end = now() + settle;
  while (rclcpp::ok() && now() < settle_end) {
    rate.sleep();
  }
}
