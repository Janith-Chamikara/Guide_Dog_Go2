#pragma once

#include <cstdint>
#include <utility>

#include "libstatistics_collector/topic_statistics_collector/received_message_age.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_api/msg/response.hpp"

// Foxy's topic statistics assume a field named "header" has a stamp. The
// unitree_api header has none, so subscribing to Request or Response needs
// these to compile (as in guide_dog_audio's tts_node.cpp).
namespace libstatistics_collector
{
namespace topic_statistics_collector
{
template<>
struct TimeStamp<unitree_api::msg::Request, void>
{
  static std::pair<bool, int64_t> value(const unitree_api::msg::Request &) {return {false, 0};}
};
template<>
struct TimeStamp<unitree_api::msg::Response, void>
{
  static std::pair<bool, int64_t> value(const unitree_api::msg::Response &) {return {false, 0};}
};
}  // namespace topic_statistics_collector
}  // namespace libstatistics_collector
