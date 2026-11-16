#pragma once

#include <rclcpp/rclcpp.hpp>

#include <memory>

#include "guide_dog_host/heading_controller.hpp"
#include "guide_dog_host/ignore_list.hpp"
#include "guide_dog_host/paw_wave.hpp"
#include "guide_dog_host/person_camera.hpp"
#include "guide_dog_host/track_watcher.hpp"
#include "guide_dog_host/types.hpp"

// What every state gets: the one shared node (as in guide_dog_mission), the
// parameters, and the helpers the states share
struct HostContext
{
  rclcpp::Node::SharedPtr node;
  HostConfig config;
  std::shared_ptr<TrackWatcher> tracks;
  std::shared_ptr<HeadingController> heading;
  std::shared_ptr<PersonCamera> camera;
  std::shared_ptr<IgnoreList> ignore;
  std::shared_ptr<PawWave> wave;
};

using HostContextPtr = std::shared_ptr<HostContext>;
