#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yasmin/state_machine.hpp>
#include <yasmin_viewer/yasmin_viewer_pub.hpp>

#include <memory>

#include "guide_dog_host/context.hpp"

// Host mode (src/plan.host_mode.md): the robot waits at a station, finds
// people with the LiDAR, confirms them with the camera, recognises them and
// guides them. One node shared by every state, as guide_dog_mission's main_fsm.
class HostMission : public rclcpp::Node
{
public:
  HostMission();
  // Runs the FSM until it ends or stop() (blocks: call on the main thread)
  void run();
  // Ends the FSM after the current state (on shutdown)
  void stop();

private:
  void setup_state_machine();

  HostContextPtr context_;
  std::shared_ptr<yasmin::StateMachine> sm_;
  std::shared_ptr<yasmin_viewer::YasminViewerPub> viewer_pub_;
};
