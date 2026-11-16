#include "guide_dog_host/host_fsm.hpp"

#include <yasmin_ros/basic_outcomes.hpp>

#include <cmath>
#include <string>
#include <thread>

#include "guide_dog_host/quotes.hpp"
#include "guide_dog_host/states/align_state.hpp"
#include "guide_dog_host/states/approach_state.hpp"
#include "guide_dog_host/states/arrive_state.hpp"
#include "guide_dog_host/states/decline_state.hpp"
#include "guide_dog_host/states/greet_state.hpp"
#include "guide_dog_host/states/guide_state.hpp"
#include "guide_dog_host/states/identify_state.hpp"
#include "guide_dog_host/states/idle_state.hpp"
#include "guide_dog_host/states/orient_state.hpp"
#include "guide_dog_host/states/station_state.hpp"
#include "guide_dog_host/states/wait_for_person_state.hpp"
#include "guide_dog_host/states/watch_state.hpp"

namespace
{
double declare_deg(rclcpp::Node & node, const std::string & name, double default_rad)
{
  return node.declare_parameter<double>(name, default_rad * 180.0 / M_PI) * M_PI / 180.0;
}

// Parameters (config/host_mission.yaml); the defaults are HostConfig's
HostConfig declare_config(rclcpp::Node & node)
{
  HostConfig c;
  c.station_x = node.declare_parameter<double>("station_x", c.station_x);
  c.station_y = node.declare_parameter<double>("station_y", c.station_y);
  c.station_yaw = declare_deg(node, "station_yaw_deg", c.station_yaw);
  c.destination_x = node.declare_parameter<double>("destination_x", c.destination_x);
  c.destination_y = node.declare_parameter<double>("destination_y", c.destination_y);
  c.destination_yaw = declare_deg(node, "destination_yaw_deg", c.destination_yaw);
  c.destination_name = node.declare_parameter<std::string>("destination_name", c.destination_name);
  c.station_tries = static_cast<int>(
    node.declare_parameter<std::int64_t>("station_tries", c.station_tries));
  c.engage_range = node.declare_parameter<double>("engage_range", c.engage_range);
  c.min_travel = node.declare_parameter<double>("min_travel", c.min_travel);
  c.stop_range = node.declare_parameter<double>("stop_range", c.stop_range);
  c.stop_speed = node.declare_parameter<double>("stop_speed", c.stop_speed);
  c.stop_time = node.declare_parameter<double>("stop_time", c.stop_time);
  c.approach_range = node.declare_parameter<double>("approach_range", c.approach_range);
  c.approach_speed = node.declare_parameter<double>("approach_speed", c.approach_speed);
  c.approach_time = node.declare_parameter<double>("approach_time", c.approach_time);
  c.approach_miss = node.declare_parameter<double>("approach_miss", c.approach_miss);
  c.far_stop_range = node.declare_parameter<double>("far_stop_range", c.far_stop_range);
  c.far_stop_time = node.declare_parameter<double>("far_stop_time", c.far_stop_time);
  c.watch_only = node.declare_parameter<bool>("watch_only", c.watch_only);
  c.camera_half_fov = declare_deg(node, "camera_half_fov_deg", c.camera_half_fov);
  c.camera_match = declare_deg(node, "camera_match_deg", c.camera_match);
  c.camera_trust_range =
    node.declare_parameter<double>("camera_trust_range", c.camera_trust_range);
  c.confirm_time = node.declare_parameter<double>("confirm_time", c.confirm_time);
  c.greet_range = node.declare_parameter<double>("greet_range", c.greet_range);
  c.lost_time = node.declare_parameter<double>("lost_time", c.lost_time);
  c.approach_stop = node.declare_parameter<double>("approach_stop", c.approach_stop);
  c.max_leave = node.declare_parameter<double>("max_leave", c.max_leave);
  c.retarget_distance = node.declare_parameter<double>("retarget_distance", c.retarget_distance);
  c.retarget_period = node.declare_parameter<double>("retarget_period", c.retarget_period);
  c.leave_speed = node.declare_parameter<double>("leave_speed", c.leave_speed);
  c.leave_time = node.declare_parameter<double>("leave_time", c.leave_time);
  c.approach_timeout = node.declare_parameter<double>("approach_timeout", c.approach_timeout);
  c.identify_timeout = node.declare_parameter<double>("identify_timeout", c.identify_timeout);
  c.speak_names = node.declare_parameter<bool>("speak_names", c.speak_names);
  c.greet_wave = node.declare_parameter<bool>("greet_wave", c.greet_wave);
  c.wave_timeout = node.declare_parameter<double>("wave_timeout", c.wave_timeout);
  c.wave_settle = node.declare_parameter<double>("wave_settle", c.wave_settle);
  c.follow_check = node.declare_parameter<bool>("follow_check", c.follow_check);
  c.follow_range = node.declare_parameter<double>("follow_range", c.follow_range);
  c.follow_lag_time = node.declare_parameter<double>("follow_lag_time", c.follow_lag_time);
  c.follow_lost_time = node.declare_parameter<double>("follow_lost_time", c.follow_lost_time);
  c.follow_grace = node.declare_parameter<double>("follow_grace", c.follow_grace);
  c.back_range = node.declare_parameter<double>("back_range", c.back_range);
  c.follow_nudge_after =
    node.declare_parameter<double>("follow_nudge_after", c.follow_nudge_after);
  c.follow_give_up = node.declare_parameter<double>("follow_give_up", c.follow_give_up);
  c.ignore_radius = node.declare_parameter<double>("ignore_radius", c.ignore_radius);
  c.object_gone_time = node.declare_parameter<double>("object_gone_time", c.object_gone_time);
  return c;
}
}  // namespace

HostMission::HostMission()
: Node("guide_dog_host")
{
  // The states and helpers share this node (no-op deleter: it owns them)
  auto node = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});
  context_ = std::make_shared<HostContext>();
  context_->node = node;
  context_->config = declare_config(*this);
  const HostConfig & c = context_->config;
  context_->tracks = std::make_shared<TrackWatcher>(node, c.stop_speed);
  context_->heading = std::make_shared<HeadingController>(node);
  context_->camera = std::make_shared<PersonCamera>(node, context_->heading);
  context_->ignore = std::make_shared<IgnoreList>(c.ignore_radius, c.object_gone_time);
  context_->wave = std::make_shared<PawWave>(node);
  RCLCPP_INFO(
    get_logger(), "Host mode: station (%.2f, %.2f, %.0f deg), destination '%s' (%.2f, %.2f)%s%s%s%s.",
    c.station_x, c.station_y, c.station_yaw * 180.0 / M_PI, c.destination_name.c_str(),
    c.destination_x, c.destination_y,
    c.watch_only ? ", watch_only (WATCH only logs, the robot does not move)" : "",
    c.speak_names ? ", speaks names (gTTS sends them to Google)" : "",
    c.greet_wave ? ", waves when greeting" : "",
    c.follow_check ? ", checks that the person follows" : "");
  // All of them still 0: host_mission.yaml was not loaded (2026-11-03 the
  // launch passed Nav2's yaml instead and GO_HOME walked towards (0, 0))
  if (c.station_x == 0.0 && c.station_y == 0.0 && c.destination_x == 0.0 &&
    c.destination_y == 0.0)
  {
    RCLCPP_ERROR(
      get_logger(), "Station and destination are (0, 0): host_mission.yaml was not loaded. "
      "Start host_fsm with --params-file host_mission.yaml (launch: host_params_file).");
  }
  setup_state_machine();
}

void HostMission::run()
{
  auto blackboard = std::make_shared<yasmin::Blackboard>();
  try {
    // operator(), not execute(): only it marks the FSM running, which
    // cancel_state_machine() (stop) needs
    const std::string outcome = (*sm_)(blackboard);
    RCLCPP_INFO(get_logger(), "FSM finished with outcome: %s", outcome.c_str());
  } catch (const std::runtime_error & e) {
    // stop() on shutdown: the states return at once once rclcpp is down, so
    // without it the FSM would keep cycling through them
    RCLCPP_INFO(get_logger(), "FSM stopped (%s).", e.what());
  }
}

void HostMission::stop()
{
  sm_->cancel_state_machine();
}

void HostMission::setup_state_machine()
{
  using yasmin_ros::basic_outcomes::ABORT;
  using yasmin_ros::basic_outcomes::CANCEL;
  using yasmin_ros::basic_outcomes::SUCCEED;
  sm_ = std::make_shared<yasmin::StateMachine>(std::set<std::string>{SUCCEED, ABORT});

  sm_->add_state("IDLE", std::make_shared<IdleState>(context_), {{"START", "GO_HOME"}});

  sm_->add_state(
    "GO_HOME", std::make_shared<StationState>(context_, kGoHomeQuote), {
    {SUCCEED, "WATCH"},
    {ABORT, "IDLE"},     // could not get there: wait for a new start
    {CANCEL, "IDLE"},
  });

  sm_->add_state("WATCH", std::make_shared<WatchState>(context_), {{"CANDIDATE", "ORIENT"}});

  sm_->add_state(
    "ORIENT", std::make_shared<OrientState>(context_), {
    {"IN_VIEW", "ALIGN"},            // a person, close: centre them
    {"FAR", "APPROACH"},             // further away: walk to them
    {"NOT_CONFIRMED", "WATCH"},      // not a person: ignored, keep watching
    {"LOST", "WATCH"},
  });

  sm_->add_state(
    "APPROACH", std::make_shared<ApproachState>(context_), {
    {"REACHED", "ALIGN"},
    {"NOT_CONFIRMED", "RETURN"},     // the robot has left the station: go back
    {"LEFT", "RETURN"},
    {"LOST", "RETURN"},
  });

  sm_->add_state(
    "ALIGN", std::make_shared<AlignState>(context_), {
    {"ALIGNED", "IDENTIFY"},
    {"LOST_FACE", "ORIENT"},         // the LiDAR still has them: turn to the track
    {"LOST", "RETURN"},
  });

  sm_->add_state(
    "IDENTIFY", std::make_shared<IdentifyState>(context_), {
    {"IDENTIFIED", "GREET"},
    {"NOT_IDENTIFIED", "DECLINE"},   // not someone it is looking for
    {"LOST_FACE", "ORIENT"},
    {"LOST", "RETURN"},
  });

  sm_->add_state(
    "DECLINE", std::make_shared<DeclineState>(context_), {
    {"AT_STATION", "WATCH"},
    {"AWAY", "RETURN"},             // APPROACH walked it away from the station
  });

  sm_->add_state(
    "GREET", std::make_shared<GreetState>(context_), {
    {"SPOKEN", "GUIDE"},
    {"FAILED", "GUIDE"},             // no audio: guide anyway
  });

  sm_->add_state(
    "GUIDE", std::make_shared<GuideState>(context_), {
    {"ARRIVED", "ARRIVE"},
    {"LAGGING", "WAIT_FOR_PERSON"},  // the person fell behind: stop and call them
    {"FAILED", "RETURN"},
  });

  sm_->add_state(
    "WAIT_FOR_PERSON", std::make_shared<WaitForPersonState>(context_), {
    {"BACK", "GUIDE"},              // walks on to the destination
    {"GAVE_UP", "RETURN"},
  });

  sm_->add_state("ARRIVE", std::make_shared<ArriveState>(context_), {{"DONE", "RETURN"}});

  sm_->add_state(
    "RETURN", std::make_shared<StationState>(context_, kReturnQuote), {
    {SUCCEED, "WATCH"},
    {ABORT, "IDLE"},
    {CANCEL, "IDLE"},
  });

  viewer_pub_ = std::make_shared<yasmin_viewer::YasminViewerPub>(sm_, "Guide_Dog_Host_FSM");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HostMission>();
  rclcpp::on_shutdown([node]() {node->stop();});

  // Callbacks on a background thread; the states block the main thread (never
  // spin inside a state)
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});
  node->run();
  executor.cancel();
  spin_thread.join();

  rclcpp::shutdown();
  return 0;
}
