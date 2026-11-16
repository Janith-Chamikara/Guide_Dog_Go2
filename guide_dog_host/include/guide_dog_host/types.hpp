#pragma once

#include <cstdint>
#include <string>

// Blackboard keys shared by the states
inline constexpr char kTargetTrackKey[] = "target_track_id";  // int: the LiDAR track being served
inline constexpr char kConfirmedKey[] = "person_confirmed";   // bool: the camera saw a person there
inline constexpr char kGuestNameKey[] = "guest_name";         // string: enrolled name, or ""
inline constexpr char kAtStationKey[] = "at_station";         // bool: just arrived at the station
inline constexpr char kApproachedKey[] = "approached";        // bool: APPROACH walked away from the station
inline constexpr char kFollowerSeenKey[] = "follower_seen";   // bool: GUIDE saw the follower's track
inline constexpr char kFollowerXKey[] = "follower_x";         // double: where, last (map frame)
inline constexpr char kFollowerYKey[] = "follower_y";         // double
inline constexpr char kResumedKey[] = "guide_resumed";        // bool: GUIDE walks on after WAIT_FOR_PERSON

// Parameters (config/host_mission.yaml). Distances in m, times in s, angles
// in rad (the yaml takes degrees).
struct HostConfig
{
  // The station (start location) and the destination, in the map frame
  double station_x = 0.0;
  double station_y = 0.0;
  double station_yaw = 0.0;
  double destination_x = 0.0;
  double destination_y = 0.0;
  double destination_yaw = 0.0;
  std::string destination_name = "your destination";  // spoken: "I will take you to ..."
  int station_tries = 3;  // Nav2 attempts to reach the station before giving up

  // WATCH: who to engage (plan section 7.1). Only candidate tracks within
  // engage_range that moved at least min_travel since they were first seen.
  double engage_range = 6.0;
  double min_travel = 1.0;
  // Walked up and stopped: within stop_range, slower than stop_speed for stop_time
  double stop_range = 2.5;
  double stop_speed = 0.3;
  double stop_time = 1.0;
  // Coming towards the robot: closing faster than approach_speed for
  // approach_time, within approach_range, on a straight path that passes
  // within approach_miss of the robot (heading for it, not walking past)
  double approach_range = 4.0;
  double approach_speed = 0.3;
  double approach_time = 0.5;
  double approach_miss = 1.0;
  // Stopped further away: within far_stop_range, slow for far_stop_time
  double far_stop_range = 5.0;
  double far_stop_time = 2.0;
  // Shadow mode (rollout phase 1): WATCH only logs whom it would engage, and
  // the robot does not walk to the station
  bool watch_only = false;

  // Camera check (ORIENT, APPROACH)
  double camera_half_fov = 0.52;    // a track this far off the robot's front is in the image
  double camera_match = 0.17;       // a detection this close to the track's heading is them
  double camera_trust_range = 5.0;  // closer than this, "no person" from the camera counts
  double confirm_time = 3.0;        // in view this long without a person: not a person
  double greet_range = 2.5;         // a confirmed person this close: no need to walk
  double lost_time = 2.0;           // track gone this long: lost

  // APPROACH
  double approach_stop = 2.0;       // stop this far in front of the person
  double max_leave = 5.0;           // never go further than this from the station
  double retarget_distance = 0.5;   // re-send the goal when the person moved this far
  double retarget_period = 1.0;     // but at most this often
  double leave_speed = 0.3;         // walking away faster than this...
  double leave_time = 3.0;          // ...for this long: they left
  double approach_timeout = 40.0;

  // IDENTIFY
  double identify_timeout = 5.0;

  // GREET: speak the recognised name. tts_node's default voice (gTTS) then
  // sends it to Google (config/host_mission.yaml turns it on)
  bool speak_names = false;
  // GREET: wave a front paw (sport API Hello) while speaking, then wait for
  // the robot's reply (it comes when the wave is over, ~4.7 s), at most
  // wave_timeout, and wave_settle more so the costmap clears the raised paw
  bool greet_wave = false;
  double wave_timeout = 8.0;
  double wave_settle = 1.0;

  // GUIDE: does the greeted person follow (plan phase 6)? After follow_grace,
  // their track further than follow_range for follow_lag_time, or not seen
  // for follow_lost_time, stops the walk (WAIT_FOR_PERSON)
  bool follow_check = false;
  double follow_range = 3.5;
  double follow_lag_time = 1.0;
  double follow_lost_time = 3.0;
  double follow_grace = 4.0;
  // WAIT_FOR_PERSON: walk on when they are within back_range; a second line
  // after follow_nudge_after; give up after follow_give_up
  double back_range = 2.0;
  double follow_nudge_after = 8.0;
  double follow_give_up = 30.0;

  // Ignore list: a rejected object's spot, and how long it must be empty
  // before the object counts as gone
  double ignore_radius = 0.6;
  double object_gone_time = 30.0;
};

// The robot in the map frame
struct RobotPose
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// One LiDAR track (/lidar_tracker/tracks) as the mission sees it, now
struct HostTrack
{
  std::uint32_t id = 0;
  bool candidate = false;  // person-shaped (the tracker's vote); a person only once the camera says so
  bool moving = false;
  bool coasting = false;   // not detected in the last scan, predicted only
  double map_x = 0.0;      // position in the map frame
  double map_y = 0.0;
  double first_map_x = 0.0;  // where it was first seen (map frame)
  double first_map_y = 0.0;
  double range = 0.0;        // from base_link, horizontal
  double bearing = 0.0;      // from base_link's x axis, + = left
  double speed = 0.0;        // its own speed (m/s)
  double closing_speed = 0.0;  // part of its velocity towards the robot (m/s, + = coming closer)
  double sideways_speed = 0.0;  // the rest
  double travelled = 0.0;    // furthest it has been from where it was first seen
  double age = 0.0;          // since first seen
  double slow_for = 0.0;     // slower than the slow speed for this long (0 while faster)
};

// One track as /lidar_tracker/tracks gives it (odom frame)
struct LidarTrack
{
  std::uint32_t id = 0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  bool candidate = false;
  bool moving = false;
  bool coasting = false;
};

// What TrackWatcher remembers about a track ID (odom frame, stamps in s)
struct TrackHistory
{
  double first_x = 0.0;
  double first_y = 0.0;
  double first_stamp = 0.0;
  double travelled = 0.0;     // furthest from (first_x, first_y)
  double slow_since = -1.0;   // -1: not slow
  double last_stamp = 0.0;
};

// A rejected object on the ignore list (map frame)
struct IgnoredObject
{
  double x = 0.0;
  double y = 0.0;
  double empty_since = -1.0;  // node time (s) since no track is there; -1: occupied
};

// The newest person detection from the camera (/detected_face)
struct CameraPerson
{
  std::string name;        // "Person", "Unknown" (face seen, no match) or an enrolled name
  double heading = 0.0;    // where the person stood, in the IMU yaw frame (rad)
  double offset = 0.0;     // center_offset_x, -1 left .. 1 right
  double confidence = 0.0;
  double received = 0.0;   // node time (s)
};
