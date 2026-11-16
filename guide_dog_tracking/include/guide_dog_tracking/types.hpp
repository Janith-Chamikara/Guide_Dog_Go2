#ifndef GUIDE_DOG_TRACKING__TYPES_HPP_
#define GUIDE_DOG_TRACKING__TYPES_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>

// Plain data shared by the tracker's steps. Classes live in their own headers.

// One LiDAR point after preprocessing. Copied straight into PointCloud2
// (x y z intensity, all FLOAT32), so keep it 16 bytes.
struct CloudPoint
{
  float x;
  float y;
  float z;
  float intensity;
};
static_assert(sizeof(CloudPoint) == 16, "CloudPoint is copied straight into PointCloud2");

// Step 1 settings (CloudPreprocessor)
struct PreprocessorConfig
{
  // Horizontal distance from the sensor (m)
  double min_range = 0.4;
  double max_range = 10.0;
  // Height band in odom z (m); the floor is at ~0
  double min_height = 0.2;
  double max_height = 2.1;
  // Robot body box in base_link (m); points inside are self-hits
  std::array<double, 3> body_min{{-0.45, -0.25, -0.40}};
  std::array<double, 3> body_max{{0.45, 0.25, 0.35}};
  // Voxel grid edge in odom (m); 0 keeps every point
  double voxel_size = 0.1;
};

// Point counts through CloudPreprocessor::process for one cloud
struct PreprocessStats
{
  std::size_t input = 0;     // points in the message
  std::size_t in_range = 0;  // valid, within min/max_range, outside the body box
  std::size_t in_band = 0;   // also inside the height band
  std::size_t output = 0;    // after the voxel grid
};

// Result of MapMask::build
struct MapMaskStats
{
  int width = 0;
  int height = 0;
  double resolution = 0.0;
  std::size_t occupied_cells = 0;
  std::size_t free_cells = 0;
  std::size_t foreground_cells = 0;
};

// Step 2 settings (MapMatcher): AMCL's pose corrected per scan
struct MapMatcherConfig
{
  // A point on a wall scores 1, falling to 0 at this distance (m). Within
  // half of it, the point is a hit.
  double match_distance = 0.2;
  // Search window around AMCL's pose: x and y (m), and yaw (deg) about the
  // robot. The search steps are fixed: x, y at the map's resolution, yaw at
  // 0.25 deg.
  double window_xy = 0.4;
  double window_yaw_deg = 5.0;
  // Needed to trust the match: points to match, and the fraction of them
  // that are hits at the corrected pose
  std::size_t min_points = 50;
  double min_hit_fraction = 0.3;
};

// Result of MapMatcher::match
struct MapMatch
{
  // Correction to the start pose, in map: shift (m), and turn about the
  // robot (rad)
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;
  std::size_t points = 0;
  // Fraction of the points that are hits at the corrected pose, and at the
  // start pose
  double hit_fraction = 0.0;
  double prior_hit_fraction = 0.0;
  // The best pose is on the window's edge: the start pose may be further off
  bool at_edge = false;
  // Enough points and hits, and not at the edge
  bool ok = false;
};

// Step 3 settings (Clusterer)
struct ClustererConfig
{
  // Points closer than this in x-y join a cluster (m). z is ignored: a
  // cluster is a column, and the height band already bounds it. In 3D the
  // XT16's rings (2 deg apart, 0.35 m at 10 m) would split a far person.
  double tolerance = 0.25;
  // Smaller groups are noise (points, after the voxel grid)
  std::size_t min_points = 4;
};

// Step 3b settings (ClusterSplitter): a cluster that two or more tracks
// claim is cut between them (two people side by side, a person against
// furniture)
struct SplitterConfig
{
  bool enabled = true;
  // A confirmed or coasting track claims a cluster when at least
  // claim_points of its points lie within the track's reach: half its
  // average length, plus margin (m), plus its position uncertainty (1 sigma)
  std::size_t claim_points = 3;
  double margin = 0.15;
  // Cut only when the claiming tracks are at least min_separation apart (m;
  // closer, they are two tracks on one object), and the cluster is longer
  // than each of them by extra_length (m)
  double min_separation = 0.3;
  double extra_length = 0.15;
  // Only within this horizontal range from the LiDAR (m): further out the
  // rings are over 0.2 m apart, too few points to cut, and that is where far
  // furniture passes as a candidate
  double max_range = 6.0;
};

// Step 4 settings (ShapeFilter): the shape of a person
struct ShapeFilterConfig
{
  // A person reaches this high above the floor (m)...
  double min_top_height = 1.2;
  // ...or, when nearer, the top of what the LiDAR sees there: the ring at
  // upper_fov_deg - fov_margin_deg (sensor frame), tilted by the robot's
  // pitch and roll from TF. The margin allows for the top ring passing just
  // over the head (rings 2 deg apart).
  double upper_fov_deg = 15.0;
  double fov_margin_deg = 3.0;
  // Footprint limits (m): along the cluster's main axis, and across it.
  // Measured between voxel centres, so up to a voxel smaller than the object.
  double max_length = 1.0;
  double max_width = 0.8;
  double min_length = 0.15;
  // A person stands on the floor: the lowest point must be at most this
  // high (m). The LiDAR sees down to the height band's floor beyond ~1 m.
  double max_bottom_height = 0.8;
};

enum class ClusterLabel : std::uint8_t
{
  kCandidate,  // person-shaped: may be a person, the camera has to confirm
  kTooLow,     // top below what a person reaches at that range
  kTooLarge,   // footprint longer or wider than a person
  kTooSmall,   // footprint thinner than a person (edge of a pillar or wall)
  kFloating,   // does not reach down to the floor (on top of mapped furniture)
};

// One group of foreground points, in odom
struct Cluster
{
  // Centroid (m) and main axis direction (rad)
  float x = 0.0f;
  float y = 0.0f;
  float yaw = 0.0f;
  // Footprint along / across the main axis, and height range (m)
  float length = 0.0f;
  float width = 0.0f;
  float min_z = 0.0f;
  float max_z = 0.0f;
  std::size_t num_points = 0;
  // Set by ShapeFilter
  float range = 0.0f;         // horizontal distance from the sensor (m)
  float ring_top = 0.0f;      // how high the LiDAR sees at the cluster (m): max_z
                              // is the object's real top only below this
  float required_top = 0.0f;  // height max_z had to reach (m)
  ClusterLabel label = ClusterLabel::kCandidate;
};

// Step 5 settings (Tracker)
struct TrackerConfig
{
  // Pairing a track with a cluster: largest squared position distance in
  // units of the track's uncertainty (9.21: 99 % of real matches in 2D),
  // and largest plain distance (m)
  double gate = 9.21;
  double max_distance = 1.5;
  // Constant-velocity Kalman filter: noise of a cluster's centre (m, 1
  // sigma), how quickly people change velocity (m/s^2), and the velocity
  // uncertainty of a new track (m/s)
  double position_noise = 0.12;
  double accel_noise = 1.5;
  double initial_speed_std = 1.0;
  // Velocity fades towards zero with this time constant (s), so a coasting
  // track slows down instead of running off; and the speed limit (m/s)
  double velocity_decay_time = 1.5;
  double max_speed = 2.0;
  // Still mode, for tracks that are not candidates: slower than still_speed
  // (m/s) for still_time (s). Then the filter allows only still_accel_noise
  // (m/s^2) and still_position_noise (m), so its search area shrinks and a
  // person passing close by cannot drag it off; and it coasts up to
  // still_coast_time (s), e.g. while a passer-by hides it.
  double still_speed = 0.2;
  double still_time = 2.0;
  double still_accel_noise = 0.05;
  double still_position_noise = 0.06;
  double still_coast_time = 3.0;
  // Size and top-height differences that count as normal (m), and how much
  // a new measurement moves the track's averages (0-1)
  double length_scale = 0.20;
  double width_scale = 0.15;
  double height_scale = 0.25;
  double size_smoothing = 0.2;
  // Tentative -> confirmed after confirm_hits detections in the last
  // confirm_window scans; tentative deleted after tentative_misses scans in a
  // row without one; confirmed kept up to coast_time (s) without one
  int confirm_hits = 3;
  int confirm_window = 5;
  int tentative_misses = 3;
  double coast_time = 1.0;
  // Candidate track: a candidate in at least candidate_fraction of its last
  // candidate_window detections, once it has candidate_min_votes. Still
  // only person-shaped: the camera confirms whether it is a person.
  int candidate_window = 20;
  double candidate_fraction = 0.6;
  int candidate_min_votes = 5;
  // Moving: faster than moving_speed (m/s) for moving_speed_time (s), or
  // moved moving_distance (m) within moving_window (s)
  double moving_speed = 0.3;
  double moving_speed_time = 1.0;
  double moving_distance = 0.5;
  double moving_window = 2.0;
};

enum class TrackState : std::uint8_t
{
  kTentative,  // new, not reported yet
  kConfirmed,  // detected recently
  kCoasting,   // confirmed, not detected in the last scan; predicted only
};

// Position of a track at a detection (s, m), for the distance it moved
struct TrackSample
{
  double t;
  double x;
  double y;
};

// One object followed over scans by the Tracker, in odom
struct Track
{
  std::uint32_t id = 0;
  TrackState state = TrackState::kTentative;
  // Kalman filter state: position (m), velocity (m/s), and per axis the
  // covariance [position, position-velocity, velocity] (x and y are
  // independent in this model)
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  std::array<double, 3> cov_x{{0.0, 0.0, 0.0}};
  std::array<double, 3> cov_y{{0.0, 0.0, 0.0}};
  // Averaged footprint (m), and top height (m) from detections whose top
  // the LiDAR saw (top_known)
  float length = 0.0f;
  float width = 0.0f;
  float top = 0.0f;
  bool top_known = false;
  // Detections: first and last time (s, cloud stamps), count, the last
  // scans as bits (1 = detected, newest lowest), misses in a row
  double first_seen = 0.0;
  double last_seen = 0.0;
  std::uint32_t hits = 0;
  std::uint32_t recent = 0;
  int misses = 0;
  // Label votes of the last detections (1 = candidate, newest lowest)
  std::uint32_t votes = 0;
  int num_votes = 0;
  bool candidate = false;
  // Moving: when the speed went above moving_speed (-1: it is not), and
  // positions over the last moving_window
  bool moving = false;
  double fast_since = -1.0;
  std::deque<TrackSample> history;
  // Still mode: since when slower than still_speed (-1: it is not), and
  // whether it is in still mode (never for a candidate track)
  double slow_since = -1.0;
  bool still = false;
};

// One Tracker::update
struct TrackerStats
{
  std::size_t tracks = 0;     // all, including tentative
  std::size_t reported = 0;   // confirmed or coasting
  std::size_t candidates = 0;  // reported and candidate
  std::size_t moving = 0;      // reported, candidate and moving
  std::size_t still = 0;      // reported and in still mode
  std::size_t matched = 0;    // clusters paired with a track
  std::size_t created = 0;
  std::size_t deleted = 0;
  bool reset = false;         // time went backwards or jumped: all tracks dropped
};

#endif  // GUIDE_DOG_TRACKING__TYPES_HPP_
