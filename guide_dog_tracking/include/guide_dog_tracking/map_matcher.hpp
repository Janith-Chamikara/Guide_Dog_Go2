#ifndef GUIDE_DOG_TRACKING__MAP_MATCHER_HPP_
#define GUIDE_DOG_TRACKING__MAP_MATCHER_HPP_

#include <cstdint>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "guide_dog_tracking/types.hpp"

// Step 2 (first part) of the tracker: corrects AMCL's pose for each scan
// before the map mask is applied. A grid search in a small window around a
// start pose (the last good match, or AMCL's pose; x, y, and yaw about the
// robot) finds the pose that puts the scan's points on the map's walls. How
// many points are then on a wall says whether the mask can be trusted. AMCL's covariance does not: its spread
// grows while the robot walks and turns, and stays as it is once it stops
// (2026-10-20: 0.20 m / 6.2 deg reported while the scan fit the map best
// 0.18 m / 1 deg away).
class MapMatcher
{
public:
  explicit MapMatcher(const MapMatcherConfig & config);

  // Precomputes each cell's score from its distance to the nearest
  // occupied cell. Returns false (not ready) if the grid is invalid.
  bool build(const nav_msgs::msg::OccupancyGrid & grid, int occupied_threshold = 65);

  // points: x, y in map through the start pose (z ignored). center_x,
  // center_y: the robot's position in map, which the yaw correction turns
  // about.
  MapMatch match(const std::vector<CloudPoint> & points, double center_x, double center_y);

  bool ready() const {return !score_.empty();}
  const MapMatcherConfig & config() const {return config_;}

private:
  // Points turned by yaw about the centre, in whole cells (cell_x_, cell_y_)
  void turn(double yaw);
  // Sum of the turned points' scores, shifted by (ox, oy) cells; hits: how
  // many of them are hits
  int sum(int ox, int oy, std::size_t & hits) const;

  MapMatcherConfig config_;
  int width_ = 0;
  int height_ = 0;
  double resolution_ = 0.0;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  double origin_cos_ = 1.0;
  double origin_sin_ = 0.0;

  // 100 on an occupied cell, falling linearly to 0 at match_distance
  std::vector<std::uint8_t> score_;

  // Reused between scans: points relative to the centre, in cells along the
  // grid's axes, and after turn()
  std::vector<double> rel_x_;
  std::vector<double> rel_y_;
  std::vector<int> cell_x_;
  std::vector<int> cell_y_;
  double center_cx_ = 0.0;
  double center_cy_ = 0.0;
};

#endif  // GUIDE_DOG_TRACKING__MAP_MATCHER_HPP_
