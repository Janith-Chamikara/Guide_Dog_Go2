#ifndef GUIDE_DOG_TRACKING__SHAPE_FILTER_HPP_
#define GUIDE_DOG_TRACKING__SHAPE_FILTER_HPP_

#include <vector>

#include <tf2/LinearMath/Transform.h>

#include "guide_dog_tracking/types.hpp"

// Step 4 (first part) of the tracker: labels clusters that have a person's
// shape as candidates, by geometry only (no learned model). A candidate is
// not a person yet: the camera has to confirm it. A person's footprint is at
// most max_length x max_width and at least min_length long, they stand on
// the floor (lowest point <= max_bottom_height), and they reach
// min_top_height. Near the robot the LiDAR cannot see that high, so there a
// cluster only has to reach about as high as the LiDAR sees in its
// direction: the top ring (+15 deg in the sensor frame) tilted by the
// robot's pitch and roll. The standing Go2 leans ~5 deg nose down, so in
// front at 3 m the LiDAR sees up to ~0.9 m, behind it ~1.4 m. Chairs, benches
// and low tables stay below that; edges of pillars are too thin; things on
// top of mapped furniture do not reach the floor.
class ShapeFilter
{
public:
  explicit ShapeFilter(const ShapeFilterConfig & config);

  // Sets range, required_top and label of each cluster. odom_from_sensor:
  // the LiDAR's pose in odom at the cloud's stamp.
  void classify(std::vector<Cluster> & clusters, const tf2::Transform & odom_from_sensor) const;

  const ShapeFilterConfig & config() const {return config_;}

private:
  ShapeFilterConfig config_;
  // Elevation a candidate must reach in the sensor frame: upper_fov - margin
  double cos_elevation_;
  double sin_elevation_;
};

#endif  // GUIDE_DOG_TRACKING__SHAPE_FILTER_HPP_
