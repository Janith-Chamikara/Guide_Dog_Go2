#ifndef GUIDE_DOG_TRACKING__CLOUD_PREPROCESSOR_HPP_
#define GUIDE_DOG_TRACKING__CLOUD_PREPROCESSOR_HPP_

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Transform.h>

#include "guide_dog_tracking/types.hpp"

// Step 1 of the tracker: turns one raw LiDAR cloud into a few thousand
// points in odom that can belong to people.
//   1. drops invalid points, points nearer than min_range or farther than
//      max_range from the sensor (horizontal), and self-hits in the body box
//   2. moves the rest to odom with the robot pose at each point's time
//      (deskewing: the robot moves during the 0.1 s the LiDAR takes per scan)
//   3. keeps min_height <= z <= max_height (odom z, the floor is at ~0)
//   4. averages them into a voxel grid (voxel_size 0 keeps every point)
class CloudPreprocessor
{
public:
  explicit CloudPreprocessor(const PreprocessorConfig & config);

  // base_from_sensor: the LiDAR mount (sensor frame -> base_link)
  // odom_from_base: the robot pose (base_link -> odom) at the cloud's stamp
  // + i * time_step, i = 0, 1, ...; each point is moved with the one nearest
  // its "timestamp". With one transform, or a cloud without that field,
  // every point is moved with the first.
  // Returns false (out empty) if the cloud has no FLOAT32 x/y/z or short data.
  bool process(
    const sensor_msgs::msg::PointCloud2 & cloud,
    const tf2::Transform & base_from_sensor,
    const std::vector<tf2::Transform> & odom_from_base,
    double time_step,
    std::vector<CloudPoint> & out,
    PreprocessStats & stats);

  // Time from the cloud's stamp to its last point (s), from the FLOAT64
  // "timestamp" field (absolute time, as the Hesai driver sends it). False
  // if the cloud has no such field or no valid times.
  static bool scanDuration(const sensor_msgs::msg::PointCloud2 & cloud, double & duration);

  const PreprocessorConfig & config() const {return config_;}

private:
  struct VoxelSum
  {
    float sx = 0.0f;
    float sy = 0.0f;
    float sz = 0.0f;
    float si = 0.0f;
    std::uint32_t n = 0;
  };

  PreprocessorConfig config_;
  // Kept between clouds so its buckets are reused
  std::unordered_map<std::uint64_t, VoxelSum> voxels_;
};

#endif  // GUIDE_DOG_TRACKING__CLOUD_PREPROCESSOR_HPP_
