#include "guide_dog_tracking/cloud_preprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <string>

// Byte offset of a FLOAT32 field, or -1 if the cloud has none
static int floatField(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & f : cloud.fields) {
    if (f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      return static_cast<int>(f.offset);
    }
  }
  return -1;
}

// Byte offset of a FLOAT64 field, or -1 if the cloud has none
static int doubleField(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & f : cloud.fields) {
    if (f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT64) {
      return static_cast<int>(f.offset);
    }
  }
  return -1;
}

static float readFloat(const std::uint8_t * point, int offset)
{
  float v;
  std::memcpy(&v, point + offset, sizeof(v));
  return v;
}

static double readDouble(const std::uint8_t * point, int offset)
{
  double v;
  std::memcpy(&v, point + offset, sizeof(v));
  return v;
}

static double stampSeconds(const sensor_msgs::msg::PointCloud2 & cloud)
{
  return cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9;
}

// 21 bits per axis: +-2^20 voxels, +-104 km at 0.1 m
static std::uint64_t voxelKey(double x, double y, double z, double inv_size)
{
  constexpr std::int64_t kOffset = std::int64_t{1} << 20;
  constexpr std::uint64_t kMask = (std::uint64_t{1} << 21) - 1;
  const auto axis = [&](double v) {
      const auto i = static_cast<std::int64_t>(std::floor(v * inv_size));
      return static_cast<std::uint64_t>(i + kOffset) & kMask;
    };
  return (axis(x) << 42) | (axis(y) << 21) | axis(z);
}

CloudPreprocessor::CloudPreprocessor(const PreprocessorConfig & config)
: config_(config)
{
}

bool CloudPreprocessor::scanDuration(
  const sensor_msgs::msg::PointCloud2 & cloud, double & duration)
{
  const int off_t = doubleField(cloud, "timestamp");
  const std::size_t n = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (off_t < 0 || n == 0 || cloud.data.size() < n * cloud.point_step) {
    return false;
  }
  double last = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double t = readDouble(&cloud.data[i * cloud.point_step], off_t);
    if (std::isfinite(t) && t > last) {
      last = t;
    }
  }
  if (last <= 0.0) {
    return false;
  }
  duration = last - stampSeconds(cloud);
  return true;
}

bool CloudPreprocessor::process(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const tf2::Transform & base_from_sensor,
  const std::vector<tf2::Transform> & odom_from_base,
  double time_step,
  std::vector<CloudPoint> & out,
  PreprocessStats & stats)
{
  out.clear();
  stats = PreprocessStats();

  const int off_x = floatField(cloud, "x");
  const int off_y = floatField(cloud, "y");
  const int off_z = floatField(cloud, "z");
  const int off_i = floatField(cloud, "intensity");
  const std::size_t n = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (off_x < 0 || off_y < 0 || off_z < 0 || odom_from_base.empty() ||
    cloud.data.size() < n * cloud.point_step)
  {
    return false;
  }
  stats.input = n;

  // Deskewing: the pose nearest each point's time
  const int off_t = odom_from_base.size() > 1 && time_step > 0.0 ?
    doubleField(cloud, "timestamp") : -1;
  const double stamp = stampSeconds(cloud);
  const double inv_step = off_t >= 0 ? 1.0 / time_step : 0.0;
  const long last_pose = static_cast<long>(odom_from_base.size()) - 1;

  const double min_r2 = config_.min_range * config_.min_range;
  const double max_r2 = config_.max_range * config_.max_range;
  const auto & bmin = config_.body_min;
  const auto & bmax = config_.body_max;
  const bool use_voxels = config_.voxel_size > 0.0;
  const double inv_voxel = use_voxels ? 1.0 / config_.voxel_size : 0.0;
  voxels_.clear();

  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t * p = &cloud.data[i * cloud.point_step];
    const float x = readFloat(p, off_x);
    const float y = readFloat(p, off_y);
    const float z = readFloat(p, off_z);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    // Also drops (0, 0, 0) points without a return
    const double r2 = static_cast<double>(x) * x + static_cast<double>(y) * y;
    if (r2 < min_r2 || r2 > max_r2) {
      continue;
    }
    const tf2::Vector3 b = base_from_sensor * tf2::Vector3(x, y, z);
    if (b.x() >= bmin[0] && b.x() <= bmax[0] &&
      b.y() >= bmin[1] && b.y() <= bmax[1] &&
      b.z() >= bmin[2] && b.z() <= bmax[2])
    {
      continue;
    }
    ++stats.in_range;

    std::size_t pose = 0;
    if (off_t >= 0) {
      const double t = readDouble(p, off_t);
      if (std::isfinite(t)) {
        pose = static_cast<std::size_t>(
          std::clamp(std::lround((t - stamp) * inv_step), 0L, last_pose));
      }
    }
    const tf2::Vector3 o = odom_from_base[pose] * b;
    if (o.z() < config_.min_height || o.z() > config_.max_height) {
      continue;
    }
    ++stats.in_band;

    const float intensity = off_i >= 0 ? readFloat(p, off_i) : 0.0f;
    if (!use_voxels) {
      out.push_back(
        {static_cast<float>(o.x()), static_cast<float>(o.y()), static_cast<float>(o.z()),
          intensity});
      continue;
    }
    VoxelSum & v = voxels_[voxelKey(o.x(), o.y(), o.z(), inv_voxel)];
    v.sx += static_cast<float>(o.x());
    v.sy += static_cast<float>(o.y());
    v.sz += static_cast<float>(o.z());
    v.si += intensity;
    ++v.n;
  }

  if (use_voxels) {
    out.reserve(voxels_.size());
    for (const auto & kv : voxels_) {
      const VoxelSum & v = kv.second;
      const float inv_n = 1.0f / static_cast<float>(v.n);
      out.push_back({v.sx * inv_n, v.sy * inv_n, v.sz * inv_n, v.si * inv_n});
    }
  }
  stats.output = out.size();
  return true;
}
