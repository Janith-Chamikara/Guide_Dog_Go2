#include "guide_dog_tracking/shape_filter.hpp"

#include <algorithm>
#include <cmath>

ShapeFilter::ShapeFilter(const ShapeFilterConfig & config)
: config_(config)
{
  const double elevation = (config.upper_fov_deg - config.fov_margin_deg) * M_PI / 180.0;
  cos_elevation_ = std::cos(elevation);
  sin_elevation_ = std::sin(elevation);
}

void ShapeFilter::classify(
  std::vector<Cluster> & clusters, const tf2::Transform & odom_from_sensor) const
{
  const tf2::Vector3 origin = odom_from_sensor.getOrigin();
  const tf2::Matrix3x3 & rotation = odom_from_sensor.getBasis();
  const tf2::Transform sensor_from_odom = odom_from_sensor.inverse();
  for (Cluster & c : clusters) {
    const double range = std::hypot(c.x - origin.x(), c.y - origin.y());
    c.range = static_cast<float>(range);

    // The ring a candidate has to reach, at the cluster's bearing in the sensor
    // frame, turned into odom: its height at the cluster's range
    const tf2::Vector3 local = sensor_from_odom * tf2::Vector3(c.x, c.y, origin.z());
    const double bearing = std::atan2(local.y(), local.x());
    const tf2::Vector3 ray = rotation * tf2::Vector3(
      cos_elevation_ * std::cos(bearing), cos_elevation_ * std::sin(bearing), sin_elevation_);
    const double ring_top = origin.z() + range * ray.z() / std::hypot(ray.x(), ray.y());
    c.ring_top = static_cast<float>(ring_top);
    c.required_top = static_cast<float>(std::min(config_.min_top_height, ring_top));

    if (c.length > config_.max_length || c.width > config_.max_width) {
      c.label = ClusterLabel::kTooLarge;
    } else if (c.length < config_.min_length) {
      c.label = ClusterLabel::kTooSmall;
    } else if (c.min_z > config_.max_bottom_height) {
      c.label = ClusterLabel::kFloating;
    } else if (c.max_z < c.required_top) {
      c.label = ClusterLabel::kTooLow;
    } else {
      c.label = ClusterLabel::kCandidate;
    }
  }
}
