#include "guide_dog_tracking/map_mask.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/quaternion.hpp>

static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

MapMaskStats MapMask::build(
  const nav_msgs::msg::OccupancyGrid & grid,
  double inflation_radius,
  int occupied_threshold)
{
  MapMaskStats s;
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  const double res = grid.info.resolution;
  const std::size_t total = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);

  if (w <= 0 || h <= 0 || res <= 0.0 || grid.data.size() != total) {
    keep_.clear();
    width_ = 0;
    height_ = 0;
    return s;
  }

  frame_id_ = grid.header.frame_id;
  width_ = w;
  height_ = h;
  occupied_threshold_ = occupied_threshold;
  resolution_ = static_cast<float>(res);
  inv_resolution_ = static_cast<float>(1.0 / res);
  origin_x_ = static_cast<float>(grid.info.origin.position.x);
  origin_y_ = static_cast<float>(grid.info.origin.position.y);

  const double yaw = yawFromQuaternion(grid.info.origin.orientation);
  origin_cos_ = static_cast<float>(std::cos(yaw));
  origin_sin_ = static_cast<float>(std::sin(yaw));

  // Precompute circular brush offsets (dx, dy) in grid cells
  const int r_cells = std::max(0, static_cast<int>(std::ceil(inflation_radius / res - 1e-3)));
  const double r_with_eps = inflation_radius / res + 1e-3;
  const double r_sq = r_with_eps * r_with_eps;

  std::vector<std::pair<int, int>> offsets;
  offsets.reserve(static_cast<std::size_t>((2 * r_cells + 1) * (2 * r_cells + 1)));
  for (int dy = -r_cells; dy <= r_cells; ++dy) {
    for (int dx = -r_cells; dx <= r_cells; ++dx) {
      if (static_cast<double>(dx * dx + dy * dy) <= r_sq) {
        offsets.emplace_back(dx, dy);
      }
    }
  }

  // Start with known free cells marked as 1, unknown (< 0) or occupied (>= threshold) as 0
  keep_.assign(total, 0);
  for (std::size_t i = 0; i < total; ++i) {
    const std::int8_t val = grid.data[i];
    if (val >= 0 && val < occupied_threshold) {
      keep_[i] = 1;
      ++s.free_cells;
    } else if (val >= occupied_threshold) {
      ++s.occupied_cells;
    }
  }

  // Stamp the circular inflation mask around every occupied cell
  for (int y = 0; y < h; ++y) {
    const int row_offset = y * w;
    for (int x = 0; x < w; ++x) {
      const std::int8_t val = grid.data[row_offset + x];
      if (val >= occupied_threshold) {
        for (const auto & [dx, dy] : offsets) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx >= 0 && nx < w && ny >= 0 && ny < h) {
            keep_[ny * w + nx] = 0;
          }
        }
      }
    }
  }

  for (std::uint8_t v : keep_) {
    if (v != 0) {
      ++s.foreground_cells;
    }
  }

  s.width = w;
  s.height = h;
  s.resolution = res;
  return s;
}

bool MapMask::isForeground(float x, float y) const
{
  if (keep_.empty()) {
    return false;
  }

  // 1. Shift by map origin
  const float dx = x - origin_x_;
  const float dy = y - origin_y_;

  // 2. Rotate into the grid's local frame by -origin_yaw
  const float rx = origin_cos_ * dx + origin_sin_ * dy;
  const float ry = -origin_sin_ * dx + origin_cos_ * dy;

  // 3. Convert meters to grid cell indices (floor handles negative numbers properly)
  const int gx = static_cast<int>(std::floor(rx * inv_resolution_));
  const int gy = static_cast<int>(std::floor(ry * inv_resolution_));

  // 4. Bounds check
  if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) {
    return false;
  }

  // 5. 1D flat vector lookup
  return keep_[gy * width_ + gx] != 0;
}

nav_msgs::msg::OccupancyGrid MapMask::toGrid(const nav_msgs::msg::OccupancyGrid & grid) const
{
  nav_msgs::msg::OccupancyGrid out;
  out.header = grid.header;
  out.info = grid.info;
  if (keep_.size() != grid.data.size()) {
    return out;
  }

  out.data.resize(grid.data.size());
  for (std::size_t i = 0; i < grid.data.size(); ++i) {
    const std::int8_t val = grid.data[i];
    if (keep_[i] != 0) {
      out.data[i] = 0;
    } else if (val >= occupied_threshold_) {
      out.data[i] = 100;
    } else if (val >= 0) {
      out.data[i] = 50;
    } else {
      out.data[i] = -1;
    }
  }
  return out;
}
