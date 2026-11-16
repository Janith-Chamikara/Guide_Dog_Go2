#include "guide_dog_tracking/map_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>

#include <geometry_msgs/msg/quaternion.hpp>

// Cell scores: on a wall, and a hit (within half of match_distance)
static constexpr int kMaxScore = 100;
static constexpr int kHitScore = 50;
// Yaw steps of the two passes (rad). The coarse pass steps x, y by two
// cells over the whole window, the fine pass by one cell and kFineYawStep
// around the coarse best.
static constexpr double kCoarseYawStep = 1.0 * M_PI / 180.0;
static constexpr double kFineYawStep = 0.25 * M_PI / 180.0;
// Pull towards the start pose, for directions the walls do not pin down (along
// a plain corridor): at the window's edge it costs 2 % of a perfect fit,
// within 0.1 m and 1 deg less than 0.2 %
static constexpr double kPriorWeight = 0.02;

static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

MapMatcher::MapMatcher(const MapMatcherConfig & config)
: config_(config)
{
}

bool MapMatcher::build(const nav_msgs::msg::OccupancyGrid & grid, int occupied_threshold)
{
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  const double res = grid.info.resolution;
  const std::size_t total = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  score_.clear();
  if (w <= 0 || h <= 0 || res <= 0.0 || grid.data.size() != total ||
    config_.match_distance <= 0.0)
  {
    width_ = 0;
    height_ = 0;
    return false;
  }

  width_ = w;
  height_ = h;
  resolution_ = res;
  origin_x_ = grid.info.origin.position.x;
  origin_y_ = grid.info.origin.position.y;
  const double yaw = yawFromQuaternion(grid.info.origin.orientation);
  origin_cos_ = std::cos(yaw);
  origin_sin_ = std::sin(yaw);

  // Score of each cell offset within match_distance of a wall cell
  struct Offset
  {
    int dx;
    int dy;
    std::uint8_t score;
  };
  std::vector<Offset> brush;
  const int r = static_cast<int>(std::ceil(config_.match_distance / res));
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const double d = res * std::hypot(dx, dy);
      const long s = std::lround(kMaxScore * (1.0 - d / config_.match_distance));
      if (s > 0) {
        brush.push_back({dx, dy, static_cast<std::uint8_t>(s)});
      }
    }
  }

  score_.assign(total, 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (grid.data[static_cast<std::size_t>(y) * w + x] < occupied_threshold) {
        continue;
      }
      for (const Offset & b : brush) {
        const int nx = x + b.dx;
        const int ny = y + b.dy;
        if (nx >= 0 && nx < w && ny >= 0 && ny < h) {
          std::uint8_t & s = score_[static_cast<std::size_t>(ny) * w + nx];
          s = std::max(s, b.score);
        }
      }
    }
  }
  return true;
}

MapMatch MapMatcher::match(
  const std::vector<CloudPoint> & points, double center_x, double center_y)
{
  MapMatch m;
  m.points = points.size();
  if (!ready() || points.empty() || points.size() < config_.min_points) {
    return m;
  }

  // Into cells along the grid's axes. A turn about the centre is the same
  // turn in map and in grid axes.
  const auto toCells = [this](double x, double y, double & cx, double & cy) {
      const double dx = x - origin_x_;
      const double dy = y - origin_y_;
      cx = (origin_cos_ * dx + origin_sin_ * dy) / resolution_;
      cy = (-origin_sin_ * dx + origin_cos_ * dy) / resolution_;
    };
  toCells(center_x, center_y, center_cx_, center_cy_);
  const std::size_t n = points.size();
  rel_x_.resize(n);
  rel_y_.resize(n);
  cell_x_.resize(n);
  cell_y_.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    double cx;
    double cy;
    toCells(points[i].x, points[i].y, cx, cy);
    rel_x_[i] = cx - center_cx_;
    rel_y_[i] = cy - center_cy_;
  }

  // Coarse grid: x, y in steps of two cells, yaw in kCoarseYawStep
  const int xy_steps = std::max(
    1, static_cast<int>(std::lround(config_.window_xy / (2.0 * resolution_))));
  const int yaw_steps = std::max(
    1, static_cast<int>(std::lround(config_.window_yaw_deg * M_PI / 180.0 / kCoarseYawStep)));
  const double xy_window = 2.0 * xy_steps;  // cells
  const double yaw_window = yaw_steps * kCoarseYawStep;
  const double norm = 1.0 / (static_cast<double>(kMaxScore) * static_cast<double>(n));
  const auto value = [&](int total, int ox, int oy, double yaw) {
      const double fx = ox / xy_window;
      const double fy = oy / xy_window;
      const double fyaw = yaw / yaw_window;
      return total * norm - kPriorWeight * (fx * fx + fy * fy + fyaw * fyaw);
    };

  std::size_t hits = 0;
  turn(0.0);
  sum(0, 0, hits);
  m.prior_hit_fraction = static_cast<double>(hits) / static_cast<double>(n);

  double best = -std::numeric_limits<double>::infinity();
  int best_ox = 0;
  int best_oy = 0;
  double best_yaw = 0.0;
  std::size_t best_hits = 0;
  for (int k = -yaw_steps; k <= yaw_steps; ++k) {
    const double yaw = k * kCoarseYawStep;
    turn(yaw);
    for (int iy = -xy_steps; iy <= xy_steps; ++iy) {
      for (int ix = -xy_steps; ix <= xy_steps; ++ix) {
        const int total = sum(2 * ix, 2 * iy, hits);
        const double v = value(total, 2 * ix, 2 * iy, yaw);
        if (v > best) {
          best = v;
          best_ox = 2 * ix;
          best_oy = 2 * iy;
          best_yaw = yaw;
          best_hits = hits;
          m.at_edge = std::abs(k) == yaw_steps || std::abs(ix) == xy_steps ||
            std::abs(iy) == xy_steps;
        }
      }
    }
  }

  // Fine: around the coarse best, up to half a coarse step each way
  const int coarse_ox = best_ox;
  const int coarse_oy = best_oy;
  const double coarse_yaw = best_yaw;
  const int fine_steps = static_cast<int>(std::lround(0.5 * kCoarseYawStep / kFineYawStep));
  for (int k = -fine_steps; k <= fine_steps; ++k) {
    const double yaw = coarse_yaw + k * kFineYawStep;
    turn(yaw);
    for (int oy = coarse_oy - 1; oy <= coarse_oy + 1; ++oy) {
      for (int ox = coarse_ox - 1; ox <= coarse_ox + 1; ++ox) {
        const int total = sum(ox, oy, hits);
        const double v = value(total, ox, oy, yaw);
        if (v > best) {
          best = v;
          best_ox = ox;
          best_oy = oy;
          best_yaw = yaw;
          best_hits = hits;
        }
      }
    }
  }

  // Grid axes -> map
  const double gx = best_ox * resolution_;
  const double gy = best_oy * resolution_;
  m.dx = origin_cos_ * gx - origin_sin_ * gy;
  m.dy = origin_sin_ * gx + origin_cos_ * gy;
  m.dyaw = best_yaw;
  m.hit_fraction = static_cast<double>(best_hits) / static_cast<double>(n);
  m.ok = !m.at_edge && m.hit_fraction >= config_.min_hit_fraction;
  return m;
}

void MapMatcher::turn(double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  for (std::size_t i = 0; i < rel_x_.size(); ++i) {
    cell_x_[i] = static_cast<int>(std::floor(c * rel_x_[i] - s * rel_y_[i] + center_cx_));
    cell_y_[i] = static_cast<int>(std::floor(s * rel_x_[i] + c * rel_y_[i] + center_cy_));
  }
}

int MapMatcher::sum(int ox, int oy, std::size_t & hits) const
{
  int total = 0;
  hits = 0;
  for (std::size_t i = 0; i < cell_x_.size(); ++i) {
    const int x = cell_x_[i] + ox;
    const int y = cell_y_[i] + oy;
    if (x < 0 || x >= width_ || y < 0 || y >= height_) {
      continue;
    }
    const int s = score_[static_cast<std::size_t>(y) * width_ + x];
    total += s;
    hits += s >= kHitScore ? 1 : 0;
  }
  return total;
}
