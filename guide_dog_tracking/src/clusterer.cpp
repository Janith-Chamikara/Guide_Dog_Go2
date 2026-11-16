#include "guide_dog_tracking/clusterer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

static std::uint64_t cellKey(std::int64_t ix, std::int64_t iy)
{
  constexpr std::int64_t kOffset = std::int64_t{1} << 31;
  return (static_cast<std::uint64_t>(ix + kOffset) << 32) |
         (static_cast<std::uint64_t>(iy + kOffset) & 0xffffffffULL);
}

Clusterer::Clusterer(const ClustererConfig & config)
: config_(config)
{
}

void Clusterer::cluster(
  const std::vector<CloudPoint> & points,
  std::vector<Cluster> & clusters,
  std::vector<int> & point_cluster)
{
  clusters.clear();
  const std::size_t n = points.size();
  point_cluster.assign(n, -1);
  if (n == 0 || config_.tolerance <= 0.0) {
    return;
  }

  // Bucket the points by grid cell
  const double inv_cell = 1.0 / config_.tolerance;
  const double tol2 = config_.tolerance * config_.tolerance;
  keyed_.resize(n);
  cell_x_.resize(n);
  cell_y_.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    cell_x_[i] = static_cast<std::int64_t>(std::floor(points[i].x * inv_cell));
    cell_y_[i] = static_cast<std::int64_t>(std::floor(points[i].y * inv_cell));
    keyed_[i] = {cellKey(cell_x_[i], cell_y_[i]), static_cast<int>(i)};
  }
  std::sort(keyed_.begin(), keyed_.end());
  cells_.clear();
  for (std::size_t b = 0; b < n; ) {
    std::size_t e = b + 1;
    while (e < n && keyed_[e].first == keyed_[b].first) {
      ++e;
    }
    cells_[keyed_[b].first] = {static_cast<int>(b), static_cast<int>(e)};
    b = e;
  }

  // Flood fill from each unvisited point
  visited_.assign(n, 0);
  for (std::size_t seed = 0; seed < n; ++seed) {
    if (visited_[seed] != 0) {
      continue;
    }
    visited_[seed] = 1;
    members_.clear();
    members_.push_back(static_cast<int>(seed));
    for (std::size_t q = 0; q < members_.size(); ++q) {
      const int i = members_[q];
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          const auto it = cells_.find(cellKey(cell_x_[i] + dx, cell_y_[i] + dy));
          if (it == cells_.end()) {
            continue;
          }
          for (int k = it->second.first; k < it->second.second; ++k) {
            const int j = keyed_[k].second;
            if (visited_[j] != 0) {
              continue;
            }
            const double ex = points[j].x - points[i].x;
            const double ey = points[j].y - points[i].y;
            if (ex * ex + ey * ey <= tol2) {
              visited_[j] = 1;
              members_.push_back(j);
            }
          }
        }
      }
    }
    if (members_.size() >= config_.min_points) {
      addCluster(points, clusters, point_cluster);
    }
  }
}

void Clusterer::addCluster(
  const std::vector<CloudPoint> & points, std::vector<Cluster> & clusters,
  std::vector<int> & point_cluster)
{
  const int index = static_cast<int>(clusters.size());
  for (const int i : members_) {
    point_cluster[i] = index;
  }
  clusters.push_back(describe(points, members_));
}

Cluster Clusterer::describe(
  const std::vector<CloudPoint> & points,
  const std::vector<int> & members)
{
  const double n = static_cast<double>(members.size());
  double mx = 0.0;
  double my = 0.0;
  for (const int i : members) {
    mx += points[i].x;
    my += points[i].y;
  }
  mx /= n;
  my /= n;

  double sxx = 0.0;
  double syy = 0.0;
  double sxy = 0.0;
  float min_z = std::numeric_limits<float>::max();
  float max_z = std::numeric_limits<float>::lowest();
  for (const int i : members) {
    const double dx = points[i].x - mx;
    const double dy = points[i].y - my;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
    min_z = std::min(min_z, points[i].z);
    max_z = std::max(max_z, points[i].z);
  }
  const double yaw = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const double ax = std::cos(yaw);
  const double ay = std::sin(yaw);

  double min_u = std::numeric_limits<double>::max();
  double max_u = std::numeric_limits<double>::lowest();
  double min_v = min_u;
  double max_v = max_u;
  for (const int i : members) {
    const double dx = points[i].x - mx;
    const double dy = points[i].y - my;
    const double u = dx * ax + dy * ay;
    const double v = -dx * ay + dy * ax;
    min_u = std::min(min_u, u);
    max_u = std::max(max_u, u);
    min_v = std::min(min_v, v);
    max_v = std::max(max_v, v);
  }

  Cluster c;
  c.x = static_cast<float>(mx);
  c.y = static_cast<float>(my);
  c.yaw = static_cast<float>(yaw);
  c.length = static_cast<float>(max_u - min_u);
  c.width = static_cast<float>(max_v - min_v);
  c.min_z = min_z;
  c.max_z = max_z;
  c.num_points = members.size();
  return c;
}
