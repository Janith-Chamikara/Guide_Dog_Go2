#ifndef GUIDE_DOG_TRACKING__CLUSTERER_HPP_
#define GUIDE_DOG_TRACKING__CLUSTERER_HPP_

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "guide_dog_tracking/types.hpp"

// Step 3 of the tracker: groups foreground points into clusters. Points
// within `tolerance` of each other in x-y are connected (z ignored); a grid
// of tolerance-sized cells limits each search to the 3x3 cells around a
// point. A few thousand points take well under a millisecond, no PCL needed.
class Clusterer
{
public:
  explicit Clusterer(const ClustererConfig & config);

  // point_cluster[i] is the index in clusters of point i, or -1 when its
  // group had fewer than min_points
  void cluster(
    const std::vector<CloudPoint> & points,
    std::vector<Cluster> & clusters,
    std::vector<int> & point_cluster);

  const ClustererConfig & config() const {return config_;}

  // Centroid, main axis (2D PCA), footprint and height range of
  // points[members] (members not empty). Labels are left to ShapeFilter.
  static Cluster describe(const std::vector<CloudPoint> & points, const std::vector<int> & members);

private:
  void addCluster(
    const std::vector<CloudPoint> & points, std::vector<Cluster> & clusters,
    std::vector<int> & point_cluster);

  ClustererConfig config_;

  // Reused between clouds
  std::vector<std::pair<std::uint64_t, int>> keyed_;  // (cell, point), sorted by cell
  std::unordered_map<std::uint64_t, std::pair<int, int>> cells_;  // cell -> [begin, end) in keyed_
  std::vector<std::int64_t> cell_x_;
  std::vector<std::int64_t> cell_y_;
  std::vector<std::uint8_t> visited_;
  std::vector<int> members_;
};

#endif  // GUIDE_DOG_TRACKING__CLUSTERER_HPP_
