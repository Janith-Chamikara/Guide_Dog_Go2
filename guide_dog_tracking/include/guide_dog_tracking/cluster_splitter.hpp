#ifndef GUIDE_DOG_TRACKING__CLUSTER_SPLITTER_HPP_
#define GUIDE_DOG_TRACKING__CLUSTER_SPLITTER_HPP_

#include <cstddef>
#include <vector>

#include "guide_dog_tracking/types.hpp"

// Step 3b of the tracker: cuts clusters that hold two or more tracked
// objects. Clustering joins anything closer than its tolerance, so two people
// walking side by side, or a person passing close to furniture, become one
// cluster: its centre is wrong for both, it looks too large for a person, and
// only one track can pair with it. The tracks, predicted to this scan, say
// where the objects should be. A confirmed or coasting track claims a
// cluster when enough of its points lie within the track's reach. A cluster
// within max_range of the LiDAR, claimed by tracks far enough apart, longer
// than each of them, and with a candidate track, a moving track or a new
// track labelled candidate among them, is cut: each point goes to the
// claiming track it is nearest to, in units of that track's reach (a track
// in still mode only takes points within its reach). Each part becomes a
// cluster of its own; ShapeFilter labels it afterwards.
//
// Without such a track, the cluster is one object or a furniture group with
// several tracks along it: cutting it would keep those pieces alive, and
// some are person-shaped (bags 2026-10-21: up to 4 cuts per scan and more
// false candidate tracks). Further than max_range the XT16's rings are too
// far apart to cut reliably.
class ClusterSplitter
{
public:
  // min_points: smallest part kept as a cluster (the clusterer's minimum)
  ClusterSplitter(const SplitterConfig & config, std::size_t min_points);

  // Cuts the clusters in place and updates point_cluster (index into
  // clusters per point, -1 unclustered). tracks: predicted to this scan;
  // sensor_x, sensor_y: the LiDAR in odom. Returns how many clusters were cut.
  std::size_t split(
    const std::vector<Track> & tracks, const std::vector<CloudPoint> & points,
    double sensor_x, double sensor_y,
    std::vector<Cluster> & clusters, std::vector<int> & point_cluster);

  const SplitterConfig & config() const {return config_;}

private:
  // A track that can claim clusters this scan
  struct Claimant
  {
    std::size_t track;
    double x;
    double y;
    double reach;
    bool still;
    bool active;          // a candidate track, moving, or mostly candidate: a reason to cut
    std::size_t claimed;  // points of the current cluster within reach
  };

  SplitterConfig config_;
  std::size_t min_points_;

  // Reused between scans
  std::vector<std::vector<int>> members_;
  std::vector<Claimant> claimants_;
  std::vector<Claimant> claiming_;
  std::vector<Claimant> kept_;
  std::vector<std::vector<int>> parts_;
  std::vector<Cluster> out_;
};

#endif  // GUIDE_DOG_TRACKING__CLUSTER_SPLITTER_HPP_
