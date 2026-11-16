#include "guide_dog_tracking/cluster_splitter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "guide_dog_tracking/clusterer.hpp"

// A point further than this many reaches from every claiming track belongs to
// none of them: it forms a part of its own (an object nobody tracked yet)
static constexpr double kLeftover = 1.5;

// A reason to cut: a candidate track, moving, or a candidate in most
// detections so far (a new track, before it has the votes to be a candidate)
static bool active(const Track & t)
{
  if (t.candidate || t.moving) {
    return true;
  }
  const int n = std::min(t.num_votes, 32);
  const std::uint32_t mask = n >= 32 ? 0xffffffffu : ((1u << n) - 1u);
  return n > 0 && 2 * __builtin_popcount(t.votes & mask) >= n;
}

ClusterSplitter::ClusterSplitter(const SplitterConfig & config, std::size_t min_points)
: config_(config), min_points_(std::max<std::size_t>(min_points, 1))
{
}

std::size_t ClusterSplitter::split(
  const std::vector<Track> & tracks, const std::vector<CloudPoint> & points,
  double sensor_x, double sensor_y,
  std::vector<Cluster> & clusters, std::vector<int> & point_cluster)
{
  if (!config_.enabled || clusters.empty()) {
    return 0;
  }

  claimants_.clear();
  for (std::size_t k = 0; k < tracks.size(); ++k) {
    const Track & t = tracks[k];
    if (t.state == TrackState::kTentative) {
      continue;
    }
    const double sigma = std::sqrt(std::max(t.cov_x[0], t.cov_y[0]));
    claimants_.push_back(
      {k, t.x, t.y, 0.5 * t.length + config_.margin + sigma, t.still, active(t), 0});
  }
  if (claimants_.size() < 2) {
    return 0;
  }

  members_.resize(clusters.size());
  for (std::vector<int> & m : members_) {
    m.clear();
  }
  for (std::size_t i = 0; i < point_cluster.size(); ++i) {
    if (point_cluster[i] >= 0) {
      members_[point_cluster[i]].push_back(static_cast<int>(i));
    }
  }

  out_.clear();
  std::size_t cut = 0;
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    const Cluster & cluster = clusters[c];
    const std::vector<int> & members = members_[c];

    // Tracks with enough of the cluster's points within their reach
    claiming_.clear();
    const bool near =
      std::hypot(cluster.x - sensor_x, cluster.y - sensor_y) <= config_.max_range;
    const double half_size = 0.5 * std::hypot(cluster.length, cluster.width);
    for (Claimant cl : claimants_) {
      if (std::hypot(cl.x - cluster.x, cl.y - cluster.y) > half_size + cl.reach) {
        continue;
      }
      const double reach2 = cl.reach * cl.reach;
      cl.claimed = 0;
      for (const int i : members) {
        const double dx = points[i].x - cl.x;
        const double dy = points[i].y - cl.y;
        cl.claimed += dx * dx + dy * dy <= reach2 ? 1 : 0;
      }
      if (cl.claimed >= config_.claim_points) {
        claiming_.push_back(cl);
      }
    }
    // Claiming tracks closer together than min_separation follow one object:
    // keep the one with the most points
    std::sort(
      claiming_.begin(), claiming_.end(),
      [](const Claimant & a, const Claimant & b) {return a.claimed > b.claimed;});
    kept_.clear();
    double longest = 0.0;
    for (const Claimant & cl : claiming_) {
      const bool duplicate = std::any_of(
        kept_.begin(), kept_.end(), [&](const Claimant & k) {
          return std::hypot(k.x - cl.x, k.y - cl.y) < config_.min_separation;
        });
      if (!duplicate) {
        kept_.push_back(cl);
        longest = std::max(longest, static_cast<double>(tracks[cl.track].length));
      }
    }

    const bool any_active = std::any_of(
      kept_.begin(), kept_.end(), [](const Claimant & k) {return k.active;});
    if (!near || kept_.size() < 2 || !any_active ||
      cluster.length <= longest + config_.extra_length)
    {
      const int index = static_cast<int>(out_.size());
      for (const int i : members) {
        point_cluster[i] = index;
      }
      out_.push_back(cluster);
      continue;
    }

    // Each point to the nearest claiming track, in units of its reach; the
    // last part collects points far from all of them
    parts_.assign(kept_.size() + 1, {});
    for (const int i : members) {
      double best = std::numeric_limits<double>::infinity();
      std::size_t best_k = kept_.size();
      for (std::size_t k = 0; k < kept_.size(); ++k) {
        const double d =
          std::hypot(points[i].x - kept_[k].x, points[i].y - kept_[k].y) / kept_[k].reach;
        if (kept_[k].still && d > 1.0) {
          continue;
        }
        if (d < best) {
          best = d;
          best_k = k;
        }
      }
      parts_[best > kLeftover ? kept_.size() : best_k].push_back(i);
    }
    for (const std::vector<int> & part : parts_) {
      if (part.size() < min_points_) {
        for (const int i : part) {
          point_cluster[i] = -1;
        }
        continue;
      }
      const int index = static_cast<int>(out_.size());
      for (const int i : part) {
        point_cluster[i] = index;
      }
      out_.push_back(Clusterer::describe(points, part));
    }
    ++cut;
  }
  clusters.swap(out_);
  return cut;
}
