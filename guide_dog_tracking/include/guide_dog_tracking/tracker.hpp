#ifndef GUIDE_DOG_TRACKING__TRACKER_HPP_
#define GUIDE_DOG_TRACKING__TRACKER_HPP_

#include <cstdint>
#include <vector>

#include "guide_dog_tracking/types.hpp"

// Step 5 of the tracker: follows clusters over scans (src/plan.tracking.md).
// Each scan: every track is predicted to the scan's time (constant-velocity
// Kalman filter, x and y independent); every track-cluster pair gets a
// score, its position distance in units of the track's uncertainty plus
// small size and top-height terms; pairs past the gate are ruled out; the
// pairs with the lowest total score are picked one-to-one (Hungarian
// algorithm, each track may also stay unpaired); paired tracks are updated,
// unpaired clusters start tentative tracks, and unpaired tracks miss a scan.
// Tracks live in odom, which is continuous, and every cluster is tracked:
// whether a track is a candidate (person-shaped; the camera confirms whether
// it is a person) is a vote over its last labels. Velocity fades towards
// zero (a coasting track slows down) and is capped; a track that is not a
// candidate and has stood still for a while switches to still mode
// (little acceleration and position noise allowed, so a narrow search area),
// so a person walking close past furniture keeps their own track.
class Tracker
{
public:
  explicit Tracker(const TrackerConfig & config);

  // Start of each scan: moves every track to stamp (s) and resets stats.
  // Time going backwards or jumping more than 2 s drops all tracks (a bag
  // started again). Between the two calls, tracks() are predicted to this
  // scan (ClusterSplitter uses them).
  void predict(double stamp, TrackerStats & stats);
  // Then: pairs this scan's clusters (odom) with the tracks, updates them,
  // starts new ones and deletes lost ones.
  void update(const std::vector<Cluster> & clusters, TrackerStats & stats);

  void reset();
  const std::vector<Track> & tracks() const {return tracks_;}
  const TrackerConfig & config() const {return config_;}

private:
  void predictTrack(Track & track, double dt) const;
  // Squared position distance in units of the track's uncertainty
  double positionDistance(const Track & track, const Cluster & cluster) const;
  // Full pairing score, or a negative number when the pair is ruled out
  double score(const Track & track, const Cluster & cluster) const;
  void correct(Track & track, const Cluster & cluster, double stamp) const;
  void startTrack(const Cluster & cluster, double stamp);
  void updateMoving(Track & track, double stamp) const;
  // Measurement noise of a cluster's centre for this track (variance)
  double measurementVar(const Track & track) const;

  TrackerConfig config_;
  std::vector<Track> tracks_;
  std::uint32_t next_id_ = 1;
  double last_stamp_ = -1.0;
  double measurement_var_;        // position_noise^2
  double accel_var_;              // accel_noise^2
  double still_measurement_var_;  // still_position_noise^2
  double still_accel_var_;        // still_accel_noise^2

  // Reused between scans
  std::vector<double> cost_;
  std::vector<int> track_cluster_;
  std::vector<char> cluster_used_;
};

#endif  // GUIDE_DOG_TRACKING__TRACKER_HPP_
