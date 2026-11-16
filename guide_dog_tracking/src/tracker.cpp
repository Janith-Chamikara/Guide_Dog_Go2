#include "guide_dog_tracking/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

// Pairing costs: a ruled-out pair, and leaving a track unpaired. Any real
// pair costs less than kUnpaired, so the pairing first pairs as many tracks
// as it can, then takes the lowest total.
static constexpr double kRuledOut = 1e9;
static constexpr double kUnpaired = 1e4;
// A step between scans longer than this (s), or backwards, drops all tracks
static constexpr double kMaxStep = 2.0;

static double square(double v)
{
  return v * v;
}

static int countBits(std::uint32_t bits, int window)
{
  const std::uint32_t mask = window >= 32 ? 0xffffffffu : ((1u << window) - 1u);
  return __builtin_popcount(bits & mask);
}

// The LiDAR saw above the cluster, so max_z is its real top
static bool topVisible(const Cluster & c)
{
  return c.max_z < c.ring_top;
}

// One-to-one assignment of rows to columns with the lowest total cost
// (Hungarian algorithm, with potentials), rows <= cols. cost is row-major,
// rows x cols. column[r]: the column given to row r.
static void assignMinCost(
  const std::vector<double> & cost, int rows, int cols, std::vector<int> & column)
{
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> u(rows + 1, 0.0);
  std::vector<double> v(cols + 1, 0.0);
  std::vector<double> minv(cols + 1);
  std::vector<int> row_of(cols + 1, 0);  // 1-based row in each column, 0: free
  std::vector<int> way(cols + 1, 0);
  std::vector<char> used(cols + 1);
  for (int i = 1; i <= rows; ++i) {
    row_of[0] = i;
    int j0 = 0;
    std::fill(minv.begin(), minv.end(), inf);
    std::fill(used.begin(), used.end(), 0);
    do {
      used[j0] = 1;
      const int i0 = row_of[j0];
      double delta = inf;
      int j1 = 0;
      for (int j = 1; j <= cols; ++j) {
        if (used[j]) {
          continue;
        }
        const double cur = cost[static_cast<std::size_t>(i0 - 1) * cols + (j - 1)] - u[i0] - v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (int j = 0; j <= cols; ++j) {
        if (used[j]) {
          u[row_of[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (row_of[j0] != 0);
    do {
      const int j1 = way[j0];
      row_of[j0] = row_of[j1];
      j0 = j1;
    } while (j0 != 0);
  }
  column.assign(rows, -1);
  for (int j = 1; j <= cols; ++j) {
    if (row_of[j] != 0) {
      column[row_of[j] - 1] = j - 1;
    }
  }
}

Tracker::Tracker(const TrackerConfig & config)
: config_(config)
{
  config_.confirm_window = std::clamp(config_.confirm_window, 1, 32);
  config_.candidate_window = std::clamp(config_.candidate_window, 1, 32);
  measurement_var_ = square(config_.position_noise);
  accel_var_ = square(config_.accel_noise);
  still_measurement_var_ = square(config_.still_position_noise);
  still_accel_var_ = square(config_.still_accel_noise);
}

double Tracker::measurementVar(const Track & track) const
{
  return track.still ? still_measurement_var_ : measurement_var_;
}

void Tracker::reset()
{
  tracks_.clear();
  last_stamp_ = -1.0;
}

void Tracker::predict(double stamp, TrackerStats & stats)
{
  stats = TrackerStats();
  if (last_stamp_ >= 0.0 && (stamp < last_stamp_ || stamp - last_stamp_ > kMaxStep)) {
    stats.deleted = tracks_.size();
    stats.reset = true;
    reset();
  }
  const double dt = last_stamp_ >= 0.0 ? stamp - last_stamp_ : 0.0;
  last_stamp_ = stamp;
  for (Track & track : tracks_) {
    predictTrack(track, dt);
  }
}

void Tracker::update(const std::vector<Cluster> & clusters, TrackerStats & stats)
{
  const double stamp = last_stamp_;

  // Pair tracks (rows) with clusters, or with their own "unpaired" column
  const int nt = static_cast<int>(tracks_.size());
  const int nc = static_cast<int>(clusters.size());
  track_cluster_.assign(nt, -1);
  if (nt > 0 && nc > 0) {
    const int cols = nc + nt;
    cost_.assign(static_cast<std::size_t>(nt) * cols, kRuledOut);
    for (int t = 0; t < nt; ++t) {
      double * row = &cost_[static_cast<std::size_t>(t) * cols];
      for (int c = 0; c < nc; ++c) {
        const double s = score(tracks_[t], clusters[c]);
        if (s >= 0.0) {
          row[c] = s;
        }
      }
      row[nc + t] = kUnpaired;
    }
    std::vector<int> column;
    assignMinCost(cost_, nt, cols, column);
    for (int t = 0; t < nt; ++t) {
      const int c = column[t];
      if (c >= 0 && c < nc && cost_[static_cast<std::size_t>(t) * cols + c] < kUnpaired) {
        track_cluster_[t] = c;
      }
    }
  }

  cluster_used_.assign(nc, 0);
  for (int t = 0; t < nt; ++t) {
    Track & track = tracks_[t];
    const int c = track_cluster_[t];
    track.recent <<= 1;
    if (c >= 0) {
      correct(track, clusters[c], stamp);
      track.recent |= 1u;
      track.misses = 0;
      cluster_used_[c] = 1;
      ++stats.matched;
    } else {
      ++track.misses;
    }
    if (track.state == TrackState::kTentative) {
      if (countBits(track.recent, config_.confirm_window) >= config_.confirm_hits) {
        track.state = TrackState::kConfirmed;
      }
    } else {
      track.state = c >= 0 ? TrackState::kConfirmed : TrackState::kCoasting;
    }
  }

  const std::size_t before = tracks_.size();
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [&](const Track & track) {
        if (track.state == TrackState::kTentative) {
          return track.misses >= config_.tentative_misses;
        }
        return stamp - track.last_seen >
        (track.still ? config_.still_coast_time : config_.coast_time);
      }),
    tracks_.end());
  stats.deleted += before - tracks_.size();

  for (int c = 0; c < nc; ++c) {
    if (!cluster_used_[c]) {
      startTrack(clusters[c], stamp);
      ++stats.created;
    }
  }

  for (const Track & track : tracks_) {
    ++stats.tracks;
    if (track.state == TrackState::kTentative) {
      continue;
    }
    ++stats.reported;
    stats.still += track.still ? 1 : 0;
    if (track.candidate) {
      ++stats.candidates;
      stats.moving += track.moving ? 1 : 0;
    }
  }
}

void Tracker::predictTrack(Track & track, double dt) const
{
  if (dt <= 0.0) {
    return;
  }
  // Nearly constant velocity, per axis: white-noise acceleration, and the
  // velocity fading towards zero (factor a) so that a track that is not
  // seen slows down. Still tracks allow far less acceleration.
  const double dt2 = dt * dt;
  const double q = track.still ? still_accel_var_ : accel_var_;
  const double a = config_.velocity_decay_time > 0.0 ?
    std::exp(-dt / config_.velocity_decay_time) : 1.0;
  const auto step = [&](double & p, double & v, std::array<double, 3> & c) {
      p += v * dt;
      v *= a;
      const double pp = c[0] + 2.0 * dt * c[1] + dt2 * c[2] + q * dt2 * dt / 3.0;
      const double pv = a * (c[1] + dt * c[2]) + q * dt2 / 2.0;
      const double vv = a * a * c[2] + q * dt;
      c = {{pp, pv, vv}};
    };
  step(track.x, track.vx, track.cov_x);
  step(track.y, track.vy, track.cov_y);
}

double Tracker::positionDistance(const Track & track, const Cluster & cluster) const
{
  const double r = measurementVar(track);
  return square(cluster.x - track.x) / (track.cov_x[0] + r) +
         square(cluster.y - track.y) / (track.cov_y[0] + r);
}

double Tracker::score(const Track & track, const Cluster & cluster) const
{
  if (std::hypot(cluster.x - track.x, cluster.y - track.y) > config_.max_distance) {
    return -1.0;
  }
  const double d2 = positionDistance(track, cluster);
  if (d2 > config_.gate) {
    return -1.0;
  }
  double s = d2 +
    square((cluster.length - track.length) / config_.length_scale) +
    square((cluster.width - track.width) / config_.width_scale);
  if (track.top_known && topVisible(cluster)) {
    s += square((cluster.max_z - track.top) / config_.height_scale);
  }
  return s;
}

void Tracker::correct(Track & track, const Cluster & cluster, double stamp) const
{
  const double r = measurementVar(track);
  const auto update = [r](double & p, double & v, std::array<double, 3> & c, double z) {
      const double s = c[0] + r;
      const double k0 = c[0] / s;
      const double k1 = c[1] / s;
      const double innovation = z - p;
      p += k0 * innovation;
      v += k1 * innovation;
      c = {{(1.0 - k0) * c[0], (1.0 - k0) * c[1], c[2] - k1 * c[1]}};
    };
  update(track.x, track.vx, track.cov_x, cluster.x);
  update(track.y, track.vy, track.cov_y, cluster.y);
  const double speed = std::hypot(track.vx, track.vy);
  if (speed > config_.max_speed) {
    track.vx *= config_.max_speed / speed;
    track.vy *= config_.max_speed / speed;
  }

  const float a = static_cast<float>(config_.size_smoothing);
  track.length += a * (cluster.length - track.length);
  track.width += a * (cluster.width - track.width);
  if (topVisible(cluster)) {
    if (track.top_known) {
      track.top += a * (cluster.max_z - track.top);
    } else {
      track.top = cluster.max_z;
      track.top_known = true;
    }
  }

  track.last_seen = stamp;
  ++track.hits;
  track.votes = (track.votes << 1) | (cluster.label == ClusterLabel::kCandidate ? 1u : 0u);
  track.num_votes = std::min(track.num_votes + 1, config_.candidate_window);
  track.candidate = track.num_votes >= config_.candidate_min_votes &&
    countBits(track.votes, track.num_votes) >= config_.candidate_fraction * track.num_votes;
  updateMoving(track, stamp);

  // Still mode: not a candidate track, and slow for still_time
  if (std::hypot(track.vx, track.vy) < config_.still_speed) {
    if (track.slow_since < 0.0) {
      track.slow_since = stamp;
    }
  } else {
    track.slow_since = -1.0;
  }
  track.still = !track.candidate && track.slow_since >= 0.0 &&
    stamp - track.slow_since >= config_.still_time;
}

void Tracker::updateMoving(Track & track, double stamp) const
{
  if (std::hypot(track.vx, track.vy) > config_.moving_speed) {
    if (track.fast_since < 0.0) {
      track.fast_since = stamp;
    }
  } else {
    track.fast_since = -1.0;
  }
  const bool fast = track.fast_since >= 0.0 &&
    stamp - track.fast_since >= config_.moving_speed_time;

  track.history.push_back({stamp, track.x, track.y});
  while (track.history.size() > 1 && track.history.front().t < stamp - config_.moving_window) {
    track.history.pop_front();
  }
  const TrackSample & oldest = track.history.front();
  const bool moved = std::hypot(track.x - oldest.x, track.y - oldest.y) >= config_.moving_distance;
  track.moving = fast || moved;
}

void Tracker::startTrack(const Cluster & cluster, double stamp)
{
  Track track;
  track.id = next_id_++;
  track.x = cluster.x;
  track.y = cluster.y;
  track.cov_x = {{measurement_var_, 0.0, square(config_.initial_speed_std)}};
  track.cov_y = track.cov_x;
  track.length = cluster.length;
  track.width = cluster.width;
  if (topVisible(cluster)) {
    track.top = cluster.max_z;
    track.top_known = true;
  }
  track.first_seen = stamp;
  track.last_seen = stamp;
  track.hits = 1;
  track.recent = 1u;
  track.votes = cluster.label == ClusterLabel::kCandidate ? 1u : 0u;
  track.num_votes = 1;
  track.history.push_back({stamp, track.x, track.y});
  tracks_.push_back(track);
}
