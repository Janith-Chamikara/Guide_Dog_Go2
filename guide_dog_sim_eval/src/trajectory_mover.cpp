// Gazebo (gz-sim 8) world system: moves models along timed paths.
//
// Every simulation step it sets the world pose of each named model to its
// path's pose at the current simulation time, interpolated linearly between
// path points (angles along the shortest turn). It moves the people and the
// LiDAR rig of the evaluation worlds and the people: Fuel standing models
// (their Pose) and Fuel actors (their trajectory pose and animation time, see
// moveActor). A path with neither a model nor an actor of its name is left
// alone after kMaxLookups steps.
//
// <walkers> (optional, no longer generated): people made of shapes, a body
// model plus two leg models (a leg's origin is its hip, the leg hangs along
// -z) that swing about the hip with a gait phase that advances with the
// distance walked.
//
// SDF, inside <world>:
//   <plugin filename="guide_dog_trajectory_mover"
//           name="guide_dog_sim_eval::TrajectoryMover">
//     <paths>/abs/path/paths.csv</paths>
//     <walkers>/abs/path/walkers.csv</walkers>   <!-- optional -->
//     <pose_topic>/sim_eval/set_pose</pose_topic> <!-- optional -->
//     <gait_speed>1.1</gait_speed>               <!-- optional, m/s -->
//   </plugin>
// Relative paths are relative to the world file's folder, so a folder of
// generated worlds can be copied to another machine.
// paths.csv: header "name,t,x,y,z,roll,pitch,yaw", rows sorted by time per
// name. Before a path's first time the model holds its first pose, after the
// last its last pose.
// walkers.csv: header "body,leg_left,leg_right,hip_height,hip_half_width".
// pose_topic: gz.msgs.Pose messages (name = model) put that model at the
// pose from then on, over its path if it has one. build_map moves the rig
// this way while it explores a building.
//
// Poses are written straight into the models' Pose components, so the world
// needs no Physics system (nothing here collides; a world with one works
// too, through the world pose command). Give the models' links no gravity.

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace guide_dog_sim_eval
{

struct PathPoint
{
  double t;
  double x;
  double y;
  double z;
  double roll;
  double pitch;
  double yaw;
};

struct Path
{
  std::string name;
  std::vector<PathPoint> points;
  gz::sim::Entity entity = gz::sim::kNullEntity;
  bool actor = false;  // an actor: trajectory pose and animation time, not the Pose
  double anim_s = 0.0;  // its animation time
  bool anim_started = false;
  int lookups = 0;  // failed lookups (no model or actor of that name)
  std::size_t cursor = 0;  // segment of the last lookup
  gz::math::Pose3d pose;  // pose set this step
};

struct Walker
{
  std::string body;
  std::string legs[2];
  double hip_height;
  double hip_half_width;
  gz::sim::Entity leg_entities[2] = {gz::sim::kNullEntity, gz::sim::kNullEntity};
  int path = -1;  // index of the body's path
  bool started = false;
  double last_t = 0.0;
  double last_x = 0.0;
  double last_y = 0.0;
  double speed = 0.0;  // smoothed (m/s)
  double phase = 0.0;  // gait phase (rad), one cycle = two steps
};

namespace
{

// Splits one CSV line; false if it has fewer than n numbers after the name
bool parseRow(const std::string & line, std::string & name, std::vector<double> & v, std::size_t n)
{
  std::stringstream ss(line);
  std::string field;
  if (!std::getline(ss, name, ',')) {
    return false;
  }
  v.clear();
  while (std::getline(ss, field, ',')) {
    try {
      v.push_back(std::stod(field));
    } catch (const std::exception &) {
      return false;
    }
  }
  return v.size() >= n;
}

std::vector<std::string> splitNames(const std::string & line, std::size_t n)
{
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string field;
  while (out.size() < n && std::getline(ss, field, ',')) {
    out.push_back(field);
  }
  return out;
}

gz::sim::Entity findModel(gz::sim::EntityComponentManager & ecm, const std::string & name)
{
  return ecm.EntityByComponents(gz::sim::components::Model(), gz::sim::components::Name(name));
}

gz::sim::Entity findActor(const gz::sim::EntityComponentManager & ecm, const std::string & name)
{
  gz::sim::Entity found = gz::sim::kNullEntity;
  ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(
    [&](const gz::sim::Entity & e, const gz::sim::components::Actor *,
    const gz::sim::components::Name * n) -> bool
    {
      if (n->Data() == name) {
        found = e;
        return false;
      }
      return true;
    });
  return found;
}

// Top-level model: its Pose component is its world pose. Rendering and the
// sensors read it later in the same step.
void setPose(
  gz::sim::EntityComponentManager & ecm, gz::sim::Entity model, const gz::math::Pose3d & pose)
{
  if (ecm.Component<gz::sim::components::Pose>(model) == nullptr) {
    ecm.CreateComponent(model, gz::sim::components::Pose(pose));
  } else {
    ecm.SetComponentData<gz::sim::components::Pose>(model, pose);
  }
  ecm.SetChanged(
    model, gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
  gz::sim::Model(model).SetWorldPoseCmd(ecm, pose);
}

}  // namespace

class TrajectoryMover
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    if (!sdf->HasElement("paths")) {
      gzerr << "TrajectoryMover: missing <paths>" << std::endl;
      return;
    }
    loadPaths(resolve(sdf, sdf->Get<std::string>("paths")));
    if (sdf->HasElement("gait_speed")) {
      gait_speed_ = std::max(0.1, sdf->Get<double>("gait_speed"));
    }
    if (sdf->HasElement("walkers")) {
      loadWalkers(resolve(sdf, sdf->Get<std::string>("walkers")));
    }
    if (sdf->HasElement("pose_topic")) {
      const std::string topic = sdf->Get<std::string>("pose_topic");
      node_.Subscribe(topic, &TrajectoryMover::onPoseCmd, this);
      gzmsg << "TrajectoryMover: pose commands on " << topic << std::endl;
    }
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    const double t = std::chrono::duration<double>(info.simTime).count();
    for (Path & path : paths_) {
      if (path.points.empty()) {
        continue;
      }
      if (path.entity == gz::sim::kNullEntity) {
        if (path.lookups >= kMaxLookups) {
          continue;
        }
        path.entity = findModel(ecm, path.name);
        if (path.entity == gz::sim::kNullEntity) {
          path.entity = findActor(ecm, path.name);
          path.actor = path.entity != gz::sim::kNullEntity;
        }
        if (path.entity == gz::sim::kNullEntity) {
          ++path.lookups;
          continue;
        }
      }
      const gz::math::Pose3d previous = path.pose;
      path.pose = poseAt(path, t);
      if (path.actor) {
        moveActor(path, previous, ecm);
      } else {
        setPose(ecm, path.entity, path.pose);
      }
    }
    for (Walker & w : walkers_) {
      updateWalker(w, t, ecm);
    }
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    for (auto & [name, cmd] : pose_cmds_) {
      if (cmd.second == gz::sim::kNullEntity) {
        cmd.second = findModel(ecm, name);
      }
      if (cmd.second != gz::sim::kNullEntity) {
        setPose(ecm, cmd.second, cmd.first);
      }
    }
  }

private:
  void onPoseCmd(const gz::msgs::Pose & msg)
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    auto & cmd = pose_cmds_[msg.name()];
    cmd.first = gz::msgs::Convert(msg);
  }

  static std::string resolve(const std::shared_ptr<const sdf::Element> & sdf, const std::string & file)
  {
    const std::filesystem::path path(file);
    if (path.is_absolute() || sdf->FilePath().empty()) {
      return file;
    }
    return (std::filesystem::path(sdf->FilePath()).parent_path() / path).string();
  }

  void loadPaths(const std::string & file)
  {
    std::ifstream in(file);
    if (!in) {
      gzerr << "TrajectoryMover: cannot read " << file << std::endl;
      return;
    }
    std::map<std::string, Path> by_name;
    std::string line, name;
    std::vector<double> v;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
      if (!line.empty() && parseRow(line, name, v, 7)) {
        Path & path = by_name[name];
        path.name = name;
        path.points.push_back({v[0], v[1], v[2], v[3], v[4], v[5], v[6]});
      }
    }
    for (auto & [n, path] : by_name) {
      std::stable_sort(
        path.points.begin(), path.points.end(),
        [](const PathPoint & a, const PathPoint & b) {return a.t < b.t;});
      paths_.push_back(std::move(path));
    }
    gzmsg << "TrajectoryMover: " << paths_.size() << " paths from " << file << std::endl;
  }

  void loadWalkers(const std::string & file)
  {
    std::ifstream in(file);
    if (!in) {
      gzerr << "TrajectoryMover: cannot read " << file << std::endl;
      return;
    }
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
      const auto names = splitNames(line, 3);
      std::string rest_name;
      std::vector<double> v;
      // The three names, then hip height and half width
      const std::size_t skip = line.find(',', line.find(',') + 1);
      if (names.size() < 3 || skip == std::string::npos ||
        !parseRow(line.substr(skip + 1), rest_name, v, 2))
      {
        continue;
      }
      Walker w;
      w.body = names[0];
      w.legs[0] = names[1];
      w.legs[1] = names[2];
      w.hip_height = v[0];
      w.hip_half_width = v[1];
      for (std::size_t i = 0; i < paths_.size(); ++i) {
        if (paths_[i].name == w.body) {
          w.path = static_cast<int>(i);
        }
      }
      if (w.path < 0) {
        gzwarn << "TrajectoryMover: walker " << w.body << " has no path" << std::endl;
        continue;
      }
      walkers_.push_back(w);
    }
    gzmsg << "TrajectoryMover: " << walkers_.size() << " walkers from " << file << std::endl;
  }

  // An actor (a Fuel person): its trajectory pose is the path's pose (x, y,
  // yaw; its own <pose> holds the height offset), which overrides any SDF
  // script, so Gazebo never interpolates script waypoints (with hundreds of
  // them it stalled the render thread in ActorTrajectoryAt). The animation
  // advances with the distance walked, gait_speed metres per animation
  // second, so a person who stops stands still instead of walking in place.
  void moveActor(Path & path, const gz::math::Pose3d & previous, gz::sim::EntityComponentManager & ecm)
  {
    gz::sim::Actor a(path.entity);
    const gz::math::Pose3d & p = path.pose;
    a.SetTrajectoryPose(ecm, gz::math::Pose3d(p.Pos().X(), p.Pos().Y(), 0.0, 0.0, 0.0, p.Rot().Yaw()));
    if (path.anim_started) {
      const double d = std::hypot(p.Pos().X() - previous.Pos().X(), p.Pos().Y() - previous.Pos().Y());
      if (d < 1.0) {  // not a jump (a reset, or the first step)
        path.anim_s += d / gait_speed_;
      }
    }
    path.anim_started = true;
    a.SetAnimationTime(
      ecm, std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(path.anim_s)));
  }

  void updateWalker(Walker & w, double t, gz::sim::EntityComponentManager & ecm)
  {
    const Path & body = paths_[w.path];
    if (body.entity == gz::sim::kNullEntity) {
      return;
    }
    for (int i = 0; i < 2; ++i) {
      if (w.leg_entities[i] == gz::sim::kNullEntity) {
        w.leg_entities[i] = findModel(ecm, w.legs[i]);
      }
    }
    const double x = body.pose.Pos().X();
    const double y = body.pose.Pos().Y();
    const double yaw = body.pose.Rot().Yaw();
    const double dt = t - w.last_t;
    if (!w.started || dt < 0.0 || dt > 1.0) {
      // First step, or the world was reset: legs straight
      w.started = true;
      w.speed = 0.0;
      w.phase = 0.0;
    } else if (dt > 0.0) {
      const double dist = std::hypot(x - w.last_x, y - w.last_y);
      const double a = std::min(1.0, dt / kSpeedTimeConstant);
      w.speed += a * (dist / dt - w.speed);
      // One gait cycle (two steps) is ~1.0 m at 0.6 m/s and ~1.4 m at 1.3 m/s
      const double cycle = 0.7 + 0.55 * w.speed;
      w.phase = std::fmod(w.phase + 2.0 * M_PI * dist / cycle, 2.0 * M_PI);
    }
    w.last_t = t;
    w.last_x = x;
    w.last_y = y;

    // Feet one step apart at the widest: 2 * hip * sin(A) = cycle / 2. The
    // swing fades out below 0.3 m/s, so a standing person's legs are straight.
    const double cycle = 0.7 + 0.55 * w.speed;
    const double amplitude =
      std::asin(std::min(0.5, cycle / (4.0 * w.hip_height))) * std::min(1.0, w.speed / 0.3);
    const double swing = amplitude * std::sin(w.phase);
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (int i = 0; i < 2; ++i) {
      if (w.leg_entities[i] == gz::sim::kNullEntity) {
        continue;
      }
      const double side = i == 0 ? 1.0 : -1.0;  // left is +y in the body frame
      const gz::math::Pose3d leg(
        x - s * side * w.hip_half_width, y + c * side * w.hip_half_width,
        body.pose.Pos().Z() + w.hip_height, 0.0, side * swing, yaw);
      setPose(ecm, w.leg_entities[i], leg);
    }
  }

  static gz::math::Pose3d toPose(const PathPoint & p)
  {
    return gz::math::Pose3d(p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
  }

  // Linear interpolation; the cursor makes forward time O(1), and a jump
  // back (world reset) searches from the start
  static gz::math::Pose3d poseAt(Path & path, double t)
  {
    const auto & pts = path.points;
    if (t <= pts.front().t || pts.size() == 1) {
      path.cursor = 0;
      return toPose(pts.front());
    }
    if (t >= pts.back().t) {
      return toPose(pts.back());
    }
    if (path.cursor >= pts.size() - 1 || pts[path.cursor].t > t) {
      path.cursor = 0;
    }
    while (path.cursor + 1 < pts.size() - 1 && pts[path.cursor + 1].t <= t) {
      ++path.cursor;
    }
    const PathPoint & a = pts[path.cursor];
    const PathPoint & b = pts[path.cursor + 1];
    const double s = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
    auto angle = [s](double from, double to) {
        return from + s * std::remainder(to - from, 2.0 * M_PI);
      };
    return gz::math::Pose3d(
      a.x + s * (b.x - a.x), a.y + s * (b.y - a.y), a.z + s * (b.z - a.z),
      angle(a.roll, b.roll), angle(a.pitch, b.pitch), angle(a.yaw, b.yaw));
  }

  static constexpr double kSpeedTimeConstant = 0.3;  // s
  static constexpr int kMaxLookups = 20;  // steps
  double gait_speed_ = 1.1;  // m walked per second of walk animation

  std::vector<Path> paths_;
  std::vector<Walker> walkers_;
  gz::transport::Node node_;
  std::mutex cmd_mutex_;
  std::map<std::string, std::pair<gz::math::Pose3d, gz::sim::Entity>> pose_cmds_;
};

}  // namespace guide_dog_sim_eval

GZ_ADD_PLUGIN(
  guide_dog_sim_eval::TrajectoryMover,
  gz::sim::System,
  guide_dog_sim_eval::TrajectoryMover::ISystemConfigure,
  guide_dog_sim_eval::TrajectoryMover::ISystemPreUpdate)
