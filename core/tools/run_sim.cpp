// Runs MultiFloorSlam on a simulated tour of the 3-floor office building and
// writes everything the evaluation scripts need, so the whole pipeline
// (SLAM -> eval/evaluate.py -> eval/map_quality.py) runs without ROS:
//
//   mfslam_run_sim OUTPUT_DIR [SEED] [--no-grid] [--no-loops] [--slam2d] [--save-scans]
//
// Variants for comparison:
//   --no-grid     mfslam without the building grid heading prior
//   --no-loops    mfslam without loop closure
//   --slam2d      the single-floor Slam2D pipeline on the whole tour: a 2D
//                 SLAM that does not know about floors (one map, maps/map.yaml)
//   --save-scans  also writes OUTPUT_DIR/scans.txt ("t angle_min angle_increment
//                 ranges...", one scan per line) for external systems
//
//   OUTPUT_DIR/estimate.tum      online estimate after every scan (map frame)
//   OUTPUT_DIR/ground_truth.tum  true pose at the same times (world frame)
//   OUTPUT_DIR/odometry.tum      simulated wheel odometry
//   OUTPUT_DIR/keyframes.tum     keyframe poses in the final optimised graph
//   OUTPUT_DIR/floors.csv        "t floor" at the start and at every floor change
//   OUTPUT_DIR/maps/floor_<id>.{pgm,yaml}  final map of every floor (map frame)
//   OUTPUT_DIR/walls/floor_<k>.txt         true walls of world floor k
//
// The building is the one of the Gazebo world: sim/layouts/office_floor.txt
// plus furniture per floor (FLOOR_EXTRAS in sim/generate_world.py). As in
// Gazebo, the map frame is the robot's first pose, not the world frame.

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "mfslam/multi_floor_slam.hpp"
#include "mfslam/synthetic.hpp"

using namespace mfslam;

namespace {

constexpr double kFloorHeight = 3.0;

// Same as FLOOR_EXTRAS in sim/generate_world.py (x0, y0, x1, y1).
const std::vector<std::vector<std::array<double, 4>>> kFloorExtras = {
    {{5.0, 6.0, 5.6, 6.3}, {14.0, 10.0, 15.0, 11.0}},
    {{17.0, 7.7, 17.8, 8.0}, {26.0, 6.0, 26.5, 6.4}},
    {{9.0, 7.7, 9.4, 8.0}, {20.0, 2.0, 21.0, 3.0}},
};

MultiFloorWorld building() {
  MultiFloorWorld w;
  for (std::size_t k = 0; k < kFloorExtras.size(); ++k) {
    SegmentMap m = SegmentMap::officeFloor();
    for (const auto& r : kFloorExtras[k]) m.addRectangle(r[0], r[1], r[2], r[3]);
    w.floors.push_back(m);
    w.floor_heights.push_back(kFloorHeight * static_cast<double>(k));
  }
  return w;
}

/// Wheel odometry with scale errors, drift and noise (as in the core tests).
std::vector<SE2> wheelOdometry(const std::vector<TimedPose>& truth, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<SE2> odom = {truth.front().pose.planar()};
  for (std::size_t i = 1; i < truth.size(); ++i) {
    const SE2 d = truth[i - 1].pose.planar().between(truth[i].pose.planar());
    const double dist = d.translation().norm();
    odom.push_back(odom.back() * SE2(d.x() * 1.02 + 0.01 * dist * n(rng), d.y() + 0.01 * dist * n(rng),
                                     d.theta() * 1.01 + 0.01 * dist + 0.005 * std::abs(d.theta()) * n(rng)));
  }
  return odom;
}

void writeTum(std::ostream& out, double t, double x, double y, double z, double yaw) {
  out << std::fixed << std::setprecision(6) << t << ' ' << x << ' ' << y << ' ' << z << " 0 0 "
      << std::setprecision(9) << std::sin(yaw / 2) << ' ' << std::cos(yaw / 2) << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> args;
  bool grid_prior = true, loops = true, slam2d = false, save_scans = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--no-grid")
      grid_prior = false;
    else if (a == "--no-loops")
      loops = false;
    else if (a == "--slam2d")
      slam2d = true;
    else if (a == "--save-scans")
      save_scans = true;
    else
      args.push_back(a);
  }
  if (args.empty()) {
    std::cerr << "usage: mfslam_run_sim OUTPUT_DIR [SEED] [--no-grid] [--no-loops] [--slam2d] [--save-scans]\n";
    return 2;
  }
  namespace fs = std::filesystem;
  const fs::path out = args[0];
  const auto seed = static_cast<std::uint32_t>(args.size() > 1 ? std::stoul(args[1]) : 1);
  fs::create_directories(out / "maps");
  fs::create_directories(out / "walls");

  const MultiFloorWorld world = building();
  for (std::size_t k = 0; k < world.floors.size(); ++k) {
    std::ofstream f(out / "walls" / ("floor_" + std::to_string(k) + ".txt"));
    f << "# true walls of floor " << k << ": x0 y0 x1 y1 (m), world frame\n" << std::setprecision(10);
    for (const auto& s : world.floors[k].segments())
      f << s.a.x() << ' ' << s.a.y() << ' ' << s.b.x() << ' ' << s.b.y() << '\n';
  }

  // The route: a room and the corridor on floor 0, up to floor 1, up to
  // floor 2, back down to floor 0 (lift at the west end of the corridor).
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({1, 7}).wait(3).elevator(kFloorHeight).wait(4);
  b.drive({25, 7}).drive({1, 7}).wait(3).elevator(kFloorHeight).wait(4);
  b.drive({28, 7}).drive({1, 7}).wait(3).elevator(-2 * kFloorHeight).wait(4);
  b.drive({15, 7}).drive({1, 7.2}).wait(2);
  const auto& truth = b.samples();
  const auto odom = wheelOdometry(truth, seed);
  BarometerConfig baro;
  baro.seed = seed;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams params;
  params.grid_prior = grid_prior;
  params.slam.enable_loop_closure = loops;
  MultiFloorSlam slam(params);  // map frame = first pose
  Slam2DParams p2d;
  p2d.enable_loop_closure = loops;
  Slam2D flat(p2d);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  std::ofstream est(out / "estimate.tum"), gt(out / "ground_truth.tum"), od(out / "odometry.tum"),
      floors(out / "floors.csv");
  std::ofstream scans;
  if (save_scans) scans.open(out / "scans.txt");
  int floor = slam.currentFloor();
  floors << std::fixed << std::setprecision(3) << truth.front().t << ' ' << floor << '\n';
  for (std::size_t i = 0; i < truth.size(); ++i) {
    const double t = truth[i].t;
    slam.processAltitude(t, alt[i]);
    if (i % 2 != 0) continue;  // LiDAR at 10 Hz
    lidar.seed = seed * 100000 + static_cast<std::uint32_t>(i);
    const LaserScan scan = simulateScan(world, truth[i].pose, lidar);
    if (save_scans) {
      scans << std::fixed << std::setprecision(3) << t << ' ' << std::setprecision(9) << scan.angle_min << ' '
            << scan.angle_increment << std::setprecision(4);
      for (double r : scan.ranges) scans << ' ' << (std::isfinite(r) ? r : 0.0);
      scans << '\n';
    }
    Pose4D p;
    if (slam2d) {
      const SE2 q = flat.processScan(scan, odom[i]);
      p = Pose4D(q, 0.0);
    } else {
      p = slam.processScan(t, scan, odom[i]);
    }
    const Pose4D& g = truth[i].pose;
    writeTum(est, t, p.x(), p.y(), p.z(), p.yaw());
    writeTum(gt, t, g.x(), g.y(), g.z(), g.yaw());
    writeTum(od, t, odom[i].x(), odom[i].y(), 0.0, odom[i].theta());
    if (!slam2d && slam.currentFloor() != floor) {
      floor = slam.currentFloor();
      floors << t << ' ' << floor << '\n';
    }
  }

  if (slam2d) {
    const OccupancyGrid grid = flat.buildMap();
    if (!grid.savePgm((out / "maps" / "map.pgm").string()) || !grid.saveYaml((out / "maps" / "map.yaml").string(), "map.pgm")) {
      std::cerr << "could not save the map\n";
      return 1;
    }
    std::cout << truth.back().t << " s simulated, Slam2D, " << flat.keyframes().size() << " keyframes, "
              << flat.numLoopClosures() << " loop closures; written to " << out.string() << "\n";
    return 0;
  }
  {
    std::ofstream kf(out / "keyframes.tum");
    for (const auto& k : slam.keyframes()) {
      const Pose4D& p = slam.graph().node(k.id).pose;
      writeTum(kf, k.t, p.x(), p.y(), p.z(), p.yaw());
    }
  }
  for (const auto& f : slam.floors()) {
    const std::string base = "floor_" + (f.floor < 0 ? "m" + std::to_string(-f.floor) : std::to_string(f.floor));
    const OccupancyGrid grid = slam.floorMap(f.floor);
    if (!grid.savePgm((out / "maps" / (base + ".pgm")).string()) ||
        !grid.saveYaml((out / "maps" / (base + ".yaml")).string(), base + ".pgm")) {
      std::cerr << "could not save " << base << "\n";
      return 1;
    }
  }
  std::cout << truth.back().t << " s simulated, " << slam.keyframes().size() << " keyframes, "
            << slam.floors().size() << " floors, " << slam.numLoopClosures() << " loop closures, "
            << slam.numGridEdges() << " grid edges; written to "
            << out.string() << "\n";
  return 0;
}
