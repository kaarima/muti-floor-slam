// Runs MultiFloorSlam on a simulated tour of the 3-floor office building and
// writes everything the evaluation scripts need, so the whole pipeline
// (SLAM -> eval/evaluate.py -> eval/map_quality.py) runs without ROS:
//
//   mfslam_run_sim OUTPUT_DIR [SEED] [--no-grid] [--no-cross-floor] [--no-loops] [--slam2d] [--save-scans] [--identical] [--stairs]
//                  [--baro-noise SIGMA_M] [--baro-drift M_PER_HOUR] [--fixed-windows]
//
// Variants for comparison:
//   --no-grid     mfslam without the building grid heading prior
//   --no-cross-floor  mfslam without floor-to-floor alignment through shared walls
//   --no-loops    mfslam without loop closure
//   --slam2d      the single-floor Slam2D pipeline on the whole tour: a 2D
//                 SLAM that does not know about floors (one map, maps/map.yaml)
//   --save-scans  also writes OUTPUT_DIR/scans.txt ("t angle_min angle_increment
//                 ranges...", one scan per line) and barometer.txt ("t altitude",
//                 20 Hz) for external systems
//   --identical   no per-floor furniture: three floors that look the same
//   --stairs      the second building: 4 floors (4.2 m lobby, then 3.2 m)
//                 joined by a switchback stairwell, no lift (sim_building.hpp)
//   --baro-noise  white noise of the barometer in m (default 0.15)
//   --baro-drift  weather-like drift of the barometer in m/h (default 2;
//                 1 hPa is about 8 m, a fast weather change 1-2 hPa/h)
//   --fixed-windows  floor tracker without its noise-adaptive slope windows
//
//   OUTPUT_DIR/timing.txt        processing time per scan: mean, median, 95th
//                                percentile and max in ms (the whole step,
//                                barometer samples included)
//
//   OUTPUT_DIR/estimate.tum      online estimate after every scan (map frame)
//   OUTPUT_DIR/ground_truth.tum  true pose at the same times (world frame)
//   OUTPUT_DIR/odometry.tum      simulated wheel odometry
//   OUTPUT_DIR/keyframes.tum     keyframe poses in the final optimised graph
//   OUTPUT_DIR/floors.csv        "t floor" at the start and at every floor change
//   OUTPUT_DIR/floors_refined.csv  the same at the refined arrival times
//   OUTPUT_DIR/maps/floor_<id>.{pgm,yaml}  final map of every floor (map frame)
//   OUTPUT_DIR/walls/floor_<k>.txt         true walls of world floor k
//
// The building is the one of the Gazebo world: sim/layouts/office_floor.txt
// plus furniture per floor (FLOOR_EXTRAS in sim/generate_world.py). As in
// Gazebo, the map frame is the robot's first pose, not the world frame.

#include <algorithm>
#include <array>
#include <chrono>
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
#include "sim_building.hpp"

using namespace mfslam;

using namespace mfslam::sim;

int main(int argc, char** argv) {
  std::vector<std::string> args;
  bool grid_prior = true, cross_floor = true, loops = true, slam2d = false, save_scans = false, identical = false, stairs = false,
       fixed_windows = false;
  BarometerConfig baro;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if ((a == "--baro-noise" || a == "--baro-drift") && i + 1 < argc) {
      const double v = std::stod(argv[++i]);
      if (a == "--baro-noise")
        baro.noise_std = v;
      else
        baro.drift_rate = v / 3600.0;
    } else if (a == "--fixed-windows") {
      fixed_windows = true;
    } else if (a == "--no-cross-floor")
      cross_floor = false;
    else if (a == "--no-grid")
      grid_prior = false;
    else if (a == "--no-loops")
      loops = false;
    else if (a == "--slam2d")
      slam2d = true;
    else if (a == "--save-scans")
      save_scans = true;
    else if (a == "--stairs")
      stairs = true;
    else if (a == "--identical")
      identical = true;
    else
      args.push_back(a);
  }
  if (args.empty()) {
    std::cerr << "usage: mfslam_run_sim OUTPUT_DIR [SEED] [--no-grid] [--no-cross-floor] [--no-loops] [--slam2d] [--save-scans] [--identical] [--stairs] "
                 "[--baro-noise SIGMA_M] [--baro-drift M_PER_HOUR] [--fixed-windows]\n";
    return 2;
  }
  namespace fs = std::filesystem;
  const fs::path out = args[0];
  const auto seed = static_cast<std::uint32_t>(args.size() > 1 ? std::stoul(args[1]) : 1);
  fs::create_directories(out / "maps");
  fs::create_directories(out / "walls");

  const MultiFloorWorld world = stairs ? stairsBuilding() : building(identical);
  {
    std::ofstream fh(out / "floor_heights.txt");
    for (double h : world.floor_heights) fh << h << '\n';
  }
  for (std::size_t k = 0; k < world.floors.size(); ++k) {
    std::ofstream f(out / "walls" / ("floor_" + std::to_string(k) + ".txt"));
    f << "# true walls of floor " << k << ": x0 y0 x1 y1 (m), world frame\n" << std::setprecision(10);
    for (const auto& s : world.floors[k].segments())
      f << s.a.x() << ' ' << s.a.y() << ' ' << s.b.x() << ' ' << s.b.y() << '\n';
  }

  // The route: a room and the corridor on floor 0, up to floor 1, up to
  // floor 2, back down to floor 0 (lift at the west end of the corridor).
  const std::vector<TimedPose> truth = stairs ? stairsTour() : buildingTour();
  const auto odom = wheelOdometry(truth, seed);
  baro.seed = seed;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams params;
  params.grid_prior = grid_prior;
  params.cross_floor_alignment = cross_floor;
  params.floor.adaptive_windows = !fixed_windows;
  params.slam.enable_loop_closure = loops;
  MultiFloorSlam slam(params);  // map frame = first pose
  Slam2DParams p2d;
  p2d.enable_loop_closure = loops;
  Slam2D flat(p2d);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  std::ofstream est(out / "estimate.tum"), gt(out / "ground_truth.tum"), od(out / "odometry.tum"),
      floors(out / "floors.csv");
  std::ofstream scans, baro_out;
  if (save_scans) {
    scans.open(out / "scans.txt");
    baro_out.open(out / "barometer.txt");
  }
  int floor = slam.currentFloor();
  const int first_floor = floor;
  floors << std::fixed << std::setprecision(3) << truth.front().t << ' ' << floor << '\n';
  using Clock = std::chrono::steady_clock;
  std::vector<double> step_ms;  // per LiDAR scan, with the barometer samples since the last one
  double pending_ms = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    const double t = truth[i].t;
    const auto t0 = Clock::now();
    slam.processAltitude(t, alt[i]);
    pending_ms += std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    if (save_scans) baro_out << std::fixed << std::setprecision(3) << t << ' ' << std::setprecision(4) << alt[i] << '\n';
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
    const auto t1 = Clock::now();
    if (slam2d) {
      const SE2 q = flat.processScan(scan, odom[i]);
      p = Pose4D(q, 0.0);
    } else {
      p = slam.processScan(t, scan, odom[i]);
    }
    step_ms.push_back(pending_ms + std::chrono::duration<double, std::milli>(Clock::now() - t1).count());
    pending_ms = 0.0;
    const Pose4D& g = truth[i].pose;
    writeTum(est, t, p.x(), p.y(), p.z(), p.yaw());
    writeTum(gt, t, g.x(), g.y(), g.z(), g.yaw());
    writeTum(od, t, odom[i].x(), odom[i].y(), 0.0, odom[i].theta());
    if (!slam2d && slam.currentFloor() != floor) {
      floor = slam.currentFloor();
      floors << t << ' ' << floor << '\n';
    }
  }

  if (!step_ms.empty()) {
    std::vector<double> v = step_ms;
    std::sort(v.begin(), v.end());
    double sum = 0.0;
    for (double x : v) sum += x;
    std::ofstream tf(out / "timing.txt");
    tf << std::fixed << std::setprecision(3) << "scans " << v.size() << "\nmean_ms " << sum / v.size()
       << "\nmedian_ms " << v[v.size() / 2] << "\np95_ms " << v[std::min(v.size() - 1, v.size() * 95 / 100)]
       << "\nmax_ms " << v.back() << '\n';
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
    // The same changes at the arrival times the tracker refines afterwards
    // (floors.csv has the online decisions, which come later on stairs).
    std::ofstream fr(out / "floors_refined.csv");
    fr << std::fixed << std::setprecision(3) << truth.front().t << ' ' << first_floor << '\n';
    for (const auto& ev : slam.floorEvents()) fr << ev.t_end << ' ' << ev.to_floor << '\n';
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
            << slam.numGridEdges() << " grid edges, " << slam.numCrossFloorEdges() << " cross-floor edges; written to "
            << out.string() << "\n";
  return 0;
}
