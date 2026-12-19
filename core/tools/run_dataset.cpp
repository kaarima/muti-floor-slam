// Runs mfslam (or the floor-unaware 2D SLAM) on a recorded sequence in the
// open benchmark format, e.g. a real robot log exported by
// eval/real/stata_export.py:
//
//   mfslam_run_dataset DATASET_DIR OUTPUT_DIR [--slam2d] [--no-grid] [--no-cross-floor] [--no-loops]
//                      [--max-range M] [--altitude FILE]
//
//   DATASET_DIR/scans.txt      "t angle_min angle_increment ranges..." (0 = no return)
//   DATASET_DIR/odometry.tum   wheel odometry at the scan times, in the scan frame
//   DATASET_DIR/barometer.txt  "t altitude" (any height signal; --altitude picks
//                              another file, e.g. an inertial height estimate)
//
//   OUTPUT_DIR/estimate.tum, keyframes.tum, floors.csv, maps/floor_<id>.{pgm,yaml}
//   (--slam2d: maps/map.{pgm,yaml}). Same files as mfslam_run_sim.

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "mfslam/multi_floor_slam.hpp"
#include "mfslam/slam2d.hpp"

using namespace mfslam;
namespace fs = std::filesystem;

namespace {

void writeTum(std::ostream& out, double t, double x, double y, double z, double yaw) {
  out << std::fixed << std::setprecision(4) << t << ' ' << std::setprecision(5) << x << ' ' << y << ' ' << z
      << " 0 0 " << std::sin(yaw / 2.0) << ' ' << std::cos(yaw / 2.0) << '\n';
}

std::map<long, SE2> readTum(const fs::path& path) {
  std::map<long, SE2> poses;  // key: time in ms
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (!(ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) continue;
    poses[std::lround(t * 1000.0)] = SE2(x, y, 2.0 * std::atan2(qz, qw));
  }
  return poses;
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> args;
  bool grid_prior = true, cross_floor = true, loops = true, slam2d = false;
  double max_range = 30.0;
  std::string altitude_file = "barometer.txt";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--no-cross-floor")
      cross_floor = false;
    else if (a == "--no-grid")
      grid_prior = false;
    else if (a == "--no-loops")
      loops = false;
    else if (a == "--slam2d")
      slam2d = true;
    else if (a == "--max-range" && i + 1 < argc)
      max_range = std::stod(argv[++i]);
    else if (a == "--altitude" && i + 1 < argc)
      altitude_file = argv[++i];
    else
      args.push_back(a);
  }
  if (args.size() != 2) {
    std::cerr << "usage: mfslam_run_dataset DATASET_DIR OUTPUT_DIR [--slam2d] [--no-grid] [--no-cross-floor] [--no-loops] "
                 "[--max-range M] [--altitude FILE]\n";
    return 2;
  }
  const fs::path in = args[0], out = args[1];
  fs::create_directories(out / "maps");

  const std::map<long, SE2> odom = readTum(in / "odometry.tum");
  std::vector<std::pair<double, double>> altitude;
  {
    const fs::path p = fs::path(altitude_file).is_absolute() ? fs::path(altitude_file) : in / altitude_file;
    std::ifstream f(p);
    double t, h;
    std::string line;
    while (std::getline(f, line)) {
      std::istringstream ss(line);
      if (line.empty() || line[0] == '#' || !(ss >> t >> h)) continue;
      altitude.emplace_back(t, h);
    }
    if (!slam2d && altitude.empty()) std::cerr << "warning: no height signal in " << p << ", one floor only\n";
  }

  MultiFloorSlamParams params;
  params.grid_prior = grid_prior;
  params.cross_floor_alignment = cross_floor;
  params.slam.enable_loop_closure = loops;
  MultiFloorSlam slam(params);
  Slam2DParams p2d;
  p2d.enable_loop_closure = loops;
  Slam2D flat(p2d);

  std::ofstream est(out / "estimate.tum"), floors(out / "floors.csv");
  std::ifstream scans(in / "scans.txt");
  std::string line;
  std::size_t next_alt = 0, used = 0;
  int floor = slam.currentFloor();
  double t_first = -1.0, t_last = 0.0;
  while (std::getline(scans, line)) {
    std::istringstream ss(line);
    double t;
    LaserScan s;
    if (!(ss >> t >> s.angle_min >> s.angle_increment)) continue;
    for (double r; ss >> r;) s.ranges.push_back(r > 0.0 ? r : std::numeric_limits<double>::infinity());
    s.range_min = p2d.min_range;
    s.range_max = max_range;
    const auto it = odom.find(std::lround(t * 1000.0));
    if (it == odom.end()) continue;
    if (t_first < 0.0) {
      t_first = t;
      floors << std::fixed << std::setprecision(3) << t << ' ' << floor << '\n';
    }
    t_last = t;
    for (; next_alt < altitude.size() && altitude[next_alt].first <= t; ++next_alt)
      slam.processAltitude(altitude[next_alt].first, altitude[next_alt].second);
    Pose4D p;
    if (slam2d) {
      p = Pose4D(flat.processScan(s, it->second), 0.0);
    } else {
      p = slam.processScan(t, s, it->second);
      if (slam.currentFloor() != floor) {
        floor = slam.currentFloor();
        floors << std::fixed << std::setprecision(3) << t << ' ' << floor << '\n';
      }
    }
    writeTum(est, t, p.x(), p.y(), p.z(), p.yaw());
    ++used;
  }
  if (used == 0) {
    std::cerr << "no scan with odometry at its time in " << in << "\n";
    return 1;
  }

  if (slam2d) {
    const OccupancyGrid grid = flat.buildMap();
    if (!grid.savePgm((out / "maps" / "map.pgm").string()) || !grid.saveYaml((out / "maps" / "map.yaml").string(), "map.pgm"))
      return 1;
    std::cout << used << " scans (" << t_last - t_first << " s), Slam2D, " << flat.keyframes().size()
              << " keyframes, " << flat.numLoopClosures() << " loop closures; written to " << out.string() << "\n";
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
        !grid.saveYaml((out / "maps" / (base + ".yaml")).string(), base + ".pgm"))
      return 1;
  }
  std::cout << used << " scans (" << t_last - t_first << " s), " << slam.keyframes().size() << " keyframes, "
            << slam.floors().size() << " floors, " << slam.numLoopClosures() << " loop closures ("
            << slam.numRelocalizations() << " rejoining a floor map), "
            << slam.numGridEdges() << " grid edges, " << slam.numCrossFloorEdges() << " cross-floor edges; written to " << out.string() << "\n";
  for (const auto& e : slam.floorEvents())
    std::cout << "  floor change " << e.from_floor << " -> " << e.to_floor << " at " << std::fixed
              << std::setprecision(1) << e.t_start - t_first << ".." << e.t_end - t_first << " s, dz "
              << std::setprecision(2) << e.dz << " m\n";
  return 0;
}
