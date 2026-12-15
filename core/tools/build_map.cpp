// Occupancy grid from saved scans and any system's trajectory, so every
// system's map is drawn the same way (same grid, same keyframe spacing as
// mfslam) and the map score compares trajectories, not map builders.
//
//   mfslam_build_map SCANS.txt TRAJECTORY.tum OUT.yaml
//
// SCANS.txt: "t angle_min angle_increment ranges..." per line (0 = no return),
// as written by mfslam_run_sim --save-scans. TRAJECTORY.tum: robot poses; a
// scan is used if a pose has the same time (within 5 ms). A scan becomes a
// keyframe after 0.3 m or 0.2 rad of motion, as in Slam2DParams.

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>

#include "mfslam/occupancy_grid.hpp"
#include "mfslam/slam2d.hpp"

using namespace mfslam;

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "usage: mfslam_build_map SCANS.txt TRAJECTORY.tum OUT.yaml\n";
    return 2;
  }
  std::map<long, SE2> poses;  // key: time in ms
  {
    std::ifstream f(argv[2]);
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::istringstream ss(line);
      double t, x, y, z, qx, qy, qz, qw;
      if (!(ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) continue;
      poses[std::lround(t * 1000.0)] = SE2(x, y, 2.0 * std::atan2(qz, qw));
    }
  }
  const Slam2DParams kf;
  OccupancyGrid grid;
  std::ifstream f(argv[1]);
  std::string line;
  std::optional<SE2> last;
  int used = 0;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    double t;
    LaserScan s;
    if (!(ss >> t >> s.angle_min >> s.angle_increment)) continue;
    for (double r; ss >> r;) s.ranges.push_back(r > 0.0 ? r : std::numeric_limits<double>::infinity());
    s.range_min = kf.min_range;
    s.range_max = 100.0;
    const long key = std::lround(t * 1000.0);
    auto it = poses.lower_bound(key - 5);
    if (it == poses.end() || it->first > key + 5) continue;
    const SE2& p = it->second;
    if (last) {
      const SE2 d = last->between(p);
      if (d.translation().norm() < kf.keyframe_distance && std::abs(d.theta()) < kf.keyframe_angle) continue;
    }
    grid.insertScan(s, p);
    last = p;
    ++used;
  }
  const std::filesystem::path out = argv[3];
  const std::string pgm = out.stem().string() + ".pgm";
  if (!grid.savePgm((out.parent_path() / pgm).string()) || !grid.saveYaml(out.string(), pgm)) {
    std::cerr << "could not write " << out << "\n";
    return 1;
  }
  std::cout << used << " scans in the map, written to " << out.string() << "\n";
  return 0;
}
