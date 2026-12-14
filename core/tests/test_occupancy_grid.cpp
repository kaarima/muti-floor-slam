#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>

#include "mfslam/occupancy_grid.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

double distToMap(const SegmentMap& m, const Eigen::Vector2d& p) {
  double best = 1e9;
  for (const auto& s : m.segments()) {
    const Eigen::Vector2d e = s.b - s.a;
    const double u = std::clamp((p - s.a).dot(e) / e.squaredNorm(), 0.0, 1.0);
    best = std::min(best, (s.a + u * e - p).norm());
  }
  return best;
}

/// Fraction of occupied cells within tol of a true wall.
double mapPrecision(const OccupancyGrid& g, const SegmentMap& m, double tol) {
  const auto occ = g.occupiedCells();
  if (occ.empty()) return 0.0;
  int good = 0;
  for (const auto& c : occ) good += distToMap(m, c) <= tol ? 1 : 0;
  return static_cast<double>(good) / occ.size();
}

void testBresenham() {
  auto l = bresenhamLine({0, 0}, {5, 2});
  CHECK(l.size() == 6);
  CHECK(l.front() == Eigen::Vector2i(0, 0) && l.back() == Eigen::Vector2i(5, 2));
  for (std::size_t i = 1; i < l.size(); ++i) CHECK((l[i] - l[i - 1]).cwiseAbs().maxCoeff() == 1);
  l = bresenhamLine({3, 3}, {3, 3});
  CHECK(l.size() == 1);
  l = bresenhamLine({2, 5}, {-3, -4});  // steep, negative direction
  CHECK(l.size() == 10);
  CHECK(l.back() == Eigen::Vector2i(-3, -4));
}

void testSingleBeam() {
  OccupancyGridParams p;
  p.resolution = 0.1;
  OccupancyGrid g(p);
  LaserScan s;
  s.angle_min = 0.0;
  s.angle_increment = 0.0;
  s.range_min = 0.0;
  s.range_max = 10.0;
  s.ranges = {2.05};
  g.insertScan(s, SE2(0.0, 0.0, 0.0));
  for (int k = 0; k < 3; ++k) g.insertScan(s, SE2(0.0, 0.0, 0.0));
  const Eigen::Vector2i hit = g.worldToCell({2.05, 0.0});
  CHECK(g.state(hit) == CellState::Occupied);
  CHECK(g.state(g.worldToCell({1.0, 0.0})) == CellState::Free);
  CHECK(g.state(g.worldToCell({0.05, 0.0})) == CellState::Free);
  CHECK(g.state(g.worldToCell({3.0, 0.0})) == CellState::Unknown);
  CHECK(g.state(g.worldToCell({1.0, 1.0})) == CellState::Unknown);
  CHECK(g.logOdds(hit) <= p.log_odds_max);
  // Clamping.
  for (int k = 0; k < 20; ++k) g.insertScan(s, SE2());
  CHECK(g.logOdds(hit) == p.log_odds_max);
  // World <-> cell round trip.
  CHECK(g.worldToCell(g.cellToWorld(hit)) == hit);
}

void testGrowthKeepsContent() {
  OccupancyGrid g;
  const SegmentMap room = SegmentMap::officeRoom();
  LidarConfig cfg;
  g.insertScan(simulateScan(room, SE2(2.0, 4.0, 0.0), cfg), SE2(2.0, 4.0, 0.0));
  const Eigen::Vector2d wall(0.0 + 0.01, 4.0);  // left wall, seen from (2, 4)
  CHECK(g.state(g.worldToCell(wall)) == CellState::Occupied);
  const int w0 = g.width();
  // A scan far away forces the grid to grow towards negative coordinates.
  SegmentMap far;
  far.addRectangle(-30.0, -30.0, -25.0, -25.0);
  g.insertScan(simulateScan(far, SE2(-27.0, -27.0, 0.0), cfg), SE2(-27.0, -27.0, 0.0));
  CHECK(g.width() > w0);
  CHECK(g.state(g.worldToCell(wall)) == CellState::Occupied);
  CHECK(g.state(g.worldToCell({-30.0 + 0.01, -27.0})) == CellState::Occupied);
}

void testRoomMapFromTruePoses() {
  const SegmentMap room = SegmentMap::officeRoom();
  LidarConfig cfg;
  cfg.range_noise_std = 0.01;
  OccupancyGrid g;
  const std::vector<SE2> poses = {{4, 3, 0}, {7.5, 2, 1}, {8, 7, -2}, {1.5, 6.5, 0.5}, {4.5, 7, 3}};
  for (std::size_t i = 0; i < poses.size(); ++i) {
    cfg.seed = 1 + i;
    g.insertScan(simulateScan(room, poses[i], cfg), poses[i]);
  }
  const double prec = mapPrecision(g, room, 0.075);
  std::cout << "room map: " << g.occupiedCells().size() << " occupied cells, precision " << prec << "\n";
  CHECK(prec > 0.97);
  // Open floor is free, inside of the cupboard box is never observed.
  CHECK(g.state(g.worldToCell({5.0, 5.0})) == CellState::Free);
  CHECK(g.state(g.worldToCell({2.5, 5.75})) == CellState::Unknown);

  // PGM / YAML output.
  const std::string pgm = "test_occupancy_grid_room.pgm", yaml = "test_occupancy_grid_room.yaml";
  CHECK(g.savePgm(pgm));
  CHECK(g.saveYaml(yaml, pgm));
  std::ifstream f(pgm, std::ios::binary);
  std::string magic;
  f >> magic;
  CHECK(magic == "P5");
  f.seekg(0, std::ios::end);
  CHECK(static_cast<long>(f.tellg()) > static_cast<long>(g.width()) * g.height());
  std::remove(pgm.c_str());
  std::remove(yaml.c_str());
}

void testPoseErrorsBlurTheMap() {
  // Map precision drops when the scans are inserted at wrong poses.
  const SegmentMap room = SegmentMap::officeRoom();
  LidarConfig cfg;
  const std::vector<SE2> poses = {{4, 3, 0}, {7.5, 2, 1}, {8, 7, -2}, {1.5, 6.5, 0.5}, {4.5, 7, 3}};
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0.0, 1.0);
  OccupancyGrid exact, noisy;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    cfg.seed = 10 + i;
    const LaserScan s = simulateScan(room, poses[i], cfg);
    exact.insertScan(s, poses[i]);
    noisy.insertScan(s, poses[i] * SE2(0.15 * n(rng), 0.15 * n(rng), 0.03 * n(rng)));
  }
  const double pe = mapPrecision(exact, room, 0.075), pn = mapPrecision(noisy, room, 0.075);
  std::cout << "precision exact " << pe << ", noisy poses " << pn << "\n";
  CHECK(pe > 0.97);
  CHECK(pn < pe - 0.2);
}

}  // namespace

int main() {
  testBresenham();
  testSingleBeam();
  testGrowthKeepsContent();
  testRoomMapFromTruePoses();
  testPoseErrorsBlurTheMap();
  TEST_MAIN_END();
}
