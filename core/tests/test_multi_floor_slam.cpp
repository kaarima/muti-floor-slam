#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <random>

#include "mfslam/multi_floor_slam.hpp"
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

double mapPrecision(const OccupancyGrid& g, const SegmentMap& m, double tol) {
  const auto occ = g.occupiedCells();
  int good = 0;
  for (const auto& c : occ) good += distToMap(m, c) <= tol ? 1 : 0;
  return occ.empty() ? 0.0 : static_cast<double>(good) / occ.size();
}

/// Biased, noisy wheel odometry from planar ground truth.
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

struct Result {
  std::size_t keyframes = 0;
  int wrong_floor_labels = 0;
  int cross_floor_loops = 0;
  int loops = 0, relocs = 0;
  std::vector<int> event_floors;
  double ate_xy = 0.0, odom_ate_xy = 0.0, max_z_err = 0.0, max_xy_err = 0.0;
  double min_precision = 1.0;
};

Result runBuilding(std::uint32_t seed) {
  const SegmentMap layout = SegmentMap::officeFloor();
  const MultiFloorWorld world = MultiFloorWorld::identicalFloors(layout, 3, 3.0);

  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  // Floor 0: corridor, a room, back to the elevator at the west end.
  b.drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  // Floor 1 (same layout): corridor and back.
  b.drive({25, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  // Floor 2: corridor and back, then down two floors.
  b.drive({28, 7}).drive({1, 7}).wait(3).elevator(-6.0).wait(4);
  // Floor 0 again.
  b.drive({15, 7}).drive({1, 7.2}).wait(2);
  const auto& truth = b.samples();

  const auto odom = wheelOdometry(truth, seed);
  BarometerConfig baro;
  baro.seed = seed;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  std::vector<std::size_t> kf_sample;  // truth index of every keyframe
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2 != 0) continue;  // LiDAR at 10 Hz
    lidar.seed = seed * 100000 + i;
    const std::size_t before = slam.keyframes().size();
    slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), odom[i]);
    if (slam.keyframes().size() > before) kf_sample.push_back(i);
  }

  Result r;
  r.keyframes = slam.keyframes().size();
  r.loops = slam.numLoopClosures();
  r.relocs = slam.numRelocalizations();
  for (const auto& e : slam.floorEvents()) r.event_floors.push_back(e.to_floor);
  double se = 0, so = 0;
  for (std::size_t k = 0; k < kf_sample.size(); ++k) {
    const auto& tp = truth[kf_sample[k]].pose;
    const auto& node = slam.graph().node(static_cast<int>(k));
    if (node.floor != world.floorAt(tp.z())) ++r.wrong_floor_labels;
    se += (node.pose.translation().head<2>() - tp.translation().head<2>()).squaredNorm();
    so += (odom[kf_sample[k]].translation() - tp.translation().head<2>()).squaredNorm();
    r.max_z_err = std::max(r.max_z_err, std::abs(node.pose.z() - tp.z()));
    r.max_xy_err = std::max(r.max_xy_err, (node.pose.translation().head<2>() - tp.translation().head<2>()).norm());
  }
  r.ate_xy = std::sqrt(se / kf_sample.size());
  if (std::getenv("MF_DEBUG")) {
    for (int f = 0; f < 3; ++f) {
      double mx = 0, my = 0;
      int worst = -1;
      for (std::size_t k = 0; k < kf_sample.size(); ++k) {
        const auto& node = slam.graph().node(static_cast<int>(k));
        if (node.floor != f) continue;
        const auto& tp = truth[kf_sample[k]].pose;
        const double e = (node.pose.translation().head<2>() - tp.translation().head<2>()).norm();
        if (e > mx) { mx = e; worst = static_cast<int>(k); }
        my = std::max(my, std::abs(wrapAngle(node.pose.yaw() - tp.yaw())));
      }
      std::cout << "floor " << f << " max xy err " << mx << " (kf " << worst << ") max yaw err " << my << "\n";
    }
  }
  r.odom_ate_xy = std::sqrt(so / kf_sample.size());
  for (const auto& e : slam.graph().edges())
    if (e.type == EdgeType::Loop && slam.graph().node(e.from).floor != slam.graph().node(e.to).floor)
      ++r.cross_floor_loops;
  for (const auto& f : slam.floors()) {
    const OccupancyGrid g = slam.floorMap(f.floor);
    const double prec = mapPrecision(g, layout, 0.15);
    r.min_precision = std::min(r.min_precision, prec);
    if (std::getenv("MF_DEBUG")) {
      std::cout << "floor " << f.floor << " precision " << prec << "; bad cells:";
      int shown = 0;
      for (const auto& c : g.occupiedCells())
        if (distToMap(layout, c) > 0.15 && shown++ < 15) std::cout << " (" << c.x() << "," << c.y() << ")";
      std::cout << "\n";
    }
  }

  std::cout << "seed " << seed << ": " << truth.back().t << " s, " << r.keyframes << " keyframes, floors";
  for (const auto& f : slam.floors()) std::cout << " [" << f.floor << ": " << f.keyframes << " kf, z " << f.height << "]";
  std::cout << ", events to";
  for (int f : r.event_floors) std::cout << " " << f;
  std::cout << "; loops " << r.loops << " (relocalisations " << r.relocs << "), cross-floor " << r.cross_floor_loops
            << ", wrong labels " << r.wrong_floor_labels << "; ATE xy " << r.ate_xy << " m (odometry " << r.odom_ate_xy
            << "), max xy error " << r.max_xy_err << " m, max z error " << r.max_z_err << " m, worst floor map precision " << r.min_precision << "\n";
  return r;
}

void testThreeIdenticalFloors() {
  for (std::uint32_t seed : {1u, 2u}) {
    const Result r = runBuilding(seed);
    CHECK((r.event_floors == std::vector<int>{1, 2, 0}));
    CHECK(r.wrong_floor_labels == 0);
    CHECK(r.cross_floor_loops == 0);
    CHECK(r.relocs >= 1);
    CHECK(r.ate_xy < 0.1);
    CHECK(r.ate_xy < 0.1 * r.odom_ate_xy);
    CHECK(r.max_z_err < 0.3);
    // Within 3 cells of a true wall. Floor 2 is only driven out and back along
    // a 27 m corridor where scan matching is degenerate along the axis, so its
    // far end drifts by up to ~0.2 m (loops tie the two legs together, not to
    // the true geometry); floors 0 and 1 stay within 5 cm.
    CHECK(r.min_precision > 0.85);
    CHECK(r.max_xy_err < 0.25);
  }
}

}  // namespace

int main() {
  testThreeIdenticalFloors();
  TEST_MAIN_END();
}
