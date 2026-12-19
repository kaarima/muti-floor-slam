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

void testFusionAfterOdometryLoss() {
  // Up by elevator, back down by stairs further east; the wheel odometry
  // jumps by 1.7 m and 20 deg on the stairs (slip). Relocalising near the
  // estimate cannot work, so the floor-0 visit must be fused by appearance.
  const SegmentMap layout = SegmentMap::officeFloor();
  const MultiFloorWorld world = MultiFloorWorld::identicalFloors(layout, 2, 3.0);
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  b.drive({18, 7});
  const std::size_t stairs_begin = b.samples().size();
  b.stairs({24, 7}, -3.0, 0.3).wait(4);
  const std::size_t slip_at = (stairs_begin + b.samples().size()) / 2 - 40;  // mid-stairs
  b.drive({27, 7}).drive({3, 7}).wait(2);
  const auto& truth = b.samples();

  auto odom = wheelOdometry(truth, 5);
  // Slip in the robot frame halfway down the stairs: from then on odometry is
  // off by 1.7 m and 20 deg around where the robot was.
  const SE2 slip(1.5, -0.8, 0.35);
  const SE2 at = odom[slip_at];
  for (std::size_t i = slip_at; i < odom.size(); ++i) odom[i] = at * slip * at.inverse() * odom[i];
  BarometerConfig baro;
  baro.seed = 5;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  std::vector<std::size_t> kf_sample;
  bool was_pending = false;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2 != 0) continue;
    lidar.seed = 900000 + i;
    const std::size_t before = slam.keyframes().size();
    slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), odom[i]);
    if (slam.keyframes().size() > before) kf_sample.push_back(i);
    was_pending = was_pending || slam.fusionPending();
  }
  std::vector<int> to;
  for (const auto& e : slam.floorEvents()) to.push_back(e.to_floor);
  double max_err = 0.0, final_err = (slam.pose().translation().head<2>() - truth.back().pose.translation().head<2>()).norm();
  for (std::size_t k = 0; k < kf_sample.size(); ++k)
    max_err = std::max(max_err, (slam.graph().node(static_cast<int>(k)).pose.translation().head<2>() -
                                 truth[kf_sample[k]].pose.translation().head<2>())
                                    .norm());
  const double prec = mapPrecision(slam.floorMap(0), layout, 0.15);
  double max_err_f[2] = {0, 0};
  for (std::size_t k = 0; k < kf_sample.size(); ++k) {
    const auto& n = slam.graph().node(static_cast<int>(k));
    const double e = (n.pose.translation().head<2>() - truth[kf_sample[k]].pose.translation().head<2>()).norm();
    if (n.floor >= 0 && n.floor < 2) max_err_f[n.floor] = std::max(max_err_f[n.floor], e);
  }
  std::cout << "fusion test: events to";
  for (int f : to) std::cout << " " << f;
  std::cout << ", fusion was pending " << was_pending << ", fused " << slam.numRelocalizations()
            << ", still pending " << slam.fusionPending() << ", transition fixes " << slam.numTransitionFixes()
            << "; max keyframe error floor 0 " << max_err_f[0] << " m, floor 1 " << max_err_f[1] << " m, final "
            << final_err << " m, floor 0 map precision " << prec << "\n";
  CHECK((to == std::vector<int>{1, 0}));
  CHECK(slam.floorEvents().size() == 2 && slam.floorEvents()[1].type == TransitionType::Stairs);
  CHECK(was_pending);
  CHECK(slam.numRelocalizations() == 1);
  CHECK(!slam.fusionPending());
  CHECK(slam.numTransitionFixes() == 1);
  CHECK(final_err < 0.15);
  CHECK(max_err_f[0] < 0.25);
  CHECK(max_err_f[1] < 0.25);  // floor 1 must not be bent by the wrong stairs odometry
  CHECK(prec > 0.85);
}

void testHeightDuringTheElevatorRide() {
  // Up one floor by elevator, then straight on along the corridor.
  const SegmentMap layout = SegmentMap::officeFloor();
  const MultiFloorWorld world = MultiFloorWorld::identicalFloors(layout, 2, 3.0);
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({18, 7}).drive({1, 7}).wait(3);
  const std::size_t ride_begin = b.samples().size();
  b.elevator(3.0);
  const std::size_t ride_end = b.samples().size();
  b.drive({20, 7}).wait(1);
  const auto& truth = b.samples();

  const auto odom = wheelOdometry(truth, 7);
  BarometerConfig baro;
  baro.seed = 7;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  double max_z_err_in_ride = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2 != 0) continue;
    lidar.seed = 700000 + i;
    const Pose4D est = slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), odom[i]);
    // z while riding, once the floor tracker has seen the ride start.
    if (i >= ride_begin && i < ride_end && slam.inTransition())
      max_z_err_in_ride = std::max(max_z_err_in_ride, std::abs(est.z() - truth[i].pose.z()));
  }
  std::cout << "elevator ride: events " << slam.floorEvents().size() << ", max z error in the ride "
            << max_z_err_in_ride << " m\n";
  CHECK(slam.floorEvents().size() == 1);
  CHECK(max_z_err_in_ride < 0.4);  // z follows the altitude, not the old floor
}

void testTurnRightAfterTheElevator() {
  // The robot turns around as soon as the elevator stops, before the floor
  // change is confirmed (the tracker waits for a few calm seconds). The wheels
  // slip in that turn: odometry overshoots it by 8 %, about 14 deg. Floor 1 is
  // new, so its map would inherit that heading error.
  const SegmentMap layout = SegmentMap::officeFloor();
  const MultiFloorWorld world = MultiFloorWorld::identicalFloors(layout, 2, 3.0);
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({18, 7}).drive({1, 7}).wait(3).elevator(3.0);
  const std::size_t turn_begin = b.samples().size();
  b.drive({1.1, 7});  // turn on the spot, ~3 s
  const std::size_t turn_end = b.samples().size();
  b.drive({20, 7}).wait(1);
  const auto& truth = b.samples();

  auto odom = wheelOdometry(truth, 7);
  for (std::size_t i = turn_begin - 1; i + 1 < turn_end; ++i) {
    const SE2 d = odom[i].between(odom[i + 1]);
    const SE2 fix = odom[i] * SE2(d.x(), d.y(), d.theta() * 1.08) * odom[i + 1].inverse();
    for (std::size_t j = i + 1; j < odom.size(); ++j) odom[j] = fix * odom[j];
  }
  BarometerConfig baro;
  baro.seed = 7;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  bool turned_in_transition = false, checked = false;
  double max_yaw_err = 0.0, max_xy_err = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2 != 0) continue;
    lidar.seed = 710000 + i;
    const Pose4D est = slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), odom[i]);
    if (i >= turn_end && !checked) {
      checked = true;
      turned_in_transition = slam.inTransition();
    }
    if (i > turn_end) {
      max_yaw_err = std::max(max_yaw_err, std::abs(wrapAngle(est.yaw() - truth[i].pose.yaw())));
      max_xy_err = std::max(max_xy_err, (est.translation() - truth[i].pose.translation()).head<2>().norm());
    }
  }
  std::cout << "turn after the elevator: turned in transition " << turned_in_transition << ", events "
            << slam.floorEvents().size() << ", max yaw error after it " << max_yaw_err * 180.0 / 3.14159265
            << " deg, max xy error " << max_xy_err << " m\n";
  CHECK(turned_in_transition);  // the case this test is about
  CHECK(slam.floorEvents().size() == 1);
  CHECK(max_yaw_err < 2.0 * 3.14159265 / 180.0);
  CHECK(max_xy_err < 0.3);
}

}  // namespace

/// Two identical floors; the wheel odometry jumps 0.4 m sideways during the
/// lift ride (too large for the cabin's scan matching to take), and floor 1 is
/// visited once, so no loop closure ties it to floor 0. Floor 1's keyframes
/// keep the jump unless the floors are aligned through their shared walls.
double floorOneError(bool cross_floor) {
  const SegmentMap layout = SegmentMap::officeFloor();
  const MultiFloorWorld world = MultiFloorWorld::identicalFloors(layout, 2, 3.0);
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({20, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  b.drive({20, 7}).drive({1, 7}).wait(2);
  const auto& truth = b.samples();
  auto odom = wheelOdometry(truth, 3);
  std::size_t jump = 0;
  while (jump < truth.size() && truth[jump].pose.z() < 1.5) ++jump;
  for (std::size_t i = jump; i < odom.size(); ++i) odom[i] = SE2(0.0, 0.4, 0.0) * odom[i];
  BarometerConfig baro;
  baro.seed = 3;
  const auto alt = simulateBarometer(truth, baro);

  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  p.cross_floor_alignment = cross_floor;
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  std::vector<std::size_t> kf_sample;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2 != 0) continue;
    lidar.seed = 300000 + i;
    const std::size_t before = slam.keyframes().size();
    slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), odom[i]);
    if (slam.keyframes().size() > before) kf_sample.push_back(i);
  }
  double se = 0;
  int n = 0;
  for (std::size_t k = 0; k < kf_sample.size(); ++k) {
    const auto& node = slam.graph().node(static_cast<int>(k));
    if (node.floor != 1) continue;
    se += (node.pose.translation().head<2>() - truth[kf_sample[k]].pose.translation().head<2>()).squaredNorm();
    ++n;
  }
  const double rmse = n > 0 ? std::sqrt(se / n) : 1e9;
  std::cout << "cross-floor alignment " << (cross_floor ? "on" : "off") << ": floor 1 xy RMSE " << rmse << " m, "
            << slam.numCrossFloorEdges() << " cross-floor edges\n";
  return rmse;
}

void testCrossFloorAlignment() {
  const double off = floorOneError(false);
  const double on = floorOneError(true);
  CHECK(off > 0.25);
  CHECK(on < 0.1);
}

int main() {
  testThreeIdenticalFloors();
  testFusionAfterOdometryLoss();
  testHeightDuringTheElevatorRide();
  testTurnRightAfterTheElevator();
  testCrossFloorAlignment();
  TEST_MAIN_END();
}
