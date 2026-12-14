#include <iostream>
#include <random>

#include "mfslam/scan_context.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {
constexpr double kPi = 3.14159265358979323846;

PointCloud2 scanAt(const SegmentMap& m, const SE2& pose, std::uint32_t seed, double noise = 0.01) {
  LidarConfig cfg;
  cfg.range_noise_std = noise;
  cfg.seed = seed;
  return scanToPoints(simulateScan(m, pose, cfg));
}

void testDescriptorBasics() {
  // Hand-made cloud: one point per quadrant.
  ScanContextParams p;
  p.num_rings = 4;
  p.num_sectors = 4;
  p.max_radius = 4.0;
  p.dilate = false;
  const ScanContext sc({{0.5, 0.1}, {-2.5, 0.1}, {0.1, 3.5}, {20.0, 0.0}}, p);
  CHECK(sc.descriptor().rows() == 4 && sc.descriptor().cols() == 4);
  CHECK(sc.descriptor().sum() == 3.0);  // the far point is ignored
  CHECK(sc.descriptor()(0, 0) == 1.0);  // r 0.5, bearing ~0
  CHECK(sc.descriptor()(2, 1) == 1.0);  // r 2.5, bearing ~pi
  CHECK(sc.descriptor()(3, 0) == 1.0);  // r 3.5, bearing 1.54 rad -> still sector 0 (< pi/2)
  CHECK_NEAR(sc.ringKey()(0), 0.25, 1e-12);
  CHECK_NEAR(sc.compare(sc).distance, 0.0, 1e-12);
  // Dilation fills the neighbouring rings and sectors (wrapping around).
  p.dilate = true;
  const ScanContext dil({{0.5, 0.1}}, p);
  CHECK(dil.descriptor().sum() == 2 * 3);  // rings 0-1 x sectors 3, 0, 1
  CHECK(dil.descriptor()(1, 3) == 1.0 && dil.descriptor()(0, 1) == 1.0 && dil.descriptor()(2, 0) == 0.0);
  CHECK_NEAR(dil.ringKey()(0), 0.25, 1e-12);  // ring key from the raw occupancy
  ScanContext empty;
  CHECK(empty.compare(sc).distance == 1.0);
}

void testRotationInvariance() {
  const SegmentMap floor = SegmentMap::officeFloor();
  const Point2 at(9.0, 7.0);
  const ScanContext a(scanAt(floor, SE2(at, 0.0), 1));
  for (double yaw : {0.3, 1.2, -2.0, kPi}) {
    const ScanContext b(scanAt(floor, SE2(at, yaw), 2));
    const auto m = a.compare(b);
    // b-frame -> a-frame is a rotation by +yaw.
    CHECK(m.distance < 0.25);
    CHECK(std::abs(wrapAngle(m.yaw - yaw)) < 2 * kPi / 60 + 1e-9);
    CHECK((a.ringKey() - b.ringKey()).norm() < 0.2);
  }
}

void testPlaceRetrieval() {
  // Database: one scan per place (corridor and rooms). Queries: the same
  // places revisited with up to 0.3 m offset and any heading, 10 rounds.
  const SegmentMap floor = SegmentMap::officeFloor();
  const std::vector<Point2> places = {{3, 7},   {7, 7},   {11, 7},  {15, 7},  {19, 7},  {23, 7},  {27, 7},
                                      {4, 3},   {10, 2},  {16, 4},  {21, 2},  {28, 5},  {5, 10}, {11, 12},
                                      {16, 10}, {23, 12}, {28, 11}};
  LoopDetectorParams lp;
  lp.exclude_recent = 0;
  LoopDetector db(lp);
  for (std::size_t i = 0; i < places.size(); ++i)
    db.addAndDetect(static_cast<int>(i), scanAt(floor, SE2(places[i], 0.0), 10 + i));

  std::mt19937 rng(9);
  std::uniform_real_distribution<double> off(-0.3, 0.3), yaw(-kPi, kPi);
  int correct = 0, total = 0;
  for (int round = 0; round < 10; ++round) {
    for (std::size_t i = 0; i < places.size(); ++i) {
      const SE2 q(places[i].x() + off(rng), places[i].y() + off(rng), yaw(rng));
      const auto c = db.candidates(ScanContext(scanAt(floor, q, 100 + 17 * round + i)), 0);
      ++total;
      if (!c.empty() && c.front().first == static_cast<int>(i)) ++correct;
    }
  }
  std::cout << "place retrieval top-1: " << correct << "/" << total << "\n";
  CHECK(correct >= 0.9 * total);
}

struct TrajectoryStats {
  int detections = 0, false_pos = 0;
  double max_t_err = 0.0, max_r_err = 0.0;
};

TrajectoryStats runTrajectory(bool with_prior) {
  // Drive along the corridor and back: on the way back every place is
  // revisited with the opposite heading.
  const SegmentMap floor = SegmentMap::officeFloor();
  std::vector<SE2> traj;
  for (double x = 1.0; x <= 29.0; x += 0.25) traj.emplace_back(x, 7.0 + 0.2 * std::sin(x), 0.05 * std::sin(0.7 * x));
  for (double x = 29.0; x >= 1.0; x -= 0.25) traj.emplace_back(x, 6.8 + 0.2 * std::cos(x), kPi + 0.05 * std::cos(x));

  LoopDetectorParams p;
  if (with_prior) p.max_prior_distance = 3.0;
  LoopDetector det(p);
  TrajectoryStats st;
  for (std::size_t i = 0; i < traj.size(); ++i) {
    // Odometry-like estimate that drifts slowly (about 0.5 m and 1.3 deg at the end).
    const double k = static_cast<double>(i);
    const SE2 est = SE2(0.002 * k, -0.001 * k, 0.0001 * k) * traj[i];
    const auto lc = det.addAndDetect(static_cast<int>(i), scanAt(floor, traj[i], 1000 + i),
                                     with_prior ? std::optional<SE2>(est) : std::nullopt);
    if (!lc) continue;
    ++st.detections;
    const SE2 truth = traj[lc->match_id].between(traj[i]);
    const double te = (lc->transform.translation() - truth.translation()).norm();
    const double re = std::abs(wrapAngle(lc->transform.theta() - truth.theta()));
    if (te > 0.2 || re > 0.05) {
      std::cout << "  wrong: " << i << " -> " << lc->match_id << " te " << te << " re " << re << " true dist "
                << truth.translation().norm() << " inliers " << lc->inlier_fraction << " rmse " << lc->inlier_rmse
                << " desc " << lc->descriptor_distance << "\n";
      ++st.false_pos;
      continue;
    }
    st.max_t_err = std::max(st.max_t_err, te);
    st.max_r_err = std::max(st.max_r_err, re);
  }
  std::cout << (with_prior ? "with prior" : "appearance only") << ": " << traj.size() << " scans, " << st.detections
            << " loop closures, " << st.false_pos << " wrong; max error " << st.max_t_err << " m / " << st.max_r_err
            << " rad\n";
  return st;
}

void testLoopDetectorOnTrajectory() {
  const TrajectoryStats a = runTrajectory(false);
  CHECK(a.false_pos == 0);
  CHECK(a.detections >= 25);
  CHECK(a.max_t_err < 0.05 && a.max_r_err < 0.02);

  const TrajectoryStats b = runTrajectory(true);
  CHECK(b.false_pos == 0);
  CHECK(b.detections >= 40);
  CHECK(b.detections > a.detections);
  CHECK(b.max_t_err < 0.05 && b.max_r_err < 0.02);
}

void testAmbiguityRejection() {
  // In a featureless corridor any slide along the axis fits: the match must be
  // rejected as ambiguous, but accepted when the check is disabled.
  const SegmentMap corr = SegmentMap::corridor(40.0, 2.0);
  const PointCloud2 m = scanAt(corr, SE2(20.0, 1.0, 0.0), 1);
  const PointCloud2 q = scanAt(corr, SE2(20.3, 1.1, 0.05), 2);
  LoopDetectorParams p;
  p.reject_ambiguous = false;
  CHECK(verifyLoop(q, m, SE2(), p).has_value());
  p.reject_ambiguous = true;
  CHECK(!verifyLoop(q, m, SE2(), p).has_value());

  // In a distinctive room the same check passes.
  const SegmentMap room = SegmentMap::officeRoom();
  const SE2 a(4.0, 3.0, 0.1), b(4.3, 3.2, 0.3);
  const auto lc = verifyLoop(scanAt(room, b, 3), scanAt(room, a, 4), SE2(), p);
  CHECK(lc.has_value());
  if (lc) CHECK(lc->transform.isApprox(a.between(b), 0.02));
}

}  // namespace

int main() {
  testDescriptorBasics();
  testRotationInvariance();
  testPlaceRetrieval();
  testLoopDetectorOnTrajectory();
  testAmbiguityRejection();
  TEST_MAIN_END();
}
