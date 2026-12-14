#include <algorithm>
#include <iostream>
#include <random>

#include "mfslam/slam2d.hpp"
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

/// Wheel odometry with a scale error, a heading bias per metre and random
/// noise: drifts like a real differential-drive robot.
std::vector<SE2> simulateOdometry(const std::vector<SE2>& truth, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<SE2> odom = {truth.front()};
  for (std::size_t i = 1; i < truth.size(); ++i) {
    const SE2 d = truth[i - 1].between(truth[i]);
    const double dist = d.translation().norm();
    const SE2 noisy(d.x() * 1.02 + 0.01 * dist * n(rng), d.y() + 0.01 * dist * n(rng),
                    d.theta() * 1.01 + 0.01 * dist + 0.005 * std::abs(d.theta()) * n(rng));
    odom.push_back(odom.back() * noisy);
  }
  return odom;
}

struct Run {
  double odom_ate = 0.0;     // keyframe position RMSE, wheel odometry only
  double slam_ate = 0.0;     // keyframe position RMSE, SLAM
  double final_err = 0.0;    // last pose error
  double precision = 0.0;    // occupancy-map precision vs ground truth
  int loops = 0;
  std::size_t keyframes = 0;
};

Run runFloor(bool loop_closure, bool use_odometry, std::uint32_t seed) {
  const SegmentMap floor = SegmentMap::officeFloor();
  // Corridor east, into room 1 (door at x 9.5..10.5), around its furniture,
  // back out, further east, then all the way back west along the corridor.
  const std::vector<Point2> wps = {{1.0, 7.0}, {10.0, 7.0}, {10.0, 4.5}, {11.0, 2.0}, {7.0, 1.5},
                                   {7.0, 5.0}, {10.0, 5.0}, {10.0, 7.0}, {22.0, 7.0}, {2.0, 7.2}};
  const std::vector<SE2> truth = interpolatePath(wps, 0.1, 0.1);
  const std::vector<SE2> odom = simulateOdometry(truth, seed);

  Slam2DParams p;
  p.enable_loop_closure = loop_closure;
  p.initial_pose = truth.front();
  Slam2D slam(p);
  LidarConfig cfg;
  cfg.range_noise_std = 0.02;  // typical of a low-cost LiDAR
  std::vector<std::size_t> kf_step;  // truth index of every keyframe
  for (std::size_t i = 0; i < truth.size(); ++i) {
    cfg.seed = seed * 10000 + i;
    const std::size_t before = slam.keyframes().size();
    slam.processScan(simulateScan(floor, truth[i], cfg), use_odometry ? std::optional<SE2>(odom[i]) : std::nullopt);
    if (slam.keyframes().size() > before) kf_step.push_back(i);
  }

  Run r;
  r.keyframes = slam.keyframes().size();
  r.loops = slam.numLoopClosures();
  double se = 0.0, so = 0.0;
  for (std::size_t k = 0; k < kf_step.size(); ++k) {
    const std::size_t i = kf_step[k];
    se += (slam.graph().node(static_cast<int>(k)).pose.translation() - truth[i].translation()).squaredNorm();
    so += (odom[i].translation() - truth[i].translation()).squaredNorm();
  }
  r.slam_ate = std::sqrt(se / kf_step.size());
  r.odom_ate = std::sqrt(so / kf_step.size());
  r.final_err = (slam.pose().translation() - truth.back().translation()).norm();
  r.precision = mapPrecision(slam.buildMap(), floor, 0.1);
  std::cout << "loops " << (loop_closure ? "on " : "off") << ", odometry " << (use_odometry ? "on " : "off") << ": "
            << truth.size() << " scans, " << r.keyframes << " keyframes, " << r.loops << " loop closures; ATE odom "
            << r.odom_ate << " m, SLAM " << r.slam_ate << " m; final error " << r.final_err << " m; map precision "
            << r.precision << "\n";
  return r;
}

void testFullPipeline() {
  // Per run: SLAM must beat wheel odometry by a wide margin and produce a
  // sharp map. The benefit of loop closure depends on how much the front-end
  // happened to drift in a run, so it is checked on the mean over seeds.
  double ate_loop = 0, ate_noloop = 0, end_loop = 0, end_noloop = 0;
  const int seeds = 4;
  for (int sd = 1; sd <= seeds; ++sd) {
    const Run full = runFloor(true, true, sd);
    CHECK(full.loops >= 5);
    CHECK(full.slam_ate < 0.06);
    CHECK(full.slam_ate < 0.05 * full.odom_ate);
    CHECK(full.final_err < 0.05);
    CHECK(full.precision > 0.95);

    const Run no_loop = runFloor(false, true, sd);
    CHECK(no_loop.loops == 0);
    CHECK(no_loop.slam_ate < 0.1 * no_loop.odom_ate);

    ate_loop += full.slam_ate / seeds;
    ate_noloop += no_loop.slam_ate / seeds;
    end_loop += full.final_err / seeds;
    end_noloop += no_loop.final_err / seeds;
  }
  std::cout << "mean over " << seeds << " seeds: ATE " << ate_loop << " m with loop closure, " << ate_noloop
            << " m without; final error " << end_loop << " m vs " << end_noloop << " m\n";
  CHECK(ate_loop < 0.75 * ate_noloop);
  CHECK(end_loop < 0.5 * end_noloop);

  // Without wheel odometry (constant-velocity prediction) it must still work.
  const Run no_odom = runFloor(true, false, 1);
  CHECK(no_odom.slam_ate < 0.06);
  CHECK(no_odom.precision > 0.95);
}

void testStationaryRobot() {
  // A robot that does not move creates exactly one keyframe and stays put.
  const SegmentMap room = SegmentMap::officeRoom();
  Slam2D slam;
  LidarConfig cfg;
  cfg.range_noise_std = 0.01;
  for (int i = 0; i < 50; ++i) {
    cfg.seed = i;
    slam.processScan(simulateScan(room, SE2(4.0, 3.0, 0.5), cfg), SE2(1.0, 1.0, 0.0));
  }
  CHECK(slam.keyframes().size() == 1);
  CHECK(slam.pose().translation().norm() < 0.01);
  CHECK(std::abs(slam.pose().theta()) < 0.005);
}

}  // namespace

int main() {
  testStationaryRobot();
  testFullPipeline();
  TEST_MAIN_END();
}
