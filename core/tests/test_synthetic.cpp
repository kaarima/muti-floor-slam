#include <algorithm>
#include <cmath>

#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {
constexpr double kPi = 3.14159265358979323846;

void testRaycast() {
  SegmentMap m;
  m.addRectangle(-2.0, -1.0, 3.0, 4.0);
  const Point2 o(0, 0);
  CHECK_NEAR(m.raycast(o, 0.0, 100), 3.0, 1e-12);
  CHECK_NEAR(m.raycast(o, kPi / 2, 100), 4.0, 1e-12);
  CHECK_NEAR(m.raycast(o, kPi, 100), 2.0, 1e-12);
  CHECK_NEAR(m.raycast(o, -kPi / 2, 100), 1.0, 1e-12);
  CHECK_NEAR(m.raycast(o, kPi / 4, 100), 3.0 * std::sqrt(2.0), 1e-12);
  CHECK(std::isinf(m.raycast(o, 0.0, 2.5)));  // beyond max range

  SegmentMap single;
  single.addSegment({1.0, -1.0}, {1.0, 1.0});
  CHECK(std::isinf(single.raycast(o, kPi, 100)));      // behind
  CHECK(std::isinf(single.raycast(o, 1.0, 100)));      // misses the segment end
  CHECK_NEAR(single.raycast(o, kPi / 4, 100), std::sqrt(2.0), 1e-12);  // hits the endpoint
}

void testSimulateScan() {
  const SegmentMap room = SegmentMap::officeRoom();
  const SE2 pose(4.0, 3.0, 0.3);
  LidarConfig cfg;
  const LaserScan scan = simulateScan(room, pose, cfg);
  CHECK(scan.ranges.size() == 360);
  // Closed room: every beam returns.
  int finite = 0;
  for (double r : scan.ranges) finite += std::isfinite(r) ? 1 : 0;
  CHECK(finite == 360);
  // Every point projected to the map lies on some segment.
  const PointCloud2 world = scanToPoints(scan, pose);
  for (const auto& p : world) {
    double best = 1e9;
    for (const auto& s : room.segments()) {
      const Eigen::Vector2d e = s.b - s.a;
      const double u = std::clamp((p - s.a).dot(e) / e.squaredNorm(), 0.0, 1.0);
      best = std::min(best, (s.a + u * e - p).norm());
    }
    CHECK(best < 1e-9);
  }

  // Determinism and noise.
  cfg.range_noise_std = 0.02;
  cfg.seed = 5;
  const LaserScan n1 = simulateScan(room, pose, cfg);
  const LaserScan n2 = simulateScan(room, pose, cfg);
  CHECK(n1.ranges == n2.ranges);
  double sq = 0;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) sq += std::pow(n1.ranges[i] - scan.ranges[i], 2);
  const double rms = std::sqrt(sq / scan.ranges.size());
  CHECK(rms > 0.01 && rms < 0.03);

  // Dropout.
  cfg.range_noise_std = 0.0;
  cfg.dropout_prob = 0.5;
  const LaserScan d = simulateScan(room, pose, cfg);
  int dropped = 0;
  for (double r : d.ranges) dropped += std::isinf(r) ? 1 : 0;
  CHECK(dropped > 120 && dropped < 240);

  // Open corridor: beams along the axis see nothing within range.
  LidarConfig c2;
  c2.range_max = 5.0;
  const LaserScan cs = simulateScan(SegmentMap::corridor(), SE2(20.0, 1.0, 0.0), c2);
  CHECK(std::isinf(cs.ranges[180]));  // bearing 0
  CHECK_NEAR(cs.ranges[270], 1.0, 1e-9);  // bearing +pi/2
}

void testInterpolatePath() {
  const auto p = interpolatePath({{0, 0}, {1, 0}, {1, 1}}, 0.25, 0.5);
  // 4 steps, turn of pi/2 in ceil(1.571 / 0.5) = 4 steps, 4 steps.
  CHECK(p.size() == 1 + 4 + 4 + 4);
  CHECK(p.front().isApprox(SE2(0, 0, 0)));
  CHECK(p.back().isApprox(SE2(1, 1, kPi / 2)));
  for (std::size_t i = 1; i < p.size(); ++i) {
    CHECK((p[i].translation() - p[i - 1].translation()).norm() <= 0.25 + 1e-12);
    CHECK(std::abs(wrapAngle(p[i].theta() - p[i - 1].theta())) <= 0.5 + 1e-12);
  }
  CHECK(interpolatePath({}).empty());
  CHECK(interpolatePath({{2, 3}}).size() == 1);
}

}  // namespace

int main() {
  testRaycast();
  testSimulateScan();
  testInterpolatePath();
  TEST_MAIN_END();
}
