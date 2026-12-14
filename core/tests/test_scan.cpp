#include <limits>

#include "mfslam/scan.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {
constexpr double kPi = 3.14159265358979323846;

void testScanToPoints() {
  LaserScan s;
  s.angle_min = -kPi / 2;
  s.angle_increment = kPi / 2;
  s.range_min = 0.1;
  s.range_max = 10.0;
  s.ranges = {1.0, 2.0, 3.0, 0.05, 20.0, std::numeric_limits<double>::quiet_NaN(),
              std::numeric_limits<double>::infinity()};
  const PointCloud2 pts = scanToPoints(s);
  CHECK(pts.size() == 3);
  CHECK((pts[0] - Point2(0, -1)).norm() < 1e-12);
  CHECK((pts[1] - Point2(2, 0)).norm() < 1e-12);
  CHECK((pts[2] - Point2(0, 3)).norm() < 1e-12);

  // With sensor pose.
  const SE2 T(1.0, 1.0, kPi / 2);
  const PointCloud2 w = scanToPoints(s, T);
  CHECK(w.size() == 3);
  CHECK((w[1] - Point2(1, 3)).norm() < 1e-12);

  LaserScan empty;
  CHECK(scanToPoints(empty).empty());
}

void testTransform() {
  const PointCloud2 pts = {{1, 0}, {0, 1}};
  const SE2 T(0.5, -0.5, kPi);
  const PointCloud2 out = transformPoints(pts, T);
  CHECK((out[0] - Point2(-0.5, -0.5)).norm() < 1e-12);
  CHECK((out[1] - Point2(0.5, -1.5)).norm() < 1e-12);
}

void testVoxel() {
  // Four points in one 1x1 cell, one point in another, one in a negative cell.
  const PointCloud2 pts = {{0.1, 0.1}, {0.9, 0.1}, {0.1, 0.9}, {0.9, 0.9}, {1.5, 0.5}, {-0.5, -0.5}};
  const PointCloud2 out = voxelDownsample(pts, 1.0);
  CHECK(out.size() == 3);
  CHECK((out[0] - Point2(0.5, 0.5)).norm() < 1e-12);
  CHECK((out[1] - Point2(1.5, 0.5)).norm() < 1e-12);
  CHECK((out[2] - Point2(-0.5, -0.5)).norm() < 1e-12);

  // Cells straddling zero must not merge (floor, not truncation).
  const PointCloud2 z = voxelDownsample({{-0.1, 0.0}, {0.1, 0.0}}, 1.0);
  CHECK(z.size() == 2);

  // Dense line: count bounded by length / leaf.
  PointCloud2 line;
  for (int i = 0; i < 1000; ++i) line.emplace_back(i * 0.001, 0.0);
  const PointCloud2 dl = voxelDownsample(line, 0.1);
  CHECK(dl.size() == 10);

  // Non-positive leaf size returns a copy; NaNs are dropped otherwise.
  CHECK(voxelDownsample(pts, 0.0).size() == pts.size());
  PointCloud2 withNan = pts;
  withNan.emplace_back(std::numeric_limits<double>::quiet_NaN(), 0.0);
  CHECK(voxelDownsample(withNan, 1.0).size() == 3);
}

}  // namespace

int main() {
  testScanToPoints();
  testTransform();
  testVoxel();
  TEST_MAIN_END();
}
