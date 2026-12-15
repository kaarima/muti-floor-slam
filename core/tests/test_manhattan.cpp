// Building grid direction of a scan (manhattan.hpp) and the Heading edge type.

#include <cmath>
#include <random>
#include <sstream>

#include "mfslam/manhattan.hpp"
#include "mfslam/pose_graph4d.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

constexpr double kDeg = M_PI / 180.0;

PointCloud2 scanPoints(const SegmentMap& map, const SE2& pose, std::uint32_t seed) {
  LidarConfig l;
  l.range_noise_std = 0.02;
  l.seed = seed;
  PointCloud2 pts;
  for (const auto& q : scanToPoints(simulateScan(map, pose, l)))
    if (q.norm() >= 0.15) pts.push_back(q);
  return voxelDownsample(pts, 0.05);
}

SegmentMap rotated(const SegmentMap& m, double yaw) {
  SegmentMap out;
  const SE2 r(0.0, 0.0, yaw);
  for (const auto& s : m.segments()) out.addSegment(r * s.a, r * s.b);
  return out;
}

}  // namespace

int main() {
  // wrapQuarter: period 90 deg, range [-45, 45).
  CHECK_NEAR(wrapQuarter(0.0), 0.0, 1e-12);
  CHECK_NEAR(wrapQuarter(M_PI / 2 + 0.1), 0.1, 1e-12);
  CHECK_NEAR(wrapQuarter(-M_PI + 0.2), 0.2, 1e-12);
  CHECK_NEAR(wrapQuarter(M_PI / 4), -M_PI / 4, 1e-12);

  // Office floor, built on a grid turned by 20 deg: the scan's grid
  // direction plus the sensor heading gives 20 deg (mod 90) everywhere.
  for (double grid : {0.0, 20.0 * kDeg}) {
    const SegmentMap map = rotated(SegmentMap::officeFloor(), grid);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ux(0.5, 29.5), uy(0.5, 13.5), ut(-M_PI, M_PI);
    double se = 0.0, worst = 0.0, sigma = 0.0;
    int n = 0, none = 0;
    for (int i = 0; i < 120; ++i) {
      const SE2 pose = SE2(0.0, 0.0, grid) * SE2(ux(rng), uy(rng), ut(rng));
      const auto g = gridDirection(scanPoints(map, pose, 100 + i));
      if (!g) {
        ++none;
        continue;
      }
      const double e = wrapQuarter(pose.theta() + g->angle - grid);
      se += e * e;
      worst = std::max(worst, std::abs(e));
      sigma += g->sigma;
      ++n;
    }
    const double rms = std::sqrt(se / n);
    std::cout << "grid " << grid / kDeg << " deg: rms " << rms / kDeg << " deg, worst " << worst / kDeg
              << " deg, mean sigma " << sigma / n / kDeg << " deg, no grid in " << none << " of 120\n";
    CHECK(none <= 30);  // random poses, some right next to a wall or inside furniture
    CHECK(rms < 0.35 * kDeg);
    CHECK(worst < 1.5 * kDeg);
    // The reported sigma has the size of the real error (not 10x off).
    CHECK(sigma / n > 0.5 * rms && sigma / n < 3.0 * rms);
  }

  // A 12-sided room has walls every 30 deg: no single grid.
  {
    SegmentMap room;
    std::vector<Point2> poly;
    for (int k = 0; k < 12; ++k) poly.emplace_back(6.0 * std::cos(k * M_PI / 6), 6.0 * std::sin(k * M_PI / 6));
    room.addPolygon(poly);
    int found = 0;
    for (int i = 0; i < 20; ++i)
      if (gridDirection(scanPoints(room, SE2(0.3 * std::cos(i), 0.3 * std::sin(i), 0.1 * i), 200 + i))) ++found;
    CHECK(found <= 2);
  }

  // Heading edges survive a save / load round trip.
  {
    PoseGraph4D g;
    g.addNode(0, Pose4D(0, 0, 0, 0), true, 0);
    g.addNode(1, Pose4D(1, 0, 3, 0.01), false, 1);
    Matrix4d info = Matrix4d::Identity() * 1e-9;
    info(3, 3) = 1e5;
    g.addEdge(0, 1, Pose4D(1, 0, 3, 0.0), info, EdgeType::Heading);
    g.setEdgeMeasurement(0, Pose4D(1, 0, 3, 0.002));
    std::stringstream ss;
    g.save(ss);
    PoseGraph4D h;
    std::string err;
    CHECK(h.load(ss, &err));
    CHECK(h.numEdges() == 1 && h.edges()[0].type == EdgeType::Heading);
    CHECK_NEAR(h.edges()[0].measurement.yaw(), 0.002, 1e-12);
  }

  TEST_MAIN_END();
}
