#include <Eigen/Eigenvalues>
#include <iostream>
#include <random>

#include "mfslam/icp.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

struct Pair {
  PointCloud2 target, source;
  SE2 truth;  // maps source frame -> target frame
};

Pair makePair(const SegmentMap& map, const SE2& a, const SE2& b, double noise, std::uint32_t seed) {
  LidarConfig cfg;
  cfg.range_noise_std = noise;
  cfg.seed = seed;
  Pair p;
  p.target = scanToPoints(simulateScan(map, a, cfg));
  cfg.seed = seed + 1000;
  p.source = scanToPoints(simulateScan(map, b, cfg));
  p.truth = a.between(b);
  return p;
}

double transErr(const SE2& est, const SE2& truth) { return (est.translation() - truth.translation()).norm(); }
double rotErr(const SE2& est, const SE2& truth) { return std::abs(wrapAngle(est.theta() - truth.theta())); }

void testIdenticalPoints() {
  // Source is an exactly transformed copy of the target: both methods must
  // recover the transform to numerical precision.
  const SegmentMap room = SegmentMap::officeRoom();
  const PointCloud2 target = scanToPoints(simulateScan(room, SE2(4, 3, 0), LidarConfig()));
  const SE2 truth(0.2, -0.15, 0.08);
  const PointCloud2 source = transformPoints(target, truth.inverse());
  for (IcpMethod m : {IcpMethod::PointToPoint, IcpMethod::PointToLine}) {
    IcpParams p;
    p.method = m;
    p.max_iterations = 100;
    Icp2D icp(p);
    icp.setTarget(target);
    const IcpResult r = icp.align(source);
    CHECK(r.converged);
    CHECK(transErr(r.transform, truth) < 1e-4);
    CHECK(rotErr(r.transform, truth) < 1e-4);
  }
}

void testDifferentViewpoints() {
  // Two scans from different poses: beams sample different wall points, so
  // point-to-point is biased while point-to-line should be near exact.
  const SegmentMap room = SegmentMap::officeRoom();
  const SE2 a(4.0, 3.0, 0.2), b(4.35, 2.8, 0.32);
  for (double noise : {0.0, 0.01}) {
    const Pair pr = makePair(room, a, b, noise, 11);
    IcpParams p;
    p.max_iterations = 100;

    p.method = IcpMethod::PointToPoint;
    Icp2D p2p(p);
    p2p.setTarget(pr.target);
    const IcpResult r1 = p2p.align(pr.source);

    p.method = IcpMethod::PointToLine;
    Icp2D p2l(p);
    p2l.setTarget(pr.target);
    const IcpResult r2 = p2l.align(pr.source);

    std::cout << "noise " << noise << ": p2p err " << transErr(r1.transform, pr.truth) << " m / "
              << rotErr(r1.transform, pr.truth) << " rad in " << r1.iterations << " it;  p2l err "
              << transErr(r2.transform, pr.truth) << " m / " << rotErr(r2.transform, pr.truth) << " rad in "
              << r2.iterations << " it\n";

    CHECK(transErr(r1.transform, pr.truth) < 0.05);
    CHECK(rotErr(r1.transform, pr.truth) < 0.02);
    CHECK(r2.converged);
    CHECK(transErr(r2.transform, pr.truth) < (noise > 0 ? 0.01 : 0.002));
    CHECK(rotErr(r2.transform, pr.truth) < (noise > 0 ? 0.003 : 0.001));
    CHECK(r2.iterations <= r1.iterations);
    CHECK(r2.rmse < 3 * noise + 1e-3);
  }
}

void testInitialGuessAndRandomPoses() {
  const SegmentMap room = SegmentMap::officeRoom();
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> ux(3.0, 5.0), uy(2.0, 4.0), ut(-3.0, 3.0), dp(-0.25, 0.25),
      da(-0.15, 0.15);
  int ok = 0;
  const int trials = 30;
  for (int i = 0; i < trials; ++i) {
    const SE2 a(ux(rng), uy(rng), ut(rng));
    const SE2 b = a * SE2(dp(rng), dp(rng), da(rng));
    const Pair pr = makePair(room, a, b, 0.01, 100 + i);
    IcpParams p;
    p.max_iterations = 100;
    Icp2D icp(p);
    icp.setTarget(voxelDownsample(pr.target, 0.05));
    const IcpResult r = icp.align(voxelDownsample(pr.source, 0.05));
    if (r.converged && transErr(r.transform, pr.truth) < 0.02 && rotErr(r.transform, pr.truth) < 0.01)
      ++ok;
    else
      std::cout << "  trial " << i << " a=" << a.vector().transpose() << " truth=" << pr.truth.vector().transpose()
                << " est=" << r.transform.vector().transpose() << " conv=" << r.converged << " it=" << r.iterations
                << " n=" << r.num_correspondences << "\n";
  }
  std::cout << "random trials: " << ok << "/" << trials << " within 2 cm / 0.01 rad\n";
  CHECK(ok >= trials - 1);

  // A good initial guess helps for a large displacement.
  const SE2 a(4.0, 3.0, 0.0), b(4.9, 3.6, 0.6);
  const Pair pr = makePair(room, a, b, 0.0, 9);
  Icp2D icp;
  icp.setTarget(pr.target);
  const IcpResult guided = icp.align(pr.source, pr.truth * SE2(0.05, -0.05, 0.03));
  CHECK(guided.converged);
  CHECK(transErr(guided.transform, pr.truth) < 0.005);
}

void testRobustKernel() {
  // Add clutter to the source that does not exist in the target.
  const SegmentMap room = SegmentMap::officeRoom();
  const Pair pr = makePair(room, SE2(4, 3, 0.1), SE2(4.2, 3.1, 0.15), 0.005, 21);
  PointCloud2 src = pr.source;
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-0.4, 0.4);
  for (int i = 0; i < 80; ++i) src.emplace_back(1.0 + u(rng), 0.5 + u(rng));  // a "person"
  IcpParams p;
  p.max_correspondence_distance = 0.5;
  p.huber_delta = 0.05;
  Icp2D icp(p);
  icp.setTarget(pr.target);
  const IcpResult r = icp.align(src);
  CHECK(r.converged);
  CHECK(transErr(r.transform, pr.truth) < 0.01);
  CHECK(rotErr(r.transform, pr.truth) < 0.005);
}

void testCorridorDegeneracy() {
  // In a featureless corridor translation along x is unobservable: the
  // Hessian must show it.
  const SegmentMap corr = SegmentMap::corridor(40.0, 2.0);
  LidarConfig cfg;
  cfg.range_max = 6.0;
  const PointCloud2 t = scanToPoints(simulateScan(corr, SE2(20, 1, 0), cfg));
  const PointCloud2 s = scanToPoints(simulateScan(corr, SE2(20.3, 1.05, 0.02), cfg));
  Icp2D icp;
  icp.setTarget(t);
  const IcpResult r = icp.align(s);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(r.hessian);
  const Eigen::Vector3d ev = es.eigenvalues();
  CHECK(ev(0) < 1e-6 * ev(2));
  // Weakest direction is (mostly) x.
  CHECK(std::abs(es.eigenvectors().col(0).x()) > 0.9);
  // Observable components are still recovered.
  CHECK(std::abs(r.transform.y() - SE2(20, 1, 0).between(SE2(20.3, 1.05, 0.02)).y()) < 0.01);
}

void testFailures() {
  Icp2D icp;
  CHECK(!icp.align({{0, 0}}).converged);  // no target
  icp.setTarget(scanToPoints(simulateScan(SegmentMap::officeRoom(), SE2(4, 3, 0), LidarConfig())));
  CHECK(!icp.align({}).converged);  // no source
  // Wildly wrong guess with a tight gate: not enough correspondences.
  IcpParams p;
  p.max_correspondence_distance = 0.05;
  icp.setParams(p);
  const IcpResult r = icp.align(icp.target(), SE2(30, 30, 0));
  CHECK(!r.converged);
  CHECK(r.num_correspondences < p.min_correspondences);
}

void testNormals() {
  // Normals of a rectangle's sides are axis-aligned.
  SegmentMap m;
  m.addRectangle(0, 0, 6, 4);
  const SE2 pose(3, 2, 0);
  const PointCloud2 pts = scanToPoints(simulateScan(m, pose, LidarConfig()), pose);
  Icp2D icp;
  icp.setTarget(pts);
  int checked = 0;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const Point2& p = pts[i];
    const Point2& n = icp.targetNormals()[i];
    const bool on_vertical = (std::abs(p.x()) < 1e-9 || std::abs(p.x() - 6) < 1e-9) && p.y() > 0.5 && p.y() < 3.5;
    if (on_vertical) {
      CHECK(std::abs(std::abs(n.x()) - 1.0) < 1e-6);
      ++checked;
    }
  }
  CHECK(checked > 20);
}

}  // namespace

int main() {
  testIdenticalPoints();
  testDifferentViewpoints();
  testInitialGuessAndRandomPoses();
  testRobustKernel();
  testCorridorDegeneracy();
  testFailures();
  testNormals();
  TEST_MAIN_END();
}
