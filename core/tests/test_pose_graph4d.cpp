#include <algorithm>
#include <iostream>
#include <random>
#include <sstream>

#include "mfslam/optimizer4d.hpp"
#include "mfslam/synthetic_graph.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

Eigen::Matrix4d homogeneous(const Pose4D& p) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.topLeftCorner<3, 3>() = p.rotation();
  T.topRightCorner<3, 1>() = p.translation();
  return T;
}

void testPoseAlgebra() {
  const Pose4D a(1.0, 2.0, 0.5, 0.7), b(-0.4, 0.3, 2.8, -2.9), c(3.0, -1.0, -1.0, 1.2);
  CHECK((a * a.inverse()).isApprox(Pose4D()));
  CHECK(((a * b) * c).isApprox(a * (b * c)));
  // Matches 4x4 homogeneous transforms.
  const Eigen::Matrix4d m = homogeneous(a) * homogeneous(b);
  const Pose4D ab = a * b;
  CHECK((homogeneous(ab) - m).norm() < 1e-12);
  const Eigen::Vector3d p(0.3, -0.2, 1.0);
  CHECK(((a * p) - (m.topLeftCorner<3, 3>() * Eigen::Vector3d::Zero() + homogeneous(a).topLeftCorner<3, 3>() * p +
                    a.translation()))
            .norm() < 1e-12);
  CHECK((a * a.between(b)).isApprox(b));
  // Planar projection commutes with composition.
  CHECK((a * b).planar().isApprox(a.planar() * b.planar()));
  CHECK(Pose4D(SE2(1, 2, 0.3), 4.0).isApprox(Pose4D(1, 2, 4, 0.3)));
}

void testJacobians() {
  std::mt19937 rng(8);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  const double h = 1e-6;
  auto add = [](const Pose4D& x, const Eigen::Vector4d& d) {
    return Pose4D(x.x() + d(0), x.y() + d(1), x.z() + d(2), x.yaw() + d(3));
  };
  for (int t = 0; t < 50; ++t) {
    const Pose4D xi(u(rng), u(rng), u(rng), u(rng)), xj(u(rng), u(rng), u(rng), u(rng)),
        z(0.3 * u(rng), 0.3 * u(rng), u(rng), u(rng));
    const EdgeLinearization4D lin = linearizeEdge4D(xi, xj, z);
    CHECK((lin.error - edgeError4D(xi, xj, z)).norm() < 1e-15);
    for (int k = 0; k < 4; ++k) {
      Eigen::Vector4d d = Eigen::Vector4d::Zero();
      d(k) = h;
      Eigen::Vector4d ni = edgeError4D(add(xi, d), xj, z) - edgeError4D(add(xi, -d), xj, z);
      Eigen::Vector4d nj = edgeError4D(xi, add(xj, d), z) - edgeError4D(xi, add(xj, -d), z);
      ni(3) = wrapAngle(ni(3));
      nj(3) = wrapAngle(nj(3));
      CHECK((ni / (2 * h) - lin.J_from.col(k)).norm() < 1e-6);
      CHECK((nj / (2 * h) - lin.J_to.col(k)).norm() < 1e-6);
    }
  }
  // Zero at the truth.
  const Pose4D a(1, 2, 3, 0.4), b(-1, 0, 6, 2.0);
  CHECK(edgeError4D(a, b, a.between(b)).norm() < 1e-12);
}

void testGraphIoAndSubgraph() {
  PoseGraph4D g;
  g.addNode(0, Pose4D(), true, 0);
  g.addNode(1, Pose4D(1, 0, 0, 0), false, 0);
  g.addNode(2, Pose4D(1, 0, 1.5, 0), false, -1);
  g.addNode(3, Pose4D(1, 0, 3, 0), false, 1);
  g.addNode(4, Pose4D(2, 0, 3, 0.5), false, 1);
  Matrix4d info = information4D(0.1, 0.05, 0.02);
  info(0, 3) = info(3, 0) = 3.0;  // off-diagonal terms must survive I/O
  g.addEdge(0, 1, Pose4D(1, 0, 0, 0), info);
  g.addEdge(1, 2, Pose4D(0, 0, 1.5, 0), info);
  g.addEdge(2, 3, Pose4D(0, 0, 1.5, 0), info);
  g.addEdge(3, 4, Pose4D(1, 0.1, 0, 0.5), info);
  g.addEdge(0, 3, Pose4D(1, 0, 3, 0), info, EdgeType::InterFloor);

  std::stringstream ss;
  g.save(ss);
  PoseGraph4D h;
  std::string err;
  CHECK(h.load(ss, &err));
  CHECK(h.numNodes() == 5 && h.numEdges() == 5);
  CHECK(h.node(0).fixed && h.node(2).floor == -1 && h.node(4).floor == 1);
  CHECK(h.edges()[4].type == EdgeType::InterFloor);
  CHECK((h.edges()[0].information - info).norm() < 1e-9);
  CHECK_NEAR(h.chi2(), g.chi2(), 1e-9);

  const PoseGraph2D f1 = g.floorSubgraph(1);
  CHECK(f1.numNodes() == 2 && f1.numEdges() == 1);
  CHECK(f1.node(4).pose.isApprox(SE2(2, 0, 0.5)));
  CHECK_NEAR(f1.edges()[0].information(0, 2), 3.0, 0);  // (x, yaw) term mapped
  CHECK(g.floorSubgraph(0).numEdges() == 1);

  std::istringstream bad("VERTEX_XYZYAW 0 0 0 0 0 0\nVERTEX_XYZYAW 1 0 0 0 0 0\nEDGE_XYZYAW 0 1 1 0 0 0 1 0 0 0 1 0 0 1 0 1 7\n");
  CHECK(!h.load(bad, &err));  // bad edge type
}

void testPlanarAgreesWith2D() {
  // A planar graph (all z = 0) must give the same answer as the 2D solver.
  SyntheticGraphConfig cfg;
  cfg.seed = 4;
  cfg.num_poses = 150;
  SyntheticGraph sg = makeSyntheticGraph(cfg);
  PoseGraph4D g4;
  for (const auto& n : sg.graph.nodes()) g4.addNode(n.id, Pose4D(n.pose, 0.0), n.fixed);
  for (const auto& e : sg.graph.edges()) {
    Matrix4d I = Matrix4d::Identity();
    const int map[3] = {0, 1, 3};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) I(map[r], map[c]) = e.information(r, c);
    g4.addEdge(e.from, e.to, Pose4D(e.measurement, 0.0), I, e.type);
  }
  const OptimizerResult r2 = optimize(sg.graph);
  const OptimizerResult r4 = optimize(g4);
  CHECK(r2.success && r4.success);
  CHECK_NEAR(r4.final_chi2, r2.final_chi2, 1e-6 * r2.final_chi2);
  for (const auto& n : sg.graph.nodes()) CHECK(g4.node(n.id).pose.planar().isApprox(n.pose, 1e-6));
}

void testMultiFloorOptimisation() {
  for (std::uint32_t seed : {1u, 2u}) {
    MultiFloorGraphConfig cfg;
    cfg.seed = seed;
    MultiFloorGraph mf = makeMultiFloorGraph(cfg);
    const double xyz_before = positionRmse(mf.graph, mf.truth), z_before = heightRmse(mf.graph, mf.truth);
    OptimizerParams p;
    const OptimizerResult r = optimize(mf.graph, p);
    const double xyz_after = positionRmse(mf.graph, mf.truth), z_after = heightRmse(mf.graph, mf.truth);
    std::cout << "multi-floor seed " << seed << ": " << mf.graph.numNodes() << " nodes, " << mf.num_loop_edges
              << " loops; RMSE " << xyz_before << " -> " << xyz_after << " m, z " << z_before << " -> " << z_after
              << " m, chi2 " << r.initial_chi2 << " -> " << r.final_chi2 << " in " << r.iterations << " it\n";
    CHECK(r.success && r.converged);
    CHECK(xyz_after < 0.2 * xyz_before);
    // Floors are tied together only by the short elevator odometry chains, so
    // their relative x, y, yaw stay uncertain (chi2 ends at the number of
    // degrees of freedom: this is estimation error, not a solver problem).
    // Inter-floor constraints (M3) are what should tighten this.
    CHECK(xyz_after < 0.35);
    const double dof = 4.0 * (mf.graph.numEdges() - (mf.graph.numNodes() - 1));
    CHECK(r.final_chi2 < 1.2 * dof && r.final_chi2 > 0.8 * dof);
    CHECK(z_after < 0.1);
    // Every node on a floor ends up near that floor's height.
    double worst = 0.0;
    for (std::size_t i = 0; i < mf.truth.size(); ++i)
      if (mf.floor[i] >= 0)
        worst = std::max(worst, std::abs(mf.graph.node(static_cast<int>(i)).pose.z() - mf.floor[i] * cfg.floor_height));
    CHECK(worst < 0.3);
    // Truth visits floors 0, 1, 2 and the elevator.
    CHECK(std::count(mf.floor.begin(), mf.floor.end(), -1) == 4 * cfg.elevator_steps - 4);
  }
}

}  // namespace

int main() {
  testPoseAlgebra();
  testJacobians();
  testGraphIoAndSubgraph();
  testPlanarAgreesWith2D();
  testMultiFloorOptimisation();
  TEST_MAIN_END();
}
