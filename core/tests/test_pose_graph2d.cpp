#include <random>
#include <sstream>
#include <stdexcept>

#include "mfslam/pose_graph2d.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {
constexpr double kHalfPi = 1.5707963267948966;

void testErrorAtTruth() {
  const SE2 xi(1.0, 2.0, 0.4), xj(2.5, 1.0, -2.8);
  const SE2 z = xi.between(xj);
  CHECK(edgeError(xi, xj, z).norm() < 1e-12);
  // Error is invariant to a common rigid transform of both nodes.
  const SE2 g(-3.0, 0.5, 1.9);
  const SE2 z2 = z * SE2(0.1, -0.05, 0.02);
  CHECK((edgeError(xi, xj, z2) - edgeError(g * xi, g * xj, z2)).norm() < 1e-12);
}

void testJacobiansNumerically() {
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  const double h = 1e-6;
  for (int t = 0; t < 50; ++t) {
    const SE2 xi(u(rng), u(rng), u(rng)), xj(u(rng), u(rng), u(rng)), z(u(rng) * 0.3, u(rng) * 0.3, u(rng));
    const EdgeLinearization lin = linearizeEdge(xi, xj, z);
    for (int k = 0; k < 3; ++k) {
      Eigen::Vector3d d = Eigen::Vector3d::Zero();
      d(k) = h;
      auto add = [](const SE2& x, const Eigen::Vector3d& v) { return SE2(x.x() + v(0), x.y() + v(1), x.theta() + v(2)); };
      Eigen::Vector3d ni = edgeError(add(xi, d), xj, z) - edgeError(add(xi, -d), xj, z);
      Eigen::Vector3d nj = edgeError(xi, add(xj, d), z) - edgeError(xi, add(xj, -d), z);
      ni(2) = wrapAngle(ni(2));
      nj(2) = wrapAngle(nj(2));
      CHECK((ni / (2 * h) - lin.J_from.col(k)).norm() < 1e-6);
      CHECK((nj / (2 * h) - lin.J_to.col(k)).norm() < 1e-6);
    }
  }
}

void testGraphBasics() {
  PoseGraph2D g;
  g.addNode(0, SE2(), true);
  g.addNode(1, SE2(1, 0, 0));
  g.addNode(5, SE2(2, 0, 0));
  g.addEdge(0, 1, SE2(1, 0, 0));
  g.addEdge(1, 5, SE2(1, 0.1, 0), Eigen::Matrix3d::Identity() * 100.0);
  CHECK(g.numNodes() == 3 && g.numEdges() == 2);
  CHECK(g.node(0).fixed && !g.node(5).fixed);
  CHECK(g.indexOf(5) == 2);
  // Edge 1->5: predicted (1,0,0), measured (1,0.1,0): e_t = (0,-0.1).
  CHECK_NEAR(g.chi2(), 100.0 * 0.01, 1e-12);

  bool threw = false;
  try {
    g.addNode(1, SE2());
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
  threw = false;
  try {
    g.addEdge(0, 7, SE2());
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
  threw = false;
  try {
    Eigen::Matrix3d bad = Eigen::Matrix3d::Identity();
    bad(2, 2) = -1;
    g.addEdge(0, 5, SE2(), bad);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}

void testG2oRoundTrip() {
  const std::string text =
      "# comment\n"
      "VERTEX_SE2 0 0 0 0\n"
      "VERTEX_SE2 1 1.0 0.0 0.1\n"
      "VERTEX_SE2 2 2.0 0.2 0.2\n"
      "FIX 0\n"
      "EDGE_SE2 0 1 1.0 0 0.1 500 0 0 500 0 5000\n"
      "EDGE_SE2 1 2 1.0 0.1 0.1 500 1 0 400 0 3000\n"
      "EDGE_SE2 0 2 2.0 0.2 0.2 50 0 0 50 0 500\n"
      "SOMETHING_ELSE 1 2 3\n";
  std::istringstream in(text);
  PoseGraph2D g;
  std::string err;
  CHECK(g.loadG2o(in, &err));
  CHECK(g.numNodes() == 3 && g.numEdges() == 3);
  CHECK(g.node(0).fixed);
  CHECK(g.edges()[0].type == EdgeType::Odometry);
  CHECK(g.edges()[2].type == EdgeType::Loop);
  CHECK_NEAR(g.edges()[1].information(0, 1), 1.0, 0);
  CHECK_NEAR(g.edges()[1].information(1, 0), 1.0, 0);

  std::stringstream ss;
  g.saveG2o(ss);
  PoseGraph2D g2;
  CHECK(g2.loadG2o(ss));
  CHECK(g2.numNodes() == 3 && g2.numEdges() == 3);
  CHECK(g2.node(0).fixed);
  CHECK_NEAR(g2.chi2(), g.chi2(), 1e-9);
  CHECK(g2.node(2).pose.isApprox(g.node(2).pose, 1e-15));

  std::istringstream bad("VERTEX_SE2 0 0 0\n");
  CHECK(!g.loadG2o(bad, &err));
  CHECK(!err.empty());
  std::istringstream bad_info("VERTEX_SE2 0 0 0 0\nVERTEX_SE2 1 0 0 0\nEDGE_SE2 0 1 1 0 0 1 0 0 1 0 -1\n");
  CHECK(!g.loadG2o(bad_info, &err));
  CHECK(err.find("line 3") == 0);
}

void testG2oWithoutVertices() {
  // Edge-only file: nodes are initialised by chaining odometry, then loops.
  const std::string text =
      "EDGE_SE2 1 2 1.0 0 1.5707963267948966 1 0 0 1 0 1\n"
      "EDGE_SE2 2 3 1.0 0 0 1 0 0 1 0 1\n"
      "EDGE_SE2 7 3 0.5 0.5 0 1 0 0 1 0 1\n"  // 7 only reachable via a loop edge
      "EDGE_SE2 1 3 1.0 1.0 1.5707963267948966 1 0 0 1 0 1\n";
  std::istringstream in(text);
  PoseGraph2D g;
  std::string err;
  CHECK(g.loadG2o(in, &err));
  CHECK(g.numNodes() == 4 && g.numEdges() == 4);
  CHECK(g.node(1).pose.isApprox(SE2()));
  CHECK(g.node(3).pose.isApprox(SE2(1.0, 1.0, kHalfPi), 1e-12));
  CHECK(g.node(7).pose.isApprox(SE2(1.0, 1.0, kHalfPi) * SE2(0.5, 0.5, 0).inverse(), 1e-12));
  CHECK(g.nodes()[0].id == 1 && g.nodes()[3].id == 7);  // sorted by id
  CHECK(g.chi2() < 1e-20);

  // A vertex present for one component; the other component is unreachable.
  std::istringstream split("VERTEX_SE2 0 0 0 0\nEDGE_SE2 0 1 1 0 0 1 0 0 1 0 1\nEDGE_SE2 5 6 1 0 0 1 0 0 1 0 1\n");
  CHECK(!g.loadG2o(split, &err));
}

}  // namespace

int main() {
  testErrorAtTruth();
  testJacobiansNumerically();
  testGraphBasics();
  testG2oRoundTrip();
  testG2oWithoutVertices();
  TEST_MAIN_END();
}
