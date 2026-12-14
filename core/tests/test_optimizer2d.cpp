#include <iostream>

#include "mfslam/optimizer2d.hpp"
#include "mfslam/synthetic_graph.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

void testSyntheticGraph() {
  SyntheticGraphConfig cfg;
  cfg.seed = 3;
  const SyntheticGraph sg = makeSyntheticGraph(cfg);
  CHECK(sg.truth.size() == 300);
  CHECK(sg.graph.numNodes() == 300);
  std::size_t loops = 0;
  for (const auto& e : sg.graph.edges()) loops += e.type == EdgeType::Loop ? 1 : 0;
  CHECK(sg.graph.numEdges() == 299 + loops);
  CHECK(loops > 50);  // a 11x11 grid walk revisits a lot
  // Truth stays on the grid and inside bounds.
  for (const auto& p : sg.truth) CHECK(std::abs(p.x()) <= 5.0 + 1e-9 && std::abs(p.y()) <= 5.0 + 1e-9);
  // Dead reckoning drifts.
  CHECK(positionRmse(sg.graph, sg.truth) > 0.3);
}

void testTwoNodes() {
  // One free node, one edge: GN solves it in one step.
  PoseGraph2D g;
  g.addNode(0, SE2(1, 1, 0.5), true);
  g.addNode(1, SE2(0, 0, 0));
  const SE2 z(2.0, -1.0, 0.7);
  g.addEdge(0, 1, z);
  const OptimizerResult r = optimizeGaussNewton(g);
  CHECK(r.success && r.converged);
  CHECK(g.node(1).pose.isApprox(SE2(1, 1, 0.5) * z, 1e-9));
  CHECK(r.final_chi2 < 1e-18);
}

void testGaugeWithoutFixedNode() {
  PoseGraph2D g;
  g.addNode(0, SE2(0.3, 0.2, 0.1));
  g.addNode(1, SE2(1, 0, 0));
  g.addNode(2, SE2(2, 1, 1));
  g.addEdge(0, 1, SE2(1, 0, 0));
  g.addEdge(1, 2, SE2(1, 0, 1.57));
  g.addEdge(0, 2, SE2(2, 0, 1.57));
  const OptimizerResult r = optimizeGaussNewton(g);
  CHECK(r.success);
  CHECK(g.node(0).pose.isApprox(SE2(0.3, 0.2, 0.1), 0));  // held constant
  CHECK(r.final_chi2 < r.initial_chi2);
}

void testSyntheticOptimisation() {
  for (std::uint32_t seed : {1u, 2u, 3u}) {
    SyntheticGraphConfig cfg;
    cfg.seed = seed;
    SyntheticGraph sg = makeSyntheticGraph(cfg);
    const double before = positionRmse(sg.graph, sg.truth);
    const OptimizerResult r = optimizeGaussNewton(sg.graph);
    const double after = positionRmse(sg.graph, sg.truth);
    std::cout << "seed " << seed << ": chi2 " << r.initial_chi2 << " -> " << r.final_chi2 << " in " << r.iterations
              << " it, position RMSE " << before << " -> " << after << " m\n";
    CHECK(r.success && r.converged);
    CHECK(after < 0.15);
    CHECK(after < 0.2 * before);
    // At the optimum chi2 should be about the number of degrees of freedom.
    const double dof = 3.0 * (sg.graph.numEdges() - (sg.graph.numNodes() - 1));
    CHECK(r.final_chi2 < 2.0 * dof);
    CHECK(r.final_chi2 > 0.3 * dof);
  }
}

void testDisconnectedFails() {
  PoseGraph2D g;
  g.addNode(0, SE2(), true);
  g.addNode(1, SE2(1, 0, 0));
  g.addNode(2, SE2(5, 0, 0));  // no edge touches node 2
  g.addEdge(0, 1, SE2(1, 0, 0));
  const OptimizerResult r = optimizeGaussNewton(g);
  CHECK(!r.success);
  CHECK(!r.message.empty());
}

}  // namespace

int main() {
  testSyntheticGraph();
  testTwoNodes();
  testGaugeWithoutFixedNode();
  testSyntheticOptimisation();
  testDisconnectedFails();
  TEST_MAIN_END();
}
