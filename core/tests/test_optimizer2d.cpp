#include <algorithm>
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

void testKernels() {
  for (RobustKernel k : {RobustKernel::None, RobustKernel::Huber, RobustKernel::Cauchy}) {
    const double d = 1.5;
    CHECK_NEAR(robustCost(k, d, 0.0), 0.0, 1e-15);
    CHECK_NEAR(robustWeight(k, d, 0.0), 1.0, 1e-15);
    for (double s : {0.1, 1.0, 2.25, 3.0, 10.0, 1000.0}) {
      // weight = d rho / d s
      const double h = 1e-6 * s;
      const double num = (robustCost(k, d, s + h) - robustCost(k, d, s - h)) / (2 * h);
      CHECK_NEAR(robustWeight(k, d, s), num, 1e-6);
      CHECK(robustCost(k, d, s) <= s + 1e-12);  // kernels never exceed the quadratic
    }
  }
  // Huber is quadratic inside the threshold.
  CHECK_NEAR(robustCost(RobustKernel::Huber, 2.0, 3.0), 3.0, 0);
  // Cauchy downweights big errors much more than Huber.
  CHECK(robustWeight(RobustKernel::Cauchy, 1.0, 100.0) < robustWeight(RobustKernel::Huber, 1.0, 100.0));
}

void testLmMatchesGn() {
  SyntheticGraphConfig cfg;
  cfg.seed = 7;
  SyntheticGraph a = makeSyntheticGraph(cfg);
  SyntheticGraph b = makeSyntheticGraph(cfg);
  const OptimizerResult rg = optimizeGaussNewton(a.graph);
  OptimizerParams p;
  p.method = OptimizerMethod::LevenbergMarquardt;
  const OptimizerResult rl = optimize(b.graph, p);
  std::cout << "GN chi2 " << rg.final_chi2 << " (" << rg.iterations << " it), LM chi2 " << rl.final_chi2 << " ("
            << rl.iterations << " it)\n";
  CHECK(rl.success && rl.converged);
  CHECK_NEAR(rl.final_chi2, rg.final_chi2, 1e-6 * rg.final_chi2);
  for (std::size_t i = 0; i < a.truth.size(); ++i)
    CHECK(a.graph.nodes()[i].pose.isApprox(b.graph.nodes()[i].pose, 1e-5));
}

void testLmPoorInitialisation() {
  // Large heading noise makes dead reckoning very wrong; LM must still reach
  // a good solution and never increase the cost.
  SyntheticGraphConfig cfg;
  cfg.seed = 11;
  cfg.odom_sigma_theta = 0.05;
  SyntheticGraph sg = makeSyntheticGraph(cfg);
  const double before = positionRmse(sg.graph, sg.truth);
  OptimizerParams p;
  p.max_iterations = 100;
  const OptimizerResult r = optimize(sg.graph, p);
  const double after = positionRmse(sg.graph, sg.truth);
  std::cout << "poor init: RMSE " << before << " -> " << after << ", chi2 " << r.initial_chi2 << " -> "
            << r.final_chi2 << " in " << r.iterations << " it\n";
  CHECK(r.success);
  CHECK(r.final_cost <= r.initial_cost);
  CHECK(after < 0.25);
}

void testOutliers() {
  SyntheticGraphConfig cfg;
  cfg.seed = 5;
  cfg.num_outlier_loops = 20;
  const SyntheticGraph base = makeSyntheticGraph(cfg);
  CHECK(base.outlier_edges.size() == 20);

  SyntheticGraph plain = base;
  OptimizerParams p;
  const OptimizerResult r0 = optimize(plain.graph, p);
  const double err_plain = positionRmse(plain.graph, plain.truth);

  double err_robust[2];
  int i = 0;
  for (RobustKernel k : {RobustKernel::Huber, RobustKernel::Cauchy}) {
    SyntheticGraph rob = base;
    p.kernel = k;
    p.kernel_width = 3.0;  // ~3 sigma in Mahalanobis distance
    p.max_iterations = 100;
    const OptimizerResult r = optimize(rob.graph, p);
    CHECK(r.success);
    err_robust[i] = positionRmse(rob.graph, rob.truth);
    if (k == RobustKernel::Cauchy) {
      // Outliers end up with tiny weights, inliers keep large ones.
      const auto w = edgeWeights(rob.graph, p);
      double max_out = 0.0;
      for (std::size_t e : rob.outlier_edges) max_out = std::max(max_out, w[e]);
      int low_inliers = 0;
      for (std::size_t e = 0; e < w.size(); ++e)
        if (std::find(rob.outlier_edges.begin(), rob.outlier_edges.end(), e) == rob.outlier_edges.end() &&
            w[e] < 0.1)
          ++low_inliers;
      std::cout << "Cauchy: max outlier weight " << max_out << ", inliers with weight < 0.1: " << low_inliers << "\n";
      CHECK(max_out < 0.01);
      CHECK(low_inliers <= 2);
    }
    ++i;
  }
  std::cout << "outliers: RMSE none " << err_plain << " (chi2 " << r0.final_chi2 << "), Huber " << err_robust[0]
            << ", Cauchy " << err_robust[1] << "\n";
  CHECK(err_plain > 0.3);
  CHECK(err_robust[1] < 0.15);
  CHECK(err_robust[1] < 0.3 * err_plain);
}

}  // namespace

int main() {
  testSyntheticGraph();
  testTwoNodes();
  testGaugeWithoutFixedNode();
  testSyntheticOptimisation();
  testDisconnectedFails();
  testKernels();
  testLmMatchesGn();
  testLmPoorInitialisation();
  testOutliers();
  TEST_MAIN_END();
}
