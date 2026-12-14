#include "mfslam/optimizer2d.hpp"

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace mfslam {

namespace {

using SpMat = Eigen::SparseMatrix<double>;

/// Maps node positions (index in graph.nodes()) to variable blocks; -1 for
/// fixed nodes.
struct VariableLayout {
  std::vector<int> block;  // per node index
  int num_vars = 0;        // number of free nodes

  explicit VariableLayout(const PoseGraph2D& g) : block(g.numNodes(), -1) {
    bool any_fixed = false;
    for (const auto& n : g.nodes()) any_fixed = any_fixed || n.fixed;
    for (std::size_t i = 0; i < g.numNodes(); ++i) {
      if (g.nodes()[i].fixed || (!any_fixed && i == 0)) continue;
      block[i] = num_vars++;
    }
  }
};

/// Linear system for one Gauss-Newton step.
class NormalEquations {
 public:
  NormalEquations(const PoseGraph2D& g, const VariableLayout& layout) : g_(g), layout_(layout) {
    const int n = 3 * layout.num_vars;
    H_.resize(n, n);
    b_.resize(n);
    // Pattern: diagonal blocks for every variable plus off-diagonal blocks for
    // every edge between two free nodes.
    std::vector<Eigen::Triplet<double>> trip;
    trip.reserve(9 * (layout.num_vars + 2 * g.numEdges()));
    auto addBlock = [&](int bi, int bj) {
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) trip.emplace_back(3 * bi + r, 3 * bj + c, 0.0);
    };
    for (int v = 0; v < layout.num_vars; ++v) addBlock(v, v);
    for (const auto& e : g.edges()) {
      const int bi = layout.block[g.indexOf(e.from)], bj = layout.block[g.indexOf(e.to)];
      if (bi >= 0 && bj >= 0) {
        addBlock(bi, bj);
        addBlock(bj, bi);
      }
    }
    H_.setFromTriplets(trip.begin(), trip.end());
    H_.makeCompressed();
  }

  /// Fills H and b at the current poses; returns the cost sum e^T Omega e.
  double build() {
    for (int k = 0; k < H_.outerSize(); ++k)
      for (SpMat::InnerIterator it(H_, k); it; ++it) it.valueRef() = 0.0;
    b_.setZero();
    double chi2 = 0.0;
    for (const auto& e : g_.edges()) {
      const std::size_t ni = g_.indexOf(e.from), nj = g_.indexOf(e.to);
      const EdgeLinearization lin = linearizeEdge(g_.nodes()[ni].pose, g_.nodes()[nj].pose, e.measurement);
      const Eigen::Vector3d Oe = e.information * lin.error;
      chi2 += lin.error.dot(Oe);
      const int bi = layout_.block[ni], bj = layout_.block[nj];
      const Eigen::Matrix<double, 3, 3> JiT_O = lin.J_from.transpose() * e.information;
      const Eigen::Matrix<double, 3, 3> JjT_O = lin.J_to.transpose() * e.information;
      if (bi >= 0) {
        addTo(bi, bi, JiT_O * lin.J_from);
        b_.segment<3>(3 * bi) += lin.J_from.transpose() * Oe;
      }
      if (bj >= 0) {
        addTo(bj, bj, JjT_O * lin.J_to);
        b_.segment<3>(3 * bj) += lin.J_to.transpose() * Oe;
      }
      if (bi >= 0 && bj >= 0) {
        const Eigen::Matrix3d Hij = JiT_O * lin.J_to;
        addTo(bi, bj, Hij);
        addTo(bj, bi, Hij.transpose());
      }
    }
    return chi2;
  }

  SpMat& H() { return H_; }
  const Eigen::VectorXd& b() const { return b_; }

 private:
  void addTo(int bi, int bj, const Eigen::Matrix3d& block) {
    for (int c = 0; c < 3; ++c)
      for (int r = 0; r < 3; ++r) H_.coeffRef(3 * bi + r, 3 * bj + c) += block(r, c);
  }

  const PoseGraph2D& g_;
  const VariableLayout& layout_;
  SpMat H_;
  Eigen::VectorXd b_;
};

void applyUpdate(PoseGraph2D& g, const VariableLayout& layout, const Eigen::VectorXd& dx) {
  for (std::size_t i = 0; i < g.numNodes(); ++i) {
    const int b = layout.block[i];
    if (b < 0) continue;
    SE2& p = g.nodes()[i].pose;
    p = SE2(p.x() + dx(3 * b), p.y() + dx(3 * b + 1), p.theta() + dx(3 * b + 2));
  }
}

}  // namespace

OptimizerResult optimizeGaussNewton(PoseGraph2D& graph, const OptimizerParams& params) {
  OptimizerResult res;
  res.initial_chi2 = res.final_chi2 = graph.chi2();
  const VariableLayout layout(graph);
  if (layout.num_vars == 0 || graph.numEdges() == 0) {
    res.success = res.converged = true;
    res.message = "nothing to optimise";
    return res;
  }

  NormalEquations ne(graph, layout);
  Eigen::SimplicialLDLT<SpMat> solver;
  bool analysed = false;
  double chi2 = ne.build();

  for (int it = 0; it < params.max_iterations; ++it) {
    if (!analysed) {
      solver.analyzePattern(ne.H());
      analysed = true;
    }
    solver.factorize(ne.H());
    if (solver.info() != Eigen::Success) {
      res.message = "factorisation failed (is every node constrained?)";
      res.final_chi2 = chi2;
      return res;
    }
    const Eigen::VectorXd dx = solver.solve(-ne.b());
    applyUpdate(graph, layout, dx);
    const double new_chi2 = ne.build();
    res.iterations = it + 1;
    if (params.verbose)
      std::cerr << "GN it " << res.iterations << " chi2 " << new_chi2 << " |dx|max " << dx.cwiseAbs().maxCoeff()
                << "\n";
    const double rel = (chi2 - new_chi2) / std::max(chi2, 1e-300);
    chi2 = new_chi2;
    if (dx.cwiseAbs().maxCoeff() < params.step_tolerance || std::abs(rel) < params.relative_tolerance) {
      res.converged = true;
      break;
    }
  }
  res.success = true;
  res.final_chi2 = chi2;
  res.message = res.converged ? "converged" : "max iterations";
  return res;
}

}  // namespace mfslam
