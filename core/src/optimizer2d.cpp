#include "mfslam/optimizer2d.hpp"

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace mfslam {

double robustCost(RobustKernel k, double d, double s) {
  switch (k) {
    case RobustKernel::Huber: {
      const double d2 = d * d;
      return s <= d2 ? s : 2.0 * d * std::sqrt(s) - d2;
    }
    case RobustKernel::Cauchy: {
      const double d2 = d * d;
      return d2 * std::log1p(s / d2);
    }
    case RobustKernel::None:
    default:
      return s;
  }
}

double robustWeight(RobustKernel k, double d, double s) {
  switch (k) {
    case RobustKernel::Huber:
      return s <= d * d ? 1.0 : d / std::sqrt(s);
    case RobustKernel::Cauchy:
      return 1.0 / (1.0 + s / (d * d));
    case RobustKernel::None:
    default:
      return 1.0;
  }
}

namespace {

using SpMat = Eigen::SparseMatrix<double>;

RobustKernel kernelFor(const PoseEdge& e, const OptimizerParams& p) {
  if (p.kernel_on_loops_only && e.type != EdgeType::Loop) return RobustKernel::None;
  return p.kernel;
}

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

struct Costs {
  double chi2 = 0.0;
  double robust = 0.0;
};

Costs evaluate(const PoseGraph2D& g, const OptimizerParams& p) {
  Costs c;
  for (const auto& e : g.edges()) {
    const Eigen::Vector3d r = g.edgeError(e);
    const double s = r.dot(e.information * r);
    c.chi2 += s;
    c.robust += robustCost(kernelFor(e, p), p.kernel_width, s);
  }
  return c;
}

/// Linear system for one step.
class NormalEquations {
 public:
  NormalEquations(const PoseGraph2D& g, const VariableLayout& layout, const OptimizerParams& p)
      : g_(g), layout_(layout), p_(p) {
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
    diag_.resize(n);
  }

  /// Fills H and b at the current poses; returns the costs there.
  Costs build() {
    std::fill(H_.valuePtr(), H_.valuePtr() + H_.nonZeros(), 0.0);
    b_.setZero();
    Costs costs;
    for (const auto& e : g_.edges()) {
      const std::size_t ni = g_.indexOf(e.from), nj = g_.indexOf(e.to);
      const EdgeLinearization lin = linearizeEdge(g_.nodes()[ni].pose, g_.nodes()[nj].pose, e.measurement);
      const Eigen::Vector3d Oe = e.information * lin.error;
      const double s = lin.error.dot(Oe);
      const RobustKernel k = kernelFor(e, p_);
      costs.chi2 += s;
      costs.robust += robustCost(k, p_.kernel_width, s);
      const double w = robustWeight(k, p_.kernel_width, s);
      const Eigen::Matrix3d wO = w * e.information;
      const Eigen::Vector3d wOe = w * Oe;

      const int bi = layout_.block[ni], bj = layout_.block[nj];
      if (bi >= 0) {
        addTo(bi, bi, lin.J_from.transpose() * wO * lin.J_from);
        b_.segment<3>(3 * bi) += lin.J_from.transpose() * wOe;
      }
      if (bj >= 0) {
        addTo(bj, bj, lin.J_to.transpose() * wO * lin.J_to);
        b_.segment<3>(3 * bj) += lin.J_to.transpose() * wOe;
      }
      if (bi >= 0 && bj >= 0) {
        const Eigen::Matrix3d Hij = lin.J_from.transpose() * wO * lin.J_to;
        addTo(bi, bj, Hij);
        addTo(bj, bi, Hij.transpose());
      }
    }
    diag_ = H_.diagonal();
    return costs;
  }

  /// Replaces the diagonal by diag(H) * (1 + lambda). Call with 0 to restore.
  void setDamping(double lambda) {
    for (int i = 0; i < H_.rows(); ++i) H_.coeffRef(i, i) = diag_(i) * (1.0 + lambda);
  }

  SpMat& H() { return H_; }
  const Eigen::VectorXd& b() const { return b_; }
  const Eigen::VectorXd& diag() const { return diag_; }

 private:
  void addTo(int bi, int bj, const Eigen::Matrix3d& block) {
    for (int c = 0; c < 3; ++c)
      for (int r = 0; r < 3; ++r) H_.coeffRef(3 * bi + r, 3 * bj + c) += block(r, c);
  }

  const PoseGraph2D& g_;
  const VariableLayout& layout_;
  const OptimizerParams& p_;
  SpMat H_;
  Eigen::VectorXd b_, diag_;
};

std::vector<SE2> savePoses(const PoseGraph2D& g) {
  std::vector<SE2> out;
  out.reserve(g.numNodes());
  for (const auto& n : g.nodes()) out.push_back(n.pose);
  return out;
}

void restorePoses(PoseGraph2D& g, const std::vector<SE2>& poses) {
  for (std::size_t i = 0; i < poses.size(); ++i) g.nodes()[i].pose = poses[i];
}

void applyUpdate(PoseGraph2D& g, const VariableLayout& layout, const Eigen::VectorXd& dx) {
  for (std::size_t i = 0; i < g.numNodes(); ++i) {
    const int b = layout.block[i];
    if (b < 0) continue;
    SE2& p = g.nodes()[i].pose;
    p = SE2(p.x() + dx(3 * b), p.y() + dx(3 * b + 1), p.theta() + dx(3 * b + 2));
  }
}

}  // namespace

OptimizerResult optimize(PoseGraph2D& graph, const OptimizerParams& params) {
  OptimizerResult res;
  const Costs c0 = evaluate(graph, params);
  res.initial_chi2 = res.final_chi2 = c0.chi2;
  res.initial_cost = res.final_cost = c0.robust;
  const VariableLayout layout(graph);
  if (layout.num_vars == 0 || graph.numEdges() == 0) {
    res.success = res.converged = true;
    res.message = "nothing to optimise";
    return res;
  }

  const bool lm = params.method == OptimizerMethod::LevenbergMarquardt;
  NormalEquations ne(graph, layout, params);
  Eigen::SimplicialLDLT<SpMat> solver;
  solver.analyzePattern(ne.H());

  Costs cur = ne.build();
  double lambda = params.lm_initial_lambda, nu = 2.0;

  for (int it = 0; it < params.max_iterations; ++it) {
    res.iterations = it + 1;
    if (lm) ne.setDamping(lambda);
    solver.factorize(ne.H());
    if (solver.info() != Eigen::Success) {
      if (lm && lambda < params.lm_max_lambda) {  // more damping may help
        lambda *= nu;
        nu *= 2.0;
        continue;
      }
      res.message = "factorisation failed (is every node constrained?)";
      res.final_chi2 = cur.chi2;
      res.final_cost = cur.robust;
      return res;
    }
    const Eigen::VectorXd dx = solver.solve(-ne.b());
    const double step = dx.cwiseAbs().maxCoeff();

    if (!lm) {
      applyUpdate(graph, layout, dx);
      const Costs next = ne.build();
      const double rel = (cur.robust - next.robust) / std::max(cur.robust, 1e-300);
      if (params.verbose)
        std::cerr << "GN it " << res.iterations << " cost " << next.robust << " |dx|max " << step << "\n";
      cur = next;
      if (step < params.step_tolerance || std::abs(rel) < params.relative_tolerance) {
        res.converged = true;
        break;
      }
      continue;
    }

    // LM: predicted decrease of the quadratic model (cost without the 1/2):
    // L(0) - L(dx) = dx^T (H + 2 lambda D) dx with (H + lambda D) dx = -b.
    ne.setDamping(0.0);
    const Eigen::VectorXd Hdx = ne.H() * dx;
    const double predicted = dx.dot(Hdx) + 2.0 * lambda * dx.dot(ne.diag().cwiseProduct(dx));
    const std::vector<SE2> backup = savePoses(graph);
    applyUpdate(graph, layout, dx);
    const Costs trial = evaluate(graph, params);
    const double actual = cur.robust - trial.robust;
    const double gain = predicted > 0 ? actual / predicted : -1.0;
    if (params.verbose)
      std::cerr << "LM it " << res.iterations << " cost " << trial.robust << " lambda " << lambda << " gain " << gain
                << "\n";

    if (gain > 0) {
      const double rel = actual / std::max(cur.robust, 1e-300);
      cur = ne.build();
      lambda *= std::max(1.0 / 3.0, 1.0 - std::pow(2.0 * gain - 1.0, 3));
      nu = 2.0;
      if (step < params.step_tolerance || rel < params.relative_tolerance) {
        res.converged = true;
        break;
      }
    } else {
      restorePoses(graph, backup);
      lambda *= nu;
      nu *= 2.0;
      if (lambda > params.lm_max_lambda || step < params.step_tolerance) {
        // No progress possible: we are at a (local) minimum.
        res.converged = true;
        break;
      }
    }
  }
  res.success = true;
  res.final_chi2 = cur.chi2;
  res.final_cost = cur.robust;
  res.message = res.converged ? "converged" : "max iterations";
  return res;
}

OptimizerResult optimizeGaussNewton(PoseGraph2D& graph, OptimizerParams params) {
  params.method = OptimizerMethod::GaussNewton;
  return optimize(graph, params);
}

std::vector<double> edgeWeights(const PoseGraph2D& graph, const OptimizerParams& params) {
  std::vector<double> w;
  w.reserve(graph.numEdges());
  for (const auto& e : graph.edges()) {
    const Eigen::Vector3d r = graph.edgeError(e);
    w.push_back(robustWeight(kernelFor(e, params), params.kernel_width, r.dot(e.information * r)));
  }
  return w;
}

}  // namespace mfslam
