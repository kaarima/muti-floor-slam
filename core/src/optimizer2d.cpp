#include "mfslam/optimizer2d.hpp"

#include <cmath>

#include "mfslam/detail/graph_optimizer.hpp"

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
struct Traits2D {
  static constexpr int kDim = 3;
  using Vector = Eigen::Vector3d;
  static Vector error(const SE2& xi, const SE2& xj, const SE2& z) { return edgeError(xi, xj, z); }
  static EdgeLinearization linearize(const SE2& xi, const SE2& xj, const SE2& z) { return linearizeEdge(xi, xj, z); }
  static SE2 retract(const SE2& p, const Eigen::Vector3d& dx) {
    return SE2(p.x() + dx(0), p.y() + dx(1), p.theta() + dx(2));
  }
};
}  // namespace

OptimizerResult optimize(PoseGraph2D& graph, const OptimizerParams& params) {
  return detail::optimizeGraph<Traits2D>(graph, params);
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
    w.push_back(robustWeight(detail::kernelFor(e, params), params.kernel_width, r.dot(e.information * r)));
  }
  return w;
}

}  // namespace mfslam
