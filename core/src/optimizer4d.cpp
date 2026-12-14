#include "mfslam/optimizer4d.hpp"

#include "mfslam/detail/graph_optimizer.hpp"

namespace mfslam {

namespace {
struct Traits4D {
  static constexpr int kDim = 4;
  using Vector = Eigen::Vector4d;
  static Vector error(const Pose4D& xi, const Pose4D& xj, const Pose4D& z) { return edgeError4D(xi, xj, z); }
  static EdgeLinearization4D linearize(const Pose4D& xi, const Pose4D& xj, const Pose4D& z) {
    return linearizeEdge4D(xi, xj, z);
  }
  static Pose4D retract(const Pose4D& p, const Eigen::Vector4d& dx) {
    return Pose4D(p.x() + dx(0), p.y() + dx(1), p.z() + dx(2), p.yaw() + dx(3));
  }
};
}  // namespace

OptimizerResult optimize(PoseGraph4D& graph, const OptimizerParams& params) {
  return detail::optimizeGraph<Traits4D>(graph, params);
}

std::vector<double> edgeWeights(const PoseGraph4D& graph, const OptimizerParams& params) {
  std::vector<double> w;
  w.reserve(graph.numEdges());
  for (const auto& e : graph.edges()) {
    const Eigen::Vector4d r = graph.edgeError(e);
    w.push_back(robustWeight(detail::kernelFor(e, params), params.kernel_width, r.dot(e.information * r)));
  }
  return w;
}

}  // namespace mfslam
