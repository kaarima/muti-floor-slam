#pragma once
// Sparse GN / LM for 4-DoF pose graphs; same method and parameters as the 2D
// solver (optimizer2d.hpp).

#include <vector>

#include "mfslam/optimizer2d.hpp"
#include "mfslam/pose_graph4d.hpp"

namespace mfslam {

OptimizerResult optimize(PoseGraph4D& graph, const OptimizerParams& params = OptimizerParams());

/// Robust weight rho'(s) of every edge at the current poses.
std::vector<double> edgeWeights(const PoseGraph4D& graph, const OptimizerParams& params);

}  // namespace mfslam
