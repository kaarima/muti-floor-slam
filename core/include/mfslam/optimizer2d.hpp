#pragma once
// Sparse nonlinear least squares for 2D pose graphs.
//
// Each iteration linearises all edges, assembles the sparse normal equations
// H dx = -b (H = sum J^T Omega J, b = sum J^T Omega e) and solves them with a
// sparse LDL^T factorisation (Eigen SimplicialLDLT, AMD ordering). The
// sparsity pattern is analysed once. Poses are updated additively in
// (x, y, theta) with angle wrapping (Grisetti et al., "A tutorial on
// graph-based SLAM", 2010).

#include <string>

#include "mfslam/pose_graph2d.hpp"

namespace mfslam {

struct OptimizerParams {
  int max_iterations = 50;
  /// Stop when the relative decrease of the cost is below this.
  double relative_tolerance = 1e-9;
  /// Stop when max |dx| is below this.
  double step_tolerance = 1e-10;
  bool verbose = false;
};

struct OptimizerResult {
  bool success = false;  ///< false if the linear system could not be solved
  bool converged = false;
  int iterations = 0;
  double initial_chi2 = 0.0;
  double final_chi2 = 0.0;
  std::string message;
};

/// Optimises the poses of all non-fixed nodes in place. If no node is fixed,
/// the first node is held constant to remove the gauge freedom.
OptimizerResult optimizeGaussNewton(PoseGraph2D& graph, const OptimizerParams& params = OptimizerParams());

}  // namespace mfslam
