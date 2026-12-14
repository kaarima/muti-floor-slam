#pragma once
// Sparse nonlinear least squares for 2D pose graphs.
//
// Each iteration linearises all edges, assembles the sparse normal equations
// H dx = -b (H = sum w J^T Omega J, b = sum w J^T Omega e) and solves them with
// a sparse LDL^T factorisation (Eigen SimplicialLDLT, AMD ordering). The
// sparsity pattern is analysed once. Poses are updated additively in
// (x, y, theta) with angle wrapping (Grisetti et al., "A tutorial on
// graph-based SLAM", 2010).
//
// Levenberg-Marquardt damps the system with lambda * diag(H) (Marquardt
// scaling) and adapts lambda with Nielsen's rule (Madsen, Nielsen, Tingleff,
// "Methods for non-linear least squares problems", 2004, Sec. 3.2).
//
// Robust kernels are applied by iteratively reweighted least squares on the
// squared Mahalanobis error s = e^T Omega e of each edge: the cost of an edge
// is rho(s) and its weight in the normal equations is rho'(s)
// (Triggs et al., "Bundle adjustment - a modern synthesis", 2000, Sec. 4.3).

#include <string>

#include "mfslam/pose_graph2d.hpp"

namespace mfslam {

enum class OptimizerMethod { GaussNewton, LevenbergMarquardt };

enum class RobustKernel {
  None,    ///< rho(s) = s
  Huber,   ///< rho(s) = s for s <= d^2, 2 d sqrt(s) - d^2 otherwise
  Cauchy,  ///< rho(s) = d^2 log(1 + s / d^2)
};

/// rho(s) and rho'(s) for a kernel of width delta (in units of sqrt(chi2)).
double robustCost(RobustKernel k, double delta, double s);
double robustWeight(RobustKernel k, double delta, double s);

struct OptimizerParams {
  OptimizerMethod method = OptimizerMethod::LevenbergMarquardt;
  int max_iterations = 50;
  /// Stop when the relative decrease of the cost is below this.
  double relative_tolerance = 1e-9;
  /// Stop when max |dx| is below this.
  double step_tolerance = 1e-10;

  RobustKernel kernel = RobustKernel::None;
  double kernel_width = 1.0;
  /// Apply the kernel to loop and inter-floor edges only (odometry is trusted).
  bool kernel_on_loops_only = true;

  double lm_initial_lambda = 1e-5;
  double lm_max_lambda = 1e10;

  bool verbose = false;
};

struct OptimizerResult {
  bool success = false;  ///< false if the linear system could not be solved
  bool converged = false;
  int iterations = 0;
  double initial_chi2 = 0.0;  ///< plain sum e^T Omega e
  double final_chi2 = 0.0;
  double initial_cost = 0.0;  ///< robustified cost actually minimised
  double final_cost = 0.0;
  std::string message;
};

/// Optimises the poses of all non-fixed nodes in place. If no node is fixed,
/// the first node is held constant to remove the gauge freedom.
OptimizerResult optimize(PoseGraph2D& graph, const OptimizerParams& params = OptimizerParams());

/// Convenience: plain Gauss-Newton.
OptimizerResult optimizeGaussNewton(PoseGraph2D& graph, OptimizerParams params = OptimizerParams());

/// Robust weight rho'(s) each edge has at the current poses (1 without a
/// kernel). Small weights flag likely outliers.
std::vector<double> edgeWeights(const PoseGraph2D& graph, const OptimizerParams& params);

}  // namespace mfslam
