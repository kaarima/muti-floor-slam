#pragma once
// 2D Iterative Closest Point scan matching.
//
// Point-to-point: Besl & McKay, "A method for registration of 3-D shapes"
// (1992), with the closed-form 2D rigid alignment of the weighted
// cross-covariance (Arun et al. 1987 / Umeyama 1991 specialised to 2D).
//
// Point-to-line: Chen & Medioni (1992); in 2D see Censi, "An ICP variant using
// a point-to-line metric" (ICRA 2008). Here each iteration solves the
// linearised (small-angle) least-squares problem with Gauss-Newton; target
// normals are estimated once by PCA over k nearest neighbours.

#include <Eigen/Core>
#include <cstddef>
#include <vector>

#include "mfslam/kdtree2d.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/se2.hpp"

namespace mfslam {

enum class IcpMethod { PointToPoint, PointToLine };

struct IcpParams {
  IcpMethod method = IcpMethod::PointToLine;
  int max_iterations = 50;
  /// Correspondences farther apart than this are rejected (m).
  double max_correspondence_distance = 1.0;
  /// Converged when an iteration's update is below both thresholds.
  double translation_epsilon = 1e-5;  ///< m
  double rotation_epsilon = 1e-5;     ///< rad
  /// Fewer valid correspondences than this -> failure.
  std::size_t min_correspondences = 10;
  /// Huber threshold on the residual (m); <= 0 disables robust weighting.
  double huber_delta = 0.0;
  /// Point-to-line only: neighbours used for normal estimation.
  int normal_neighbors = 5;
  /// Point-to-line only: max ratio (smallest / largest eigenvalue) of the
  /// neighbourhood covariance for a normal to be trusted (line-like patch).
  double max_planarity_ratio = 0.3;
};

struct IcpResult {
  SE2 transform;  ///< maps source-frame points into the target frame
  bool converged = false;
  int iterations = 0;
  double rmse = 0.0;  ///< of residuals used in the last iteration (m)
  std::size_t num_correspondences = 0;
  /// Gauss-Newton approximation J^T W J at the solution, in (x, y, theta).
  /// Small eigenvalues reveal degenerate directions (e.g. corridors); it can
  /// seed the information matrix of a pose-graph edge.
  Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
};

class Icp2D {
 public:
  explicit Icp2D(const IcpParams& params = IcpParams()) : params_(params) {}

  const IcpParams& params() const { return params_; }
  void setParams(const IcpParams& p);

  /// Sets the reference cloud; builds the k-d tree (and normals for
  /// point-to-line).
  void setTarget(const PointCloud2& target);
  const PointCloud2& target() const { return tree_.points(); }
  const KdTree2D& tree() const { return tree_; }
  /// Unit normals of the target (point-to-line only); zero where invalid.
  const PointCloud2& targetNormals() const { return normals_; }

  /// Aligns source to the target starting from initial_guess.
  IcpResult align(const PointCloud2& source, const SE2& initial_guess = SE2()) const;

 private:
  void computeNormals();

  IcpParams params_;
  KdTree2D tree_;
  PointCloud2 normals_;
  std::vector<bool> normal_valid_;
};

}  // namespace mfslam
