#pragma once
// SE(2): rigid transforms in the plane.
//
// A pose T = (R(theta), t) maps points from the body frame to the parent
// frame: p_parent = R * p_body + t. Composition follows the usual convention
// T_ac = T_ab * T_bc.
//
// exp/log follow the closed forms in e.g. Sola, Deray, Atchuthan,
// "A micro Lie theory for state estimation in robotics" (2018), Sec. A.

#include <Eigen/Core>
#include <cmath>

namespace mfslam {

/// Wrap an angle to (-pi, pi].
double wrapAngle(double a);

class SE2 {
 public:
  SE2() = default;
  SE2(double x, double y, double theta);
  SE2(const Eigen::Vector2d& t, double theta);

  static SE2 identity() { return SE2(); }
  /// Build from a 3x3 homogeneous matrix (rotation part is re-orthogonalised
  /// through atan2).
  static SE2 fromMatrix(const Eigen::Matrix3d& m);

  /// Exponential map: tangent vector (vx, vy, omega) -> SE2.
  static SE2 exp(const Eigen::Vector3d& xi);
  /// Logarithm map: SE2 -> tangent vector (vx, vy, omega), omega in (-pi, pi].
  Eigen::Vector3d log() const;

  double x() const { return t_.x(); }
  double y() const { return t_.y(); }
  double theta() const { return theta_; }
  const Eigen::Vector2d& translation() const { return t_; }
  Eigen::Matrix2d rotation() const;
  Eigen::Matrix3d matrix() const;
  /// (x, y, theta) as a vector.
  Eigen::Vector3d vector() const { return {t_.x(), t_.y(), theta_}; }

  SE2 inverse() const;
  SE2 operator*(const SE2& other) const;
  SE2& operator*=(const SE2& other);
  Eigen::Vector2d operator*(const Eigen::Vector2d& p) const;

  /// Relative transform from *this to other: this^-1 * other.
  SE2 between(const SE2& other) const { return inverse() * other; }

  /// 3x3 adjoint matrix acting on (vx, vy, omega) tangent vectors.
  Eigen::Matrix3d adjoint() const;

  bool isApprox(const SE2& other, double tol = 1e-9) const;

 private:
  Eigen::Vector2d t_ = Eigen::Vector2d::Zero();
  double theta_ = 0.0;
};

}  // namespace mfslam
