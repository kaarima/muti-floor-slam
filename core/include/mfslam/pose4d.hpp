#pragma once
// 4-DoF pose: position (x, y, z) and yaw. Roll and pitch are observable from
// gravity (IMU), so for a ground robot moving between floors these are the
// only drifting degrees of freedom (same reasoning as the 4-DoF pose graph of
// VINS-Mono, Qin, Li, Shen, T-RO 2018).
//
// Composition: (t_a, psi_a) * (t_b, psi_b) = (t_a + Rz(psi_a) t_b, psi_a + psi_b).

#include <Eigen/Core>

#include "mfslam/se2.hpp"

namespace mfslam {

class Pose4D {
 public:
  Pose4D() = default;
  Pose4D(double x, double y, double z, double yaw);
  Pose4D(const Eigen::Vector3d& t, double yaw);
  Pose4D(const SE2& planar, double z) : Pose4D(planar.x(), planar.y(), z, planar.theta()) {}

  double x() const { return t_.x(); }
  double y() const { return t_.y(); }
  double z() const { return t_.z(); }
  double yaw() const { return yaw_; }
  const Eigen::Vector3d& translation() const { return t_; }
  /// Rotation about z as a 3x3 matrix.
  Eigen::Matrix3d rotation() const;
  /// (x, y, z, yaw).
  Eigen::Vector4d vector() const { return {t_.x(), t_.y(), t_.z(), yaw_}; }
  /// Projection to the plane (drops z).
  SE2 planar() const { return SE2(t_.x(), t_.y(), yaw_); }

  Pose4D inverse() const;
  Pose4D operator*(const Pose4D& o) const;
  Eigen::Vector3d operator*(const Eigen::Vector3d& p) const { return rotation() * p + t_; }
  Pose4D between(const Pose4D& o) const { return inverse() * o; }

  bool isApprox(const Pose4D& o, double tol = 1e-9) const;

 private:
  Eigen::Vector3d t_ = Eigen::Vector3d::Zero();
  double yaw_ = 0.0;
};

}  // namespace mfslam
