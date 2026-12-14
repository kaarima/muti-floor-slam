#include "mfslam/pose4d.hpp"

#include <cmath>

namespace mfslam {

Pose4D::Pose4D(double x, double y, double z, double yaw) : t_(x, y, z), yaw_(wrapAngle(yaw)) {}

Pose4D::Pose4D(const Eigen::Vector3d& t, double yaw) : t_(t), yaw_(wrapAngle(yaw)) {}

Eigen::Matrix3d Pose4D::rotation() const {
  const double c = std::cos(yaw_), s = std::sin(yaw_);
  Eigen::Matrix3d R;
  R << c, -s, 0, s, c, 0, 0, 0, 1;
  return R;
}

Pose4D Pose4D::inverse() const { return Pose4D(-(rotation().transpose() * t_), -yaw_); }

Pose4D Pose4D::operator*(const Pose4D& o) const { return Pose4D(t_ + rotation() * o.t_, yaw_ + o.yaw_); }

bool Pose4D::isApprox(const Pose4D& o, double tol) const {
  return (t_ - o.t_).norm() <= tol && std::abs(wrapAngle(yaw_ - o.yaw_)) <= tol;
}

}  // namespace mfslam
