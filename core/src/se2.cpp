#include "mfslam/se2.hpp"

#include <Eigen/LU>

namespace mfslam {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kSmallAngle = 1e-9;

// Returns (sin(w)/w, (1 - cos(w))/w), with Taylor expansions near zero.
void sincTerms(double w, double& a, double& b) {
  if (std::abs(w) < 1e-6) {
    const double w2 = w * w;
    a = 1.0 - w2 / 6.0;
    b = 0.5 * w - w * w2 / 24.0;
  } else {
    a = std::sin(w) / w;
    b = (1.0 - std::cos(w)) / w;
  }
}
}  // namespace

double wrapAngle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a <= 0.0) a += 2.0 * kPi;
  return a - kPi;
}

SE2::SE2(double x, double y, double theta) : t_(x, y), theta_(wrapAngle(theta)) {}

SE2::SE2(const Eigen::Vector2d& t, double theta) : t_(t), theta_(wrapAngle(theta)) {}

SE2 SE2::fromMatrix(const Eigen::Matrix3d& m) {
  return SE2(m(0, 2), m(1, 2), std::atan2(m(1, 0), m(0, 0)));
}

SE2 SE2::exp(const Eigen::Vector3d& xi) {
  const double w = xi.z();
  double a, b;
  sincTerms(w, a, b);
  Eigen::Matrix2d V;
  V << a, -b, b, a;
  return SE2(V * xi.head<2>(), w);
}

Eigen::Vector3d SE2::log() const {
  const double w = theta_;
  double a, b;
  sincTerms(w, a, b);
  // V^-1 = 1/(a^2 + b^2) * [a b; -b a]
  const double d = a * a + b * b;
  Eigen::Matrix2d Vinv;
  Vinv << a, b, -b, a;
  Vinv /= d;
  const Eigen::Vector2d u = Vinv * t_;
  return {u.x(), u.y(), w};
}

Eigen::Matrix2d SE2::rotation() const {
  const double c = std::cos(theta_), s = std::sin(theta_);
  Eigen::Matrix2d R;
  R << c, -s, s, c;
  return R;
}

Eigen::Matrix3d SE2::matrix() const {
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity();
  m.topLeftCorner<2, 2>() = rotation();
  m.topRightCorner<2, 1>() = t_;
  return m;
}

SE2 SE2::inverse() const {
  const Eigen::Matrix2d Rt = rotation().transpose();
  return SE2(-(Rt * t_), -theta_);
}

SE2 SE2::operator*(const SE2& other) const {
  return SE2(t_ + rotation() * other.t_, theta_ + other.theta_);
}

SE2& SE2::operator*=(const SE2& other) {
  *this = *this * other;
  return *this;
}

Eigen::Vector2d SE2::operator*(const Eigen::Vector2d& p) const { return rotation() * p + t_; }

Eigen::Matrix3d SE2::adjoint() const {
  Eigen::Matrix3d A = Eigen::Matrix3d::Identity();
  A.topLeftCorner<2, 2>() = rotation();
  A(0, 2) = t_.y();
  A(1, 2) = -t_.x();
  return A;
}

bool SE2::isApprox(const SE2& other, double tol) const {
  return (t_ - other.t_).norm() <= tol && std::abs(wrapAngle(theta_ - other.theta_)) <= tol;
}

}  // namespace mfslam
