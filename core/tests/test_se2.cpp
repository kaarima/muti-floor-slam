#include <random>

#include "mfslam/se2.hpp"
#include "test_util.hpp"

using mfslam::SE2;
using mfslam::wrapAngle;

namespace {
constexpr double kPi = 3.14159265358979323846;

void testWrapAngle() {
  CHECK_NEAR(wrapAngle(0.0), 0.0, 1e-12);
  CHECK_NEAR(wrapAngle(kPi), kPi, 1e-12);
  CHECK_NEAR(wrapAngle(-kPi), kPi, 1e-12);  // (-pi, pi]
  CHECK_NEAR(wrapAngle(3 * kPi), kPi, 1e-9);
  CHECK_NEAR(wrapAngle(2 * kPi + 0.1), 0.1, 1e-12);
  CHECK_NEAR(wrapAngle(-2 * kPi - 0.1), -0.1, 1e-12);
  CHECK_NEAR(wrapAngle(1e3), std::remainder(1e3, 2 * kPi), 1e-9);
}

void testComposeInverse() {
  const SE2 a(1.0, 2.0, 0.5), b(-0.3, 0.7, -1.2), c(4.0, -1.0, 2.9);
  CHECK((a * a.inverse()).isApprox(SE2::identity()));
  CHECK((a.inverse() * a).isApprox(SE2::identity()));
  CHECK(((a * b) * c).isApprox(a * (b * c)));
  // Matrix representation agrees with operator*.
  const Eigen::Matrix3d m = a.matrix() * b.matrix();
  CHECK(SE2::fromMatrix(m).isApprox(a * b));
  // Point transform.
  const Eigen::Vector2d p(0.3, -0.8);
  const Eigen::Vector3d ph = a.matrix() * Eigen::Vector3d(p.x(), p.y(), 1.0);
  CHECK(((a * p) - ph.head<2>()).norm() < 1e-12);
  CHECK(((a.inverse() * (a * p)) - p).norm() < 1e-12);
  // between
  CHECK((a * a.between(b)).isApprox(b));
  // Angle stays wrapped after composition.
  const SE2 d = SE2(0, 0, 3.0) * SE2(0, 0, 3.0);
  CHECK(d.theta() <= kPi && d.theta() > -kPi);
  CHECK_NEAR(d.theta(), 6.0 - 2 * kPi, 1e-12);
}

void testExpLog() {
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  for (int i = 0; i < 200; ++i) {
    const Eigen::Vector3d xi(u(rng), u(rng), u(rng));
    const SE2 T = SE2::exp(xi);
    CHECK((T.log() - xi).norm() < 1e-9);
    CHECK(SE2::exp(T.log()).isApprox(T));
  }
  // Small angles (Taylor branch).
  for (double w : {0.0, 1e-9, -1e-8, 1e-7, 5e-7}) {
    const Eigen::Vector3d xi(0.4, -0.2, w);
    CHECK((SE2::exp(xi).log() - xi).norm() < 1e-12);
  }
  // Pure translation.
  CHECK(SE2::exp(Eigen::Vector3d(1, 2, 0)).isApprox(SE2(1, 2, 0)));
  // Pure rotation about origin keeps translation at zero.
  CHECK(SE2::exp(Eigen::Vector3d(0, 0, 1.0)).translation().norm() < 1e-12);
  // exp matches the matrix exponential computed by series.
  const Eigen::Vector3d xi(0.7, -0.4, 1.1);
  Eigen::Matrix3d X = Eigen::Matrix3d::Zero();
  X(0, 1) = -xi.z();
  X(1, 0) = xi.z();
  X(0, 2) = xi.x();
  X(1, 2) = xi.y();
  Eigen::Matrix3d E = Eigen::Matrix3d::Identity(), term = Eigen::Matrix3d::Identity();
  for (int k = 1; k < 30; ++k) {
    term = term * X / k;
    E += term;
  }
  CHECK((SE2::exp(xi).matrix() - E).norm() < 1e-10);
}

void testAdjoint() {
  // T * exp(xi) * T^-1 == exp(Ad_T * xi)
  const SE2 T(1.5, -0.5, 0.8);
  const Eigen::Vector3d xi(0.3, 0.2, -0.4);
  const SE2 lhs = T * SE2::exp(xi) * T.inverse();
  const SE2 rhs = SE2::exp(T.adjoint() * xi);
  CHECK(lhs.isApprox(rhs, 1e-9));
}

}  // namespace

int main() {
  testWrapAngle();
  testComposeInverse();
  testExpLog();
  testAdjoint();
  TEST_MAIN_END();
}
