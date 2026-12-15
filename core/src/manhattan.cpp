#include "mfslam/manhattan.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <vector>

#include "mfslam/kdtree2d.hpp"

namespace mfslam {

double wrapQuarter(double a) {
  const double q = M_PI / 2.0;
  a = std::fmod(a + q / 2.0, q);
  if (a < 0.0) a += q;
  return a - q / 2.0;
}

std::optional<GridDirection> gridDirection(const PointCloud2& pts, const ManhattanParams& p) {
  if (pts.size() < static_cast<std::size_t>(p.min_inliers)) return std::nullopt;
  KdTree2D tree;
  tree.build(pts);
  // Normal angle and weight of every straight patch.
  std::vector<double> phi, w;
  phi.reserve(pts.size());
  w.reserve(pts.size());
  const std::size_t k = static_cast<std::size_t>(std::max(3, p.normal_neighbors));
  for (const auto& q : pts) {
    const auto nb = tree.knn(q, k, p.normal_radius);
    if (nb.size() < k) continue;
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const auto& n : nb) mean += tree.points()[n.index];
    mean /= static_cast<double>(nb.size());
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    for (const auto& n : nb) {
      const Eigen::Vector2d d = tree.points()[n.index] - mean;
      cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
    const Eigen::Vector2d ev = es.eigenvalues();  // ascending
    if (ev(1) <= 0.0 || ev(0) > p.max_planarity_ratio * ev(1)) continue;
    const Eigen::Vector2d n = es.eigenvectors().col(0);
    phi.push_back(std::atan2(n.y(), n.x()));
    // A longer patch gives a better direction.
    w.push_back(std::sqrt(ev(1)));
  }
  if (phi.size() < static_cast<std::size_t>(p.min_inliers)) return std::nullopt;

  // Initial guess: mean of 4 * phi on the circle (period 90 degrees).
  double c = 0.0, s = 0.0;
  for (std::size_t i = 0; i < phi.size(); ++i) {
    c += w[i] * std::cos(4.0 * phi[i]);
    s += w[i] * std::sin(4.0 * phi[i]);
  }
  if (std::hypot(c, s) < 1e-9) return std::nullopt;
  double a = wrapQuarter(std::atan2(s, c) / 4.0);
  // Refine on inliers (weighted mean of residuals), a few times.
  GridDirection g;
  for (int it = 0; it < 5; ++it) {
    double sw = 0.0, sr = 0.0, sr2 = 0.0;
    int n = 0, axis0 = 0, axis1 = 0;
    for (std::size_t i = 0; i < phi.size(); ++i) {
      const double r = wrapQuarter(phi[i] - a);
      if (std::abs(r) > p.inlier_angle) continue;
      sw += w[i];
      sr += w[i] * r;
      sr2 += w[i] * r * r;
      ++n;
      // Which grid axis: normal along a (mod 180) or perpendicular to it.
      const double d = std::remainder(phi[i] - a, M_PI);
      (std::abs(d) < M_PI / 4.0 ? axis0 : axis1)++;
    }
    if (n < p.min_inliers || sw <= 0.0) return std::nullopt;
    const double mean = sr / sw;
    a = wrapQuarter(a + mean);
    const double var = std::max(sr2 / sw - mean * mean, 0.0);
    g.inliers = n;
    g.inlier_fraction = static_cast<double>(n) / static_cast<double>(phi.size());
    // Neighbouring patches share points: count about one independent normal
    // per neighbourhood.
    const double n_eff = std::max(1.0, static_cast<double>(n) / (static_cast<double>(k) / 2.0));
    g.sigma = std::sqrt(var / n_eff);
    if (std::min(axis0, axis1) < p.min_inliers_per_axis) return std::nullopt;
  }
  if (g.inlier_fraction < p.min_inlier_fraction) return std::nullopt;
  g.angle = a;
  return g;
}

}  // namespace mfslam
