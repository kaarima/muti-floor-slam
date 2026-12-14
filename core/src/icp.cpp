#include "mfslam/icp.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <cmath>

namespace mfslam {

namespace {
double huberWeight(double r, double delta) {
  if (delta <= 0.0) return 1.0;
  const double a = std::abs(r);
  return a <= delta ? 1.0 : delta / a;
}

struct Match {
  Point2 p;  // transformed source point
  std::size_t target;
};
}  // namespace

void Icp2D::setParams(const IcpParams& p) {
  const bool need_normals = p.method == IcpMethod::PointToLine &&
                            (params_.method != IcpMethod::PointToLine ||
                             p.normal_neighbors != params_.normal_neighbors ||
                             p.max_planarity_ratio != params_.max_planarity_ratio ||
                             p.max_correspondence_distance != params_.max_correspondence_distance ||
                             normals_.empty());
  params_ = p;
  if (need_normals && !tree_.empty()) computeNormals();
}

void Icp2D::setTarget(const PointCloud2& target) {
  tree_.build(target);
  normals_.clear();
  normal_valid_.clear();
  if (params_.method == IcpMethod::PointToLine) computeNormals();
}

void Icp2D::computeNormals() {
  const PointCloud2& pts = tree_.points();
  normals_.assign(pts.size(), Point2::Zero());
  normal_valid_.assign(pts.size(), false);
  const std::size_t k = static_cast<std::size_t>(std::max(2, params_.normal_neighbors));
  // Neighbourhood radius: a patch wider than the correspondence gate says
  // little about the local surface.
  const double max_r = params_.max_correspondence_distance;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto nb = tree_.knn(pts[i], k, max_r);
    if (nb.size() < 2) continue;
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const auto& n : nb) mean += pts[n.index];
    mean /= static_cast<double>(nb.size());
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    for (const auto& n : nb) {
      const Eigen::Vector2d d = pts[n.index] - mean;
      cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
    const Eigen::Vector2d ev = es.eigenvalues();  // ascending
    if (ev(1) <= 0.0 || ev(0) > params_.max_planarity_ratio * ev(1)) continue;
    normals_[i] = es.eigenvectors().col(0).normalized();
    normal_valid_[i] = true;
  }
}

IcpResult Icp2D::align(const PointCloud2& source, const SE2& initial_guess) const {
  IcpResult res;
  res.transform = initial_guess;
  if (tree_.empty() || source.empty()) return res;

  const bool p2l = params_.method == IcpMethod::PointToLine;
  const double gate = params_.max_correspondence_distance;
  std::vector<Match> matches;
  matches.reserve(source.size());
  // Estimate before the previous update, to detect 2-cycles.
  SE2 two_back = res.transform, one_back = res.transform;
  auto small = [this](const SE2& d) {
    return d.translation().norm() < params_.translation_epsilon &&
           std::abs(d.theta()) < params_.rotation_epsilon;
  };

  for (int it = 0; it < params_.max_iterations; ++it) {
    res.iterations = it + 1;

    // 1. Data association under the current estimate.
    matches.clear();
    const Eigen::Matrix2d R = res.transform.rotation();
    const Eigen::Vector2d& t = res.transform.translation();
    for (const auto& s : source) {
      const Point2 p = R * s + t;
      Neighbor nn;
      if (!tree_.nearest(p, nn, gate)) continue;
      if (p2l && !normal_valid_[nn.index]) continue;
      matches.push_back({p, nn.index});
    }
    res.num_correspondences = matches.size();
    if (matches.size() < params_.min_correspondences) {
      res.converged = false;
      return res;
    }

    // 2. Solve for an incremental transform delta (applied on the left).
    const PointCloud2& tgt = tree_.points();
    SE2 delta;
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    double sq_sum = 0.0;

    if (p2l) {
      // r_i = n^T (R(w) p + t - q) ~ n^T (p - q) + n^T t + w n^T [-p_y, p_x]
      Eigen::Vector3d g = Eigen::Vector3d::Zero();
      for (const auto& m : matches) {
        const Eigen::Vector2d& n = normals_[m.target];
        const double r = n.dot(m.p - tgt[m.target]);
        const Eigen::Vector3d J(n.x(), n.y(), n.x() * -m.p.y() + n.y() * m.p.x());
        const double w = huberWeight(r, params_.huber_delta);
        H += w * J * J.transpose();
        g += w * J * r;
        sq_sum += r * r;
      }
      // Tiny damping keeps the solve defined in degenerate geometry; the
      // unobservable direction then simply does not move.
      const double damp = 1e-9 * std::max(1.0, H.trace());
      const Eigen::Vector3d dx = (H + damp * Eigen::Matrix3d::Identity()).ldlt().solve(-g);
      delta = SE2(dx.x(), dx.y(), dx.z());
    } else {
      // Weighted closed-form rigid alignment. Weights from the point-to-point
      // residual of the current estimate.
      std::vector<double> w(matches.size());
      double wsum = 0.0;
      Eigen::Vector2d mp = Eigen::Vector2d::Zero(), mq = Eigen::Vector2d::Zero();
      for (std::size_t i = 0; i < matches.size(); ++i) {
        const double r = (matches[i].p - tgt[matches[i].target]).norm();
        sq_sum += r * r;
        w[i] = huberWeight(r, params_.huber_delta);
        wsum += w[i];
        mp += w[i] * matches[i].p;
        mq += w[i] * tgt[matches[i].target];
      }
      mp /= wsum;
      mq /= wsum;
      Eigen::Matrix2d C = Eigen::Matrix2d::Zero();  // sum w (p - mp)(q - mq)^T
      for (std::size_t i = 0; i < matches.size(); ++i)
        C += w[i] * (matches[i].p - mp) * (tgt[matches[i].target] - mq).transpose();
      const double ang = std::atan2(C(0, 1) - C(1, 0), C(0, 0) + C(1, 1));
      const SE2 rot(0.0, 0.0, ang);
      delta = SE2(mq - rot.rotation() * mp, ang);

      // Hessian of sum ||R(w) p + t - q||^2 about the solution (for reporting).
      for (std::size_t i = 0; i < matches.size(); ++i) {
        const Eigen::Vector2d p = delta * matches[i].p;
        Eigen::Matrix<double, 2, 3> J;
        J << 1, 0, -p.y(), 0, 1, p.x();
        H += w[i] * J.transpose() * J;
      }
    }

    res.transform = delta * res.transform;
    res.rmse = std::sqrt(sq_sum / static_cast<double>(matches.size()));
    res.hessian = H;

    if (small(delta)) {
      res.converged = true;
      return res;
    }
    // With noisy data, nearest-neighbour association can flip between two
    // sets of matches and the estimate jumps back and forth by a tiny amount
    // forever. Returning to the estimate of two iterations ago is a fixed
    // point of the iteration as a whole, so treat it as converged.
    if (it >= 1 && small(two_back.between(res.transform))) {
      res.converged = true;
      return res;
    }
    two_back = one_back;
    one_back = res.transform;
  }
  return res;
}

}  // namespace mfslam
