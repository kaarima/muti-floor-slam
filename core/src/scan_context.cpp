#include "mfslam/scan_context.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace mfslam {

namespace {
constexpr double kTwoPi = 6.28318530717958647692;
}

ScanContext::ScanContext(const PointCloud2& pts, const ScanContextParams& p) {
  desc_ = Eigen::MatrixXd::Zero(p.num_rings, p.num_sectors);
  for (const auto& q : pts) {
    const double r = q.norm();
    if (!(r < p.max_radius) || r <= 0.0) continue;
    double a = std::atan2(q.y(), q.x());  // (-pi, pi]
    if (a < 0) a += kTwoPi;
    const int ring = std::min(p.num_rings - 1, static_cast<int>(r / p.max_radius * p.num_rings));
    const int sector = std::min(p.num_sectors - 1, static_cast<int>(a / kTwoPi * p.num_sectors));
    desc_(ring, sector) = 1.0;
  }
  ring_key_ = desc_.rowwise().mean();  // from the raw occupancy
  if (p.dilate) {
    const Eigen::MatrixXd raw = desc_;
    const int R = p.num_rings, S = p.num_sectors;
    for (int r = 0; r < R; ++r)
      for (int s = 0; s < S; ++s) {
        if (raw(r, s) == 0.0) continue;
        for (int dr = -1; dr <= 1; ++dr) {
          const int rr = r + dr;
          if (rr < 0 || rr >= R) continue;
          for (int ds = -1; ds <= 1; ++ds) desc_(rr, (s + ds + S) % S) = 1.0;
        }
      }
  }
}

ScanContext::Match ScanContext::compare(const ScanContext& other) const {
  Match best;
  if (empty() || other.empty() || desc_.rows() != other.desc_.rows() || desc_.cols() != other.desc_.cols())
    return best;
  const int ns = static_cast<int>(desc_.cols());
  const Eigen::VectorXd na = desc_.colwise().norm();
  const Eigen::VectorXd nb = other.desc_.colwise().norm();
  best.distance = 2.0;
  for (int s = 0; s < ns; ++s) {
    double sum = 0.0;
    int cnt = 0;
    for (int j = 0; j < ns; ++j) {
      const int k = (j + s) % ns;  // column of `other` compared with column j of this
      if (na(j) == 0.0 || nb(k) == 0.0) continue;
      sum += desc_.col(j).dot(other.desc_.col(k)) / (na(j) * nb(k));
      ++cnt;
    }
    const double d = cnt > 0 ? 1.0 - sum / cnt : 1.0;
    if (d < best.distance) {
      best.distance = d;
      best.shift = s;
    }
  }
  // Column j here matches column j + s there: a point at bearing a in this
  // frame appears at bearing a + s * dtheta in the other, so mapping other ->
  // this rotates by -s * dtheta.
  best.yaw = wrapAngle(-best.shift * kTwoPi / ns);
  return best;
}

std::vector<std::pair<int, ScanContext::Match>> LoopDetector::candidates(const ScanContext& query,
                                                                         std::size_t exclude_last) const {
  std::vector<std::pair<int, ScanContext::Match>> out;
  if (entries_.size() <= exclude_last) return out;
  const std::size_t n = entries_.size() - exclude_last;

  // 1. Ring-key preselection (brute force; the database is small in 2D).
  std::vector<std::pair<double, std::size_t>> by_key;
  by_key.reserve(n);
  for (std::size_t i = 0; i < n; ++i)
    by_key.emplace_back((entries_[i].sc.ringKey() - query.ringKey()).squaredNorm(), i);
  const std::size_t k = std::min<std::size_t>(n, static_cast<std::size_t>(std::max(1, p_.num_candidates)));
  std::partial_sort(by_key.begin(), by_key.begin() + k, by_key.end());

  // 2. Full descriptor distance.
  for (std::size_t c = 0; c < k; ++c) {
    const Entry& e = entries_[by_key[c].second];
    // compare() from the match's point of view: yaw maps query -> match frame.
    out.emplace_back(e.id, e.sc.compare(query));
  }
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.second.distance < b.second.distance; });
  return out;
}

namespace {
struct Fit {
  IcpResult icp;
  double inlier_fraction = 0.0;
  double inlier_rmse = 0.0;
};

Fit fitFrom(const Icp2D& icp, const PointCloud2& query, const SE2& guess, double inlier_distance) {
  Fit f;
  f.icp = icp.align(query, guess);
  // ICP's own RMSE is over gated correspondences and stays low for wrong
  // alignments in self-similar places (corridors); a tight inlier test is
  // much more discriminative.
  std::size_t inliers = 0;
  double sq = 0.0;
  for (const auto& q : query) {
    Neighbor nn;
    if (icp.tree().nearest(f.icp.transform * q, nn, inlier_distance)) {
      ++inliers;
      sq += nn.sq_dist;
    }
  }
  f.inlier_fraction = static_cast<double>(inliers) / static_cast<double>(query.size());
  f.inlier_rmse = inliers > 0 ? std::sqrt(sq / static_cast<double>(inliers)) : 0.0;
  return f;
}
}  // namespace

std::optional<LoopClosure> verifyLoop(const PointCloud2& query, const PointCloud2& match, const SE2& guess,
                                      const LoopDetectorParams& p) {
  if (query.empty() || match.empty()) return std::nullopt;
  Icp2D icp(p.icp);
  icp.setTarget(match);
  const Fit best = fitFrom(icp, query, guess, p.inlier_distance);
  if (!best.icp.converged || best.inlier_fraction < p.min_inlier_fraction || best.inlier_rmse > p.max_inlier_rmse)
    return std::nullopt;

  if (p.reject_ambiguous) {
    // Weakest translation direction, expressed in the match frame (the
    // Hessian is w.r.t. a left perturbation, i.e. in the target frame).
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(best.icp.hessian.topLeftCorner<2, 2>());
    const Eigen::Vector2d dir = es.eigenvectors().col(0);
    std::vector<SE2> alternatives;
    for (double sgn : {-1.0, 1.0}) alternatives.push_back(SE2(sgn * p.ambiguity_offset * dir, 0.0) * best.icp.transform);
    // Corridors also look alike from both ends: try the query turned around.
    alternatives.push_back(best.icp.transform * SE2(0.0, 0.0, 3.14159265358979323846));
    for (const SE2& guess_alt : alternatives) {
      const Fit alt = fitFrom(icp, query, guess_alt, p.inlier_distance);
      if (!alt.icp.converged) continue;
      const double moved = (alt.icp.transform.translation() - best.icp.transform.translation()).norm();
      const double turned = std::abs(wrapAngle(alt.icp.transform.theta() - best.icp.transform.theta()));
      if ((moved > 0.2 || turned > 0.2) && alt.inlier_fraction >= p.ambiguity_ratio * best.inlier_fraction)
        return std::nullopt;
    }
  }

  LoopClosure lc;
  lc.transform = best.icp.transform;
  lc.inlier_rmse = best.inlier_rmse;
  lc.inlier_fraction = best.inlier_fraction;
  return lc;
}

void LoopDetector::add(int id, const PointCloud2& points, const std::optional<SE2>& pose_estimate) {
  entries_.push_back({id, ScanContext(points, p_.sc), points, pose_estimate});
}

void LoopDetector::updatePoseEstimate(int id, const SE2& pose) {
  for (auto& e : entries_)
    if (e.id == id) e.pose = pose;
}

std::optional<LoopClosure> LoopDetector::addAndDetect(int id, const PointCloud2& points,
                                                      const std::optional<SE2>& pose_estimate) {
  ScanContext sc(points, p_.sc);
  std::optional<LoopClosure> found;
  const std::size_t exclude = static_cast<std::size_t>(std::max(0, p_.exclude_recent));
  const bool gated = pose_estimate && std::isfinite(p_.max_prior_distance);

  std::vector<std::pair<int, ScanContext::Match>> cands;
  if (gated) {
    // With a search window the database is small enough to compare all
    // descriptors in it directly; the ring-key preselection would only lose
    // recall here.
    for (std::size_t i = 0; i + exclude < entries_.size(); ++i) {
      const Entry& e = entries_[i];
      if (!e.pose || (e.pose->translation() - pose_estimate->translation()).norm() > p_.max_prior_distance) continue;
      cands.emplace_back(e.id, e.sc.compare(sc));
    }
    std::sort(cands.begin(), cands.end(),
              [](const auto& a, const auto& b) { return a.second.distance < b.second.distance; });
  } else {
    cands = candidates(sc, exclude);
  }

  int tried = 0;
  for (const auto& [match_id, m] : cands) {
    if (m.distance > p_.max_distance || tried >= p_.max_verifications) break;
    ++tried;
    const auto it = std::find_if(entries_.begin(), entries_.end(), [&](const Entry& e) { return e.id == match_id; });
    const SE2 guess = (gated && it->pose) ? it->pose->between(*pose_estimate) : SE2(0.0, 0.0, m.yaw);
    auto lc = verifyLoop(points, it->points, guess, p_);
    if (lc) {
      lc->query_id = id;
      lc->match_id = match_id;
      lc->descriptor_distance = m.distance;
      found = lc;
      break;
    }
  }
  entries_.push_back({id, std::move(sc), points, pose_estimate});
  return found;
}

}  // namespace mfslam
