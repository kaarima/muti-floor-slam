#include "mfslam/synthetic_graph.hpp"

#include <cmath>
#include <random>

namespace mfslam {

namespace {
constexpr double kHalfPi = 1.57079632679489661923;
}

SyntheticGraph makeSyntheticGraph(const SyntheticGraphConfig& cfg) {
  SyntheticGraph out;
  std::mt19937 rng(cfg.seed);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  std::normal_distribution<double> gauss(0.0, 1.0);

  // 1. Ground truth: random walk on a grid with 90 degree turns.
  const double lim = cfg.half_extent * cfg.step + 1e-9;
  SE2 cur;
  out.truth.push_back(cur);
  for (int i = 1; i < cfg.num_poses; ++i) {
    // Try the preferred move first, then the others, so the walk stays inside.
    double turns[3] = {0.0, kHalfPi, -kHalfPi};
    if (uni(rng) < cfg.turn_prob) std::swap(turns[0], turns[uni(rng) < 0.5 ? 1 : 2]);
    SE2 next = cur;
    bool moved = false;
    for (double t : turns) {
      const SE2 cand = cur * SE2(0, 0, t) * SE2(cfg.step, 0, 0);
      if (std::abs(cand.x()) <= lim && std::abs(cand.y()) <= lim) {
        next = cand;
        moved = true;
        break;
      }
    }
    if (!moved) next = cur * SE2(0, 0, 2 * kHalfPi) * SE2(cfg.step, 0, 0);  // dead end: turn around
    // Snap heading to an exact multiple of 90 degrees.
    next = SE2(std::round(next.x() / cfg.step) * cfg.step, std::round(next.y() / cfg.step) * cfg.step,
               std::round(next.theta() / kHalfPi) * kHalfPi);
    out.truth.push_back(next);
    cur = next;
  }

  auto noisy = [&](const SE2& z, double sxy, double sth) {
    return SE2(z.x() + sxy * gauss(rng), z.y() + sxy * gauss(rng), z.theta() + sth * gauss(rng));
  };
  auto infoFor = [](double sxy, double sth) {
    Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
    I(0, 0) = I(1, 1) = 1.0 / (sxy * sxy);
    I(2, 2) = 1.0 / (sth * sth);
    return I;
  };

  // 2. Odometry edges and dead-reckoning initial guess.
  PoseGraph2D& g = out.graph;
  const Eigen::Matrix3d odom_info = infoFor(cfg.odom_sigma_xy, cfg.odom_sigma_theta);
  SE2 dr = out.truth[0];
  g.addNode(0, dr, true);
  for (int i = 1; i < cfg.num_poses; ++i) {
    const SE2 z = noisy(out.truth[i - 1].between(out.truth[i]), cfg.odom_sigma_xy, cfg.odom_sigma_theta);
    dr = dr * z;
    g.addNode(i, dr);
    g.addEdge(i - 1, i, z, odom_info, EdgeType::Odometry);
  }

  // 3. Loop closures on revisits.
  const Eigen::Matrix3d loop_info = infoFor(cfg.loop_sigma_xy, cfg.loop_sigma_theta);
  for (int i = 0; i < cfg.num_poses; ++i) {
    int added = 0;
    for (int j = 0; j + cfg.loop_min_gap <= i && added < cfg.max_loops_per_node; ++j) {
      if ((out.truth[i].translation() - out.truth[j].translation()).norm() > 0.5 * cfg.step) continue;
      g.addEdge(j, i, noisy(out.truth[j].between(out.truth[i]), cfg.loop_sigma_xy, cfg.loop_sigma_theta), loop_info,
                EdgeType::Loop);
      ++added;
    }
  }

  // 4. Outliers: random node pairs with a random relative pose, claimed with
  // the same confidence as real loop closures.
  if (cfg.num_poses > cfg.loop_min_gap) {
    std::uniform_int_distribution<int> pick(0, cfg.num_poses - 1);
    std::uniform_real_distribution<double> off(-3.0 * cfg.step, 3.0 * cfg.step), ang(-3.14, 3.14);
    for (int k = 0; k < cfg.num_outlier_loops; ++k) {
      int a = pick(rng), b = pick(rng);
      if (std::abs(a - b) < cfg.loop_min_gap) {
        --k;
        continue;
      }
      if (a > b) std::swap(a, b);
      out.outlier_edges.push_back(g.numEdges());
      g.addEdge(a, b, SE2(off(rng), off(rng), ang(rng)), loop_info, EdgeType::Loop);
    }
  }
  return out;
}

double positionRmse(const PoseGraph2D& graph, const std::vector<SE2>& truth) {
  double sq = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i)
    sq += (graph.node(static_cast<int>(i)).pose.translation() - truth[i].translation()).squaredNorm();
  return truth.empty() ? 0.0 : std::sqrt(sq / truth.size());
}

}  // namespace mfslam
