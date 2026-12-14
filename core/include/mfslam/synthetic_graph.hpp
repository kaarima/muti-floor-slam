#pragma once
// Synthetic 2D pose graphs in the style of the Manhattan datasets (Olson,
// Leonard, Teller, "Fast iterative optimization of pose graphs with poor
// initial estimates", ICRA 2006): a random walk on a grid, noisy odometry
// between consecutive poses and loop closures whenever the robot revisits a
// place. Optionally adds wrong loop closures to test robust kernels.

#include <cstdint>
#include <vector>

#include "mfslam/pose_graph2d.hpp"

namespace mfslam {

struct SyntheticGraphConfig {
  int num_poses = 300;
  double step = 1.0;          ///< grid spacing (m)
  int half_extent = 5;        ///< the walk stays inside [-half_extent, half_extent]^2 cells
  double turn_prob = 0.3;     ///< probability of turning +-90 deg at each step
  double odom_sigma_xy = 0.05;
  double odom_sigma_theta = 0.01;
  double loop_sigma_xy = 0.02;
  double loop_sigma_theta = 0.005;
  int loop_min_gap = 10;      ///< min index difference for a loop closure
  int max_loops_per_node = 2;
  int num_outlier_loops = 0;  ///< random, wrong loop closures
  std::uint32_t seed = 1;
};

struct SyntheticGraph {
  std::vector<SE2> truth;  ///< ground-truth poses, truth[i] for node id i
  PoseGraph2D graph;       ///< node poses initialised by dead reckoning; node 0 fixed at truth[0]
  std::vector<std::size_t> outlier_edges;  ///< indices into graph.edges()
};

SyntheticGraph makeSyntheticGraph(const SyntheticGraphConfig& cfg);

/// Absolute trajectory error (RMSE of positions) between graph nodes 0..n-1
/// and truth, without any alignment.
double positionRmse(const PoseGraph2D& graph, const std::vector<SE2>& truth);

}  // namespace mfslam
