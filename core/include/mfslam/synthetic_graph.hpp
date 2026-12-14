#pragma once
// Synthetic 2D pose graphs in the style of the Manhattan datasets (Olson,
// Leonard, Teller, "Fast iterative optimization of pose graphs with poor
// initial estimates", ICRA 2006): a random walk on a grid, noisy odometry
// between consecutive poses and loop closures whenever the robot revisits a
// place. Optionally adds wrong loop closures to test robust kernels.

#include <cstdint>
#include <vector>

#include "mfslam/pose_graph2d.hpp"
#include "mfslam/pose_graph4d.hpp"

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

struct MultiFloorGraphConfig {
  std::vector<int> floor_sequence = {0, 1, 2, 1, 0};  ///< floors visited, in order
  double floor_height = 3.0;
  int poses_per_visit = 120;  ///< random-walk length on each floor visit
  double step = 1.0;
  int half_extent = 4;
  double turn_prob = 0.3;
  int elevator_steps = 6;     ///< poses per floor change (elevator ride)
  double odom_sigma_xy = 0.05;
  double odom_sigma_z = 0.02;
  double odom_sigma_yaw = 0.01;
  double loop_sigma_xy = 0.02;
  double loop_sigma_z = 0.02;
  double loop_sigma_yaw = 0.005;
  int loop_min_gap = 10;
  int max_loops_per_node = 2;
  std::uint32_t seed = 1;
};

struct MultiFloorGraph {
  std::vector<Pose4D> truth;   ///< truth[i] for node id i
  std::vector<int> floor;      ///< true floor per node, -1 while in the elevator
  PoseGraph4D graph;           ///< dead-reckoning initial guess, node 0 fixed; floor labels set from truth
  std::size_t num_loop_edges = 0;
};

/// Several floors with the same layout joined by an elevator at the grid
/// origin: on each visit the robot random-walks, returns to the elevator and
/// rides to the next floor. Loop closures only link poses on the same floor
/// (same x, y on different floors are different places).
MultiFloorGraph makeMultiFloorGraph(const MultiFloorGraphConfig& cfg);

/// Position RMSE between graph nodes 0..n-1 and truth (no alignment), and the
/// same for z only.
double positionRmse(const PoseGraph4D& graph, const std::vector<Pose4D>& truth);
double heightRmse(const PoseGraph4D& graph, const std::vector<Pose4D>& truth);

/// Absolute trajectory error (RMSE of positions) between graph nodes 0..n-1
/// and truth, without any alignment.
double positionRmse(const PoseGraph2D& graph, const std::vector<SE2>& truth);

}  // namespace mfslam
