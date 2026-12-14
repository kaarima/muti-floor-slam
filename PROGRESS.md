# Progress

Newest entry first. Each entry: what was done, decisions, what's next.

## 2026-12-14
- Done: all of M1.
  - `SE2` (compose, inverse, between, exp/log, adjoint, angle wrapping) + tests against the matrix exponential.
  - `LaserScan` → point cloud, `transformPoints`, centroid voxel filter.
  - Static 2D k-d tree (nearest, kNN, radius), tested against brute force.
  - Synthetic worlds (`SegmentMap`: office room, corridor) and a ray-cast LiDAR with noise/dropout.
  - `Icp2D`: point-to-point (closed form) and point-to-line (Gauss-Newton, PCA normals), Huber weights, correspondence gate, Hessian output.
  - Small header-only test helpers in `core/tests/test_util.hpp`.
- Decisions (details in `docs/m1-core-foundations.md`):
  - Point-to-line is the default: ~0.06 mm vs 4.6 mm error and 4 vs 29 iterations on noiseless synthetic scans.
  - ICP also counts a 2-cycle (estimate back to where it was two iterations ago) as converged; noisy data made NN association oscillate forever otherwise.
  - ICP returns `J^T W J` so M2 can use it for edge information and corridor degeneracy checks.
- Next: M2 – pose-graph data structures, then sparse Gauss-Newton with Eigen `SimplicialLDLT`; generate synthetic trajectories (odometry + ICP edges) with the simulator.

## 2026-12-13
- Repo set up: README, roadmap, contributing rules, CMake skeleton for `core/`, CI.
- Next: M1 – SE(2) types and utilities with tests.
