# Progress

Newest entry first. Each entry: what was done, decisions, what's next.

## 2026-12-14 (afternoon)
- Done: first half of M2.
  - `PoseGraph2D`: nodes, odometry/loop edges with information matrices, analytic Jacobians (checked numerically), g2o read/write (`VERTEX_SE2`, `EDGE_SE2`, `FIX`).
  - `optimize()`: sparse Gauss-Newton and Levenberg-Marquardt on the normal equations, Eigen `SimplicialLDLT`, pattern analysed once.
  - Huber and Cauchy kernels via IRLS; `edgeWeights()` exposes the final weights so callers can drop rejected loop closures.
  - `makeSyntheticGraph()`: Manhattan-style grid walk, noisy odometry, loop closures on revisits, optional wrong loops.
- Results (300 poses, synthetic): GN/LM converge in 4-6 iterations, position RMSE ~1 m -> ~0.08 m, final chi2 close to the degrees of freedom. With 20 wrong loop closures: no kernel 4.1 m, Huber 0.78 m, Cauchy 0.05 m (all outliers get weight < 0.003).
- Decisions:
  - Edge error uses the g2o `EDGE_SE2` convention so g2o datasets and results are directly comparable.
  - Additive (x, y, theta) updates with wrapping instead of a manifold retraction: simpler Jacobians, same fixed points.
  - LM: Marquardt scaling `lambda * diag(H)` and Nielsen's lambda update. Kernels apply to loop edges only by default (odometry is trusted).
  - No node fixed -> the first node is held constant (gauge).
- Next: loop-closure detection (Scan Context style descriptor), occupancy grid from optimised poses, then tests on Intel/MIT g2o datasets.

## 2026-12-14 (morning)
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
