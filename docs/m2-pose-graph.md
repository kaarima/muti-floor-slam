# M2 – 2D pose graph: design notes

## Pose graph (`pose_graph2d.hpp`)
- Edge error follows g2o's `EDGE_SE2`:
  `e_t = R_z^T (R_i^T (t_j - t_i) - t_z)`, `e_theta = wrap(theta_j - theta_i - theta_z)`.
  Same convention as the public datasets, so chi2 values are directly comparable.
- Analytic Jacobians w.r.t. `(x, y, theta)` of both nodes, checked against
  central differences.
- g2o I/O: `VERTEX_SE2`, `EDGE_SE2`, `FIX`. Edge-only files (the SE-Sync copies
  of CSAIL and M3500) are initialised by composing measurements over a spanning
  tree, odometry edges first.

## Solver (`optimizer2d.hpp`)
- Normal equations `H dx = -b` assembled into a fixed sparse pattern (block
  diagonal + one off-diagonal block pair per edge), solved by Eigen
  `SimplicialLDLT` (AMD ordering, pattern analysed once).
- Additive `(x, y, theta)` update with angle wrapping.
- Gauge: fixed nodes are removed from the system; if none is fixed the first
  node is held constant.
- LM: Marquardt scaling `lambda * diag(H)`, Nielsen's lambda update, gain ratio
  from the exact predicted decrease `dx^T (H + 2 lambda D) dx`.
- Robust kernels (Huber, Cauchy) by IRLS on `s = e^T Omega e`, applied to loop
  edges only by default. `edgeWeights()` reports the final weights.

### Things tried and rejected
On ais2klinik plain GN converges in 8 iterations while LM is still at
chi2 172.82 (vs 172.816) after 100. GN moves some weakly constrained nodes by
hundreds of metres; any damping suppresses those directions. Three variants were
tried: snapping lambda to 0 after good steps, a sticky undamped mode with
fallback, and evaluating both the damped and the undamped step every iteration.
Each fixed one dataset and broke another (MIT, poor odometry initialisation,
needs real damping). From LM's own iterates the undamped step raises the cost
from ~173 to 50-70k: the landscape there is far from quadratic and GN only gets
through by non-monotone jumps. The 0.003 % chi2 gap is irrelevant in practice,
so the plain Nielsen LM stays. Use GN for well-initialised batch problems, LM
(with a kernel) online.

## Benchmarks (`scripts/fetch_datasets.sh`, `test_g2o_datasets`)
Release build, one core:

| dataset | nodes | edges | initial chi2 | final chi2 | GN | LM |
|---|---|---|---|---|---|---|
| Intel | 1728 | 2512 | 551.7 | 45.0047 | 4 it, 14 ms | 9 it, 28 ms |
| MIT | 808 | 827 | 4.4e9 | 770.664 | 26 it, 17 ms | 171 it, 104 ms |
| CSAIL | 1045 | 1172 | 2.2e6 | 40.5551 | 5 it, 5 ms | 16 it, 14 ms |
| M3500 | 3500 | 5453 | 2.3e10 | 3549.04 | 6 it, 48 ms | 23 it, 190 ms |
| City10000 | 10000 | 20687 | 6.5e8 | 511.985 | 8 it, 719 ms | 9 it, 643 ms |
| ais2klinik | 15115 | 16727 | 1.3e6 | 172.816 | 8 it, 202 ms | 100 it, 1.8 s (172.822) |

Cross-check: an independent Python residual with scipy `least_squares` (TRF)
reproduces the initial chi2 exactly and reaches 45.006 (Intel) and 40.95
(CSAIL) from the same start, i.e. no lower than ours.

## Loop closure (`scan_context.hpp`)
- Scan Context adapted to 2D: 20 rings x 60 sectors over 10 m, binary
  occupancy per bin; ring key = occupied fraction per ring.
- Retrieval: ring-key preselection (10 candidates), then column-shift cosine
  distance, which also gives a coarse yaw.
- Verification: point-to-line ICP from that yaw (or from the relative pose
  estimate when a prior is given), then a tight inlier test: >= 85 % of query
  points within 10 cm, inlier RMSE <= 5 cm. ICP's own RMSE over gated matches
  was useless here: wrong corridor matches had RMSE as low as correct ones.
- Ambiguity test: ICP is restarted 0.5 m either way along the weakest
  translation direction of its Hessian and from the solution turned by 180 deg;
  if another pose fits nearly as well (>= 97 % of the inliers) the match is
  rejected. This removed all wrong matches in the corridor tests, including a
  180 deg flip that was a clean, well-constrained local minimum.
- Search window: with a pose prior (from the graph), only keyframes within
  `max_prior_distance` are candidates. Appearance only: 36 closures and 0 wrong
  over a 226-scan corridor out-and-back. With a prior: 47 closures, 0 wrong.

## Occupancy grid (`occupancy_grid.hpp`)
- Log-odds, Bresenham ray tracing, clamped at [-2, 3.5]; the grid grows in
  64-cell margins. Cells hit in a scan are not cleared by other beams of the
  same scan (grazing angles).
- Export: ROS `map_server` PGM + YAML (trinary).

## Single-floor SLAM (`slam2d.hpp`)
- Scan-to-local-map point-to-line ICP (last 10 keyframes, 5 cm voxels);
  prediction from wheel odometry or constant velocity.
- Keyframe every 0.3 m or 0.2 rad; loop search within 5 m of the estimate; LM
  with a Cauchy kernel after every accepted loop.
- End-to-end test on the office floor, 726 scans over ~60 m, wheel odometry with
  2 % scale error and heading bias (1.9 m ATE), LiDAR noise 2 cm. Mean over 4
  seeds: ATE 2.4 cm with loop closure vs 4.4 cm without; final pose error
  0.5 cm vs 6.3 cm; map precision (occupied cells within 10 cm of a true wall)
  >= 0.99.
- Known limitation: odometry edges between keyframes use a fixed information
  matrix. In long corridors the ICP Hessian should shape it (degenerate along
  the axis); to do before real-robot tests.
