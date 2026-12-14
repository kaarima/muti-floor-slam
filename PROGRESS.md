# Progress

Newest entry first. Each entry: what was done, decisions, what's next.

## 2026-12-14 (part 8)
- Done: map persistence in core, and M4 items 1-2 (ROS 2 package, launch files, parameters, RViz config).
  - Core: `MultiFloorSlam::saveMap/loadMap/startInMap` (text format: floor levels, keyframe scans, 4-DoF graph). Resuming on a known floor fuses the new trajectory into the loaded map by relocalisation or appearance; with `FloorIdentifier` this gives a full kidnapped start in a mapped building (2-3 cm final error in tests). Exact round trip (ranges saved at float precision).
  - Core: tests/tools only built when `core/` is the top-level project; `barometricAltitude()`.
  - `ros2/mfslam_ros`: `mfslam_node` (scan + TF odometry + FluidPressure in; TF map->odom with floor height, per-floor OccupancyGrids, floor id, keyframe path, `save_maps` service out), `mfslam_sim_node` (core simulator replayed as ROS topics with /clock), `mfslam.launch.py`, `demo.launch.py`, `config/mfslam.yaml`, `rviz/mfslam.rviz`.
  - CI job builds the package in the `ros:jazzy-ros-base` container and runs the demo end to end at 10x: floor changes 0 -> 1 -> 0 detected, maps saved.
- Decisions:
  - Odometry comes from TF odom->base_link (wheels or robot_localization fusing wheels + IMU) instead of raw IMU in the node: standard ROS practice, and the IMU's main job here (yaw rate) is already covered by that fusion.
  - Map frame = base_link at the first scan; laser extrinsic from TF (planar, laser assumed level).
  - ROS could not be installed in this dev container, so CI is the build/test environment for `ros2/`.
- Untested: RViz config (only parsed, never opened), the node on real hardware or bags, an upside-down mounted laser (not handled). `package.xml` license is still TODO: a license must be chosen for the repo.
- Next: M4 Gazebo world (multi-floor building + robot with 2D LiDAR, IMU, barometer), then ground-truth accuracy check in the demo CI job.

## 2026-12-14 (part 7)
- Done: M3 – floor identification. M3 complete.
  - `FloorIdentifier`: Bayes filter over mapped floors. Transitions via height change; appearance via per-floor "fraction of the scan explained" at pooled Scan Context hypotheses; consistent-within-margin floors are not penalised, so identical floors stay ambiguous. `addFromSlam()` builds it from a `MultiFloorSlam` map.
  - Scan Context bins are dilated (one ring, one sector): much more robust to small offsets.
  - `LoopDetector::add()` (database without search).
- Results: distinct floors (furniture differs): right floor at 0.98-0.997, wrong floors never above 0.44. Identical floors: max 0.37 while driving; "+3.1 m then -5.9 m" resolves to floor 0 with probability 1. Loop closures in the single-floor tests up 36 -> 42 / 47 -> 64 with 0 wrong.
- Decisions: two earlier evidence models failed (binary match per floor random-walked on identical floors; per-floor retrieval penalised floors for retrieval misses) - written up in `docs/m3-multi-floor.md`.
- Not done: the identifier runs next to `MultiFloorSlam`, not inside it (needs map save/load for a start in a mapped building).
- Next: corridor-aware keyframe edge information (ICP Hessian) to fix the remaining corridor drift, map save/load, then M4 (ROS 2 wrapper).

## 2026-12-14 (part 6)
- Done: M3 – per-floor submaps, inter-floor constraints, online floor fusion.
  - `MultiFloorSlam`: one 4-DoF graph for the building; per-floor keyframes, loop detectors and local maps; InterFloor edges at transitions (odometry planar, barometric dz); relocalisation on arrival; fusion by appearance when that fails, with segment re-anchoring and repair of a wrong transition edge.
  - Simulator: `MultiFloorWorld` (floor maps + elevator cabin), timed scenarios.
- Results: 3 identical office floors, 450 s: all floor labels right, 0 cross-floor loops, ATE 3-5 cm (odometry 8 m), z < 3 cm. Stairs with a 1.7 m / 20 deg odometry slip: fused by appearance, final error 6 mm. Details in `docs/m3-multi-floor.md`.
- Decisions:
  - Wheel odometry only during transitions; ICP corrections > 0.15 m / 0.1 rad rejected (cabin scans before the transition is detected).
  - On fusion, move the whole segment onto the old map first, then optimise (the Cauchy kernel otherwise rejects a correct 2 m correction).
  - A fused correction > 3 sigma of the transition noise drops the planar part of that InterFloor edge (it had bent the previous floor by 4.4 m).
- Known gaps: ~0.2 m drift at the end of a 27 m corridor visited once (fixed keyframe-edge information, should use the ICP Hessian); floor identity depends on the barometer.
- Next: M3 last item, floor identification by appearance (identical floors need more than Scan Context: transition history + barometer level + appearance evidence); then the corridor information fix.

## 2026-12-14 (part 5)
- Done: M3 – floor-change detection.
  - `FloorTracker`: vertical speed by sliding least squares on barometric altitude; hysteresis open/close; cancels "transitions" that don't rise half a floor in 20 s; start/end refined on the smoothed altitude; elevator vs stairs from planar motion during the transition.
  - Floor identity from a table of relative floor levels (level of previous floor + measured dz, matched within 0.8 m, else a new floor). Handles irregular heights (4.5 m lobby) and basements; ids stay stable, `rank()` gives the order by height.
  - Simulator: `ScenarioBuilder` (timed drive / elevator / stairs / wait) and a barometer model (white noise, weather drift, random walk).
- Results: 20/20 building tours fully correct (floor ids and elevator/stairs type) at 0.15 m and 0.3 m noise with 6 m/h drift, 18/20 at 0.5 m. No false events over 95 min on one floor at 0.3 m noise and 6 m/h drift, including a 0.6 m ramp.
- Decisions: never use absolute barometric altitude to identify a floor (drift); only height differences across a transition. A long noisy "transition" was the main false-alarm source before the rise-time check.
- Untested: real barometer data (BMP388-class sensor planned). IMU vertical acceleration is not used yet; it would help sharpen transition timing.
- Next: per-floor submaps and inter-floor constraints (multi-floor SLAM on top of `Slam2D`, `FloorTracker` and the 4-DoF graph).

## 2026-12-14 (part 4)
- Done: M3 – 4-DoF pose graph.
  - Solver refactored into a template (`detail/graph_optimizer.hpp`) over the pose dimension; 2D results unchanged (same chi2 and iteration counts on all six benchmarks).
  - `Pose4D` (x, y, z, yaw), `PoseGraph4D` with per-node floor labels, analytic Jacobians, text I/O (`VERTEX_XYZYAW` / `EDGE_XYZYAW`), `floorSubgraph()` for per-floor 2D maps, new `EdgeType::InterFloor` (robust kernel applies to it like to loops).
  - `makeMultiFloorGraph()`: floors with identical layout joined by an elevator; loops only within a floor.
- Results: 3 floors, ~640 nodes: RMSE 1.3-1.7 m -> 0.12-0.26 m, z 0.2-0.6 m -> 3 cm, 5 iterations. The planar part stays loose because floors are only linked by the elevator chain (chi2 = dof, so this is real uncertainty).
- Decisions: 4-DoF instead of 6-DoF (roll/pitch observable from gravity, as in VINS-Mono). Error ordered (x, y, z, yaw) like the parameters.
- Next: floor-change detection from a z / barometer-like signal (elevator and stairs), then inter-floor constraints.

## 2026-12-14 (part 3)
- Done: rest of M2. M2 complete.
  - Scan Context loop detection (`LoopDetector`) with ICP verification, tight inlier test, ambiguity rejection (weak-direction and 180 deg restarts) and optional pose-prior search window.
  - Log-odds occupancy grid with Bresenham ray tracing, auto-growing, PGM/YAML export for ROS `map_server`.
  - `Slam2D`: full single-floor pipeline (scan-to-local-map ICP, keyframes, loop closure, LM + Cauchy back-end, map building). End-to-end test on a 60 m route through the synthetic office floor.
  - Simulator: `officeFloor()` (corridor + 10 rooms) and `interpolatePath()`.
  - g2o loader initialises vertex-less files by chaining edges; `mfslam_optimize_g2o` CLI; benchmark test on Intel, MIT, CSAIL, M3500, City10000, ais2klinik (`scripts/fetch_datasets.sh`, also run in CI).
- Results: SLAM ATE 2.4 cm vs 4.4 cm without loop closure (mean of 4 seeds; wheel odometry alone 1.9 m), map precision >= 0.99. Benchmarks: GN converges in 4-26 iterations on all six datasets; optima match an independent scipy solver on Intel/CSAIL. Numbers in `docs/m2-pose-graph.md`.
- Decisions:
  - Loop verification uses inlier fraction at 10 cm, not ICP RMSE (wrong corridor matches had low RMSE).
  - Kept the plain Nielsen LM after trying three "undamped step" variants (details in docs): LM is slower than GN on ais2klinik (0.003 % chi2 gap after 100 it) and MIT (171 it), but robust. GN for batch, LM online.
  - Dataset files are fetched, not committed.
- Untested / known gaps: fixed information on keyframe odometry edges (should come from the ICP Hessian in corridors). No real data yet.
- Next: M3 – 4-DoF (x, y, z, yaw) pose graph, then floor-change detection from a z / IMU signal.

## 2026-12-14 (part 2)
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

## 2026-12-14 (part 1)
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
