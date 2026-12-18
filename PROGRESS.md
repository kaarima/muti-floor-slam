# Progress

Newest entry first. Each entry: what was done, decisions, what's next.

## 2026-12-18
- Done: README brought up to date (Gazebo 5 runs, stairs building, Stata, barometer robustness, run time; `floor_adaptive_windows` parameter).
- Tried again: the two large Stata logs (Real data run 50257695912) still fail on the Google Drive download quota ("too many users have viewed or downloaded this file recently").
- Next: retry the large Stata logs on a later day.

## 2026-12-17
- Done: barometer noise and drift test (`eval/baro_sweep.py`, `mfslam_run_sim --baro-noise --baro-drift`; `docs/results.md` section 8) and time per scan (`timing.txt`).
- Found: from 0.3 m of noise the 2 s vertical-speed slope crossed its threshold while level, so the tracker sat "between floors" and SLAM made almost no keyframes (lift building at 0.6 m: 45 % labels, 24 keyframes). On the stairs, 20 m/h of drift added up over the floors until the descent opened a new floor (0/5 sequences).
- Fixed in `FloorTracker`: noise estimated while level, slope windows lengthened to keep their noise at a third of the thresholds; drift measured on each floor and taken out of dz; a transition that has not moved half a floor skips the landing wait. Tests `testNoisyBarometer`, `testDriftOnStairs`. Floor sequence right in every run up to 0.6 m and 50 m/h, both buildings; sections 1-7 unchanged at the default barometer (stairs map scores within 0.01).
- Run time: median 0.3 ms, mean 0.9 ms per scan on one core.
- Reruns with the new tracker: Stata log identical (Real data run 50095939149: 0.110 m, 2-3-2). Gazebo, 5 seeds (Benchmark run 50095936844): 0.032 ± 0.004 m, 99.4 % labels, 0-1-2-0 in all 5, map 0.966 ± 0.006 (earlier 0.030 m, 99.5 %, 0.970); `docs/results.md` section 4 updated.
- Next: Stata large logs when the download quota allows.

## 2026-12-16
- Goal: a workshop paper (ROADMAP M6).
- Done: Gazebo tour over 5 seeds per system (`seed` launch argument, `seeds` workflow input, `eval/aggregate_runs.py`; Benchmark run 49779606895). ATE RMSE mean ± sd: mfslam 0.030 ± 0.004 m, slam_toolbox 0.051 ± 0.003, RTAB-Map 0.91 ± 0.53 (single run earlier: 0.200, its best case), StrataSLAM 0.28 ± 0.09 with floor labels 55 ± 17 %.
- Done: real data pipeline for the MIT Stata Center logs (`eval/real/`, `core/tools/run_dataset.cpp`, `Real data` workflow). The PR2 has no barometer: height from the torso IMU with zero-velocity updates while the wheels are still. First log (2012-01-27-07-37-01, floors 2-3-2): the IMU height shows the lift rides (+5.19 m, -5.19 m).
- Found: the floor tracker's slope summed t^2 on absolute stamps; with Unix time (~1.3e9 s) it lost all precision and never saw a floor change on logged data (the simulators start at t = 0). Fixed (times relative to the newest sample), with a test.
- Done: Stata log 1 with the fix (Real data run 49785219890): mfslam ATE 0.110 m, floors 2-3-2 right; floor-unaware 2D SLAM 0.878 m, odometry 3.046 m (`docs/results.md` section 6). The two large logs failed on the Google Drive download quota.
- Done: second building with a switchback stair (`mfslam_run_sim --stairs`, `eval/sim_benchmark.py --stairs`; `docs/results.md` section 7). Landings were taken for floors (7 floors); fixed with `landing_time` (15 s level before a stairs transition closes), with a test. 5 seeds: floor sequence right on all, labels 87.5 % online (98.3 % at refined arrival times), ATE 0.050 m; floor-unaware 2D SLAM 0.031 m here (stairwell walls stay in view, floors share a layout).
- Done: StrataSLAM scored fairly (`eval/baselines/strataslam_post.py`; Benchmark run 49875618540). Its -1 floor state (between floors, and ~30 s checks on flat floors) keeps the last floor; its own same-level candidates applied as its offline join; its floor clouds placed by each floor's saved placement (they are kept in each floor's own frame), cut to the 0.2-1.5 m band and scored like mfslam's maps. 5 runs: ATE 0.31 ± 0.08 m, labels 87.5 ± 10.4 % (91.1 ± 6.3 % after its join), sequence right online in 4 of 5, map score 0.70 ± 0.10 (mfslam 0.97).
- Found: our earlier "every run ended on a new level" for StrataSLAM was wrong; counting its -1 state as a wrong floor made its labels look worse (55 %) than its floor mistakes.
- Next: the large Stata logs when Drive allows, cross-floor alignment, paper draft.

## 2026-12-15 (part 3)
- Done: Gazebo baselines, StrataSLAM, 3D video setup (ROADMAP M5).
  - Gazebo full tour (Benchmark run 49578646798): mfslam ATE 0.026 m, yaw 0.27 deg, floors 99.4 %, map 0.970 per floor; slam_toolbox 0.052 m, 2.80 deg, one merged map 0.960; RTAB-Map 0.200 m, merged map 0.563; wheel odometry 5.98 m. In this building slam_toolbox keeps its heading through the lift (shared outer walls, open platform); its cost is the merged map and no floor labels.
  - Tour fix: the room loop drove into a desk at (8-9, 3-5); leg moved to y = 5.5, and the tour stops with "tour STUCK" after 90 s without progress.
  - 3D LiDAR on the Gazebo robot (`lidar3d:=true`, 16 rings, `/points`). Benchmark: one job per system, `systems` input; StrataSLAM built from its repository with its `ground_lidar` profile, plus wheel odometry prior and barometer.
  - StrataSLAM (run 49602347457): ATE 0.163 m, yaw 0.47 deg, floors 69.1 %: right on the way up; after the ride down it put the robot 1.12 m below floor 0 and opened a new level (3), which its log proposes to join with floor 0 offline (`strataslam fuse`). Default settings, one run.
  - `scripts/demo3d/`: rendered 3D video. `prepare.py` (plan from a simulator run), `scene.py` (Blender 4.0-4.5; EEVEE, or Cycles on the GPU with `--gpu 1`), `finish.py` (overlay, MP4), `render.sh` (one command). Tested here on stills and a 5 s clip (CPU); the full video is to be rendered on a GPU.
- Found: the profile edit crashed because a YAML section whose keys are all commented out loads as None; Blender's Cycles add-on rejects any `--cycles...` option after `--`, so the GPU option is `--gpu`.
- Not done: map score for StrataSLAM (its maps are 3D clouds; no 2D slicing yet); more than one run per Gazebo system.
- Next: render the 3D video on a GPU; paper figures from the benchmark outputs.

## 2026-12-15 (part 2)
- Decision: the project is evaluated in simulation only; the real-robot test is dropped (ROADMAP M5).
- Done: floor 1 map fixed, M5 baselines in simulation, identical floors, open benchmark, demo video, results write-up.
  - Floor 1 "corridor drift" was a heading error inherited from the lift ride (+0.17 deg), a rotation of the whole floor. Fix: building-grid heading prior (`manhattan.cpp`, `Heading` edge type), grid direction frozen from the first 30 keyframes' online estimates. Seed 1: floor 1 F1 0.888 -> 0.964, ATE 0.058 -> 0.051 m. CI map threshold 0.85 -> 0.93.
  - Core-simulator baselines (`eval/sim_benchmark.py`, 5 seeds, medians): mfslam ATE xy 0.016 m, every map 0.958+; wheel odometry 4.2 m; KISS-ICP 5.9 m (worst 294 m); floor-unaware 2D SLAM 8.7 m. Ablation: without the grid prior worst map 0.799, without loop closure ATE 0.029 m.
  - Identical floors (`--identical`): mapping is unchanged (ATE 0.014 m, F1 0.967). Kidnapped robot (`mfslam_floor_id_sim`, `eval/floor_id_benchmark.py`): appearance alone near chance and never resolves; mfslam is never confidently wrong and is right 100 % from the second lift ride (when +3 m then -6 m fixes the floor). Distinct floors: 92 % right overall vs 83 % for appearance alone (which is confidently wrong 10 % of the time).
  - `open_benchmark/`: dataset export (scans, odometry, barometer, ground truth, floor truth, walls), `score.py` for any system, README with the Gazebo route and fairness rules.
  - Demo: `scripts/render_demo.py`, `docs/media/floor_change_demo.mp4` (online map, floor and height, 10x).
  - Gazebo benchmark: RTAB-Map (2D LiDAR mode) added next to slam_toolbox. Its first full run on this version was still going at the time of this entry.
  - Write-up: `docs/results.md`, with the honest reading: the big gaps come from floor-unaware baselines.
- Not done: StrataSLAM. It needs a 3D LiDAR or RGB-D camera; the robot has a 2D LiDAR. The steps to compare fairly are in `docs/results.md` (3D LiDAR on the Gazebo robot, StrataSLAM built in a benchmark job).
- Found: KISS-ICP gives a different result every run with several threads; the baseline runs single-threaded.
- Untested here: everything under `ros2/`, including the RTAB-Map launch (CI only).
- Next: StrataSLAM comparison with a 3D LiDAR on the Gazebo robot, if wanted; paper figures from the benchmark outputs.

## 2026-12-15
- Done: M5 item 1, evaluation scripts, with the map quality metric.
  - `eval/mfslam_eval/map_quality.py` + `eval/map_quality.py`: compares a saved map (YAML + PGM) with the true walls (segments, with thickness). Precision (occupied cells on a wall), recall (observed walls present in the map), completeness, F1 as the map score, mean/RMS cell error. The map goes into the world frame with the ATE's 4-DoF alignment (new `trajectory.alignment()`). `--building-floor K` takes the Gazebo building's walls.
  - `mfslam_run_sim` (core tool): the 3-floor building tour of the core simulator (same layout and furniture as Gazebo), writes trajectories, floor changes, per-floor maps and the true walls. `scripts/sim_check.sh` runs it and both evaluations; new step in the CI core job (ATE < 0.15 m, floors 0-1-2-0, F1 >= 0.85 per floor).
  - The trajectory recorder (`ros2/mfslam_ros`) now also saves every map it receives; the Gazebo CI check scores floors 0 and 1 (F1 >= 0.85), the benchmark adds a map score column (mfslam per floor, a 2D baseline's single map against every floor's walls).
- Results:
  - Core simulator, seed 1 (CI): F1 0.954 / 0.888 / 0.974 for floors 0 / 1 / 2, ATE 0.058 m. Seeds 2 and 3: 0.898-0.970.
  - Gazebo short tour (CI on ba7aeda): F1 0.941 (floor 0) and 0.940 (floor 1), precision 0.999-1.000, mean cell error 1 cm; ATE 0.054 m.
- Finding: floor 1 in the core simulator (precision 0.887) shows the known corridor drift: east of x = 15 the corridor walls sit 0.1-0.2 m north, drawn twice. ATE (3.5 cm xy) hardly shows it; the map score does.
- Decisions (details in `docs/m5-evaluation.md`): walls as segments, not a ground-truth grid; map aligned with the trajectory's alignment, not by ICP on its own (that would hide a map rotated against the trajectory); recall only over observed walls.
- Untested here: the recorder's map saving, the Gazebo and benchmark map steps (CI only; the Gazebo check passed in CI, the benchmark has not run since). Possible issue to check: maps are saved with `free_thresh: 0.25` and unknown = 205 (p = 0.196); a loader that applies the threshold literally reads unknown as free. `eval/` treats 205 as unknown; how nav2's map_server reads these files is not checked yet.
- Next: corridor-aware keyframe edge information from the ICP Hessian (fix the floor 1 drift, measured by the map score); then slam_toolbox numbers from the benchmark workflow (M5 item 2).

## 2026-12-14 (part 9)
- Done: M4 Gazebo world runs end to end in CI; two core fixes it showed.
  - Gazebo (`ros2/mfslam_gazebo`, generated by `sim/generate_world.py`): 3-floor office building, lift, diff-drive robot with 2D LiDAR, IMU and barometer; `tour.py` drives a fixed route through two lift rides; the recorder writes the estimate, ground truth and raw odometry; `gazebo_check.sh` evaluates them.
  - Eval (`eval/`): ATE/RPE with 4-DoF alignment, floor label accuracy, `--timeline` (estimate next to ground truth over time).
  - Lift fix: the platform never moved. DART does not apply a velocity command to a joint resting on its position limit, and gravity held it on the lower limit (0 m). Lower limit is now -0.2 m; a separate CI step checks the lift alone.
  - The tour steers with Gazebo ground truth: wheel odometry slips about 15 deg per U-turn and the robot ended up in the rooms. The tour is the operator, so every system sees the same route.
  - Core: z follows the altitude during a floor change (it stayed on the old floor for the whole ride, up to 3 m off).
  - Core: between floors, scans are matched against a reference scan, so a turn right after the lift keeps its heading. Before, odometry alone (slip) gave the new floor's map a 10 deg heading error.
- Results (Gazebo run before the two core fixes): floors 0 -> 1 -> 0 detected, 98.8 % of floor labels right; ATE xy 0.56 m (wheel odometry 1.99 m), with the error from the heading the new floor got in the lift turn. Synthetic test of that case: heading error 16.8 deg before, 0.7 deg after.
- Decisions:
  - Replaces "wheel odometry only during transitions" (part 6). Reference scan instead of the previous scan: consecutive matches in a 1.5 m cabin add up their noise (about 3 deg while waiting). A match is kept only if RMS <= 0.05 m and close to odometry; otherwise the scan becomes the new reference.
  - The CI accuracy target (ATE < 0.2 m) stays.
- Results after the two core fixes (CI run on 26732e5, Gazebo job passes): ATE 0.056 m (xy 0.026 m, z 0.049 m), RPE 2.7 %, yaw rmse 0.2 deg; wheel odometry alone 1.99 m.
- Untested here: everything under `ros2/` (CI only).
- Next: map quality metric in `eval/` (M5); slam_toolbox baseline numbers from the benchmark workflow.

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
