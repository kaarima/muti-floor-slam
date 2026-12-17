# Roadmap

Work top to bottom. Each item should end with code that builds and tests that pass.

## M1 – Core foundations (`core/`)
- [x] SE(2) types and utilities (compose, inverse, log/exp, angle wrapping)
- [x] LaserScan → point cloud conversion, voxel downsampling
- [x] k-d tree (2D) for nearest neighbours
- [x] Point-to-point ICP, then point-to-line ICP, with convergence criteria
- [x] Synthetic scan generator (simple 2D maps) for tests

## M2 – 2D pose graph
- [x] Pose-graph data structures (nodes, odometry and loop edges, information matrices)
- [x] Sparse Gauss-Newton solver (Eigen sparse Cholesky)
- [x] Levenberg-Marquardt + robust kernels (Huber, Cauchy)
- [x] Scan-context or similar loop-closure detection
- [x] Occupancy grid mapping from optimized poses
- [x] Tests on synthetic trajectories (and g2o datasets, e.g. Intel / MIT)

## M3 – Multi-floor
- [x] 4-DoF (x, y, z, yaw) pose graph
- [x] Floor-change detection (IMU/barometer-like z signal, stairs/elevator events)
- [x] Per-floor submaps and inter-floor constraints
- [x] Online floor fusion
- [x] Floor identification (place recognition across floors, identical-floor disambiguation)

## M4 – ROS 2 Jazzy
- [x] `ros2/mfslam_ros` package wrapping `core` (scan + IMU in, map + TF out)
- [x] Launch files, parameters, RViz config
- [x] Gazebo multi-floor building world + robot with 2D LiDAR and IMU

## M5 – Evaluation (simulation only)
- [x] Evaluation scripts (ATE/RPE, map quality)
- [x] Fix the floor 1 map (heading inherited from the lift ride): building-grid heading prior
- [x] Baselines in the core simulator: wheel odometry, KISS-ICP, floor-unaware 2D SLAM, mfslam ablations (5 seeds)
- [x] Baselines in Gazebo: slam_toolbox, RTAB-Map (`Benchmark` workflow, full tour; `docs/results.md` section 4)
- [x] StrataSLAM on the Gazebo tour, with a 3D LiDAR on the robot (`lidar3d:=true`; `docs/results.md` section 5)
- [x] Identical floors: floor identification of a kidnapped robot, ours vs appearance-only
- [x] Open benchmark: sequences, ground truth and scoring in `open_benchmark/`
- [x] Demo video of a live floor change (`docs/media/floor_change_demo.mp4`)
- [x] Rendered 3D demo video: Blender scene and one-command script (`scripts/demo3d/`), to render on a GPU
- [x] Results write-up for the paper (`docs/results.md`)
- [ ] ~~Real robot test in an INSAT building~~ dropped: the project is evaluated in simulation only (decided 2026-12-15)

## M6 – Workshop paper
- [x] Repeat the Gazebo tour over 5 seeds per system, mean ± spread (`docs/results.md` section 4)
- [ ] Public real multi-floor data: MIT Stata Center logs (PR2, 2D base laser, lift rides; `eval/real/`, `Real data` workflow). First log done (`docs/results.md` section 6); the large logs wait on Google Drive
- [x] Second building with stairs (core simulator; `docs/results.md` section 7)
- [x] StrataSLAM set up fairly, its maps scored (`docs/results.md` section 5)
- [x] Barometer noise and drift test; noise-adaptive windows and drift correction in the floor tracker (`docs/results.md` section 8)
- [ ] Paper draft and venue list
