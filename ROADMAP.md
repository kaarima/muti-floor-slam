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
- [ ] Scan-context or similar loop-closure detection
- [ ] Occupancy grid mapping from optimized poses
- [ ] Tests on synthetic trajectories (and g2o datasets, e.g. Intel / MIT)

## M3 – Multi-floor
- [ ] 4-DoF (x, y, z, yaw) pose graph
- [ ] Floor-change detection (IMU/barometer-like z signal, stairs/elevator events)
- [ ] Per-floor submaps and inter-floor constraints
- [ ] Online floor fusion
- [ ] Floor identification (place recognition across floors, identical-floor disambiguation)

## M4 – ROS 2 Jazzy
- [ ] `ros2/mfslam_ros` package wrapping `core` (scan + IMU in, map + TF out)
- [ ] Launch files, parameters, RViz config
- [ ] Gazebo multi-floor building world + robot with 2D LiDAR and IMU

## M5 – Evaluation
- [ ] Evaluation scripts (ATE/RPE, map quality)
- [ ] Baselines: KISS-ICP, slam_toolbox, RTAB-Map, StrataSLAM
- [ ] Real robot test in an INSAT building
