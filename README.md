# multi-floor slam

for robots that keep forgetting which floor they're on. relatable.

2D LiDAR SLAM that works across floors and figures out which floor it's on, written from scratch in C++ with Eigen.
ROS 2 Jazzy on top.

## the goals

- my own scan matching (ICP) and pose-graph optimization (Gauss-Newton / Levenberg-Marquardt), 2D and 4-DoF
- notice when the robot changes floor, and keep one map per floor
- tell floors apart, even when they look exactly the same (looking at you, every office building)
- cheap hardware: a 2D LiDAR (RPLidar) and an IMU
- compare against KISS-ICP, slam_toolbox, RTAB-Map and StrataSLAM

## where stuff is

- `core/`: the C++ library, no ROS, just Eigen, with tests
- `ros2/`: ROS 2 packages (later)
- `sim/`: Gazebo worlds with floors (later)
- `docs/`: design notes
- `scripts/`: helper scripts (`fetch_datasets.sh` gets the g2o benchmarks)

## build

```bash
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

optional: `./scripts/fetch_datasets.sh` first, so the Intel / MIT / CSAIL / M3500 / City10000 / ais2klinik
benchmark test runs too (it skips otherwise).

optimize any 2D g2o file:

```bash
./build/mfslam_optimize_g2o data/intel.g2o out.g2o          # Levenberg-Marquardt
./build/mfslam_optimize_g2o data/MIT.g2o out.g2o --gn       # Gauss-Newton
./build/mfslam_optimize_g2o graph.g2o out.g2o --cauchy 3    # robust kernel on loop edges
```

## what works so far

- single-floor 2D SLAM (`mfslam::Slam2D`): ICP scan-to-map tracking, Scan Context loop closure, robust pose-graph back-end, occupancy grid export (ROS map_server format)
- multi-floor SLAM (`mfslam::MultiFloorSlam`): barometric floor-change detection (elevator / stairs), one 4-DoF (x, y, z, yaw) pose graph for the whole building, a map per floor, relocalisation and fusion when coming back to a floor
- works on a simulated building with three identical floors: right floor for every keyframe, no mix-ups, 3-5 cm error
- floor identification (`mfslam::FloorIdentifier`): "which floor am I on?" for a kidnapped robot, from appearance + elevator/stairs height changes. On identical floors it stays honestly unsure until the height changes settle it
- ~2-4 cm trajectory error on the synthetic office floor, with wheel odometry that drifts ~2 m
- my solver hits the same optimum as an independent scipy solver on the standard g2o datasets

roadmap: [ROADMAP.md](ROADMAP.md), progress: [PROGRESS.md](PROGRESS.md), design notes: [docs/](docs/).
