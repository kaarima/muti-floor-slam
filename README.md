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

## build

```bash
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

roadmap: [ROADMAP.md](ROADMAP.md), progress: [PROGRESS.md](PROGRESS.md).
