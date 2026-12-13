# Multi-Floor SLAM

Online multi-floor 2D LiDAR SLAM with floor identification, written from scratch in C++/Eigen and integrated with ROS 2 Jazzy.

## Goals
- Own scan matching (ICP), 2D and 4-DoF pose-graph optimization (Gauss-Newton / Levenberg-Marquardt)
- Online floor-change detection and fusion of per-floor maps
- Floor identification, including visually identical floors
- Low-cost hardware: 2D LiDAR (RPLidar) + IMU
- Benchmarks against KISS-ICP, slam_toolbox, RTAB-Map and StrataSLAM

## Layout
- `core/` – ROS-independent C++ library (Eigen only) with unit tests
- `ros2/` – ROS 2 Jazzy packages (planned)
- `sim/` – Gazebo multi-floor worlds (planned)
- `docs/` – design notes

## Build (core)
```bash
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

See [ROADMAP.md](ROADMAP.md) and [PROGRESS.md](PROGRESS.md).
