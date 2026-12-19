# multi-floor slam

for robots that keep forgetting which floor they're on. relatable.

2D LiDAR SLAM that works across floors and figures out which floor it's on, written from scratch in C++ with Eigen.
ROS 2 Jazzy on top.

[![3D demo: the robot rides the lift between floors and keeps one map per floor (click to watch, 38 s)](docs/media/multi_floor_slam_3d.jpg)](docs/media/multi_floor_slam_3d.mp4)

*click the picture to watch the 3D demo (38 s)*

## the goals

- my own scan matching (ICP) and pose-graph optimization (Gauss-Newton / Levenberg-Marquardt), 2D and 4-DoF
- notice when the robot changes floor, and keep one map per floor
- tell floors apart, even when they look exactly the same (looking at you, every office building)
- cheap hardware: a 2D LiDAR (RPLidar) and an IMU
- compare against KISS-ICP, slam_toolbox and RTAB-Map

## where stuff is

- `core/`: the C++ library, no ROS, just Eigen, with tests
- `ros2/mfslam_ros`: ROS 2 Jazzy package (node, simulator node, launch files, RViz config)
- `sim/`: building layout and the Gazebo world generator
- `eval/`: trajectory and map scoring, simulator benchmarks
- `open_benchmark/`: the multi-floor benchmark for other systems (sequences, ground truth, scoring)
- `docs/`: design notes
- `scripts/`: helper scripts (`fetch_datasets.sh` gets the g2o benchmarks, `demo3d/` renders the 3D video in Blender)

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

## ROS 2 (Jazzy)

```bash
mkdir -p ~/ws/src && cd ~/ws/src && git clone https://github.com/kaarima/muti-floor-slam
cd ~/ws && rosdep install --from-paths src/muti-floor-slam/ros2 --ignore-src -y
colcon build --base-paths src/muti-floor-slam/ros2 && source install/setup.bash

# demo without Gazebo: simulated two-floor building with an elevator
ros2 launch mfslam_ros demo.launch.py

# on a robot: needs /scan, TF odom -> base_link, and /pressure for multi-floor
ros2 launch mfslam_ros mfslam.launch.py
ros2 service call /mfslam/save_maps std_srvs/srv/Trigger   # PGM + YAML per floor
```

node inputs: `scan` (LaserScan), TF `odom -> base_link` (wheel odometry or an EKF fusing wheels + IMU),
`pressure` (FluidPressure, optional; without it the node maps a single floor).
outputs: TF `map -> odom` (z = floor height), `map` (current floor), `floor_<id>/map` (all floors, stacked),
`mfslam/floor`, `mfslam/keyframes`. Parameters: `config/mfslam.yaml` (`floor_adaptive_windows`: slope windows that grow with the barometer noise; `cross_floor_alignment`: floors aligned through shared walls, turn it off if the floors share none; both on by default).
CI builds the package in the `ros:jazzy` container and runs the demo end to end.

## what works so far

- single-floor 2D SLAM (`mfslam::Slam2D`): ICP scan-to-map tracking, Scan Context loop closure, robust pose-graph back-end, occupancy grid export (ROS map_server format)
- multi-floor SLAM (`mfslam::MultiFloorSlam`): barometric floor-change detection (elevator / stairs), one 4-DoF (x, y, z, yaw) pose graph for the whole building, a map per floor, relocalisation and fusion when coming back to a floor, floors aligned with each other through the walls they share (stairwell, lift shaft, outer walls)
- works on a simulated building with three identical floors: right floor for every keyframe, no mix-ups, 3-5 cm error
- floor identification (`mfslam::FloorIdentifier`): "which floor am I on?" for a kidnapped robot, from appearance + elevator/stairs height changes. On identical floors it stays honestly unsure until the height changes settle it
- ~2-4 cm trajectory error on the synthetic office floor, with wheel odometry that drifts ~2 m
- 3-floor simulated building, 5 seeds: 1.5 cm trajectory error, every floor map scores 0.96+ against the true walls, right floor 99.4 % of the time
- kidnapped robot on identical floors: never confidently wrong, right as soon as the lift rides make it knowable
- my solver hits the same optimum as an independent scipy solver on the standard g2o datasets
- Gazebo, full 3-floor tour, 5 runs: 3.2 cm error, right floor 99.4 %, one map per floor (0.97); slam_toolbox 5.1 cm with one merged map, RTAB-Map 91 cm
- 4-floor building with a switchback stair and uneven floor heights: floor sequence right in every run, 2.9 cm error, floor maps 0.97. a plain 2D SLAM got 3.1 cm here and beat my first version (5 cm), until the floors were aligned with each other through their shared walls
- real data, MIT Stata Center (PR2, lift rides 2-3-2, height from the IMU since there's no barometer): 11 cm error and the right floors; a floor-unaware 2D SLAM 88 cm
- a longer Stata log (25 min, an 18 m lift ride to floor 6 and back): floors right, but the position on the way back is off by 6-10 m (a floor-unaware 2D SLAM 33 m). still working on that one
- noisy or drifting barometer: the floor tracker measures its own barometer's noise and drift and adjusts. floors stay right up to 0.6 m of noise and 50 m/h of drift (the fixed-window version broke from 0.45 m and 20 m/h)
- fast: ~0.3 ms per scan on one core

results: [docs/results.md](docs/results.md), demo video: [docs/media/floor_change_demo.mp4](docs/media/floor_change_demo.mp4), 3D demo: [watch or download the video](docs/media/multi_floor_slam_3d.mp4) ([render it yourself](scripts/demo3d/README.md))

design notes: [docs/](docs/).
