# Results (simulation and real data)

This is the results section of the project, written to go into the paper.
Sections 1-4, 6 and 7 are simulation; section 5 runs on two real multi-floor
logs (MIT Stata Center). There is no test on our own robot. Every number can be reproduced
with the commands at the end; the benchmark itself is in `open_benchmark/`.

## Setup

**Building.** Three office floors 3 m apart, 28 m x 14 m each: a 27 m
corridor, offices on both sides, one lift at the west end. Floors differ by a
few pieces of furniture; a second variant has identical floors. The same
layout exists in two simulators: the core simulator (C++, no ROS, used for
many seeds) and Gazebo Harmonic (ROS 2 Jazzy, a moving lift and a physical
robot).

**Robot and sensors.** Differential drive, 2D LiDAR (360 beams, 12 m, 10 Hz,
2 cm range noise), wheel odometry with 2 % scale error and drift (4.2 m ATE
over the tour), barometer (0.15 m noise, weather-like drift).

**Tour.** 446 s, 198 m: a room and the corridor on floor 0, lift to floor 1,
lift to floor 2, lift back down to floor 0. Every system sees the same scans
and odometry for a given seed.

**Metrics.** Planar ATE (x, y, yaw) after a 4-DoF alignment of the whole
trajectory, RPE per metre, floor label accuracy (share of on-floor time with
the right floor), and a map score: F1 of precision (occupied cells within
0.1 m of a true wall) and recall (observed true walls present in the map)
against the true wall segments, per floor (`docs/m5-evaluation.md`).

**Systems.**

| system | what it is | floors |
|---|---|---|
| Wheel odometry | dead reckoning | no |
| KISS-ICP [Vizzo 2023] | LiDAR odometry (3D, fed the scan as a flat cloud), no loop closure | no |
| 2D SLAM, single map | this repository's single-floor SLAM (ICP, pose graph, Scan Context loop closure), one map for the building | no |
| slam_toolbox [Macenski 2021] | standard ROS 2 2D SLAM (Gazebo only) | no |
| RTAB-Map [Labbé 2019] | 2D LiDAR mode, ICP registration (Gazebo only) | no |
| mfslam | this work: barometric floor tracking, one 4-DoF graph, per-floor maps, building-grid heading prior, floor-to-floor alignment through shared walls | yes |

## 1. Mapping a 3-floor building (core simulator, 5 seeds)

| system | ATE xy (m), median | worst seed (m) | yaw RMSE (deg) | floor labels | map score F1, median | worst map |
|---|---|---|---|---|---|---|
| Wheel odometry | 4.202 | 4.210 | 34.8 | n/a | 0.088 | 0.084 |
| KISS-ICP | 5.874 | 294.0 | 15.4 | n/a | 0.095 | 0.002 |
| 2D SLAM, single map | 8.710 | 10.856 | 44.2 | n/a | 0.079 | 0.048 |
| mfslam | **0.015** | **0.018** | **0.14** | **99.4 %** | **0.966** | **0.957** |

Read this table with care. **The large gaps to the baselines come from floor
awareness, not from better scan matching.** None of the three baselines knows
about floors:

- The single-map 2D SLAM matches scans well on each floor (RPE 4 %, against
  0.8 % for mfslam), but in the square lift cabin, which looks the same every
  90 degrees, it loses its heading, and then draws the next floor rotated into
  the same map. On identical floors it got through one seed of three without
  this (ATE 4 cm, map F1 0.97), which shows the failure is the floor change,
  not the corridors.
- KISS-ICP is LiDAR odometry for 3D scans; on a flat 2D cloud it slides in the
  27 m corridor and in the cabin, without wheel odometry or loop closure to
  recover. Its result also varies a lot between runs with several threads
  (0.3 to 1.6 m on the same seed); we report single-threaded runs, which are
  repeatable. It is in the table as the LiDAR-only reference, not as a
  competitor.
- A floor-unaware system keeps one map for the building. Its map is scored
  against the walls of all floors, so with different furniture per floor its
  map score is low even with a perfect trajectory.

The fair reading: in a multi-floor building, a 2D SLAM system needs to know
about floor changes, and mfslam is one way to do it. A comparison with
slam_toolbox and RTAB-Map on the Gazebo tour follows in section 4.

### Ablation

| mfslam variant | ATE xy (m), median | worst seed (m) | map F1, median | worst map |
|---|---|---|---|---|
| full | 0.015 | 0.018 | 0.966 | 0.957 |
| without the building-grid heading prior | 0.021 | 0.022 | 0.964 | 0.954 |
| without loop closure | 0.027 | 0.033 | 0.962 | 0.958 |
| without floor-to-floor alignment | 0.016 | 0.021 | 0.966 | 0.958 |
| without floor-to-floor alignment and grid prior (first version) | 0.024 | 0.049 | 0.960 | 0.799 |

The **building-grid heading prior** matters most for the maps. Each floor
reached by lift inherits a small heading error from the ride (0.1 to 0.2
degrees), which turns the whole floor and doubles walls far from the lift.
mfslam estimates the dominant wall direction of every keyframe (modulo 90
degrees), fixes the building's grid direction from the first 30 keyframes, and
adds a yaw-only edge to the keyframes that agree with it (robust kernel,
gated). Without it, one floor out of three in every seed lost 6 to 17 points
of map score (worst 0.799); with it, every map of every seed scores 0.958 or
more. Loop closure lowers the trajectory error by about half.

**Floor-to-floor alignment** (section 6, added after the stairs building)
does the grid prior's job here too: a floor that came out turned is pulled
back by the walls it shares with the floors below (the lift shaft, the outer
walls, the corridor). With both, little changes in this building (0.015
against 0.016 m); without the grid prior, the worst map goes from 0.799 to
0.954. The rows without alignment are the version before it (identical
numbers with `--no-cross-floor`).

## 2. Identical floors (core simulator, 3 seeds)

| system | ATE xy (m), median | worst seed (m) | floor labels | map F1, median | worst map |
|---|---|---|---|---|---|
| Wheel odometry | 4.178 | 4.210 | n/a | 0.085 | 0.083 |
| 2D SLAM, single map | 8.203 | 10.065 | n/a | 0.100 | 0.063 |
| mfslam | 0.011 | 0.012 | 99.4 % | 0.968 | 0.960 |

When mfslam maps the building from its first pose, floors are tracked with the
barometer from a known start, so identical floors are no harder than distinct
ones. The hard case is a robot that does not know where it is.

## 3. Which floor? A kidnapped robot (core simulator, 3 seeds)

The building is mapped first (same route on every floor). Then a second tour,
with other noise, starts on floor 1 and visits floors 1 -> 2 -> 0 by lift;
nobody tells the methods where it starts.

| method | floors | right | wrong | unsure | confidently wrong | right once decidable |
|---|---|---|---|---|---|---|
| Single-scan place recognition | distinct | 16.8 % | 0.2 % | 83.0 % | 0.0 % | 13.1 % |
| | identical | 0.1 % | 0.2 % | 99.7 % | 0.0 % | 0.0 % |
| Appearance over time | distinct | 84.3 % | 12.2 % | 3.5 % | 9.9 % | 87.8 % |
| | identical | 13.9 % | 49.8 % | 36.3 % | 0.0 % | 50.7 % |
| Lift height changes only | distinct | 26.3 % | 0.0 % | 73.7 % | 0.0 % | 100 % |
| | identical | 26.3 % | 0.0 % | 73.7 % | 0.0 % | 100 % |
| **Appearance + height (mfslam)** | distinct | **93.2 %** | 3.4 % | 3.4 % | 3.2 % | **100 %** |
| | identical | 35.4 % | 44.9 % | 19.7 % | **0.0 %** | **100 %** |

An answer is the most likely floor when it leads the next by 0.05 in
probability; "confidently wrong" is a wrong floor above 0.9, which a robot
would act on; "right once decidable" counts from the second lift ride, when
the height changes alone fix the floor (+3 m then -6 m can only be 1 -> 2 -> 0).

Numbers with floor-to-floor alignment in the mapping run (section 6). The
survey map changes a little, so every row moves a little; on identical floors,
before the rides decide, every method is at chance either way (mfslam 47 % right
before the alignment, 35 % with it, both never confidently wrong).

- On **distinct** floors, appearance alone gets most of the way (84 %) but is
  confidently wrong 10 % of the time (a corridor stretch of one floor looks
  like another's). Adding the lift height changes brings it to 92 % and 100 %
  once the rides decide.
- On **identical** floors, appearance cannot know, and it is right about as
  often as chance. mfslam is not better than chance *before* the floor can be
  known (its "wrong" answers are weak leanings, never above 0.9), but it is
  **never confidently wrong**, and it is right 100 % of the time from the
  moment the height history decides it.
- The 3.2 % confidently wrong on distinct floors is latency: right after
  arriving on a floor, the lift ride is confirmed only once the height has
  settled (a few seconds), and until then the belief stays on the old floor.

## 4. Gazebo: slam_toolbox and RTAB-Map

The `Benchmark` workflow runs mfslam, slam_toolbox (online async, settings
matched to mfslam's: 5 cm cells, 12 m range, keyframes every 0.3 m / 0.2 rad)
and RTAB-Map (2D LiDAR mode, ICP registration, 3-DoF) on the full Gazebo tour
(floors 0 -> 1 -> 2 -> 0). The comparison table is written by
`eval/compare.py` into the workflow's summary and its `benchmark` artifact.

Full tour, 5 runs per system (seeds 1-5: each seed changes Gazebo's sensor
noise; Benchmark workflow run 49779606895, commit 54411b0). Mean ± standard
deviation over the 5 runs (`eval/aggregate_runs.py`):

| system | ATE RMSE (m) | ATE max (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor labels | map score (F1) |
|---|---|---|---|---|---|---|
| mfslam | **0.032 ± 0.004** | **0.104 ± 0.020** | **0.45 ± 0.25** | **1.51 ± 0.19** | **99.4 ± 0.1 %** (0-1-2-0 in all 5) | **0.966 ± 0.006** (one map per floor) |
| slam_toolbox | 0.051 ± 0.003 | 0.209 ± 0.030 | 2.77 ± 0.02 | 2.91 ± 0.05 | none | 0.956 ± 0.004 (one map for all floors) |
| RTAB-Map | 0.91 ± 0.53 | 1.68 ± 0.79 | 5.7 ± 2.5 | 2.98 ± 0.40 | none | 0.39 ± 0.17 (one map for all floors) |
| wheel odometry | 5.98 | 9.24 | 10.6 | | none | |

mfslam's row is from Benchmark workflow run 50095936844 (commit 07ebccf, the
floor tracker of section 7, before floor-to-floor alignment); the other systems' rows are from run 49779606895
(commit 54411b0). mfslam on that earlier run: 0.030 ± 0.004 m, max 0.091 m,
yaw 0.43 deg, RPE 1.49 %, 99.5 % labels, map 0.970 ± 0.001. At Gazebo's
barometer noise (2 Pa, about 0.17 m) the new tracker keeps the default
windows; the difference is in the spread of Gazebo runs, except floor 2 of
seed 1 (map score 0.934, the others 0.951-0.973).

Rerun with floor-to-floor alignment (Benchmark run 50466766841, commit
d6599ec): ATE 0.063, 0.031, 0.024, 0.027, 0.032 m (0.035 ± 0.016), max
0.397, 0.117, 0.064, 0.110, 0.172 m, floors 0-1-2-0 in all 5 (99.4-99.5 %).
Four runs are as good or better; seed 1 is worse (0.063 m, against 0.025 and
0.037 m on the two earlier runs), more than the earlier run-to-run spread.
Whether a wrong floor match caused it is not checked yet (the run's files
could not be downloaded here); the table keeps the run before alignment.

Per run, ATE RMSE (m): mfslam 0.037, 0.032, 0.036, 0.029, 0.027 (earlier
run: 0.025, 0.032, 0.034, 0.031, 0.026);
slam_toolbox 0.051, 0.047, 0.051, 0.051, 0.055; RTAB-Map 1.495, 1.348, 0.615,
0.217, 0.884.

ATE after 4-DoF alignment, x-y-yaw only. mfslam's map score is the mean over
its three floor maps (precision 1.000); the 2D baselines
make one grid for the whole building, scored against the walls of all floors.
The first single run (workflow run 49578646798) gave mfslam 0.026 m,
slam_toolbox 0.052 m and RTAB-Map 0.200 m: within the spread above for the
first two, but RTAB-Map's single run was its best case. With height, mfslam's
full 4-DoF ATE is 0.051-0.066 m (z RMSE 0.040-0.060 m). The 0.5 % unlabelled
samples are lift rides.

What this shows, and what it does not:

- In this building slam_toolbox does **not** lose its heading at the lift, as
  the floor-unaware methods do in the core simulator: here the floors share
  the outer walls and the lift is an open platform, so the walls it saw before
  the ride are still in view after it. Its cost is the one merged map (the
  three floors drawn on top of each other, no floor labels, nothing a planner
  could use per floor), 1.6 times mfslam's ATE and six times its yaw error.
- RTAB-Map (2D ICP mode) varies a lot from run to run (ATE 0.22 to 1.50 m)
  and its merged grid is blurred. We did not study why beyond these numbers.
- mfslam's run-to-run spread is a few millimetres; its lead over slam_toolbox
  (0.032 vs 0.051 m) is larger than either spread.

## 5. Real data: MIT Stata Center (two logs)

Public data, no robot of ours: the MIT Stata Center dataset [Fallon et al.,
IJRR 2013, CC BY 3.0], recorded on a PR2 in 2012. We use the base Hokuyo
UTM-30LX (2D, 270 deg, 30 m, 40 Hz, kept at 10 Hz), the wheel odometry and the
torso IMU. The ground truth (about 2 cm, from the floor plans) exists only for
the parts of each log on the starting floor (floor 2), so position error is
scored there; the floor sequence is checked against the log's description.

The PR2 has no barometer. Its height signal is made from the torso IMU with
the constraint a wheeled robot on flat floors gives: while the wheels turn,
the vertical speed is zero. Height can change only while the wheels are still
(standing, or riding the lift); within each standstill the vertical
acceleration is integrated with zero velocity at both ends
(`eval/real/stata_export.py`). This is not causal within a standstill: the
height of a ride is known when the robot drives off the lift. A barometer
would give it during the ride.

`Real data` workflow (run 49785219890, commit ced68f2), log
2012-01-27-07-37-01 (floors 2 -> 3 -> 2, 408 s, 100 m of path with ground
truth):

| system | ATE RMSE (m) | ATE max (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor sequence |
|---|---|---|---|---|---|
| mfslam | **0.110** | **0.225** | **0.66** | **1.66** | 2 -> 3 -> 2, right |
| mfslam, no building-grid prior | 0.110 | 0.225 | 0.66 | 1.66 | 2 -> 3 -> 2, right |
| 2D SLAM, one map (mfslam's front end, floor-unaware) | 0.878 | 2.436 | 2.98 | 1.87 | none |
| wheel odometry | 3.046 | 9.415 | 11.57 | 2.45 | none |

The IMU height signal measured the rides as +5.20 m and -5.20 m, and mfslam
found both floor changes (162.8-165.3 s and 289.8-292.3 s) and came back to
its floor 2 map. The floor-unaware 2D SLAM keeps one map and loses 0.9 m.
The grid prior changes nothing on this log (Stata's walls are not on one grid,
so the prior found almost no aligned walls: 4 grid edges).

Rerun with floor-to-floor alignment (run 50466768544, commit d6599ec): the
same numbers. It found no match between floors 2 and 3 (0 edges): their 2D
scans do not look alike, and nothing wrong was added.

### A long log: 2012-04-04-07-15-50 (floors 2 -> 6 -> 2)

`Real data` workflow (run 50465746138, commit 6c135f6, before floor-to-floor
alignment; the rerun with it was refused by the download quota): 41.6 GB,
1469 s, an 18 m lift ride up to floor 6, about 20 minutes there, the ride
back down, and 112 m of path with ground truth on floor 2 (the first 2
minutes and the last 2).

| system | ATE RMSE (m) | ATE max (m) | yaw RMSE (deg) | floor sequence |
|---|---|---|---|---|
| mfslam | 9.559 | 15.360 | 10.23 | 2 -> 6 -> 2, right (100 % of labels) |
| mfslam, no building-grid prior | **6.420** | **9.243** | **4.74** | 2 -> 6 -> 2, right (100 %) |
| 2D SLAM, one map (floor-unaware) | 33.478 | 67.351 | 71.82 | none |
| wheel odometry | 71.149 | 81.167 | 14.91 | none |

- Floors: the IMU height measured the rides as +18.25 m and -18.18 m, and
  both floor changes were found; every on-floor label is right.
- Position: far worse than on the first log. The error is scored on floor 2
  only, before and after the 20 minutes on floor 6, so it measures whether the
  robot came back into its floor 2 map at the right place. With wheel
  odometry that is off by 71 m over the log, it did not, by 6-10 m. The 2D
  SLAM, which draws floor 6 into the same map, is off by 33 m.
- The grid prior makes it worse here (9.6 m against 6.4 m): Stata's walls do
  not follow one grid, and on this long log it found 18 grid edges that pulled
  the wrong way.
- Not known yet: why the return to floor 2 was not fused (the run's map
  files could not be downloaded here). The workflow now prints how many times
  a floor map was rejoined, for the next try.

Still not done: log 2012-04-03-07-28-17 (the download quota refused it on
every try), and slam_toolbox / RTAB-Map on this data (they need the log as a
ROS 2 bag).

## 6. Second building: a switchback stair (core simulator, 5 seeds)

A different building (`mfslam_run_sim --stairs`): 4 floors of uneven height
(a 4.2 m lobby, then 3.2 m), the office layout with different furniture per
floor, and an enclosed switchback stairwell: two half flights per floor with
a 3.5 m landing between them. The tour climbs 0 -> 1 -> 2 -> 3 one floor at a
time, walks each floor, then goes down 3 -> 1 in one go (past the floor 2
landing) and 1 -> 0. The stairs are kinematic (the sensor stays level, as on a
carried or legged platform), and the barometer has the same noise as in
section 1.

First run: every landing became a floor (7 floors, 31 % of floor labels
right). A landing is level for about 12 s while the robot walks across it,
and each half flight (1.6-2.1 m) is above the 1.5 m floor-change threshold.
Fix (`FloorTracker`, `landing_time`): a transition with planar motion while
the height changed (stairs) must stay level for 15 s before it closes; lift
rides keep the 2 s settle. A test with the same landings
(`testSwitchbackLandings`) fails without it. The sections above are
unchanged by it (no planar motion in a lift).

`eval/sim_benchmark.py --stairs`, seeds 1-5:

| system | ATE xy RMSE (m) | worst seed (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor labels | map score F1 | worst map |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 9.334 | 9.340 | 60.28 | 2.07 | n/a | 0.063 | 0.059 |
| 2D SLAM, one map (floor-unaware) | 0.031 | 0.045 | **0.18** | **0.72** | n/a | 0.964 | **0.952** |
| mfslam without loop closure | 0.038 | 0.051 | 0.36 | 0.89 | 87.5 % (98.3 %) | 0.972 | 0.940 |
| mfslam without grid prior | 0.045 | 0.060 | 0.47 | 0.84 | 87.5 % (98.3 %) | 0.975 | 0.946 |
| mfslam without floor-to-floor alignment (first version) | 0.050 | 0.134 | 0.41 | 0.84 | 87.5 % (98.3 %) | 0.940 | 0.483 |
| mfslam | **0.029** | **0.042** | 0.38 | 0.84 | 87.5 % (98.3 %) | **0.974** | 0.938 |

Medians over seeds (floor labels: worst seed, online; in brackets, at the
arrival times the tracker refines afterwards). The first version is the run
with the floor tracker of section 7 and without floor-to-floor alignment
(`--no-cross-floor`, same numbers).

- Floors: the visited sequence is right on all 5 seeds (0, 1, 2, 3, 1, 0).
  Online labels lose the 15 s wait after each stair arrival (87.5 %); with the
  refined arrival times they are 98.3 %.
- In the first version the floor-unaware 2D SLAM tracked better (0.031
  against 0.050 m). mfslam's floors were joined only through the stairwell
  ride, so each floor sat 0.1-0.3 m off the others (per-floor offsets in y,
  seed 1). The map score aligns the whole run at once, so an offset floor
  scored low (worst 0.483) even when its map was sharp. The 2D SLAM did not
  have this problem here: the stairwell keeps walls in view the whole way
  (in section 1 the closed lift hid them, and it lost 8.7 m), and all floors
  share one layout, so matching floor 3 against floor 0's map works.
- **Floor-to-floor alignment.** Walls that run through every floor (the
  stairwell, the lift shaft, the outer walls) look the same in the 2D scans
  of keyframes stacked above each other. Every 5th keyframe, and the first
  one after a floor change, is matched (ICP, the loop closure check with a
  lower inlier fraction, 0.6, since the furniture differs) against the
  nearest keyframe of each other floor within 1 m of its estimate. A match
  adds an x, y, yaw edge between the two floors (sigma 0.1 m, 0.02 rad), with
  no height information; corrections over 1 m or 0.1 rad are rejected
  (`cross_floor_alignment`, `--no-cross-floor`; test
  `testCrossFloorAlignment`: a 0.4 m odometry jump in a lift ride stays in a
  floor visited once without it, 0.39 m RMSE, and is taken out with it,
  0.014 m).
- With it mfslam tracks better than the 2D SLAM (0.029 m, worst seed 0.042
  m) and its floor maps score 0.974 (worst 0.938, from 0.483), while still
  telling the floors apart. Loop closure and the grid prior matter less once
  the floors hold each other (worst seed 0.051 and 0.060 m without them,
  against 0.133 and 0.296 m before).
- It assumes floors share some walls. In a building whose floors share none,
  the matches fail and nothing is added; floors that share walls but differ
  elsewhere give matches only where the walls dominate the scan.

## 7. Barometer noise and drift (core simulator, 5 seeds)

How much the barometer can be off before the floor labels go wrong.
`eval/baro_sweep.py` runs mfslam with the barometer's white noise changed
(0.05 to 0.6 m at 20 Hz, drift 2 m/h) and then its weather-like drift changed
(0 to 50 m/h, noise 0.15 m), in both buildings. 1 hPa is about 8 m of height;
a fast weather change is 1-2 hPa per hour (8-16 m/h); a consumer barometer
has 0.05-0.1 m of noise after its own filtering, 0.3 m and more without it.

First run (floor tracker of sections 1-6: fixed windows, no drift correction):

| building | barometer | floor labels, median (worst seed) | sequence right | ATE xy (m), median | keyframes |
|---|---|---|---|---|---|
| lift | 0.15 m, 2 m/h | 99.4 % (99.4 %) | 5/5 | 0.016 | 666 |
| lift | 0.3 m | 88.4 % (73.3 %) | 5/5 | 0.077 | 136 |
| lift | 0.45 m | 55.5 % (46.0 %) | 2/5 | 0.160 | 48 |
| lift | 0.6 m | 45.2 % (33.5 %) | 3/5 | 0.153 | 24 |
| lift | 50 m/h | 99.5 % (84.1 %) | 4/5 | 0.017 | 649 |
| stairs | 0.15 m, 2 m/h | 87.5 % (87.5 %) | 5/5 | 0.050 | 922 |
| stairs | 0.3 m | 72.0 % (68.8 %) | 3/5 | 0.174 | 186 |
| stairs | 0.45 m | 52.4 % (30.7 %) | 0/5 | 0.198 | 38 |
| stairs | 0.6 m | 40.4 % (25.8 %) | 0/5 | 0.331 | 22 |
| stairs | 20 m/h | 68.3 % (68.3 %) | 0/5 | 0.085 | 903 |
| stairs | 50 m/h | 68.2 % (66.9 %) | 0/5 | 0.080 | 902 |

Two failures:

- **Noise.** The vertical speed is the slope over 2 s. For white noise sigma
  at rate r, the slope over T seconds has a standard deviation of
  sigma * sqrt(12 / (r T^3)), 0.14 m/s for 0.5 m at 20 Hz: the same as the
  0.15 m/s that opens a transition. The tracker then believes the robot is
  between floors most of the time, and mfslam makes no keyframes while it
  does (24 instead of 666), so its map and its trajectory go too.
- **Drift on stairs.** The height change of a transition compares the level
  before with the level after. On the switchback stair they are about a
  minute apart (the climb, the landings and the 15 s wait), so 20 m/h of
  drift adds 0.3 m to every floor change. Climbing floor by floor and then
  going down three floors in one go, the error adds up until the last level
  no longer matches (tolerance 0.8 m) and a new floor is created. Lift rides
  are short, so the lift building takes 20 m/h.

Fixes in `FloorTracker` (both on by default; `floor_adaptive_windows` in the
ROS 2 node, `--fixed-windows` in `mfslam_run_sim`):

- **Noise-adaptive windows.** While the robot is level, the noise is estimated
  from consecutive samples (median absolute difference / (0.6745 sqrt 2), last
  30 s) and the rate from the median sample interval. Both slope windows are
  lengthened until their noise is at most a third of the threshold they are
  compared with (v_start 0.15 m/s, v_end 0.06 m/s), up to 8 s and 15 s. At
  0.15 m and 20 Hz the defaults (2 s, 4 s) already meet this, so sections 1-6
  are unchanged. A transition that has not moved half a floor no longer waits
  for the 15 s landing time before it closes (it is noise, not a landing).
- **Drift correction.** On a floor the true height is constant, so the slope
  of the altitude over the last 120 s on that floor (at least 30 s) is the
  drift. The height change of a transition is corrected by the drift over the
  time between the middles of the two level averages. The history starts
  again on each new floor.

With both (`eval/baro_sweep.py`, 5 seeds per setting; rerun with floor-to-floor
alignment, section 6: same floor labels and keyframes, ATE lower on the stairs):

| building | barometer | floor labels, median (worst seed) | sequence right | ATE xy (m), median | keyframes |
|---|---|---|---|---|---|
| lift | 0.05 m | 99.5 % (99.5 %) | 5/5 | 0.014 | 670 |
| lift | 0.15 m | 99.4 % (99.4 %) | 5/5 | 0.015 | 666 |
| lift | 0.3 m | 98.8 % (98.7 %) | 5/5 | 0.016 | 645 |
| lift | 0.45 m | 97.8 % (97.7 %) | 5/5 | 0.016 | 621 |
| lift | 0.6 m | 96.9 % (96.8 %) | 5/5 | 0.018 | 617 |
| lift | 0 / 8 / 20 / 50 m/h | 99.4-99.5 % (99.4 %) | 5/5 | 0.014-0.016 | 666-667 |
| stairs | 0.05 m | 87.5 % (87.5 %) | 5/5 | 0.028 | 931 |
| stairs | 0.15 m | 87.5 % (87.5 %) | 5/5 | 0.029 | 923 |
| stairs | 0.3 m | 86.0 % (85.5 %) | 5/5 | 0.039 | 890 |
| stairs | 0.45 m | 86.2 % (85.5 %) | 5/5 | 0.033 | 887 |
| stairs | 0.6 m | 85.7 % (85.4 %) | 5/5 | 0.031 | 894 |
| stairs | 0 / 8 / 20 m/h | 87.5 % (87.5 %) | 5/5 | 0.028-0.029 | 922-925 |
| stairs | 50 m/h | 87.3 % (86.2 %) | 5/5 | 0.027 | 918 |

- The floor sequence is right in every run, up to 0.6 m of noise and 50 m/h of
  drift. The labels lose 1-3 points at high noise because the longer windows
  confirm each change later (the score gives 5 s of grace).
- With fixed windows and drift correction only, the stairs building takes
  20 m/h (5/5 sequences) but not the noise (0/5 from 0.45 m): the two fixes
  answer the two failures separately.
- Stairs labels stay at 87.5 % online for the reason in section 6 (the 15 s
  wait after each stair arrival); 98.3 % at the refined arrival times.
- Unit tests: `testNoisyBarometer` (0.5 m noise: three rides right, level
  over 85 % of the time, noise estimated within 0.1 m) and `testDriftOnStairs`
  (30 m/h: without the correction the descent opens a new floor).

**Run time.** Processing per LiDAR scan (barometer samples included), one
core of the CI-class Xeon, over all sweep runs: median 0.25-0.31 ms, mean
0.8-0.9 ms, 95th percentile 2.6-5.6 ms, worst 80 ms (an optimisation after a
loop closure); at 10 Hz this is under 1 % of one core on average
(`timing.txt` from `mfslam_run_sim`).

## Demo

`docs/media/floor_change_demo.mp4` (45 s, 10x): the run as mfslam saw it,
online: the current floor's map growing, the three floor maps, the estimated
height and each floor change as it is detected
(`scripts/render_demo.py`).

A rendered 3D version of the same kind of run (Blender: the floors, the lift,
the robot and its LiDAR, the maps growing, with an overlay) is made by
`scripts/demo3d/render.sh`; see `scripts/demo3d/README.md`.

## Limits

- Mostly simulation (two building layouts, two real logs), a perfect lift,
  kinematic stairs, flat floors, a level LiDAR, no people or doors.
- The floor-unaware baselines fail mostly for the reason they are not built
  for this case; the comparison shows that floor awareness is needed, not
  that mfslam's scan matching is better.
- KISS-ICP is a 3D method used on 2D data.
- Both simulated buildings repeat one layout on every floor, which suits
  floor-to-floor alignment more than most real buildings would; on the Stata
  log the floors differ.

## Reproduce

```bash
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
pip install kiss-icp                                   # optional
eval/sim_benchmark.py --out sim_benchmark              # section 1 (seeds 1-5)
eval/sim_benchmark.py --out sim_benchmark_identical --identical --seeds 1 2 3 --systems odometry slam2d mfslam
eval/floor_id_benchmark.py --out floor_id              # section 3
eval/sim_benchmark.py --out sim_benchmark_stairs --stairs --systems odometry slam2d mfslam_noloops mfslam_nogrid mfslam_nocross mfslam  # section 6
eval/baro_sweep.py --out baro_sweep && eval/baro_sweep.py --stairs --out baro_sweep_stairs   # section 7 (--fixed-windows: before)
mfslam_run_sim run 1 --save-scans && scripts/render_demo.py run demo.mp4
# section 4: Actions -> Benchmark -> Run workflow (route full; systems, e.g. ["mfslam","slam_toolbox"])
scripts/demo3d/render.sh demo3d_out                    # the 3D video (Blender; a GPU helps)
```

## References

- I. Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP", RA-L 2023.
- S. Macenski, I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", JOSS 2021.
- M. Labbé, F. Michaud, "RTAB-Map as an open-source lidar and visual SLAM library for large-scale and long-term online operation", JFR 2019.
- G. Kim, A. Kim, "Scan Context", IROS 2018.
- M. Fallon, H. Johannsson, M. Kaess, J. Leonard, "The MIT Stata Center dataset", IJRR 2013.
- M. Fallon, H. Johannsson, J. Brookshire, S. Teller, J. Leonard, "Sensor fusion for flexible human-portable building-scale mapping", IROS 2012 (online multi-floor mapping with a 2D LIDAR, IMU and barometer; floor identity from the barometer).
- M. Karg, K. Wurm, C. Stachniss, K. Dietmayer, W. Burgard, "Consistent mapping of multistory buildings by introducing global constraints to graph-based SLAM", ICRA 2010.
- A. Özkil et al., "Mapping of multi-floor buildings: a barometric approach", 2011.
- D. Jung, C. Kim, J. Cho, S. Kim, "MuNES: Multifloor navigation including elevators and stairs", arXiv 2402.04535, 2024.
- H. Bavle et al., "S-Graphs 2.0", arXiv 2502.18044, 2025.
- Y. Zhang, S. Schwertfeger, "Differential barometric altimetry for submeter vertical localization and floor recognition indoors", arXiv 2601.02184, 2026.
