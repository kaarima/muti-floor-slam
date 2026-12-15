# M5 – Evaluation

## Trajectory (eval/evaluate.py)

ATE and RPE after a 4-DoF alignment (yaw + x, y, z, no scale), floor label
accuracy. See the module docstring of `eval/mfslam_eval/trajectory.py`.

## Map quality (eval/map_quality.py)

ATE alone misses map errors that matter for navigation: a short heading
error leaves a second copy of a wall, a corridor that drifts by 15 cm makes
its walls 30 cm thick, and none of this moves the trajectory RMSE much.
So every saved map (ROS map_server format) is compared with the true walls of
its floor, given as line segments.

- **Precision**: fraction of occupied cells within `tolerance` (default 0.1 m)
  of a true wall surface. Ghost walls, smeared walls and clutter lower it.
- **Recall**: fraction of the *observed* true wall length that has an occupied
  cell within the tolerance. A wall sample counts as observed if the map knows
  any cell (free or occupied) within tolerance + one cell of it, so rooms the
  robot never looked into don't count as missing walls.
- **Completeness**: the same over all walls (depends on the route, not on the
  SLAM system; reported, not used for the score).
- **Map score = F1** of precision and recall: one number per map, 1 for a
  perfect map, low when walls are doubled (precision) or missing (recall).
- Mean / RMS distance of the occupied cells to the nearest wall surface.

Decisions:

- **Walls as segments, not a ground-truth grid.** Both the core simulator and
  the Gazebo world are built from `sim/layouts/office_floor.txt` plus furniture,
  so the exact walls are known; a rasterised ground-truth grid would add its
  own discretisation error. Walls have a thickness (0.1 m in Gazebo, 0 in the
  core simulator) and distances go to the surface.
- **Same alignment as the ATE.** The map is in the SLAM map frame (the first
  pose); it is moved into the world frame with the 4-DoF alignment of the
  estimated trajectory to ground truth. Aligning the map to the walls on its
  own (ICP) would hide a map that is consistently rotated against the
  trajectory.
- **Exact neighbourhood test**: for recall, every cell in a window around a
  wall sample is checked by centre distance (no dilation approximation).
- Reading maps follows map_server (p = (255 - v) / 255, thresholds from the
  YAML), except that 205 in trinary mode is always unknown: our maps and
  map_saver write unknown as 205, and with `free_thresh: 0.25` it would read as
  free (205 means p = 0.196).
- Related work: Santos et al., "An evaluation of 2D SLAM techniques available
  in ROS", SSRR 2013, measure occupied-cell error against a ground-truth grid
  (k-nearest distance); our mean/RMS error is the same idea against segments.

## Results

Core simulator (`scripts/sim_check.sh`, seed 1, run in CI; floors 0 -> 1 -> 2 -> 0,
446 s, 198 m of path):

| floor | map score (F1) | precision | recall | completeness | mean cell error |
|---|---|---|---|---|---|
| 0 | 0.954 | 0.997 | 0.915 | 0.575 | 0.031 m |
| 1 | 0.888 | 0.887 | 0.889 | 0.617 | 0.049 m |
| 2 | 0.974 | 1.000 | 0.950 | 0.696 | 0.023 m |

Trajectory: ATE 0.058 m (xy 0.035 m), floor labels 99.4 %, wheel odometry
alone 4.2 m. Seeds 2 and 3: F1 0.898-0.970.

Gazebo (CI check, short tour floors 0 -> 1 -> 0, walls 0.1 m thick): floor 0
F1 0.941 (precision 0.999, recall 0.890), floor 1 F1 0.940 (precision 1.000,
recall 0.887), mean cell error 1 cm; ATE 0.054 m (xy 0.032 m). The CI check
requires F1 >= 0.85 on every floor, the core simulator check too.

Floor 1's low precision in the core simulator was first taken for corridor
drift. It is not: each floor reached by lift inherits a small heading error
from the ride (floor 1 about +0.17 degrees, floor 2 about -0.14), a rigid
rotation of the whole floor that puts walls far from the lift 0.1-0.2 m off
and draws them twice. The trajectory ATE (3.5 cm in xy) barely shows it; the
map score does.

Fix (2026-12-15): a building-grid heading prior (`core/src/manhattan.cpp`,
`MultiFloorSlam::addGridEdge`). Every keyframe's dominant wall direction
(modulo 90 degrees, from PCA normals of straight patches) is estimated; the
building's grid direction is fixed from the first 30 such keyframes'
online estimates; later keyframes that agree with it within 2 degrees get a
yaw-only `Heading` edge from node 0 (sigma from the estimate, Cauchy kernel).
Fixing the direction from online estimates matters: recomputing it from the
optimised yaws left a free rotation of the whole building (the graph's
heading is only loosely held by odometry), which made things worse.

After the fix, seed 1: F1 0.961 / 0.964 / 0.975 (floor 1: 0.888 -> 0.964), ATE
0.051 m (xy 0.021 m). Five seeds: every map of every seed 0.958 or more (without
the prior: worst 0.799). The CI threshold is now F1 >= 0.93 per floor.
Baselines, identical floors and floor identification: `docs/results.md`.
