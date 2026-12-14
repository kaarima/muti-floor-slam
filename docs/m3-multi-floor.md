# M3 – Multi-floor: design notes

## 4-DoF pose graph (`pose4d.hpp`, `pose_graph4d.hpp`, `optimizer4d.hpp`)
- State per keyframe: x, y, z, yaw. Roll and pitch are observable from gravity
  (IMU), so for a ground robot only these four drift (same choice as the 4-DoF
  loop closure of VINS-Mono).
- Edge error = the 2D g2o error plus `e_z = (z_j - z_i) - z_z`. Rotations are
  about z only, so z decouples from the planar part.
- The GN/LM engine is one template (`detail/graph_optimizer.hpp`) used by the 2D
  and the 4-DoF graphs. 2D results are bit-identical to before the refactor.
- Robust kernels apply to every non-odometry edge (Loop and InterFloor) by
  default.

## Floor-change detection (`floor_tracker.hpp`)
- Barometric altitude: ~0.1-0.3 m noise and drift of metres per hour with the
  weather. Absolute altitude is never used to identify a floor; only the height
  change across a transition, which takes tens of seconds and is drift-free in
  practice.
- Vertical speed = least-squares slope over 2 s. A transition opens at
  |v_z| > 0.15 m/s and closes after the 4 s slope stays < 0.06 m/s for 2 s.
  Transitions that have not moved half a floor (0.75 m) within 20 s are
  cancelled: before this rule, slow drift during a long "transition" opened by
  noise produced false floor changes.
- Start and end are refined on the 1 s smoothed altitude (last time within
  15 % of dz of the old level, first time within 15 % of the new one), so the
  reported window is slightly inside the true one.
- Floor identity: a table of floor heights relative to the first floor. The new
  height = height(previous floor) + dz is matched to known levels within
  0.8 m, otherwise a new floor is created (ids grow upwards / downwards from 0
  and never change; `rank()` orders by height). Irregular heights (lobby,
  basement) work without a nominal floor height.
- Elevator vs stairs: planar motion during the transition (< 1 m: elevator).
- Synthetic results: 20/20 building tours fully correct at 0.15 m and 0.3 m
  noise with 6 m/h drift, 18/20 at 0.5 m; no false events in 95 min on one
  floor at 0.3 m noise, 6 m/h drift, with a 0.6 m ramp.

## Multi-floor SLAM (`multi_floor_slam.hpp`)
- One 4-DoF graph for the whole building; every keyframe has a floor id from
  the tracker. Per floor: its own loop detector and keyframe list. The local
  map for scan matching only uses the current floor's keyframes near the robot.
  Floors with identical layouts are therefore never matched with each other
  (the test building has three identical floors).
- Same-floor edges constrain z to stay level (sigma 2 cm).
- Transitions: wheel odometry only (the LiDAR sees a moving cabin or a
  stairwell), no keyframes. The first keyframe after is linked to the last one
  before by an InterFloor edge: planar motion from odometry, z = measured dz
  (sigma 0.15 m).
- Transition detection lags by about the slope window. With odometry, ICP
  corrections > 0.15 m or 0.1 rad per scan are rejected, which keeps cabin
  scans from being matched against the floor map in the meantime.
- Online floor fusion on a floor seen before:
  1. on arrival, relocalise against that floor's keyframes within 4 m of the
     odometry estimate;
  2. if that fails, every new keyframe tries Scan Context over the whole floor
     (no position prior) + ICP verification;
  3. until fused, the visit is tracked on its own keyframes only;
  4. on success the segment since arrival is moved rigidly onto the old map
     before optimising (otherwise the robust kernel treats a correct but large
     correction as an outlier);
  5. if the correction is more than 3 sigma of the transition noise, the
     transition odometry was wrong: the InterFloor edge keeps its dz but loses
     its planar information. Without this, a 20 deg slip on the stairs bent the
     floor the robot came from by 4.4 m.
- Synthetic results (3 identical office floors, ~450 s, wheel odometry with 2 %
  scale error and heading bias, LiDAR noise 2 cm, barometer 0.15 m noise and
  2 m/h drift): floor events and all keyframe floor labels correct, no
  cross-floor loop closures, ATE 3-5 cm (odometry: 8 m), z error < 3 cm.
  Stairs with a 1.7 m / 20 deg odometry slip: fused by appearance, final error
  6 mm, floor maps within 3.5 cm / 16 cm.

## Known limitations
- Floor 2 in the test is only driven out and back along a 27 m corridor where
  ICP is degenerate along the axis; it drifts up to ~0.2 m. Weighting the
  keyframe odometry edges with the ICP Hessian (instead of a fixed matrix)
  should help.
- Floor identity relies on the barometer. A floor reached without a detected
  transition, or a failed barometer, would be mislabelled. This is the job of
  the next item (appearance-based floor identification with identical-floor
  disambiguation).
- Nothing here has seen real sensor data yet.
