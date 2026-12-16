#pragma once
// The simulated 3-floor office building shared by the simulator tools
// (mfslam_run_sim, mfslam_floor_id_sim): same layout and furniture as the
// Gazebo world, wheel odometry model, TUM output.

#include <array>
#include <cmath>
#include <iomanip>
#include <ostream>
#include <random>
#include <vector>

#include "mfslam/synthetic.hpp"

namespace mfslam::sim {

inline constexpr double kFloorHeight = 3.0;

// Same as FLOOR_EXTRAS in sim/generate_world.py (x0, y0, x1, y1).
inline const std::vector<std::vector<std::array<double, 4>>> kFloorExtras = {
    {{5.0, 6.0, 5.6, 6.3}, {14.0, 10.0, 15.0, 11.0}},
    {{17.0, 7.7, 17.8, 8.0}, {26.0, 6.0, 26.5, 6.4}},
    {{9.0, 7.7, 9.4, 8.0}, {20.0, 2.0, 21.0, 3.0}},
};

/// The 3-floor building; identical: no per-floor furniture, so every floor
/// looks the same.
inline MultiFloorWorld building(bool identical = false) {
  MultiFloorWorld w;
  for (std::size_t k = 0; k < kFloorExtras.size(); ++k) {
    SegmentMap m = SegmentMap::officeFloor();
    if (!identical)
      for (const auto& r : kFloorExtras[k]) m.addRectangle(r[0], r[1], r[2], r[3]);
    w.floors.push_back(m);
    w.floor_heights.push_back(kFloorHeight * static_cast<double>(k));
  }
  return w;
}

/// Wheel odometry with scale errors, drift and noise (as in the core tests).
inline std::vector<SE2> wheelOdometry(const std::vector<TimedPose>& truth, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<SE2> odom = {truth.front().pose.planar()};
  for (std::size_t i = 1; i < truth.size(); ++i) {
    const SE2 d = truth[i - 1].pose.planar().between(truth[i].pose.planar());
    const double dist = d.translation().norm();
    odom.push_back(odom.back() * SE2(d.x() * 1.02 + 0.01 * dist * n(rng), d.y() + 0.01 * dist * n(rng),
                                     d.theta() * 1.01 + 0.01 * dist + 0.005 * std::abs(d.theta()) * n(rng)));
  }
  return odom;
}

inline void writeTum(std::ostream& out, double t, double x, double y, double z, double yaw) {
  out << std::fixed << std::setprecision(6) << t << ' ' << x << ' ' << y << ' ' << z << " 0 0 "
      << std::setprecision(9) << std::sin(yaw / 2) << ' ' << std::cos(yaw / 2) << '\n';
}

/// The mapping tour: a room and the corridor on floor 0, up to floor 1, up to
/// floor 2, back down to floor 0 (lift at the west end of the corridor).
inline std::vector<TimedPose> buildingTour() {
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({1, 7}).wait(3).elevator(kFloorHeight).wait(4);
  b.drive({25, 7}).drive({1, 7}).wait(3).elevator(kFloorHeight).wait(4);
  b.drive({28, 7}).drive({1, 7}).wait(3).elevator(-2 * kFloorHeight).wait(4);
  b.drive({15, 7}).drive({1, 7.2}).wait(2);
  return b.samples();
}


// ---------------------------------------------------------------------------
// Second building: stairs instead of a lift.
//
// Four floors with uneven heights (a 4.2 m lobby, then 3.2 m), the office
// layout of the first building, and a stairwell added at the east end of the
// corridor (x 30..35, y 3.5..10.5; door at x = 30, y 6..8 on every floor).
// The stairs are switchbacks: a flight east along y = 5.25 (x 31 -> 34), a
// landing, a flight west along y = 8.75 (x 34 -> 31); each flight climbs half
// a floor. Between floors the LiDAR sees the stairwell's walls, which are the
// same between every pair of floors. The motion is kinematic: the scan stays
// horizontal on the stairs (a legged robot or a carried sensor, not a wheeled
// robot), and the steps themselves are not in the 2D map.

inline const std::vector<double> kStairsFloorHeights = {0.0, 4.2, 7.4, 10.6};

// Furniture of the fourth floor (the first three as in the lift building).
inline const std::vector<std::array<double, 4>> kFourthFloorExtras = {{3.0, 9.5, 3.6, 10.5}, {22.0, 2.0, 23.0, 2.6}};

/// The stairwell walls: enclosure, the wall at x = 30 (closed between floors),
/// and the wall between the two flights.
inline SegmentMap stairwellWalls(bool with_door) {
  SegmentMap m;
  m.addSegment({30.0, 3.5}, {35.0, 3.5});
  m.addSegment({35.0, 3.5}, {35.0, 10.5});
  m.addSegment({35.0, 10.5}, {30.0, 10.5});
  if (with_door) {
    m.addSegment({30.0, 3.5}, {30.0, 6.0});
    m.addSegment({30.0, 8.0}, {30.0, 10.5});
  } else {
    m.addSegment({30.0, 3.5}, {30.0, 10.5});
  }
  m.addSegment({31.5, 7.0}, {33.5, 7.0});
  return m;
}

/// The 4-floor building with a stairwell.
inline MultiFloorWorld stairsBuilding() {
  MultiFloorWorld w;
  const SegmentMap stair_floor = stairwellWalls(true);
  for (std::size_t k = 0; k < kStairsFloorHeights.size(); ++k) {
    const SegmentMap office = SegmentMap::officeFloor();
    SegmentMap m;
    // The office's east wall (x = 30) gets the stairwell door at y 6..8.
    for (const auto& sgm : office.segments()) {
      if (std::abs(sgm.a.x() - 30.0) < 1e-9 && std::abs(sgm.b.x() - 30.0) < 1e-9) continue;
      m.addSegment(sgm.a, sgm.b);
    }
    m.addSegment({30.0, 0.0}, {30.0, 6.0});
    m.addSegment({30.0, 8.0}, {30.0, 14.0});
    for (const auto& sgm : stair_floor.segments()) m.addSegment(sgm.a, sgm.b);
    const auto& extras = k < kFloorExtras.size() ? kFloorExtras[k] : kFourthFloorExtras;
    for (const auto& r : extras) m.addRectangle(r[0], r[1], r[2], r[3]);
    w.floors.push_back(m);
    w.floor_heights.push_back(kStairsFloorHeights[k]);
  }
  w.stairwell = stairwellWalls(false);
  return w;
}

/// One floor up (dir +1) or down (dir -1) the switchback stairs. `enter`:
/// start from the corridor through the stairwell door; `leave`: end in the
/// corridor, otherwise on the next floor's landing inside the stairwell.
inline void stairsFlight(ScenarioBuilder& b, double floor_dz, int dir, bool enter = true, bool leave = true) {
  const double half = 0.5 * floor_dz * dir;
  // Up: east flight on y = 5.25 first; down: east flight on y = 8.75 first.
  const double y_first = dir > 0 ? 5.25 : 8.75, y_second = dir > 0 ? 8.75 : 5.25;
  if (enter) b.drive({30.5, 7.0}, 0.4);
  b.drive({31.0, y_first}, 0.4);
  b.stairs({34.0, y_first}, half, 0.3).drive({34.0, y_second}, 0.4).stairs({31.0, y_second}, half, 0.3);
  if (leave) b.drive({31.0, 7.0}, 0.4).drive({29.0, 7.0}, 0.4);
}

/// The stairs tour: floor 0 (a room and the corridor), up to 1, 2 and 3,
/// down to 1 (two floors, crossing the floor 2 landing), then down to 0.
/// Floors 0, 1, 2, 3, (2), 1, 0.
inline std::vector<TimedPose> stairsTour() {
  const auto& h = kStairsFloorHeights;
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({29, 7});
  stairsFlight(b, h[1] - h[0], +1);
  b.drive({5, 7}).drive({29, 7});
  stairsFlight(b, h[2] - h[1], +1);
  b.drive({15, 7}).drive({29, 7});
  stairsFlight(b, h[3] - h[2], +1);
  b.drive({2, 7}).drive({29, 7});
  stairsFlight(b, h[3] - h[2], -1, true, false);  // past the floor 2 landing
  stairsFlight(b, h[2] - h[1], -1, false, true);
  b.drive({8, 7}).drive({29, 7});
  stairsFlight(b, h[1] - h[0], -1);
  b.drive({12, 7}).wait(2);
  return b.samples();
}

}  // namespace mfslam::sim
