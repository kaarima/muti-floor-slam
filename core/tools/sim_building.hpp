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

}  // namespace mfslam::sim
