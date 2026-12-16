#pragma once
// Synthetic 2D worlds made of line segments and a ray-casting LiDAR, used to
// generate ground-truth scans for tests.

#include <cstdint>
#include <vector>

#include "mfslam/pose4d.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/se2.hpp"

namespace mfslam {

struct Segment {
  Point2 a, b;
};

class SegmentMap {
 public:
  void addSegment(const Point2& a, const Point2& b) { segments_.push_back({a, b}); }
  /// Closed polygon through the given vertices.
  void addPolygon(const std::vector<Point2>& vertices);
  /// Axis-aligned rectangle with corners (x0, y0) and (x1, y1).
  void addRectangle(double x0, double y0, double x1, double y1);

  const std::vector<Segment>& segments() const { return segments_; }

  /// Distance along the ray from origin in direction angle to the first
  /// segment hit, or +inf if nothing is hit within max_range.
  double raycast(const Point2& origin, double angle, double max_range) const;

  /// A 10 m x 8 m room with an internal wall, two boxes and a slanted wall;
  /// asymmetric so scan matching is well constrained.
  static SegmentMap officeRoom();
  /// A long featureless corridor (degenerate along x), for testing failure modes.
  static SegmentMap corridor(double length = 40.0, double width = 2.0);
  /// A 30 m x 14 m office floor: a corridor (y in [6, 8]) with five rooms on
  /// each side, one door per room and different furniture in each room.
  static SegmentMap officeFloor();

 private:
  std::vector<Segment> segments_;
};

struct LidarConfig {
  int num_beams = 360;
  double angle_min = -3.14159265358979323846;
  double fov = 2.0 * 3.14159265358979323846;  ///< total field of view (rad)
  double range_min = 0.1;
  double range_max = 12.0;
  double range_noise_std = 0.0;  ///< additive Gaussian noise on ranges (m)
  double dropout_prob = 0.0;     ///< probability a beam returns no echo
  std::uint32_t seed = 1;
};

/// Densely sampled path through waypoints: drives straight between them in
/// steps of at most `step` metres (heading along the segment) and turns in
/// place at each waypoint in steps of at most `turn_step` radians.
std::vector<SE2> interpolatePath(const std::vector<Point2>& waypoints, double step = 0.1, double turn_step = 0.1);

/// Timed 3D motion for multi-floor scenarios: drive on a floor, ride an
/// elevator, climb stairs, wait. Sampled at a fixed rate.
struct TimedPose {
  double t = 0.0;
  Pose4D pose;
};

class ScenarioBuilder {
 public:
  ScenarioBuilder(const Pose4D& start, double rate_hz = 20.0);
  /// Turns in place towards `target`, then drives there at `speed` (m/s).
  ScenarioBuilder& drive(const Point2& target, double speed = 0.5, double turn_rate = 1.0);
  /// Stays in place for `seconds`.
  ScenarioBuilder& wait(double seconds);
  /// Elevator: z changes by dz at `speed` with smooth acceleration, x, y, yaw fixed.
  ScenarioBuilder& elevator(double dz, double speed = 1.0);
  /// Stairs: drives to `target` while z changes linearly by dz.
  ScenarioBuilder& stairs(const Point2& target, double dz, double speed = 0.3);

  const std::vector<TimedPose>& samples() const { return samples_; }
  const Pose4D& current() const { return samples_.back().pose; }

 private:
  void push(const Pose4D& p);
  double dt_;
  std::vector<TimedPose> samples_;
};

struct BarometerConfig {
  double noise_std = 0.15;        ///< white noise on altitude (m)
  double drift_rate = 2.0 / 3600; ///< deterministic drift (m/s), weather-like
  double random_walk = 0.002;     ///< drift random walk (m / sqrt(s))
  std::uint32_t seed = 1;
};

/// Barometric altitude for every sample: true z + drift + noise.
std::vector<double> simulateBarometer(const std::vector<TimedPose>& samples, const BarometerConfig& cfg);

/// A building: one segment map per floor (at heights floor_heights) plus an
/// elevator cabin. Scans are cast on the floor whose height is within
/// on_floor_tolerance of the sensor; otherwise the robot is in the elevator
/// and sees only the cabin walls around it, or, in a building with stairs
/// (non-empty `stairwell`), on the stairs and sees the stairwell's walls
/// (the same between every pair of floors).
struct MultiFloorWorld {
  std::vector<SegmentMap> floors;
  std::vector<double> floor_heights;
  SegmentMap stairwell;
  double cabin_half_size = 0.75;
  double on_floor_tolerance = 0.3;

  /// Index of the floor at height z, or -1 between floors.
  int floorAt(double z) const;
  /// N floors with the same layout, floor_height apart.
  static MultiFloorWorld identicalFloors(const SegmentMap& layout, int num_floors, double floor_height = 3.0);
};

LaserScan simulateScan(const MultiFloorWorld& world, const Pose4D& sensor_pose, const LidarConfig& cfg);

/// Simulates a scan taken from sensor_pose (sensor frame -> map frame).
/// Beams with no hit get range +inf.
LaserScan simulateScan(const SegmentMap& map, const SE2& sensor_pose, const LidarConfig& cfg);

}  // namespace mfslam
