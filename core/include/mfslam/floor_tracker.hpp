#pragma once
// Floor-change detection from an altitude signal (barometer, or z from any
// drifting vertical estimate) plus optional planar odometry.
//
// Barometric altitude has decimetre noise and drifts by metres per hour with
// the weather, so absolute altitude cannot identify a floor over a long run.
// The height change *across* a transition (tens of seconds) is reliable,
// though. The tracker therefore:
//   1. estimates vertical speed by a least-squares slope over a short window;
//   2. opens a transition when |v_z| exceeds v_start, closes it once the
//      slope over a longer window has stayed below v_end for settle_time, and
//      cancels it if the height has not moved by half a floor within
//      max_rise_time (noise, drift);
//      start and end times are then refined on the smoothed altitude;
//   3. measures dz = mean altitude after - mean altitude before;
//   4. predicts the new floor's level as level(previous floor) + dz and
//      matches it against the levels seen so far (tolerance level_tolerance);
//      unmatched levels become new floors. Levels are stored relative to the
//      first floor, so they never see the slow drift.
// Transitions with |dz| < min_floor_dz (ramps, noise) are discarded. A
// transition with little planar motion is an elevator, otherwise stairs.

#include <deque>
#include <optional>
#include <vector>

#include "mfslam/scan.hpp"

namespace mfslam {

enum class TransitionType { Elevator, Stairs };

/// Altitude (m) above the level where the pressure is reference_pa, from the
/// international barometric formula (ICAO standard atmosphere,
/// h = 44330 (1 - (p / p0)^(1 / 5.255))). Only differences matter here, so any
/// reference works (e.g. the first reading).
double barometricAltitude(double pressure_pa, double reference_pa = 101325.0);

struct FloorTrackerParams {
  double slope_window = 2.0;      ///< s, for the vertical speed estimate
  double v_start = 0.15;          ///< m/s, opens a transition
  double v_end = 0.06;            ///< m/s, below this the robot is level again
  double calm_window = 4.0;       ///< s, longer slope window for the "level again" test
  double settle_time = 2.0;       ///< s of low |v_z| needed to close
  /// A transition that has not changed height by min_floor_dz / 2 after this
  /// long is noise (or drift) and is cancelled. Elevators and stairs get there
  /// within seconds.
  double max_rise_time = 20.0;
  double level_window = 3.0;      ///< s averaged for the altitude before/after
  double min_floor_dz = 1.5;      ///< m, smaller height changes are not floor changes
  double level_tolerance = 0.8;   ///< m, max mismatch to an existing level
  double elevator_max_planar = 1.0;  ///< m of planar motion during an elevator ride
  /// s of low |v_z| needed to close a transition with planar motion (stairs).
  /// Longer than settle_time so that the landings of a switchback stair are
  /// not taken for floors.
  double landing_time = 15.0;
};

struct FloorEvent {
  double t_start = 0.0, t_end = 0.0;
  int from_floor = 0, to_floor = 0;
  double dz = 0.0;               ///< measured height change (m)
  double planar_distance = 0.0;  ///< planar motion during the transition (m)
  TransitionType type = TransitionType::Elevator;
  bool new_floor = false;        ///< to_floor was seen for the first time
};

struct FloorLevel {
  int id = 0;
  double height = 0.0;  ///< relative to the first floor (m)
  int visits = 0;
};

class FloorTracker {
 public:
  explicit FloorTracker(const FloorTrackerParams& p = FloorTrackerParams());

  /// Feeds one altitude sample (time in s, strictly increasing). `planar` is
  /// the odometry position at that time, if available. Returns an event when
  /// a floor change has just been confirmed.
  std::optional<FloorEvent> update(double t, double altitude, const std::optional<Point2>& planar = std::nullopt);

  /// Current floor id; meaningless while inTransition().
  int currentFloor() const { return floor_; }
  bool inTransition() const { return state_ == State::Transition; }
  /// While inTransition(): height change so far, from the level before the
  /// transition to the altitude of the last half second. 0 otherwise.
  double heightChangeSoFar() const;
  /// Last vertical speed estimate (m/s).
  double verticalSpeed() const { return vz_; }
  /// Floors seen so far, by id. Ids are stable; the first floor is 0, floors
  /// found above get 1, 2, ... and below -1, -2, ... (in order of discovery
  /// when heights interleave).
  const std::vector<FloorLevel>& levels() const { return levels_; }
  /// Rank of a floor by height (0 = lowest seen so far).
  int rank(int floor_id) const;
  /// Restores known floor levels (e.g. from a saved map) and sets the current
  /// floor. Clears the altitude history.
  void restore(const std::vector<FloorLevel>& levels, int current_floor);

 private:
  enum class State { Level, Transition };
  struct Sample {
    double t, z;
    std::optional<Point2> xy;
  };
  double slope(double t_from) const;
  double meanAltitude(double t_from, double t_to) const;
  /// Planar position of the sample closest to t, if any carries one.
  std::optional<Point2> planarAt(double t) const;
  int matchOrCreateLevel(double height, bool& created);

  FloorTrackerParams p_;
  std::deque<Sample> buf_;
  State state_ = State::Level;
  int floor_ = 0;
  double vz_ = 0.0;
  // Transition bookkeeping.
  double t_start_ = 0.0, z_before_ = 0.0, calm_since_ = -1.0;
  std::vector<FloorLevel> levels_;
};

}  // namespace mfslam
