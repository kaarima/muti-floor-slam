#include <algorithm>
#include <iostream>
#include <vector>

#include "mfslam/floor_tracker.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

std::vector<FloorEvent> run(const std::vector<TimedPose>& s, const BarometerConfig& baro, FloorTracker& tracker,
                            std::vector<int>* floor_trace = nullptr) {
  const std::vector<double> alt = simulateBarometer(s, baro);
  std::vector<FloorEvent> events;
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (auto ev = tracker.update(s[i].t, alt[i], Point2(s[i].pose.x(), s[i].pose.y()))) events.push_back(*ev);
    if (floor_trace) floor_trace->push_back(tracker.inTransition() ? -100 : tracker.currentFloor());
  }
  return events;
}

void testBuildingTour() {
  // Floor 0 -> elevator up -> floor 1 -> elevator up -> floor 2 -> stairs
  // down -> floor 1 -> elevator down -> floor 0.
  for (std::uint32_t seed = 1; seed <= 5; ++seed) {
    ScenarioBuilder b(Pose4D(0, 0, 0, 0));
    b.drive({10, 0}).drive({10, 5}).drive({2, 5}).drive({2, 0}).wait(3).elevator(3.0).wait(3);
    b.drive({8, 0}).drive({8, 4}).drive({2, 4}).drive({2, 0}).wait(3).elevator(3.0).wait(3);
    b.drive({6, 0}).drive({6, 3}).stairs({12, 3}, -3.0).wait(1);
    b.drive({12, 0}).drive({2, 0}).wait(3).elevator(-3.0).wait(3).drive({5, 0}).wait(3);

    BarometerConfig baro;
    baro.seed = seed;
    FloorTracker tracker;
    const auto ev = run(b.samples(), baro, tracker);
    std::cout << "tour seed " << seed << ": " << ev.size() << " events:";
    for (const auto& e : ev)
      std::cout << " [" << e.from_floor << "->" << e.to_floor << (e.type == TransitionType::Elevator ? " elev" : " stairs")
                << " dz " << e.dz << " t " << e.t_start << ".." << e.t_end << "]";
    std::cout << "\n";
    CHECK(ev.size() == 4);
    if (ev.size() != 4) continue;
    CHECK(ev[0].from_floor == 0 && ev[0].to_floor == 1 && ev[0].new_floor);
    CHECK(ev[1].from_floor == 1 && ev[1].to_floor == 2 && ev[1].new_floor);
    CHECK(ev[2].from_floor == 2 && ev[2].to_floor == 1 && !ev[2].new_floor);
    CHECK(ev[3].from_floor == 1 && ev[3].to_floor == 0 && !ev[3].new_floor);
    CHECK(ev[0].type == TransitionType::Elevator && ev[1].type == TransitionType::Elevator);
    CHECK(ev[2].type == TransitionType::Stairs && ev[3].type == TransitionType::Elevator);
    for (const auto& e : ev) CHECK(std::abs(std::abs(e.dz) - 3.0) < 0.4);
    CHECK(tracker.currentFloor() == 0);
    CHECK(tracker.levels().size() == 3);
    CHECK(tracker.rank(2) == 2 && tracker.rank(0) == 0);
  }
}

void testEventTiming() {
  // Elevator ride starts at a known time; the event must bracket it.
  ScenarioBuilder b(Pose4D(0, 0, 0, 0));
  b.wait(20);
  const double t0 = b.samples().back().t;
  b.elevator(6.0, 1.0);
  const double t1 = b.samples().back().t;
  b.wait(20);
  BarometerConfig baro;
  FloorTracker tracker;
  const auto ev = run(b.samples(), baro, tracker);
  CHECK(ev.size() == 1);
  if (ev.size() == 1) {
    std::cout << "ride " << t0 << ".." << t1 << " s, detected " << ev[0].t_start << ".." << ev[0].t_end << " s\n";
    CHECK(std::abs(ev[0].t_start - t0) < 2.5);
    CHECK(std::abs(ev[0].t_end - t1) < 3.0);
    CHECK(ev[0].to_floor == 1 && ev[0].new_floor);  // two floors up in one ride: still one new level
    CHECK(std::abs(ev[0].dz - 6.0) < 0.3);
  }
}

void testNoFalseAlarms() {
  // 30 minutes on one floor, noisy and drifting barometer, plus a 0.6 m ramp:
  // no floor change may be reported.
  ScenarioBuilder b(Pose4D(0, 0, 0, 0), 10.0);
  for (int lap = 0; lap < 45; ++lap) b.drive({20, 0}).drive({20, 10}).drive({0, 10}).drive({0, 0});
  b.stairs({6, 0}, 0.6, 0.5).drive({0, 0}).stairs({-6, 0}, -0.6, 0.5);
  for (std::uint32_t seed = 1; seed <= 3; ++seed) {
    BarometerConfig baro;
    baro.seed = seed;
    baro.noise_std = 0.3;
    baro.drift_rate = 6.0 / 3600;  // 6 m/h: a fast weather change
    baro.random_walk = 0.01;
    FloorTracker tracker;
    const auto ev = run(b.samples(), baro, tracker);
    std::cout << "flat run " << b.samples().back().t / 60 << " min, seed " << seed << ": " << ev.size()
              << " events\n";
    CHECK(ev.empty());
    CHECK(tracker.currentFloor() == 0);
  }
}

void testIrregularHeightsAndBasement() {
  // Lobby 4.5 m high, then 3 m floors, and a basement 3.5 m below the lobby.
  ScenarioBuilder b(Pose4D(0, 0, 0, 0));
  b.wait(5).elevator(4.5).wait(5).elevator(3.0).wait(5).elevator(-7.5).wait(5).elevator(-3.5).wait(5)
      .elevator(3.5).wait(5).elevator(7.5).wait(5);
  BarometerConfig baro;
  baro.seed = 7;
  FloorTracker tracker;
  std::vector<int> trace;
  const auto ev = run(b.samples(), baro, tracker, &trace);
  std::vector<int> floors;
  for (const auto& e : ev) floors.push_back(e.to_floor);
  CHECK((floors == std::vector<int>{1, 2, 0, -1, 0, 2}));
  CHECK(tracker.levels().size() == 4);
  CHECK(tracker.rank(-1) == 0 && tracker.rank(0) == 1 && tracker.rank(1) == 2 && tracker.rank(2) == 3);
  for (const auto& l : tracker.levels()) {
    const double expected = l.id == -1 ? -3.5 : l.id == 0 ? 0.0 : l.id == 1 ? 4.5 : 7.5;
    CHECK(std::abs(l.height - expected) < 0.3);
  }
}

void testSwitchbackLandings() {
  // Two floors up a switchback stair, one at a time (two half flights of
  // 2.1 m and a 3.5 m landing between them, about 12 s level), then down. The landings
  // must not become floors.
  for (std::uint32_t seed = 1; seed <= 5; ++seed) {
    ScenarioBuilder b(Pose4D(0, 5.25, 0, 0));
    const auto flight = [&](double half) {
      b.stairs({3, 5.25}, half, 0.3).drive({3, 8.75}, 0.4).stairs({0, 8.75}, half, 0.3).drive({0, 5.25}, 0.4);
      b.drive({-10, 5.25}).drive({0, 5.25});
    };
    b.drive({-10, 5.25}).drive({0, 5.25});
    flight(2.1);
    flight(2.1);
    flight(-2.1);
    flight(-2.1);

    BarometerConfig baro;
    baro.seed = seed;
    FloorTracker tracker;
    const auto ev = run(b.samples(), baro, tracker);
    std::cout << "switchback seed " << seed << ": " << ev.size() << " events:";
    for (const auto& e : ev) std::cout << " [" << e.from_floor << "->" << e.to_floor << " dz " << e.dz << "]";
    std::cout << "\n";
    CHECK(ev.size() == 4);
    if (ev.size() != 4) continue;
    CHECK(ev[0].to_floor == 1 && ev[1].to_floor == 2 && ev[2].to_floor == 1 && ev[3].to_floor == 0);
    for (const auto& e : ev) CHECK(e.type == TransitionType::Stairs && std::abs(std::abs(e.dz) - 4.2) < 0.5);
    CHECK(tracker.levels().size() == 3);
  }
}

void testUnixTimestamps() {
  // Logged robot data carries Unix time stamps (~1.3e9 s). The tour must give
  // the same events as with times starting at zero.
  ScenarioBuilder b(Pose4D(0, 0, 0, 0));
  b.wait(10).elevator(4.5).wait(10).drive({8, 0}).wait(5).elevator(-4.5).wait(10);
  BarometerConfig baro;
  baro.seed = 3;
  const std::vector<double> alt = simulateBarometer(b.samples(), baro);
  for (double offset : {0.0, 1327678621.0}) {
    FloorTracker tracker;
    std::vector<FloorEvent> ev;
    for (std::size_t i = 0; i < b.samples().size(); ++i) {
      const auto& s = b.samples()[i];
      if (auto e = tracker.update(s.t + offset, alt[i], Point2(s.pose.x(), s.pose.y()))) ev.push_back(*e);
    }
    std::cout << "time offset " << offset << ": " << ev.size() << " events\n";
    CHECK(ev.size() == 2);
    if (ev.size() == 2) {
      CHECK(ev[0].to_floor == 1 && ev[1].to_floor == 0);
      CHECK(std::abs(ev[0].dz - 4.5) < 0.3 && std::abs(ev[1].dz + 4.5) < 0.3);
    }
  }
}

void testBarometricAltitude() {
  CHECK_NEAR(barometricAltitude(101325.0), 0.0, 1e-9);
  // Near sea level ~12 Pa per metre: one 3 m floor is ~36 Pa.
  const double h = barometricAltitude(101325.0 - 36.0);
  CHECK(h > 2.8 && h < 3.2);
  // Standard atmosphere: 89874.6 Pa at 1000 m.
  CHECK_NEAR(barometricAltitude(89874.6), 1000.0, 1.0);
  // Relative to another reference.
  CHECK_NEAR(barometricAltitude(95000.0, 95000.0), 0.0, 1e-9);
  CHECK(barometricAltitude(94900.0, 95000.0) > 8.0);
}

void testNoisyBarometer() {
  // A cheap barometer (0.5 m white noise at 20 Hz): with the default windows
  // the 2 s slope crosses v_start while the robot is level. The adapted
  // windows must keep it level on floors and still find every ride.
  for (std::uint32_t seed = 1; seed <= 5; ++seed) {
    ScenarioBuilder b(Pose4D(0, 0, 0, 0));
    for (int k = 0; k < 2; ++k) b.drive({20, 0}).drive({20, 8}).drive({0, 8}).drive({0, 0});
    b.wait(5).elevator(3.0).wait(5);
    for (int k = 0; k < 2; ++k) b.drive({20, 0}).drive({0, 0});
    b.wait(5).elevator(3.0).wait(5).drive({20, 0}).drive({0, 0}).wait(5).elevator(-6.0).wait(5);
    b.drive({20, 0}).drive({0, 0});
    BarometerConfig baro;
    baro.seed = seed;
    baro.noise_std = 0.5;
    for (bool adaptive : {false, true}) {
      FloorTrackerParams p;
      p.adaptive_windows = adaptive;
      FloorTracker tracker(p);
      std::vector<int> trace;
      const auto ev = run(b.samples(), baro, tracker, &trace);
      const double level = std::count_if(trace.begin(), trace.end(), [](int f) { return f != -100; }) /
                           static_cast<double>(trace.size());
      std::cout << "noise 0.5 m seed " << seed << (adaptive ? " adaptive" : " fixed   ") << ": " << ev.size()
                << " events, level " << 100 * level << " % of the time, windows " << tracker.slopeWindow() << " / "
                << tracker.calmWindow() << " s, noise " << tracker.noiseStd() << " m\n";
      if (!adaptive) continue;
      CHECK(std::abs(tracker.noiseStd() - 0.5) < 0.1);
      CHECK(ev.size() == 3);
      if (ev.size() == 3) CHECK(ev[0].to_floor == 1 && ev[1].to_floor == 2 && ev[2].to_floor == 0);
      CHECK(level > 0.85);  // the rides take about 10 % of the run
    }
  }
}

void testDriftOnStairs() {
  // Three floors up a switchback stair one at a time, then all the way down
  // without stopping, with 30 m/h of weather drift (a fast pressure change).
  // Each transition, landings and the wait after them included, lasts tens
  // of seconds, so dz alone is off by decimetres and the error adds up over
  // the floors; the drift measured on each floor must correct it.
  for (std::uint32_t seed = 1; seed <= 5; ++seed) {
    ScenarioBuilder b(Pose4D(0, 0, 0, 0));
    b.drive({30, 0}).drive({30, 10}).drive({0, 10}).drive({0, 0}).drive({30, 0}).drive({0, 0});
    // One floor: two half flights and a landing, as on a switchback stair.
    const auto flight = [&](double half) {
      b.stairs({3, 0}, half, 0.3).drive({3, 3.5}, 0.4).stairs({0, 3.5}, half, 0.3).drive({0, 0}, 0.4);
    };
    for (int k = 0; k < 3; ++k) {
      flight(1.5);
      b.drive({30, 0}).drive({0, 0}).drive({30, 0}).drive({0, 0});
    }
    for (int k = 0; k < 3; ++k) flight(-1.5);
    b.drive({30, 0}).drive({0, 0});
    BarometerConfig baro;
    baro.seed = seed;
    baro.drift_rate = 30.0 / 3600;
    for (bool compensate : {false, true}) {
      FloorTrackerParams p;
      p.drift_compensation = compensate;
      FloorTracker tracker(p);
      const auto ev = run(b.samples(), baro, tracker);
      std::cout << "drift 30 m/h seed " << seed << (compensate ? " corrected" : " raw      ") << ":";
      for (const auto& e : ev) std::cout << " [" << e.from_floor << "->" << e.to_floor << " dz " << e.dz << "]";
      std::cout << "\n";
      if (!compensate) continue;
      CHECK(ev.size() == 4);
      if (ev.size() == 4) CHECK(ev[0].to_floor == 1 && ev[1].to_floor == 2 && ev[2].to_floor == 3 && ev[3].to_floor == 0);
      CHECK(tracker.levels().size() == 4);
    }
  }
}

}  // namespace

int main() {
  testBarometricAltitude();
  testSwitchbackLandings();
  testUnixTimestamps();
  testBuildingTour();
  testEventTiming();
  testNoFalseAlarms();
  testIrregularHeightsAndBasement();
  testNoisyBarometer();
  testDriftOnStairs();
  TEST_MAIN_END();
}
