// Floor identification in a mapped building, for a robot that does not know
// where it starts (kidnapped), on the simulated 3-floor building:
//
//   mfslam_floor_id_sim OUTPUT_DIR [SEED] [--identical]
//
// 1. Mapping: MultiFloorSlam on a survey tour that drives the same route on
//    every floor (corridor end to end, one room) builds the per-floor map
//    database, so no floor is favoured by a more complete map.
// 2. Localisation: a second tour with other noise, starting on floor 1 and
//    visiting floors 1 -> 2 -> 0 by lift. Nobody tells the methods the start.
//    Four methods answer "which floor am I on?" after every third scan:
//      scan       appearance of the current scan alone: the floor whose map
//                 explains it best, if by a clear margin (place recognition
//                 per scan, no memory)
//      appearance appearance over time (Bayes filter), no height
//      height     lift rides only: barometric height changes, no scans
//      combined   appearance + height changes (mfslam's FloorIdentifier)
//    A method answers when one floor is the most likely by a margin of 0.05 in
//    probability (single scan: explains the scan clearly best); the answer is
//    right or wrong, otherwise the method is unsure. "Confidently wrong":
//    a wrong floor with probability > 0.9, which a robot would act on.
//    Scans during a lift ride are fed to every method but not scored.
//
// --identical: no per-floor furniture, so all floors look the same.
// Writes OUTPUT_DIR/floor_id.csv (t, true floor, answer and probability per
// method) and OUTPUT_DIR/floor_id.json (shares right / wrong / unsure).

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "mfslam/floor_identifier.hpp"
#include "mfslam/floor_tracker.hpp"
#include "mfslam/multi_floor_slam.hpp"
#include "mfslam/synthetic.hpp"
#include "sim_building.hpp"

using namespace mfslam;
using namespace mfslam::sim;

namespace {

struct Score {
  int right = 0, wrong = 0, unsure = 0, confident_wrong = 0;
  int total() const { return right + wrong + unsure; }
};

/// -1 unsure, otherwise the most likely floor if it leads the next one by
/// 0.05 in probability.
int answer(const FloorIdentifier& id) {
  const int f = id.mostLikely();
  double second = 0.0;
  for (const auto& [g, p] : id.belief())
    if (g != f) second = std::max(second, p);
  return id.probability(f) - second > 0.05 ? f : -1;
}

/// Single-scan place recognition: the best-explaining floor if it explains
/// the scan well and clearly better than every other floor, else -1.
int bestMatch(const std::vector<FloorMatch>& m, const FloorIdentifierParams& p) {
  int best = -1;
  double s1 = -1.0, s2 = -1.0;
  for (const auto& x : m) {
    if (x.score > s1) {
      s2 = s1;
      s1 = x.score;
      best = x.floor;
    } else if (x.score > s2) {
      s2 = x.score;
    }
  }
  return s1 >= p.min_score && s1 - s2 > p.score_margin ? best : -1;
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> args;
  bool identical = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--identical")
      identical = true;
    else
      args.push_back(a);
  }
  if (args.empty()) {
    std::cerr << "usage: mfslam_floor_id_sim OUTPUT_DIR [SEED] [--identical]\n";
    return 2;
  }
  namespace fs = std::filesystem;
  const fs::path out = args[0];
  const auto seed = static_cast<std::uint32_t>(args.size() > 1 ? std::stoul(args[1]) : 1);
  fs::create_directories(out);
  const MultiFloorWorld world = building(identical);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;

  // 1. Mapping run.
  ScenarioBuilder survey(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  for (int f = 0; f < 3; ++f) {
    survey.drive({28, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5});
    survey.drive({10, 5}).drive({10, 7}).drive({1, 7}).wait(3);
    if (f < 2) survey.elevator(kFloorHeight).wait(4);
  }
  const std::vector<TimedPose>& map_tour = survey.samples();
  const auto map_odom = wheelOdometry(map_tour, seed);
  BarometerConfig baro;
  baro.seed = seed;
  const auto map_alt = simulateBarometer(map_tour, baro);
  MultiFloorSlam slam{MultiFloorSlamParams()};
  for (std::size_t i = 0; i < map_tour.size(); ++i) {
    slam.processAltitude(map_tour[i].t, map_alt[i]);
    if (i % 2 != 0) continue;
    lidar.seed = seed * 100000 + static_cast<std::uint32_t>(i);
    slam.processScan(map_tour[i].t, simulateScan(world, map_tour[i].pose, lidar), map_odom[i]);
  }
  // SLAM floor ids follow the order of first visits: 0, 1, 2 = world floors.
  if (slam.floors().size() != 3) {
    std::cerr << "mapping run found " << slam.floors().size() << " floors, expected 3\n";
    return 1;
  }

  const std::vector<std::string> names = {"scan", "appearance", "height", "combined"};
  std::vector<FloorIdentifier> ids(4);
  for (auto& id : ids) {
    id.addFromSlam(slam);
    id.reset();
  }

  // 2. Localisation tour: starts on floor 1, another start pose and route.
  ScenarioBuilder b(Pose4D(2.0, 6.8, kFloorHeight, 0.3), 20.0);
  b.drive({25, 7}).drive({10, 7}).drive({10, 4.5}).drive({7, 1.5}).drive({10, 7}).drive({1, 7}).wait(3);
  b.elevator(kFloorHeight).wait(4).drive({20, 7}).drive({1, 7}).wait(3);
  b.elevator(-2 * kFloorHeight).wait(4).drive({27, 7}).drive({15, 7});
  const auto& tour = b.samples();
  BarometerConfig baro2;
  baro2.seed = seed + 500;
  const auto alt = simulateBarometer(tour, baro2);
  FloorTracker tracker;

  std::vector<Score> score(4);
  std::ofstream csv(out / "floor_id.csv");
  csv << "t,true_floor";
  for (const auto& n : names) csv << ',' << n << ',' << n << "_p";
  csv << '\n';
  int transitions = 0;
  for (std::size_t i = 0; i < tour.size(); ++i) {
    const double t = tour[i].t;
    if (auto ev = tracker.update(t, alt[i])) {
      ++transitions;
      ids[2].observeTransition(ev->dz);
      ids[3].observeTransition(ev->dz);
    }
    if (i % 6 != 0) continue;  // every third scan (scans at 10 Hz)
    lidar.seed = (seed + 500) * 100000 + static_cast<std::uint32_t>(i);
    const PointCloud2 pts = scanToPoints(simulateScan(world, tour[i].pose, lidar));
    const int single = bestMatch(ids[0].observeScan(pts), FloorIdentifierParams());
    ids[1].observeScan(pts);
    ids[3].observeScan(pts);

    const double z = tour[i].pose.z();
    const int truth = static_cast<int>(std::lround(z / kFloorHeight));
    if (std::abs(z - truth * kFloorHeight) > 0.05) continue;  // in the lift
    csv << std::fixed << std::setprecision(2) << t << ',' << truth;
    for (std::size_t m = 0; m < ids.size(); ++m) {
      const int a = m == 0 ? single : answer(ids[m]);
      if (a == truth)
        ++score[m].right;
      else if (a >= 0)
        ++score[m].wrong;
      else
        ++score[m].unsure;
      if (m > 0 && ids[m].mostLikely() != truth && ids[m].probability(ids[m].mostLikely()) > 0.9)
        ++score[m].confident_wrong;
      csv << ',' << a << ',' << std::setprecision(3) << (m == 0 ? 0.0 : ids[m].probability(ids[m].mostLikely()));
    }
    csv << '\n';
  }

  std::ofstream js(out / "floor_id.json");
  js << "{\"identical_floors\": " << (identical ? "true" : "false") << ", \"seed\": " << seed
     << ", \"transitions\": " << transitions << ", \"methods\": {";
  std::cout << (identical ? "identical" : "distinct") << " floors, seed " << seed << ", " << transitions
            << " lift rides detected, " << score[0].total() << " answers per method\n";
  for (std::size_t m = 0; m < ids.size(); ++m) {
    const double n = score[m].total();
    js << (m ? ", " : "") << '"' << names[m] << "\": {\"right\": " << score[m].right / n
       << ", \"wrong\": " << score[m].wrong / n << ", \"unsure\": " << score[m].unsure / n
       << ", \"confidently_wrong\": " << score[m].confident_wrong / n << '}';
    std::cout << "  " << std::setw(10) << names[m] << ": right " << std::fixed << std::setprecision(1)
              << 100.0 * score[m].right / n << " %, wrong " << 100.0 * score[m].wrong / n << " %, unsure "
              << 100.0 * score[m].unsure / n << " %, confidently wrong " << 100.0 * score[m].confident_wrong / n
              << " %\n";
  }
  js << "}}\n";
  return 0;
}
