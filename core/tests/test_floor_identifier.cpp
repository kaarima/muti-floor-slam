#include <algorithm>
#include <iostream>
#include <random>

#include "mfslam/floor_identifier.hpp"
#include "mfslam/multi_floor_slam.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

/// The office floor plus furniture that differs from floor to floor.
SegmentMap floorVariant(int k) {
  SegmentMap m = SegmentMap::officeFloor();
  switch (k) {
    case 0:
      m.addRectangle(5.0, 6.0, 5.6, 6.3);    // bench along the corridor wall
      m.addRectangle(14.0, 10.0, 15.0, 11.0);
      break;
    case 1:
      m.addRectangle(17.0, 7.7, 17.8, 8.0);  // cabinet on the other side
      m.addRectangle(3.0, 3.0, 4.0, 3.5);
      break;
    default:
      m.addRectangle(26.0, 6.0, 26.5, 6.4);
      m.addRectangle(9.0, 7.7, 9.4, 8.0);
      m.addRectangle(20.0, 2.0, 21.0, 3.0);
      break;
  }
  return m;
}

PointCloud2 scanPoints(const SegmentMap& m, const SE2& pose, std::uint32_t seed) {
  LidarConfig cfg;
  cfg.range_noise_std = 0.02;
  cfg.seed = seed;
  return voxelDownsample(scanToPoints(simulateScan(m, pose, cfg)), 0.05);
}

/// Mapping run per floor from ground truth: corridor and two rooms, a
/// keyframe every 0.5 m.
void buildDatabase(FloorIdentifier& id, const std::vector<SegmentMap>& floors) {
  const std::vector<Point2> wps = {{1, 7},  {29, 7},  {10, 7},  {10, 4.5}, {11, 2}, {7, 1.5},
                                   {7, 5},  {10, 5},  {10, 7},  {22.7, 7}, {22.7, 9.5}, {22.7, 12}};
  const auto path = interpolatePath(wps, 0.5, 0.4);
  for (std::size_t f = 0; f < floors.size(); ++f) {
    id.addFloor(static_cast<int>(f), 3.0 * f);
    for (std::size_t i = 0; i < path.size(); ++i)
      id.addKeyframe(static_cast<int>(f), scanPoints(floors[f], path[i], 1000 * f + i), path[i]);
  }
}

/// Kidnapped robot driving along the corridor of `floor`; returns the worst
/// probability any wrong floor reached.
double driveAndObserve(FloorIdentifier& id, const SegmentMap& map, int floor, const std::vector<Point2>& wps,
                       std::uint32_t seed) {
  double worst_wrong = 0.0;
  const auto path = interpolatePath(wps, 0.5, 0.4);
  for (std::size_t i = 0; i < path.size(); ++i) {
    // Not exactly the mapping poses: offset and different heading noise.
    const SE2 p = path[i] * SE2(0.1, 0.15, 0.05);
    id.observeScan(scanPoints(map, p, seed * 7919 + i));
    for (const auto& [f, b] : id.belief())
      if (f != floor) worst_wrong = std::max(worst_wrong, b);
  }
  return worst_wrong;
}

void testDistinctFloors() {
  const std::vector<SegmentMap> floors = {floorVariant(0), floorVariant(1), floorVariant(2)};
  FloorIdentifier id;
  buildDatabase(id, floors);
  for (int truth = 0; truth < 3; ++truth) {
    id.reset();
    const double worst = driveAndObserve(id, floors[truth], truth, {{2, 7.1}, {28, 7.1}, {2, 6.9}}, 10 + truth);
    std::cout << "distinct floors, truth " << truth << ": P = [" << id.probability(0) << ", " << id.probability(1)
              << ", " << id.probability(2) << "], worst wrong-floor probability on the way " << worst << "\n";
    // Converges on the right floor and is never confidently wrong on the way.
    CHECK(id.mostLikely() == truth);
    CHECK(id.probability(truth) > 0.9);
    CHECK(worst < 0.5);
  }
}

void testIdenticalFloorsResolvedByTransitions() {
  const SegmentMap layout = SegmentMap::officeFloor();
  FloorIdentifier id;
  buildDatabase(id, {layout, layout, layout});

  // Kidnapped on floor 1 of three identical floors: appearance cannot tell.
  const double worst = driveAndObserve(id, layout, 1, {{2, 7.1}, {28, 7.1}, {2, 7.1}}, 3);
  std::cout << "identical floors: after driving P = [" << id.probability(0) << ", " << id.probability(1) << ", "
            << id.probability(2) << "]\n";
  CHECK(id.plausibleFloors(0.5).size() == 3);
  CHECK(worst < 0.5);  // never confidently wrong

  // Elevator up one floor (truth: 1 -> 2). From 2 there is no floor above:
  // floors 1 and 2 remain possible.
  id.observeTransition(3.1);
  std::cout << "  after +3.1 m: P = [" << id.probability(0) << ", " << id.probability(1) << ", "
            << id.probability(2) << "]\n";
  CHECK(!id.inconsistent());
  CHECK((id.plausibleFloors(0.5) == std::set<int>{1, 2}));
  CHECK(id.probability(0) < 1e-6);

  driveAndObserve(id, layout, 2, {{2, 7.1}, {15, 7.1}}, 4);
  // Down two floors (truth: 2 -> 0): only the top floor could do that.
  id.observeTransition(-5.9);
  std::cout << "  after -5.9 m: P = [" << id.probability(0) << ", " << id.probability(1) << ", "
            << id.probability(2) << "]\n";
  CHECK(id.mostLikely() == 0);
  CHECK(id.probability(0) > 0.99);
}

void testTransitionsOnly() {
  FloorIdentifier id;
  id.addFloor(0, 0.0);
  id.addFloor(1, 4.5);  // tall lobby
  id.addFloor(2, 7.5);
  id.addFloor(-1, -3.5);
  id.setFloor(0);
  id.observeTransition(4.4);
  CHECK(id.mostLikely() == 1 && id.probability(1) > 0.99);
  id.observeTransition(-8.0);
  CHECK(id.mostLikely() == -1 && id.probability(-1) > 0.99);
  // No pair of floors is 20 m apart.
  id.observeTransition(20.0);
  CHECK(id.inconsistent());
  CHECK(id.plausibleFloors(0.99).size() == 4);  // back to uniform
  // A scan with an empty database changes nothing.
  CHECK(id.observeScan({{1.0, 0.0}, {0.0, 1.0}}).size() == 4);
}

void testFromSlamMap() {
  // Map a 3-floor building (different furniture per floor) with
  // MultiFloorSlam, then identify the floor of a kidnapped robot with that map.
  MultiFloorWorld world;
  for (int f = 0; f < 3; ++f) {
    world.floors.push_back(floorVariant(f));
    world.floor_heights.push_back(3.0 * f);
  }
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  for (int f = 0; f < 3; ++f) {
    b.drive({28, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
    b.drive({10, 7}).drive({1, 7}).wait(3);
    if (f < 2) b.elevator(3.0).wait(4);
  }
  const auto& truth = b.samples();
  BarometerConfig baro;
  const auto alt = simulateBarometer(truth, baro);
  MultiFloorSlamParams p;
  p.slam.initial_pose = truth.front().pose.planar();
  MultiFloorSlam slam(p);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(truth[i].t, alt[i]);
    if (i % 2) continue;
    lidar.seed = 5000 + i;
    slam.processScan(truth[i].t, simulateScan(world, truth[i].pose, lidar), truth[i].pose.planar());
  }
  CHECK(slam.floors().size() == 3);

  FloorIdentifier id;
  id.addFromSlam(slam);
  CHECK(id.numFloors() == 3);
  for (int t = 0; t < 3; ++t) {
    id.reset();
    driveAndObserve(id, world.floors[t], t, {{27, 6.9}, {3, 6.9}, {27, 7.1}}, 50 + t);
    std::cout << "from SLAM map, truth " << t << ": P = [" << id.probability(0) << ", " << id.probability(1) << ", "
              << id.probability(2) << "]\n";
    CHECK(id.mostLikely() == t);
    CHECK(id.probability(t) > 0.9);
  }
}

}  // namespace

int main() {
  testTransitionsOnly();
  testDistinctFloors();
  testIdenticalFloorsResolvedByTransitions();
  testFromSlamMap();
  TEST_MAIN_END();
}
