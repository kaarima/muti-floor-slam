#include <algorithm>
#include <iostream>
#include <sstream>

#include "mfslam/floor_identifier.hpp"
#include "mfslam/multi_floor_slam.hpp"
#include "mfslam/synthetic.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

MultiFloorWorld twoFloorBuilding() {
  MultiFloorWorld w;
  SegmentMap f0 = SegmentMap::officeFloor(), f1 = SegmentMap::officeFloor();
  f0.addRectangle(5.0, 6.0, 5.6, 6.3);  // furniture differs between floors
  f0.addRectangle(14.0, 10.0, 15.0, 11.0);
  f1.addRectangle(17.0, 7.7, 17.8, 8.0);
  f1.addRectangle(26.0, 6.0, 26.5, 6.4);
  w.floors = {f0, f1};
  w.floor_heights = {0.0, 3.0};
  return w;
}

/// Feeds a scenario (truth poses, barometer, scans at 10 Hz with perfect
/// odometry) to `slam`.
void run(MultiFloorSlam& slam, const MultiFloorWorld& world, const std::vector<TimedPose>& truth, std::uint32_t seed,
         double t_offset = 0.0) {
  BarometerConfig baro;
  baro.seed = seed;
  const auto alt = simulateBarometer(truth, baro);
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    slam.processAltitude(t_offset + truth[i].t, alt[i]);
    if (i % 2) continue;
    lidar.seed = seed * 100000 + i;
    slam.processScan(t_offset + truth[i].t, simulateScan(world, truth[i].pose, lidar), truth[i].pose.planar());
  }
}

std::size_t occupiedCount(const OccupancyGrid& g) { return g.occupiedCells().size(); }

MultiFloorSlam& mappedBuilding() {
  static MultiFloorSlam* slam = nullptr;
  if (slam) return *slam;
  const MultiFloorWorld world = twoFloorBuilding();
  ScenarioBuilder b(Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.drive({28, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5}).drive({10, 5});
  b.drive({10, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  b.drive({28, 7}).drive({1, 7}).wait(2);
  MultiFloorSlamParams p;
  p.slam.initial_pose = b.samples().front().pose.planar();
  slam = new MultiFloorSlam(p);
  run(*slam, world, b.samples(), 1);
  return *slam;
}

void testRoundTrip() {
  const MultiFloorSlam& a = mappedBuilding();
  CHECK(a.floors().size() == 2);
  std::stringstream ss;
  a.saveMap(ss);
  MultiFloorSlam b;
  std::string err;
  CHECK(b.loadMap(ss, &err));
  CHECK(b.mapLoaded());
  CHECK(b.keyframes().size() == a.keyframes().size());
  CHECK(b.graph().numNodes() == a.graph().numNodes() && b.graph().numEdges() == a.graph().numEdges());
  CHECK_NEAR(b.graph().chi2(), a.graph().chi2(), 1e-6 * (1.0 + a.graph().chi2()));
  CHECK(b.floors().size() == 2);
  CHECK(b.numLoopClosures() == a.numLoopClosures());
  for (int f : {0, 1}) {
    std::cout << "floor " << f << " occupied cells: " << occupiedCount(a.floorMap(f)) << " / " << occupiedCount(b.floorMap(f)) << "\n";
    CHECK(occupiedCount(b.floorMap(f)) == occupiedCount(a.floorMap(f)));
  }
  CHECK(b.floorTracker().levels().size() == a.floorTracker().levels().size());
  std::cout << "round trip: " << b.keyframes().size() << " keyframes, " << b.graph().numEdges() << " edges, "
            << ss.str().size() / 1024 << " KiB\n";

  // Errors.
  MultiFloorSlam c;
  std::istringstream bad("hello\n");
  CHECK(!c.loadMap(bad, &err));
  std::stringstream again;
  a.saveMap(again);
  CHECK(!b.loadMap(again, &err));  // not a fresh instance
}

void testResumeByAppearance() {
  // Load the map and start on floor 1 somewhere else, facing the other way,
  // without a pose guess: the new segment must be fused by appearance, then
  // the robot is localised in the original map frame.
  const MultiFloorWorld world = twoFloorBuilding();
  std::stringstream ss;
  mappedBuilding().saveMap(ss);
  MultiFloorSlam slam;
  CHECK(slam.loadMap(ss));
  const std::size_t map_kf = slam.keyframes().size();
  slam.startInMap(1);

  ScenarioBuilder b(Pose4D(20.0, 7.1, 3.0, 3.14159), 20.0);
  b.drive({6, 7.1}).drive({6, 6.9}).drive({16, 6.9});
  run(slam, world, b.samples(), 7, 10000.0);
  const double err = (slam.pose().translation().head<2>() - b.samples().back().pose.translation().head<2>()).norm();
  std::cout << "resume on floor 1 without guess: fused " << slam.numRelocalizations() << ", pending "
            << slam.fusionPending() << ", final error " << err << " m, z " << slam.pose().z() << ", "
            << slam.keyframes().size() - map_kf << " new keyframes\n";
  CHECK(slam.numRelocalizations() >= 1);
  CHECK(!slam.fusionPending());
  CHECK(err < 0.1);
  CHECK(std::abs(slam.pose().z() - 3.0) < 0.2);
  CHECK(slam.floors().size() == 2);
  for (std::size_t k = map_kf; k < slam.keyframes().size(); ++k) CHECK(slam.keyframes()[k].floor == 1);
}

void testKidnappedWithFloorIdentification() {
  // Unknown start floor: identify it from appearance with the loaded map,
  // then start there.
  const MultiFloorWorld world = twoFloorBuilding();
  std::stringstream ss;
  mappedBuilding().saveMap(ss);
  MultiFloorSlam slam;
  CHECK(slam.loadMap(ss));
  FloorIdentifier id;
  id.addFromSlam(slam);

  ScenarioBuilder b(Pose4D(25.0, 6.9, 0.0, 3.14159), 20.0);
  b.drive({3, 6.9}).drive({3, 7.1}).drive({12, 7.1});
  const auto& truth = b.samples();
  LidarConfig lidar;
  lidar.range_noise_std = 0.02;
  // Identification on the first part of the drive (every 0.5 m).
  std::size_t i = 0;
  for (; i < truth.size() && truth[i].t < 30.0; i += 20) {
    lidar.seed = 7000 + i;
    id.observeScan(voxelDownsample(scanToPoints(simulateScan(world, truth[i].pose, lidar)), 0.05));
  }
  std::cout << "kidnapped: P(floor 0) = " << id.probability(0) << ", P(floor 1) = " << id.probability(1) << "\n";
  CHECK(id.mostLikely() == 0);
  CHECK(id.probability(0) > 0.9);

  slam.startInMap(id.mostLikely());
  const std::vector<TimedPose> rest(truth.begin() + static_cast<std::ptrdiff_t>(i), truth.end());
  run(slam, world, rest, 11, 20000.0);
  const double err = (slam.pose().translation().head<2>() - truth.back().pose.translation().head<2>()).norm();
  std::cout << "  then SLAM in the loaded map: fused " << slam.numRelocalizations() << ", final error " << err
            << " m\n";
  CHECK(slam.numRelocalizations() >= 1);
  CHECK(err < 0.1);
}

}  // namespace

int main() {
  testRoundTrip();
  testResumeByAppearance();
  testKidnappedWithFloorIdentification();
  TEST_MAIN_END();
}
