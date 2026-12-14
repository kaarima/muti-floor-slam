#pragma once
// Online 2D LiDAR SLAM for a single floor.
//
// Front-end: every scan is registered with point-to-line ICP against a local
// map made of the last few keyframes (scan-to-map reduces drift compared with
// scan-to-scan). The initial guess comes from wheel odometry if given, else
// from a constant-velocity model. A new keyframe is created when the robot has
// moved or turned enough; consecutive keyframes are linked by odometry edges.
//
// Back-end: each keyframe is checked for loop closures (Scan Context + ICP
// verification, searched around the current estimate). Every accepted loop
// triggers a Levenberg-Marquardt optimisation with a Cauchy kernel on loop
// edges, after which the current pose and the local map are corrected.

#include <optional>
#include <vector>

#include "mfslam/icp.hpp"
#include "mfslam/occupancy_grid.hpp"
#include "mfslam/optimizer2d.hpp"
#include "mfslam/pose_graph2d.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/scan_context.hpp"

namespace mfslam {

struct Slam2DParams {
  /// Pose of the first scan in the map frame (identity: the map frame is the
  /// start pose).
  SE2 initial_pose;
  /// Scan preprocessing.
  double voxel_size = 0.05;
  double min_range = 0.15;
  /// Front-end registration.
  IcpParams icp;
  int local_map_keyframes = 10;
  double local_map_voxel = 0.05;
  /// A registration is rejected if fewer than this fraction of scan points
  /// found a correspondence; the prediction is used instead.
  double min_match_fraction = 0.3;
  /// Keyframe creation thresholds.
  double keyframe_distance = 0.3;  ///< m
  double keyframe_angle = 0.2;     ///< rad
  /// Odometry edge noise between keyframes (standard deviations).
  double odom_sigma_xy = 0.02;
  double odom_sigma_theta = 0.005;
  /// Loop closure.
  bool enable_loop_closure = true;
  LoopDetectorParams loop;  ///< max_prior_distance is used as search radius
  double loop_sigma_xy = 0.05;
  double loop_sigma_theta = 0.01;
  /// Back-end.
  OptimizerParams optimizer;

  Slam2DParams();
};

struct Keyframe {
  int id = 0;
  LaserScan scan;
  PointCloud2 points;  ///< preprocessed, sensor frame
};

class Slam2D {
 public:
  explicit Slam2D(const Slam2DParams& p = Slam2DParams());

  /// Processes one scan. `odometry` is the wheel-odometry pose in its own
  /// (drifting) frame at the scan time; pass nullopt if not available.
  /// Returns the estimated robot pose in the map frame.
  SE2 processScan(const LaserScan& scan, const std::optional<SE2>& odometry = std::nullopt);

  const SE2& pose() const { return pose_; }
  const PoseGraph2D& graph() const { return graph_; }
  const std::vector<Keyframe>& keyframes() const { return keyframes_; }
  int numLoopClosures() const { return num_loops_; }
  const Slam2DParams& params() const { return p_; }

  /// Builds an occupancy grid from all keyframes at their current estimates.
  OccupancyGrid buildMap(const OccupancyGridParams& p = OccupancyGridParams()) const;

 private:
  PointCloud2 preprocess(const LaserScan& scan) const;
  void addKeyframe(const LaserScan& scan, const PointCloud2& pts);
  void rebuildLocalMap();
  void handleLoopClosure(int query_id, const PointCloud2& pts);

  Slam2DParams p_;
  PoseGraph2D graph_;
  std::vector<Keyframe> keyframes_;
  LoopDetector loop_detector_;
  Icp2D local_map_;
  bool local_map_valid_ = false;

  SE2 pose_;                      ///< current robot pose (map frame)
  SE2 last_motion_;               ///< for the constant-velocity model
  std::optional<SE2> last_odom_;  ///< previous odometry reading
  bool initialised_ = false;
  int num_loops_ = 0;
};

}  // namespace mfslam
