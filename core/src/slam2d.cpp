#include "mfslam/slam2d.hpp"

#include <cmath>

namespace mfslam {

namespace {
Eigen::Matrix3d diagInfo(double sxy, double sth) {
  Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
  I(0, 0) = I(1, 1) = 1.0 / (sxy * sxy);
  I(2, 2) = 1.0 / (sth * sth);
  return I;
}
}  // namespace

Slam2DParams::Slam2DParams() {
  icp.method = IcpMethod::PointToLine;
  icp.max_correspondence_distance = 0.5;
  icp.max_iterations = 30;
  loop.max_prior_distance = 5.0;
  loop.exclude_recent = 30;  // keyframes
  optimizer.method = OptimizerMethod::LevenbergMarquardt;
  optimizer.kernel = RobustKernel::Cauchy;
  optimizer.kernel_width = 3.0;
}

Slam2D::Slam2D(const Slam2DParams& p) : p_(p), loop_detector_(p.loop), local_map_(p.icp) {}

PointCloud2 Slam2D::preprocess(const LaserScan& scan) const {
  PointCloud2 pts;
  for (const auto& q : scanToPoints(scan))
    if (q.norm() >= p_.min_range) pts.push_back(q);
  return voxelDownsample(pts, p_.voxel_size);
}

SE2 Slam2D::processScan(const LaserScan& scan, const std::optional<SE2>& odometry) {
  const PointCloud2 pts = preprocess(scan);

  if (!initialised_) {
    initialised_ = true;
    pose_ = p_.initial_pose;
    last_odom_ = odometry;
    addKeyframe(scan, pts);
    return pose_;
  }

  // 1. Prediction.
  SE2 motion = last_motion_;
  if (odometry && last_odom_) motion = last_odom_->between(*odometry);
  last_odom_ = odometry;
  const SE2 predicted = pose_ * motion;

  // 2. Scan-to-local-map registration.
  if (!local_map_valid_) rebuildLocalMap();
  SE2 estimate = predicted;
  if (!pts.empty() && !local_map_.target().empty()) {
    const IcpResult r = local_map_.align(pts, predicted);
    const double frac = static_cast<double>(r.num_correspondences) / static_cast<double>(pts.size());
    if (r.num_correspondences >= p_.icp.min_correspondences && frac >= p_.min_match_fraction) estimate = r.transform;
  }
  last_motion_ = pose_.between(estimate);
  pose_ = estimate;

  // 3. Keyframe decision.
  const SE2 since_kf = graph_.node(keyframes_.back().id).pose.between(pose_);
  if (since_kf.translation().norm() >= p_.keyframe_distance || std::abs(since_kf.theta()) >= p_.keyframe_angle)
    addKeyframe(scan, pts);
  return pose_;
}

void Slam2D::addKeyframe(const LaserScan& scan, const PointCloud2& pts) {
  const int id = static_cast<int>(keyframes_.size());
  if (id == 0) {
    graph_.addNode(id, pose_, true);
  } else {
    const int prev = keyframes_.back().id;
    graph_.addNode(id, pose_);
    graph_.addEdge(prev, id, graph_.node(prev).pose.between(pose_), diagInfo(p_.odom_sigma_xy, p_.odom_sigma_theta),
                   EdgeType::Odometry);
  }
  keyframes_.push_back({id, scan, pts});
  local_map_valid_ = false;

  if (p_.enable_loop_closure) handleLoopClosure(id, pts);
}

void Slam2D::handleLoopClosure(int id, const PointCloud2& pts) {
  const auto lc = loop_detector_.addAndDetect(id, pts, graph_.node(id).pose);
  if (!lc) return;
  graph_.addEdge(lc->match_id, lc->query_id, lc->transform, diagInfo(p_.loop_sigma_xy, p_.loop_sigma_theta),
                 EdgeType::Loop);
  ++num_loops_;

  const SE2 before = graph_.node(id).pose;
  const OptimizerResult r = optimize(graph_, p_.optimizer);
  if (!r.success) return;
  // Move the current pose with its keyframe, refresh the detector's estimates.
  pose_ = graph_.node(id).pose * before.between(pose_);
  for (const auto& kf : keyframes_) loop_detector_.updatePoseEstimate(kf.id, graph_.node(kf.id).pose);
  local_map_valid_ = false;
}

void Slam2D::rebuildLocalMap() {
  PointCloud2 cloud;
  const int n = static_cast<int>(keyframes_.size());
  for (int k = std::max(0, n - p_.local_map_keyframes); k < n; ++k) {
    const auto world = transformPoints(keyframes_[k].points, graph_.node(keyframes_[k].id).pose);
    cloud.insert(cloud.end(), world.begin(), world.end());
  }
  local_map_.setTarget(voxelDownsample(cloud, p_.local_map_voxel));
  local_map_valid_ = true;
}

OccupancyGrid Slam2D::buildMap(const OccupancyGridParams& p) const {
  std::vector<int> ids;
  std::vector<LaserScan> scans;
  for (const auto& kf : keyframes_) {
    ids.push_back(kf.id);
    scans.push_back(kf.scan);
  }
  return buildOccupancyGrid(graph_, ids, scans, p);
}

}  // namespace mfslam
