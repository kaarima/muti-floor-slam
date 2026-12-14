#include "mfslam/multi_floor_slam.hpp"

#include <algorithm>
#include <cmath>

#include "mfslam/optimizer4d.hpp"

namespace mfslam {

MultiFloorSlamParams::MultiFloorSlamParams() = default;

MultiFloorSlam::MultiFloorSlam(const MultiFloorSlamParams& p) : p_(p), tracker_(p.floor), local_map_(p.slam.icp) {}

PointCloud2 MultiFloorSlam::preprocess(const LaserScan& scan) const {
  PointCloud2 pts;
  for (const auto& q : scanToPoints(scan))
    if (q.norm() >= p_.slam.min_range) pts.push_back(q);
  return voxelDownsample(pts, p_.slam.voxel_size);
}

MultiFloorSlam::FloorData& MultiFloorSlam::floorData(int floor) {
  auto it = floors_.find(floor);
  if (it == floors_.end()) it = floors_.emplace(floor, FloorData{LoopDetector(p_.slam.loop), {}, 0}).first;
  return it->second;
}

void MultiFloorSlam::processAltitude(double t, double altitude) {
  const auto ev = tracker_.update(t, altitude, Point2(pose_.x(), pose_.y()));
  if (!ev) return;
  events_.push_back(*ev);
  pending_transition_ = ev;
  local_map_valid_ = false;
}

Pose4D MultiFloorSlam::processScan(double t, const LaserScan& scan, const std::optional<SE2>& odometry) {
  const PointCloud2 pts = preprocess(scan);
  if (!initialised_) {
    initialised_ = true;
    pose_ = Pose4D(p_.slam.initial_pose, 0.0);  // z = 0 on the starting floor
    last_odom_ = odometry;
    addKeyframe(t, scan, pts);
    return pose_;
  }

  // Prediction.
  SE2 motion = last_motion_;
  if (odometry && last_odom_) motion = last_odom_->between(*odometry);
  last_odom_ = odometry;
  const SE2 predicted = pose_.planar() * motion;

  if (tracker_.inTransition()) {
    // Between floors: odometry only, z follows nothing (set on arrival).
    last_motion_ = motion;
    pose_ = Pose4D(predicted, pose_.z());
    return pose_;
  }

  // Arrived on a floor after a transition: start or rejoin that floor.
  if (pending_transition_) {
    last_motion_ = motion;
    pose_ = Pose4D(predicted, pose_.z());
    addKeyframe(t, scan, pts);
    return pose_;
  }

  // Scan-to-local-map tracking on the current floor.
  if (!local_map_valid_) rebuildLocalMap();
  SE2 estimate = predicted;
  if (!pts.empty() && !local_map_.target().empty()) {
    const IcpResult r = local_map_.align(pts, predicted);
    const double frac = static_cast<double>(r.num_correspondences) / static_cast<double>(pts.size());
    const SE2 correction = predicted.between(r.transform);
    // With odometry, a large disagreement means the scan does not show this
    // floor (e.g. an elevator cabin before the transition is detected).
    const bool plausible = !odometry || (correction.translation().norm() <= p_.max_icp_correction &&
                                         std::abs(correction.theta()) <= p_.max_icp_correction_angle);
    if (r.num_correspondences >= p_.slam.icp.min_correspondences && frac >= p_.slam.min_match_fraction && plausible)
      estimate = r.transform;
  }
  last_motion_ = pose_.planar().between(estimate);
  pose_ = Pose4D(estimate, pose_.z());

  const SE2 since_kf = graph_.node(last_keyframe_).pose.planar().between(estimate);
  if (since_kf.translation().norm() >= p_.slam.keyframe_distance ||
      std::abs(since_kf.theta()) >= p_.slam.keyframe_angle)
    addKeyframe(t, scan, pts);
  return pose_;
}

void MultiFloorSlam::addKeyframe(double t, const LaserScan& scan, const PointCloud2& pts) {
  const int id = static_cast<int>(keyframes_.size());
  const int floor = tracker_.currentFloor();
  const Matrix4d level_info =
      information4D(p_.slam.odom_sigma_xy, p_.level_sigma_z, p_.slam.odom_sigma_theta);
  bool after_transition = false;

  if (id == 0) {
    graph_.addNode(id, pose_, true, floor);
  } else if (pending_transition_) {
    after_transition = true;
    // First keyframe after a floor change: z from the measured height change.
    const FloorEvent ev = *pending_transition_;
    pending_transition_.reset();
    const Pose4D& prev = graph_.node(last_keyframe_).pose;
    pose_ = Pose4D(pose_.planar(), prev.z() + ev.dz);
    // Joining a known floor: its keyframes tell the height better than the
    // barometer chain.
    const auto known = floors_.find(floor);
    if (known != floors_.end() && !known->second.keyframe_ids.empty())
      pose_ = Pose4D(pose_.planar(), graph_.node(known->second.keyframe_ids.back()).pose.z());
    graph_.addNode(id, pose_, false, floor);
    const Pose4D rel = prev.between(Pose4D(pose_.planar(), prev.z() + ev.dz));
    transition_edge_ = static_cast<int>(graph_.numEdges());
    graph_.addEdge(last_keyframe_, id, rel,
                   information4D(p_.transition_sigma_xy, p_.transition_sigma_z, p_.transition_sigma_yaw),
                   EdgeType::InterFloor);
  } else {
    graph_.addNode(id, pose_, false, floor);
    graph_.addEdge(last_keyframe_, id, graph_.node(last_keyframe_).pose.between(pose_), level_info,
                   EdgeType::Odometry);
  }
  keyframes_.push_back({id, floor, t, scan, pts});
  last_keyframe_ = id;
  local_map_valid_ = false;

  FloorData& fd = floorData(floor);
  const bool known_floor = !fd.keyframe_ids.empty();
  fd.keyframe_ids.push_back(id);

  if (after_transition || id == 0) {
    segment_start_ = id;
    fusion_pending_ = after_transition && known_floor;
  }
  if (fusion_pending_) {
    // On a floor seen before but not yet tied to its map: first search near
    // the odometry estimate, then by appearance over the whole floor.
    if (!tryLoopClosure(id, pts, after_transition ? LoopMode::Relocalize : LoopMode::Normal))
      tryLoopClosure(id, pts, LoopMode::Appearance, /*register_keyframe=*/false);
  } else if (p_.slam.enable_loop_closure) {
    tryLoopClosure(id, pts, LoopMode::Normal);
  } else {
    fd.detector.addAndDetect(id, pts, pose_.planar());
  }
}

bool MultiFloorSlam::tryLoopClosure(int id, const PointCloud2& pts, LoopMode mode, bool register_keyframe) {
  FloorData& fd = floorData(graph_.node(id).floor);
  const SE2 est = pose_.planar();
  const LoopDetectorParams& lp = p_.slam.loop;
  std::optional<LoopClosure> lc;

  auto verifyAgainst = [&](int k, const SE2& guess) {
    auto v = verifyLoop(pts, keyframes_[k].points, guess, lp);
    if (v) {
      v->query_id = id;
      v->match_id = k;
      lc = v;
    }
    return v.has_value();
  };

  if (mode == LoopMode::Normal) {
    lc = fd.detector.addAndDetect(id, pts, est);
  } else if (mode == LoopMode::Relocalize) {
    // Just arrived: keyframes of this floor near the odometry estimate, nearest
    // first (all are old, none is "recent").
    std::vector<std::pair<double, int>> cands;
    for (int k : fd.keyframe_ids) {
      if (k >= segment_start_) continue;
      const double d = (graph_.node(k).pose.planar().translation() - est.translation()).norm();
      if (d <= p_.relocalization_radius) cands.emplace_back(d, k);
    }
    std::sort(cands.begin(), cands.end());
    if (cands.size() > 5) cands.resize(5);
    for (const auto& [d, k] : cands)
      if (verifyAgainst(k, graph_.node(k).pose.planar().between(est))) break;
    if (register_keyframe) fd.detector.addAndDetect(id, pts, est);
  } else {
    // Appearance only: Scan Context over this floor's older keyframes, ICP
    // from the descriptor yaw (the estimate may be far off).
    const auto cands = fd.detector.candidates(ScanContext(pts, lp.sc), 0);
    int tried = 0;
    for (const auto& [k, m] : cands) {
      if (k >= segment_start_ || m.distance > lp.max_distance) continue;
      if (++tried > lp.max_verifications) break;
      if (verifyAgainst(k, SE2(0.0, 0.0, m.yaw))) break;
    }
    if (register_keyframe) fd.detector.addAndDetect(id, pts, est);
  }
  if (!lc) return false;

  // Joining the current segment to the floor's older map: move the whole
  // segment rigidly so the match holds before optimising. Otherwise a large
  // but correct correction looks like an outlier to the robust kernel.
  const bool fuses = fusion_pending_ && lc->match_id < segment_start_;
  if (fuses) {
    const SE2 target = graph_.node(lc->match_id).pose.planar() * lc->transform;
    const SE2 correction = target * graph_.node(id).pose.planar().inverse();
    for (int k = segment_start_; k <= id; ++k) {
      const Pose4D& p = graph_.node(k).pose;
      graph_.setPose(k, Pose4D(correction * p.planar(), p.z()));
    }
    pose_ = Pose4D(correction * pose_.planar(), pose_.z());
    fusion_pending_ = false;
    ++num_relocs_;
    // A correction far beyond the transition noise means the odometry across
    // the transition was wrong (slip on stairs, robot carried, ...): keep the
    // edge's height change, drop its planar part, which would otherwise bend
    // the floor we came from.
    if (transition_edge_ >= 0 &&
        (correction.translation().norm() > 3.0 * p_.transition_sigma_xy ||
         std::abs(correction.theta()) > 3.0 * p_.transition_sigma_yaw)) {
      Matrix4d info = graph_.edges()[transition_edge_].information;
      for (int i : {0, 1, 3}) {
        info.row(i) *= 1e-6;
        info.col(i) *= 1e-6;
      }
      graph_.setEdgeInformation(static_cast<std::size_t>(transition_edge_), info);
      ++num_transition_fixes_;
    }
  }

  const Pose4D rel(lc->transform, 0.0);  // same floor: no height change
  graph_.addEdge(lc->match_id, lc->query_id, rel,
                 information4D(p_.slam.loop_sigma_xy, p_.level_sigma_z, p_.slam.loop_sigma_theta), EdgeType::Loop);
  ++num_loops_;
  ++fd.loops;
  runOptimisation();
  return true;
}

void MultiFloorSlam::runOptimisation() {
  const int id = last_keyframe_;
  const Pose4D before = graph_.node(id).pose;
  const OptimizerResult r = optimize(graph_, p_.slam.optimizer);
  if (!r.success) return;
  const Pose4D& after = graph_.node(id).pose;
  pose_ = after * before.between(pose_);
  for (auto& [floor, fd] : floors_)
    for (int k : fd.keyframe_ids) fd.detector.updatePoseEstimate(k, graph_.node(k).pose.planar());
  local_map_valid_ = false;
}

void MultiFloorSlam::rebuildLocalMap() {
  PointCloud2 cloud;
  const auto it = floors_.find(tracker_.currentFloor());
  if (it != floors_.end()) {
    // Most recent keyframes of this floor within the radius.
    const auto& ids = it->second.keyframe_ids;
    int used = 0;
    for (auto k = ids.rbegin(); k != ids.rend() && used < p_.slam.local_map_keyframes; ++k) {
      // Until the segment is fused, older keyframes of this floor are not
      // aligned with it.
      if (fusion_pending_ && *k < segment_start_) continue;
      const SE2 kp = graph_.node(*k).pose.planar();
      if ((kp.translation() - pose_.planar().translation()).norm() > p_.local_map_radius) continue;
      const auto world = transformPoints(keyframes_[*k].points, kp);
      cloud.insert(cloud.end(), world.begin(), world.end());
      ++used;
    }
  }
  local_map_.setTarget(voxelDownsample(cloud, p_.slam.local_map_voxel));
  local_map_valid_ = true;
}

std::vector<FloorSummary> MultiFloorSlam::floors() const {
  std::vector<FloorSummary> out;
  for (const auto& [floor, fd] : floors_) {
    FloorSummary s;
    s.floor = floor;
    s.keyframes = static_cast<int>(fd.keyframe_ids.size());
    s.loop_closures = fd.loops;
    for (int k : fd.keyframe_ids) s.height += graph_.node(k).pose.z();
    if (s.keyframes > 0) s.height /= s.keyframes;
    out.push_back(s);
  }
  return out;
}

OccupancyGrid MultiFloorSlam::floorMap(int floor, const OccupancyGridParams& p) const {
  OccupancyGrid grid(p);
  const auto it = floors_.find(floor);
  if (it == floors_.end()) return grid;
  for (int k : it->second.keyframe_ids) grid.insertScan(keyframes_[k].scan, graph_.node(k).pose.planar());
  return grid;
}

}  // namespace mfslam
