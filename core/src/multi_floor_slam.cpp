#include "mfslam/multi_floor_slam.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <istream>
#include <iterator>
#include <ostream>
#include <sstream>

#include "mfslam/optimizer4d.hpp"

namespace mfslam {

MultiFloorSlamParams::MultiFloorSlamParams() = default;

MultiFloorSlam::MultiFloorSlam(const MultiFloorSlamParams& p) : p_(p), tracker_(p.floor), local_map_(p.slam.icp), transit_ref_(p.slam.icp) {}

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
    last_odom_ = odometry;
    if (map_loaded_) {
      // Resume in a loaded map: start at the guess (or the map origin) at the
      // height of the start floor; the segment is fused later.
      double z = 0.0;
      for (const auto& f : floors())
        if (f.floor == tracker_.currentFloor()) z = f.height;
      pose_ = Pose4D(start_guess_.value_or(SE2()), z);
      resume_pending_ = true;
    } else {
      pose_ = Pose4D(p_.slam.initial_pose, 0.0);  // z = 0 on the starting floor
    }
    addKeyframe(t, scan, pts);
    return pose_;
  }

  // Prediction.
  SE2 motion = last_motion_;
  if (odometry && last_odom_) motion = last_odom_->between(*odometry);
  last_odom_ = odometry;
  const SE2 predicted = pose_.planar() * motion;

  if (tracker_.inTransition()) {
    // Between floors there is no floor map to match, but scans still show
    // how the robot turned: wheels slip when it turns on the spot in a lift,
    // and a new floor's map would inherit that heading error. Scans are
    // matched against one reference scan (consecutive scans would add up
    // their noise while the robot waits in a small cabin).
    SE2 estimate = predicted;
    bool matched = false;
    if (transit_ref_valid_ && !pts.empty()) {
      const SE2 guess = transit_ref_pose_.between(predicted);
      const IcpResult r = transit_ref_.align(pts, guess);
      const SE2 correction = guess.between(r.transform);
      const bool plausible = !odometry || (correction.translation().norm() <= p_.max_icp_correction &&
                                           std::abs(correction.theta()) <= p_.max_icp_correction_angle);
      const double frac = static_cast<double>(r.num_correspondences) / static_cast<double>(pts.size());
      matched = r.converged && r.rmse <= p_.transition_max_rmse &&
                r.num_correspondences >= p_.slam.icp.min_correspondences && frac >= p_.slam.min_match_fraction &&
                plausible;
      if (matched) estimate = transit_ref_pose_ * r.transform;
    }
    if (!matched && !pts.empty()) {
      transit_ref_.setTarget(pts);
      transit_ref_pose_ = estimate;
      transit_ref_valid_ = true;
    }
    // z follows the altitude change since the last keyframe's floor; it is
    // set from the confirmed change on arrival.
    last_motion_ = pose_.planar().between(estimate);
    pose_ = Pose4D(estimate, graph_.node(last_keyframe_).pose.z() + tracker_.heightChangeSoFar());
    return pose_;
  }

  transit_ref_valid_ = false;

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

  bool resume = false;
  if (resume_pending_) {
    // First keyframe after loading a map: not connected to the map yet. Held
    // fixed (gauge of its own segment) until it is fused.
    resume_pending_ = false;
    resume = true;
    graph_.addNode(id, pose_, true, floor);
  } else if (id == 0) {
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
  grid_dirs_.push_back(p_.grid_prior ? gridDirection(pts, p_.grid) : std::nullopt);
  addGridAnchor(id);
  addGridEdge(id);
  last_keyframe_ = id;
  local_map_valid_ = false;

  FloorData& fd = floorData(floor);
  const bool known_floor = !fd.keyframe_ids.empty();
  fd.keyframe_ids.push_back(id);

  if (after_transition || resume || id == 0) {
    segment_start_ = id;
    fusion_pending_ = (after_transition || resume) && known_floor;
  }
  if (fusion_pending_) {
    // On a floor seen before but not yet tied to its map: first search near
    // the estimate (if there is one), then by appearance over the whole floor.
    const bool near_estimate = after_transition || (resume && start_guess_);
    if (!tryLoopClosure(id, pts, near_estimate ? LoopMode::Relocalize : LoopMode::Normal))
      tryLoopClosure(id, pts, LoopMode::Appearance, /*register_keyframe=*/false);
  } else if (p_.slam.enable_loop_closure) {
    tryLoopClosure(id, pts, LoopMode::Normal);
  } else {
    fd.detector.addAndDetect(id, pts, pose_.planar());
  }
  // Floor-to-floor alignment through shared walls. Not while the segment is
  // waiting to be fused into its floor's map (its position is not known yet).
  if (p_.cross_floor_alignment && !fusion_pending_ && floors_.size() > 1 &&
      (after_transition || id % std::max(1, p_.cross_floor_every) == 0) && tryCrossFloor(id, pts))
    ++cross_floor_since_opt_;
  // Without loop closures (a floor visited once), the grid and cross-floor
  // edges still need an optimisation to act.
  if (grid_edges_since_opt_ >= p_.grid_optimise_every || cross_floor_since_opt_ >= p_.cross_floor_optimise_every) {
    cross_floor_since_opt_ = 0;
    runOptimisation();
  }
}

bool MultiFloorSlam::tryCrossFloor(int id, const PointCloud2& pts) {
  const Pose4D& me = graph_.node(id).pose;
  const int my_floor = graph_.node(id).floor;
  // Nearest keyframe of every other floor within the radius.
  std::vector<std::pair<double, int>> cands;
  for (const auto& [floor, fd] : floors_) {
    if (floor == my_floor) continue;
    double best = p_.cross_floor_radius;
    int best_k = -1;
    for (int k : fd.keyframe_ids) {
      const double d = (graph_.node(k).pose.planar().translation() - me.planar().translation()).norm();
      if (d <= best) {
        best = d;
        best_k = k;
      }
    }
    if (best_k >= 0) cands.emplace_back(best, best_k);
  }
  std::sort(cands.begin(), cands.end());
  LoopDetectorParams lp = p_.slam.loop;
  lp.min_inlier_fraction = p_.cross_floor_min_inlier_fraction;
  for (const auto& [d, k] : cands) {
    const SE2 guess = graph_.node(k).pose.planar().between(me.planar());
    const auto v = verifyLoop(pts, keyframes_[k].points, guess, lp);
    if (!v) continue;
    // Within the radius the estimate is already close: a large correction is
    // a wrong match (a similar wall elsewhere), not drift.
    const SE2 corr = guess.between(v->transform);
    if (corr.translation().norm() > p_.cross_floor_radius || std::abs(corr.theta()) > 0.1) continue;
    // x, y and yaw from the scans; z stays as it is (no information).
    const Pose4D rel(v->transform, me.z() - graph_.node(k).pose.z());
    Matrix4d info = information4D(p_.cross_floor_sigma_xy, 1.0, p_.cross_floor_sigma_yaw);
    info(2, 2) = 1e-9;
    graph_.addEdge(k, id, rel, info, EdgeType::InterFloor);
    ++num_cross_floor_;
    return true;
  }
  return false;
}

void MultiFloorSlam::addGridAnchor(int id) {
  // The grid direction in the map frame comes from the first keyframes with
  // a clear grid (the anchors), at their estimates when they were made: close
  // to the start pose, which fixes the map frame, so their headings are
  // accurate. It is then frozen. Taken from optimised estimates instead, the
  // grid and every keyframe following it could turn together, held only by
  // the first odometry edges.
  if (grid_angle_ || !isGridAnchor(id)) return;
  const auto& g = grid_dirs_[static_cast<std::size_t>(id)];
  const double a = graph_.node(id).pose.yaw() + g->angle;
  const double sig = std::max(g->sigma, p_.grid_min_sigma);
  grid_sum_ += Eigen::Vector2d(std::cos(4.0 * a), std::sin(4.0 * a)) / (sig * sig);
  if (++grid_anchors_ >= p_.grid_anchor_keyframes && grid_sum_.norm() > 0.0)
    grid_angle_ = wrapQuarter(std::atan2(grid_sum_.y(), grid_sum_.x()) / 4.0);
}

bool MultiFloorSlam::isGridAnchor(int id) const {
  int n = 0;
  for (int k = 0; k <= id && k < static_cast<int>(grid_dirs_.size()); ++k)
    if (grid_dirs_[static_cast<std::size_t>(k)] && ++n > p_.grid_anchor_keyframes) return false;
  return grid_dirs_[static_cast<std::size_t>(id)].has_value();
}

namespace {
/// Yaw-only grid edge from node 0 (fixed: a prior on the keyframe's yaw).
/// x, y and z carry no information; they stay at the current relative pose.
Pose4D gridMeasurement(const Pose4D& from, const Pose4D& to, double target_yaw) {
  const Pose4D rel = from.between(to);
  return Pose4D(rel.x(), rel.y(), rel.z(), wrapAngle(target_yaw - from.yaw()));
}
}  // namespace

void MultiFloorSlam::addGridEdge(int id) {
  if (!p_.grid_prior || id == 0 || !graph_.hasNode(0)) return;
  const auto& g = grid_dirs_[static_cast<std::size_t>(id)];
  if (!g || isGridAnchor(id)) return;
  const auto& grid = grid_angle_;
  if (!grid) return;
  const Pose4D& p = graph_.node(id).pose;
  const double r = wrapQuarter(*grid - g->angle - p.yaw());
  if (std::abs(r) > p_.grid_gate) return;
  const double sig = std::max(g->sigma, p_.grid_min_sigma);
  Matrix4d info = Matrix4d::Identity() * 1e-9;
  info(3, 3) = 1.0 / (sig * sig);
  graph_.addEdge(0, id, gridMeasurement(graph_.node(0).pose, p, p.yaw() + r), info, EdgeType::Heading);
  ++num_grid_edges_;
  ++grid_edges_since_opt_;
}

void MultiFloorSlam::updateGridEdges() {
  const auto& grid = grid_angle_;
  if (!grid) return;
  const auto& edges = graph_.edges();
  for (std::size_t i = 0; i < edges.size(); ++i) {
    const auto& e = edges[i];
    if (e.type != EdgeType::Heading) continue;
    const auto& g = grid_dirs_[static_cast<std::size_t>(e.to)];
    if (!g) continue;
    const Pose4D& p = graph_.node(e.to).pose;
    const double r = wrapQuarter(*grid - g->angle - p.yaw());
    graph_.setEdgeMeasurement(i, gridMeasurement(graph_.node(e.from).pose, p, p.yaw() + r));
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
    // A resumed segment was held fixed while floating; now the map anchors it.
    if (map_loaded_ && segment_start_ > 0) graph_.setFixed(segment_start_, false);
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
  grid_edges_since_opt_ = 0;
  updateGridEdges();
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

void MultiFloorSlam::saveMap(std::ostream& out) const {
  out << "MFSLAM_MAP 1\n" << std::setprecision(17);
  for (const auto& l : tracker_.levels()) out << "LEVEL " << l.id << ' ' << l.height << ' ' << l.visits << '\n';
  for (const auto& kf : keyframes_) {
    const auto& s = kf.scan;
    out << "KEYFRAME " << kf.id << ' ' << kf.floor << ' ' << kf.t << ' ' << s.angle_min << ' ' << s.angle_increment
        << ' ' << s.range_min << ' ' << s.range_max << ' ' << s.ranges.size();
    out << std::setprecision(9);  // float32 precision, as in sensor_msgs/LaserScan
    for (double r : s.ranges) out << ' ' << r;
    out << std::setprecision(17) << '\n';
  }
  graph_.save(out);
}

bool MultiFloorSlam::loadMap(std::istream& in, std::string* error) {
  auto fail = [&](const std::string& msg) {
    if (error) *error = msg;
    return false;
  };
  if (initialised_ || !keyframes_.empty()) return fail("loadMap needs a fresh instance");
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::istringstream lines(text);
  std::string line;
  if (!std::getline(lines, line) || line.rfind("MFSLAM_MAP 1", 0) != 0) return fail("not an mfslam map (version 1)");

  std::vector<FloorLevel> levels;
  std::vector<FloorKeyframe> kfs;
  while (std::getline(lines, line)) {
    std::istringstream ss(line);
    std::string tag;
    if (!(ss >> tag)) continue;
    if (tag == "LEVEL") {
      FloorLevel l;
      if (!(ss >> l.id >> l.height >> l.visits)) return fail("bad LEVEL line");
      levels.push_back(l);
    } else if (tag == "KEYFRAME") {
      FloorKeyframe kf;
      std::size_t n = 0;
      if (!(ss >> kf.id >> kf.floor >> kf.t >> kf.scan.angle_min >> kf.scan.angle_increment >> kf.scan.range_min >>
            kf.scan.range_max >> n))
        return fail("bad KEYFRAME line");
      kf.scan.ranges.resize(n);
      for (double& r : kf.scan.ranges) {
        std::string tok;  // "inf" / "nan" are not read by operator>> on all platforms
        if (!(ss >> tok)) return fail("short KEYFRAME line");
        r = std::strtod(tok.c_str(), nullptr);
      }
      kf.points = preprocess(kf.scan);
      kfs.push_back(std::move(kf));
    }
  }
  std::istringstream graph_text(text);
  PoseGraph4D g;
  std::string gerr;
  if (!g.load(graph_text, &gerr)) return fail("graph: " + gerr);
  for (std::size_t i = 0; i < kfs.size(); ++i) {
    if (kfs[i].id != static_cast<int>(i)) return fail("keyframe ids must be 0..n-1 in order");
    if (!g.hasNode(kfs[i].id)) return fail("keyframe without graph node");
  }

  graph_ = std::move(g);
  keyframes_ = std::move(kfs);
  grid_dirs_.clear();
  grid_angle_.reset();
  grid_anchors_ = 0;
  grid_sum_.setZero();
  for (const auto& kf : keyframes_) {
    grid_dirs_.push_back(p_.grid_prior ? gridDirection(kf.points, p_.grid) : std::nullopt);
    addGridAnchor(kf.id);  // from the saved (optimised) poses
  }
  floors_.clear();
  for (const auto& kf : keyframes_) {
    FloorData& fd = floorData(kf.floor);
    fd.keyframe_ids.push_back(kf.id);
    fd.detector.add(kf.id, kf.points, graph_.node(kf.id).pose.planar());
  }
  for (const auto& e : graph_.edges())
    if (e.type == EdgeType::Loop) {
      ++num_loops_;
      ++floorData(graph_.node(e.to).floor).loops;
    } else if (e.type == EdgeType::Heading) {
      ++num_grid_edges_;
    }
  last_keyframe_ = keyframes_.empty() ? -1 : keyframes_.back().id;
  tracker_.restore(levels, keyframes_.empty() ? 0 : keyframes_.front().floor);
  map_loaded_ = true;
  local_map_valid_ = false;
  return true;
}

void MultiFloorSlam::startInMap(int floor, const std::optional<SE2>& pose_guess) {
  tracker_.restore(tracker_.levels(), floor);
  start_guess_ = pose_guess;
}

}  // namespace mfslam
