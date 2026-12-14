#include "mfslam/floor_identifier.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "mfslam/icp.hpp"
#include "mfslam/multi_floor_slam.hpp"

namespace mfslam {

FloorIdentifier::FloorIdentifier(const FloorIdentifierParams& p) : p_(p) {
  // The database is searched without position prior and without excluding
  // recent entries.
  p_.match.exclude_recent = 0;
  p_.match.max_prior_distance = std::numeric_limits<double>::infinity();
}

void FloorIdentifier::addFloor(int floor, double height) {
  if (floors_.count(floor)) throw std::invalid_argument("floor already added");
  floors_.emplace(floor, Floor{height, LoopDetector(p_.match), {}, {}, nullptr});
  reset();
}

void FloorIdentifier::addKeyframe(int floor, const PointCloud2& points, const SE2& pose) {
  auto it = floors_.find(floor);
  if (it == floors_.end()) throw std::invalid_argument("unknown floor");
  Floor& f = it->second;
  f.map.reset();
  f.db.add(static_cast<int>(f.points.size()), points);
  f.points.push_back(points);
  f.poses.push_back(pose);
}

void FloorIdentifier::addFromSlam(const MultiFloorSlam& slam) {
  for (const auto& s : slam.floors())
    if (!floors_.count(s.floor)) addFloor(s.floor, s.height);
  for (const auto& kf : slam.keyframes())
    addKeyframe(kf.floor, kf.points, slam.graph().node(kf.id).pose.planar());
}

void FloorIdentifier::reset() {
  belief_.clear();
  for (const auto& [id, f] : floors_) belief_[id] = 1.0 / static_cast<double>(floors_.size());
  inconsistent_ = false;
}

void FloorIdentifier::setFloor(int floor) {
  if (!floors_.count(floor)) throw std::invalid_argument("unknown floor");
  for (auto& [id, b] : belief_) b = id == floor ? 1.0 : 0.0;
  inconsistent_ = false;
}

void FloorIdentifier::normalise() {
  double s = 0.0;
  for (const auto& [id, b] : belief_) s += b;
  if (!(s > 0.0)) {
    reset();
    return;
  }
  for (auto& [id, b] : belief_) b /= s;
}

const Icp2D& FloorIdentifier::floorMap(Floor& f) {
  if (!f.map) {
    PointCloud2 all;
    for (std::size_t j = 0; j < f.poses.size(); ++j) {
      const auto w = transformPoints(f.points[j], f.poses[j]);
      all.insert(all.end(), w.begin(), w.end());
    }
    f.map = std::make_shared<Icp2D>(p_.match.icp);
    f.map->setTarget(voxelDownsample(all, p_.map_voxel));
  }
  return *f.map;
}

std::vector<FloorMatch> FloorIdentifier::observeScan(const PointCloud2& points) {
  std::vector<FloorMatch> out;
  if (floors_.empty() || points.empty()) return out;
  const ScanContext sc(points, p_.match.sc);

  // 1. Pose hypotheses from every floor's retrieval, pooled and deduplicated.
  std::vector<SE2> hyps;
  for (const auto& [id, f] : floors_) {
    int taken = 0;
    for (const auto& [k, c] : f.db.candidates(sc, 0)) {
      if (c.distance > p_.proposal_max_distance || taken >= p_.candidates_per_floor) break;
      ++taken;
      const SE2 h = f.poses[k] * SE2(0.0, 0.0, c.yaw);
      const bool dup = std::any_of(hyps.begin(), hyps.end(), [&](const SE2& o) {
        return (o.translation() - h.translation()).norm() < 0.3 && std::abs(wrapAngle(o.theta() - h.theta())) < 0.15;
      });
      if (!dup) hyps.push_back(h);
    }
  }

  // 2. Every floor scored at every hypothesis against its whole map.
  double s_max = 0.0;
  for (auto& [id, f] : floors_) {
    FloorMatch best;
    best.floor = id;
    if (!f.poses.empty()) {
      const Icp2D& icp = floorMap(f);
      for (const SE2& h : hyps) {
        const IcpResult r = icp.align(points, h);
        if (!r.converged) continue;
        std::size_t in = 0;
        for (const auto& q : points) {
          Neighbor nn;
          if (icp.tree().nearest(r.transform * q, nn, p_.inlier_distance)) ++in;
        }
        const double s = static_cast<double>(in) / static_cast<double>(points.size());
        if (s > best.score) {
          best.score = s;
          best.pose = r.transform;
        }
      }
    }
    s_max = std::max(s_max, best.score);
    out.push_back(best);
  }

  // Missed transitions: a little mass flows to every floor.
  const double n = static_cast<double>(belief_.size());
  for (auto& [id, b] : belief_) b = (1.0 - p_.missed_transition) * b + p_.missed_transition / n;
  // A scan no floor explains says nothing (unmapped spot, clutter).
  if (s_max >= p_.min_score) {
    for (const auto& m : out)
      if (m.score < s_max - p_.score_margin) belief_[m.floor] *= std::pow(p_.penalty, p_.appearance_weight);
  }
  normalise();
  return out;
}

void FloorIdentifier::observeTransition(double dz) {
  std::map<int, double> next;
  for (const auto& [to, f] : floors_) next[to] = 0.0;
  double best_l = 0.0;
  for (const auto& [from, b] : belief_) {
    if (b <= 0.0) continue;
    std::map<int, double> l;
    for (const auto& [to, f] : floors_) {
      if (to == from) continue;  // a transition always changes floor
      const double r = (f.height - floors_.at(from).height - dz) / p_.sigma_dz;
      l[to] = std::exp(-0.5 * r * r);
      best_l = std::max(best_l, l[to]);
    }
    // Belief mass moves along the plausible transitions. Each origin keeps its
    // own weight times how well dz fits from there (not renormalised per row:
    // an origin from which dz fits nowhere loses its mass).
    for (const auto& [to, v] : l) next[to] += b * v;
  }
  if (best_l < p_.min_transition_likelihood) {
    // Fits no pair of known floors: a new floor or a wrong map.
    inconsistent_ = true;
    reset();
    inconsistent_ = true;
    return;
  }
  belief_ = next;
  inconsistent_ = false;
  normalise();
}

int FloorIdentifier::mostLikely() const {
  int best = 0;
  double bp = -1.0;
  for (const auto& [id, b] : belief_)
    if (b > bp) {
      bp = b;
      best = id;
    }
  return best;
}

double FloorIdentifier::probability(int floor) const {
  const auto it = belief_.find(floor);
  return it == belief_.end() ? 0.0 : it->second;
}

std::set<int> FloorIdentifier::plausibleFloors(double ratio) const {
  std::set<int> out;
  const double best = probability(mostLikely());
  for (const auto& [id, b] : belief_)
    if (b >= ratio * best) out.insert(id);
  return out;
}

}  // namespace mfslam
