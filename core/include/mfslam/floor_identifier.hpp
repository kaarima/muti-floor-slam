#pragma once
// Which floor am I on? A discrete Bayes filter (hidden Markov model) over the
// floors of a mapped building.
//
// Evidence:
//  * Appearance: each scan gets a score per floor, the fraction of its points
//    that floor's map explains (within inlier_distance after ICP). Pose
//    hypotheses come from Scan Context retrieval on *every* floor and are
//    pooled; each floor is then scored at all of them against its whole map.
//    This assumes all floors share one map frame (as built by
//    MultiFloorSlam). Floors scoring within score_margin of the best are
//    equally consistent; floors below get `penalty`, tempered by
//    appearance_weight because consecutive scans are correlated. On floors
//    that look the same all scores are within the margin and the belief stays
//    ambiguous instead of drifting to a random floor.
//    Two earlier versions failed: "verified match or not" per floor (on
//    identical floors the threshold decided at random, belief random-walked to
//    0.65 on a wrong floor) and per-floor retrieval only (a floor whose own
//    retrieval missed the place scored 0 and was penalised for nothing).
//  * Floor changes: a transition with measured height change dz moves the
//    belief with P(f' | f, dz) ~ N(h(f') - h(f) - dz; 0, sigma_dz^2). This is
//    what separates identical floors: after "up 3 m, then down 6 m", only the
//    top floor fits.
//  * Between transitions a small leak (missed_transition) keeps every floor
//    possible.
// A floor change that fits no known pair of floors marks the state as
// inconsistent (unknown floor or wrong map) and resets the belief.

#include <map>
#include <memory>
#include <set>
#include <vector>

#include "mfslam/icp.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/scan_context.hpp"

namespace mfslam {

class MultiFloorSlam;

struct FloorIdentifierParams {
  LoopDetectorParams match;       ///< retrieval (Scan Context) and ICP settings
  int candidates_per_floor = 3;   ///< Scan Context candidates per floor used as pose hypotheses
  double proposal_max_distance = 0.3;  ///< descriptor distance limit for a hypothesis
  double map_voxel = 0.05;        ///< m, voxel size of each floor's scoring map
  double inlier_distance = 0.1;   ///< m
  double min_score = 0.93;        ///< best score below this: no floor explains the scan well, no update
  double score_margin = 0.03;     ///< floors this close to the best score are consistent
  double penalty = 0.5;           ///< likelihood of a floor below the margin
  double appearance_weight = 0.5; ///< tempering exponent of an appearance update
  double sigma_dz = 0.4;          ///< m, height-change noise of a transition
  double missed_transition = 1e-3;///< per appearance update
  double min_transition_likelihood = 1e-4;  ///< below this for all pairs: inconsistent
};

struct FloorMatch {
  int floor = 0;
  double score = 0.0;  ///< fraction of scan points explained by this floor's map
  SE2 pose;            ///< best scan pose in the (shared) map frame
};

class FloorIdentifier {
 public:
  explicit FloorIdentifier(const FloorIdentifierParams& p = FloorIdentifierParams());

  /// Map database. Floors need a height (relative, any common reference).
  void addFloor(int floor, double height);
  /// A keyframe of `floor`: points in the sensor frame and its map pose.
  void addKeyframe(int floor, const PointCloud2& points, const SE2& pose);
  /// Fills the database from a finished multi-floor SLAM run.
  void addFromSlam(const MultiFloorSlam& slam);

  /// Uniform belief over all floors (e.g. at a kidnapped start).
  void reset();
  /// Belief concentrated on one floor (e.g. start on a known floor).
  void setFloor(int floor);

  /// Appearance update with a scan (points in the sensor frame). Returns the
  /// per-floor scores.
  std::vector<FloorMatch> observeScan(const PointCloud2& points);
  /// Floor-change update with the measured height change.
  void observeTransition(double dz);

  const std::map<int, double>& belief() const { return belief_; }
  int mostLikely() const;
  double probability(int floor) const;
  /// Floors whose probability is at least `ratio` times the best one's.
  std::set<int> plausibleFloors(double ratio = 0.5) const;
  /// True after a transition that fits no pair of known floors.
  bool inconsistent() const { return inconsistent_; }
  std::size_t numFloors() const { return floors_.size(); }

 private:
  struct Floor {
    double height = 0.0;
    LoopDetector db;
    std::vector<PointCloud2> points;
    std::vector<SE2> poses;
    std::shared_ptr<Icp2D> map;  ///< whole-floor ICP target, rebuilt lazily
  };
  void normalise();
  const Icp2D& floorMap(Floor& f);

  FloorIdentifierParams p_;
  std::map<int, Floor> floors_;
  std::map<int, double> belief_;
  bool inconsistent_ = false;
};

}  // namespace mfslam
