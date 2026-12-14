#pragma once
// Place recognition for 2D scans with a Scan Context style descriptor
// (Kim & Kim, "Scan Context: Egocentric spatial descriptor for place
// recognition within 3D point cloud map", IROS 2018), adapted to 2D LiDAR:
// with no height information each polar bin simply stores whether it contains
// a return.
//
// Bins are dilated by one ring and one sector (see ScanContextParams::dilate).
//
// Retrieval follows the paper: a rotation-invariant ring key (fraction of
// occupied sectors per ring) preselects candidates, then the full descriptor
// distance (best column shift, mean cosine distance over columns) ranks them
// and gives a coarse yaw. Candidates are then verified geometrically with ICP.

#include <Eigen/Core>
#include <limits>
#include <optional>
#include <vector>

#include "mfslam/icp.hpp"
#include "mfslam/scan.hpp"

namespace mfslam {

struct ScanContextParams {
  int num_rings = 20;
  int num_sectors = 60;
  double max_radius = 10.0;  ///< points beyond are ignored (m)
  /// Dilate occupied bins by one ring and one sector before comparing. A
  /// binary polar grid is brittle: walls 1 m away cross ring boundaries with
  /// a 0.1-0.2 m offset. Measured in the office-floor corridor with up to
  /// 0.3 m offset and any yaw: same place median distance 0.37 -> 0.13, ranking
  /// AUC (same place closer than a place 3 m away) 0.78 -> 0.97.
  bool dilate = true;
};

class ScanContext {
 public:
  ScanContext() = default;
  ScanContext(const PointCloud2& points_in_sensor_frame, const ScanContextParams& p = ScanContextParams());

  const Eigen::MatrixXd& descriptor() const { return desc_; }  ///< rings x sectors, values in {0, 1}
  const Eigen::VectorXd& ringKey() const { return ring_key_; }
  bool empty() const { return desc_.size() == 0; }

  struct Match {
    double distance = 1.0;  ///< in [0, 1]; 0 = identical
    int shift = 0;          ///< column shift of `other` that best aligns it with *this
    double yaw = 0.0;       ///< rotation R such that this-frame points ~ R * other-frame points
  };
  /// Descriptor distance minimised over all column shifts.
  Match compare(const ScanContext& other) const;

 private:
  Eigen::MatrixXd desc_;
  Eigen::VectorXd ring_key_;
};

struct LoopDetectorParams {
  ScanContextParams sc;
  int exclude_recent = 50;       ///< ignore the last N added scans (they are neighbours, not loops)
  int num_candidates = 10;       ///< ring-key nearest neighbours to compare in full
  double max_distance = 0.2;     ///< accept a descriptor match below this distance (dilated descriptor)
  /// ICP verification. After alignment a query point is an inlier if its
  /// nearest match point is within inlier_distance.
  IcpParams icp;
  double inlier_distance = 0.1;       ///< m
  double min_inlier_fraction = 0.85;  ///< of all query points
  double max_inlier_rmse = 0.05;      ///< m, over inliers only
  /// Ambiguity test: ICP is re-run from guesses shifted by +-ambiguity_offset
  /// along the least constrained translation direction (from the ICP
  /// Hessian) and from the solution turned by 180 deg. If one of them
  /// converges to a different pose (> 0.2 m or 0.2 rad away) with at least
  /// ambiguity_ratio times the inlier fraction, the match is rejected:
  /// typical of corridors, which fit when slid along the axis or seen from
  /// the other end.
  bool reject_ambiguous = true;
  double ambiguity_offset = 0.5;  ///< m
  double ambiguity_ratio = 0.97;
  /// Search window: when the caller passes pose estimates, candidates whose
  /// estimated position is farther than this from the query are skipped
  /// (infinite = appearance only). Also used to seed ICP with the estimated
  /// relative pose instead of the descriptor yaw.
  double max_prior_distance = std::numeric_limits<double>::infinity();
  /// How many descriptor candidates to try with ICP before giving up.
  int max_verifications = 3;
};

struct LoopClosure {
  int query_id = -1;
  int match_id = -1;
  double descriptor_distance = 1.0;
  SE2 transform;  ///< pose of the query scan in the frame of the matched scan
  double inlier_rmse = 0.0;
  double inlier_fraction = 0.0;
};

/// Keeps a database of descriptors and looks for revisits.
class LoopDetector {
 public:
  explicit LoopDetector(const LoopDetectorParams& p = LoopDetectorParams()) : p_(p) {}

  /// Adds a scan (points in its own sensor frame) and returns a verified loop
  /// closure with an older scan, if any. Ids are caller-defined. If
  /// pose_estimate is given (e.g. from odometry / the current graph), it is
  /// stored and used for the search window.
  std::optional<LoopClosure> addAndDetect(int id, const PointCloud2& points,
                                          const std::optional<SE2>& pose_estimate = std::nullopt);

  /// Adds a scan to the database without searching it (building a map database).
  void add(int id, const PointCloud2& points, const std::optional<SE2>& pose_estimate = std::nullopt);

  /// Updates the stored pose estimate of a scan (e.g. after optimisation).
  void updatePoseEstimate(int id, const SE2& pose);

  /// Descriptor-only candidates for a query (best first), without adding it.
  std::vector<std::pair<int, ScanContext::Match>> candidates(const ScanContext& query, std::size_t exclude_last) const;

  std::size_t size() const { return entries_.size(); }
  const LoopDetectorParams& params() const { return p_; }

 private:
  struct Entry {
    int id;
    ScanContext sc;
    PointCloud2 points;
    std::optional<SE2> pose;
  };
  LoopDetectorParams p_;
  std::vector<Entry> entries_;
};

/// Verifies a candidate by ICP of `query` against `match` from the initial
/// guess; returns the refined transform (query pose in the match frame) if it
/// passes the inlier thresholds.
std::optional<LoopClosure> verifyLoop(const PointCloud2& query, const PointCloud2& match, const SE2& guess,
                                      const LoopDetectorParams& p);

}  // namespace mfslam
