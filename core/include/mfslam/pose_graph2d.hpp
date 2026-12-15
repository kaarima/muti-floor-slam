#pragma once
// 2D pose graph: SE(2) nodes connected by relative-pose constraints.
//
// Edge error (same convention as g2o's EDGE_SE2, see Grisetti, Kuemmerle,
// Stachniss, Burgard, "A tutorial on graph-based SLAM", 2010):
//   e_t     = R_z^T (R_i^T (t_j - t_i) - t_z)
//   e_theta = wrap(theta_j - theta_i - theta_z)
// where (t_i, theta_i), (t_j, theta_j) are the node poses and
// (t_z, theta_z) the measured pose of j in the frame of i.
// Cost of an edge: e^T Omega e.

#include <Eigen/Core>
#include <cstddef>
#include <iosfwd>
#include <string>
#include <unordered_map>
#include <vector>

#include "mfslam/se2.hpp"

namespace mfslam {

enum class EdgeType {
  Odometry,   ///< consecutive poses (wheel / scan-matching odometry)
  Loop,       ///< revisit of a place on the same floor
  InterFloor,  ///< constraint between floors (stairs / elevator transitions, floor identification)
  Heading      ///< yaw only: a keyframe's heading against the building's wall grid
};

struct PoseNode {
  int id = 0;
  SE2 pose;
  bool fixed = false;
};

struct PoseEdge {
  int from = 0;
  int to = 0;
  SE2 measurement;  ///< pose of `to` expressed in the frame of `from`
  Eigen::Matrix3d information = Eigen::Matrix3d::Identity();
  EdgeType type = EdgeType::Odometry;
};

/// Error and Jacobians of a single edge at the given poses.
struct EdgeLinearization {
  Eigen::Vector3d error;
  Eigen::Matrix3d J_from;  ///< d error / d (x_i, y_i, theta_i)
  Eigen::Matrix3d J_to;    ///< d error / d (x_j, y_j, theta_j)
};

Eigen::Vector3d edgeError(const SE2& xi, const SE2& xj, const SE2& z);
EdgeLinearization linearizeEdge(const SE2& xi, const SE2& xj, const SE2& z);

class PoseGraph2D {
 public:
  /// Adds a node; throws std::invalid_argument if the id already exists.
  void addNode(int id, const SE2& pose, bool fixed = false);
  /// Adds an edge; throws std::invalid_argument if a node is missing or the
  /// information matrix is not symmetric positive definite.
  void addEdge(const PoseEdge& edge);
  void addEdge(int from, int to, const SE2& measurement,
               const Eigen::Matrix3d& information = Eigen::Matrix3d::Identity(),
               EdgeType type = EdgeType::Odometry);

  bool hasNode(int id) const { return index_.count(id) > 0; }
  /// Position of node `id` in nodes(); throws std::out_of_range if missing.
  std::size_t indexOf(int id) const { return index_.at(id); }
  const PoseNode& node(int id) const { return nodes_[indexOf(id)]; }
  PoseNode& node(int id) { return nodes_[indexOf(id)]; }
  void setPose(int id, const SE2& pose) { node(id).pose = pose; }
  void setFixed(int id, bool fixed) { node(id).fixed = fixed; }

  const std::vector<PoseNode>& nodes() const { return nodes_; }
  std::vector<PoseNode>& nodes() { return nodes_; }
  const std::vector<PoseEdge>& edges() const { return edges_; }
  std::size_t numNodes() const { return nodes_.size(); }
  std::size_t numEdges() const { return edges_.size(); }

  Eigen::Vector3d edgeError(const PoseEdge& e) const;
  /// Sum over edges of e^T Omega e.
  double chi2() const;

  void clear();

  /// g2o text format: VERTEX_SE2 id x y theta / EDGE_SE2 i j x y theta
  /// I11 I12 I13 I22 I23 I33 / FIX id. Unknown lines are skipped.
  /// Edges between non-consecutive ids are tagged as loops. Nodes that only
  /// appear in edges are initialised by composing measurements from known
  /// nodes (odometry edges first); without any vertex the smallest id starts
  /// at the origin. Edges to nodes that cannot be reached this way fail.
  bool loadG2o(std::istream& in, std::string* error = nullptr);
  bool loadG2o(const std::string& path, std::string* error = nullptr);
  void saveG2o(std::ostream& out) const;
  bool saveG2o(const std::string& path) const;

 private:
  std::vector<PoseNode> nodes_;
  std::vector<PoseEdge> edges_;
  std::unordered_map<int, std::size_t> index_;
};

}  // namespace mfslam
