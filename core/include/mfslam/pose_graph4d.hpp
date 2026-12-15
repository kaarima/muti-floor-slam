#pragma once
// 4-DoF pose graph (x, y, z, yaw) for multi-floor SLAM.
//
// Edge error, the 2D g2o convention extended by z:
//   e_xy  = Rz_z^T (Rz_i^T (t_j - t_i)_xy - t_z,xy)
//   e_z   = (z_j - z_i) - z_z
//   e_yaw = wrap(yaw_j - yaw_i - yaw_z)
// ordered (x, y, z, yaw) like the pose parameters. Rotations are about z only,
// so the vertical part decouples from the planar one.

#include <Eigen/Core>
#include <iosfwd>
#include <string>
#include <unordered_map>
#include <vector>

#include "mfslam/pose4d.hpp"
#include "mfslam/pose_graph2d.hpp"  // EdgeType

namespace mfslam {

using Matrix4d = Eigen::Matrix4d;

struct PoseNode4D {
  int id = 0;
  Pose4D pose;
  bool fixed = false;
  int floor = 0;  ///< floor label (-1 = unknown / on stairs)
};

struct PoseEdge4D {
  int from = 0;
  int to = 0;
  Pose4D measurement;  ///< pose of `to` in the frame of `from`
  Matrix4d information = Matrix4d::Identity();
  EdgeType type = EdgeType::Odometry;
};

struct EdgeLinearization4D {
  Eigen::Vector4d error;
  Matrix4d J_from;  ///< d error / d (x_i, y_i, z_i, yaw_i)
  Matrix4d J_to;
};

Eigen::Vector4d edgeError4D(const Pose4D& xi, const Pose4D& xj, const Pose4D& z);
EdgeLinearization4D linearizeEdge4D(const Pose4D& xi, const Pose4D& xj, const Pose4D& z);

/// Information matrix from standard deviations (diagonal).
Matrix4d information4D(double sigma_xy, double sigma_z, double sigma_yaw);

class PoseGraph4D {
 public:
  void addNode(int id, const Pose4D& pose, bool fixed = false, int floor = 0);
  void addEdge(const PoseEdge4D& edge);
  void addEdge(int from, int to, const Pose4D& measurement, const Matrix4d& information = Matrix4d::Identity(),
               EdgeType type = EdgeType::Odometry);

  bool hasNode(int id) const { return index_.count(id) > 0; }
  std::size_t indexOf(int id) const { return index_.at(id); }
  const PoseNode4D& node(int id) const { return nodes_[indexOf(id)]; }
  PoseNode4D& node(int id) { return nodes_[indexOf(id)]; }
  void setPose(int id, const Pose4D& p) { node(id).pose = p; }
  void setFixed(int id, bool fixed) { node(id).fixed = fixed; }

  const std::vector<PoseNode4D>& nodes() const { return nodes_; }
  std::vector<PoseNode4D>& nodes() { return nodes_; }
  const std::vector<PoseEdge4D>& edges() const { return edges_; }
  std::size_t numNodes() const { return nodes_.size(); }
  std::size_t numEdges() const { return edges_.size(); }

  /// Replaces the information matrix of edge `index` (must stay SPD).
  void setEdgeInformation(std::size_t index, const Matrix4d& information);
  /// Replaces the measurement of edge `index`.
  void setEdgeMeasurement(std::size_t index, const Pose4D& measurement);

  Eigen::Vector4d edgeError(const PoseEdge4D& e) const;
  double chi2() const;
  void clear();

  /// Planar projection (drops z) of the nodes whose floor label is `floor`
  /// together with the edges among them; useful for per-floor 2D maps.
  PoseGraph2D floorSubgraph(int floor) const;

  /// Text format (not a g2o standard; same layout idea):
  ///   VERTEX_XYZYAW id x y z yaw floor
  ///   EDGE_XYZYAW i j x y z yaw  I11 I12 I13 I14 I22 I23 I24 I33 I34 I44  type
  ///   FIX id
  /// type: 0 odometry, 1 loop, 2 inter-floor.
  bool load(std::istream& in, std::string* error = nullptr);
  void save(std::ostream& out) const;

 private:
  std::vector<PoseNode4D> nodes_;
  std::vector<PoseEdge4D> edges_;
  std::unordered_map<int, std::size_t> index_;
};

}  // namespace mfslam
