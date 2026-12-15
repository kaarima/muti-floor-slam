#include "mfslam/pose_graph4d.hpp"

#include <Eigen/Cholesky>
#include <iomanip>
#include <istream>
#include <ostream>
#include <sstream>
#include <stdexcept>

namespace mfslam {

Eigen::Vector4d edgeError4D(const Pose4D& xi, const Pose4D& xj, const Pose4D& z) {
  const Eigen::Vector3d e2 = edgeError(xi.planar(), xj.planar(), z.planar());
  return {e2.x(), e2.y(), (xj.z() - xi.z()) - z.z(), e2.z()};
}

EdgeLinearization4D linearizeEdge4D(const Pose4D& xi, const Pose4D& xj, const Pose4D& z) {
  const EdgeLinearization l2 = linearizeEdge(xi.planar(), xj.planar(), z.planar());
  EdgeLinearization4D l;
  l.error = {l2.error.x(), l2.error.y(), (xj.z() - xi.z()) - z.z(), l2.error.z()};
  // Map the 3x3 planar Jacobians (x, y, yaw) into 4x4 (x, y, z, yaw).
  const int map[3] = {0, 1, 3};
  l.J_from.setZero();
  l.J_to.setZero();
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) {
      l.J_from(map[r], map[c]) = l2.J_from(r, c);
      l.J_to(map[r], map[c]) = l2.J_to(r, c);
    }
  l.J_from(2, 2) = -1.0;
  l.J_to(2, 2) = 1.0;
  return l;
}

Matrix4d information4D(double sxy, double sz, double syaw) {
  Matrix4d I = Matrix4d::Zero();
  I(0, 0) = I(1, 1) = 1.0 / (sxy * sxy);
  I(2, 2) = 1.0 / (sz * sz);
  I(3, 3) = 1.0 / (syaw * syaw);
  return I;
}

void PoseGraph4D::addNode(int id, const Pose4D& pose, bool fixed, int floor) {
  if (hasNode(id)) throw std::invalid_argument("duplicate node id " + std::to_string(id));
  index_[id] = nodes_.size();
  nodes_.push_back({id, pose, fixed, floor});
}

void PoseGraph4D::addEdge(const PoseEdge4D& e) {
  if (!hasNode(e.from) || !hasNode(e.to)) throw std::invalid_argument("edge references a missing node");
  if (e.from == e.to) throw std::invalid_argument("self-loop edge");
  if (!e.information.isApprox(e.information.transpose(), 1e-9) || e.information.llt().info() != Eigen::Success)
    throw std::invalid_argument("information matrix must be symmetric positive definite");
  edges_.push_back(e);
}

void PoseGraph4D::addEdge(int from, int to, const Pose4D& z, const Matrix4d& info, EdgeType type) {
  addEdge(PoseEdge4D{from, to, z, info, type});
}

void PoseGraph4D::setEdgeInformation(std::size_t index, const Matrix4d& info) {
  if (index >= edges_.size()) throw std::out_of_range("edge index");
  if (!info.isApprox(info.transpose(), 1e-9) || info.llt().info() != Eigen::Success)
    throw std::invalid_argument("information matrix must be symmetric positive definite");
  edges_[index].information = info;
}

void PoseGraph4D::setEdgeMeasurement(std::size_t index, const Pose4D& z) {
  if (index >= edges_.size()) throw std::out_of_range("edge index");
  edges_[index].measurement = z;
}

Eigen::Vector4d PoseGraph4D::edgeError(const PoseEdge4D& e) const {
  return edgeError4D(node(e.from).pose, node(e.to).pose, e.measurement);
}

double PoseGraph4D::chi2() const {
  double s = 0.0;
  for (const auto& e : edges_) {
    const Eigen::Vector4d r = edgeError(e);
    s += r.dot(e.information * r);
  }
  return s;
}

void PoseGraph4D::clear() {
  nodes_.clear();
  edges_.clear();
  index_.clear();
}

PoseGraph2D PoseGraph4D::floorSubgraph(int floor) const {
  PoseGraph2D g;
  for (const auto& n : nodes_)
    if (n.floor == floor) g.addNode(n.id, n.pose.planar(), n.fixed);
  const int map[3] = {0, 1, 3};
  for (const auto& e : edges_) {
    if (!g.hasNode(e.from) || !g.hasNode(e.to)) continue;
    Eigen::Matrix3d info;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) info(r, c) = e.information(map[r], map[c]);
    g.addEdge(e.from, e.to, e.measurement.planar(), info, e.type);
  }
  return g;
}

bool PoseGraph4D::load(std::istream& in, std::string* error) {
  clear();
  std::string line;
  int lineno = 0;
  auto fail = [&](const std::string& msg) {
    if (error) *error = "line " + std::to_string(lineno) + ": " + msg;
    return false;
  };
  std::vector<int> fixed_ids;
  while (std::getline(in, line)) {
    ++lineno;
    std::istringstream ss(line);
    std::string tag;
    if (!(ss >> tag) || tag[0] == '#') continue;
    try {
      if (tag == "VERTEX_XYZYAW") {
        int id, floor;
        double x, y, z, yaw;
        if (!(ss >> id >> x >> y >> z >> yaw >> floor)) return fail("bad VERTEX_XYZYAW");
        addNode(id, Pose4D(x, y, z, yaw), false, floor);
      } else if (tag == "EDGE_XYZYAW") {
        int i, j, type;
        double x, y, z, yaw, v[10];
        if (!(ss >> i >> j >> x >> y >> z >> yaw)) return fail("bad EDGE_XYZYAW");
        for (double& a : v)
          if (!(ss >> a)) return fail("bad EDGE_XYZYAW information");
        if (!(ss >> type) || type < 0 || type > 3) return fail("bad EDGE_XYZYAW type");
        Matrix4d I;
        int k = 0;
        for (int r = 0; r < 4; ++r)
          for (int c = r; c < 4; ++c) I(r, c) = I(c, r) = v[k++];
        addEdge(i, j, Pose4D(x, y, z, yaw), I, static_cast<EdgeType>(type));
      } else if (tag == "FIX") {
        int id;
        while (ss >> id) fixed_ids.push_back(id);
      }
    } catch (const std::exception& ex) {
      return fail(ex.what());
    }
  }
  for (int id : fixed_ids)
    if (hasNode(id)) setFixed(id, true);
  return true;
}

void PoseGraph4D::save(std::ostream& out) const {
  out << std::setprecision(17);
  for (const auto& n : nodes_)
    out << "VERTEX_XYZYAW " << n.id << ' ' << n.pose.x() << ' ' << n.pose.y() << ' ' << n.pose.z() << ' '
        << n.pose.yaw() << ' ' << n.floor << '\n';
  for (const auto& n : nodes_)
    if (n.fixed) out << "FIX " << n.id << '\n';
  for (const auto& e : edges_) {
    const auto& m = e.measurement;
    out << "EDGE_XYZYAW " << e.from << ' ' << e.to << ' ' << m.x() << ' ' << m.y() << ' ' << m.z() << ' ' << m.yaw();
    for (int r = 0; r < 4; ++r)
      for (int c = r; c < 4; ++c) out << ' ' << e.information(r, c);
    out << ' ' << static_cast<int>(e.type) << '\n';
  }
}

}  // namespace mfslam
