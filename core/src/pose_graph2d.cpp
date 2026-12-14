#include "mfslam/pose_graph2d.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace mfslam {

Eigen::Vector3d edgeError(const SE2& xi, const SE2& xj, const SE2& z) {
  const Eigen::Vector2d d = xi.rotation().transpose() * (xj.translation() - xi.translation());
  const Eigen::Vector2d et = z.rotation().transpose() * (d - z.translation());
  return {et.x(), et.y(), wrapAngle(xj.theta() - xi.theta() - z.theta())};
}

EdgeLinearization linearizeEdge(const SE2& xi, const SE2& xj, const SE2& z) {
  EdgeLinearization lin;
  lin.error = edgeError(xi, xj, z);
  const Eigen::Matrix2d RiT = xi.rotation().transpose();
  const Eigen::Matrix2d RzT = z.rotation().transpose();
  const double c = std::cos(xi.theta()), s = std::sin(xi.theta());
  Eigen::Matrix2d dRiT;  // d(R_i^T)/d theta_i
  dRiT << -s, c, -c, -s;
  const Eigen::Vector2d dt = xj.translation() - xi.translation();

  lin.J_from.setZero();
  lin.J_from.topLeftCorner<2, 2>() = -RzT * RiT;
  lin.J_from.topRightCorner<2, 1>() = RzT * dRiT * dt;
  lin.J_from(2, 2) = -1.0;

  lin.J_to.setZero();
  lin.J_to.topLeftCorner<2, 2>() = RzT * RiT;
  lin.J_to(2, 2) = 1.0;
  return lin;
}

void PoseGraph2D::addNode(int id, const SE2& pose, bool fixed) {
  if (hasNode(id)) throw std::invalid_argument("duplicate node id " + std::to_string(id));
  index_[id] = nodes_.size();
  nodes_.push_back({id, pose, fixed});
}

void PoseGraph2D::addEdge(const PoseEdge& e) {
  if (!hasNode(e.from) || !hasNode(e.to))
    throw std::invalid_argument("edge references a missing node");
  if (e.from == e.to) throw std::invalid_argument("self-loop edge");
  if (!e.information.isApprox(e.information.transpose(), 1e-9) ||
      e.information.llt().info() != Eigen::Success)
    throw std::invalid_argument("information matrix must be symmetric positive definite");
  edges_.push_back(e);
}

void PoseGraph2D::addEdge(int from, int to, const SE2& z, const Eigen::Matrix3d& info, EdgeType type) {
  addEdge(PoseEdge{from, to, z, info, type});
}

Eigen::Vector3d PoseGraph2D::edgeError(const PoseEdge& e) const {
  return mfslam::edgeError(node(e.from).pose, node(e.to).pose, e.measurement);
}

double PoseGraph2D::chi2() const {
  double sum = 0.0;
  for (const auto& e : edges_) {
    const Eigen::Vector3d r = edgeError(e);
    sum += r.dot(e.information * r);
  }
  return sum;
}

void PoseGraph2D::clear() {
  nodes_.clear();
  edges_.clear();
  index_.clear();
}

bool PoseGraph2D::loadG2o(std::istream& in, std::string* error) {
  clear();
  std::string line;
  int lineno = 0;
  auto fail = [&](const std::string& msg) {
    if (error) *error = "line " + std::to_string(lineno) + ": " + msg;
    return false;
  };
  struct Pending {
    PoseEdge edge;
    int line;
  };
  std::vector<Pending> pending;
  std::vector<int> fixed_ids;
  while (std::getline(in, line)) {
    ++lineno;
    std::istringstream ss(line);
    std::string tag;
    if (!(ss >> tag) || tag[0] == '#') continue;
    try {
      if (tag == "VERTEX_SE2") {
        int id;
        double x, y, th;
        if (!(ss >> id >> x >> y >> th)) return fail("bad VERTEX_SE2");
        addNode(id, SE2(x, y, th));
      } else if (tag == "EDGE_SE2") {
        int i, j;
        double x, y, th, a, b, c, d, e, f;
        if (!(ss >> i >> j >> x >> y >> th >> a >> b >> c >> d >> e >> f)) return fail("bad EDGE_SE2");
        Eigen::Matrix3d info;
        info << a, b, c, b, d, e, c, e, f;
        pending.push_back({{i, j, SE2(x, y, th), info, std::abs(j - i) == 1 ? EdgeType::Odometry : EdgeType::Loop},
                           lineno});
      } else if (tag == "FIX") {
        int id;
        while (ss >> id) fixed_ids.push_back(id);
      }
    } catch (const std::exception& ex) {
      return fail(ex.what());
    }
  }

  // Some datasets (e.g. the SE-Sync copies of CSAIL and Manhattan) contain no
  // vertices: initialise missing nodes by composing measurements along a
  // spanning tree, odometry edges first (the usual "odometry initialisation").
  std::unordered_map<int, SE2> known;
  for (const auto& n : nodes_) known[n.id] = n.pose;
  std::vector<int> created;
  if (known.empty() && !pending.empty()) {
    int root = pending.front().edge.from;
    for (const auto& p : pending) root = std::min({root, p.edge.from, p.edge.to});
    known[root] = SE2();
    created.push_back(root);
  }
  for (bool odometry_only : {true, false}) {
    bool progress = true;
    while (progress) {
      progress = false;
      for (const auto& p : pending) {
        const PoseEdge& e = p.edge;
        if (odometry_only && e.type != EdgeType::Odometry) continue;
        const bool has_from = known.count(e.from) > 0, has_to = known.count(e.to) > 0;
        if (has_from && !has_to) {
          known[e.to] = known[e.from] * e.measurement;
          created.push_back(e.to);
          progress = true;
        } else if (has_to && !has_from) {
          known[e.from] = known[e.to] * e.measurement.inverse();
          created.push_back(e.from);
          progress = true;
        }
      }
    }
  }
  std::sort(created.begin(), created.end());
  for (int id : created) addNode(id, known[id]);

  for (const auto& p : pending) {
    lineno = p.line;
    try {
      addEdge(p.edge);
    } catch (const std::exception& ex) {
      return fail(ex.what());
    }
  }
  for (int id : fixed_ids)
    if (hasNode(id)) setFixed(id, true);
  return true;
}

bool PoseGraph2D::loadG2o(const std::string& path, std::string* error) {
  std::ifstream f(path);
  if (!f) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  return loadG2o(f, error);
}

void PoseGraph2D::saveG2o(std::ostream& out) const {
  out << std::setprecision(17);
  for (const auto& n : nodes_)
    out << "VERTEX_SE2 " << n.id << ' ' << n.pose.x() << ' ' << n.pose.y() << ' ' << n.pose.theta() << '\n';
  for (const auto& n : nodes_)
    if (n.fixed) out << "FIX " << n.id << '\n';
  for (const auto& e : edges_) {
    const auto& I = e.information;
    out << "EDGE_SE2 " << e.from << ' ' << e.to << ' ' << e.measurement.x() << ' ' << e.measurement.y() << ' '
        << e.measurement.theta() << ' ' << I(0, 0) << ' ' << I(0, 1) << ' ' << I(0, 2) << ' ' << I(1, 1) << ' '
        << I(1, 2) << ' ' << I(2, 2) << '\n';
  }
}

bool PoseGraph2D::saveG2o(const std::string& path) const {
  std::ofstream f(path);
  if (!f) return false;
  saveG2o(f);
  return static_cast<bool>(f);
}

}  // namespace mfslam
