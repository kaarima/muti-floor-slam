#include "mfslam/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace mfslam {

std::vector<Eigen::Vector2i> bresenhamLine(const Eigen::Vector2i& a, const Eigen::Vector2i& b) {
  std::vector<Eigen::Vector2i> out;
  int x0 = a.x(), y0 = a.y();
  const int x1 = b.x(), y1 = b.y();
  const int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  out.reserve(static_cast<std::size_t>(std::max(dx, -dy)) + 1);
  while (true) {
    out.emplace_back(x0, y0);
    if (x0 == x1 && y0 == y1) break;
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
  return out;
}

Eigen::Vector2i OccupancyGrid::worldToCell(const Eigen::Vector2d& w) const {
  return {static_cast<int>(std::floor((w.x() - origin_.x()) / p_.resolution)),
          static_cast<int>(std::floor((w.y() - origin_.y()) / p_.resolution))};
}

Eigen::Vector2d OccupancyGrid::cellToWorld(const Eigen::Vector2i& c) const {
  return origin_ + (c.cast<double>() + Eigen::Vector2d(0.5, 0.5)) * p_.resolution;
}

bool OccupancyGrid::inside(const Eigen::Vector2i& c) const {
  return c.x() >= 0 && c.y() >= 0 && c.x() < width_ && c.y() < height_;
}

float OccupancyGrid::logOdds(const Eigen::Vector2i& c) const { return inside(c) ? log_odds_[idx(c)] : 0.0f; }

double OccupancyGrid::probability(const Eigen::Vector2i& c) const {
  return 1.0 - 1.0 / (1.0 + std::exp(static_cast<double>(logOdds(c))));
}

CellState OccupancyGrid::state(const Eigen::Vector2i& c) const {
  if (!observed(c)) return CellState::Unknown;
  const double pr = probability(c);
  if (pr >= p_.occupied_threshold) return CellState::Occupied;
  if (pr <= p_.free_threshold) return CellState::Free;
  return CellState::Unknown;
}

void OccupancyGrid::ensureContains(const Eigen::Vector2i& lo, const Eigen::Vector2i& hi) {
  if (!empty() && inside(lo) && inside(hi)) return;
  constexpr int kMargin = 64;  // cells; amortises repeated growth
  int nx0 = 0, ny0 = 0, nx1 = width_, ny1 = height_;  // new bounds in old cell coordinates
  if (empty()) {
    nx0 = lo.x();
    ny0 = lo.y();
    nx1 = hi.x() + 1;
    ny1 = hi.y() + 1;
  }
  nx0 = std::min(nx0, lo.x());
  ny0 = std::min(ny0, lo.y());
  nx1 = std::max(nx1, hi.x() + 1);
  ny1 = std::max(ny1, hi.y() + 1);
  nx0 -= kMargin;
  ny0 -= kMargin;
  nx1 += kMargin;
  ny1 += kMargin;

  const int nw = nx1 - nx0, nh = ny1 - ny0;
  std::vector<float> grid(static_cast<std::size_t>(nw) * static_cast<std::size_t>(nh), 0.0f);
  for (int y = 0; y < height_; ++y)
    std::copy_n(log_odds_.begin() + static_cast<std::ptrdiff_t>(y) * width_, width_,
                grid.begin() + static_cast<std::ptrdiff_t>(y - ny0) * nw + (0 - nx0));
  log_odds_.swap(grid);
  origin_ += Eigen::Vector2d(nx0, ny0) * p_.resolution;
  width_ = nw;
  height_ = nh;
}

void OccupancyGrid::update(const Eigen::Vector2i& c, float delta) {
  float& v = log_odds_[idx(c)];
  v = std::clamp(v + delta, p_.log_odds_min, p_.log_odds_max);
  if (v == 0.0f) v = delta > 0 ? 1e-6f : -1e-6f;  // keep "observed" distinct from unknown
}

void OccupancyGrid::insertScan(const LaserScan& scan, const SE2& pose) {
  struct Beam {
    Eigen::Vector2d end;
    bool hit;
  };
  std::vector<Beam> beams;
  beams.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    double r = scan.ranges[i];
    bool hit = true;
    if (!std::isfinite(r) || r > scan.range_max) {
      if (p_.no_return_range <= 0.0) continue;
      r = p_.no_return_range;
      hit = false;
    } else if (r < scan.range_min) {
      continue;
    }
    const double a = pose.theta() + scan.angle(i);
    beams.push_back({pose.translation() + r * Eigen::Vector2d(std::cos(a), std::sin(a)), hit});
  }
  if (beams.empty()) return;

  // Grow once for the whole scan. Cell indices are computed after growing,
  // since growth moves the origin.
  Eigen::Vector2d lo = pose.translation(), hi = lo;
  for (const auto& b : beams) {
    lo = lo.cwiseMin(b.end);
    hi = hi.cwiseMax(b.end);
  }
  if (empty()) origin_ = lo;  // first scan anchors the grid
  ensureContains(worldToCell(lo), worldToCell(hi));

  const Eigen::Vector2i start = worldToCell(pose.translation());
  auto less = [](const Eigen::Vector2i& a, const Eigen::Vector2i& b) {
    return a.y() != b.y() ? a.y() < b.y() : a.x() < b.x();
  };
  // A cell hit by one beam must not be cleared by a neighbouring beam passing
  // through it in the same scan (grazing angles), so collect the hits first.
  std::vector<Eigen::Vector2i> hits;
  hits.reserve(beams.size());
  for (const auto& b : beams)
    if (b.hit) hits.push_back(worldToCell(b.end));
  std::sort(hits.begin(), hits.end(), less);
  hits.erase(std::unique(hits.begin(), hits.end()), hits.end());
  auto isHit = [&](const Eigen::Vector2i& c) { return std::binary_search(hits.begin(), hits.end(), c, less); };

  for (const auto& b : beams) {
    const auto line = bresenhamLine(start, worldToCell(b.end));
    const std::size_t n_free = b.hit ? line.size() - 1 : line.size();
    for (std::size_t k = 0; k < n_free; ++k)
      if (!isHit(line[k])) update(line[k], p_.log_odds_miss);
  }
  for (const auto& h : hits) update(h, p_.log_odds_hit);
}

std::vector<Eigen::Vector2d> OccupancyGrid::occupiedCells() const {
  std::vector<Eigen::Vector2d> out;
  for (int y = 0; y < height_; ++y)
    for (int x = 0; x < width_; ++x)
      if (state({x, y}) == CellState::Occupied) out.push_back(cellToWorld({x, y}));
  return out;
}

bool OccupancyGrid::savePgm(const std::string& path) const {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  f << "P5\n# mfslam occupancy grid, resolution " << p_.resolution << "\n" << width_ << ' ' << height_ << "\n255\n";
  std::vector<unsigned char> row(static_cast<std::size_t>(width_));
  for (int y = height_ - 1; y >= 0; --y) {
    for (int x = 0; x < width_; ++x) {
      switch (state({x, y})) {
        case CellState::Occupied: row[x] = 0; break;
        case CellState::Free: row[x] = 254; break;
        default: row[x] = 205;
      }
    }
    f.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size()));
  }
  return static_cast<bool>(f);
}

bool OccupancyGrid::saveYaml(const std::string& yaml_path, const std::string& image_file) const {
  std::ofstream f(yaml_path);
  if (!f) return false;
  f << "image: " << image_file << "\n"
    << "mode: trinary\n"
    << "resolution: " << p_.resolution << "\n"
    << "origin: [" << origin_.x() << ", " << origin_.y() << ", 0.0]\n"
    << "negate: 0\n"
    << "occupied_thresh: " << p_.occupied_threshold << "\n"
    << "free_thresh: " << p_.free_threshold << "\n";
  return static_cast<bool>(f);
}

OccupancyGrid buildOccupancyGrid(const PoseGraph2D& graph, const std::vector<int>& scan_ids,
                                 const std::vector<LaserScan>& scans, const OccupancyGridParams& p,
                                 const SE2& sensor_offset) {
  if (scan_ids.size() != scans.size()) throw std::invalid_argument("scan_ids and scans differ in size");
  OccupancyGrid grid(p);
  for (std::size_t i = 0; i < scans.size(); ++i) grid.insertScan(scans[i], graph.node(scan_ids[i]).pose * sensor_offset);
  return grid;
}

}  // namespace mfslam
