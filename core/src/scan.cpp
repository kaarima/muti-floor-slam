#include "mfslam/scan.hpp"

#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace mfslam {

PointCloud2 scanToPoints(const LaserScan& scan) {
  PointCloud2 pts;
  pts.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
    const double a = scan.angle(i);
    pts.emplace_back(r * std::cos(a), r * std::sin(a));
  }
  return pts;
}

PointCloud2 scanToPoints(const LaserScan& scan, const SE2& sensor_pose) {
  return transformPoints(scanToPoints(scan), sensor_pose);
}

PointCloud2 transformPoints(const PointCloud2& points, const SE2& T) {
  const Eigen::Matrix2d R = T.rotation();
  const Eigen::Vector2d& t = T.translation();
  PointCloud2 out;
  out.reserve(points.size());
  for (const auto& p : points) out.emplace_back(R * p + t);
  return out;
}

PointCloud2 voxelDownsample(const PointCloud2& points, double leaf_size) {
  if (leaf_size <= 0.0) return points;
  const double inv = 1.0 / leaf_size;

  struct Cell {
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    int count = 0;
  };
  // Key: two 32-bit cell indices packed into 64 bits.
  auto key = [inv](const Point2& p) {
    const auto ix = static_cast<std::int32_t>(std::floor(p.x() * inv));
    const auto iy = static_cast<std::int32_t>(std::floor(p.y() * inv));
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
           static_cast<std::uint32_t>(iy);
  };

  std::unordered_map<std::uint64_t, std::size_t> index;
  std::vector<Cell> cells;
  index.reserve(points.size());
  for (const auto& p : points) {
    if (!p.allFinite()) continue;
    auto [it, inserted] = index.emplace(key(p), cells.size());
    if (inserted) cells.emplace_back();
    Cell& c = cells[it->second];
    c.sum += p;
    ++c.count;
  }

  PointCloud2 out;
  out.reserve(cells.size());
  for (const auto& c : cells) out.emplace_back(c.sum / c.count);
  return out;
}

}  // namespace mfslam
