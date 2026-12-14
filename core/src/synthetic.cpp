#include "mfslam/synthetic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace mfslam {

void SegmentMap::addPolygon(const std::vector<Point2>& v) {
  if (v.size() < 2) return;
  for (std::size_t i = 0; i < v.size(); ++i) addSegment(v[i], v[(i + 1) % v.size()]);
}

void SegmentMap::addRectangle(double x0, double y0, double x1, double y1) {
  addPolygon({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

double SegmentMap::raycast(const Point2& o, double angle, double max_range) const {
  const Eigen::Vector2d d(std::cos(angle), std::sin(angle));
  double best = std::numeric_limits<double>::infinity();
  for (const auto& s : segments_) {
    // Solve o + t d = a + u (b - a), t >= 0, u in [0, 1].
    const Eigen::Vector2d e = s.b - s.a;
    const double denom = d.x() * e.y() - d.y() * e.x();  // cross(d, e)
    if (std::abs(denom) < 1e-12) continue;                // parallel
    const Eigen::Vector2d w = s.a - o;
    const double t = (w.x() * e.y() - w.y() * e.x()) / denom;
    const double u = (w.x() * d.y() - w.y() * d.x()) / denom;
    if (t >= 0.0 && u >= 0.0 && u <= 1.0 && t < best) best = t;
  }
  return best <= max_range ? best : std::numeric_limits<double>::infinity();
}

SegmentMap SegmentMap::officeRoom() {
  SegmentMap m;
  m.addRectangle(0.0, 0.0, 10.0, 8.0);    // outer walls
  m.addSegment({6.0, 0.0}, {6.0, 4.5});   // internal wall with a doorway above
  m.addRectangle(2.0, 5.0, 3.0, 6.5);     // box (cupboard)
  m.addRectangle(7.5, 6.0, 8.3, 6.6);     // small box
  m.addSegment({0.0, 2.5}, {1.5, 0.0});   // slanted wall in a corner
  m.addPolygon({{8.0, 1.0}, {9.0, 1.5}, {8.4, 2.6}});  // triangular pillar
  return m;
}

SegmentMap SegmentMap::corridor(double length, double width) {
  SegmentMap m;
  m.addSegment({0.0, 0.0}, {length, 0.0});
  m.addSegment({0.0, width}, {length, width});
  return m;
}

LaserScan simulateScan(const SegmentMap& map, const SE2& pose, const LidarConfig& cfg) {
  LaserScan scan;
  scan.angle_min = cfg.angle_min;
  scan.angle_increment = cfg.num_beams > 0 ? cfg.fov / cfg.num_beams : 0.0;
  scan.range_min = cfg.range_min;
  scan.range_max = cfg.range_max;
  scan.ranges.resize(static_cast<std::size_t>(std::max(0, cfg.num_beams)));

  std::mt19937 rng(cfg.seed);
  std::normal_distribution<double> noise(0.0, cfg.range_noise_std > 0 ? cfg.range_noise_std : 1.0);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  const double inf = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    double r = map.raycast(pose.translation(), pose.theta() + scan.angle(i), cfg.range_max);
    if (std::isfinite(r) && cfg.range_noise_std > 0) r += noise(rng);
    if (cfg.dropout_prob > 0 && uni(rng) < cfg.dropout_prob) r = inf;
    if (std::isfinite(r) && r < cfg.range_min) r = inf;
    scan.ranges[i] = r;
  }
  return scan;
}

}  // namespace mfslam
