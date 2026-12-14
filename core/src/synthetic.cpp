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

SegmentMap SegmentMap::officeFloor() {
  SegmentMap m;
  m.addRectangle(0.0, 0.0, 30.0, 14.0);
  // Corridor walls with one 1 m door per room; door offsets differ per room.
  const double door_offset[5] = {1.0, 3.5, 2.0, 4.2, 0.8};
  for (int side = 0; side < 2; ++side) {
    const double y = side == 0 ? 6.0 : 8.0;
    for (int r = 0; r < 5; ++r) {
      const double x0 = 6.0 * r, x1 = x0 + 6.0;
      const double d = x0 + door_offset[(r + 2 * side) % 5];
      m.addSegment({x0, y}, {d, y});
      m.addSegment({d + 1.0, y}, {x1, y});
      // Walls between rooms.
      if (r > 0) m.addSegment({x0, side == 0 ? 0.0 : 8.0}, {x0, side == 0 ? 6.0 : 14.0});
    }
  }
  // Furniture: a different arrangement in every room.
  m.addRectangle(1.0, 1.0, 2.5, 2.0);
  m.addRectangle(8.0, 3.0, 9.0, 5.0);
  m.addSegment({13.0, 0.0}, {14.5, 2.0});
  m.addRectangle(19.0, 1.0, 19.6, 1.6);
  m.addRectangle(21.0, 3.5, 23.0, 4.0);
  m.addPolygon({{26.0, 2.0}, {28.0, 2.5}, {27.0, 4.0}});
  m.addRectangle(2.0, 11.0, 4.0, 12.5);
  m.addRectangle(9.5, 9.0, 10.3, 9.8);
  m.addRectangle(7.0, 12.0, 8.0, 13.0);
  m.addSegment({15.0, 14.0}, {17.0, 11.5});
  m.addRectangle(19.5, 10.0, 22.5, 10.6);
  m.addRectangle(25.0, 12.5, 29.0, 13.2);
  m.addRectangle(27.0, 9.0, 27.5, 10.5);
  // Pillars along the corridor walls.
  m.addRectangle(11.8, 6.0, 12.2, 6.3);
  m.addRectangle(23.8, 7.7, 24.2, 8.0);
  return m;
}

std::vector<SE2> interpolatePath(const std::vector<Point2>& wp, double step, double turn_step) {
  std::vector<SE2> out;
  if (wp.empty()) return out;
  if (wp.size() == 1) return {SE2(wp[0], 0.0)};
  double heading = std::atan2(wp[1].y() - wp[0].y(), wp[1].x() - wp[0].x());
  out.emplace_back(wp[0], heading);
  for (std::size_t k = 0; k + 1 < wp.size(); ++k) {
    const Eigen::Vector2d d = wp[k + 1] - wp[k];
    const double len = d.norm();
    if (len <= 0.0) continue;
    // Turn in place towards the next segment.
    const double target = std::atan2(d.y(), d.x());
    const double dth = wrapAngle(target - heading);
    const int nt = static_cast<int>(std::ceil(std::abs(dth) / turn_step));
    for (int i = 1; i <= nt; ++i) out.emplace_back(wp[k], heading + dth * i / nt);
    heading = target;
    // Drive.
    const int n = static_cast<int>(std::ceil(len / step));
    for (int i = 1; i <= n; ++i) out.emplace_back(wp[k] + d * (static_cast<double>(i) / n), heading);
  }
  return out;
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
