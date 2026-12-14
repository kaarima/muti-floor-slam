#pragma once
// Log-odds occupancy grid (Moravec & Elfes 1985; Thrun, Burgard, Fox,
// "Probabilistic Robotics", ch. 9). Each beam lowers the log-odds of the cells
// it traverses (Bresenham line) and raises the log-odds of the end cell.
// The grid grows automatically to cover inserted scans.

#include <cstdint>
#include <string>
#include <vector>

#include "mfslam/pose_graph2d.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/se2.hpp"

namespace mfslam {

struct OccupancyGridParams {
  double resolution = 0.05;  ///< m per cell
  float log_odds_hit = 0.85f;
  float log_odds_miss = -0.4f;
  float log_odds_min = -2.0f;
  float log_odds_max = 3.5f;
  /// Beams without a return clear free space up to this range (0 = ignore them).
  double no_return_range = 0.0;
  /// Probability thresholds for classifying a cell.
  double occupied_threshold = 0.65;
  double free_threshold = 0.25;
};

enum class CellState : std::uint8_t { Unknown, Free, Occupied };

class OccupancyGrid {
 public:
  explicit OccupancyGrid(const OccupancyGridParams& p = OccupancyGridParams()) : p_(p) {}

  /// Integrates a scan taken from sensor_pose (sensor frame -> map frame).
  void insertScan(const LaserScan& scan, const SE2& sensor_pose);

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return p_.resolution; }
  /// World coordinates of the lower-left corner of cell (0, 0).
  const Eigen::Vector2d& origin() const { return origin_; }
  bool empty() const { return width_ == 0 || height_ == 0; }

  /// Cell containing a world point (may be outside the grid).
  Eigen::Vector2i worldToCell(const Eigen::Vector2d& w) const;
  /// World coordinates of a cell centre.
  Eigen::Vector2d cellToWorld(const Eigen::Vector2i& c) const;
  bool inside(const Eigen::Vector2i& c) const;

  /// Log-odds of a cell (0 = unknown, also for cells outside the grid).
  float logOdds(const Eigen::Vector2i& c) const;
  double probability(const Eigen::Vector2i& c) const;
  CellState state(const Eigen::Vector2i& c) const;
  bool observed(const Eigen::Vector2i& c) const { return logOdds(c) != 0.0f; }

  /// All occupied cell centres.
  std::vector<Eigen::Vector2d> occupiedCells() const;

  /// ROS map_server format: 8-bit PGM (254 free, 0 occupied, 205 unknown,
  /// row 0 = top of the map) plus a YAML file referencing it.
  bool savePgm(const std::string& path) const;
  bool saveYaml(const std::string& yaml_path, const std::string& image_file) const;

 private:
  /// Grows the grid (with a margin) so that cells lo..hi are inside.
  void ensureContains(const Eigen::Vector2i& lo, const Eigen::Vector2i& hi);
  void update(const Eigen::Vector2i& c, float delta);
  std::size_t idx(const Eigen::Vector2i& c) const {
    return static_cast<std::size_t>(c.y()) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(c.x());
  }

  OccupancyGridParams p_;
  Eigen::Vector2d origin_ = Eigen::Vector2d::Zero();
  int width_ = 0, height_ = 0;
  std::vector<float> log_odds_;
};

/// Cells on the straight line from a to b (both included), Bresenham 1965.
std::vector<Eigen::Vector2i> bresenhamLine(const Eigen::Vector2i& a, const Eigen::Vector2i& b);

/// Builds a map from the (optimised) node poses of a graph. scans[i] belongs to
/// the node with id scan_ids[i]; sensor_offset is the LiDAR pose in the robot
/// frame.
OccupancyGrid buildOccupancyGrid(const PoseGraph2D& graph, const std::vector<int>& scan_ids,
                                 const std::vector<LaserScan>& scans,
                                 const OccupancyGridParams& p = OccupancyGridParams(),
                                 const SE2& sensor_offset = SE2());

}  // namespace mfslam
