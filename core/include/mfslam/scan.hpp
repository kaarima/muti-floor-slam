#pragma once
// Laser scans and 2D point clouds.

#include <Eigen/Core>
#include <Eigen/StdVector>
#include <vector>

#include "mfslam/se2.hpp"

namespace mfslam {

using Point2 = Eigen::Vector2d;
using PointCloud2 = std::vector<Point2>;

/// Mirrors the fields of sensor_msgs/LaserScan that matter for 2D SLAM.
/// Ray i has bearing angle_min + i * angle_increment in the sensor frame.
struct LaserScan {
  double angle_min = 0.0;
  double angle_increment = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  std::vector<double> ranges;

  double angle(std::size_t i) const { return angle_min + static_cast<double>(i) * angle_increment; }
};

/// Converts valid returns to Cartesian points in the sensor frame.
/// A range is valid if it is finite and within [range_min, range_max].
PointCloud2 scanToPoints(const LaserScan& scan);

/// Same as scanToPoints, then applies sensor_pose (sensor frame -> target frame).
PointCloud2 scanToPoints(const LaserScan& scan, const SE2& sensor_pose);

/// Applies T to every point.
PointCloud2 transformPoints(const PointCloud2& points, const SE2& T);

/// Voxel-grid downsampling: one point (the centroid) per occupied square cell
/// of side leaf_size. Output order follows the first appearance of each cell in
/// the input, so the result is deterministic. leaf_size <= 0 returns a copy.
PointCloud2 voxelDownsample(const PointCloud2& points, double leaf_size);

}  // namespace mfslam
