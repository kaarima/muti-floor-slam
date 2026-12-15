#pragma once
// Dominant wall direction of a 2D scan, for a building-wide heading prior.
//
// Most buildings are built on one grid: the walls of every floor run along two
// perpendicular directions, and those directions are the same on every floor.
// A keyframe whose scan shows long straight walls therefore measures its
// heading relative to the building grid, modulo 90 degrees. Two keyframes on
// different floors, which no scan match can relate, still get a relative yaw
// constraint this way. This is the "Manhattan world" assumption (Coughlan and
// Yuille, ICCV 1999), used in 2D SLAM as a heading prior.
//
// Without it, each floor reached by lift inherits the small heading error of
// the ride (no scan of the new floor overlaps the old one), and over a 25 m
// corridor 0.15 deg already moves a wall by 7 cm.

#include <optional>

#include "mfslam/scan.hpp"

namespace mfslam {

struct ManhattanParams {
  int normal_neighbors = 12;       ///< PCA neighbourhood for point normals
  double normal_radius = 0.4;      ///< m, max neighbour distance
  double max_planarity_ratio = 0.05;  ///< small / large eigenvalue: only straight patches
  double inlier_angle = 0.05;      ///< rad, a normal this close to the grid is an inlier
  int min_inliers = 60;
  double min_inlier_fraction = 0.5;  ///< of the straight patches
  /// Both grid axes must be seen by at least this many inliers: one long
  /// corridor wall alone is a line, not a grid (any single line fits one).
  int min_inliers_per_axis = 0;
};

struct GridDirection {
  double angle = 0.0;  ///< grid direction in the sensor frame, in [-pi/4, pi/4)
  double sigma = 0.0;  ///< rad, standard deviation of the angle
  int inliers = 0;
  double inlier_fraction = 0.0;
};

/// Wraps an angle to [-pi/4, pi/4) (period 90 degrees).
double wrapQuarter(double a);

/// Dominant wall direction of the points (sensor frame), or nullopt if the
/// scan shows no clear grid.
std::optional<GridDirection> gridDirection(const PointCloud2& points, const ManhattanParams& p = ManhattanParams());

}  // namespace mfslam
