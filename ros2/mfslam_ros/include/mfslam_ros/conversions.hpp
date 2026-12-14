#pragma once
// Conversions between ROS 2 messages and mfslam core types.

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "mfslam/occupancy_grid.hpp"
#include "mfslam/pose4d.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/se2.hpp"

namespace mfslam_ros {

mfslam::LaserScan toCore(const sensor_msgs::msg::LaserScan& msg);

/// Yaw of a quaternion (rotation about z); roll and pitch are ignored.
double yawOf(const geometry_msgs::msg::Quaternion& q);
geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw);

/// Planar part of a transform (x, y, yaw).
mfslam::SE2 toSE2(const geometry_msgs::msg::Transform& t);
/// Transform from a planar pose and a height.
geometry_msgs::msg::Transform toTransform(const mfslam::SE2& p, double z = 0.0);

/// Occupancy grid message: probability in percent for observed cells, -1 for
/// unknown ones. `height` is used as the z of the map origin, so maps of
/// different floors stack in RViz. Header is left to the caller.
nav_msgs::msg::OccupancyGrid toMsg(const mfslam::OccupancyGrid& grid, double height = 0.0);

}  // namespace mfslam_ros
