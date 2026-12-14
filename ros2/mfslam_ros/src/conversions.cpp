#include "mfslam_ros/conversions.hpp"

#include <cmath>

namespace mfslam_ros {

mfslam::LaserScan toCore(const sensor_msgs::msg::LaserScan& msg) {
  mfslam::LaserScan s;
  s.angle_min = msg.angle_min;
  s.angle_increment = msg.angle_increment;
  s.range_min = msg.range_min;
  s.range_max = msg.range_max;
  s.ranges.assign(msg.ranges.begin(), msg.ranges.end());
  return s;
}

double yawOf(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

mfslam::SE2 toSE2(const geometry_msgs::msg::Transform& t) {
  return mfslam::SE2(t.translation.x, t.translation.y, yawOf(t.rotation));
}

geometry_msgs::msg::Transform toTransform(const mfslam::SE2& p, double z) {
  geometry_msgs::msg::Transform t;
  t.translation.x = p.x();
  t.translation.y = p.y();
  t.translation.z = z;
  t.rotation = quaternionFromYaw(p.theta());
  return t;
}

nav_msgs::msg::OccupancyGrid toMsg(const mfslam::OccupancyGrid& grid, double height) {
  nav_msgs::msg::OccupancyGrid msg;
  msg.info.resolution = static_cast<float>(grid.resolution());
  msg.info.width = static_cast<uint32_t>(grid.width());
  msg.info.height = static_cast<uint32_t>(grid.height());
  msg.info.origin.position.x = grid.origin().x();
  msg.info.origin.position.y = grid.origin().y();
  msg.info.origin.position.z = height;
  msg.info.origin.orientation.w = 1.0;
  // Row-major from cell (0, 0) at the origin, x fastest: same layout as ROS.
  msg.data.resize(static_cast<std::size_t>(grid.width()) * static_cast<std::size_t>(grid.height()));
  std::size_t i = 0;
  for (int y = 0; y < grid.height(); ++y) {
    for (int x = 0; x < grid.width(); ++x, ++i) {
      const Eigen::Vector2i c(x, y);
      msg.data[i] = grid.observed(c) ? static_cast<int8_t>(std::lround(100.0 * grid.probability(c))) : int8_t{-1};
    }
  }
  return msg;
}

}  // namespace mfslam_ros
