// mfslam_node: online multi-floor 2D LiDAR SLAM.
//
// Subscribes
//   scan      (sensor_msgs/LaserScan)
//   pressure  (sensor_msgs/FluidPressure, optional; empty topic name = single floor)
//   TF odom_frame -> base_frame (wheel odometry or an EKF fusing wheels + IMU)
//   TF base_frame -> laser frame (static)
// Publishes
//   TF map_frame -> odom_frame (z = height of the current floor; while changing floors, it follows the altitude)
//   map                   (nav_msgs/OccupancyGrid, current floor, latched)
//   floor_<id>/map        (nav_msgs/OccupancyGrid, every floor, if publish_all_floors)
//   mfslam/floor          (std_msgs/Int32, current floor id)
//   mfslam/keyframes      (nav_msgs/Path, keyframes of the whole building)
// Services
//   mfslam/save_maps      (std_srvs/Trigger): PGM + YAML per floor and the 4-DoF graph

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "mfslam/floor_tracker.hpp"
#include "mfslam/multi_floor_slam.hpp"
#include "mfslam_ros/conversions.hpp"

namespace mfslam_ros {

class MfslamNode : public rclcpp::Node {
 public:
  MfslamNode() : Node("mfslam") {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    use_odometry_ = declare_parameter<bool>("use_odometry", true);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "scan");
    const auto pressure_topic = declare_parameter<std::string>("pressure_topic", "pressure");
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.1);
    publish_all_floors_ = declare_parameter<bool>("publish_all_floors", true);
    save_directory_ = declare_parameter<std::string>("save_directory", "~/mfslam_maps");
    const double map_period = declare_parameter<double>("map_publish_period", 2.0);

    grid_params_.resolution = declare_parameter<double>("map_resolution", 0.05);

    // Core parameters (see mfslam::Slam2DParams / MultiFloorSlamParams).
    auto& s = params_.slam;
    s.voxel_size = declare_parameter<double>("voxel_size", s.voxel_size);
    s.min_range = declare_parameter<double>("min_range", s.min_range);
    s.keyframe_distance = declare_parameter<double>("keyframe_distance", s.keyframe_distance);
    s.keyframe_angle = declare_parameter<double>("keyframe_angle", s.keyframe_angle);
    s.local_map_keyframes = static_cast<int>(declare_parameter<int>("local_map_keyframes", s.local_map_keyframes));
    s.icp.max_correspondence_distance =
        declare_parameter<double>("icp_max_correspondence_distance", s.icp.max_correspondence_distance);
    s.enable_loop_closure = declare_parameter<bool>("loop_closure", s.enable_loop_closure);
    s.loop.max_prior_distance = declare_parameter<double>("loop_search_radius", s.loop.max_prior_distance);
    s.odom_sigma_xy = declare_parameter<double>("odom_sigma_xy", s.odom_sigma_xy);
    s.odom_sigma_theta = declare_parameter<double>("odom_sigma_theta", s.odom_sigma_theta);
    params_.local_map_radius = declare_parameter<double>("local_map_radius", params_.local_map_radius);
    params_.relocalization_radius = declare_parameter<double>("relocalization_radius", params_.relocalization_radius);
    params_.max_icp_correction = declare_parameter<double>("max_icp_correction", params_.max_icp_correction);
    params_.cross_floor_alignment = declare_parameter<bool>("cross_floor_alignment", params_.cross_floor_alignment);
    params_.floor.min_floor_dz = declare_parameter<double>("min_floor_height_change", params_.floor.min_floor_dz);
    params_.floor.level_tolerance = declare_parameter<double>("floor_level_tolerance", params_.floor.level_tolerance);
    params_.floor.v_start = declare_parameter<double>("floor_vertical_speed_start", params_.floor.v_start);
    params_.floor.adaptive_windows = declare_parameter<bool>("floor_adaptive_windows", params_.floor.adaptive_windows);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local().reliable());
    floor_pub_ = create_publisher<std_msgs::msg::Int32>("mfslam/floor", rclcpp::QoS(1).transient_local().reliable());
    path_pub_ = create_publisher<nav_msgs::msg::Path>("mfslam/keyframes", rclcpp::QoS(1).transient_local().reliable());

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { onScan(*msg); });
    if (!pressure_topic.empty()) {
      pressure_sub_ = create_subscription<sensor_msgs::msg::FluidPressure>(
          pressure_topic, rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::FluidPressure::ConstSharedPtr msg) { onPressure(*msg); });
    }
    map_timer_ = create_wall_timer(std::chrono::duration<double>(map_period), [this]() { publishMaps(); });
    save_srv_ = create_service<std_srvs::srv::Trigger>(
        "mfslam/save_maps", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) { saveMaps(*res); });

    RCLCPP_INFO(get_logger(), "mfslam: scans on '%s', %s, odometry %s", scan_topic.c_str(),
                pressure_topic.empty() ? "single floor (no pressure topic)" : ("pressure on '" + pressure_topic + "'").c_str(),
                use_odometry_ ? ("from TF " + odom_frame_ + " -> " + base_frame_).c_str() : "off");
  }

 private:
  /// Planar transform target <- source at `stamp`, falling back to the latest.
  std::optional<mfslam::SE2> lookupPlanar(const std::string& target, const std::string& source,
                                           const rclcpp::Time& stamp) {
    try {
      return toSE2(tf_buffer_->lookupTransform(target, source, stamp).transform);
    } catch (const tf2::TransformException&) {
    }
    try {
      return toSE2(tf_buffer_->lookupTransform(target, source, tf2::TimePointZero).transform);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF %s -> %s unavailable: %s", target.c_str(),
                           source.c_str(), ex.what());
      return std::nullopt;
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan& msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    if (!laser_in_base_) {
      laser_in_base_ = lookupPlanar(base_frame_, msg.header.frame_id, stamp);
      if (!laser_in_base_) return;
      // Map frame = robot base at the first scan.
      params_.slam.initial_pose = *laser_in_base_;
      slam_ = std::make_unique<mfslam::MultiFloorSlam>(params_);
    }

    std::optional<mfslam::SE2> odom_base, odom_laser;
    if (use_odometry_) {
      odom_base = lookupPlanar(odom_frame_, base_frame_, stamp);
      if (!odom_base) return;
      odom_laser = *odom_base * *laser_in_base_;
    }

    const mfslam::Pose4D laser_in_map = slam_->processScan(stamp.seconds(), toCore(msg), odom_laser);
    const mfslam::SE2 base_in_map = laser_in_map.planar() * laser_in_base_->inverse();

    // map -> odom (or map -> base without odometry), stamped slightly in the
    // future so consumers can use it until the next scan.
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp + rclcpp::Duration::from_seconds(transform_tolerance_);
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = use_odometry_ ? odom_frame_ : base_frame_;
    tf.transform = toTransform(use_odometry_ ? base_in_map * odom_base->inverse() : base_in_map, laser_in_map.z());
    tf_broadcaster_->sendTransform(tf);

    if (slam_->currentFloor() != last_floor_ && !slam_->inTransition()) {
      last_floor_ = slam_->currentFloor();
      std_msgs::msg::Int32 f;
      f.data = last_floor_;
      floor_pub_->publish(f);
      RCLCPP_INFO(get_logger(), "now on floor %d (%d loop closures, %d cross-floor edges)", last_floor_,
                  slam_->numLoopClosures(), slam_->numCrossFloorEdges());
    }
    if (slam_->keyframes().size() != published_keyframes_) publishPath(msg.header.stamp);
  }

  void onPressure(const sensor_msgs::msg::FluidPressure& msg) {
    if (!slam_ || !(msg.fluid_pressure > 0.0)) return;
    if (!reference_pressure_) reference_pressure_ = msg.fluid_pressure;
    slam_->processAltitude(rclcpp::Time(msg.header.stamp).seconds(),
                           mfslam::barometricAltitude(msg.fluid_pressure, *reference_pressure_));
  }

  void publishPath(const builtin_interfaces::msg::Time& stamp) {
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = map_frame_;
    for (const auto& kf : slam_->keyframes()) {
      const mfslam::Pose4D& p = slam_->graph().node(kf.id).pose;
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x();
      ps.pose.position.y = p.y();
      ps.pose.position.z = p.z();
      ps.pose.orientation = quaternionFromYaw(p.yaw());
      path.poses.push_back(ps);
    }
    path_pub_->publish(path);
    published_keyframes_ = slam_->keyframes().size();
  }

  void publishMaps() {
    if (!slam_ || slam_->keyframes().empty()) return;
    const auto stamp = now();
    for (const auto& f : slam_->floors()) {
      const bool current = f.floor == slam_->currentFloor();
      if (!current && !publish_all_floors_) continue;
      auto msg = toMsg(slam_->floorMap(f.floor, grid_params_), f.height);
      msg.header.stamp = stamp;
      msg.header.frame_id = map_frame_;
      if (publish_all_floors_) floorPublisher(f.floor)->publish(msg);
      if (current) map_pub_->publish(msg);
    }
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr floorPublisher(int floor) {
    auto it = floor_pubs_.find(floor);
    if (it == floor_pubs_.end()) {
      // ROS names cannot contain '-': floor -1 -> floor_m1.
      const std::string name = "floor_" + (floor < 0 ? "m" + std::to_string(-floor) : std::to_string(floor)) + "/map";
      it = floor_pubs_
               .emplace(floor, create_publisher<nav_msgs::msg::OccupancyGrid>(
                                   name, rclcpp::QoS(1).transient_local().reliable()))
               .first;
    }
    return it->second;
  }

  void saveMaps(std_srvs::srv::Trigger::Response& res) {
    if (!slam_) {
      res.success = false;
      res.message = "no data yet";
      return;
    }
    std::string dir = save_directory_;
    if (!dir.empty() && dir[0] == '~') {
      const char* home = std::getenv("HOME");
      dir = std::string(home ? home : ".") + dir.substr(1);
    }
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      res.success = false;
      res.message = "cannot create " + dir + ": " + ec.message();
      return;
    }
    int saved = 0;
    for (const auto& f : slam_->floors()) {
      const std::string base = "floor_" + (f.floor < 0 ? "m" + std::to_string(-f.floor) : std::to_string(f.floor));
      const auto grid = slam_->floorMap(f.floor, grid_params_);
      if (grid.savePgm(dir + "/" + base + ".pgm") && grid.saveYaml(dir + "/" + base + ".yaml", base + ".pgm")) ++saved;
    }
    std::ofstream g(dir + "/graph.txt");
    slam_->graph().save(g);
    res.success = saved == static_cast<int>(slam_->floors().size()) && static_cast<bool>(g);
    res.message = "saved " + std::to_string(saved) + " floor map(s) and the pose graph to " + dir + " (" +
                  std::to_string(slam_->numLoopClosures()) + " loop closures, " +
                  std::to_string(slam_->numCrossFloorEdges()) + " cross-floor edges)";
    RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
  }

  // Parameters.
  std::string map_frame_, odom_frame_, base_frame_, save_directory_;
  bool use_odometry_ = true, publish_all_floors_ = true;
  double transform_tolerance_ = 0.1;
  mfslam::MultiFloorSlamParams params_;
  mfslam::OccupancyGridParams grid_params_;

  // State.
  std::unique_ptr<mfslam::MultiFloorSlam> slam_;
  std::optional<mfslam::SE2> laser_in_base_;
  std::optional<double> reference_pressure_;
  int last_floor_ = 0x7fffffff;
  std::size_t published_keyframes_ = 0;

  // ROS interfaces.
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  std::map<int, rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr> floor_pubs_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr floor_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
};

}  // namespace mfslam_ros

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mfslam_ros::MfslamNode>());
  rclcpp::shutdown();
  return 0;
}
