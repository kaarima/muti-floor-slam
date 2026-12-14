// mfslam_sim_node: replays the core library's multi-floor simulator as ROS
// topics, for demos and integration tests without Gazebo.
//
// A two-floor office building (different furniture per floor) with an
// elevator at the west end of the corridor. Route: floor 0 corridor and a
// room, elevator up, floor 1 corridor, elevator down, floor 0 corridor.
//
// Publishes (simulated time, also on /clock):
//   clock                  rosgraph_msgs/Clock
//   scan                   sensor_msgs/LaserScan, 10 Hz, frame "laser"
//   pressure               sensor_msgs/FluidPressure, 20 Hz (barometer model)
//   ground_truth           geometry_msgs/PoseStamped (map frame = start pose)
//   TF odom -> base_link   wheel odometry with scale error and heading bias
//   TF base_link -> laser  static, 0.1 m ahead of the base
// Parameters: speed (real-time factor), loop (restart at the end).

#include <chrono>
#include <cmath>
#include <random>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "mfslam/synthetic.hpp"
#include "mfslam_ros/conversions.hpp"

namespace mfslam_ros {

namespace {
mfslam::MultiFloorWorld building() {
  mfslam::MultiFloorWorld w;
  mfslam::SegmentMap f0 = mfslam::SegmentMap::officeFloor(), f1 = mfslam::SegmentMap::officeFloor();
  f0.addRectangle(5.0, 6.0, 5.6, 6.3);
  f0.addRectangle(14.0, 10.0, 15.0, 11.0);
  f1.addRectangle(17.0, 7.7, 17.8, 8.0);
  f1.addRectangle(26.0, 6.0, 26.5, 6.4);
  w.floors = {f0, f1};
  w.floor_heights = {0.0, 3.0};
  return w;
}

std::vector<mfslam::TimedPose> route() {
  mfslam::ScenarioBuilder b(mfslam::Pose4D(1.0, 7.0, 0.0, 0.0), 20.0);
  b.wait(2).drive({20, 7}).drive({10, 7}).drive({10, 4.5}).drive({11, 2}).drive({7, 1.5}).drive({7, 5});
  b.drive({10, 5}).drive({10, 7}).drive({1, 7}).wait(3).elevator(3.0).wait(4);
  b.drive({25, 7}).drive({1, 7}).wait(3).elevator(-3.0).wait(4);
  b.drive({15, 7}).drive({1, 7.2}).wait(3);
  return b.samples();
}
}  // namespace

class SimNode : public rclcpp::Node {
 public:
  SimNode()
      : Node("mfslam_sim", rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", false)})),
        world_(building()),
        truth_(route()) {
    speed_ = declare_parameter<double>("speed", 1.0);
    loop_ = declare_parameter<bool>("loop", false);

    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("clock", rclcpp::ClockQoS());
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    pressure_pub_ = create_publisher<sensor_msgs::msg::FluidPressure>("pressure", rclcpp::SensorDataQoS());
    truth_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("ground_truth", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    mfslam::BarometerConfig baro;
    altitude_ = mfslam::simulateBarometer(truth_, baro);
    makeOdometry();
    laser_in_base_ = mfslam::SE2(0.1, 0.0, 0.0);

    const auto period = std::chrono::duration<double>(0.05 / std::max(1e-3, speed_));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { step(); });
    RCLCPP_INFO(get_logger(), "simulating %.0f s of a two-floor building at %.1fx real time", truth_.back().t,
                speed_);
  }

 private:
  void makeOdometry() {
    std::mt19937 rng(1);
    std::normal_distribution<double> n(0.0, 1.0);
    odom_ = {truth_.front().pose.planar()};
    for (std::size_t i = 1; i < truth_.size(); ++i) {
      const mfslam::SE2 d = truth_[i - 1].pose.planar().between(truth_[i].pose.planar());
      const double dist = d.translation().norm();
      odom_.push_back(odom_.back() * mfslam::SE2(d.x() * 1.02 + 0.01 * dist * n(rng), d.y() + 0.01 * dist * n(rng),
                                                 d.theta() * 1.01 + 0.01 * dist));
    }
  }

  rclcpp::Time simTime(std::size_t i) const {
    return rclcpp::Time(static_cast<int64_t>((t0_ + truth_[i].t) * 1e9), RCL_ROS_TIME);
  }

  void step() {
    if (i_ >= truth_.size()) {
      if (!loop_) {
        if (!done_) RCLCPP_INFO(get_logger(), "scenario finished");
        done_ = true;
        return;
      }
      t0_ += truth_.back().t + 1.0;
      i_ = 0;
    }
    const rclcpp::Time stamp = simTime(i_);

    rosgraph_msgs::msg::Clock clock;
    clock.clock = stamp;
    clock_pub_->publish(clock);

    if (!static_sent_) {
      geometry_msgs::msg::TransformStamped s;
      s.header.stamp = stamp;
      s.header.frame_id = "base_link";
      s.child_frame_id = "laser";
      s.transform = toTransform(laser_in_base_);
      static_tf_->sendTransform(s);
      static_sent_ = true;
    }

    // Odometry relative to the start (the odom frame starts at the robot).
    geometry_msgs::msg::TransformStamped odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.transform = toTransform(odom_.front().between(odom_[i_]));
    tf_->sendTransform(odom);

    sensor_msgs::msg::FluidPressure p;
    p.header.stamp = stamp;
    p.header.frame_id = "base_link";
    p.fluid_pressure = 101325.0 * std::pow(1.0 - altitude_[i_] / 44330.0, 5.255);
    p.variance = 0.0;
    pressure_pub_->publish(p);

    const mfslam::Pose4D& truth = truth_[i_].pose;
    geometry_msgs::msg::PoseStamped gt;
    gt.header.stamp = stamp;
    gt.header.frame_id = "map";
    const mfslam::SE2 rel = truth_.front().pose.planar().between(truth.planar());
    gt.pose.position.x = rel.x();
    gt.pose.position.y = rel.y();
    gt.pose.position.z = truth.z();
    gt.pose.orientation = quaternionFromYaw(rel.theta());
    truth_pub_->publish(gt);

    if (i_ % 2 == 0) {
      mfslam::LidarConfig cfg;
      cfg.range_noise_std = 0.02;
      cfg.seed = static_cast<std::uint32_t>(i_ + 1);
      const mfslam::Pose4D laser(truth.planar() * laser_in_base_, truth.z());
      const mfslam::LaserScan s = mfslam::simulateScan(world_, laser, cfg);
      sensor_msgs::msg::LaserScan msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = "laser";
      msg.angle_min = static_cast<float>(s.angle_min);
      msg.angle_increment = static_cast<float>(s.angle_increment);
      msg.angle_max = static_cast<float>(s.angle_min + s.angle_increment * (s.ranges.size() - 1));
      msg.range_min = static_cast<float>(s.range_min);
      msg.range_max = static_cast<float>(s.range_max);
      msg.scan_time = 0.1f;
      msg.ranges.assign(s.ranges.begin(), s.ranges.end());
      scan_pub_->publish(msg);
    }
    ++i_;
  }

  mfslam::MultiFloorWorld world_;
  std::vector<mfslam::TimedPose> truth_;
  std::vector<double> altitude_;
  std::vector<mfslam::SE2> odom_;
  mfslam::SE2 laser_in_base_;
  double speed_ = 1.0, t0_ = 1.0;
  bool loop_ = false, done_ = false, static_sent_ = false;
  std::size_t i_ = 0;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr truth_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mfslam_ros

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mfslam_ros::SimNode>());
  rclcpp::shutdown();
  return 0;
}
