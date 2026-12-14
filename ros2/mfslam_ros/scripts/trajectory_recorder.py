#!/usr/bin/env python3
"""Records a SLAM run for evaluation (eval/evaluate.py).

For every ground-truth message (nav_msgs/Odometry, e.g. from Gazebo), writes
  estimate.tum      TF map_frame -> base_frame at that time (TUM format)
  ground_truth.tum  the ground-truth pose (TUM format)
and whenever mfslam/floor changes
  floors.csv        "t floor"
Lines are flushed as they are written, so the files are usable after a kill.

ros2 run mfslam_ros trajectory_recorder.py --ros-args -p output_dir:=/tmp/run
"""

import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Int32
from tf2_ros import Buffer, TransformException, TransformListener


class Recorder(Node):
    def __init__(self):
        super().__init__('trajectory_recorder')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        out = os.path.expanduser(self.declare_parameter('output_dir', 'mfslam_run').value)
        self.min_period = 1.0 / self.declare_parameter('rate', 10.0).value
        gt_topic = self.declare_parameter('ground_truth_topic', 'ground_truth').value
        os.makedirs(out, exist_ok=True)
        self.est = open(os.path.join(out, 'estimate.tum'), 'w')
        self.gt = open(os.path.join(out, 'ground_truth.tum'), 'w')
        self.floors = open(os.path.join(out, 'floors.csv'), 'w')
        self.last_t = None
        self.count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, gt_topic, self.on_gt, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Int32, 'mfslam/floor', self.on_floor, latched)
        self.create_timer(10.0, lambda: self.get_logger().info(f'{self.count} poses recorded'))
        self.get_logger().info(f'recording to {out}')

    @staticmethod
    def line(t, p, q):
        return f'{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n'

    def on_gt(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        t = stamp.nanoseconds * 1e-9
        if self.last_t is not None and t - self.last_t < self.min_period:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, stamp, Duration(seconds=0))
        except TransformException:
            return  # SLAM not running yet, or TF not up to this time
        self.last_t = t
        self.est.write(self.line(t, tf.transform.translation, tf.transform.rotation))
        self.gt.write(self.line(t, msg.pose.pose.position, msg.pose.pose.orientation))
        self.est.flush()
        self.gt.flush()
        self.count += 1

    def on_floor(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        self.floors.write(f'{t:.3f} {msg.data}\n')
        self.floors.flush()
        self.get_logger().info(f'floor {msg.data} at t = {t:.1f} s')


def main():
    rclpy.init()
    rclpy.spin(Recorder())


if __name__ == '__main__':
    main()
