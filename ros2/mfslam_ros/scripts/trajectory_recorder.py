#!/usr/bin/env python3
"""Records a SLAM run for evaluation (eval/evaluate.py).

For every ground-truth message (nav_msgs/Odometry, e.g. from Gazebo), writes
  estimate.tum      TF map_frame -> base_frame at that time (TUM format)
  ground_truth.tum  the ground-truth pose (TUM format)
  odometry.tum      TF odom_frame -> base_frame at that time (raw odometry, for comparison)
and whenever mfslam/floor changes
  floors.csv        "t floor"
Lines are flushed as they are written, so the files are usable after a kill.
Every map received on map_topics (nav_msgs/OccupancyGrid) is saved as
  maps/<name>.pgm + .yaml   map_server format; <name> is the topic without
                            "/map" ("floor_1/map" -> floor_1, "map" -> map)
replacing the previous one, so the last map before a kill is on disk.

ros2 run mfslam_ros trajectory_recorder.py --ros-args -p output_dir:=/tmp/run
"""

import collections
import math
import os

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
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
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        out = os.path.expanduser(self.declare_parameter('output_dir', 'mfslam_run').value)
        self.min_period = 1.0 / self.declare_parameter('rate', 10.0).value
        gt_topic = self.declare_parameter('ground_truth_topic', 'ground_truth').value
        os.makedirs(out, exist_ok=True)
        self.est = open(os.path.join(out, 'estimate.tum'), 'w')
        self.gt = open(os.path.join(out, 'ground_truth.tum'), 'w')
        self.odom = open(os.path.join(out, 'odometry.tum'), 'w')
        self.floors = open(os.path.join(out, 'floors.csv'), 'w')
        self.last_t = None
        self.count = 0
        self.failed = 0
        # Ground truth arrives as fast as the odometry TF: look TF up a bit
        # later, once it has caught up.
        self.delay = self.declare_parameter('lookup_delay', 0.3).value
        self.queue = collections.deque()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, gt_topic, self.on_gt, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Int32, 'mfslam/floor', self.on_floor, latched)
        # mfslam: one map per floor; slam_toolbox and other 2D systems: map.
        topics = self.declare_parameter(
            'map_topics', ['map', 'floor_0/map', 'floor_1/map', 'floor_2/map', 'floor_m1/map']).value
        self.map_dir = os.path.join(out, 'maps')
        for topic in topics:
            name = topic.strip('/')
            name = name[:-len('/map')] if name.endswith('/map') else name.replace('/', '_')
            self.create_subscription(OccupancyGrid, topic, lambda msg, n=name: self.on_map(n, msg), latched)
        self.create_timer(0.05, self.process)
        self.create_timer(10.0, lambda: self.get_logger().info(
            f'{self.count} poses recorded, {self.failed} TF lookups failed'))
        self.get_logger().info(f'recording to {out}')

    @staticmethod
    def line(t, p, q):
        return f'{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n'

    def on_gt(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.last_t is not None and t - self.last_t < self.min_period:
            return
        self.last_t = t
        self.queue.append(msg)

    def process(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and Time.from_msg(self.queue[0].header.stamp).nanoseconds * 1e-9 <= now - self.delay:
            self.record(self.queue.popleft())

    def record(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        t = stamp.nanoseconds * 1e-9
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, stamp, Duration(seconds=0))
        except TransformException:
            self.failed += 1  # SLAM not running yet, or no TF at this time
            return
        self.est.write(self.line(t, tf.transform.translation, tf.transform.rotation))
        self.gt.write(self.line(t, msg.pose.pose.position, msg.pose.pose.orientation))
        try:
            od = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, stamp, Duration(seconds=0))
            self.odom.write(self.line(t, od.transform.translation, od.transform.rotation))
            self.odom.flush()
        except TransformException:
            pass
        self.est.flush()
        self.gt.flush()
        self.count += 1

    def on_map(self, name, msg):
        info = msg.info
        o = info.origin
        yaw = math.atan2(2 * (o.orientation.w * o.orientation.z + o.orientation.x * o.orientation.y),
                         1 - 2 * (o.orientation.y ** 2 + o.orientation.z ** 2))
        os.makedirs(self.map_dir, exist_ok=True)
        base = os.path.join(self.map_dir, name)
        # Write to temporary files, then rename: a kill never leaves half a map.
        with open(base + '.pgm.tmp', 'wb') as f:
            f.write(grid_to_pgm(info.width, info.height, msg.data))
        with open(base + '.yaml.tmp', 'w') as f:
            f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {info.resolution}\n'
                    f'origin: [{o.position.x}, {o.position.y}, {yaw}]\nnegate: 0\n'
                    f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
        os.replace(base + '.pgm.tmp', base + '.pgm')
        os.replace(base + '.yaml.tmp', base + '.yaml')

    def on_floor(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        self.floors.write(f'{t:.3f} {msg.data}\n')
        self.floors.flush()
        self.get_logger().info(f'floor {msg.data} at t = {t:.1f} s')


def grid_to_pgm(width, height, data):
    """OccupancyGrid data (row-major from the origin, -1 unknown, 0..100) as a
    binary PGM like map_saver's trinary mode: 0 occupied (> 65), 254 free
    (< 25), 205 unknown or in between. The image's first row is the top (max y)."""
    px = bytearray(205 for _ in range(width * height))
    for i, v in enumerate(data):
        if v > 65:
            px[i] = 0
        elif 0 <= v < 25:
            px[i] = 254
    rows = [bytes(px[r * width:(r + 1) * width]) for r in range(height - 1, -1, -1)]
    return f'P5\n{width} {height}\n255\n'.encode() + b''.join(rows)


def main():
    rclpy.init()
    rclpy.spin(Recorder())


if __name__ == '__main__':
    main()
