#!/usr/bin/env python3
"""Drives the mfslam robot through the Gazebo office building and uses the lift.

Waypoints are in world coordinates; the robot's odometry frame starts at the
spawn pose (3, 7, yaw 0), and wheel odometry is good enough in simulation to
follow them. The lift platform is at (1.0, 7.0); floor k is at k * 3 m.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

SPAWN = (3.0, 7.0)
LIFT = (1.0, 7.0)
FLOOR_HEIGHT = 3.0

ROOM_LOOP = [('drive', 10, 7), ('drive', 10, 4.5), ('drive', 11, 2), ('drive', 7, 1.5),
             ('drive', 7, 5), ('drive', 10, 5), ('drive', 10, 7)]
ROUTES = {
    # All three floors and a room (about 10 minutes).
    'full': (
        [('wait', 3)] + ROOM_LOOP + [('drive', 20, 7), ('drive', 3, 7), ('drive', *LIFT), ('lift', 1)]
        + [('drive', 3, 7), ('drive', 25, 7), ('drive', 3, 7), ('drive', *LIFT), ('lift', 2)]
        + [('drive', 3, 7), ('drive', 20, 7), ('drive', 3, 7), ('drive', *LIFT), ('lift', 0)]
        + [('drive', 3, 7), ('drive', 15, 7), ('drive', 3, 7), ('wait', 3)]
    ),
    # Floor 0 -> 1 -> 0 along the corridor (about 4 minutes, for CI).
    'short': (
        [('wait', 3), ('drive', 12, 7), ('drive', 3, 7), ('drive', *LIFT), ('lift', 1)]
        + [('drive', 3, 7), ('drive', 12, 7), ('drive', 3, 7), ('drive', *LIFT), ('lift', 0)]
        + [('drive', 3, 7), ('drive', 10, 7), ('wait', 3)]
    ),
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tour(Node):
    def __init__(self):
        super().__init__('mfslam_tour')
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.lift = self.create_publisher(Float64, 'lift/cmd_pos', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.pose = None
        self.step = 0
        route = self.declare_parameter('route', 'full').value
        if route not in ROUTES:
            raise ValueError(f'unknown route {route}, choose from {list(ROUTES)}')
        self.tour = ROUTES[route]
        self.wait_until = None
        self.finished = False
        self.speed = self.declare_parameter('speed', 0.4).value
        self.create_timer(0.05, self.control)
        self.get_logger().info(f'tour "{route}" with {len(self.tour)} steps')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # Odometry frame = spawn pose with yaw 0.
        self.pose = (msg.pose.pose.position.x + SPAWN[0], msg.pose.pose.position.y + SPAWN[1], yaw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def control(self):
        if self.pose is None or self.step >= len(self.tour):
            return
        action = self.tour[self.step]
        twist = Twist()
        if action[0] in ('wait', 'lift'):
            if self.wait_until is None:
                if action[0] == 'lift':
                    self.lift.publish(Float64(data=action[1] * FLOOR_HEIGHT))
                    self.get_logger().info(f'lift to floor {action[1]}')
                    duration = 3.0 + FLOOR_HEIGHT * 2 / 0.6 + 4.0  # settle, ride (up to 2 floors), settle
                else:
                    duration = float(action[1])
                self.wait_until = self.now() + duration
            if self.now() >= self.wait_until:
                self.wait_until = None
                self.step += 1
        else:
            x, y, yaw = self.pose
            dx, dy = action[1] - x, action[2] - y
            dist = math.hypot(dx, dy)
            if dist < 0.1:
                self.step += 1
            else:
                err = wrap(math.atan2(dy, dx) - yaw)
                twist.angular.z = max(-0.8, min(0.8, 2.0 * err))
                if abs(err) < 0.3:
                    twist.linear.x = min(self.speed, 0.8 * dist)
        self.cmd.publish(twist)
        if self.step >= len(self.tour) and not self.finished:
            self.finished = True
            self.cmd.publish(Twist())
            self.get_logger().info('tour finished')


def main():
    rclpy.init()
    rclpy.spin(Tour())


if __name__ == '__main__':
    main()
