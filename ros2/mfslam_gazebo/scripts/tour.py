#!/usr/bin/env python3
"""Drives the mfslam robot through the Gazebo office building and uses the lift.

Waypoints are in world coordinates. The tour steers with Gazebo's ground-truth
pose, not with wheel odometry: the wheels slip in turns (odometry was off by
15 degrees after one U-turn), and the tour is the operator, not part of the
system under test, so every SLAM system sees the same route. The lift platform
is at (1.0, 7.0); floor k is at k * 3 m.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

SPAWN = (3.0, 7.0)
LIFT = (1.0, 7.0)
FLOOR_HEIGHT = 3.0

# The room's east-west leg runs at y = 5.5, not 5 as in the core simulator's
# tour: the desk at (8..9, 3..5) has its north edge at y = 5, and the 0.3 m
# wide robot drove into it (the first full benchmark run stalled there).
ROOM_LOOP = [('drive', 10, 7), ('drive', 10, 4.5), ('drive', 11, 2), ('drive', 7, 1.5),
             ('drive', 7, 5.5), ('drive', 10, 5.5), ('drive', 10, 7)]
STUCK_AFTER = 90.0  # s without getting 0.2 m closer to a waypoint: give up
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
        self.lift = self.create_publisher(Float64, 'lift/cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_subscription(JointState, 'lift/joint_state', self.on_lift, 10)
        self.pose = None  # ground truth (x, y, yaw) in the world
        self.odom = None
        self.true_z = None
        self.lift_pos = None
        self.lift_target = None
        self.lift_settled_since = None
        self.step = 0
        route = self.declare_parameter('route', 'full').value
        if route not in ROUTES:
            raise ValueError(f'unknown route {route}, choose from {list(ROUTES)}')
        self.tour = ROUTES[route]
        self.wait_until = None
        self.finished = False
        self.best_dist = None      # closest distance to the current waypoint so far
        self.best_since = None     # time it was reached
        self.speed = self.declare_parameter('speed', 0.4).value
        self.create_timer(0.05, self.control)
        self.get_logger().info(f'tour "{route}" with {len(self.tour)} steps')

    @staticmethod
    def planar(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return msg.pose.pose.position.x, msg.pose.pose.position.y, yaw

    def on_odom(self, msg):
        # Odometry frame = spawn pose with yaw 0. Only logged, for comparison.
        x, y, yaw = self.planar(msg)
        self.odom = (x + SPAWN[0], y + SPAWN[1], yaw)

    def on_truth(self, msg):
        self.pose = self.planar(msg)
        self.true_z = msg.pose.pose.position.z

    def on_lift(self, msg):
        if 'lift_joint' in msg.name:
            self.lift_pos = msg.position[msg.name.index('lift_joint')]

    def lift_arrived(self):
        """True once the platform has been within 2 cm of the target for 2 s."""
        if self.lift_pos is None or abs(self.lift_pos - self.lift_target) > 0.02:
            self.lift_settled_since = None
            return False
        if self.lift_settled_since is None:
            self.lift_settled_since = self.now()
        return self.now() - self.lift_settled_since >= 2.0

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def control(self):
        if self.pose is None or self.step >= len(self.tour):
            return
        action = self.tour[self.step]
        twist = Twist()
        if action[0] == 'lift':
            if self.wait_until is None:
                self.lift_target = action[1] * FLOOR_HEIGHT
                self.get_logger().info(f'lift to floor {action[1]} (platform at {self.lift_pos}, robot z {self.true_z})')
                self.wait_until = self.now() + 60.0  # give up after a minute
            # Speed command proportional to the remaining distance, at most 0.5 m/s.
            err = self.lift_target - self.lift_pos if self.lift_pos is not None else 0.0
            self.lift.publish(Float64(data=max(-0.5, min(0.5, 1.5 * err))))
            arrived = self.lift_arrived()
            if arrived or self.now() >= self.wait_until:
                self.lift.publish(Float64(data=0.0))
                self.get_logger().info(
                    f'lift {"arrived" if arrived else "TIMED OUT"}: platform at {self.lift_pos}, robot z {self.true_z}')
                self.wait_until = None
                self.lift_settled_since = None
                self.step += 1
        elif action[0] == 'wait':
            if self.wait_until is None:
                self.wait_until = self.now() + float(action[1])
            if self.now() >= self.wait_until:
                self.wait_until = None
                self.step += 1
        else:
            x, y, yaw = self.pose
            dx, dy = action[1] - x, action[2] - y
            dist = math.hypot(dx, dy)
            if self.best_dist is None or dist < self.best_dist - 0.2:
                self.best_dist, self.best_since = dist, self.now()
            elif self.now() - self.best_since > STUCK_AFTER:
                # Collision or a waypoint out of reach: stop instead of
                # pushing against a wall until the benchmark times out.
                self.get_logger().error(f'tour STUCK on the way to ({action[1]}, {action[2]}) at '
                                        f'({x:.2f}, {y:.2f}), {dist:.2f} m away')
                self.step = len(self.tour)
                self.cmd.publish(Twist())
                return
            if dist < 0.1:
                self.best_dist = None
                odom = f'({self.odom[0]:.2f}, {self.odom[1]:.2f}, {math.degrees(self.odom[2]):.0f} deg)' \
                    if self.odom else 'n/a'
                self.get_logger().info(f'reached ({action[1]}, {action[2]}), yaw {math.degrees(yaw):.0f} deg, '
                                       f'odometry {odom}, robot z {self.true_z:.2f}')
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
