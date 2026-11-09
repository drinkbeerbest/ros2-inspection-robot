#!/usr/bin/env python3

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


ROUTE = [
    (5.6, 4.2),
    (5.9, 3.0),
    (9.6, 3.0),
    (5.9, 3.0),
    (5.9, -4.2),
    (-5.9, -4.2),
    (-5.9, -3.0),
    (-9.6, -3.0),
    (-5.9, -3.0),
    (-5.9, 4.2),
    (0.0, 4.4),
    (0.0, 8.2),
    (0.0, 4.4),
    (0.0, -4.4),
    (0.0, -8.2),
    (0.0, -4.4),
    (0.0, 4.2),
]


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalize(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class MapRunner(Node):

    def __init__(self):
        super().__init__('map_runner')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.pose = None
        self.yaw = 0.0

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def stop(self):
        self.pub.publish(Twist())

    def spin_for(self, seconds, linear=0.0, angular=0.0):
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            self.pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)

    def rotate_to(self, target, timeout=12.0):
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            err = normalize(target - self.yaw)
            if abs(err) < 0.08:
                self.stop()
                return True
            speed = max(-0.9, min(0.9, 1.8 * err))
            self.spin_for(0.05, angular=speed)
        return False

    def drive_to(self, goal, timeout=75.0):
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            if self.pose is None:
                rclpy.spin_once(self, timeout_sec=0.1)
                continue
            dx = goal[0] - self.pose[0]
            dy = goal[1] - self.pose[1]
            dist = math.hypot(dx, dy)
            if dist < 0.25:
                self.stop()
                return True
            target_yaw = math.atan2(dy, dx)
            err = normalize(target_yaw - self.yaw)
            if abs(err) > 0.9:
                self.spin_for(0.05, angular=max(-0.8, min(0.8, 1.6 * err)))
            else:
                linear = min(0.28, 0.7 * dist)
                angular = max(-0.9, min(0.9, 1.6 * err))
                self.spin_for(0.05, linear=linear, angular=angular)
        self.stop()
        return False

    def run(self):
        self.get_logger().info('waiting for odometry')
        while self.pose is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
        for index, point in enumerate(ROUTE):
            self.get_logger().info(f'waypoint {index + 1}/{len(ROUTE)}: {point}')
            dx = point[0] - self.pose[0]
            dy = point[1] - self.pose[1]
            self.rotate_to(math.atan2(dy, dx))
            if not self.drive_to(point):
                self.get_logger().warn(f'waypoint {point} timed out')
        self.stop()
        self.get_logger().info('route finished')


def main():
    rclpy.init()
    node = MapRunner()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
