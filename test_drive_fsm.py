#!/usr/bin/env python3
"""Small odometry and lidar guarded state-machine smoke test for Gazebo."""
import math
import time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.node import Node


class DriveTest(Node):
    def __init__(self):
        super().__init__('gazebo_drive_fsm')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/x10/scan', self.on_scan, 10)
        self.state = 'WAIT_SENSORS'
        self.pose = None
        self.start = None
        self.scan_time = None
        self.front = math.inf
        self.deadline = time.monotonic() + 50
        self.timer = self.create_timer(0.1, self.step)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def on_scan(self, msg):
        self.scan_time = time.monotonic()
        values = [r for i, r in enumerate(msg.ranges)
                  if math.isfinite(r) and r > msg.range_min
                  and abs(msg.angle_min + i * msg.angle_increment) < math.radians(20)]
        self.front = min(values, default=math.inf)

    def stop(self, result):
        self.pub.publish(Twist())
        self.state = result
        self.get_logger().info(f'{result}: pose={self.pose}, front={self.front:.2f} m')

    def step(self):
        if self.state in ('PASS', 'FAIL'):
            return
        now = time.monotonic()
        if now > self.deadline:
            self.stop('FAIL')
            return
        if self.pose is None or self.scan_time is None or now - self.scan_time > 2:
            self.pub.publish(Twist())
            return
        if self.state == 'WAIT_SENSORS':
            self.start = self.pose
            self.state = 'DRIVE_FORWARD'
            self.get_logger().info(f'DRIVE_FORWARD from {self.start}')
        distance = math.dist(self.start, self.pose)
        if distance >= 0.40:
            self.stop('PASS')
        elif self.front < 0.65:
            self.stop('FAIL')
        else:
            cmd = Twist()
            cmd.linear.x = 0.12
            self.pub.publish(cmd)


def main():
    rclpy.init()
    node = DriveTest()
    while rclpy.ok() and node.state not in ('PASS', 'FAIL'):
        rclpy.spin_once(node, timeout_sec=0.2)
    result = node.state
    for _ in range(5):
        node.pub.publish(Twist())
        time.sleep(0.1)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if result == 'PASS' else 1)


if __name__ == '__main__':
    main()
