#!/usr/bin/python3
"""Adapt Gazebo odometry and laser frames for the AGX Nav2 stack."""
import copy

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster


class SimIO(Node):
    def __init__(self):
        super().__init__('desktop_sim_io')
        self.tf_pub = TransformBroadcaster(self)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.latest_odom_stamp = None
        self.localized = False
        self.scan_pub = self.create_publisher(LaserScan, '/x10/scan', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/gazebo/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl_pose, 10)
        self.create_timer(2.0, self.publish_initial_pose)

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        self.latest_odom_stamp = msg.header.stamp
        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.tf_pub.sendTransform(tf)

    def on_scan(self, msg):
        scan = copy.copy(msg)
        scan.header.frame_id = 'laser_link'
        self.scan_pub.publish(scan)

    def on_amcl_pose(self, msg):
        if msg.header.frame_id == 'map':
            self.localized = True

    def publish_initial_pose(self):
        if self.localized or self.latest_odom_stamp is None:
            return
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = self.latest_odom_stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = 6.108
        pose.pose.pose.position.y = 0.1
        pose.pose.pose.orientation.w = 1.0
        pose.pose.covariance[0] = 0.25
        pose.pose.covariance[7] = 0.25
        pose.pose.covariance[35] = 0.068
        self.initial_pub.publish(pose)


def main():
    rclpy.init()
    node = SimIO()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
