#!/usr/bin/python3
"""Run one Nav2 straight goal and record controller, pose, and planned path."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from dwb_msgs.msg import LocalPlanEvaluation
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y*q.y + q.z*q.z))


class Experiment(Node):
    def __init__(self, folder):
        super().__init__('straight_experiment')
        self.folder = folder
        self.folder.mkdir(parents=True, exist_ok=True)
        self.stream = (folder / 'samples.csv').open('w', newline='')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['t', 'source', 'x', 'y', 'yaw', 'v', 'w'])
        self.plan_stream = (folder / 'plans.csv').open('w', newline='')
        self.plan_writer = csv.writer(self.plan_stream)
        self.plan_writer.writerow(['t', 'plan_index', 'point_index', 'x', 'y'])
        self.plan_count = 0
        self.eval_stream = (folder / 'evaluations.csv').open('w', newline='')
        self.eval_writer = csv.writer(self.eval_stream)
        self.eval_writer.writerow(['t', 'cycle', 'candidate', 'best', 'vx', 'w', 'total', 'scores'])
        self.eval_count = 0
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        qos_sensor = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_amcl = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Twist, '/nav2_cmd_vel',
                                 lambda m: self.on_cmd('nav2_cmd', m), 20)
        self.create_subscription(Twist, '/cmd_vel',
                                 lambda m: self.on_cmd('relay_cmd', m), 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_sensor)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl, qos_amcl)
        self.create_subscription(RosPath, '/plan', self.on_plan, 10)
        self.create_subscription(LocalPlanEvaluation, '/evaluation', self.on_evaluation, 20)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_cmd(self, source, m):
        self.writer.writerow([self.now(), source, '', '', '', m.linear.x, m.angular.z])

    def on_odom(self, m):
        p = m.pose.pose
        self.writer.writerow([self.now(), 'odom', p.position.x, p.position.y,
                              yaw(p.orientation), m.twist.twist.linear.x,
                              m.twist.twist.angular.z])

    def on_amcl(self, m):
        p = m.pose.pose
        self.writer.writerow([self.now(), 'amcl', p.position.x, p.position.y,
                              yaw(p.orientation), '', ''])

    def on_plan(self, m):
        self.plan_count += 1
        for index, point in enumerate(m.poses):
            p = point.pose.position
            self.plan_writer.writerow([self.now(), self.plan_count, index, p.x, p.y])

    def on_evaluation(self, m):
        self.eval_count += 1
        for i, candidate in enumerate(m.twists):
            velocity = candidate.traj.velocity
            scores = {s.name: {'raw': s.raw_score, 'scale': s.scale}
                      for s in candidate.scores}
            self.eval_writer.writerow([self.now(), self.eval_count, i,
                                       i == m.best_index, velocity.x, velocity.theta,
                                       candidate.total, json.dumps(scores)])

    def close(self):
        self.stream.close()
        self.plan_stream.close()
        self.eval_stream.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goal-x', type=float, default=22.1)
    parser.add_argument('--goal-y', type=float, default=0.1)
    parser.add_argument('--timeout', type=float, default=300)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    folder = Path(args.output).resolve()
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = Experiment(folder)
    status = 'unknown'
    try:
        if not node.action.wait_for_server(timeout_sec=15):
            raise RuntimeError('NavigateToPose action unavailable')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = args.goal_x
        goal.pose.pose.position.y = args.goal_y
        goal.pose.pose.orientation.w = 1.0
        sent = node.action.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('goal rejected or timed out')
        handle = sent.result()
        result = handle.get_result_async()
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and not result.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if result.done():
            code = result.result().status
            status = 'succeeded' if code == GoalStatus.STATUS_SUCCEEDED else f'nav2_status_{code}'
        else:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
            status = 'timeout'
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.close()
        (folder / 'result.json').write_text(json.dumps({
            'status': status, 'goal_x': args.goal_x, 'goal_y': args.goal_y,
            'plan_count': node.plan_count}, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    print(f'{status}; samples={folder / "samples.csv"}; plans={node.plan_count}', flush=True)
    raise SystemExit(0 if status == 'succeeded' else 1)


if __name__ == '__main__':
    main()
