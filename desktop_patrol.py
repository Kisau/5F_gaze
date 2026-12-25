#!/usr/bin/python3
"""Run the AGX patrol manager with Gazebo simulated time."""
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--route', default=str(Path(__file__).with_name('desktop_short_patrol.yaml')))
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--preflight', action='store_true',
                        help='check live localization, relay, and Nav2 without sending goals')
    parser.add_argument('--arm', action='store_true')
    parser.add_argument('--output', default=str(Path(__file__).with_name('desktop_patrol_runs.jsonl')))
    args = parser.parse_args()
    from u_corridor_nav2.patrol_route import load_route
    route = load_route(args.route)
    if args.check:
        print(f'Route valid: {len(route["waypoints"])} waypoint(s) plus return home')
        return
    if not args.arm and not args.preflight:
        parser.error('add --arm to send navigation goals')
    import rclpy
    import u_corridor_nav2.patrol_manager as patrol_module
    from u_corridor_nav2.patrol_localization import pose_reason as original_pose_reason

    def simulation_pose_reason(pose, transform, now):
        # Deterministic simulated lidar can yield covariance roundoff around
        # -1e-12. Treat only this numerical noise as zero; keep all AGX limits.
        if pose is not None:
            for index in (0, 7, 35):
                value = pose.pose.covariance[index]
                if -1e-9 < value < 0:
                    pose.pose.covariance[index] = 0.0
        return original_pose_reason(pose, transform, now)

    patrol_module.pose_reason = simulation_pose_reason
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = patrol_module.PatrolManager(route, args.output, goal_timeout=600.0,
                                       safety_timeout=5.0)
    try:
        if args.preflight:
            reason = node.preflight()
            print('Preflight OK' if not reason else f'Preflight failed: {reason}')
            complete = not reason
        else:
            complete = node.run()
    except KeyboardInterrupt:
        node.cancel_active()
        complete = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if complete else 1)


if __name__ == '__main__':
    main()
