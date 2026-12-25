#!/usr/bin/python3
"""Port the AGX Foxy Nav2 settings to the Humble desktop simulator."""
from pathlib import Path
import argparse
import yaml

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / 'upstream_native_nav2/src/u_corridor_nav2/config/nav2_dwb_speed_matched.yaml'
OUT = ROOT / 'desktop_nav2_params.yaml'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default=str(OUT))
    parser.add_argument('--alignment-candidate', action='store_true')
    parser.add_argument('--path-align-scale', type=float)
    parser.add_argument('--goal-align-scale', type=float)
    parser.add_argument('--lookahead', type=float)
    parser.add_argument('--controller', choices=['rpp', 'dwb'], default='rpp',
                        help='desktop default is tested Regulated Pure Pursuit')
    args = parser.parse_args()
    if args.controller == 'rpp' and (args.alignment_candidate or
                                     args.path_align_scale is not None or
                                     args.goal_align_scale is not None or
                                     args.lookahead is not None):
        parser.error('DWB alignment flags require --controller dwb')
    params = yaml.safe_load(SOURCE.read_text())
    for section in params.values():
        if isinstance(section, dict) and 'ros__parameters' in section:
            section['ros__parameters']['use_sim_time'] = True
        elif isinstance(section, dict):
            for subsection in section.values():
                if isinstance(subsection, dict) and 'ros__parameters' in subsection:
                    subsection['ros__parameters']['use_sim_time'] = True
    amcl = params['amcl']['ros__parameters']
    amcl['robot_model_type'] = 'nav2_amcl::DifferentialMotionModel'
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': 6.108, 'y': 0.1, 'z': 0.0, 'yaw': 0.0}
    bt = params['bt_navigator']['ros__parameters']
    bt.pop('plugin_lib_names', None)  # Humble loads its own default BT plugins.
    bt.pop('enable_groot_monitoring', None)
    bt['default_nav_to_pose_bt_xml'] = str(
        ROOT / 'upstream_native_nav2/src/u_corridor_nav2/behavior_trees/navigate_with_recovery.xml')
    bt['navigators'] = ['navigate_to_pose']
    controller = params['controller_server']['ros__parameters']
    controller['progress_checker_plugins'] = [controller.pop('progress_checker_plugin')]
    controller['goal_checker_plugins'] = [controller.pop('goal_checker_plugin')]
    controller['progress_checker']['movement_time_allowance'] = 90.0
    controller['FollowPath']['max_vel_theta'] = 0.3
    controller['FollowPath']['acc_lim_theta'] = 0.6
    controller['FollowPath']['decel_lim_theta'] = -0.8
    controller['FollowPath']['vtheta_samples'] = 20
    if args.alignment_candidate:
        controller['FollowPath']['PathAlign.scale'] = 16.0
        controller['FollowPath']['GoalAlign.scale'] = 12.0
        controller['FollowPath']['PathAlign.forward_point_distance'] = 0.3
        controller['FollowPath']['GoalAlign.forward_point_distance'] = 0.3
    for key, value in (
        ('PathAlign.scale', args.path_align_scale),
        ('GoalAlign.scale', args.goal_align_scale),
        ('PathAlign.forward_point_distance', args.lookahead),
        ('GoalAlign.forward_point_distance', args.lookahead),
    ):
        if value is not None:
            controller['FollowPath'][key] = value
    if args.controller == 'rpp':
        controller['FollowPath'] = {
            'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel': 0.1,
            'lookahead_dist': 0.6,
            'use_velocity_scaled_lookahead_dist': False,
            'min_lookahead_dist': 0.3,
            'max_lookahead_dist': 0.9,
            'rotate_to_heading_angular_vel': 0.3,
            'max_angular_accel': 0.6,
            'transform_tolerance': 0.2,
            'min_approach_linear_velocity': 0.05,
            'approach_velocity_scaling_dist': 0.6,
            'use_collision_detection': True,
            'max_allowed_time_to_collision_up_to_carrot': 1.0,
            'use_regulated_linear_velocity_scaling': True,
            'regulated_linear_scaling_min_radius': 0.9,
            'regulated_linear_scaling_min_speed': 0.05,
            'use_cost_regulated_linear_velocity_scaling': False,
            'use_rotate_to_heading': True,
            'rotate_to_heading_min_angle': 0.785,
            'allow_reversing': False,
        }
    recovery = params.pop('recoveries_server')['ros__parameters']
    recovery['behavior_plugins'] = recovery.pop('recovery_plugins')
    recovery['wait']['plugin'] = 'nav2_behaviors/Wait'
    # Humble's built-in NavigateThroughPoses tree loads these action servers
    # during activation, even though this desktop route uses NavigateToPose.
    recovery['behavior_plugins'] += ['spin', 'backup']
    recovery['spin'] = {'plugin': 'nav2_behaviors/Spin'}
    recovery['backup'] = {'plugin': 'nav2_behaviors/BackUp'}
    params['behavior_server'] = {'ros__parameters': recovery}
    params.pop('recoveries_server_rclcpp_node', None)
    params['velocity_relay']['ros__parameters']['use_sim_time'] = True
    params['velocity_relay']['ros__parameters']['max_angular_z'] = 0.3
    output = Path(args.output)
    output.write_text(yaml.safe_dump(params, sort_keys=False))
    print(output)


if __name__ == '__main__':
    main()
