"""Gazebo + ROS bridge + AGX-style Nav2 stack for ROS 2 Humble."""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parent


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    clean_env = os.environ.copy()
    clean_env.pop('QT_XCB_GL_INTEGRATION', None)
    clean_env.pop('LD_LIBRARY_PATH', None)
    sim = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', str(ROOT / 'gazebo_map.sdf')],
        output='screen', env=clean_env,
        condition=IfCondition(LaunchConfiguration('start_gazebo')))
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=[
                      '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                      '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                      '/gazebo/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                      '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'],
                  output='screen')
    sim_io = ExecuteProcess(cmd=['/usr/bin/python3', str(ROOT / 'desktop_sim_io.py')],
                            output='screen')
    laser_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=['--x', '0', '--y', '0', '--z', '0.38',
                               '--frame-id', 'base_link', '--child-frame-id', 'laser_link'])
    safe_velocity = [('cmd_vel', '/nav2_cmd_vel')]
    specs = [
        ('nav2_map_server', 'map_server', 'map_server', [],
         [{'yaml_filename': str(ROOT / 'map_edited.yaml')}]),
        ('nav2_amcl', 'amcl', 'amcl', [], []),
        ('nav2_controller', 'controller_server', 'controller_server', safe_velocity, []),
        ('nav2_planner', 'planner_server', 'planner_server', [], []),
        ('nav2_behaviors', 'behavior_server', 'behavior_server', safe_velocity, []),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', [], []),
        ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', [], []),
    ]
    nav_nodes = [Node(package=pkg, executable=exe, name=name, output='screen',
                      parameters=[params, {'use_sim_time': True}, *extra], remappings=remaps)
                 for pkg, exe, name, remaps, extra in specs]
    nav_nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': [name for _, _, name, _, _ in specs]}]))
    relay = Node(package='u_corridor_nav2', executable='velocity_relay',
                 parameters=[params, {'use_sim_time': True}], output='screen',
                 condition=IfCondition(LaunchConfiguration('enable_motion')))
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', '/opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz'],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('use_rviz')))
    return LaunchDescription([
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=str(ROOT / 'desktop_nav2_params.yaml')),
        sim, bridge, sim_io, laser_tf, TimerAction(period=5.0, actions=nav_nodes),
        relay, rviz,
    ])
