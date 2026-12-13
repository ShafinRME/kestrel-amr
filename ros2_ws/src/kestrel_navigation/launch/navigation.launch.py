"""
Nav2 for Kestrel: planner, controller, behaviors, BT navigator, smoother and collision monitor.

    ros2 launch kestrel_navigation navigation.launch.py [use_sim_time:=true] [params:=<yaml>]

Needs map -> odom -> base_footprint (bringup.launch.py: AMCL + EKF) and /scan.
Velocity path: controller / behaviors -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
-> collision_monitor -> /diff_drive_controller/cmd_vel (TwistStamped all the way).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

LIFECYCLE_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                   'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('kestrel_navigation'), 'config',
                                  'nav2_params.yaml')
    params = LaunchConfiguration('params')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = [params, {'use_sim_time': sim_time}]
    to_smoother = [('cmd_vel', 'cmd_vel_nav')]

    def nav2_node(package, executable, remappings=()):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=common, remappings=list(remappings),
                    arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('log_level', default_value='info'),
        nav2_node('nav2_controller', 'controller_server', to_smoother),
        nav2_node('nav2_smoother', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', to_smoother),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', to_smoother),
        nav2_node('nav2_collision_monitor', 'collision_monitor'),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': sim_time, 'autostart': True,
                          'node_names': LIFECYCLE_NODES, 'bond_timeout': 10.0}]),
    ])
