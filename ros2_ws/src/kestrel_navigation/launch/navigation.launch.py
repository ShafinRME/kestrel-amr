"""
Nav2 for Kestrel: planner, controller, behaviors, BT navigator, smoother and collision monitor.

    ros2 launch kestrel_navigation navigation.launch.py [use_sim_time:=true] [params:=<yaml>]
        [controller:=kestrel|rpp] [zones:=true|false]

controller: kestrel = Kestrel Pure Pursuit (our plugin, default), rpp = Nav2's Regulated Pure
Pursuit, loaded from config/controller_rpp.yaml on top of the main parameters.
zones: keepout + speed zones (maps/*_mask.yaml from config/zones.yaml): two mask servers and two
costmap-filter info servers under their own lifecycle manager. With zones:=false the costmap
filters simply wait for info that never comes.

Needs map -> odom -> base_footprint (bringup.launch.py: AMCL + EKF) and /scan.
Velocity path: controller / behaviors -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
-> collision_monitor -> /diff_drive_controller/cmd_vel (TwistStamped all the way).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ZONE_NODES = ['keepout_mask_server', 'keepout_info_server', 'speed_mask_server',
              'speed_info_server']
LIFECYCLE_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                   'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']

# Lifecycle bonds are OFF in simulation (bond_timeout 0 disables them). Managed nodes heartbeat
# on their node clock (sim time) while the manager checks on wall time. On a loaded laptop the
# simulator stalls or crawls, a heartbeat goes missing for 10 s (or even 60 s), and the manager
# shuts Nav2 down although the robot is fine: the 'D2-S stall' since Day 11 and two failed
# benchmarks on 19 Dec. Respawn reconnection made it worse (half the stack came back). In sim a
# crashed server is caught by the tests anyway. On hardware, set a few seconds (ADR 0015).
BOND = {'bond_timeout': 0.0}


def _zone_nodes(share, sim_time):
    """Mask servers + filter info servers for the keepout and speed costmap filters."""
    def mask_server(kind):
        return Node(package='nav2_map_server', executable='map_server',
                    name=f'{kind}_mask_server', output='screen',
                    parameters=[{'use_sim_time': sim_time,
                                 'yaml_filename': os.path.join(share, 'maps', f'{kind}_mask.yaml'),
                                 'topic_name': f'/{kind}_filter_mask', 'frame_id': 'map'}])

    def info_server(kind, filter_type, base, multiplier):
        return Node(package='nav2_map_server', executable='costmap_filter_info_server',
                    name=f'{kind}_info_server', output='screen',
                    parameters=[{'use_sim_time': sim_time, 'type': filter_type,
                                 'filter_info_topic': f'/{kind}_filter_info',
                                 'mask_topic': f'/{kind}_filter_mask',
                                 'base': base, 'multiplier': multiplier}])

    return [
        mask_server('keepout'),
        info_server('keepout', 0, 0.0, 1.0),             # type 0: keepout
        mask_server('speed'),
        info_server('speed', 1, 100.0, -1.0),            # type 1: percent = 100 - mask value
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_zones', output='screen',
             parameters=[{'use_sim_time': sim_time, 'autostart': True,
                          'node_names': ZONE_NODES, **BOND}]),
    ]


def _nodes(context):
    share = get_package_share_directory('kestrel_navigation')
    params = LaunchConfiguration('params')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = [params, {'use_sim_time': sim_time}]
    controller = LaunchConfiguration('controller').perform(context)
    if controller not in ('kestrel', 'rpp'):
        raise ValueError(f"controller must be 'kestrel' or 'rpp', got '{controller}'")
    controller_params = common
    if controller == 'rpp':
        controller_params = common + [os.path.join(share, 'config', 'controller_rpp.yaml')]
    to_smoother = [('cmd_vel', 'cmd_vel_nav')]

    def nav2_node(package, executable, remappings=(), parameters=None):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=parameters or common, remappings=list(remappings),
                    arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])

    nodes = []
    if LaunchConfiguration('zones').perform(context) == 'true':
        nodes += _zone_nodes(share, sim_time)
    return nodes + [
        nav2_node('nav2_controller', 'controller_server', to_smoother, controller_params),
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
                          'node_names': LIFECYCLE_NODES, **BOND}]),
    ]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('kestrel_navigation'), 'config',
                                  'nav2_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('controller', default_value='kestrel',
                              description='kestrel (Kestrel Pure Pursuit) or rpp (Nav2 RPP)'),
        DeclareLaunchArgument('zones', default_value='true',
                              description='keepout + speed zones (costmap filters)'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_nodes),
    ])
