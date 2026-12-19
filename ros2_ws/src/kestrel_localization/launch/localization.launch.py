"""Localize on a saved map with Nav2 AMCL (map_server + amcl + lifecycle manager)."""
# Usage (with the simulation running):
#   ros2 launch kestrel_localization localization.launch.py                 (start pose -8, 0, 0)
#   ros2 launch kestrel_localization localization.launch.py x:=2.0 y:=-3.2 yaw:=1.57
# The saved map is aligned with the Gazebo world frame, so x / y are world coordinates.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('kestrel_localization')
    params = os.path.join(share, 'config', 'amcl.yaml')
    default_map = os.path.join(share, 'maps', 'kestrel_warehouse.yaml')
    sim_time = LaunchConfiguration('use_sim_time')

    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    initial_pose = {'initial_pose.x': num('x'), 'initial_pose.y': num('y'),
                    'initial_pose.yaw': num('yaw')}
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map, description='map yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x', default_value='-8.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map'),
                                  'use_sim_time': sim_time}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, initial_pose, {'use_sim_time': sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': sim_time, 'autostart': True,
                          'node_names': ['map_server', 'amcl'],
                          # bonds off in sim: see BOND in kestrel_navigation navigation.launch.py
                          'bond_timeout': 0.0}]),
    ])
