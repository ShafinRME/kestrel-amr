"""
Mission manager: /kestrel/execute_mission, /kestrel/set_mode, /kestrel/robot_state.

    ros2 launch kestrel_mission mission.launch.py [use_sim_time:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='kestrel_mission', executable='mission_manager.py', name='mission_manager',
             output='screen', parameters=[{'use_sim_time': sim_time}]),
    ])
