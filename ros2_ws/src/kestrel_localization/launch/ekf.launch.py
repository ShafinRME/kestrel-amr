"""Run gyro bias removal and the robot_localization EKF (wheel odometry + IMU gyro)."""
# Usage: ros2 launch kestrel_localization ekf.launch.py   (sim.launch.py includes it)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ekf_yaml = os.path.join(get_package_share_directory('kestrel_localization'),
                            'config', 'ekf.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Gyro bias removal (zero-velocity update) in front of the EKF.
        Node(package='kestrel_localization', executable='imu_bias_estimator.py',
             name='imu_bias_estimator', output='screen',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             parameters=[ekf_yaml, {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
