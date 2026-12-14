"""Start Gazebo Harmonic with the Kestrel AMR, its sensors and ros2_control."""
# Usage:
#   ros2 launch kestrel_gazebo sim.launch.py                      (Gazebo window + RViz)
#   ros2 launch kestrel_gazebo sim.launch.py gui:=false rviz:=false   (headless, for tests / CI)
#   ros2 launch kestrel_gazebo sim.launch.py world:=kestrel_test_bay.sdf x:=-3.0  (Day 4 room)
#   New warehouse: ros2 run kestrel_gazebo generate_warehouse.py --out <dir>/name --seed N
#
# Drive it (second terminal):
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
#       -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# The controller manager runs on sim time. With Gazebo + RViz + Nav2 on a laptop the sim drops to
# ~0.15x real time and the spawner's default 5 s switch timeout expired: the controllers stayed
# 'inactive' and the robot ignored every command (Day 7). Generous timeouts, still finite.
SPAWNER_TIMEOUTS = ['--switch-timeout', '60', '--service-call-timeout', '120',
                    '--controller-manager-timeout', '120']


def generate_launch_description():
    gazebo_share = get_package_share_directory('kestrel_gazebo')
    description_share = get_package_share_directory('kestrel_description')
    control_share = get_package_share_directory('kestrel_control')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    localization_share = get_package_share_directory('kestrel_localization')

    xacro_file = os.path.join(description_share, 'urdf', 'kestrel.urdf.xacro')
    controllers_yaml = os.path.join(control_share, 'config', 'controllers.yaml')
    bridge_yaml = os.path.join(gazebo_share, 'config', 'bridge.yaml')
    rviz_config = os.path.join(gazebo_share, 'rviz', 'sim.rviz')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=true controllers_yaml:=', controllers_yaml,
                 ' camera:=', LaunchConfiguration('camera')]),
        value_type=str)

    # gui:=true -> "-r <world>", gui:=false -> "-r -s <world>" (server only, no window)
    gz_args = [PythonExpression(["'-r ' if '", gui, "' == 'true' else '-r -s '"]),
               PathJoinSubstitution([gazebo_share, 'worlds', world])]

    gz_sim_launch = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'kestrel',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.02', '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_yaml, 'use_sim_time': True}])

    joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager']
        + SPAWNER_TIMEOUTS)

    diff_drive = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager']
        + SPAWNER_TIMEOUTS)

    # EKF: wheel odometry + IMU gyro -> /odometry/filtered and TF odom -> base_footprint
    ekf_launch = os.path.join(localization_share, 'launch', 'ekf.launch.py')
    ekf = IncludeLaunchDescription(PythonLaunchDescriptionSource(ekf_launch))

    rviz_node = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}], condition=IfCondition(rviz), output='log')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='kestrel_warehouse.sdf',
                              description='World file in kestrel_gazebo/worlds'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='false: no RGB-D camera (saves CPU)'),
        DeclareLaunchArgument('x', default_value='-8.0', description='spawn x (warehouse start)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        # Lets Gazebo find package:// resources of kestrel_description and
        # model://kestrel_gazebo/... (AprilTag meshes, textures): each package has its own prefix.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description_share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(gazebo_share)),
        gazebo,
        robot_state_publisher,
        bridge,
        ekf,
        spawn,
        # Controllers start only after the robot exists; diff drive after the joint states.
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_state_broadcaster,
                                           on_exit=[diff_drive])),
        rviz_node,
    ])
