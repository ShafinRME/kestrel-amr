"""Build a map with slam_toolbox (online async). Save it with kestrel_localization/save_map."""
# Usage (with the simulation running): ros2 launch kestrel_localization slam.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    params = os.path.join(get_package_share_directory('kestrel_localization'),
                          'config', 'slam_mapping.yaml')
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        namespace='', output='screen',
        parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time'),
                             'use_lifecycle_manager': False}])
    # slam_toolbox is a lifecycle node in Jazzy: configure, then activate when configured.
    configure = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                            transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                              transition_id=Transition.TRANSITION_ACTIVATE))]))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        slam, configure, activate,
    ])
