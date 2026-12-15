"""
AprilTag perception: apriltag_ros on the front camera + tag_localizer (robot pose from tags).

    ros2 launch kestrel_perception perception.launch.py [use_sim_time:=true]

Publishes /detections (apriltag_msgs), TF camera_optical_link -> tag_<id>, and /tag_pose, and
serves /kestrel/dock (kestrel_interfaces/Dock: precise docking on the dock-face tag). If a trained
model is installed (ml/models/kestrel_yolo.onnx) it also starts object_detector:
/objects/detections (boxes and pallets with map positions) and /objects/image.
Needs onnxruntime (scripts/setup_ml.sh).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('kestrel_perception')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag', output='screen',
             parameters=[os.path.join(share, 'config', 'apriltag.yaml'),
                         {'use_sim_time': sim_time}],
             remappings=[('image_rect', '/camera/image'),
                         ('camera_info', '/camera/camera_info')]),
        Node(package='kestrel_perception', executable='tag_localizer.py', name='tag_localizer',
             output='screen', parameters=[{'use_sim_time': sim_time}]),
        Node(package='kestrel_perception', executable='dock_server.py', name='dock_server',
             output='screen', parameters=[{'use_sim_time': sim_time}]),
    ] + ([Node(package='kestrel_perception', executable='object_detector.py',
               name='object_detector', output='screen', parameters=[{'use_sim_time': sim_time}])]
         if os.path.exists(os.path.join(share, 'ml', 'models', 'kestrel_yolo.onnx')) else []))
