"""
One entry point for Kestrel: simulation, hardware or bag replay, with mapping or localization.

    ros2 launch kestrel_bringup bringup.launch.py                         sim, map, AMCL, Nav2
    ros2 launch kestrel_bringup bringup.launch.py nav:=false              localization only
    ros2 launch kestrel_bringup bringup.launch.py controller:=rpp         Nav2 RPP instead of ours
    ros2 launch kestrel_bringup bringup.launch.py zones:=false            no keepout / speed zones
    ros2 launch kestrel_bringup bringup.launch.py slam:=true              sim, build a new map
    ros2 launch kestrel_bringup bringup.launch.py world:=seed_42          generated world (SLAM)
    ros2 launch kestrel_bringup bringup.launch.py gui:=false camera:=false   light run, no tags
    ros2 launch kestrel_bringup bringup.launch.py mode:=replay bag:=<dir>  re-run on a recording
    ros2 launch kestrel_bringup bringup.launch.py mode:=hw                 real robot (Day 15+)

world: kestrel_warehouse (default, has a saved map), kestrel_test_bay, seed_N (generated now) or
a path to an .sdf file. A world without a saved map always runs SLAM.
"""
import os
import re
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODES = ('sim', 'hw', 'replay')
WORLDS_WITH_MAPS = {'kestrel_warehouse'}


def _include(pkg, launch_file, **args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments={k: str(v) for k, v in args.items()}.items())


def _resolve_world(world):
    """Return (sdf path, name). seed_N worlds are generated into /tmp/kestrel_worlds."""
    worlds_dir = os.path.join(get_package_share_directory('kestrel_gazebo'), 'worlds')
    match = re.fullmatch(r'seed_(\d+)', world)
    if match:
        out = os.path.join('/tmp/kestrel_worlds', world)
        os.makedirs(os.path.dirname(out), exist_ok=True)
        generator = os.path.join(get_package_prefix('kestrel_gazebo'), 'lib', 'kestrel_gazebo',
                                 'generate_warehouse.py')
        subprocess.run([sys.executable, generator, '--out', out, '--seed', match.group(1)],
                       check=True)
        return out + '.sdf', world
    if world.endswith('.sdf'):
        return world, os.path.splitext(os.path.basename(world))[0]
    return os.path.join(worlds_dir, world + '.sdf'), world


def _setup(context):
    cfg = dict(context.launch_configurations)
    mode, slam = cfg['mode'], cfg['slam'] == 'true'
    if mode not in MODES:
        return [LogInfo(msg=f'mode must be one of {MODES}, got "{mode}"'), Shutdown()]
    sim_time = mode in ('sim', 'replay')
    actions = []

    if mode == 'sim':
        world_sdf, world_name = _resolve_world(cfg['world'])
        if not slam and world_name not in WORLDS_WITH_MAPS:
            actions.append(LogInfo(msg=f'No saved map for "{world_name}": running SLAM instead.'))
            slam = True
        actions.append(_include('kestrel_gazebo', 'sim.launch.py', world=world_sdf,
                                gui=cfg['gui'], rviz='false', camera=cfg['camera'],
                                x=cfg['x'], y=cfg['y'], yaw=cfg['yaw']))
    elif mode == 'replay':
        if not cfg['bag']:
            return [LogInfo(msg='mode:=replay needs bag:=<recording directory>'), Shutdown()]
        # The recording carries /tf (incl. odom -> base_footprint), /scan, /imu and /clock.
        xacro_file = os.path.join(get_package_share_directory('kestrel_description'), 'urdf',
                                  'kestrel.urdf.xacro')
        actions += [
            ExecuteProcess(cmd=['ros2', 'bag', 'play', cfg['bag'], '--clock'], output='screen'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(
                     Command(['xacro ', xacro_file]), value_type=str), 'use_sim_time': True}]),
        ]
    else:  # hw
        actions.append(LogInfo(msg='mode:=hw: robot description, EKF and localization only. The '
                                   'ESP32 base driver and LiDAR driver are added on Day 15-16.'))
        xacro_file = os.path.join(get_package_share_directory('kestrel_description'), 'urdf',
                                  'kestrel.urdf.xacro')
        actions += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(
                     Command(['xacro ', xacro_file]), value_type=str), 'use_sim_time': False}]),
            _include('kestrel_localization', 'ekf.launch.py', use_sim_time='false'),
        ]

    st = 'true' if sim_time else 'false'
    if slam:
        actions.append(_include('kestrel_localization', 'slam.launch.py', use_sim_time=st))
    else:
        # Always pass the map: included launch files share this file's configurations, so an
        # empty 'map' here would override localization.launch.py's own default.
        map_yaml = cfg['map'] or os.path.join(
            get_package_share_directory('kestrel_localization'), 'maps', 'kestrel_warehouse.yaml')
        actions.append(_include('kestrel_localization', 'localization.launch.py', use_sim_time=st,
                                x=cfg['x'], y=cfg['y'], yaw=cfg['yaw'], map=map_yaml))

    # Nav2 plans in the map frame, so it works on a saved map (AMCL) and on a live SLAM map.
    # Replay has no robot to drive. Nav2 starts after a delay: bringing up both lifecycle managers
    # at once on a loaded laptop lost a map_server state-change reply and stalled localization.
    if cfg['nav'] == 'true' and mode != 'replay':
        actions.append(TimerAction(period=float(cfg['nav_delay']), actions=[
            _include('kestrel_navigation', 'navigation.launch.py', use_sim_time=st,
                     controller=cfg['controller'], zones=cfg['zones']),
            _include('kestrel_mission', 'mission.launch.py', use_sim_time=st)]))

    # AprilTag perception needs the camera (camera:=false runs save CPU and skip it).
    if cfg['camera'] == 'true' and mode != 'hw':
        actions.append(_include('kestrel_perception', 'perception.launch.py', use_sim_time=st))

    if cfg['rviz'] == 'true':
        rviz_cfg = os.path.join(get_package_share_directory('kestrel_bringup'), 'rviz',
                                'bringup.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                            parameters=[{'use_sim_time': sim_time}], output='log'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description='sim | hw | replay'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true: build a map; false: AMCL on a saved map'),
        DeclareLaunchArgument('world', default_value='kestrel_warehouse',
                              description='kestrel_warehouse | kestrel_test_bay | seed_N | x.sdf'),
        DeclareLaunchArgument('map', default_value='', description='map yaml (AMCL)'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2'),
        DeclareLaunchArgument('controller', default_value='kestrel',
                              description='path follower: kestrel (ours) | rpp (Nav2)'),
        DeclareLaunchArgument('zones', default_value='true',
                              description='keepout + speed zones (kestrel_navigation zones.yaml)'),
        DeclareLaunchArgument('nav_delay', default_value='10.0',
                              description='seconds between localization and Nav2 start'),
        DeclareLaunchArgument('bag', default_value='', description='recording (replay mode)'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('x', default_value='-8.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=_setup),
    ])
