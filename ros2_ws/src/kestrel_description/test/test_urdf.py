"""The Kestrel xacro expands to a valid robot with the frames the rest of the stack relies on."""
import math
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG_DIR, 'urdf', 'kestrel.urdf.xacro')


def _expand(mappings=None):
    # $(find ...) needs the package on the ament index; fall back to the source tree.
    mappings = mappings or {}
    try:
        doc = xacro.process_file(XACRO, mappings=mappings)
    except Exception:
        text = open(XACRO).read().replace('$(find kestrel_description)', PKG_DIR)
        doc = xacro.parse(text)
        xacro.process_doc(doc, mappings=mappings)
    return ET.fromstring(doc.toxml())


@pytest.fixture(scope='module')
def robot():
    return _expand()


@pytest.fixture(scope='module')
def sim_robot():
    return _expand({'sim': 'true', 'controllers_yaml': '/tmp/controllers.yaml'})


def test_required_frames_exist(robot):
    links = {link.get('name') for link in robot.findall('link')}
    for frame in ['base_footprint', 'base_link', 'left_wheel_link', 'right_wheel_link',
                  'lidar_link', 'imu_link', 'camera_link', 'camera_optical_link', 'deck_link']:
        assert frame in links, f'missing link {frame}'


def test_tree_is_connected_and_rooted_at_base_footprint(robot):
    links = {link.get('name') for link in robot.findall('link')}
    children = {j.find('child').get('link') for j in robot.findall('joint')}
    roots = links - children
    assert roots == {'base_footprint'}


def test_wheels_are_continuous_and_symmetric(robot):
    joints = {j.get('name'): j for j in robot.findall('joint')}
    left, right = joints['left_wheel_joint'], joints['right_wheel_joint']
    assert left.get('type') == right.get('type') == 'continuous'
    ly = float(left.find('origin').get('xyz').split()[1])
    ry = float(right.find('origin').get('xyz').split()[1])
    assert math.isclose(ly, -ry) and ly > 0


def test_every_physical_link_has_positive_mass(robot):
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if inertial is not None:
            assert float(inertial.find('mass').get('value')) > 0, link.get('name')


def test_default_model_has_no_simulation_plugins(robot):
    # The real robot and RViz must not depend on Gazebo.
    assert robot.find('ros2_control') is None
    assert not robot.findall('gazebo')


def test_sim_model_drives_both_wheels_by_velocity(sim_robot):
    control = sim_robot.find('ros2_control')
    assert control is not None
    assert control.find('hardware/plugin').text.strip() == 'gz_ros2_control/GazeboSimSystem'
    joints = {j.get('name'): j for j in control.findall('joint')}
    assert set(joints) == {'left_wheel_joint', 'right_wheel_joint'}
    for joint in joints.values():
        assert [c.get('name') for c in joint.findall('command_interface')] == ['velocity']
        states = {s.get('name') for s in joint.findall('state_interface')}
        assert states == {'position', 'velocity'}


def test_sim_model_has_lidar_imu_camera_and_ground_truth(sim_robot):
    sensors = {s.get('name'): s for s in sim_robot.iter('sensor')}
    assert sensors['lidar'].get('type') == 'gpu_lidar'
    assert sensors['imu'].get('type') == 'imu'
    assert sensors['rgbd_camera'].get('type') == 'rgbd_camera'
    assert sensors['rgbd_camera'].find('gz_frame_id').text == 'camera_optical_link'
    plugins = {p.get('name'): p for p in sim_robot.iter('plugin')}
    assert plugins['gz_ros2_control::GazeboSimROS2ControlPlugin'].find(
        'parameters').text == '/tmp/controllers.yaml'
    assert 'gz::sim::systems::OdometryPublisher' in plugins
