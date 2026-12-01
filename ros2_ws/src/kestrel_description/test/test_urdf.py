"""The Kestrel xacro expands to a valid robot with the frames the rest of the stack relies on."""
import math
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG_DIR, 'urdf', 'kestrel.urdf.xacro')


@pytest.fixture(scope='module')
def robot():
    # $(find ...) needs the package on the ament index; fall back to the source tree.
    try:
        doc = xacro.process_file(XACRO)
    except Exception:
        text = open(XACRO).read().replace('$(find kestrel_description)', PKG_DIR)
        doc = xacro.parse(text)
        xacro.process_doc(doc)
    return ET.fromstring(doc.toxml())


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
