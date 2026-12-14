"""Geometry of tag_localizer.py (no ROS needed)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import tag_localizer as tl  # noqa: E402

# base_footprint -> camera_optical_link: 0.23 m ahead, 0.12 m up,
# optical axes (z forward, x right, y down)
R_BASE_OPT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
T_BASE_CAM = np.eye(4)
T_BASE_CAM[:3, :3] = R_BASE_OPT
T_BASE_CAM[:3, 3] = [0.23, 0.0, 0.12]


def robot_transform(x, y, yaw):
    t = np.eye(4)
    t[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    t[:2, 3] = [x, y]
    return t


def camera_sees(tag, robot):
    """T_cam_tag a perfect detector would report for a robot pose (x, y, yaw)."""
    t_map_cam = robot_transform(*robot) @ T_BASE_CAM
    return tl.inverse(t_map_cam) @ tl.tag_transform(tag)


def test_tag_rotation_is_proper_and_normal_points_out():
    for yaw in (0.0, math.pi / 2, math.pi, -0.7):
        r = tl.tag_rotation(yaw)
        assert np.allclose(r @ r.T, np.eye(3)) and math.isclose(np.linalg.det(r), 1.0)
        assert np.allclose(r[:, 2], [math.cos(yaw), math.sin(yaw), 0.0])   # z = outward normal
        assert np.allclose(r[:, 1], [0.0, 0.0, -1.0])                     # y = down


def test_matches_what_apriltag_ros_reported_in_sim():
    # Robot facing +x, tag on a rack end facing -x, 0.97 m ahead and 0.18 m above the camera:
    # apriltag_ros published translation (0, -0.18, 0.97) and quaternion (0, 1, 0, 0).
    tag = {'x': -2.403, 'y': -1.6, 'z': 0.3, 'yaw': math.pi}
    t = camera_sees(tag, (-3.6, -1.6, 0.0))
    assert np.allclose(t[:3, 3], [0.0, -0.18, 0.967], atol=0.01)
    assert np.allclose(t[:3, :3], tl.quat_to_matrix(0.0, 1.0, 0.0, 0.0), atol=1e-6)


@pytest.mark.parametrize('robot', [(-3.6, -1.6, 0.0), (-4.2, -1.1, 0.35), (-9.4, 0.2, 3.0)])
def test_round_trip_recovers_robot_pose(robot):
    tag = ({'x': -10.997, 'y': 0.0, 'z': 0.6, 'yaw': 0.0} if abs(robot[2]) > 1.6
           else {'x': -2.403, 'y': -1.6, 'z': 0.3, 'yaw': math.pi})
    x, y, yaw, dist = tl.robot_pose(tl.tag_transform(tag), camera_sees(tag, robot), T_BASE_CAM)
    assert (x, y) == pytest.approx(robot[:2], abs=1e-9)
    assert math.isclose(math.atan2(math.sin(yaw - robot[2]), math.cos(yaw - robot[2])), 0.0,
                        abs_tol=1e-9)
    assert dist > 0.5


def test_quaternion_and_inverse():
    q = (0.0, 0.0, math.sin(0.4), math.cos(0.4))          # 0.8 rad about z
    t = tl.transform([1.0, 2.0, 3.0], q)
    assert np.allclose(t @ tl.inverse(t), np.eye(4))
    assert math.isclose(math.atan2(t[1, 0], t[0, 0]), 0.8)


def test_covariance_grows_with_distance():
    near, far = tl.covariance(0.5), tl.covariance(2.5)
    assert far[0] > near[0] and far[1] > near[1]


def test_range_scales_with_tag_size():
    assert math.isclose(tl.max_range(0.2, 11.0), 2.2)
    assert math.isclose(tl.max_range(0.3, 11.0), 3.3)
