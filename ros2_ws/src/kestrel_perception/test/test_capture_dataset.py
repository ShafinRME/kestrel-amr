"""Auto-labelling geometry of ml/capture_dataset.py (no ROS, no simulator)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ml'))
import capture_dataset as cd  # noqa: E402, I100

W, H = 320, 240
F = 160 / math.tan(0.6)                     # 69 deg horizontal field of view
K = np.array([[F, 0, 160.0], [0, F, 120.0], [0, 0, 1]])


def camera_at(x, y, z, yaw):
    """T_world_cam for an optical frame (z forward, x right, y down) looking along yaw."""
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    t = np.eye(4)
    t[:3, :3] = np.column_stack([right, down, fwd])
    t[:3, 3] = [x, y, z]
    return t


BOX = {'x': 2.0, 'y': 0.0, 'z': 0.25, 'sx': 0.5, 'sy': 0.5, 'sz': 0.5, 'yaw': 0.0}


def test_corners():
    c = cd.box_corners(BOX)
    assert c.shape == (8, 3)
    assert c[:, 0].min() == pytest.approx(1.75) and c[:, 2].max() == pytest.approx(0.5)


def test_box_straight_ahead_is_centred_and_sized():
    cam = camera_at(0.0, 0.0, 0.25, 0.0)    # camera at the box's mid height
    x0, y0, x1, y1 = cd.label_for(BOX, cam, K, W, H)
    assert (x0 + x1) / 2 == pytest.approx(160.0) and (y0 + y1) / 2 == pytest.approx(120.0)
    # nearest face is 1.75 m away and 0.5 m wide: about 0.5 / 1.75 * F pixels
    assert x1 - x0 == pytest.approx(0.5 / 1.75 * F, rel=1e-6)


def test_box_to_the_left_appears_left_and_behind_is_none():
    left = dict(BOX, y=0.6)
    x0, _, x1, _ = cd.label_for(left, camera_at(0, 0, 0.25, 0.0), K, W, H)
    assert (x0 + x1) / 2 < 160
    assert cd.label_for(BOX, camera_at(0, 0, 0.25, math.pi), K, W, H) is None


def test_depth_disagreement_means_occluded():
    cam = camera_at(0.0, 0.0, 0.25, 0.0)
    wall = np.full((H, W), 1.0, np.float32)   # something 1 m away covers the whole view
    assert cd.label_for(BOX, cam, K, W, H, wall) is None
    clear = np.full((H, W), 1.9, np.float32)  # depth matches the box (1.75-2.25 m)
    assert cd.label_for(BOX, cam, K, W, H, clear) is not None


def test_yolo_line_is_normalised():
    line = cd.yolo_line(1, (80, 60, 240, 180), W, H)
    assert line == '1 0.500000 0.500000 0.500000 0.500000'


def test_pose_is_free_respects_objects_and_walls():
    meta = {'size': [22, 16], 'objects': [BOX], 'racks': [], 'pillars': [],
            'dock': {'x': -10.0, 'y': 0.0}}
    assert not cd.pose_is_free(2.0, 0.0, meta)        # inside the box
    assert not cd.pose_is_free(10.9, 0.0, meta)       # against the east wall
    assert not cd.pose_is_free(-10.0, 0.5, meta)      # at the dock
    assert cd.pose_is_free(0.0, 3.0, meta)
