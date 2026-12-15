"""Matching and scoring of detection_check.py (no ROS needed)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import detection_check as dc  # noqa: E402, I100

BOX = {'name': 'box_0', 'x': 0.0, 'y': 0.0, 'sx': 0.4, 'sy': 0.4, 'sz': 0.4, 'yaw': 0.0}
PALLET = {'name': 'pallet_1', 'x': 3.0, 'y': 0.0, 'sx': 1.2, 'sy': 0.8, 'sz': 0.15,
          'yaw': math.pi / 2}


def test_footprint_distance_inside_outside_rotated():
    assert dc.footprint_distance(0.1, 0.1, BOX) == 0.0
    assert dc.footprint_distance(0.5, 0.0, BOX) == pytest.approx(0.3)
    # pallet rotated 90 deg: its 1.2 m side now runs along y
    assert dc.footprint_distance(3.0, 0.55, PALLET) == 0.0
    assert dc.footprint_distance(3.55, 0.0, PALLET) == pytest.approx(0.15)


def test_match_respects_class_distance_and_uniqueness():
    dets = [{'cls': 'box', 'score': 0.9, 'x': 0.25, 'y': 0.0},       # front face of the box
            {'cls': 'box', 'score': 0.8, 'x': 0.1, 'y': 0.0},        # duplicate: extra
            {'cls': 'box', 'score': 0.7, 'x': 3.0, 'y': 0.0},        # wrong class at the pallet
            {'cls': 'pallet', 'score': 0.9, 'x': 3.5, 'y': 0.0}]
    pairs, extra = dc.match(dets, [BOX, PALLET])
    assert {(p[0]['score'], p[1]['name']) for p in pairs} == {(0.9, 'box_0'), (0.9, 'pallet_1')}
    assert len(extra) == 2


def test_viewpoint_faces_the_object_from_the_open_side():
    x, y, yaw = dc.viewpoint({'x': -8.0, 'y': 0.0}, centre=(-5.0, 0.0))
    assert (x, y) == pytest.approx((-8.0 + dc.VIEW_DIST, 0.0))
    assert abs(abs(yaw) - math.pi) < 1e-9
