"""Scoring of dock_check.py (no ROS needed)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import dock_check as dc  # noqa: E402, I100

TAG = {'x': -10.597, 'y': 0.0, 'yaw': 0.0}


def test_perfect_dock():
    gap, lat, yaw = dc.dock_errors((-10.597 + 0.265, 0.0, math.pi), TAG)
    assert gap == pytest.approx(0.015) and lat == pytest.approx(0.0, abs=1e-12)
    assert yaw == pytest.approx(0.0, abs=1e-12)


def test_offsets_have_the_right_sign_and_size():
    gap, lat, yaw = dc.dock_errors((-10.597 + 0.265, 0.01, math.pi - 0.02), TAG)
    assert lat == pytest.approx(0.01)
    assert yaw == pytest.approx(-0.02)
    assert gap == pytest.approx(0.015 + 0.25 * (1 - math.cos(0.02)), abs=1e-6)
