"""Scoring helpers of mission_check.py (no ROS needed)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import mission_check as mk  # noqa: E402, I100


def test_goto_errors_use_the_pose_when_the_next_step_starts():
    stations = {'A1-N': (0.0, 0.0, 0.0), 'B2-S': (5.0, 0.0, 0.0)}
    labels = ['GOTO A1-N', 'WAIT 2s', 'GOTO B2-S', 'DOCK dock_A']
    snaps = {0: (-8, 0, 0), 1: (0.03, 0.04, 0), 2: (0.03, 0.04, 0), 3: (5.1, 0.0, 0)}
    errs = mk.goto_errors(snaps, labels, stations)
    assert [e[0] for e in errs] == ['GOTO A1-N', 'GOTO B2-S']
    assert errs[0][1] == pytest.approx(0.05) and errs[1][1] == pytest.approx(0.1)


def test_in_order():
    assert mk.in_order([0, 0, 1, 2, 2, 3])
    assert not mk.in_order([0, 2, 1])
