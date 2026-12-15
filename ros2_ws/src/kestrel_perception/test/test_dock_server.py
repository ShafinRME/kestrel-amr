"""Docking geometry and the go-to-pose law (no ROS needed)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import dock_server as ds  # noqa: E402, I100
import tag_localizer as tl  # noqa: E402, I100

DOCK_TAG = {'x': -10.597, 'y': 0.0, 'z': 0.15, 'yaw': 0.0}


def test_dock_poses_line_up_in_front_of_the_tag():
    docked, pre, staging = ds.dock_poses(DOCK_TAG, front=0.25, gap=0.015, pre_dist=0.35,
                                         staging_dist=1.2)
    assert docked == pytest.approx((-10.332, 0.0, math.pi), abs=1e-9)
    assert pre[0] == pytest.approx(-9.982) and staging[0] == pytest.approx(-9.132)
    assert all(abs(abs(p[2]) - math.pi) < 1e-9 for p in (docked, pre, staging))   # face the dock


def test_target_from_tag_matches_dock_poses():
    t = tl.tag_transform(DOCK_TAG)
    x, y, yaw = ds.target_from_tag(t, 0.265)
    assert (x, y) == pytest.approx((-10.332, 0.0)) and abs(abs(yaw) - math.pi) < 1e-9


def test_relative_pose():
    dx, dy, dyaw = ds.relative((1.0, 1.0, math.pi / 2), (1.0, 2.0, math.pi / 2))
    assert (dx, dy, dyaw) == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)


def simulate(start, target, steps=4000, dt=0.05):
    """Unicycle driven by goto_pose until it stops changing."""
    x, y, th = start
    for _ in range(steps):
        dx, dy, dyaw = ds.relative((x, y, th), target)
        if math.hypot(dx, dy) < 0.02 and abs(dyaw) < 0.01:
            break
        v, w = ds.goto_pose(dx, dy, dyaw)
        th += w * dt
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
    return x, y, th


@pytest.mark.parametrize('start', [(0.85, 0.0, math.pi), (0.85, 0.12, math.pi - 0.2),
                                   (0.9, -0.2, math.pi + 0.3), (0.6, 0.25, math.pi)])
def test_goto_pose_converges_to_position_and_heading(start):
    target = (0.0, 0.0, math.pi)
    x, y, th = simulate(start, target)
    assert math.hypot(x, y) < 0.02
    assert abs(ds.wrap(th - math.pi)) < 0.02


def test_goto_pose_near_target_only_aligns_heading():
    # 5 mm away with a noisy bearing of ~-60 deg: no translation, turn only by heading error.
    v, w = ds.goto_pose(0.0025, -0.0043, 0.05)
    assert v == 0.0 and w == pytest.approx(1.5 * 0.05)


def test_noisy_target_near_the_goal_does_not_spin_away():
    # Re-measure the target every step with +-4 mm noise (tag jitter at the pre-dock pose).
    rng = np.random.default_rng(1)
    x, y, th = 0.3, 0.02, math.pi - 0.05
    for _ in range(600):
        noisy = (rng.normal(0, 0.004), rng.normal(0, 0.004), math.pi + rng.normal(0, 0.01))
        dx, dy, dyaw = ds.relative((x, y, th), noisy)
        v, w = ds.goto_pose(dx, dy, dyaw)
        th += w * 0.05
        x += v * math.cos(th) * 0.05
        y += v * math.sin(th) * 0.05
    assert math.hypot(x, y) < 0.025
    assert abs(ds.wrap(th - math.pi)) < math.radians(3)


def test_goto_pose_turns_first_when_target_is_behind():
    v, w = ds.goto_pose(-1.0, 0.1, 0.0)
    assert v == 0.0 and abs(w) > 0


def test_corridor_clearance_ignores_sides_and_inf():
    ranges = [0.3, math.inf, 1.0, 2.0, 0.2]
    angles = [-1.0, -0.2, 0.0, 0.2, 1.0]          # only the middle three are in +-0.35 rad
    inc = 0.1
    r = [math.inf] * 21
    for a, v in zip(angles, ranges):
        r[int(round((a + 1.0) / inc))] = v
    assert ds.corridor_clearance(r, -1.0, inc, 0.35) == 1.0
    assert np.isinf(ds.corridor_clearance([math.inf] * 5, -0.2, 0.1, 0.35))
