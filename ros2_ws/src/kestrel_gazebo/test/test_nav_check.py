"""The Nav2 mission check scores contact and heading correctly."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'tools'))
import nav_check as nc  # noqa: E402, I100

N = 360
INC = 2 * math.pi / N


def _scan(r=5.0):
    return [r] * N


def test_open_space_is_no_contact():
    assert not nc.scan_contact(_scan(), -math.pi, INC)


def test_return_inside_outline_is_contact():
    ranges = _scan()
    ranges[N // 4] = 0.2      # angle -pi/2 (right side): y = -0.2, inside the 0.22 m half width
    assert nc.scan_contact(ranges, -math.pi, INC)


def test_return_just_outside_margin_is_no_contact():
    ranges = _scan()
    ranges[N // 4] = nc.HALF_W + nc.CONTACT_MARGIN + 0.02
    assert not nc.scan_contact(ranges, -math.pi, INC)


def test_lidar_offset_is_applied_behind_the_robot():
    # Straight back (angle pi): the rear edge is LIDAR_X + HALF_L from the LiDAR.
    ranges = _scan()
    ranges[N - 1] = nc.LIDAR_X + nc.HALF_L     # angle just under pi
    assert nc.scan_contact(ranges, -math.pi, INC)
    ranges[N - 1] = nc.LIDAR_X + nc.HALF_L + nc.CONTACT_MARGIN + 0.05
    assert not nc.scan_contact(ranges, -math.pi, INC)


def test_infinite_and_nan_returns_are_ignored():
    ranges = [math.inf] * N
    ranges[10] = math.nan
    assert not nc.scan_contact(ranges, -math.pi, INC)


def test_angle_diff_wraps():
    assert math.isclose(nc.angle_diff(math.radians(179), math.radians(-179)), math.radians(-2),
                        abs_tol=1e-9)
    assert math.isclose(nc.angle_diff(0.3, 0.1), 0.2, abs_tol=1e-9)


def test_default_mission_visits_five_different_racks():
    racks = {s.split('-')[0] for s in nc.DEFAULT_STATIONS}
    assert len(nc.DEFAULT_STATIONS) == 5 and len(racks) == 5
