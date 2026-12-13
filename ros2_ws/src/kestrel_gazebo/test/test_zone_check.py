"""Unit tests for the zone_check.py scoring helpers (no ROS needed)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import zone_check as zc  # noqa: E402

SPILL = (0.0, 0.0, 2.0, 2.0)


def test_body_distance_clear_touching_inside():
    # Robot centre 1 m right of the spill, facing +x: its back edge is 1 - 0.225 m away.
    assert math.isclose(zc.body_distance((3.0, 1.0, 0.0), SPILL), 1.0 - zc.HALF_L, abs_tol=1e-6)
    # Rotated 90 deg the half width faces the spill instead.
    assert math.isclose(zc.body_distance((3.0, 1.0, math.pi / 2), SPILL), 1.0 - zc.HALF_W,
                        abs_tol=1e-6)
    assert zc.body_distance((2.2, 1.0, 0.0), SPILL) == 0.0      # back edge overlaps
    assert zc.body_distance((1.0, 1.0, 0.3), SPILL) == 0.0      # centre inside


def test_zone_at_picks_slowest():
    zones = [{'name': 'a', 'percent': 60, 'rect': (0, 0, 2, 2)},
             {'name': 'b', 'percent': 40, 'rect': (1, 1, 3, 3)}]
    assert zc.zone_at(0.5, 0.5, zones) == ('a', 60)
    assert zc.zone_at(1.5, 1.5, zones) == ('b', 40)
    assert zc.zone_at(5, 5, zones) is None


def test_speed_log_ignores_settling_distance():
    zones = [{'name': 'z', 'percent': 60, 'rect': (1.0, -1, 10.0, 1)}]
    log = zc.SpeedLog(zones)
    x = 0.0
    for _ in range(10):                 # 0.0 .. 0.9 outside at 0.5 m/s
        log.add(x, 0.0, 0.5)
        x += 0.1
    log.add(x, 0.0, 0.48)               # enters at 1.0: still decelerating, ignored
    for _ in range(3):
        x += 0.1
        log.add(x, 0.0, 0.40)           # first 0.3 m: ignored
    for _ in range(5):
        x += 0.1
        log.add(x, 0.0, 0.29)
    assert math.isclose(log.outside, 0.5)
    assert math.isclose(log.inside[('z', 60)], 0.29)   # only samples > 0.3 m into the zone
