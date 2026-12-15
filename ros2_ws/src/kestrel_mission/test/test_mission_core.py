"""Mission logic without ROS."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import mission_core as mc  # noqa: E402, I100

LAYOUT = {'stations': [{'id': 'A1-N', 'x': 0.0, 'y': -3.75, 'yaw': 1.57},
                       {'id': 'B2-S', 'x': 6.0, 'y': -2.65, 'yaw': -1.57}],
          'dock': {'x': -10.0, 'y': 0.0, 'yaw': math.pi}, 'spawn': {'x': -8.0, 'y': 0.0, 'yaw': 0}}
ST = mc.load_stations(LAYOUT, {'inspect_box_4': {'x': -6.7, 'y': -1.7, 'yaw': -2.0}})


def test_station_database():
    assert set(ST) == {'A1-N', 'B2-S', 'dock_A', 'staging', 'inspect_box_4'}
    assert ST['dock_A'] == (-10.0, 0.0, math.pi)


def test_parse_and_label():
    steps = mc.parse_steps('GOTO A1-N; wait 3s; VERIFY_ITEM box\nDOCK dock_A; UNDOCK')
    assert [s['type'] for s in steps] == [mc.GOTO, mc.WAIT, mc.VERIFY_ITEM, mc.DOCK, mc.UNDOCK]
    assert [mc.step_label(s) for s in steps] == ['GOTO A1-N', 'WAIT 3s', 'VERIFY_ITEM box',
                                                 'DOCK dock_A', 'UNDOCK']
    with pytest.raises(ValueError):
        mc.parse_steps('FLY A1-N')


@pytest.mark.parametrize('text, problem', [
    ('', 'no steps'),
    ('GOTO Z9-N', 'unknown station "Z9-N"'),
    ('DOCK A1-N', 'not a dock'),
    ('WAIT 0', 'wait_s'),
    ('WAIT 9999', 'wait_s'),
    ('VERIFY_ITEM forklift', 'expected_class'),
])
def test_validation_catches_mistakes_before_moving(text, problem):
    assert problem in mc.validate(mc.parse_steps(text), ST)


def test_validation_names_the_step():
    why = mc.validate(mc.parse_steps('GOTO A1-N; GOTO nowhere'), ST)
    assert why.startswith('step 2 (GOTO nowhere)')
    assert mc.validate(mc.parse_steps('GOTO A1-N; WAIT 2; DOCK dock_A; UNDOCK'), ST) is None


def test_eta_counts_distance_and_fixed_times():
    steps = mc.parse_steps('GOTO A1-N; WAIT 5; DOCK dock_A; UNDOCK')
    e = mc.eta(steps, 0, (0.0, 0.0), ST, speed=0.25, dock_s=30, undock_s=6)
    d1 = 3.75
    d2 = math.hypot(-10.0, 3.75)
    assert e == pytest.approx((d1 + d2) / 0.25 + 5 + 30 + 6)
    assert mc.eta(steps, 3, (0, 0), ST, undock_s=6) == pytest.approx(6)


def test_verify_item_needs_the_class_nearby_in_most_frames():
    box_near = ('box', 1.0, 0.0)
    pallet_far = ('pallet', 9.0, 0.0)
    frames = [[box_near, pallet_far]] * 8 + [[]] * 2
    assert mc.verify_item(frames, (0, 0), 'box')[0]
    assert not mc.verify_item(frames, (0, 0), 'pallet')[0]        # only seen 9 m away
    assert not mc.verify_item([[box_near]] * 3 + [[]] * 7, (0, 0), 'box')[0]   # 30 % of frames
    assert not mc.verify_item([], (0, 0), 'box')[0]


def test_mode_rules():
    assert mc.mode_change(mc.MODE_AUTONOMOUS, mc.MODE_ESTOP, busy=True)[0]
    assert not mc.mode_change(mc.MODE_ESTOP, mc.MODE_MANUAL, busy=False)[0]
    assert mc.mode_change(mc.MODE_ESTOP, mc.MODE_IDLE, busy=False)[0]
    assert not mc.mode_change(mc.MODE_IDLE, mc.MODE_AUTONOMOUS, busy=False)[0]
    assert not mc.mode_change(mc.MODE_AUTONOMOUS, mc.MODE_MANUAL, busy=True)[0]
    assert mc.mode_change(mc.MODE_IDLE, mc.MODE_MANUAL, busy=False)[0]
