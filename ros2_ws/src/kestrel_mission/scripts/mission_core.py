#!/usr/bin/env python3
"""
Mission logic without ROS.

The station database, mission validation, step labels, ETA, the VERIFY_ITEM decision and the
operating-mode rules. mission_manager.py wires it to ROS.
"""
import math

# MissionStep types and RobotState modes (same numbers as the .msg files).
GOTO, DOCK, UNDOCK, VERIFY_ITEM, WAIT = 0, 1, 2, 3, 4
STEP_NAMES = {GOTO: 'GOTO', DOCK: 'DOCK', UNDOCK: 'UNDOCK', VERIFY_ITEM: 'VERIFY_ITEM',
              WAIT: 'WAIT'}
MODE_IDLE, MODE_MANUAL, MODE_AUTONOMOUS, MODE_DOCKING, MODE_ESTOP, MODE_FAULT = range(6)
MODE_NAMES = ['IDLE', 'MANUAL', 'AUTONOMOUS', 'DOCKING', 'ESTOP', 'FAULT']
DOCKS = ('dock_A',)
CLASSES = ('box', 'pallet')
MAX_WAIT_S = 600.0


def load_stations(layout, extra=None):
    """Station id -> (x, y, yaw) from the world layout plus extra named poses."""
    st = {s['id']: (s['x'], s['y'], s['yaw']) for s in layout.get('stations', [])}
    d = layout['dock']
    st['dock_A'] = (d['x'], d['y'], d['yaw'])
    s = layout['spawn']
    st['staging'] = (s['x'], s['y'], s['yaw'])
    for k, v in (extra or {}).items():
        st[k] = (float(v['x']), float(v['y']), float(v['yaw']))
    return st


def step_label(step):
    """Human-readable step, e.g. 'GOTO A1-N', 'WAIT 3s', 'VERIFY_ITEM box'."""
    t, name = step['type'], STEP_NAMES.get(step['type'], f'TYPE{step["type"]}')
    if t == WAIT:
        return f'WAIT {step.get("wait_s", 0):g}s'
    if t == VERIFY_ITEM:
        return f'VERIFY_ITEM {step.get("expected_class", "")}'
    if t == UNDOCK:
        return 'UNDOCK'
    return f'{name} {step.get("target", "")}'


def validate(steps, stations):
    """Return None if the mission can run, else the reason (checked before the robot moves)."""
    if not steps:
        return 'mission has no steps'
    for i, s in enumerate(steps):
        where = f'step {i + 1} ({step_label(s)})'
        t = s['type']
        if t not in STEP_NAMES:
            return f'{where}: unknown step type {t}'
        if t == GOTO and s.get('target') not in stations:
            return f'{where}: unknown station "{s.get("target")}"'
        if t == DOCK and s.get('target') not in DOCKS:
            return f'{where}: "{s.get("target")}" is not a dock (docks: {", ".join(DOCKS)})'
        if t == WAIT and not 0.0 < s.get('wait_s', 0.0) <= MAX_WAIT_S:
            return f'{where}: wait_s must be in (0, {MAX_WAIT_S:g}]'
        if t == VERIFY_ITEM and s.get('expected_class') not in CLASSES:
            return f'{where}: expected_class must be one of {", ".join(CLASSES)}'
    return None


def eta(steps, start_index, pose, stations, speed=0.25, dock_s=30.0, undock_s=6.0,
        verify_s=3.0):
    """
    Return a rough number of seconds left.

    Straight-line distance / speed between GOTO targets, plus fixed times for the other steps.
    Nav2 paths are longer than straight lines, so `speed` is an effective speed (0.25 m/s
    measured on the 5-shelf mission: 41 m in ~140 s).
    """
    total, x, y = 0.0, pose[0], pose[1]
    for s in steps[start_index:]:
        t = s['type']
        if t in (GOTO, DOCK):
            tx, ty, _ = stations[s['target']]
            total += math.hypot(tx - x, ty - y) / speed
            x, y = tx, ty
            if t == DOCK:
                total += dock_s
        elif t == UNDOCK:
            total += undock_s
        elif t == WAIT:
            total += s['wait_s']
        elif t == VERIFY_ITEM:
            total += verify_s
    return total


def verify_item(detections, robot, expected_class, max_range=3.5, min_frames=0.5):
    """
    Decide VERIFY_ITEM from per-frame detections [[(cls, x, y), ...], ...] in the map frame.

    Present if the class is seen within max_range of the robot in at least min_frames of the
    frames. Returns (present, frames_with_it, frames).
    """
    frames = len(detections)
    hits = sum(any(c == expected_class and math.hypot(x - robot[0], y - robot[1]) <= max_range
                   for c, x, y in frame) for frame in detections)
    return frames > 0 and hits >= min_frames * frames, hits, frames


def mode_change(current, requested, busy):
    """
    Return (allowed, message) for a SetMode request.

    ESTOP is always allowed; leaving ESTOP or FAULT needs an explicit IDLE; AUTONOMOUS and
    DOCKING are set only by running a mission.
    """
    if requested == current:
        return True, f'already {MODE_NAMES[current]}'
    if requested == MODE_ESTOP:
        return True, 'emergency stop latched: robot stopped, mission canceled'
    if current in (MODE_ESTOP, MODE_FAULT) and requested != MODE_IDLE:
        return False, f'{MODE_NAMES[current]} is latched: request IDLE first to clear it'
    if requested in (MODE_AUTONOMOUS, MODE_DOCKING):
        return False, 'AUTONOMOUS/DOCKING are entered by sending a mission, not by SetMode'
    if requested == MODE_MANUAL and busy:
        return False, 'a mission is running: cancel it first'
    if requested == MODE_IDLE and busy:
        return False, 'a mission is running: cancel it (or ESTOP) first'
    if requested not in range(len(MODE_NAMES)):
        return False, f'unknown mode {requested}'
    return True, f'mode {MODE_NAMES[requested]}'


def parse_steps(text):
    """Parse steps from text like 'GOTO A1-N; WAIT 3; VERIFY_ITEM box; DOCK dock_A; UNDOCK'."""
    names = {v: k for k, v in STEP_NAMES.items()}
    steps = []
    for part in [p.strip() for p in text.replace('\n', ';').split(';') if p.strip()]:
        word, _, arg = part.partition(' ')
        t = names.get(word.upper())
        if t is None:
            raise ValueError(f'unknown step "{word}" (use {", ".join(STEP_NAMES.values())})')
        arg = arg.strip()
        step = {'type': t, 'target': '', 'expected_class': '', 'wait_s': 0.0}
        if t in (GOTO, DOCK):
            step['target'] = arg
        elif t == WAIT:
            step['wait_s'] = float(arg.rstrip('s') or 0)
        elif t == VERIFY_ITEM:
            step['expected_class'] = arg
        steps.append(step)
    return steps
