#!/usr/bin/env python3
"""
Scored check of the mission manager (Day 13), against Gazebo ground truth (sim only).

    mission_check.py --layout <world>.layout.json

Needs full bringup with the camera (Nav2, dock server, object detector, mission manager).
Scenarios, each through /kestrel/execute_mission exactly as an operator would send it:
  1 typo      'GOTO A1-N; GOTO Z9-N'   rejected before moving (robot moves < 5 cm)
  2 job       'GOTO A1-N; WAIT 2; GOTO inspect_box_4; VERIFY_ITEM box; GOTO B2-S; DOCK dock_A;
               UNDOCK'                  completes 7/7; every GOTO ends within 15 cm of its station
                                        (ground truth when the next step starts); docked gap
                                        0.3-3 cm; feedback in order; robot_state AUTONOMOUS and
                                        DOCKING during, IDLE after
  3 missing   'GOTO inspect_box_6; VERIFY_ITEM pallet'  fails at step 2 with "not found"
  4 cancel    'GOTO D2-S', canceled after 8 s        canceled; robot stopped within 2 s
  5 estop     'GOTO C1-N', ESTOP after 8 s          aborted; robot stopped; next mission refused;
                                                     after SetMode IDLE, 'WAIT 1' completes
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_check import dock_errors, GAP_MAX, GAP_MIN  # noqa: E402
from nav_check import Monitor  # noqa: E402, I100

GOTO_TOL = 0.15
STOP_SPEED = 0.03
WALL_LIMIT = 900.0


def goto_errors(snapshots, labels, stations):
    """Position error at the end of each GOTO: pose when the following step began."""
    out = []
    for i, label in enumerate(labels):
        if label.startswith('GOTO ') and (i + 1) in snapshots:
            x, y, _ = snapshots[i + 1]
            sx, sy, _ = stations[label[5:]]
            out.append((label, math.hypot(x - sx, y - sy)))
    return out


def in_order(indices):
    return all(b >= a for a, b in zip(indices, indices[1:]))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        layout = json.load(f)
    dock_tag = next(t for t in layout['tags'] if t['id'] == 5)

    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    sys.path.insert(0, os.path.join(get_package_prefix('kestrel_mission'), 'lib',
                                    'kestrel_mission'))
    import mission_core as mc  # noqa: E402
    from kestrel_interfaces.action import ExecuteMission
    from kestrel_interfaces.msg import Mission, MissionStep, RobotState
    from kestrel_interfaces.srv import SetMode
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    import yaml

    with open(os.path.join(get_package_share_directory('kestrel_mission'), 'config',
                           'stations.yaml')) as f:
        stations = mc.load_stations(layout, yaml.safe_load(f))

    rclpy.init()
    node = rclpy.create_node('mission_check')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(node)
    modes = []
    node.create_subscription(RobotState, '/kestrel/robot_state',
                             lambda m: modes.append(m.mode), 10)
    client = ActionClient(node, ExecuteMission, '/kestrel/execute_mission')
    set_mode = node.create_client(SetMode, '/kestrel/set_mode')
    if not client.wait_for_server(timeout_sec=120.0) or \
            not set_mode.wait_for_service(timeout_sec=30.0):
        print('mission manager not available')
        print('MISSION CHECK FAIL')
        return 1
    while mon.pose is None:
        rclpy.spin_once(node, timeout_sec=0.2)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def spin_for(sim_s):
        t0 = now()
        while now() - t0 < sim_s:
            rclpy.spin_once(node, timeout_sec=0.05)

    def speed():
        p0, t0 = mon.pose, now()
        spin_for(0.5)
        return math.hypot(mon.pose[0] - p0[0], mon.pose[1] - p0[1]) / max(now() - t0, 1e-3)

    def call_mode(mode):
        fut = set_mode.call_async(SetMode.Request(mode=mode))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        return fut.result()

    def run(text, cancel_after=0.0, estop_after=0.0):
        """Send a mission; return (accepted, result, feedback indices, snapshots, labels)."""
        steps = mc.parse_steps(text)
        goal = ExecuteMission.Goal()
        goal.mission = Mission(id=f'check-{int(time.time())}', name=text,
                               priority=Mission.PRIORITY_NORMAL)
        goal.mission.steps = [MissionStep(type=s['type'], target=s['target'],
                                          expected_class=s['expected_class'],
                                          wait_s=float(s['wait_s'])) for s in steps]
        fb, snaps = [], {}

        def on_fb(msg):
            i = msg.feedback.current_step_index
            if i not in snaps:
                snaps[i] = mon.pose
            fb.append(i)

        fut = client.send_goal_async(goal, feedback_callback=on_fb)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False, None, fb, snaps, [mc.step_label(s) for s in steps]
        res = gh.get_result_async()
        t0, wall0, poked = now(), time.time(), False
        while not res.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.time() - wall0 > WALL_LIMIT:
                print('SIM STALLED: no mission result. MISSION CHECK FAIL', flush=True)
                sys.exit(3)
            if not poked and cancel_after and now() - t0 > cancel_after:
                gh.cancel_goal_async()
                poked = True
            if not poked and estop_after and now() - t0 > estop_after:
                call_mode(mc.MODE_ESTOP)
                poked = True
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.05)
        snaps.setdefault(len(steps), mon.pose)
        return True, res.result().result, fb, snaps, [mc.step_label(s) for s in steps]

    rows = []

    def report(name, ok, detail):
        rows.append((name, ok, detail))
        print(f'[{name}] {"PASS" if ok else "FAIL"}  {detail}', flush=True)

    # 1 typo
    p0 = mon.pose
    acc, r, *_ = run('GOTO A1-N; GOTO Z9-N')
    moved = math.hypot(mon.pose[0] - p0[0], mon.pose[1] - p0[1])
    ok = acc and r and not r.success and 'unknown station "Z9-N"' in r.message and moved < 0.05
    report('typo', ok, f'{r.message if r else "not accepted"}; moved {moved * 100:.1f} cm')

    # 2 full job
    modes.clear()
    job = ('GOTO A1-N; WAIT 2; GOTO inspect_box_4; VERIFY_ITEM box; GOTO B2-S; DOCK dock_A; '
           'UNDOCK')
    acc, r, fb, snaps, labels = run(job)
    errs = goto_errors(snaps, labels, stations)
    dock_i = labels.index('UNDOCK')
    gap = dock_errors(snaps[dock_i], dock_tag) if dock_i in snaps else (math.inf, 0, 0)
    spin_for(1.5)
    saw = {mc.MODE_NAMES[m] for m in modes}
    ok = (acc and r and r.success and r.steps_completed == 7 and in_order(fb)
          and all(e <= GOTO_TOL for _, e in errs) and len(errs) == 3
          and GAP_MIN <= gap[0] <= GAP_MAX
          and {'AUTONOMOUS', 'DOCKING'} <= saw and modes and modes[-1] == mc.MODE_IDLE)
    report('job', ok, f'{r.message if r else "-"} {r.steps_completed if r else 0}/7 in '
           f'{r.total_time_s if r else 0:.0f} s; GOTO errors '
           + ', '.join(f'{lbl[5:]} {e * 100:.1f} cm' for lbl, e in errs)
           + f'; dock gap {gap[0] * 100:.1f} cm lateral {gap[1] * 100:+.1f} cm; '
           f'modes {sorted(saw)}')

    # 3 missing item
    acc, r, *_ = run('GOTO inspect_box_6; VERIFY_ITEM pallet')
    ok = acc and r and not r.success and r.steps_completed == 1 and 'not found' in r.message
    report('missing', ok, r.message if r else 'not accepted')

    # 4 cancel
    acc, r, *_ = run('GOTO D2-S', cancel_after=8.0)
    spin_for(2.0)
    v = speed()
    ok = acc and r and not r.success and r.message == 'canceled' and v < STOP_SPEED
    report('cancel', ok, f'{r.message if r else "not accepted"}; speed after 2 s {v:.3f} m/s')

    # 5 estop
    acc, r, *_ = run('GOTO C1-N', estop_after=8.0)
    spin_for(2.0)
    v = speed()
    refused, *_ = run('WAIT 1')
    cleared = call_mode(mc.MODE_IDLE)
    acc2, r2, *_ = run('WAIT 1')
    ok = (acc and r and not r.success and 'ESTOP' in r.message and v < STOP_SPEED
          and not refused and cleared.success and acc2 and r2.success)
    report('estop', ok, f'{r.message if r else "-"}; speed {v:.3f} m/s; while latched '
           f'{"refused" if not refused else "ACCEPTED"}; after IDLE '
           f'{"completed" if acc2 and r2.success else "failed"}')

    passed = sum(ok for _, ok, _ in rows)
    print(f'\n{passed}/{len(rows)} scenarios passed')
    print('MISSION CHECK PASS' if passed == len(rows) else 'MISSION CHECK FAIL')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if passed == len(rows) else 1


if __name__ == '__main__':
    sys.exit(main())
