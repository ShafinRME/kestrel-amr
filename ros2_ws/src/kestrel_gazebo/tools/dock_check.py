#!/usr/bin/env python3
"""
Scored check of precise docking (Day 11), against Gazebo ground truth (sim only).

    dock_check.py --layout <world>.layout.json

Needs bringup with the camera on (perception + dock_server start with it). Trials start from
different poses; each sends /kestrel/dock, measures the true docked pose against the dock face,
then undocks:
  gap      robot front (camera housing, 0.25 m ahead of centre) to the dock face: target 1.5 cm
  lateral  sideways offset from the dock's centre line
  yaw      heading error relative to facing the dock squarely
Pass per trial: docked, 0.3 cm <= gap <= 3 cm (touching nothing), |lateral| <= 1.5 cm,
|yaw| <= 2 deg, and undocked >= 0.4 m.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_check import angle_diff, make_pose, Monitor  # noqa: E402

FRONT = 0.25
GAP_MIN, GAP_MAX = 0.003, 0.03
MAX_LATERAL = 0.015
MAX_YAW = math.radians(2.0)
DOCK_TAG_ID = 5
# Start poses (x, y, yaw): straight-on, from the north-east, from the south-east.
STARTS = [('spawn', -8.0, 0.0, 0.0), ('north-east', -6.5, 2.5, 1.0),
          ('south-east', -7.0, -1.5, -0.5)]


def dock_errors(pose, tag):
    """(gap, lateral, yaw error) of a robot pose (x, y, yaw) against a dock-face tag."""
    nx, ny = math.cos(tag['yaw']), math.sin(tag['yaw'])
    x, y, yaw = pose
    fx, fy = x + FRONT * math.cos(yaw), y + FRONT * math.sin(yaw)
    gap = (fx - tag['x']) * nx + (fy - tag['y']) * ny
    lateral = -(x - tag['x']) * ny + (y - tag['y']) * nx
    return gap, lateral, angle_diff(yaw, tag['yaw'] + math.pi)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--starts', nargs='+', default=[s[0] for s in STARTS],
                    help='subset / repeats of the start names')
    a = ap.parse_args(argv)
    by_name = {s[0]: s for s in STARTS}
    with open(a.layout) as f:
        tag = next(t for t in json.load(f)['tags'] if t['id'] == DOCK_TAG_ID)

    from kestrel_interfaces.action import Dock
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter

    rclpy.init()
    nav = BasicNavigator('dock_check')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    dock = ActionClient(nav, Dock, '/kestrel/dock')
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.5)
    if not dock.wait_for_server(timeout_sec=60.0):
        print('dock_server not available (is the camera on?)')
        print('DOCK CHECK FAIL')
        return 1

    def call(undock):
        goal = Dock.Goal()
        goal.undock = undock
        fut = dock.send_goal_async(goal)
        rclpy.spin_until_future_complete(nav, fut)
        res = fut.result().get_result_async()
        rclpy.spin_until_future_complete(nav, res, timeout_sec=600.0)
        for _ in range(10):
            rclpy.spin_once(nav, timeout_sec=0.1)
        return res.result().result if res.done() else None

    rows, ok_all = [], True
    for name, x, y, yaw in (by_name[n] for n in a.starts):
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            pass
        start_ok = nav.getResult() == TaskResult.SUCCEEDED
        t0 = nav.get_clock().now()
        result = call(False)
        dock_s = (nav.get_clock().now() - t0).nanoseconds * 1e-9
        docked_ok = bool(result and result.success)
        gap, lat, yerr = dock_errors(mon.pose, tag)
        before = mon.pose
        undock = call(True)
        backed = math.hypot(mon.pose[0] - before[0], mon.pose[1] - before[1])
        ok = (start_ok and docked_ok and GAP_MIN <= gap <= GAP_MAX and abs(lat) <= MAX_LATERAL
              and abs(yerr) <= MAX_YAW and bool(undock and undock.success) and backed >= 0.4)
        ok_all &= ok
        msg = result.message if result else 'no result'
        rows.append((name, msg, dock_s, gap, lat, math.degrees(yerr), backed, ok))
        print(f'[{name}] {msg}  {dock_s:.1f} s sim  gap {gap * 100:.1f} cm  '
              f'lateral {lat * 100:+.1f} cm  yaw {math.degrees(yerr):+.2f} deg  '
              f'undocked {backed:.2f} m  {"PASS" if ok else "FAIL"}', flush=True)

    print('\nstart       result    dock s  gap cm  lateral cm  yaw deg  undock m')
    for name, msg, s, gap, lat, yd, back, ok in rows:
        print(f'{name:11} {msg[:8]:8} {s:7.1f} {gap * 100:7.1f} {lat * 100:+11.1f} {yd:+8.2f} '
              f'{back:9.2f}  {"PASS" if ok else "FAIL"}')
    print(f'\n{sum(r[-1] for r in rows)}/{len(rows)} trials passed')
    print('DOCK CHECK PASS' if ok_all else 'DOCK CHECK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
