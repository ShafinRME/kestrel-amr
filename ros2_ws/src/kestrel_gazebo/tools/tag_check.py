#!/usr/bin/env python3
"""
Scored check of AprilTag localization (Day 10), against Gazebo ground truth (sim only).

    tag_check.py --layout <world>.layout.json

Needs bringup with the camera on (perception starts with it). The robot drives to viewpoints in
front of the rack-end tags and the dock tag, 1.0 to 2.6 m away (one oblique), stops, and for
COLLECT_S sim seconds compares every /tag_pose with the true pose:
  rate   share of camera frames that produced a tag pose (camera 10 Hz)
  pos    median position error, yaw  median heading error
  amcl   AMCL's error at the same moment, for comparison
Pass per viewpoint: rate >= 0.8, pos <= 5 cm (<= 8 cm beyond 2 m), yaw <= 3 deg. One viewpoint
is beyond the 0.2 m tag's trusted range (2.2 m): there the localizer must publish nothing
(rate < 0.1), because a pose from a ~17 px tag can be off by 20 cm.
"""
import argparse
import json
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_check import angle_diff, make_pose, Monitor, yaw_of  # noqa: E402

COLLECT_S = 3.0
SETTLE_S = 1.0
CAMERA_HZ = 10.0
MIN_RATE = 0.8
MAX_RATE_OUT_OF_RANGE = 0.1
MAX_YAW = math.radians(3.0)

# (name, tag id, robot x, y, yaw, in range). Rack-end tags face -x; the dock tag faces +x.
# Names give the robot-centre distance; the camera is 0.23 m closer.
VIEWPOINTS = [
    ('C1 1.3m', 3, -3.6, 1.6, 0.0, True),
    ('A1 1.7m', 1, -4.1, -4.8, 0.0, True),
    ('D1 2.2m', 4, -4.4, 4.8, 0.0, True),
    ('B1 2.7m far', 2, -5.1, -1.6, 0.0, False),
    ('C1 oblique', 3, -3.8, 0.9, 0.45, True),
    ('dock 1.6m', 0, -9.4, 0.0, math.pi, True),
    ('dock 2.8m', 0, -8.2, 0.0, math.pi, True),
]


def max_pos_err(distance):
    return 0.05 if distance <= 2.0 else 0.08


def score(samples, truth_at, expected):
    """Return (rate, median pos error, median yaw error) of samples [(t, x, y, yaw)]."""
    if not samples:
        return 0.0, math.inf, math.inf
    pos, yaw = [], []
    for t, x, y, th in samples:
        tx, ty, tth = truth_at(t)
        pos.append(math.hypot(x - tx, y - ty))
        yaw.append(abs(angle_diff(th, tth)))
    return len(samples) / expected, statistics.median(pos), statistics.median(yaw)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--leg-timeout', type=float, default=200.0)
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        tags = {t['id']: t for t in json.load(f)['tags']}

    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    import rclpy
    from rclpy.parameter import Parameter

    rclpy.init()
    nav = BasicNavigator('tag_check')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    state = {'collect': False, 'samples': []}

    def on_tag(msg):
        if state['collect']:
            p = msg.pose.pose
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            state['samples'].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

    nav.create_subscription(PoseWithCovarianceStamped, '/tag_pose', on_tag, 10)
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.5)

    def spin_for(sim_s):
        t0 = nav.get_clock().now()
        while (nav.get_clock().now() - t0).nanoseconds * 1e-9 < sim_s:
            rclpy.spin_once(nav, timeout_sec=0.05)

    rows, ok_all = [], True
    for name, tag_id, x, y, yaw, in_range in VIEWPOINTS:
        t0 = nav.get_clock().now()
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            if (nav.get_clock().now() - t0).nanoseconds * 1e-9 > a.leg_timeout:
                nav.cancelTask()
        reached = nav.getResult() == TaskResult.SUCCEEDED
        spin_for(SETTLE_S)
        state['samples'], state['collect'] = [], True
        spin_for(COLLECT_S)
        state['collect'] = False
        truth = mon.pose                     # the robot is standing still while collecting
        tag = tags[tag_id]
        dist = math.hypot(tag['x'] - truth[0], tag['y'] - truth[1])
        rate, pos, yerr = score(state['samples'], lambda t: truth, COLLECT_S * CAMERA_HZ)
        amcl = math.hypot(mon.amcl[0] - truth[0], mon.amcl[1] - truth[1]) if mon.amcl else math.nan
        if in_range:
            ok = reached and rate >= MIN_RATE and pos <= max_pos_err(dist) and yerr <= MAX_YAW
        else:
            ok = reached and rate < MAX_RATE_OUT_OF_RANGE
        ok_all &= ok
        rows.append((name, tag_id, dist, rate, pos, math.degrees(yerr), amcl, reached, ok))
        print(f'[{name}] tag {tag_id} at {dist:.2f} m  rate {rate:.2f}  pos {pos * 100:.1f} cm  '
              f'yaw {math.degrees(yerr):.2f} deg  amcl {amcl * 100:.1f} cm  '
              f'{"PASS" if ok else "FAIL"}', flush=True)

    print('\nviewpoint   tag  dist m  rate  pos cm  yaw deg  amcl cm  reached')
    for name, tid, dist, rate, pos, yerr, amcl, reached, ok in rows:
        print(f'{name:11} {tid:3} {dist:7.2f} {rate:5.2f} {pos * 100:7.1f} {yerr:8.2f} '
              f'{amcl * 100:8.1f}  {"yes" if reached else "NO ":3}  {"PASS" if ok else "FAIL"}')
    print(f'\n{sum(r[-1] for r in rows)}/{len(rows)} viewpoints passed')
    print('TAG CHECK PASS' if ok_all else 'TAG CHECK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
