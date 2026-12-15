#!/usr/bin/env python3
"""
Nav2 mission check: drive to 5 pick stations on 5 different racks and score every leg (sim only).

    nav_check.py --layout <world>.layout.json [--stations A1-N B2-S D2-S C1-N B1-N] [--dock]

Goals come from the layout JSON (the saved map frame equals the Gazebo world frame). Each leg is
scored against Gazebo ground truth, not against AMCL, so a localization error counts as a miss:
  result      Nav2 says SUCCEEDED
  pos / yaw   true distance and heading error at the station (target 0.15 m / 12 deg)
  loc         AMCL's own error at the station (truth vs /amcl_pose): separates localization error
              from control error. Informational, not a pass criterion.
  contact     any LiDAR return inside the robot's own outline (+2 cm): the robot touched something
              (the LiDAR's 0.12 m minimum range hides the front 5 cm; 'closest' shows the margin)
Exit code 0 when every leg passes.
"""
import argparse
import json
import math
import sys
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DEFAULT_STATIONS = ['A1-N', 'B2-S', 'D2-S', 'C1-N', 'B1-N']   # five different racks
LIDAR_X = 0.155            # lidar_link in base_footprint (urdf: base_length / 2 - 0.07)
HALF_L, HALF_W = 0.225, 0.22   # chassis half length, half width incl. wheels
CONTACT_MARGIN = 0.02
MAX_POS_ERR, MAX_YAW_ERR = 0.15, math.radians(12)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def scan_contact(ranges, angle_min, angle_inc, margin=CONTACT_MARGIN):
    """Return True when any return lies inside the robot outline grown by margin."""
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = angle_min + i * angle_inc
        x, y = LIDAR_X + r * math.cos(a), r * math.sin(a)
        if abs(x) <= HALF_L + margin and abs(y) <= HALF_W + margin:
            return True
    return False


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Monitor:
    """Ground truth pose, distance driven and LiDAR contact flag, fed by the navigator's node."""

    def __init__(self, node):
        self.pose, self.last, self.travelled, self.contact, self.min_range = None, None, 0.0, \
            False, math.inf
        self.amcl = None
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl, 10)
        node.create_subscription(Odometry, '/ground_truth/odom', self._gt,
                                 qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)

    def _gt(self, msg):
        p = msg.pose.pose
        if self.last:
            self.travelled += math.hypot(p.position.x - self.last[0], p.position.y - self.last[1])
        self.last = (p.position.x, p.position.y)
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _amcl(self, msg):
        p = msg.pose.pose
        self.amcl = (p.position.x, p.position.y)

    def _scan(self, msg):
        finite = [r for r in msg.ranges if math.isfinite(r)]
        if finite:
            self.min_range = min(self.min_range, min(finite))
        if scan_contact(msg.ranges, msg.angle_min, msg.angle_increment):
            self.contact = True

    def reset_leg(self):
        self.travelled, self.contact, self.min_range = 0.0, False, math.inf


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--stations', nargs='+', default=DEFAULT_STATIONS)
    ap.add_argument('--dock', action='store_true', help='finish with a leg back to the dock')
    ap.add_argument('--leg-wall-timeout', type=float, default=600.0,
                    help='real seconds per leg: beyond this the simulation has stalled')
    ap.add_argument('--leg-timeout', type=float, default=240.0, help='sim seconds per leg')
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        layout = json.load(f)
    by_id = {s['id']: s for s in layout['stations']}
    goals = [(s, by_id[s]['x'], by_id[s]['y'], by_id[s]['yaw']) for s in a.stations]
    if a.dock:
        d = layout['dock']
        # Stop 0.6 m in front of the dock, facing it (the docking manoeuvre itself is later work).
        goals.append(('dock', d['x'] + 0.6, d['y'], d['yaw']))

    # Imported here so the scoring helpers above can be unit-tested without Nav2 installed (CI).
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

    rclpy.init()
    nav = BasicNavigator('nav_check')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    # 'robot_localization' skips BasicNavigator's own initial-pose step, which would publish a
    # pose at (0, 0): AMCL is already initialised at the spawn point by localization.launch.py.
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.5)

    rows, ok_all = [], True
    for name, gx, gy, gyaw in goals:
        mon.reset_leg()
        t0 = nav.get_clock().now()
        wall0 = time.time()
        nav.goToPose(make_pose(nav, gx, gy, gyaw))
        timed_out = False
        while not nav.isTaskComplete():
            if time.time() - wall0 > a.leg_wall_timeout:
                # Sim time stopped (Gazebo stalled): cancelling would wait on the frozen clock too.
                print(f'[{name}] SIM STALLED: no result after {a.leg_wall_timeout:.0f} s real '
                      'time. NAV CHECK FAIL', flush=True)
                return 3
            if (nav.get_clock().now() - t0).nanoseconds * 1e-9 > a.leg_timeout:
                nav.cancelTask()
                timed_out = True
        result = nav.getResult()
        for _ in range(10):                 # let the robot settle, collect the final pose
            rclpy.spin_once(nav, timeout_sec=0.1)
        sim_s = (nav.get_clock().now() - t0).nanoseconds * 1e-9
        x, y, yaw = mon.pose
        pos_err = math.hypot(gx - x, gy - y)
        yaw_err = abs(angle_diff(gyaw, yaw))
        loc_err = math.hypot(mon.amcl[0] - x, mon.amcl[1] - y) if mon.amcl else math.nan
        res = 'TIMEOUT' if timed_out else {TaskResult.SUCCEEDED: 'SUCCEEDED',
                                           TaskResult.CANCELED: 'CANCELED',
                                           TaskResult.FAILED: 'FAILED'}.get(result, str(result))
        ok = (res == 'SUCCEEDED' and pos_err <= MAX_POS_ERR and yaw_err <= MAX_YAW_ERR
              and not mon.contact)
        ok_all &= ok
        rows.append((name, res, sim_s, time.time() - wall0, mon.travelled, pos_err,
                     math.degrees(yaw_err), loc_err, mon.min_range, mon.contact, ok))
        print(f'[{name}] {res}  {sim_s:.1f} s sim  {mon.travelled:.1f} m  pos {pos_err:.3f} m  '
              f'yaw {math.degrees(yaw_err):.1f} deg  loc {loc_err:.3f} m  '
              f'closest {mon.min_range:.2f} m  {"PASS" if ok else "FAIL"}', flush=True)

    print('\nleg       result      sim s  wall s  dist m  pos m  yaw deg  loc m  '
          'closest m  contact')
    for name, res, sim_s, wall_s, dist, pe, ye, le, mr, ct, ok in rows:
        print(f'{name:9} {res:10} {sim_s:6.1f} {wall_s:7.1f} {dist:7.1f} {pe:6.3f} {ye:8.1f} '
              f'{le:6.3f} {mr:10.2f}  {"YES" if ct else "no":7} {"PASS" if ok else "FAIL"}')
    total = sum(r[4] for r in rows)
    n_ok = sum(r[-1] for r in rows)
    print(f'\n{n_ok}/{len(rows)} legs passed, {total:.1f} m driven, '
          f'{sum(r[2] for r in rows):.0f} s sim time')
    print('NAV CHECK PASS' if ok_all else 'NAV CHECK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
