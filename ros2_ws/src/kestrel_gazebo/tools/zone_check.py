#!/usr/bin/env python3
"""
Scored check of the keepout and speed zones (Day 9), against Gazebo ground truth (sim only).

    zone_check.py --layout <world>.layout.json [--zones zones.yaml]

Legs (needs bringup with zones:=true, the default):
  detour    spawn -> just behind the spill: must succeed with the robot's body never touching the
            spill rectangle; reports the detour (path driven vs straight line)
  refuse    goal in the middle of the spill: Nav2 must not succeed and the robot must not enter
  aisle     -> pick station A1-N through a 60 % picking aisle: top speed inside <= limit, and above
            0.40 m/s outside (the limit must be local to the zone, not global)
  dock      -> in front of the dock through the 40 % dock zone: top speed inside <= limit
Speeds come from ground truth; the first 0.3 m after entering a zone is ignored (the velocity
smoother needs a moment to decelerate). Exit code 0 when every leg passes.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_check import HALF_L, HALF_W, make_pose, Monitor  # noqa: E402

CRUISE = 0.5               # FollowPath.desired_linear_vel
SPEED_TOL = 1.10           # allow 10 % over the limit (smoother lag, measurement noise)
MIN_FREE_SPEED = 0.40      # outside zones the robot must get near cruise speed
SETTLE_DIST = 0.3          # m inside a zone before its limit is enforced


def rect_distance(x, y, rect):
    x0, y0, x1, y1 = rect
    return math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))


def body_distance(pose, rect, step=0.02):
    """Smallest distance from the robot outline (pose x, y, yaw) to a rectangle; 0 = touching."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(HALF_L, HALF_W), (HALF_L, -HALF_W), (-HALF_L, -HALF_W), (-HALF_L, HALF_W)]
    best = math.inf
    for k in range(4):
        (ax, ay), (bx, by) = corners[k], corners[(k + 1) % 4]
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for t in range(n + 1):
            px, py = ax + (bx - ax) * t / n, ay + (by - ay) * t / n
            best = min(best, rect_distance(x + c * px - s * py, y + s * px + c * py, rect))
    if rect_distance(x, y, rect) == 0.0:
        return 0.0          # centre inside (outline may surround a small rectangle)
    return best


def zone_at(x, y, zones):
    """(name, percent) of the slowest speed zone containing (x, y), or None."""
    hits = [(z['percent'], z['name']) for z in zones
            if z['rect'][0] <= x <= z['rect'][2] and z['rect'][1] <= y <= z['rect'][3]]
    if not hits:
        return None
    pct, name = min(hits)
    return name, pct


class SpeedLog:
    """Top true speed inside each zone (after SETTLE_DIST) and outside all zones."""

    def __init__(self, zones):
        self.zones, self.inside, self.outside = zones, {}, 0.0
        self.current, self.dist_in = None, 0.0
        self.last = None

    def add(self, x, y, speed):
        z = zone_at(x, y, self.zones)
        step = math.hypot(x - self.last[0], y - self.last[1]) if self.last else 0.0
        self.last = (x, y)
        if z is None:
            self.current, self.dist_in = None, 0.0
            self.outside = max(self.outside, speed)
            return
        if z != self.current:
            self.current, self.dist_in = z, 0.0     # just entered: start counting from here
        else:
            self.dist_in += step
        if self.dist_in > SETTLE_DIST + 1e-9:
            self.inside[z] = max(self.inside.get(z, 0.0), speed)


def load_zones(zones_path, layout):
    import yaml
    with open(zones_path) as f:
        cfg = yaml.safe_load(f)
    keep = []
    for z in cfg.get('keepout', []):
        r = layout[z['from_layout']] if 'from_layout' in z else None
        rect = ((r['x'] - r['sx'] / 2, r['y'] - r['sy'] / 2, r['x'] + r['sx'] / 2,
                 r['y'] + r['sy'] / 2) if r else tuple(z['rect']))
        keep.append({'name': z['name'], 'rect': rect})
    speed = [{'name': z['name'], 'percent': int(z['percent']),
              'rect': (min(z['rect'][0], z['rect'][2]), min(z['rect'][1], z['rect'][3]),
                       max(z['rect'][0], z['rect'][2]), max(z['rect'][1], z['rect'][3]))}
             for z in cfg.get('speed', [])]
    return keep, speed


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--zones', default='')
    ap.add_argument('--leg-wall-timeout', type=float, default=600.0,
                    help='real seconds per leg: beyond this the simulation has stalled')
    ap.add_argument('--leg-timeout', type=float, default=200.0, help='sim seconds per leg')
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        layout = json.load(f)
    if not a.zones:
        from ament_index_python.packages import get_package_share_directory
        a.zones = os.path.join(get_package_share_directory('kestrel_navigation'), 'config',
                               'zones.yaml')
    keepouts, speed_zones = load_zones(a.zones, layout)
    spill = keepouts[0]['rect']
    sx, sy = (spill[0] + spill[2]) / 2, (spill[1] + spill[3]) / 2
    a1n = next(s for s in layout['stations'] if s['id'] == 'A1-N')
    dock = layout['dock']
    legs = [('detour', sx, spill[1] - 0.95, 0.0, True),
            ('refuse', sx, sy, 0.0, False),
            ('aisle', a1n['x'], a1n['y'], a1n['yaw'], True),
            ('dock', dock['x'] + 0.6, dock['y'], dock['yaw'], True)]

    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    nav = BasicNavigator('zone_check')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    mon = Monitor(nav)
    state = {'clear': math.inf, 'log': None}

    def on_truth(msg):
        p, t = msg.pose.pose, msg.twist.twist
        x, y = p.position.x, p.position.y
        yaw = math.atan2(2 * (p.orientation.w * p.orientation.z), 1 - 2 * p.orientation.z ** 2)
        state['clear'] = min(state['clear'], body_distance((x, y, yaw), spill))
        if state['log']:
            state['log'].add(x, y, math.hypot(t.linear.x, t.linear.y))

    nav.create_subscription(Odometry, '/ground_truth/odom', on_truth, qos_profile_sensor_data)
    nav.waitUntilNav2Active(localizer='robot_localization')
    while mon.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.5)

    ok_all, rows = True, []
    for name, gx, gy, gyaw, should_succeed in legs:
        mon.reset_leg()
        state['clear'], state['log'] = math.inf, SpeedLog(speed_zones)
        start = mon.pose
        t0, wall0 = nav.get_clock().now(), time.time()
        nav.goToPose(make_pose(nav, gx, gy, gyaw))
        timed_out = False
        while not nav.isTaskComplete():
            if time.time() - wall0 > a.leg_wall_timeout:
                # Sim time stopped (Gazebo stalled): cancelling would wait on the frozen clock too.
                print(f'[{name}] SIM STALLED: no result after {a.leg_wall_timeout:.0f} s real '
                      'time. ZONE CHECK FAIL', flush=True)
                return 3
            if (nav.get_clock().now() - t0).nanoseconds * 1e-9 > a.leg_timeout:
                nav.cancelTask()
                timed_out = True
        result = nav.getResult()
        for _ in range(10):
            rclpy.spin_once(nav, timeout_sec=0.1)
        res = 'TIMEOUT' if timed_out else {TaskResult.SUCCEEDED: 'SUCCEEDED',
                                           TaskResult.CANCELED: 'CANCELED',
                                           TaskResult.FAILED: 'FAILED'}.get(result, str(result))
        log, clear = state['log'], state['clear']
        notes, ok = [], clear > 0.0 and not mon.contact
        notes.append(f'closest to spill {clear:.2f} m')
        if should_succeed:
            ok &= res == 'SUCCEEDED' and math.hypot(gx - mon.pose[0], gy - mon.pose[1]) <= 0.15
        else:
            ok &= res != 'SUCCEEDED'
        if name == 'detour':
            straight = math.hypot(gx - start[0], gy - start[1])
            notes.append(f'drove {mon.travelled:.1f} m vs {straight:.1f} m straight')
        for (zname, pct), top in sorted(log.inside.items()):
            limit = CRUISE * pct / 100.0
            good = top <= limit * SPEED_TOL
            ok &= good
            notes.append(f'{zname} top {top:.2f} m/s (limit {limit:.2f})')
        if name == 'aisle':
            ok &= log.outside >= MIN_FREE_SPEED and bool(log.inside)
            notes.append(f'outside zones top {log.outside:.2f} m/s')
        if name == 'dock':
            ok &= bool(log.inside)
        ok_all &= ok
        sim_s = (nav.get_clock().now() - t0).nanoseconds * 1e-9
        rows.append((name, res, sim_s, ok, notes))
        print(f'[{name}] {res}  {sim_s:.1f} s sim  {time.time() - wall0:.0f} s wall  '
              f'{"; ".join(notes)}  {"PASS" if ok else "FAIL"}', flush=True)

    print('\nleg      result      sim s  checks')
    for name, res, sim_s, ok, notes in rows:
        print(f'{name:8} {res:10} {sim_s:6.1f}  {"PASS" if ok else "FAIL"}  {"; ".join(notes)}')
    print(f'\n{sum(r[3] for r in rows)}/{len(rows)} legs passed')
    print('ZONE CHECK PASS' if ok_all else 'ZONE CHECK FAIL')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
