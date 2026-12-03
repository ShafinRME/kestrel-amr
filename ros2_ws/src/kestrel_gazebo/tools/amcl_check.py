#!/usr/bin/env python3
"""
Score AMCL against Gazebo ground truth (the saved map is aligned with the world frame).

    amcl_check.py                 drive a loop from the start; report position RMSE, max, heading
    amcl_check.py --global        first scatter particles over the whole map (kidnapped robot),
                                  rotate in place and report whether and when AMCL converges

Exit code 0 when RMSE < --max-rmse (default 0.05 m, the project target) and, with --global,
when AMCL converged within 0.3 m.
"""
import argparse
import bisect
from collections import deque
import math
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Empty

LOOP = [(4.0, 0.5, 0.0), (2.6, 0.0, 0.6), (4.0, 0.5, 0.0), (2.6, 0.0, 0.6),
        (4.0, 0.5, 0.0), (2.6, 0.0, 0.6), (4.0, 0.5, 0.0), (2.6, 0.0, 0.6), (1.0, 0.0, 0.0)]
SPIN = [(12.0, 0.0, 0.6), (1.0, 0.0, 0.0)]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class AmclCheck(Node):

    def __init__(self):
        super().__init__('amcl_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = None
        self.history = deque(maxlen=2000)   # (stamp, x, y, yaw) ground truth, 20 s at 100 Hz
        self.samples = []          # (t, position error, heading error deg)
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl, 10)
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.reinit = self.create_client(Empty, '/reinitialize_global_localization')

    def _gt(self, msg):
        self.truth = msg.pose.pose
        p = msg.pose.pose
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.history.append((st, p.position.x, p.position.y, yaw_of(p.orientation)))

    def truth_at(self, stamp):
        """Ground truth interpolated at a timestamp: AMCL's pose describes the scan time."""
        h = self.history
        i = bisect.bisect_left([s[0] for s in h], stamp)
        if i == 0 or i >= len(h):
            return None
        (t0, x0, y0, a0), (t1, x1, y1, a1) = h[i - 1], h[i]
        k = (stamp - t0) / (t1 - t0) if t1 > t0 else 0.0
        da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        return x0 + k * (x1 - x0), y0 + k * (y1 - y0), a0 + k * da

    def _amcl(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = self.truth_at(stamp)
        if t is None:
            return
        p = msg.pose.pose
        err = math.hypot(p.position.x - t[0], p.position.y - t[1])
        dh = yaw_of(p.orientation) - t[2]
        dh = math.degrees(math.atan2(math.sin(dh), math.cos(dh)))
        self.samples.append((self.now(), err, dh))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drive(self, phases):
        while self.now() == 0.0 or self.truth is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        t0 = self.now()
        for dur, v, w in phases:
            while self.now() - t0 < dur:
                cmd = TwistStamped()
                cmd.header.stamp = self.get_clock().now().to_msg()
                cmd.twist.linear.x, cmd.twist.angular.z = v, w
                self.pub.publish(cmd)
                rclpy.spin_once(self, timeout_sec=0.05)
            t0 += dur
        self.pub.publish(TwistStamped())


def report(samples, label):
    if not samples:
        print(f'  {label}: no /amcl_pose samples')
        return None
    errs = [e for _, e, _ in samples]
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    head = max(abs(h) for _, _, h in samples)
    print(f'  {label}: {len(samples)} AMCL updates, position RMSE {rmse:.3f} m, '
          f'max {max(errs):.3f} m, max heading error {head:.2f} deg')
    return rmse


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--global', dest='glob', action='store_true')
    ap.add_argument('--max-rmse', type=float, default=0.05)
    a = ap.parse_args(argv)
    rclpy.init()
    node = AmclCheck()
    ok = True
    if a.glob:
        if not node.reinit.wait_for_service(timeout_sec=10.0):
            print('reinitialize_global_localization service missing')
            return 1
        rclpy.spin_until_future_complete(node, node.reinit.call_async(Empty.Request()))
        print('particles scattered over the whole map; rotating in place to gather evidence')
        node.samples.clear()
        t_start = time.time()
        node.drive(SPIN)
        converged = [s for s in node.samples if s[1] < 0.3]
        if converged and node.samples[-1][1] < 0.3:
            t0 = node.samples[0][0]
            print(f'  global localization CONVERGED after {converged[0][0] - t0:.1f} s sim '
                  f'(final error {node.samples[-1][1]:.3f} m, {time.time() - t_start:.0f} s wall)')
        else:
            last = node.samples[-1][1] if node.samples else float('nan')
            print(f'  global localization did NOT converge (final error {last:.2f} m)')
            ok = False
    node.samples.clear()
    print('driving a 2 x 2 m loop ...')
    node.drive(LOOP)
    time.sleep(0.5)
    rclpy.spin_once(node, timeout_sec=0.2)
    rmse = report(node.samples, 'tracking')
    ok = ok and rmse is not None and rmse < a.max_rmse
    print(f"\n  [{'PASS' if ok else 'FAIL'}] AMCL position RMSE < {a.max_rmse} m"
          + (' and global localization converged' if a.glob else ''))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
