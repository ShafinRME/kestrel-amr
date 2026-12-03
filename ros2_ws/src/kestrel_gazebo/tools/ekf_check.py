#!/usr/bin/env python3
"""
Score wheel odometry and the EKF against Gazebo ground truth.

Run with the simulation already up. Examples:
    ekf_check.py                     dry floor manoeuvre
    ekf_check.py --scenario wet      aggressive turns, meant to run on the wet-floor patch

It drives a scripted manoeuvre (simulation time), then prints the final heading and position
error of /diff_drive_controller/odom (wheels only) and /odometry/filtered (EKF: wheels + IMU).
Exit code 0 when the EKF heading error is below --max-heading-err degrees.
"""
import argparse
import math
import sys

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

SCENARIOS = {  # (duration s, linear m/s, angular rad/s)
    'dry': [(3.0, 0.4, 0.0), (2.0, 0.2, 0.6), (3.0, 0.4, 0.0), (2.0, 0.0, -1.2), (1.5, 0.0, 0.0)],
    'wet': [(2.0, 0.0, 1.8), (0.5, 0.0, 0.0), (2.0, 0.0, -1.8), (0.5, 0.0, 0.0),
            (1.5, 0.3, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 1.8), (0.5, 0.0, -1.8),
            (1.5, 0.0, 1.8), (1.5, 0.0, 0.0)],
}
SOURCES = {'truth': '/ground_truth/odom', 'wheels': '/diff_drive_controller/odom',
           'ekf': '/odometry/filtered'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Track:
    """Unwrapped heading and the pose at the start, so >180 deg turns are scored correctly."""

    def __init__(self):
        self.pose = None
        self.yaw_total = 0.0
        self._last_yaw = None
        self.start = None

    def update(self, pose):
        yaw = yaw_of(pose.orientation)
        if self._last_yaw is not None:
            self.yaw_total += wrap(yaw - self._last_yaw)
        self._last_yaw = yaw
        self.pose = pose

    def mark_start(self):
        self.start = (self.pose.position.x, self.pose.position.y, self._last_yaw, self.yaw_total)

    def displacement(self):
        """Motion since start, expressed in the start heading frame (comparable across frames)."""
        x0, y0, yaw0, tot0 = self.start
        dx, dy = self.pose.position.x - x0, self.pose.position.y - y0
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        return c * dx - s * dy, s * dx + c * dy, self.yaw_total - tot0


class EkfCheck(Node):

    def __init__(self, phases):
        super().__init__('ekf_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.phases = phases
        self.tracks = {k: Track() for k in SOURCES}
        for key, topic in SOURCES.items():
            qos = qos_profile_sensor_data if key == 'truth' else 10
            self.create_subscription(Odometry, topic,
                                     lambda m, k=key: self.tracks[k].update(m.pose.pose), qos)
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.t0 = None
        self.done = False
        self.create_timer(0.05, self._tick)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0 or any(t.pose is None for t in self.tracks.values()):
            return
        if self.t0 is None:
            self.t0 = now
            for t in self.tracks.values():
                t.mark_start()
        t, elapsed = now - self.t0, 0.0
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        for dur, v, w in self.phases:
            if t < elapsed + dur:
                cmd.twist.linear.x, cmd.twist.angular.z = v, w
                break
            elapsed += dur
        else:
            self.done = True
        self.pub.publish(cmd)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', choices=sorted(SCENARIOS), default='dry')
    ap.add_argument('--max-heading-err', type=float, default=3.0, help='degrees')
    a = ap.parse_args(argv)

    rclpy.init()
    node = EkfCheck(SCENARIOS[a.scenario])
    print(f'scenario "{a.scenario}": waiting for {", ".join(SOURCES.values())} ...')
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.pub.publish(TwistStamped())

    tx, ty, tyaw = node.tracks['truth'].displacement()
    print(f"\n{'':10}{'dx (m)':>9}{'dy (m)':>9}{'turned (deg)':>14}{'pos err (m)':>13}"
          f"{'heading err (deg)':>19}")
    errors = {}
    for key in ('truth', 'wheels', 'ekf'):
        x, y, yaw = node.tracks[key].displacement()
        pos_err, head_err = math.hypot(x - tx, y - ty), math.degrees(yaw - tyaw)
        errors[key] = (pos_err, head_err)
        print(f'{key:10}{x:9.3f}{y:9.3f}{math.degrees(yaw):14.2f}{pos_err:13.3f}{head_err:19.2f}')

    ok = abs(errors['ekf'][1]) < a.max_heading_err
    print(f"\n  [{'PASS' if ok else 'FAIL'}] EKF heading error {errors['ekf'][1]:.2f} deg "
          f"< {a.max_heading_err} deg   (wheels alone: {errors['wheels'][1]:.2f} deg)")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
