#!/usr/bin/env python3
"""
Drive the simulated Kestrel through a fixed manoeuvre and score wheel odometry.

Run with the simulation already up (sim.launch.py):
    python3 drive_check.py

Manoeuvre (simulation time): 4 s straight at 0.3 m/s, 1 s stop, 3 s turn at 0.8 rad/s, stop.
It compares three things: what was commanded, what really happened (Gazebo ground truth)
and what the robot believes (diff_drive_controller odometry). Exit code 0 = pass.
"""
import math
import sys

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

PHASES = [  # (duration s, linear m/s, angular rad/s)
    (4.0, 0.3, 0.0),
    (1.0, 0.0, 0.0),
    (3.0, 0.0, 0.8),
    (1.5, 0.0, 0.0),
]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DriveCheck(Node):

    def __init__(self):
        super().__init__('drive_check',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.gt = self.odom = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self._odom, 10)
        self.marks = {}
        self.t0 = None
        self.done = False
        self.create_timer(0.05, self._tick)

    def _gt(self, msg):
        self.gt = msg.pose.pose

    def _odom(self, msg):
        self.odom = msg.pose.pose

    def _snapshot(self, name):
        self.marks[name] = (self.gt, self.odom)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.gt is None or self.odom is None or now == 0.0:
            return
        if self.t0 is None:
            self.t0 = now
            self._snapshot('start')
        t = now - self.t0
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        elapsed = 0.0
        for i, (dur, v, w) in enumerate(PHASES):
            if t < elapsed + dur:
                cmd.twist.linear.x, cmd.twist.angular.z = v, w
                break
            elapsed += dur
            if f'after_{i}' not in self.marks:
                self._snapshot(f'after_{i}')
        else:
            self.done = True
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = DriveCheck()
    print('waiting for /ground_truth/odom and /diff_drive_controller/odom ...')
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.pub.publish(TwistStamped())

    s_gt, s_od = node.marks['start']
    f_gt, f_od = node.marks['after_1']   # end of the straight + settle
    r_gt, r_od = node.marks['after_3']   # end of the turn + settle

    gt_dist = math.hypot(f_gt.position.x - s_gt.position.x, f_gt.position.y - s_gt.position.y)
    od_dist = math.hypot(f_od.position.x - s_od.position.x, f_od.position.y - s_od.position.y)
    gt_turn = wrap(yaw_of(r_gt.orientation) - yaw_of(f_gt.orientation))
    od_turn = wrap(yaw_of(r_od.orientation) - yaw_of(f_od.orientation))
    expected_dist, expected_turn = 0.3 * 4.0, 0.8 * 3.0

    rows = [
        ('straight distance (m)', expected_dist, gt_dist, od_dist),
        ('turn angle (deg)', math.degrees(expected_turn), math.degrees(gt_turn),
         math.degrees(od_turn)),
    ]
    print(f"\n{'':24}{'commanded':>11}{'truth':>9}{'odom':>9}{'odom err':>10}")
    for name, cmd, gt, od in rows:
        print(f'{name:24}{cmd:11.3f}{gt:9.3f}{od:9.3f}{od - gt:10.3f}')

    checks = {
        'robot moved ~commanded distance (within 10%)':
            abs(gt_dist - expected_dist) < 0.1 * expected_dist,
        'robot turned ~commanded angle (within 10%)':
            abs(gt_turn - expected_turn) < 0.1 * expected_turn,
        'odometry distance error < 3 cm': abs(od_dist - gt_dist) < 0.03,
        'odometry heading error < 3 deg': abs(math.degrees(od_turn - gt_turn)) < 3.0,
    }
    print()
    for name, ok in checks.items():
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(checks.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
