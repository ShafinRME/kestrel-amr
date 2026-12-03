#!/usr/bin/env python3
"""
Drive a repeatable mapping tour around a generated warehouse (simulation only).

The route comes from the world's layout JSON: out from the start, a full loop around the rack block
(so SLAM sees the start area again and can close the loop), then down the central aisle.
Steering uses Gazebo ground truth, so every map build drives the same path. This is a test fixture,
not navigation: the robot's own navigation (Nav2) comes on Day 7.

    map_tour.py --layout <world>.layout.json [--speed 0.6]
"""
import argparse
import json
import math
import sys

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def tour_waypoints(layout):
    """Return the waypoint list (world frame) for a layout produced by generate_warehouse.py."""
    racks = layout['racks']
    min_x = min(r['x'] - r['sx'] / 2 for r in racks)
    max_x = max(r['x'] + r['sx'] / 2 for r in racks)
    half_l, half_w = layout['size'][0] / 2, layout['size'][1] / 2
    west = min_x - 1.6
    east = (max_x + half_l) / 2
    side = half_w - 1.1                       # outer corridors, clear of the wall and the pillars
    rows = sorted({r['y'] for r in racks})
    aisles = [(a + b) / 2 for a, b in zip(rows, rows[1:])]
    mid = min(aisles, key=abs) if aisles else 0.0
    sy = layout['spawn']['y']
    # Loop around the block (back to the first corner closes the loop), then the central aisle.
    return [(west, sy), (west, -side), (east, -side), (east, side), (west, side), (west, mid),
            (east, mid)]


class Tour(Node):

    def __init__(self, waypoints, speed):
        super().__init__('map_tour', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.waypoints, self.speed, self.i = waypoints, speed, 0
        self.pose = None
        self.done = False
        self.travelled = 0.0
        self._last = None
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt, qos_profile_sensor_data)
        self.create_timer(0.05, self._tick)

    def _gt(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self._last:
            self.travelled += math.hypot(p.x - self._last[0], p.y - self._last[1])
        self._last = (p.x, p.y)
        self.pose = (p.x, p.y, yaw)

    def _tick(self):
        if self.pose is None or self.done:
            return
        x, y, yaw = self.pose
        tx, ty = self.waypoints[self.i]
        dist = math.hypot(tx - x, ty - y)
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        if dist < 0.15:
            self.get_logger().info(f'waypoint {self.i + 1}/{len(self.waypoints)} '
                                   f'({tx:.1f}, {ty:.1f}) reached')
            self.i += 1
            if self.i == len(self.waypoints):
                self.done = True
        else:
            err = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw),
                             math.cos(math.atan2(ty - y, tx - x) - yaw))
            cmd.twist.angular.z = max(-1.0, min(1.0, 2.0 * err))
            # Turn on the spot first; drive only when roughly facing the target.
            if abs(err) < 0.3:
                cmd.twist.linear.x = min(self.speed, 0.8 * dist) * math.cos(err)
        self.pub.publish(cmd)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--speed', type=float, default=0.6)
    a = ap.parse_args(argv)
    with open(a.layout) as f:
        waypoints = tour_waypoints(json.load(f))
    rclpy.init()
    node = Tour(waypoints, a.speed)
    node.get_logger().info(f'tour of {len(waypoints)} waypoints: {waypoints}')
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.pub.publish(TwistStamped())
    print(f'tour complete: {node.travelled:.1f} m driven')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
