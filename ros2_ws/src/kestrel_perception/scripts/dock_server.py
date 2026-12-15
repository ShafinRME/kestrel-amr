#!/usr/bin/env python3
"""
Precise docking on the charger's AprilTag: action server /kestrel/dock (kestrel_interfaces/Dock).

    ros2 run kestrel_perception dock_server.py
    ros2 action send_goal /kestrel/dock kestrel_interfaces/action/Dock "{undock: false}"

Docking, in phases (feedback `phase`):
  STAGING      Nav2 NavigateToPose to a staging pose ~1.2 m in front of the dock (from the layout)
  SEARCHING    wait for the dock-face tag (id 5) in the camera
  APPROACHING  visual servo to the pre-dock pose (0.35 m out): every detection gives the tag in the
               odom frame (TF odom -> tag at the image stamp); a go-to-pose controller drives the
               odom pose there at 20 Hz, so control stays smooth between 10 Hz camera frames
  FINAL        drive the last 0.35 m straight on odometry, holding the tag's heading: the camera
               is on the robot's front face and cannot focus on a tag closer than ~0.1 m
Undocking: back straight out 0.5 m on odometry.

Safety: Nav2 and its collision monitor are idle during the servo (this node drives
/diff_drive_controller/cmd_vel directly, because docking means getting closer to the dock than the
collision monitor's stop box allows), so the node checks the LiDAR itself: anything in the approach
corridor clearly nearer than the dock face aborts the dock.

Go-to-pose law (Siegwart & Nourbakhsh, polar coordinates): rho = distance to the target,
alpha = bearing of the target, beta = target heading - robot heading - alpha;
v = k_rho * rho, w = k_alpha * alpha + k_beta * beta, stable for k_rho > 0, k_beta < 0,
k_alpha > k_rho. It arrives at a position *and* a heading, which a pure pursuit cannot.
Its singularity: as rho -> 0 the bearing alpha is undefined, and a few mm of tag noise swing it by
tens of degrees (the first version spun in place 1 cm from the target and lost the tag). So within
`arrive_dist` the law stops translating and only turns to the final heading.
"""
import json
import math
import os
import sys

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def dock_poses(tag, front, gap, pre_dist, staging_dist):
    """Map-frame (x, y, yaw) of the docked, pre-dock and staging poses for a dock-face tag."""
    nx, ny = math.cos(tag['yaw']), math.sin(tag['yaw'])
    yaw = wrap(tag['yaw'] + math.pi)               # facing the tag

    def at(d):
        return (tag['x'] + nx * d, tag['y'] + ny * d, yaw)

    docked = front + gap
    return at(docked), at(docked + pre_dist), at(docked + staging_dist)


def target_from_tag(t_frame_tag, standoff):
    """(x, y, yaw) in the tag's parent frame: `standoff` m out along the tag normal, facing it."""
    n = t_frame_tag[:2, 2]                          # tag z axis = outward normal
    n = n / max(np.linalg.norm(n), 1e-9)
    c = t_frame_tag[:2, 3]
    return (c[0] + n[0] * standoff, c[1] + n[1] * standoff, math.atan2(-n[1], -n[0]))


def relative(robot, target):
    """Target pose (x, y, yaw) expressed in the robot frame."""
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - robot[2])


def goto_pose(dx, dy, dyaw, k_rho=0.6, k_alpha=1.8, k_beta=-0.7, v_max=0.15, w_max=0.6,
              turn_first=1.0, arrive_dist=0.02, k_align=1.5):
    """(v, w) driving the robot to a target given in its own frame (polar go-to-pose law)."""
    rho = math.hypot(dx, dy)
    if rho < arrive_dist:                           # bearing is noise here: just align heading
        return 0.0, max(-w_max, min(w_max, k_align * dyaw))
    alpha = math.atan2(dy, dx) if rho > 1e-6 else 0.0
    if abs(alpha) > turn_first:                     # target well to the side or behind: turn first
        return 0.0, max(-w_max, min(w_max, k_alpha * alpha))
    beta = wrap(dyaw - alpha)
    v = min(v_max, k_rho * rho)
    w = max(-w_max, min(w_max, k_alpha * alpha + k_beta * beta))
    return v, w


def corridor_clearance(ranges, angle_min, angle_inc, half_angle):
    """Smallest finite LiDAR range within +-half_angle of straight ahead."""
    best = math.inf
    for i, r in enumerate(ranges):
        a = wrap(angle_min + i * angle_inc)
        if abs(a) <= half_angle and math.isfinite(r):
            best = min(best, r)
    return best


def main():
    import threading

    from geometry_msgs.msg import PoseStamped, TwistStamped
    from kestrel_interfaces.action import Dock
    from nav2_msgs.action import NavigateToPose
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener
    from apriltag_msgs.msg import AprilTagDetectionArray

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from tag_localizer import transform  # noqa: E402

    class DockServer(Node):
        def __init__(self):
            super().__init__('dock_server')
            default_layout = ''
            try:
                from ament_index_python.packages import get_package_share_directory
                default_layout = os.path.join(get_package_share_directory('kestrel_gazebo'),
                                              'worlds', 'kestrel_warehouse.layout.json')
            except Exception:  # noqa: BLE001
                pass
            p = {'layout': default_layout, 'dock_tag_id': 5, 'front': 0.25, 'gap': 0.015,
                 'pre_dock': 0.35, 'staging': 1.2, 'v_max': 0.15, 'final_speed': 0.06,
                 'arrive_dist': 0.02, 'yaw_tolerance': 0.02, 'approach_timeout': 60.0,
                 'lidar_x': 0.155, 'corridor_half_angle': 0.35, 'obstacle_margin': 0.15}
            for k, v in p.items():
                self.declare_parameter(k, v)
            self.cfg = {k: self.get_parameter(k).value for k in p}
            with open(self.cfg['layout']) as f:
                tags = {t['id']: t for t in json.load(f)['tags']}
            self.tag = tags[self.cfg['dock_tag_id']]
            self.docked, self.predock, self.staging = dock_poses(
                self.tag, self.cfg['front'], self.cfg['gap'], self.cfg['pre_dock'],
                self.cfg['staging'])
            self.group = ReentrantCallbackGroup()
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
            self.lock = threading.Lock()
            self.tag_odom = None          # (stamp, 4x4 T_odom_tag) of the latest detection
            self.pending = []
            self.clearance = math.inf
            self.create_subscription(AprilTagDetectionArray, 'detections', self.pending.append,
                                     qos_profile_sensor_data, callback_group=self.group)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data,
                                     callback_group=self.group)
            self.create_timer(0.02, self.process_detections, callback_group=self.group)
            self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                    callback_group=self.group)
            self.server = ActionServer(
                self, Dock, '/kestrel/dock', self.execute, callback_group=self.group,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT)
            self.PoseStamped, self.Dock, self.NavigateToPose = PoseStamped, Dock, NavigateToPose
            self.TwistStamped, self.Time, self.Duration = TwistStamped, Time, Duration
            self.TransformException = TransformException
            self.get_logger().info(
                f'dock tag {self.cfg["dock_tag_id"]}: docked at ({self.docked[0]:.3f}, '
                f'{self.docked[1]:.3f}), staging ({self.staging[0]:.2f}, {self.staging[1]:.2f})')

        # ---------- inputs ----------
        def process_detections(self):
            keep = []
            for msg in self.pending:
                stamp = Time.from_msg(msg.header.stamp)
                if not any(d.id == self.cfg['dock_tag_id'] for d in msg.detections):
                    continue
                frame = f'tag_{self.cfg["dock_tag_id"]}'
                if self.tf.can_transform('odom', frame, stamp):
                    tr = self.tf.lookup_transform('odom', frame, stamp).transform
                    t = transform([tr.translation.x, tr.translation.y, tr.translation.z],
                                  [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
                    with self.lock:
                        self.tag_odom = (stamp, t)
                elif (self.get_clock().now() - stamp).nanoseconds < 5e8:
                    keep.append(msg)
            self.pending[:] = keep

        def on_scan(self, msg):
            self.clearance = corridor_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                                self.cfg['corridor_half_angle'])

        def robot_odom(self):
            tr = self.tf.lookup_transform('odom', 'base_footprint', Time()).transform
            q = tr.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return tr.translation.x, tr.translation.y, yaw

        def fresh_tag(self, max_age=0.6):
            with self.lock:
                if self.tag_odom is None:
                    return None
                stamp, t = self.tag_odom
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            return t if age <= max_age else None

        # ---------- outputs ----------
        def drive(self, v, w):
            m = self.TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
            self.cmd.publish(m)

        def wait(self, seconds):
            self.get_clock().sleep_for(self.Duration(seconds=seconds))

        def feedback(self, handle, phase, dist):
            fb = self.Dock.Feedback()
            fb.phase, fb.distance_to_dock_m = phase, float(dist)
            handle.publish_feedback(fb)

        def finish(self, handle, ok, msg, t0, lat=0.0, yaw=0.0):
            self.drive(0.0, 0.0)
            res = self.Dock.Result()
            res.success, res.message = ok, msg
            res.lateral_error_m, res.yaw_error_rad = float(lat), float(yaw)
            res.total_time_s = (self.get_clock().now() - t0).nanoseconds * 1e-9
            (handle.succeed if ok else handle.abort)()
            self.get_logger().info(f'dock: {msg} ({res.total_time_s:.1f} s)')
            return res

        # ---------- behaviour ----------
        def straight(self, handle, distance, speed, hold_yaw, phase):
            """Drive `distance` m (negative = backwards) on odometry, holding heading hold_yaw."""
            x0, y0, _ = self.robot_odom()
            while rclpy.ok():
                x, y, yaw = self.robot_odom()
                done = math.hypot(x - x0, y - y0)
                if done >= abs(distance) - 0.002:
                    return True
                if handle.is_cancel_requested:
                    return False
                w = max(-0.3, min(0.3, 2.0 * wrap(hold_yaw - yaw)))
                self.drive(math.copysign(speed, distance), w)
                self.feedback(handle, phase, abs(distance) - done)
                self.wait(0.05)
            return False

        def execute(self, handle):
            t0 = self.get_clock().now()
            if handle.request.undock:
                self.feedback(handle, 'UNDOCKING', 0.0)
                yaw = self.robot_odom()[2]
                ok = self.straight(handle, -0.5, 0.1, yaw, 'UNDOCKING')
                return self.finish(handle, ok, 'undocked' if ok else 'undock canceled', t0)

            # STAGING with Nav2
            self.feedback(handle, 'STAGING', -1.0)
            if not self.nav.wait_for_server(timeout_sec=10.0):
                return self.finish(handle, False, 'aborted: Nav2 not available', t0)
            goal = self.NavigateToPose.Goal()
            goal.pose = self.PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            sx, sy, syaw = self.staging
            goal.pose.pose.position.x, goal.pose.pose.position.y = sx, sy
            goal.pose.pose.orientation.z = math.sin(syaw / 2)
            goal.pose.pose.orientation.w = math.cos(syaw / 2)
            nav_goal = self.nav.send_goal_async(goal)
            while not nav_goal.done():
                self.wait(0.1)
            nav_handle = nav_goal.result()
            if not nav_handle.accepted:
                return self.finish(handle, False, 'aborted: staging goal rejected', t0)
            nav_result = nav_handle.get_result_async()
            while not nav_result.done():
                if handle.is_cancel_requested:
                    nav_handle.cancel_goal_async()
                    return self.finish(handle, False, 'canceled', t0)
                self.wait(0.1)
            if nav_result.result().status != 4:       # GoalStatus.STATUS_SUCCEEDED
                return self.finish(handle, False, 'aborted: could not reach staging pose', t0)
            self.wait(1.0)            # let Nav2's last commands time out; fresh detections arrive

            # SEARCHING
            self.feedback(handle, 'SEARCHING', -1.0)
            for _ in range(50):
                if self.fresh_tag() is not None:
                    break
                self.wait(0.1)
            else:
                return self.finish(handle, False, 'aborted: dock tag not visible', t0)

            # APPROACHING: servo to the pre-dock pose
            standoff = self.cfg['front'] + self.cfg['gap'] + self.cfg['pre_dock']
            t_start = self.get_clock().now()
            settled = 0
            lat = yerr = 0.0
            tick = 0
            while rclpy.ok():
                tick += 1
                if handle.is_cancel_requested:
                    return self.finish(handle, False, 'canceled', t0)
                if (self.get_clock().now() - t_start).nanoseconds * 1e-9 > \
                        self.cfg['approach_timeout']:
                    return self.finish(handle, False, 'aborted: approach timed out', t0)
                t_tag = self.fresh_tag(max_age=1.5)
                if t_tag is None:
                    self.drive(0.0, 0.0)
                    return self.finish(handle, False, 'aborted: lost the dock tag', t0)
                robot = self.robot_odom()
                target = target_from_tag(t_tag, standoff)
                dx, dy, dyaw = relative(robot, target)
                to_face = math.hypot(dx, dy) + self.cfg['pre_dock'] + self.cfg['gap']
                if self.clearance < to_face + self.cfg['front'] - self.cfg['lidar_x'] - \
                        self.cfg['obstacle_margin']:
                    return self.finish(handle, False,
                                       'aborted: obstacle in the approach corridor', t0)
                lat, yerr = dy, dyaw
                if tick % 20 == 1:                    # once a second: how the servo sees it
                    with self.lock:
                        age = (self.get_clock().now() - self.tag_odom[0]).nanoseconds * 1e-9
                    self.get_logger().info(
                        f'approach: rho {math.hypot(dx, dy):.3f} m  bearing '
                        f'{math.degrees(math.atan2(dy, dx)):+.1f} deg  heading err '
                        f'{math.degrees(dyaw):+.1f} deg  tag age {age:.2f} s')
                if math.hypot(dx, dy) < self.cfg['arrive_dist'] and \
                        abs(dyaw) < self.cfg['yaw_tolerance']:
                    settled += 1
                    self.drive(0.0, 0.0)
                    if settled >= 5:                  # 0.25 s stable at the pre-dock pose
                        break
                else:
                    settled = 0
                    self.drive(*goto_pose(dx, dy, dyaw, v_max=self.cfg['v_max'],
                                          arrive_dist=self.cfg['arrive_dist']))
                self.feedback(handle, 'APPROACHING', to_face)
                self.wait(0.05)

            # FINAL: blind on odometry. The distance comes from the last tag measurement (the tag
            # is big and sharp at the pre-dock pose), not from assuming we stopped exactly there.
            last = self.fresh_tag(max_age=3.0)
            docked = target_from_tag(t_tag if last is None else last,
                                     self.cfg['front'] + self.cfg['gap'])
            ahead, side, _ = relative(self.robot_odom(), docked)
            self.get_logger().info(f'final: {ahead:.3f} m to go, {side * 100:+.1f} cm sideways')
            ok = self.straight(handle, ahead, self.cfg['final_speed'], docked[2], 'FINAL')
            return self.finish(handle, ok, 'docked' if ok else 'canceled', t0, lat, yerr)

    rclpy.init()
    node = DockServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
