#!/usr/bin/env python3
"""
Kestrel mission manager: runs warehouse missions step by step.

    ros2 run kestrel_mission mission_manager.py

Serves
  /kestrel/execute_mission  kestrel_interfaces/action/ExecuteMission  (one mission at a time)
  /kestrel/set_mode         kestrel_interfaces/srv/SetMode            (ESTOP, IDLE, MANUAL)
Publishes
  /kestrel/robot_state      kestrel_interfaces/msg/RobotState, 2 Hz
Uses
  navigate_to_pose          Nav2, for GOTO (one retry if Nav2 fails)
  /kestrel/dock             dock_server, for DOCK and UNDOCK
  /objects/detections       YOLO detector, for VERIFY_ITEM

A mission is validated completely (stations exist, docks are docks, waits are sane) before the
robot moves, so a typo fails in milliseconds instead of halfway through a job. Every step reports
feedback (index, label, progress, ETA). Cancel stops the current Nav2 / dock goal and the robot.
ESTOP latches: the mission is aborted, zero velocity is sent, and new missions are refused until
an operator requests IDLE. Logic without ROS lives in mission_core.py (unit-tested).
"""
import json
import math
import os
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission_core as mc  # noqa: E402


def main():
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from kestrel_interfaces.action import Dock, ExecuteMission
    from kestrel_interfaces.msg import RobotState
    from kestrel_interfaces.srv import SetMode
    from nav2_msgs.action import NavigateToPose
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from vision_msgs.msg import Detection3DArray
    import yaml

    SUCCEEDED = 4   # action_msgs/GoalStatus.STATUS_SUCCEEDED

    class MissionManager(Node):
        def __init__(self):
            super().__init__('mission_manager')
            from ament_index_python.packages import get_package_share_directory
            layout = os.path.join(get_package_share_directory('kestrel_gazebo'), 'worlds',
                                  'kestrel_warehouse.layout.json')
            extra = os.path.join(get_package_share_directory('kestrel_mission'), 'config',
                                 'stations.yaml')
            self.declare_parameter('layout', layout)
            self.declare_parameter('stations', extra)
            self.declare_parameter('goto_retries', 1)
            with open(self.get_parameter('layout').value) as f:
                lay = json.load(f)
            with open(self.get_parameter('stations').value) as f:
                more = yaml.safe_load(f) or {}
            self.stations = mc.load_stations(lay, more)
            self.retries = self.get_parameter('goto_retries').value

            self.group = ReentrantCallbackGroup()
            self.lock = threading.Lock()
            self.mode = mc.MODE_IDLE
            self.busy = False
            self.mission_id = ''
            self.step_text = ''
            self.child = None             # current Nav2 / dock goal handle, for cancel
            self.collect = None           # list being filled by VERIFY_ITEM, else None
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
            self.state_pub = self.create_publisher(RobotState, '/kestrel/robot_state', 10)
            self.create_subscription(Detection3DArray, '/objects/detections', self.on_dets, 10,
                                     callback_group=self.group)
            self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                    callback_group=self.group)
            self.dock = ActionClient(self, Dock, '/kestrel/dock', callback_group=self.group)
            self.create_service(SetMode, '/kestrel/set_mode', self.on_set_mode,
                                callback_group=self.group)
            ActionServer(self, ExecuteMission, '/kestrel/execute_mission', self.execute,
                         goal_callback=self.on_goal,
                         cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=self.group)
            self.create_timer(0.5, self.publish_state, callback_group=self.group)
            self.Types = {'PoseStamped': PoseStamped, 'TwistStamped': TwistStamped,
                          'ExecuteMission': ExecuteMission, 'NavigateToPose': NavigateToPose,
                          'Dock': Dock, 'RobotState': RobotState, 'Duration': Duration}
            self.TransformException = TransformException
            self.get_logger().info(f'{len(self.stations)} stations; ready for missions')

        # ---------------- inputs ----------------
        def on_dets(self, msg):
            if self.collect is not None:
                self.collect.append([(d.results[0].hypothesis.class_id,
                                      d.results[0].pose.pose.position.x,
                                      d.results[0].pose.pose.position.y)
                                     for d in msg.detections if d.results])

        def pose(self):
            try:
                tr = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
            except self.TransformException:
                return None
            q = tr.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return tr.translation.x, tr.translation.y, yaw

        def on_goal(self, goal):
            with self.lock:
                if self.busy:
                    self.get_logger().warn('mission rejected: another mission is running')
                    return GoalResponse.REJECT
                if self.mode in (mc.MODE_ESTOP, mc.MODE_FAULT):
                    self.get_logger().warn(f'mission rejected: {mc.MODE_NAMES[self.mode]} '
                                           'latched (SetMode IDLE to clear)')
                    return GoalResponse.REJECT
                self.busy = True
            return GoalResponse.ACCEPT

        def on_set_mode(self, req, res):
            ok, msg = mc.mode_change(self.mode, req.mode, self.busy)
            if ok:
                self.mode = req.mode
                if req.mode == mc.MODE_ESTOP:
                    self.stop_child()
                    for _ in range(3):
                        self.drive_zero()
            res.success, res.message = ok, msg
            name = mc.MODE_NAMES[req.mode] if req.mode < len(mc.MODE_NAMES) else req.mode
            self.get_logger().info(f'SetMode {name}: {"ok" if ok else "refused"}: {msg}')
            return res

        # ---------------- outputs ----------------
        def drive_zero(self):
            m = self.Types['TwistStamped']()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            self.cmd.publish(m)

        def publish_state(self):
            s = self.Types['RobotState']()
            s.header.stamp = self.get_clock().now().to_msg()
            s.header.frame_id = 'map'
            s.mode = self.mode
            s.health = 0 if self.mode != mc.MODE_FAULT else 2
            p = self.pose()
            if p is not None:
                s.pose.position.x, s.pose.position.y = p[0], p[1]
                s.pose.orientation.z, s.pose.orientation.w = math.sin(p[2] / 2), \
                    math.cos(p[2] / 2)
                s.localization_confidence = 1.0
            else:
                s.active_faults = ['localization: no map -> base_footprint transform']
                s.health = 1
            s.current_mission_id, s.current_step = self.mission_id, self.step_text
            self.state_pub.publish(s)

        # ---------------- helpers ----------------
        def wait(self, s):
            self.get_clock().sleep_for(self.Types['Duration'](seconds=s))

        def stop_child(self):
            child = self.child
            if child is not None:
                child.cancel_goal_async()

        def run_child(self, client, goal, handle):
            """Send a goal to Nav2 / the dock server and wait. Returns (ok, why)."""
            if not client.wait_for_server(timeout_sec=10.0):
                return False, 'server not available'
            fut = client.send_goal_async(goal)
            while not fut.done():
                self.wait(0.05)
            gh = fut.result()
            if not gh.accepted:
                return False, 'goal rejected'
            self.child = gh
            res = gh.get_result_async()
            while not res.done():
                if handle.is_cancel_requested or self.mode == mc.MODE_ESTOP:
                    gh.cancel_goal_async()
                    while not res.done():
                        self.wait(0.05)
                    self.child = None
                    self.drive_zero()
                    return False, 'canceled' if handle.is_cancel_requested else 'ESTOP'
                self.wait(0.1)
            self.child = None
            r = res.result()
            if r.status != SUCCEEDED:
                msg = getattr(r.result, 'message', '')
                return False, msg or f'status {r.status}'
            if hasattr(r.result, 'success') and not r.result.success:
                return False, r.result.message
            return True, ''

        def goto(self, target, handle):
            x, y, yaw = self.stations[target]
            goal = self.Types['NavigateToPose'].Goal()
            goal.pose = self.Types['PoseStamped']()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            why = ''
            for attempt in range(1 + self.retries):
                ok, why = self.run_child(self.nav, goal, handle)
                if ok or why in ('canceled', 'ESTOP'):
                    return ok, why
                self.get_logger().warn(f'GOTO {target} failed ({why}), attempt {attempt + 1}')
            return False, f'Nav2 could not reach {target}: {why}'

        def verify(self, step):
            self.collect = []
            self.wait(2.0)
            frames, self.collect = self.collect, None
            p = self.pose()
            if p is None:
                return False, 'no pose for VERIFY_ITEM'
            present, hits, n = mc.verify_item(frames, p, step['expected_class'])
            near = sorted((math.hypot(x - p[0], y - p[1]), c) for f in frames for c, x, y in f)
            self.get_logger().info(
                f'VERIFY_ITEM {step["expected_class"]} at ({p[0]:.2f}, {p[1]:.2f}): {hits}/{n} '
                f'frames; nearest detections {[(c, round(d, 2)) for d, c in near[:3]]}')
            if n == 0:
                return False, 'no detections received (is the object detector running?)'
            if not present:
                return False, (f'{step["expected_class"]} not found here '
                               f'({hits}/{n} frames)')
            return True, ''

        # ---------------- the mission ----------------
        def execute(self, handle):
            EM = self.Types['ExecuteMission']
            m = handle.request.mission
            steps = [{'type': s.type, 'target': s.target, 'expected_class': s.expected_class,
                      'wait_s': s.wait_s} for s in m.steps]
            t0 = self.get_clock().now()
            res = EM.Result()

            def finish(ok, msg, done):
                res.success, res.message, res.steps_completed = ok, msg, done
                res.total_time_s = (self.get_clock().now() - t0).nanoseconds * 1e-9
                self.drive_zero()
                if ok:
                    handle.succeed()
                elif handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
                with self.lock:
                    self.busy = False
                    if self.mode in (mc.MODE_AUTONOMOUS, mc.MODE_DOCKING):
                        self.mode = mc.MODE_IDLE
                    self.mission_id, self.step_text = '', ''
                self.get_logger().info(f'mission {m.id}: {msg} ({done}/{len(steps)} steps, '
                                       f'{res.total_time_s:.1f} s)')
                return res

            why = mc.validate(steps, self.stations)
            if why:
                return finish(False, f'rejected: {why}', 0)
            self.mission_id = m.id
            self.mode = mc.MODE_AUTONOMOUS
            self.get_logger().info(f'mission {m.id} "{m.name}": '
                                   + ' -> '.join(mc.step_label(s) for s in steps))
            for i, s in enumerate(steps):
                if handle.is_cancel_requested:
                    return finish(False, 'canceled', i)
                if self.mode == mc.MODE_ESTOP:
                    return finish(False, 'aborted: ESTOP', i)
                label = mc.step_label(s)
                self.step_text = label
                fb = EM.Feedback()
                fb.current_step_index, fb.current_step_label = i, label
                fb.progress = i / len(steps)
                p = self.pose()
                fb.eta_s = float(mc.eta(steps, i, p, self.stations)) if p else -1.0
                handle.publish_feedback(fb)
                t = s['type']
                if t == mc.GOTO:
                    ok, why = self.goto(s['target'], handle)
                elif t in (mc.DOCK, mc.UNDOCK):
                    self.mode = mc.MODE_DOCKING
                    goal = self.Types['Dock'].Goal()
                    goal.undock = t == mc.UNDOCK
                    ok, why = self.run_child(self.dock, goal, handle)
                    if self.mode == mc.MODE_DOCKING:
                        self.mode = mc.MODE_AUTONOMOUS
                elif t == mc.WAIT:
                    end = self.get_clock().now() + self.Types['Duration'](seconds=s['wait_s'])
                    ok, why = True, ''
                    while self.get_clock().now() < end:
                        if handle.is_cancel_requested or self.mode == mc.MODE_ESTOP:
                            ok, why = False, 'canceled'
                            break
                        self.wait(0.1)
                else:
                    ok, why = self.verify(s)
                if not ok:
                    if handle.is_cancel_requested:
                        return finish(False, 'canceled', i)
                    if self.mode == mc.MODE_ESTOP:
                        return finish(False, 'aborted: ESTOP', i)
                    return finish(False, f'aborted at step {i + 1} ({label}): {why}', i)
            fb = EM.Feedback()
            fb.current_step_index, fb.current_step_label = len(steps), 'done'
            fb.progress, fb.eta_s = 1.0, 0.0
            handle.publish_feedback(fb)
            return finish(True, 'completed', len(steps))

    rclpy.init()
    node = MissionManager()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
