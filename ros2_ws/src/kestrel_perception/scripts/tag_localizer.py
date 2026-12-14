#!/usr/bin/env python3
"""
Robot pose on the map from AprilTags with known positions (the warehouse layout).

    ros2 run kestrel_perception tag_localizer.py [--ros-args -p layout:=<world>.layout.json]

For every detection from apriltag_ros (TF camera_optical_link -> tag_<id>, stamped with the image):
    T_map_base = T_map_tag * inv(T_cam_tag) * inv(T_base_cam)
T_map_tag comes from the layout (tag centre and outward normal), T_cam_tag from the detector,
T_base_cam from the URDF. The closest tag in view wins. A tag further than
max_range_per_size x its size is ignored (at 320 x 240 a 0.2 m tag is ~20 px wide at 2.2 m;
beyond that its pose flips and jumps). apriltag_ros publishes the tag TF just after the
detection message, so detections wait in a short queue until their TF has arrived. Output:
  /tag_pose  geometry_msgs/PoseWithCovarianceStamped (map frame); covariance grows with distance
             (a far tag covers fewer pixels, so its corners are less precise)
Independent of AMCL and the EKF: it is used to check them and, later, to dock precisely.

Tag frame convention (apriltag_ros, checked in sim): z = outward normal (towards the camera),
y = down, x = y cross z (the viewer's left).
"""
import json
import math
import os
import sys

import numpy as np


def tag_rotation(yaw):
    """Rotation map <- tag for a vertical tag whose outward normal points at `yaw`."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[s, 0.0, c],
                     [-c, 0.0, s],
                     [0.0, -1.0, 0.0]])


def tag_transform(tag):
    """4x4 T_map_tag from a layout tag entry (x, y, z = centre, yaw = outward normal)."""
    t = np.eye(4)
    t[:3, :3] = tag_rotation(tag['yaw'])
    t[:3, 3] = [tag['x'], tag['y'], tag['z']]
    return t


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform(translation, quat_xyzw):
    t = np.eye(4)
    t[:3, :3] = quat_to_matrix(*quat_xyzw)
    t[:3, 3] = translation
    return t


def inverse(t):
    inv = np.eye(4)
    inv[:3, :3] = t[:3, :3].T
    inv[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return inv


def robot_pose(t_map_tag, t_cam_tag, t_base_cam):
    """(x, y, yaw) of the robot on the map, and the camera-to-tag distance."""
    t_map_base = t_map_tag @ inverse(t_cam_tag) @ inverse(t_base_cam)
    yaw = math.atan2(t_map_base[1, 0], t_map_base[0, 0])
    return t_map_base[0, 3], t_map_base[1, 3], yaw, float(np.linalg.norm(t_cam_tag[:3, 3]))


def max_range(size, range_per_size):
    """Distance up to which a tag of edge `size` gives a trustworthy pose."""
    return size * range_per_size


def covariance(distance):
    """Diagonal x, y, yaw variances for a tag seen at `distance` metres."""
    sxy = 0.01 + 0.01 * distance ** 2
    syaw = 0.01 + 0.01 * distance
    return sxy ** 2, syaw ** 2


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from apriltag_msgs.msg import AprilTagDetectionArray
    from geometry_msgs.msg import PoseWithCovarianceStamped

    class TagLocalizer(Node):
        def __init__(self):
            super().__init__('tag_localizer')
            default_layout = ''
            try:
                from ament_index_python.packages import get_package_share_directory
                default_layout = os.path.join(get_package_share_directory('kestrel_gazebo'),
                                              'worlds', 'kestrel_warehouse.layout.json')
            except Exception:  # noqa: BLE001  (package not installed: layout must be given)
                pass
            self.declare_parameter('layout', default_layout)
            self.declare_parameter('base_frame', 'base_footprint')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('max_range_per_size', 11.0)
            self.declare_parameter('min_decision_margin', 30.0)
            with open(self.get_parameter('layout').value) as f:
                tags = json.load(f).get('tags', [])
            self.tags = {t['id']: tag_transform(t) for t in tags}
            self.sizes = {t['id']: t['size'] for t in tags}
            self.base = self.get_parameter('base_frame').value
            self.map = self.get_parameter('map_frame').value
            self.range_k = self.get_parameter('max_range_per_size').value
            self.min_margin = self.get_parameter('min_decision_margin').value
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.pub = self.create_publisher(PoseWithCovarianceStamped, 'tag_pose', 10)
            self.queue = []          # detections waiting for their tag TF
            self.create_subscription(AprilTagDetectionArray, 'detections', self.queue.append,
                                     qos_profile_sensor_data)
            self.create_timer(0.02, self.process_queue)
            self.get_logger().info(f'{len(self.tags)} tags on the map: {sorted(self.tags)}')

        def lookup(self, target, source, stamp):
            tr = self.tf.lookup_transform(target, source, stamp).transform
            return transform([tr.translation.x, tr.translation.y, tr.translation.z],
                             [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])

        def process_queue(self):
            now = self.get_clock().now()
            waiting = []
            for msg in self.queue:
                stamp = Time.from_msg(msg.header.stamp)
                ids = [d.id for d in msg.detections if d.id in self.tags]
                ready = all(self.tf.can_transform(msg.header.frame_id, f'tag_{i}', stamp)
                            for i in ids)
                if ready:
                    self.on_detections(msg)
                elif (now - stamp).nanoseconds < 5e8:     # give the TF up to 0.5 s
                    waiting.append(msg)
            self.queue[:] = waiting

        def on_detections(self, msg):
            cam = msg.header.frame_id
            stamp = Time.from_msg(msg.header.stamp)
            best = None
            for d in msg.detections:
                if d.id not in self.tags or d.decision_margin < self.min_margin:
                    continue
                try:
                    t_cam_tag = self.lookup(cam, f'tag_{d.id}', stamp)
                    t_base_cam = self.lookup(self.base, cam, Time())
                except TransformException:
                    continue
                pose = robot_pose(self.tags[d.id], t_cam_tag, t_base_cam)
                in_range = pose[3] <= max_range(self.sizes[d.id], self.range_k)
                if in_range and (best is None or pose[3] < best[0][3]):
                    best = (pose, d.id)
            if best is None:
                return
            (x, y, yaw, dist), _ = best
            out = PoseWithCovarianceStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.map
            out.pose.pose.position.x, out.pose.pose.position.y = x, y
            out.pose.pose.orientation.z = math.sin(yaw / 2)
            out.pose.pose.orientation.w = math.cos(yaw / 2)
            vxy, vyaw = covariance(dist)
            cov = [0.0] * 36
            cov[0] = cov[7] = vxy
            cov[35] = vyaw
            out.pose.covariance = cov
            self.pub.publish(out)

    rclpy.init()
    node = TagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
