#!/usr/bin/env python3
"""
Box and pallet detection with the Kestrel YOLO model on ONNX Runtime (CPU), plus 3D positions.

    ros2 run kestrel_perception object_detector.py [--ros-args -p model:=<file.onnx>]

Per camera frame:
  1. letterbox the 320 x 240 RGB image into the model's 320 x 320 input
  2. run the network; decode its (1, 4 + classes, anchors) output: centre, size, class scores
  3. keep scores >= conf, class-wise non-maximum suppression (IoU 0.5), undo the letterbox
  4. 3D: median depth over the middle of each box -> back-project the box centre with the camera
     intrinsics -> transform to the map frame at the image stamp (detections wait in a short queue
     for that TF, as in tag_localizer)
Output: /objects/detections (vision_msgs/Detection3DArray, map frame: class, score, position,
size from the box and depth), /objects/image (annotated, for RViz).
The model is trained by ml/train_yolo.py on auto-labelled Gazebo images (ml/ is AGPL-3.0).
"""
import json
import os
import sys
import time

import numpy as np

CLASSES = ['box', 'pallet']
COLOURS = [(255, 170, 40), (60, 200, 255)]


def letterbox(rgb, size):
    """Pad (no stretch) an HxWx3 image into size x size; return (image, scale, pad_x, pad_y)."""
    h, w = rgb.shape[:2]
    scale = min(size / w, size / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    if (nw, nh) != (w, h):
        import cv2
        rgb = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    out = np.full((size, size, 3), 114, np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    out[py:py + nh, px:px + nw] = rgb
    return out, scale, px, py


def iou(a, b):
    """Return the IoU of one box a (x0, y0, x1, y1) against an Nx4 array b."""
    x0, y0 = np.maximum(a[0], b[:, 0]), np.maximum(a[1], b[:, 1])
    x1, y1 = np.minimum(a[2], b[:, 2]), np.minimum(a[3], b[:, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    area = lambda r: (r[..., 2] - r[..., 0]) * (r[..., 3] - r[..., 1])  # noqa: E731
    return inter / np.maximum(area(a) + area(b) - inter, 1e-9)


def nms(boxes, scores, iou_thresh):
    """Return the indices kept by greedy non-maximum suppression."""
    order = np.argsort(-scores)
    keep = []
    while order.size:
        i = order[0]
        keep.append(int(i))
        rest = order[1:]
        order = rest[iou(boxes[i], boxes[rest]) < iou_thresh]
    return keep


def decode(output, conf, iou_thresh, scale, pad_x, pad_y, width, height):
    """[(cls, score, x0, y0, x1, y1)] in original image pixels from a (1, 4+C, N) YOLO output."""
    pred = output[0].T                                   # N x (4 + C)
    scores = pred[:, 4:].max(axis=1)
    cls = pred[:, 4:].argmax(axis=1)
    sel = scores >= conf
    pred, scores, cls = pred[sel], scores[sel], cls[sel]
    if not len(pred):
        return []
    cx, cy, w, h = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
    boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1)
    boxes = (boxes - [pad_x, pad_y, pad_x, pad_y]) / scale
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, width - 1)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, height - 1)
    out = []
    for c in np.unique(cls):
        idx = np.where(cls == c)[0]
        for k in nms(boxes[idx], scores[idx], iou_thresh):
            j = idx[k]
            out.append((int(c), float(scores[j]), *[float(v) for v in boxes[j]]))
    return sorted(out, key=lambda d: -d[1])


def box_to_3d(box, depth, k):
    """(x, y, z) in the camera optical frame from the median depth of the box's middle half."""
    x0, y0, x1, y1 = box
    mx, my = (x1 - x0) / 4, (y1 - y0) / 4
    patch = depth[int(y0 + my):int(y1 - my) + 1, int(x0 + mx):int(x1 - mx) + 1]
    vals = patch[np.isfinite(patch) & (patch > 0.05)]
    if vals.size < 3:
        return None
    z = float(np.median(vals))
    u, v = (x0 + x1) / 2, (y0 + y1) / 2
    return ((u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z)


def main():
    import cv2
    from geometry_msgs.msg import Point
    import onnxruntime as ort
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from tag_localizer import transform  # noqa: E402

    class ObjectDetector(Node):
        def __init__(self):
            super().__init__('object_detector')
            default_model = ''
            try:
                from ament_index_python.packages import get_package_share_directory
                default_model = os.path.join(get_package_share_directory('kestrel_perception'),
                                             'ml', 'models', 'kestrel_yolo.onnx')
            except Exception:  # noqa: BLE001
                pass
            for k, v in {'model': default_model, 'conf': 0.4, 'iou': 0.5, 'map_frame': 'map',
                         'debug_image': True}.items():
                self.declare_parameter(k, v)
            names = ('model', 'conf', 'iou', 'map_frame', 'debug_image')
            g = {k: self.get_parameter(k).value for k in names}
            self.conf, self.iou_t, self.map, self.debug = g['conf'], g['iou'], g['map_frame'], \
                g['debug_image']
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2
            self.session = ort.InferenceSession(g['model'], opts,
                                                providers=['CPUExecutionProvider'])
            self.input = self.session.get_inputs()[0]
            self.size = int(self.input.shape[2])
            self.k = None
            self.depth = None
            self.queue = []
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.pub = self.create_publisher(Detection3DArray, '/objects/detections', 10)
            self.img_pub = self.create_publisher(Image, '/objects/image', 1)
            self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, '/camera/depth_image',
                                     lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
            self.create_subscription(Image, '/camera/image', self.on_image,
                                     qos_profile_sensor_data)
            self.create_timer(0.02, self.flush)
            self.times = []
            meta = os.path.splitext(g['model'])[0] + '.json'
            score = ''
            if os.path.exists(meta):
                with open(meta) as f:
                    score = f" (val mAP50 {json.load(f).get('mAP50')})"
            self.get_logger().info(f'model {os.path.basename(g["model"])}{score}, '
                                   f'{self.size} px input, classes {CLASSES}')

        def on_info(self, m):
            self.k = np.array(m.k).reshape(3, 3)

        def on_image(self, msg):
            if self.k is None:
                return
            rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            t0 = time.perf_counter()
            img, scale, px, py = letterbox(rgb, self.size)
            x = img.astype(np.float32).transpose(2, 0, 1)[None] / 255.0
            out = self.session.run(None, {self.input.name: x})[0]
            dets = decode(out, self.conf, self.iou_t, scale, px, py, msg.width, msg.height)
            self.times.append((time.perf_counter() - t0) * 1e3)   # wall ms, not sim time
            depth = None
            if self.depth is not None and \
                    abs(Time.from_msg(self.depth.header.stamp).nanoseconds -
                        Time.from_msg(msg.header.stamp).nanoseconds) < 2e8:
                depth = np.frombuffer(self.depth.data, np.float32).reshape(
                    self.depth.height, self.depth.width)
            pts = [box_to_3d(d[2:], depth, self.k) if depth is not None else None for d in dets]
            self.queue.append((msg.header, dets, pts))
            if self.debug and self.img_pub.get_subscription_count() > 0:
                vis = rgb.copy()
                for (c, s, x0, y0, x1, y1), p in zip(dets, pts):
                    cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), COLOURS[c], 1)
                    label = f'{CLASSES[c]} {s:.2f}' + (f' {p[2]:.1f}m' if p else '')
                    cv2.putText(vis, label, (int(x0), max(8, int(y0) - 2)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.3, COLOURS[c], 1)
                out_img = Image()
                out_img.header, out_img.height, out_img.width = msg.header, msg.height, msg.width
                out_img.encoding, out_img.step = 'rgb8', msg.width * 3
                out_img.data = vis.tobytes()
                self.img_pub.publish(out_img)
            if len(self.times) == 100:
                self.get_logger().info(f'inference {np.mean(self.times):.1f} ms mean, '
                                       f'{np.percentile(self.times, 95):.1f} ms p95')
                self.times.clear()

        def flush(self):
            keep = []
            now = self.get_clock().now()
            for header, dets, pts in self.queue:
                stamp = Time.from_msg(header.stamp)
                if self.tf.can_transform(self.map, header.frame_id, stamp):
                    tr = self.tf.lookup_transform(self.map, header.frame_id, stamp).transform
                    t = transform([tr.translation.x, tr.translation.y, tr.translation.z],
                                  [tr.rotation.x, tr.rotation.y, tr.rotation.z,
                                   tr.rotation.w])
                    self.publish(header, dets, pts, t)
                elif (now - stamp).nanoseconds < 5e8:
                    keep.append((header, dets, pts))
            self.queue[:] = keep

        def publish(self, header, dets, pts, t_map_cam):
            arr = Detection3DArray()
            arr.header.stamp, arr.header.frame_id = header.stamp, self.map
            for (c, s, x0, y0, x1, y1), p in zip(dets, pts):
                if p is None:
                    continue
                q = t_map_cam @ np.array([p[0], p[1], p[2], 1.0])
                d = Detection3D()
                d.header = arr.header
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = CLASSES[c], s
                hyp.pose.pose.position = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
                hyp.pose.pose.orientation.w = 1.0
                d.results.append(hyp)
                d.bbox.center.position = hyp.pose.pose.position
                d.bbox.center.orientation.w = 1.0
                d.bbox.size.x = d.bbox.size.y = (x1 - x0) * p[2] / self.k[0, 0]
                d.bbox.size.z = (y1 - y0) * p[2] / self.k[1, 1]
                arr.detections.append(d)
            self.pub.publish(arr)

    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
