# kestrel_perception

**Purpose:** AprilTag docking, YOLO (ONNX Runtime CPU) detections, depth-to-3D

**Status:** skeleton. Built out on **Day 10-12** of the Kestrel AMR plan.

## AprilTags (Day 10)

```
ros2 launch kestrel_perception perception.launch.py     # started by bringup when camera:=true
ros2 topic echo /tag_pose                               # robot pose on the map from tags
```

- `config/apriltag.yaml`: apriltag_ros on `/camera/image` (36h11, full resolution, no bit errors,
  per-tag sizes). TF `camera_optical_link -> tag_<id>`.
- `scripts/tag_localizer.py`: tag poses from the world layout (`tags` in the layout JSON);
  `T_map_base = T_map_tag * inv(T_cam_tag) * inv(T_base_cam)`; closest tag; range limit 11 x tag size.
- Scored check: `scripts/day10_tag_test.sh` -> `TAG CHECK PASS`. Design: [ADR 0010](../../../docs/adr/0010-apriltag-localization.md).

## Precise docking (Day 11)

```
ros2 action send_goal --feedback /kestrel/dock kestrel_interfaces/action/Dock "{undock: false}"
ros2 action send_goal --feedback /kestrel/dock kestrel_interfaces/action/Dock "{undock: true}"
```

STAGING (Nav2) -> SEARCHING (tag 5 on the dock face) -> APPROACHING (visual servo to 0.35 m out)
-> FINAL (straight on odometry). Result: gap 0.9-2.2 cm, lateral <= 0.3 cm, yaw <= 0.4 deg.
Scored check: `scripts/day11_dock_test.sh`. Design: [ADR 0011](../../../docs/adr/0011-precise-docking.md).

## Box and pallet detection (Day 12)

```
ros2 topic echo /objects/detections        # vision_msgs/Detection3DArray in the map frame
ros2 run rqt_image_view rqt_image_view /objects/image
```

YOLO11n trained on auto-labelled sim images ([ml/](ml/README.md), AGPL-3.0), run with ONNX Runtime
(29 ms/frame on CPU). Held-out world mAP50 0.978; scored check recall 1.00, precision 1.00, 1 cm.
Design: [ADR 0012](../../../docs/adr/0012-yolo-object-detection.md).
