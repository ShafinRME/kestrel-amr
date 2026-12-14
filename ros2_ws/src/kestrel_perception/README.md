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
