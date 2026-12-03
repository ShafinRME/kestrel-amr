# kestrel_bringup

**Purpose:** one launch file for every way of running Kestrel.

**Status:** Day 6 ✅ `bringup.launch.py` with `mode`, `slam` and `world` arguments.

| Argument | Values | Default |
|---|---|---|
| `mode` | `sim` (Gazebo) · `hw` (real robot, drivers on Day 15-16) · `replay` (`ros2 bag play --clock`) | `sim` |
| `slam` | `true` build a map with slam_toolbox · `false` AMCL on a saved map | `false` |
| `world` | `kestrel_warehouse` · `kestrel_test_bay` · `seed_N` (generated at launch) · path to `.sdf` | `kestrel_warehouse` |
| `map` | map yaml for AMCL | `kestrel_localization/maps/kestrel_warehouse.yaml` |
| `gui`, `rviz`, `camera` | `true` / `false` | `true` |
| `x`, `y`, `yaw` | spawn pose and AMCL initial pose (world = map frame) | `-8 0 0` |

```bash
ros2 launch kestrel_bringup bringup.launch.py                    # sim + AMCL on the saved map
ros2 launch kestrel_bringup bringup.launch.py slam:=true         # sim + build a new map
ros2 launch kestrel_bringup bringup.launch.py world:=seed_42     # a new generated warehouse (SLAM)
```

A world without a saved map always runs SLAM. RViz opens top-down in the `map` frame with the map,
LiDAR, AMCL particles and pose, and the *2D Pose Estimate* tool to re-initialise AMCL.
