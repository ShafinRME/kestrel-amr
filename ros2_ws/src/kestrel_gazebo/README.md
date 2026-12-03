# kestrel_gazebo

**Purpose:** Gazebo Harmonic worlds, ros_gz bridges and the one-command simulation launch.

**Status:** Day 4 ✅ test bay world, sensors bridged, controllers spawned, drive check passing. Procedural warehouse comes on Day 5.

## Run

```bash
ros2 launch kestrel_gazebo sim.launch.py                         # Gazebo window + RViz
ros2 launch kestrel_gazebo sim.launch.py gui:=false rviz:=false  # headless (tests)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel  # drive it
python3 tools/drive_check.py                                     # automated odometry check
```

## What the launch starts

| Node | Role |
|---|---|
| `gz sim` | physics, sensors (gpu_lidar, imu, rgbd_camera), ground truth odometry |
| `robot_state_publisher` | URDF (`sim:=true`) → `/robot_description` + TF |
| `ros_gz_sim create` | spawns the robot from `/robot_description` |
| `parameter_bridge` | Gazebo → ROS topics, see `config/bridge.yaml` |
| `spawner` ×2 | `joint_state_broadcaster`, then `diff_drive_controller` (event-chained) |
| `rviz2` | `rviz/sim.rviz`: LiDAR, wheel odometry, camera |

## Topics

`/scan` LaserScan · `/imu` Imu · `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/camera/points` ·
`/joint_states` · `/diff_drive_controller/odom` · `/ground_truth/odom` (simulator truth, for scoring) · `/clock`

## Day 4 drive check (headless, CPU-only laptop)

| | commanded | ground truth | wheel odometry |
|---|---|---|---|
| straight distance | 1.200 m | 1.201 m | 1.201 m |
| turn angle | 137.5° | 137.5° | 137.5° |

Found while building: cylinder wheel collisions touch the floor at their rims, so the robot turned 10% more
than odometry believed (151.5° vs 137.5°). Sphere wheel collisions fixed it (error 14° → 0.005°).
