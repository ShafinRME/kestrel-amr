# kestrel_gazebo

**Purpose:** Gazebo Harmonic worlds, ros_gz bridges and the one-command simulation launch.

**Status:** Day 4 ✅ sensors, controllers, drive check · Day 5 ✅ procedural warehouse, EKF in the launch, EKF check.

## Run

```bash
ros2 launch kestrel_gazebo sim.launch.py                         # Gazebo window + RViz
ros2 launch kestrel_gazebo sim.launch.py gui:=false rviz:=false  # headless (tests)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel  # drive it
ros2 run kestrel_gazebo drive_check.py                           # Day 4 odometry check (test bay)
ros2 run kestrel_gazebo ekf_check.py --scenario wet              # Day 5 EKF check (spawn on the wet patch)
ros2 run kestrel_gazebo generate_warehouse.py --out /tmp/wh --seed 42   # a new warehouse
```

## Worlds

| World | What |
|---|---|
| `kestrel_warehouse.sdf` (default) | generated, seed 7: 22 × 16 m, 8 pallet racks in 4 rows, 16 pick stations, 2 pillars, 8 loose boxes/pallets, a 2 × 2 m wet-floor patch (μ = 0.02), charging dock. Layout in `kestrel_warehouse.layout.json` |
| `kestrel_test_bay.sdf` | the small Day 4 room (`world:=kestrel_test_bay.sdf x:=-3.0`) |

`scripts/generate_warehouse.py` is deterministic: the same seed gives the same world, so benchmarks are
reproducible. 48 unit tests check, over 20 seeds, that the robot fits at every pick station, spawn and dock,
and that clutter never overlaps racks, pillars, aisles or other clutter.

## What the launch starts

| Node | Role |
|---|---|
| `gz sim` | physics, sensors (gpu_lidar, imu, rgbd_camera), ground truth odometry |
| `robot_state_publisher` | URDF (`sim:=true`) → `/robot_description` + TF |
| `ros_gz_sim create` | spawns the robot from `/robot_description` |
| `parameter_bridge` | Gazebo → ROS topics, see `config/bridge.yaml` |
| `ekf_filter_node` | wheel odometry + IMU gyro → `/odometry/filtered`, TF `odom → base_footprint` |
| `spawner` ×2 | `joint_state_broadcaster`, then `diff_drive_controller` (event-chained) |
| `rviz2` | `rviz/sim.rviz`: LiDAR, wheel odometry (green), EKF (blue), camera |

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

## Day 5 EKF check (headless)

| Floor | Source | position error | heading error |
|---|---|---|---|
| dry, 1.9 m S-curve | wheels | 0.001 m | 0.09° |
| | EKF | 0.023 m | 0.26° |
| wet patch, 394° of aggressive turns | wheels | **0.700 m** | **13.4°** |
| | EKF | **0.060 m** | **0.26°** |

On a dry floor the wheels are already near perfect. On the wet patch the wheels slip and odometry
loses 13°, while the gyro still measures the real rotation, so the EKF stays within 0.3°.
