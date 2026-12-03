# Changelog

## [Unreleased]

### Added (Day 6, 2026-12-03)
- `kestrel_bringup/bringup.launch.py`: `mode:=sim|hw|replay`, `slam:=true|false`, `world:=kestrel_warehouse|seed_N|<file>`; RViz top-down map view with AMCL particles.
- slam_toolbox online-async mapping, `save_map.py` (grid + pose graph, map aligned to the world frame), saved warehouse map.
- Nav2 AMCL with map_server and lifecycle manager; initial pose from launch arguments; global localization.
- `imu_bias_estimator.py`: gyro bias removal by zero-velocity update, in front of the EKF.
- `map_tour.py` (repeatable mapping route from the layout JSON), `amcl_check.py` (RMSE vs time-matched ground truth, global localization). ADR 0006.
- `camera:=false` launch argument to skip RGB-D rendering.

### Fixed (Day 6)
- Generator placed clutter in driving lanes and cross aisles; the mapping tour pushed a pallet 3 m. Clutter now stays in the staging area (route-clear test over 20 seeds).
- EKF heading drifted 4° in 73 m from gyro bias; now 1.4°.

### Added (Day 5, 2026-12-03)
- `kestrel_localization`: robot_localization EKF (wheel odometry + IMU gyro) → `/odometry/filtered`, TF `odom → base_footprint`.
- Procedural warehouse generator (`generate_warehouse.py`): seeded, racks with pick stations, pillars, clutter, wet-floor patch, dock; writes SDF + layout JSON. 48 unit tests.
- Default world is now the generated `kestrel_warehouse` (seed 7); the test bay stays available.
- `ekf_check.py`: scores wheels vs EKF against ground truth on dry and wet floor. ADR 0005.

### Changed (Day 5)
- `diff_drive_controller` no longer publishes TF (`enable_odom_tf: false`); the EKF owns `odom → base_footprint`.

### Added (Day 4, 2026-12-03)
- Gazebo Harmonic simulation: `kestrel_gazebo/launch/sim.launch.py` (GUI or headless), `kestrel_test_bay` world, ros_gz bridge config, RViz sim view.
- Simulated sensors: 360° gpu_lidar (`/scan`), IMU with noise and bias (`/imu`), RGB-D camera (`/camera/*`), ground-truth odometry (`/ground_truth/odom`).
- ros2_control through `gz_ros2_control`: `joint_state_broadcaster` + `diff_drive_controller` with velocity/acceleration limits and a command timeout.
- `drive_check.py`: automated manoeuvre comparing command, ground truth and wheel odometry.
- URDF tests for the `sim:=true` model; ADR 0004.

### Fixed (Day 4)
- Wheels turned 10% more than odometry believed (cylinder rim contact); sphere wheel collisions bring heading error from 14° to 0.005°.
- Resource folders added after the first CMake configure were never installed; packages now re-configure when a folder is added.

### Added (Day 3, 2026-12-03)
- Monorepo layout with 12 ROS 2 packages (`ros2_ws/src`).
- `kestrel_interfaces`: `RobotState`, `Mission`, `MissionStep` messages; `SetMode` service; `ExecuteMission` action.
- `kestrel_description`: Kestrel URDF/xacro (0.45 × 0.35 m differential drive, lift deck, LiDAR, IMU, RGB-D frames), RViz config, display launch, URDF tests.
- CI on GitHub Actions (`ros:jazzy`): rosdep, colcon build, colcon test, Docker image build and smoke test.
- Development Docker image and VS Code dev container (WSLg GUI passthrough).
- Architecture document, ADRs 0001–0003, contributing guide.
