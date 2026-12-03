# Changelog

## [Unreleased]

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
