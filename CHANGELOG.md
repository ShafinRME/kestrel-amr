# Changelog

## [Unreleased]

### Added (Day 3, 2026-12-03)
- Monorepo layout with 12 ROS 2 packages (`ros2_ws/src`).
- `kestrel_interfaces`: `RobotState`, `Mission`, `MissionStep` messages; `SetMode` service; `ExecuteMission` action.
- `kestrel_description`: Kestrel URDF/xacro (0.45 × 0.35 m differential drive, lift deck, LiDAR, IMU, RGB-D frames), RViz config, display launch, URDF tests.
- CI on GitHub Actions (`ros:jazzy`): rosdep, colcon build, colcon test, Docker image build and smoke test.
- Development Docker image and VS Code dev container (WSLg GUI passthrough).
- Architecture document, ADRs 0001–0003, contributing guide.
