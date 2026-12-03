# kestrel_control

**Purpose:** ros2_control configuration (diff_drive_controller, joint_state_broadcaster).

**Status:** Day 4 ✅ used by Gazebo through `gz_ros2_control`; the same file drives the ESP32 hardware interface on Day 15-16.

- `config/controllers.yaml`: 50 Hz control loop, wheel separation 0.40 m, radius 0.06 m,
  limits 0.8 m/s / 1.8 rad/s with acceleration limits, 0.5 s command timeout (safety stop).
- `diff_drive_controller` takes **TwistStamped** on `/diff_drive_controller/cmd_vel` (Jazzy).
- `enable_odom_tf: true` for now; the EKF takes over `odom → base_footprint` on Day 5.
