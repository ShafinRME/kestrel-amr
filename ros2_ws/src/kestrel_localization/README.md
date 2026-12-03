# kestrel_localization

**Purpose:** robot_localization EKF, slam_toolbox and AMCL parameters.

**Status:** Day 5 ✅ EKF (wheel odometry + IMU gyro). SLAM and AMCL come on Day 6.

## EKF (`config/ekf.yaml`, `launch/ekf.launch.py`)

| Input | Fused | Why |
|---|---|---|
| `/diff_drive_controller/odom` | vx, vy (= 0), yaw rate | wheels measure forward motion well; a diff drive cannot slide sideways |
| `/imu` | yaw rate | a gyro measures rotation directly, so it stays right when the wheels slip |

Output: `/odometry/filtered` and TF `odom → base_footprint` (the controller's own TF is switched off).
Accelerations are not fused: double-integrating a cheap accelerometer drifts faster than the wheels.

What it does **not** fix: if the wheels spin while the robot is pushed against a wall, the forward speed is
still wrong. Only an external reference (LiDAR SLAM / AMCL, Day 6) can correct that.
