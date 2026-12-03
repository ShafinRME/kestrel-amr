# ADR 0005: Local state estimation with an EKF (wheels + IMU gyro)

- **Status:** accepted (2026-12-03)
- **Context:** wheel odometry is excellent on a dry floor (Day 4: 0.005° heading error) but has no way to
  notice slip. Kestrel works in warehouses, where floors can be wet, dusty or have expansion joints.
- **Decision:** `robot_localization` EKF in `two_d_mode`, publishing `odom → base_footprint` at 30 Hz.
  - Wheels: forward speed `vx`, and `vy` (always 0 for a differential drive: a free, strong constraint).
  - IMU: yaw rate only. A gyro measures rotation directly and is independent of the floor.
  - Velocities, not poses, so two sources never fight over an absolute heading.
  - Accelerations are not fused: double integration of a cheap accelerometer drifts faster than wheels.
  - `diff_drive_controller` has `enable_odom_tf: false`; TF has exactly one owner (verified by stopping the
    EKF: the transform disappears).
- **Evidence:** on a generated wet patch (μ = 0.02) after 394° of aggressive turns, wheel odometry was off
  by 13.4° and 0.70 m; the EKF by 0.26° and 0.06 m.
- **Consequences / limits:** the EKF cannot detect *straight-line* slip (wheels spinning against a wall),
  because no sensor in this filter measures forward motion independently. That needs an external reference:
  LiDAR SLAM / AMCL on Day 6, publishing `map → odom`. Gyro bias (0.0005 rad/s in sim) is not estimated; it
  costs about 1.7° per minute of driving and is likewise corrected by the map-level localization.
