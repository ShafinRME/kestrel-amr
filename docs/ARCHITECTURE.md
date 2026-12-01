# Kestrel AMR architecture

Five layers with clean ROS 2 contracts between them. **Simulation and real hardware publish the same topics**, so everything above the platform layer is identical in both.

```mermaid
flowchart TB
  subgraph EXP[Experience]
    MC[Mission Control - Next.js] --- SITE[Showcase + replay - Vercel]
  end
  subgraph APP[Application]
    MM[Mission manager - lifecycle node] --- BT[Behaviour trees] --- DIAG[Diagnostics]
  end
  subgraph AUTO[Autonomy]
    PER[Perception] --- LOC[Localization: EKF, SLAM, AMCL] --- NAV[Nav2 + Kestrel Pure Pursuit]
  end
  subgraph PLAT[Platform]
    SIM[Gazebo Harmonic] -.same topics.- HW[ESP32 micro-ROS rig]
  end
  EXP <-->|foxglove_bridge WebSocket| APP
  APP --> AUTO --> PLAT
```

## Interface contracts

| Interface | Type | Producer → consumer |
|---|---|---|
| `/scan`, `/imu`, `/camera/*` | sensor_msgs | Gazebo or hardware → EKF, SLAM, perception |
| `/odometry/filtered` | nav_msgs/Odometry | EKF → Nav2, Mission Control |
| `/detections_3d` | vision_msgs/Detection3DArray | perception → mission manager, costmap |
| `/kestrel/execute_mission` | `kestrel_interfaces/action/ExecuteMission` | Mission Control → mission manager |
| `/kestrel/robot_state` | `kestrel_interfaces/msg/RobotState` | mission manager → Mission Control |
| `/kestrel/set_mode` | `kestrel_interfaces/srv/SetMode` | Mission Control → mission manager |
| `/diagnostics` | diagnostic_msgs | all nodes → health aggregator |

## Frames (REP-103 / REP-105)

`map → odom → base_footprint → base_link → {left_wheel_link, right_wheel_link, deck_link → lidar_link, imu_link, camera_link → camera_optical_link}`

- `map → odom`: SLAM or AMCL (corrects drift)
- `odom → base_footprint`: EKF (smooth, continuous)
- the rest: `robot_state_publisher` from the URDF

## Robot

| Property | Value |
|---|---|
| Footprint | 0.45 × 0.35 m, differential drive, mid-chassis wheels (turns on the spot) |
| Wheels | r = 0.06 m, separation 0.40 m; front and rear casters |
| Mass | about 14 kg (chassis 12 kg + deck + wheels + sensors) |
| Sensors | 2D LiDAR (deck front), IMU (centre), RGB-D camera (front face) |
