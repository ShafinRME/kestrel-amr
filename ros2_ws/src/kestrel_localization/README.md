# kestrel_localization

**Purpose:** state estimation: gyro bias removal, EKF, SLAM mapping, AMCL localization.

**Status:** Day 5 ✅ EKF · Day 6 ✅ slam_toolbox mapping, saved map, AMCL, gyro bias estimator.

![Kestrel warehouse map built by slam_toolbox](../../../docs/images/day06_slam_map.png)

## Pipeline

```
/imu ──► imu_bias_estimator ──► /imu/corrected ─┐
/diff_drive_controller/odom ────────────────────┴─► EKF ──► TF odom → base_footprint
/scan + map ──► slam_toolbox (mapping) or AMCL (saved map) ──► TF map → odom
```

| File | What |
|---|---|
| `config/ekf.yaml`, `launch/ekf.launch.py` | EKF (wheels vx, vy + gyro yaw rate) and the bias estimator |
| `scripts/imu_bias_estimator.py` | zero-velocity update: averages the gyro while the wheels are still, subtracts it |
| `config/slam_mapping.yaml`, `launch/slam.launch.py` | slam_toolbox online-async, 5 cm cells, 12 m range |
| `config/amcl.yaml`, `launch/localization.launch.py` | map_server + AMCL + lifecycle manager; `x y yaw` = initial pose |
| `scripts/save_map.py` | saves the grid (pgm/yaml) and the pose graph; `--world-offset` aligns map = world |
| `maps/kestrel_warehouse.*` | the map of the default world (seed 7) |

## Results (simulation)

| | |
|---|---|
| EKF drift over a 73 m tour | 0.20 m, 1.4° (3.50 m before bias removal + clear lanes) |
| SLAM pose at end of tour | 0.041 m, 0.03° |
| AMCL tracking RMSE | 0.046 m (target < 0.05 m) |
| AMCL global localization | converges in 3.8 s, 0.03 m |

The EKF cannot see straight-line wheel slip (pushing an object). SLAM / AMCL correct it through `map → odom`.
