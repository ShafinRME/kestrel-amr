# ADR 0011: Precise docking on the charger's AprilTag

- **Status:** accepted (Day 11, 2026-12-15)
- **Context:** charging contacts need the robot square to the dock within about 1-2 cm and 2 deg.
  Nav2 + AMCL reach a goal to ~5-10 cm; the dock itself is an obstacle Nav2 keeps 0.5 m away from.

## Decisions

1. **Our own `dock_server` with a `kestrel_interfaces/Dock` action** (`/kestrel/dock`, goal
   `undock`, feedback `phase` + distance), so the mission manager can call it as one step.
   Considered: Nav2's `opennav_docking` (installed). It is the production choice for a real
   product; writing it here shows the control and estimation work, and the phases map one-to-one.
2. **Tag 5 on the dock face**, level with the camera (0.16 m tag, z 0.15 m). The wall tag above the
   dock leaves the camera's vertical field of view in the last half metre.
3. **Phases:** STAGING (Nav2 to 1.2 m in front) -> SEARCHING (tag 5 in view) -> APPROACHING (visual
   servo to a pre-dock pose 0.35 m out) -> FINAL (straight on odometry; the camera is on the robot's
   front face and cannot see a tag at a few cm). Undock: straight back 0.5 m.
4. **Servo in the odom frame:** each detection gives `T_odom_tag` at the image stamp; the controller
   drives the 20 Hz odom pose to the target derived from it, so it is smooth between 10 Hz frames
   and unaffected by AMCL corrections (odom never jumps).
5. **Two-mode go-to-pose law:** the polar law (rho, alpha, beta) far away, then within 2 cm stop
   translating and turn to the final heading only. The final blind distance comes from the last
   tag measurement at the pre-dock pose, not from assuming the robot stopped exactly there.
6. **Safety while Nav2 is idle:** the dock server drives `/diff_drive_controller/cmd_vel` directly
   (the collision monitor's stop box would stop it next to the dock) and checks a +-20 deg LiDAR
   corridor itself: anything clearly nearer than the dock face aborts.

## Evidence (`dock_check.py`, ground truth, 4 trials from 3 starts)

| Start | Gap to dock face | Lateral | Yaw | Undock |
|---|---|---|---|---|
| spawn | 2.2 cm | -0.3 cm | +0.27 deg | 0.51 m |
| north-east | 1.6 cm | +0.2 cm | -0.39 deg | 0.50 m |
| south-east | 2.1 cm | +0.2 cm | -0.15 deg | 0.52 m |
| north-east | 0.9 cm | +0.3 cm | -0.40 deg | 0.51 m |

Target gap 1.5 cm, pass 0.3-3 cm; lateral <= 1.5 cm; yaw <= 2 deg. 23-30 s per dock.

## Lessons

1. **The polar go-to-pose law has a singularity at rho -> 0.** Logged once a second, the approach
   was within +-3 deg down to 2 cm; below 1 cm a few mm of tag jitter swung the bearing by
   +-60 deg, the robot spun in place and turned until the tag left the image (2 of 3 trials).
   Fix: arrive-then-align. A unit test now re-measures the target with +-4 mm noise every step.
2. **Measure the last blind distance, don't assume it.** Driving a fixed 0.35 m after "arriving"
   carried the arrival tolerance into the gap (1.6 vs 3.4 cm). Using the tag at the pre-dock pose
   made the gap 0.9-2.2 cm.
3. **Log what the controller sees before changing it.** The failure looked like a lost tag; the log
   showed a control-law problem with a perfectly good tag.

## Limits / next

- No charging-contact sensing in sim: "docked" is geometric. On hardware, confirm with the charger
  current and retry the final approach if absent.
- The mission manager (Day 13) will call `/kestrel/dock` as its DOCK step.
