# Snapshot of the whole robot, published by the mission manager on /kestrel/robot_state (about 2 Hz).
# This is the single message the Mission Control web app needs to draw its status bar.

std_msgs/Header header

# ---- Operating mode ----
uint8 MODE_IDLE = 0
uint8 MODE_MANUAL = 1        # teleoperation
uint8 MODE_AUTONOMOUS = 2    # executing a mission
uint8 MODE_DOCKING = 3
uint8 MODE_ESTOP = 4         # emergency stop latched
uint8 MODE_FAULT = 5         # unrecoverable error, needs an operator
uint8 mode

# ---- Health summary ----
uint8 HEALTH_OK = 0
uint8 HEALTH_WARN = 1
uint8 HEALTH_ERROR = 2
uint8 health
string[] active_faults       # human-readable, e.g. "lidar: no data for 2.0 s"

# ---- Where the robot believes it is (map frame) ----
geometry_msgs/Pose pose
float32 localization_confidence   # 0.0 (lost) .. 1.0 (certain)

# ---- Power ----
sensor_msgs/BatteryState battery

# ---- Current work ----
string current_mission_id    # empty when idle
string current_step          # e.g. "GOTO shelf_B3"
