# ADR 0013: Mission manager

- **Status:** accepted (Day 13, 2026-12-15)
- **Context:** Days 7-12 gave separate capabilities (Nav2 goals, docking, item detection). An
  operator (or the web app) needs one call that runs a whole warehouse job, reports progress, can
  be canceled, and stops on an emergency stop.

## Decisions

1. **One action, `/kestrel/execute_mission` (ExecuteMission), one mission at a time.** Steps:
   GOTO (Nav2 NavigateToPose, one retry), DOCK / UNDOCK (`/kestrel/dock`, Day 11), VERIFY_ITEM
   (`/objects/detections`, Day 12: the class within 3.5 m in at least half of 2 s of frames),
   WAIT. Feedback per step: index, label, progress, ETA (distance / 0.25 m/s effective speed +
   fixed step times).
2. **Validate the whole mission before moving.** Unknown stations, a DOCK target that is not a
   dock, silly waits and unknown classes are rejected with the step named ("step 2 (GOTO Z9-N):
   unknown station"), in milliseconds instead of halfway through a job.
3. **Station database from the world layout** (16 rack faces, dock_A, staging) plus
   `config/stations.yaml` (inspection spots facing known objects).
4. **Modes and ESTOP:** `/kestrel/set_mode`. ESTOP is always accepted: the current Nav2 / dock
   goal is canceled, zero velocity is sent, the mission aborts, and new missions are refused
   until an operator requests IDLE. AUTONOMOUS / DOCKING are entered only by running a mission.
   `/kestrel/robot_state` (2 Hz) carries mode, pose, current mission and step.
5. **Plain node + action server in Python, logic in `mission_core.py` without ROS** (validation,
   ETA, VERIFY decision, mode rules: unit-tested). A sequence of five step types does not need a
   behaviour tree yet; Nav2 already runs one inside each GOTO.
6. **`send_mission.py "GOTO A1-N; WAIT 2; DOCK dock_A"`** for operators and tests.

## Evidence (`mission_check.py`, ground truth): 5/5

| Scenario | Result |
|---|---|
| typo `GOTO Z9-N` | rejected before moving (0.0 cm) |
| 7-step job (2 shelves, wait, VERIFY box, dock, undock) | completed in 168 s; shelves reached within 1.8-3.9 cm; dock gap 1.2 cm, lateral 0.3 cm |
| VERIFY pallet where there is none | aborted at step 2: "pallet not found here" |
| cancel during GOTO | canceled; robot stopped (0.000 m/s after 2 s) |
| ESTOP during GOTO | aborted, stopped; next mission refused; after IDLE a mission runs |

## Lessons

1. **The check was right and I first blamed it.** The job's GOTO "errors" (2-4 m) looked like a
   snapshot-timing bug in the check; a probe logging ground truth next to every feedback message
   showed Nav2 really stopped 2 m short of the shelf while believing it was there.
2. **The real bug was localization under load.** With camera, tags, YOLO and the mission
   manager the sim runs at ~0.4x and the velocity-only EKF ran 9-21 % ahead of the exact wheel
   odometry (A/B with and without the detector); AMCL could not always pull it back. Fusing the
   wheel odometry's x, y as well keeps the EKF within 3 cm of the truth over a 9 m drive.
   Earlier checks missed it: the 5-shelf regression runs with the camera off.
3. **Time with a wall clock.** The detector logged "0.0 ms" inference: it timed with sim time.
   Real figure under full load: ~110 ms per frame (29 ms with the CPU to itself).
