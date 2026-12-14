# ADR 0010: AprilTags and tag-based localization

- **Status:** accepted (Day 10, 2026-12-14)
- **Context:** docking to a charger needs centimetre accuracy at the end of the approach, and
  AMCL (LiDAR against a map) is a few cm at best and can drift in long symmetric aisles. Fiducial
  markers at known positions give an independent, absolute pose from the camera.

## Decisions

1. **AprilTag 36h11 in the world, generated from the layout.** Tag 0 (0.3 m) on the wall above
   the dock; tags 1-4 (0.2 m) on the west ends of the first rack column. Each tag is a textured
   unit quad (OBJ with explicit UVs, so the image cannot be mirrored) scaled so the black square
   has the nominal size. Textures from OpenCV's `DICT_APRILTAG_36h11` (same codes as the AprilTag
   library). Tags are placed after the random clutter, so the seed-7 world and its saved map are
   unchanged apart from the tags.
2. **Detection with `apriltag_ros`** (C++, the standard Nav2-era node) on the front camera:
   full resolution (decimate 1.0, the image is only 320 x 240), `max_hamming: 0` so no tag is
   ever misread as another, per-tag sizes, PnP pose -> TF `camera_optical_link -> tag_<id>`.
3. **`tag_localizer` (ours):** `T_map_base = T_map_tag * inv(T_cam_tag) * inv(T_base_cam)`,
   closest tag wins, published as `/tag_pose` with a covariance growing with distance. It does
   not touch AMCL yet: it is the independent reference for checking AMCL and for docking.
4. **Range limit proportional to tag size** (11 x size: 2.2 m for 0.2 m tags, 3.3 m for the dock
   tag), roughly "the tag must cover ~20 px". Beyond it the localizer publishes nothing.

## Evidence (`tag_check.py`, ground truth, robot parked)

| Viewpoint | Tag | Distance | Frames used | Position | Heading | AMCL |
|---|---|---|---|---|---|---|
| C1 | 3 | 1.28 m | 100 % | 2.1 cm | 0.78 deg | 3.7 cm |
| A1 | 1 | 1.69 m | 100 % | 2.8 cm | 0.47 deg | 0.9 cm |
| D1 | 4 | 2.01 m | 100 % | 1.7 cm | 0.03 deg | 1.3 cm |
| C1 oblique (26 deg) | 3 | 1.63 m | 100 % | 2.1 cm | 0.27 deg | 1.4 cm |
| dock | 0 | 1.62 m | 100 % | 0.7 cm | 0.00 deg | 2.4 cm |
| dock | 0 | 2.72 m | 100 % | 3.4 cm | 0.31 deg | 0.9 cm |
| B1 (beyond range) | 2 | 2.71 m | 0 % (by design) | - | - | 1.4 cm |

## Lessons

1. **Check the frame convention against the real detector, then pin it in a test.** apriltag_ros's
   tag frame has z out of the tag towards the camera and y down; a sim smoke test measured it and
   `test_matches_what_apriltag_ros_reported_in_sim` keeps it from regressing.
2. **TF lookups at the message stamp race the publisher.** apriltag_ros sends the detection message
   just before the tag TF, so an immediate lookup failed half the time (4.9 of 10 Hz). Detections
   now wait in a short queue (up to 0.5 s) for their TF: 100 % of frames used.
3. **Know the sensor's range, and refuse beyond it.** A 0.2 m tag at 2.7 m (~17 px) gave a pose
   23 cm and 5 deg off (PnP ambiguity). Publishing nothing is better than publishing that.
4. **colcon installs every package under its own prefix**, so `model://kestrel_gazebo/...` needed
   kestrel_gazebo's share directory on `GZ_SIM_RESOURCE_PATH` or the world fails to load.

## Next

- Precise docking: drive to the dock with Nav2, then servo on tag 0 for the last metre.
- Optionally fuse `/tag_pose` into localization (reset AMCL when a tag disagrees strongly).
