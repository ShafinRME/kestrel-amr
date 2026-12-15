# ADR 0012: Box and pallet detection with a YOLO model trained on synthetic data

- **Status:** accepted (Day 12, 2026-12-15)
- **Context:** the robot should know where boxes and pallets are (for picking, and to tell a
  movable obstacle from a wall). It has an RGB-D camera (320 x 240, 10 Hz) and no GPU.

## Decisions

1. **Synthetic, auto-labelled data, no hand labelling.** `ml/make_dataset_worlds.py` builds 5
   randomized worlds (26 objects each: box sizes and shades, pallet types, boxes stacked on
   pallets, light level). `ml/capture_dataset.py` teleports the robot to 150 viewpoints per world
   and labels each image by projecting every object's 3D box with the robot's *ground-truth* pose
   and the camera intrinsics; a label is kept only if the depth image confirms the object is
   visible (not behind a rack). 750 images, ~1,050 box and ~520 pallet labels, checked visually.
2. **YOLO11n (Ultralytics), fine-tuned from COCO weights on CPU at 320 px.** Split **by world**:
   world ds_105 is held out, so validation measures a scene layout never seen in training
   (a random image split would leak near-duplicate views).
3. **ONNX Runtime on the robot, not PyTorch.** The exported model is 10 MB, needs only
   `onnxruntime` (~15 MB), and runs in 29 ms per frame on the CPU. Pre/post-processing
   (letterbox, decode, class-wise NMS) is our own code and unit-tested.
4. **3D from depth:** median depth of the middle half of each box, back-projected through the
   intrinsics, transformed to `map` at the image stamp (TF-wait queue, as in tag_localizer).
   Output `/objects/detections` (vision_msgs/Detection3DArray) and `/objects/image`.
5. **Licensing:** Ultralytics is AGPL-3.0 and its authors consider trained weights covered, so
   `kestrel_perception/ml/` (scripts + model) is AGPL-3.0; the rest of the repo stays MIT and
   only loads the ONNX file.

## Evidence

| Measure | Result |
|---|---|
| held-out world (150 images) | mAP50 0.978, mAP50-95 0.868, precision 0.958, recall 0.955 |
| `detection_check.py` in the normal warehouse (its clutter never in training), 6 viewpoints, ~30 frames each | recall 1.00, precision 1.00, mean position error 0.01 m |
| inference | 29 ms / frame on CPU (ONNX Runtime, 2 threads) |

## Lessons

1. **Label from geometry, but verify with depth.** Projection alone labels objects hidden behind
   racks; the depth check removes them. Drawing labels on sample images caught nothing wrong.
2. **A venv with `--system-site-packages` mixes numpy 2 (venv) with system packages built for
   numpy 1** (matplotlib, scipy) and training failed at import. Install those into the venv too.
3. **One simulator at a time.** A user test and a background capture killed each other (every
   test starts by stopping all ROS processes); scripts now take a lock and refuse to start.
4. **Startup can hang on DDS discovery** (a lifecycle service never found). The test harness
   restarts bringup once after 4 min; it recovered twice on Day 12.

## Limits / next

- Two of eight viewpoints could not be reached by Nav2 (objects near racks); they were skipped,
  not scored.
- Sim-to-real: real cardboard, wrapping and lighting differ; a real dataset would need a few
  hundred labelled photos for fine-tuning.
