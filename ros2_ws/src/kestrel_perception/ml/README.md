# ml/: synthetic dataset and YOLO training (AGPL-3.0)

**Licence:** this directory uses [Ultralytics YOLO](https://github.com/ultralytics/ultralytics),
which is AGPL-3.0, and Ultralytics considers trained weights covered by it. So everything in
`ml/` (scripts and `models/`) is **AGPL-3.0**. The rest of the repository stays MIT; the runtime
detector (`scripts/object_detector.py`) only loads the exported ONNX file with ONNX Runtime.

## Pipeline

1. `make_dataset_worlds.py`: randomized warehouse worlds (boxes, pallets, stacks, light levels).
2. `capture_dataset.py` (run by `scripts/day12_capture.sh`): teleport the robot to random
   viewpoints, auto-label by projecting each object's 3D box with the camera intrinsics and the
   robot's ground-truth pose, keep a label only if the depth image confirms the object is visible.
3. `train_yolo.py`: fine-tune YOLO11n at 320 px on CPU, held-out world for validation, export
   `models/kestrel_yolo.onnx` + `models/kestrel_yolo.json` (scores).

```
bash /mnt/e/Kestrel-AMR/scripts/setup_ml.sh                  # once: ~/kestrel-ml venv
python3 ml/make_dataset_worlds.py --out ~/kestrel_data/worlds
bash /mnt/e/Kestrel-AMR/scripts/day12_capture.sh 150
~/kestrel-ml/bin/python ml/train_yolo.py --data ~/kestrel_data/yolo --val-world ds_105
```
