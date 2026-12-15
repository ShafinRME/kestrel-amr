#!/usr/bin/env python3
"""
Train YOLO on the synthetic Kestrel dataset and export it to ONNX (run in the ~/kestrel-ml venv).

    ~/kestrel-ml/bin/python train_yolo.py --data ~/kestrel_data/yolo --val-world ds_105

Splits by world, not by image: every image of the held-out world goes to validation, so the score
measures generalisation to a scene layout the model never saw (images of one world are
correlated; a random split would overstate accuracy). Starts from the pretrained YOLO11n weights
(fine-tuning), trains on CPU at 320 px (the camera's resolution), and exports
models/kestrel_yolo.onnx (opset 12, fixed 320 x 320 input) for ONNX Runtime on the robot.

This directory (ml/) uses Ultralytics YOLO and is therefore AGPL-3.0 (see ml/README.md).
"""
import argparse
import json
import os
import shutil

CLASSES = ['box', 'pallet']


def split_by_world(data, val_world):
    """Write train.txt / val.txt image lists; return their paths and counts."""
    images = sorted(os.listdir(os.path.join(data, 'images')))
    val = [f for f in images if f.startswith(val_world + '_')]
    train = [f for f in images if not f.startswith(val_world + '_')]
    if not val or not train:
        raise SystemExit(f'split failed: {len(train)} train, {len(val)} val images')
    paths = {}
    for name, files in (('train', train), ('val', val)):
        paths[name] = os.path.join(data, f'{name}.txt')
        with open(paths[name], 'w') as f:
            f.write(''.join(os.path.join(data, 'images', x) + '\n' for x in files))
    return paths, len(train), len(val)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--data', default='~/kestrel_data/yolo')
    ap.add_argument('--val-world', default='ds_105')
    ap.add_argument('--epochs', type=int, default=50)
    ap.add_argument('--imgsz', type=int, default=320)
    ap.add_argument('--weights', default='yolo11n.pt')
    a = ap.parse_args(argv)
    data = os.path.expanduser(a.data)
    paths, n_train, n_val = split_by_world(data, a.val_world)
    yaml_path = os.path.join(data, 'kestrel.yaml')
    with open(yaml_path, 'w') as f:
        f.write(f"path: {data}\ntrain: {paths['train']}\nval: {paths['val']}\n"
                'names:\n' + ''.join(f'  {i}: {c}\n' for i, c in enumerate(CLASSES)))
    print(f'train {n_train} images, val {n_val} images ({a.val_world} held out)')

    from ultralytics import YOLO
    model = YOLO(a.weights)
    model.train(data=yaml_path, epochs=a.epochs, imgsz=a.imgsz, batch=16, device='cpu',
                workers=4, patience=15, project=os.path.join(data, 'runs'), name='kestrel',
                exist_ok=True, plots=True, verbose=False,
                # Sim images: no colour or geometry distortions beyond what a real camera adds.
                hsv_h=0.01, hsv_s=0.4, hsv_v=0.4, degrees=0.0, flipud=0.0, fliplr=0.5,
                mosaic=1.0, scale=0.3)
    best = YOLO(os.path.join(data, 'runs', 'kestrel', 'weights', 'best.pt'))
    metrics = best.val(data=yaml_path, imgsz=a.imgsz, device='cpu', verbose=False)
    onnx = best.export(format='onnx', imgsz=a.imgsz, opset=12, simplify=True, dynamic=False)
    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'models')
    os.makedirs(out_dir, exist_ok=True)
    shutil.copy(onnx, os.path.join(out_dir, 'kestrel_yolo.onnx'))
    per_class = {c: round(float(metrics.box.maps[i]), 3) for i, c in enumerate(CLASSES)}
    report = {'train_images': n_train, 'val_images': n_val, 'val_world': a.val_world,
              'epochs': a.epochs, 'imgsz': a.imgsz, 'weights': a.weights,
              'mAP50': round(float(metrics.box.map50), 3),
              'mAP50_95': round(float(metrics.box.map), 3),
              'precision': round(float(metrics.box.mp), 3),
              'recall': round(float(metrics.box.mr), 3), 'mAP50_95_per_class': per_class}
    with open(os.path.join(out_dir, 'kestrel_yolo.json'), 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report, indent=1))
    print('TRAINING DONE')


if __name__ == '__main__':
    main()
