#!/usr/bin/env python3
"""Pseudo-label people in images that were annotated for something else (ORG obstacle frames).

ORG frames contain bystanders without a person box. Training on them as-is would teach the
detector that people are background, so a large COCO detector marks them first and
``build_disaster_416.py --org-person pseudo|exclude`` either adds the boxes or drops the frames.

Needs Ultralytics + a GPU, i.e. run it inside the training container::

    docker exec -it jwroh_ros2_humble bash -lc 'cd /ws/disaster_recovery_ws && \
      python3 scripts/dataset/pseudo_label_persons.py \
        --images /hdd/datasets/disaster_416/_staging/org/images \
        --out /hdd/datasets/disaster_416/_staging/org_person_pseudo'

Output: ``labels/<stem>.txt`` for every image (YOLO, ``--class-id`` default 1, empty = nobody),
``pseudo_report.json`` and ``viz/`` previews of frames with people.
"""
from __future__ import annotations

import argparse
import json
import os
import sys


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--images', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--model', default='yolo26x.pt', help='COCO detector (person = class 0)')
    p.add_argument('--conf', type=float, default=0.40)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--batch', type=int, default=32)
    p.add_argument('--device', default='0')
    p.add_argument('--class-id', type=int, default=1, help='class id written for person boxes')
    p.add_argument('--min-box-px', type=float, default=6.0, help='ignore detections thinner/shorter than this')
    p.add_argument('--viz', type=int, default=40)
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    import cv2
    from ultralytics import YOLO

    files = sorted(f for f in os.listdir(args.images) if f.lower().endswith(('.jpg', '.jpeg', '.png')))
    os.makedirs(os.path.join(args.out, 'labels'), exist_ok=True)
    if args.viz:
        os.makedirs(os.path.join(args.out, 'viz'), exist_ok=True)
    model = YOLO(args.model)
    n_frames_with = n_boxes = n_viz = 0
    confs = []
    for i in range(0, len(files), args.batch):
        chunk = [os.path.join(args.images, f) for f in files[i:i + args.batch]]
        results = model.predict(chunk, imgsz=args.imgsz, conf=args.conf, classes=[0], device=args.device,
                                verbose=False)
        for path, res in zip(chunk, results):
            h, w = res.orig_shape
            lines = []
            for (x0, y0, x1, y1), c in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist()):
                if (x1 - x0) < args.min_box_px or (y1 - y0) < args.min_box_px:
                    continue
                lines.append(f'{args.class_id} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} '
                             f'{(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n')
                confs.append(round(float(c), 3))
            stem = os.path.splitext(os.path.basename(path))[0]
            with open(os.path.join(args.out, 'labels', f'{stem}.txt'), 'w') as fh:
                fh.writelines(lines)
            if lines:
                n_frames_with += 1
                n_boxes += len(lines)
                if n_viz < args.viz:
                    cv2.imwrite(os.path.join(args.out, 'viz', f'{stem}.jpg'), res.plot())
                    n_viz += 1
        print(f'{min(i + args.batch, len(files))}/{len(files)} frames, {n_frames_with} with people', flush=True)
    report = {'images': args.images, 'model': args.model, 'conf': args.conf, 'imgsz': args.imgsz,
              'frames': len(files), 'frames_with_person': n_frames_with, 'person_boxes': n_boxes,
              'conf_hist': {f'{b / 10:.1f}': sum(1 for c in confs if b / 10 <= c < (b + 1) / 10) for b in range(10)}}
    with open(os.path.join(args.out, 'pseudo_report.json'), 'w') as fh:
        json.dump(report, fh, indent=2)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
