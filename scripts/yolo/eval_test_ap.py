#!/usr/bin/env python3
"""Before-vs-After AP on the UNCHANGED disaster_416 test split for several weights.

Runs Ultralytics val (split=test) with each weight against the pilot yaml (its test split symlinks the
baseline build_v3_clean test 100% unchanged) and prints per-class AP@50, mAP@50 and mAP@50-95.

Run inside the ROS container:
  python3 scripts/yolo/eval_test_ap.py \
      --data /hdd/datasets/disaster_416/build_pilot_indoor_v1/disaster_416_pilot_indoor_v1.yaml \
      --weights /hdd/datasets/disaster_416/runs/v3_clean_cos_lr003/weights/best.pt \
                /hdd/datasets/disaster_416/runs/v4_pilot_chair_backpack/weights/best.pt \
      --json ap_report.json
"""
from __future__ import annotations

import argparse
import json
from typing import Dict


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True)
    ap.add_argument('--weights', nargs='+', required=True)
    ap.add_argument('--split', default='test')
    ap.add_argument('--imgsz', type=int, default=416)
    ap.add_argument('--device', default='0')
    ap.add_argument('--json')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    from ultralytics import YOLO
    report: Dict[str, object] = {'data': args.data, 'split': args.split, 'models': {}}
    for w in args.weights:
        m = YOLO(w)
        r = m.val(data=args.data, split=args.split, imgsz=args.imgsz, device=args.device, verbose=False)
        names = [str(v) for v in (m.names[i] for i in range(len(m.names)))]
        p, rec, ap50, ap5095 = r.mean_results()
        per_cls = {names[i]: round(float(r.class_result(i)[2]), 4) for i in range(len(names))}
        entry = {'weights': w,
                 'per_class_ap50': per_cls,
                 'mAP50': round(float(ap50), 4), 'mAP50_95': round(float(ap5095), 4),
                 'precision': round(float(p), 4), 'recall': round(float(rec), 4)}
        report['models'][w] = entry
        print(json.dumps(entry, indent=1))
    text = json.dumps(report, indent=1)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            fh.write(text)
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
