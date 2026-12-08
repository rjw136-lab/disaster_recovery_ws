#!/usr/bin/env python3
"""Before-vs-After replay of the 2026-12-08 field incident windows through the onboard pipeline.

Reads the recovered incident video, turns each frame upright with the onboard rotate_frame (yaml rotation_angle), runs
the NCNN FP32 detector, and for class 0 (low_obstacle) reports per window: frames and detections at conf >= 0.30,
max conf, raw conf >= 0.05 diagnostic detections, and the GroundGuards pass rate (project_box on the box bottom
centre with the node's fitted intrinsics/extrinsics/guards from config/onboard_yolo_params.yaml).

Frame indices equal blackbox CSV row indices (watermark-verified 2026-12-08); windows below use those rows:
backpack approach 19:34:53.0-19:34:56.9 == rows 2047-2101, chair legs 19:35:41.9-19:35:44.1 == rows 2755-2785.

Run inside the ROS container (ncnn + ROS runtime live there):
  source /opt/ros/humble/setup.bash
  PYTHONPATH=/hdd/pydeps/ncnn_export:/ws/disaster_recovery_ws/src/disaster_recovery \
      python3 scripts/yolo/eval_incident_windows.py \
      --model-dir /hdd/datasets/disaster_416/runs/v3_clean_cos_lr003/weights/best_ncnn_model \
      --video /ws/disaster_recovery_ws/benchmark_results/field_incidents/ \
          session_20261208_193232/incident_video_recovered.mp4 \
      --window backpack,2047,2101 --window chair,2755,2785 --step 6 --json out.json
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict

import cv2
import numpy as np
import yaml

from disaster_recovery.onboard_yolo_geometry import (CameraExtrinsics, CameraIntrinsics,
                                                     GroundGuards, GroundProjector, rotate_frame)
from ncnn_runner import NcnnDetector

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_PARAMS = os.path.join(REPO, 'src', 'disaster_recovery', 'config', 'onboard_yolo_params.yaml')


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model-dir', required=True, help='NCNN FP32 model folder (export_manifest.json)')
    ap.add_argument('--video', required=True)
    ap.add_argument('--window', action='append', default=[], help='name,start_row,end_row (repeatable)')
    ap.add_argument('--step', type=int, default=6, help='frame stride (~2.4 fps real time at ~14.5 rows/s)')
    ap.add_argument('--conf', type=float, default=0.30)
    ap.add_argument('--raw-conf', type=float, default=0.05)
    ap.add_argument('--iou', type=float, default=0.70)
    ap.add_argument('--params-yaml', default=DEFAULT_PARAMS)
    ap.add_argument('--threads', type=int, default=2)
    ap.add_argument('--json', help='write the report here')
    return ap.parse_args(argv)


def read_rotation(params_yaml: str) -> int:
    with open(params_yaml, encoding='utf-8') as fh:
        doc = yaml.safe_load(fh)
    p = doc['onboard_yolo_ncnn_node']['ros__parameters']
    rotation = int(p['rotation_angle'])
    return rotation if rotation in (90, 180, 270) else 0


def build_projector(params_yaml: str, rotation: int) -> GroundProjector:
    with open(params_yaml, encoding='utf-8') as fh:
        doc = yaml.safe_load(fh)
    p = doc['onboard_yolo_ncnn_node']['ros__parameters']
    return GroundProjector(
        CameraIntrinsics(fx=float(p['fx']), fy=float(p['fy']), cx=float(p['cx']), cy=float(p['cy']),
                         width=int(p['image_width']), height=int(p['image_height'])),
        [float(c) for c in p['dist_coeffs']],
        CameraExtrinsics(height_m=float(p['camera_height_m']), pitch_deg=float(p['camera_pitch_deg']),
                         yaw_deg=float(p['camera_yaw_deg']), offset_x_m=float(p['camera_offset_x_m']),
                         offset_y_m=float(p['camera_offset_y_m']), roll_deg=float(p['camera_roll_deg'])),
        GroundGuards(min_depression_deg=float(p['min_depression_deg']), min_range_m=float(p['min_range_m']),
                     max_range_m=float(p['max_range_m']), bottom_margin_px=int(p['bottom_margin_px'])),
        rotation_deg=rotation)


def eval_window(det: NcnnDetector, projector: GroundProjector, cap: cv2.VideoCapture, start: int, end: int,
                step: int, conf: float, raw_conf: float, rotation: int, upright_w: int,
                upright_h: int) -> Dict[str, object]:
    frames_with_ge = 0
    det_ge = 0
    det_raw = 0
    max_conf = 0.0
    pass_ge = 0
    reasons: Dict[str, int] = {'horizon': 0, 'range': 0}
    truncated = 0
    sampled = 0
    for idx in range(start, end + 1, step):
        cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
        ok, bgr = cap.read()
        if not ok:
            continue
        sampled += 1
        upright = rotate_frame(bgr, rotation)
        dets = det.detect(upright, conf_thres=raw_conf, iou_thres=0.70)
        cls0 = dets[dets[:, 5] == 0] if len(dets) else np.zeros((0, 6), np.float32)
        det_raw += int(len(cls0))
        if len(cls0):
            max_conf = max(max_conf, float(cls0[:, 4].max()))
        ge = cls0[cls0[:, 4] >= conf] if len(cls0) else cls0
        det_ge += int(len(ge))
        if len(ge):
            frames_with_ge += 1
        for row in ge:
            pt, reason = projector.project_box(row[:4], upright_w, upright_h)
            if pt is None:
                reasons[reason] = reasons.get(reason, 0) + 1
            else:
                pass_ge += 1
                if pt.truncated:
                    truncated += 1
    return {'rows': f'{start}-{end}', 'frames_sampled': sampled, 'frames_with_conf_ge': frames_with_ge,
            'detections_ge': det_ge, 'max_conf': round(max_conf, 4), 'detections_raw_ge': det_raw,
            'guards_pass': pass_ge, 'guards_fail': reasons, 'truncated': truncated,
            'pass_rate': round(pass_ge / det_ge, 4) if det_ge else None}


def main(argv=None) -> int:
    args = parse_args(argv)
    detector = NcnnDetector(args.model_dir, threads=args.threads)
    rotation = read_rotation(args.params_yaml)
    projector = build_projector(args.params_yaml, rotation)
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit(f'video yok: {args.video}')
    # original frames are 640x480; rotate_frame(bgr, rotation) turns them upright 480x640
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    upright_w, upright_h = h, w
    report: Dict[str, object] = {'model_dir': os.path.abspath(args.model_dir), 'video': args.video,
                                 'step': args.step, 'conf': args.conf, 'raw_conf': args.raw_conf,
                                 'windows': {}}
    for spec in args.window:
        name, s, e = spec.split(',')
        report['windows'][name] = eval_window(detector, projector, cap, int(s), int(e), args.step,
                                              args.conf, args.raw_conf, rotation, upright_w, upright_h)
    cap.release()
    text = json.dumps(report, indent=1, ensure_ascii=False)
    print(text)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            fh.write(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
