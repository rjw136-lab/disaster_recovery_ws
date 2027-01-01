#!/usr/bin/env python3
"""False positives of the onboard NCNN model on frames that hold no obstacle and no person.

Feed it frames of empty corridors and reflective floors in time order (a collect_tb3_frames.py session, or any
folder sorted by file name). For each confidence threshold it reports the detections per frame, the share of
frames with at least one detection and the number of detections that would reach the map: a detection persisting
over min_hits consecutive frames (same class, box IoU >= --track-iou with the previous frame), the image-space
stand-in for the onboard node's min_publish_hits rule. Every detection on such frames is a false positive.

The model runs with pure ncnn in FP32 (as on the robot), so it needs the ncnn Python package, e.g.
  PYTHONPATH=/hdd/pydeps/ncnn_export:src/disaster_recovery python3 scripts/yolo/eval_empty_scene_fp.py \
      --model-dir <run>/weights/best_ncnn_model --frames <session>/images --json fp_report.json
"""
import argparse
import glob
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence

import numpy as np


def box_iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """IoU matrix of xyxy boxes a (N, 4) and b (M, 4)."""
    iw = np.clip(np.minimum(a[:, None, 2], b[None, :, 2]) - np.maximum(a[:, None, 0], b[None, :, 0]), 0.0, None)
    ih = np.clip(np.minimum(a[:, None, 3], b[None, :, 3]) - np.maximum(a[:, None, 1], b[None, :, 1]), 0.0, None)
    inter = iw * ih
    area_a = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    area_b = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return np.asarray(inter / np.maximum(area_a[:, None] + area_b[None, :] - inter, 1e-9))


def count_persistent_tracks(frames: Sequence[np.ndarray], min_hits: int, iou_thres: float) -> int:
    """Tracks reaching min_hits consecutive frames; frames hold (K, 6) rows of x1, y1, x2, y2, conf, cls.

    A detection continues the track of the previous frame's detection with the same class and the highest IoU
    (>= iou_thres, each previous detection continued at most once); otherwise it starts a track. A track that
    misses a frame ends. Each track counts once, when its hit count reaches min_hits.
    """
    prev = np.zeros((0, 6), np.float32)
    prev_hits: List[int] = []
    reached = 0
    for det in frames:
        hits = [1] * len(det)
        if len(prev) and len(det):
            iou = box_iou(det[:, :4], prev[:, :4])
            iou[det[:, None, 5] != prev[None, :, 5]] = 0.0
            taken = set()
            for i in np.argsort(-iou.max(axis=1), kind="stable"):
                for j in np.argsort(-iou[i], kind="stable"):
                    if iou[i, j] < iou_thres:
                        break
                    if int(j) not in taken:
                        taken.add(int(j))
                        hits[int(i)] = prev_hits[int(j)] + 1
                        break
        reached += sum(1 for h in hits if h == min_hits)
        prev, prev_hits = det, hits
    return reached


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model-dir", required=True, help="NCNN model folder with export_manifest.json")
    ap.add_argument("--frames", required=True, help="folder of frames (jpg/png) in time order by file name")
    ap.add_argument("--conf", default="0.25,0.40,0.50", help="comma-separated confidence thresholds")
    ap.add_argument("--iou", type=float, default=0.7, help="NMS IoU threshold")
    ap.add_argument("--min-hits", type=int, default=3, help="consecutive frames before a detection is published")
    ap.add_argument("--track-iou", type=float, default=0.3)
    ap.add_argument("--threads", type=int, default=2, help="ncnn threads (2 on the robot)")
    ap.add_argument("--json", help="write the report here")
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    from ncnn_runner import NcnnDetector

    detector = NcnnDetector(args.model_dir, threads=args.threads)
    paths = sorted(p for ext in ("*.jpg", "*.jpeg", "*.png") for p in glob.glob(os.path.join(args.frames, ext)))
    if not paths:
        raise SystemExit(f"no frames in {args.frames}")
    thresholds = [float(c) for c in args.conf.split(",")]
    lowest = min(thresholds)
    per_frame = [detector.detect_path(p, conf_thres=lowest, iou_thres=args.iou) for p in paths]
    report: Dict[str, Any] = {"model_dir": os.path.abspath(args.model_dir), "frames": len(paths),
                              "min_hits": args.min_hits, "track_iou": args.track_iou, "by_conf": {}}
    for c in thresholds:
        kept = [d[d[:, 4] > c] for d in per_frame]
        n_det = sum(len(d) for d in kept)
        report["by_conf"][f"{c:.2f}"] = {
            "detections": n_det,
            "per_frame": n_det / len(paths),
            "frames_with_detection": sum(1 for d in kept if len(d)) / len(paths),
            "by_class": {detector.names[k]: int(sum(int(np.sum(d[:, 5] == k)) for d in kept))
                         for k in sorted(detector.names)},
            "published_tracks": count_persistent_tracks(kept, args.min_hits, args.track_iou),
        }
    text = json.dumps(report, indent=2)
    print(text)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
