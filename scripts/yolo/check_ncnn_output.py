#!/usr/bin/env python3
"""Check an exported NCNN model before it goes to the robot.

1. Shape: the output blob, as pure ncnn returns it, must normalise to (anchors, 4+nc) for imgsz 416 (3549 rows).
2. FP32 fidelity: the ncnn output must match the PyTorch weights' raw one-to-many output on the same input
   (end2end off, as in the export), within --max-box-diff pixels and --max-score-diff.
3. Decoding: onboard_yolo_decode on the ncnn output must give the boxes Ultralytics' own NMS gives for the same
   NCNN model (same class, IoU >= 0.95, confidence within 1e-3).
Exit status 0 only when all three hold on every frame.

  YOLO_AUTOINSTALL=False PYTHONPATH=/hdd/pydeps/ncnn_export python3 scripts/yolo/check_ncnn_output.py \
      --model-dir <run>/weights/best_ncnn_model --weights <run>/weights/best.pt --frames <folder> --num 30
"""
import argparse
import glob
import json
import os
import sys
from typing import Any, Dict, List, Optional

import cv2
import numpy as np


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model-dir", required=True)
    ap.add_argument("--weights", required=True, help="the .pt the model was exported from")
    ap.add_argument("--frames", required=True, help="folder of jpg/png frames")
    ap.add_argument("--num", type=int, default=30, help="frames to check (evenly spaced over the folder)")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.7)
    ap.add_argument("--threads", type=int, default=2)
    ap.add_argument("--max-box-diff", type=float, default=0.05, help="pixels at 416")
    ap.add_argument("--max-score-diff", type=float, default=1e-3)
    ap.add_argument("--json", help="write the report here")
    return ap.parse_args(argv)


def torch_raw_model(weights: str) -> Any:
    """The PyTorch model in the state the NCNN export traces: fused, eval, end2end off, Detect in export mode."""
    from ultralytics import YOLO
    from ultralytics.nn.modules.head import Detect

    model = YOLO(weights).model.float().eval().fuse()
    if hasattr(model, "end2end"):
        model.end2end = False
    for module in model.modules():
        if isinstance(module, Detect):
            module.export = True
            module.format = "ncnn"
            module.dynamic = False
    return model


def match_boxes(ours: np.ndarray, ref: np.ndarray) -> int:
    """Boxes of ref matched by a box of ours with the same class, IoU >= 0.95 and confidence within 1e-3."""
    from eval_empty_scene_fp import box_iou

    if len(ours) == 0 or len(ref) == 0:
        return 0
    iou = box_iou(ref[:, :4], ours[:, :4])
    ok = (iou >= 0.95) & (ref[:, None, 5] == ours[None, :, 5]) & (np.abs(ref[:, None, 4] - ours[None, :, 4]) < 1e-3)
    return int(np.sum(ok.any(axis=1)))


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    import torch
    from ultralytics import YOLO

    from ncnn_runner import NcnnDetector, dec, preprocess

    det = NcnnDetector(args.model_dir, threads=args.threads)
    model = torch_raw_model(args.weights)
    ref_ncnn = YOLO(args.model_dir, task="detect")
    paths = sorted(p for ext in ("*.jpg", "*.jpeg", "*.png") for p in glob.glob(os.path.join(args.frames, ext)))
    if not paths:
        raise SystemExit(f"no frames in {args.frames}")
    paths = [paths[int(i)] for i in np.linspace(0, len(paths) - 1, min(args.num, len(paths)))]
    rows = dec.anchor_count(det.imgsz)
    report: Dict[str, Any] = {"model_dir": os.path.abspath(args.model_dir), "frames": len(paths),
                              "raw_shapes": [], "expected": [rows, 4 + det.nc], "max_box_diff": 0.0,
                              "max_score_diff": 0.0, "ref_boxes": 0, "matched": 0, "our_boxes": 0}
    ok = True
    for p in paths:
        bgr = cv2.imread(p, cv2.IMREAD_COLOR)
        if bgr is None:
            raise SystemExit(f"cannot read {p}")
        chw, lb = preprocess(bgr, det.imgsz)
        raw_ncnn = det.raw(chw)
        if list(raw_ncnn.shape) not in report["raw_shapes"]:
            report["raw_shapes"].append(list(raw_ncnn.shape))
        try:
            got = dec.normalize_raw_output(raw_ncnn, det.nc, det.imgsz)
        except ValueError as e:
            print(f"{p}: {e}", file=sys.stderr)
            ok = False
            continue
        with torch.no_grad():
            y = model(torch.from_numpy(chw)[None])
        y = y[0] if isinstance(y, (list, tuple)) else y
        want = dec.normalize_raw_output(y.cpu().numpy(), det.nc, det.imgsz)
        report["max_box_diff"] = max(report["max_box_diff"], float(np.abs(got[:, :4] - want[:, :4]).max()))
        report["max_score_diff"] = max(report["max_score_diff"], float(np.abs(got[:, 4:] - want[:, 4:]).max()))
        h, w = bgr.shape[:2]
        ours = dec.decode_detections(got, args.conf, args.iou, lb, w, h, max_det=300)
        r = ref_ncnn.predict(bgr, imgsz=det.imgsz, conf=args.conf, iou=args.iou, max_det=300, verbose=False)[0]
        ref = np.concatenate([r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy()[:, None],
                              r.boxes.cls.cpu().numpy()[:, None]], axis=1)
        report["ref_boxes"] += len(ref)
        report["our_boxes"] += len(ours)
        report["matched"] += match_boxes(ours, ref)
    ok = ok and report["max_box_diff"] <= args.max_box_diff and report["max_score_diff"] <= args.max_score_diff
    ok = ok and report["matched"] == report["ref_boxes"] == report["our_boxes"]
    report["pass"] = ok
    text = json.dumps(report, indent=2)
    print(text)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            f.write(text)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
