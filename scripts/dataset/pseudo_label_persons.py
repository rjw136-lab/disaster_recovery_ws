#!/usr/bin/env python3
"""Pseudo-label people in non-person obstacle datasets (ORG frames or Roboflow YOLO exports).

Two modes:
1. Flat image folder (``--images``): ORG frames contain bystanders without a person box. Writes
   ``labels/<stem>.txt`` (class ``--class-id``, default 1, empty = nobody), ``pseudo_report.json`` and ``viz/``.
2. Roboflow export filter + person pseudo-label (``--roboflow-src`` + ``--keep-classes``): filters a multi-class
   Roboflow YOLO export (e.g., ODSR-IHS) down to selected low-obstacle class IDs remapped to ``--low-class-id``
   (default 0), appends COCO person pseudo-labels as ``--class-id`` (default 1), links images across
   ``train``/``valid``/``test``, and writes ``data.yaml`` and ``pseudo_report.json`` ready for
   ``build_disaster_416.py --roboflow``.

Needs Ultralytics + a GPU, i.e. run inside the training container::

    docker exec jwroh_ros2_humble bash -lc 'cd /ws/disaster_recovery_ws && \\
      taskset -c 10-15 python3 scripts/dataset/pseudo_label_persons.py \\
        --roboflow-src /hdd/datasets/disaster_416/sources/roboflow/agv__odsr-ihs__v1 \\
        --keep-classes 2,6,10,12 --project-name odsr-ihs-4cls-pseudo \\
        --model /hdd/models/yolo26x.pt --out /hdd/datasets/disaster_416/_staging/odsr_ihs_4cls_pseudo'
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

import yaml

IMAGE_EXTS = ('.jpg', '.jpeg', '.png')
ROBOFLOW_SPLITS = ('train', 'valid', 'test')

BatchPrediction = Tuple[Tuple[int, int], List[List[float]], List[float]]
BatchPredictor = Callable[[List[str]], List[BatchPrediction]]


def parse_keep_classes(spec: str) -> Set[int]:
    """Parse a comma-separated list of non-negative source class IDs (e.g. '2,6,10,12')."""
    raw = [tok.strip() for tok in spec.split(',') if tok.strip()]
    if not raw:
        raise ValueError('--keep-classes must contain at least one class ID')
    ids: Set[int] = set()
    for tok in raw:
        cid = int(tok)
        if cid < 0:
            raise ValueError(f'negative class ID in --keep-classes: {cid}')
        ids.add(cid)
    return ids


def filter_remap_label_lines(label_path: str, keep_classes: Set[int], low_class_id: int = 0) -> List[str]:
    """Keep boxes/polygons whose source class is in keep_classes and remap their class ID to low_class_id."""
    kept: List[str] = []
    with open(label_path, encoding='utf-8') as fh:
        for ln in fh:
            parts = ln.split()
            if len(parts) < 5 or int(float(parts[0])) not in keep_classes:
                continue
            if len(parts) == 5:
                kept.append(f'{low_class_id} ' + ' '.join(parts[1:5]) + '\n')
            else:
                vals = [float(v) for v in parts[1:]]
                if len(vals) % 2:
                    vals = vals[:-1]
                xs, ys = vals[0::2], vals[1::2]
                x0, y0 = max(0.0, min(xs)), max(0.0, min(ys))
                x1, y1 = min(1.0, max(xs)), min(1.0, max(ys))
                if x1 > x0 and y1 > y0:
                    kept.append(
                        f'{low_class_id} {(x0 + x1) / 2.0:.6f} {(y0 + y1) / 2.0:.6f} '
                        f'{x1 - x0:.6f} {y1 - y0:.6f}\n'
                    )
    return kept


def boxes_to_yolo_lines(xyxy_rows: Sequence[Sequence[float]], orig_shape: Tuple[int, int],
                        class_id: int, min_box_px: float) -> Tuple[List[str], List[int]]:
    """Convert pixel xyxy boxes to normalized YOLO lines, returning (lines, kept_indices)."""
    h, w = orig_shape
    lines: List[str] = []
    kept_idx: List[int] = []
    for idx, box in enumerate(xyxy_rows):
        x0, y0, x1, y1 = float(box[0]), float(box[1]), float(box[2]), float(box[3])
        if (x1 - x0) < min_box_px or (y1 - y0) < min_box_px:
            continue
        lines.append(
            f'{class_id} {(x0 + x1) / 2.0 / w:.6f} {(y0 + y1) / 2.0 / h:.6f} '
            f'{(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n'
        )
        kept_idx.append(idx)
    return lines, kept_idx


def find_image_for_stem(img_dir: str, stem: str) -> Optional[str]:
    """Locate the image matching stem in img_dir across common raster extensions."""
    for ext in IMAGE_EXTS:
        for cand in (ext, ext.upper()):
            path = os.path.join(img_dir, stem + cand)
            if os.path.isfile(path):
                return path
    return None


def _conf_histogram(confs: Sequence[float]) -> Dict[str, int]:
    return {f'{b / 10:.1f}': sum(1 for c in confs if b / 10 <= c < (b + 1) / 10) for b in range(10)}


def _build_roboflow_data_yaml(src_dir: str, out_dir: str, project_name: str) -> Dict[str, Any]:
    rf_meta: Dict[str, Any] = {'workspace': '', 'project': project_name or os.path.basename(os.path.normpath(out_dir)),
                               'version': 1, 'license': ''}
    src_yaml = os.path.join(src_dir, 'data.yaml')
    if os.path.isfile(src_yaml):
        with open(src_yaml, encoding='utf-8') as fh:
            src_doc = yaml.safe_load(fh) or {}
        src_rf = src_doc.get('roboflow')
        if isinstance(src_rf, dict):
            for key in ('workspace', 'version', 'license'):
                if key in src_rf:
                    rf_meta[key] = src_rf[key]
    return {
        'train': '../train/images',
        'val': '../valid/images',
        'test': '../test/images',
        'nc': 2,
        'names': ['low_obstacle', 'person'],
        'roboflow': rf_meta,
    }


def run_roboflow_filter_and_pseudo(
    src_dir: str,
    out_dir: str,
    keep_classes: Set[int],
    predict_batch: BatchPredictor,
    *,
    low_class_id: int = 0,
    person_class_id: int = 1,
    min_box_px: float = 6.0,
    batch: int = 32,
    project_name: str = '',
    model_name: str = '',
    conf: float = 0.40,
    imgsz: int = 640,
) -> Dict[str, Any]:
    """Filter a Roboflow export to keep_classes -> low_class_id and append pseudo-labeled persons."""
    per_split: Dict[str, Dict[str, int]] = {}
    total_frames = total_low = total_person_frames = total_person_boxes = 0
    confs: List[float] = []

    for split in ROBOFLOW_SPLITS:
        src_lbl_dir = os.path.join(src_dir, split, 'labels')
        src_img_dir = os.path.join(src_dir, split, 'images')
        if not os.path.isdir(src_lbl_dir):
            continue
        dst_img_dir = os.path.join(out_dir, split, 'images')
        dst_lbl_dir = os.path.join(out_dir, split, 'labels')
        os.makedirs(dst_img_dir, exist_ok=True)
        os.makedirs(dst_lbl_dir, exist_ok=True)

        kept_pairs: List[Tuple[str, str, List[str]]] = []
        for lp in sorted(glob.glob(os.path.join(src_lbl_dir, '*.txt'))):
            low_lines = filter_remap_label_lines(lp, keep_classes, low_class_id)
            if not low_lines:
                continue
            stem = os.path.splitext(os.path.basename(lp))[0]
            ip = find_image_for_stem(src_img_dir, stem)
            if ip is not None:
                kept_pairs.append((ip, stem, low_lines))

        sp_low = sp_p_frames = sp_p_boxes = 0
        imgs = [p[0] for p in kept_pairs]
        for start in range(0, len(imgs), batch):
            chunk_imgs = imgs[start:start + batch]
            chunk_pairs = kept_pairs[start:start + batch]
            preds = predict_batch(chunk_imgs)
            for (ip, stem, low_lines), (orig_shape, xyxy_rows, box_confs) in zip(chunk_pairs, preds):
                p_lines, kept_idx = boxes_to_yolo_lines(xyxy_rows, orig_shape, person_class_id, min_box_px)
                for idx in kept_idx:
                    confs.append(round(float(box_confs[idx]), 3))
                if p_lines:
                    sp_p_frames += 1
                    sp_p_boxes += len(p_lines)
                ext = os.path.splitext(ip)[1]
                dst_img = os.path.join(dst_img_dir, stem + ext)
                if not os.path.lexists(dst_img):
                    os.symlink(os.path.relpath(ip, dst_img_dir), dst_img)
                with open(os.path.join(dst_lbl_dir, f'{stem}.txt'), 'w', encoding='utf-8') as fh:
                    fh.writelines(low_lines + p_lines)
                sp_low += len(low_lines)

        per_split[split] = {
            'frames': len(kept_pairs),
            'low_obstacle_boxes': sp_low,
            'frames_with_person': sp_p_frames,
            'person_boxes': sp_p_boxes,
        }
        total_frames += len(kept_pairs)
        total_low += sp_low
        total_person_frames += sp_p_frames
        total_person_boxes += sp_p_boxes
        print(f'{split:5s}: kept={len(kept_pairs)}, low_obs={sp_low}, '
              f'person_frames={sp_p_frames}, person_boxes={sp_p_boxes}', flush=True)

    data_yaml = _build_roboflow_data_yaml(src_dir, out_dir, project_name)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'data.yaml'), 'w', encoding='utf-8') as fh:
        yaml.safe_dump(data_yaml, fh, sort_keys=False)

    report: Dict[str, Any] = {
        'roboflow_src': src_dir,
        'keep_classes': sorted(keep_classes),
        'low_class_id': low_class_id,
        'person_class_id': person_class_id,
        'model': model_name,
        'conf': conf,
        'imgsz': imgsz,
        'min_box_px': min_box_px,
        'frames': total_frames,
        'low_obstacle_boxes': total_low,
        'frames_with_person': total_person_frames,
        'person_boxes': total_person_boxes,
        'per_split': per_split,
        'conf_hist': _conf_histogram(confs),
    }
    with open(os.path.join(out_dir, 'pseudo_report.json'), 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=2)
    return report


def make_yolo_batch_predictor(model_path: str, imgsz: int, conf: float, device: str) -> BatchPredictor:
    """Wrap Ultralytics YOLO COCO person detector into the BatchPredictor interface."""
    from ultralytics import YOLO

    model = YOLO(model_path)

    def predict(paths: List[str]) -> List[BatchPrediction]:
        results = model.predict(paths, imgsz=imgsz, conf=conf, classes=[0], device=device, verbose=False)
        out: List[BatchPrediction] = []
        for res in results:
            h, w = res.orig_shape
            if res.boxes is not None and len(res.boxes):
                xyxy = res.boxes.xyxy.tolist()
                confs = [float(c) for c in res.boxes.conf.tolist()]
            else:
                xyxy, confs = [], []
            out.append(((int(h), int(w)), xyxy, confs))
        return out

    return predict


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src_group = p.add_mutually_exclusive_group(required=True)
    src_group.add_argument('--images', help='flat image folder to pseudo-label (ORG mode)')
    src_group.add_argument('--roboflow-src', help='Roboflow YOLO export root (train/valid/test) to filter & augment')
    p.add_argument('--out', required=True)
    p.add_argument('--keep-classes', default='', help='comma-separated source class IDs to keep as --low-class-id')
    p.add_argument('--low-class-id', type=int, default=0, help='target class ID for kept obstacle boxes (default 0)')
    p.add_argument('--project-name', default='', help='roboflow.project name written to data.yaml')
    p.add_argument('--model', default='yolo26x.pt', help='COCO detector (person = class 0)')
    p.add_argument('--conf', type=float, default=0.40)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--batch', type=int, default=32)
    p.add_argument('--device', default='0')
    p.add_argument('--class-id', type=int, default=1, help='class id written for person boxes')
    p.add_argument('--min-box-px', type=float, default=6.0, help='ignore detections thinner/shorter than this')
    p.add_argument('--viz', type=int, default=40)
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.roboflow_src:
        if not args.keep_classes:
            raise SystemExit('--roboflow-src requires --keep-classes (e.g. --keep-classes 2,6,10,12)')
        try:
            keep = parse_keep_classes(args.keep_classes)
        except ValueError as e:
            raise SystemExit(str(e))
        predictor = make_yolo_batch_predictor(args.model, args.imgsz, args.conf, args.device)
        report = run_roboflow_filter_and_pseudo(
            args.roboflow_src,
            args.out,
            keep,
            predictor,
            low_class_id=args.low_class_id,
            person_class_id=args.class_id,
            min_box_px=args.min_box_px,
            batch=args.batch,
            project_name=args.project_name,
            model_name=args.model,
            conf=args.conf,
            imgsz=args.imgsz,
        )
        print(json.dumps(report, indent=2))
        return 0

    import cv2
    from ultralytics import YOLO

    files = sorted(f for f in os.listdir(args.images) if f.lower().endswith(IMAGE_EXTS))
    os.makedirs(os.path.join(args.out, 'labels'), exist_ok=True)
    if args.viz:
        os.makedirs(os.path.join(args.out, 'viz'), exist_ok=True)
    model = YOLO(args.model)
    n_frames_with = n_boxes = n_viz = 0
    confs: List[float] = []
    for i in range(0, len(files), args.batch):
        chunk = [os.path.join(args.images, f) for f in files[i:i + args.batch]]
        results = model.predict(chunk, imgsz=args.imgsz, conf=args.conf, classes=[0], device=args.device,
                                verbose=False)
        for path, res in zip(chunk, results):
            h, w = res.orig_shape
            xyxy = res.boxes.xyxy.tolist() if res.boxes is not None and len(res.boxes) else []
            box_confs = [float(c) for c in res.boxes.conf.tolist()] if res.boxes is not None and len(res.boxes) else []
            lines, kept_idx = boxes_to_yolo_lines(xyxy, (int(h), int(w)), args.class_id, args.min_box_px)
            for idx in kept_idx:
                confs.append(round(box_confs[idx], 3))
            stem = os.path.splitext(os.path.basename(path))[0]
            with open(os.path.join(args.out, 'labels', f'{stem}.txt'), 'w', encoding='utf-8') as fh:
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
              'conf_hist': _conf_histogram(confs)}
    with open(os.path.join(args.out, 'pseudo_report.json'), 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=2)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
