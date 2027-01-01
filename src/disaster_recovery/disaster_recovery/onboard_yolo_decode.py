"""Decode the raw output of the onboard YOLO26n NCNN model (numpy only, no ROS, no torch).

Ultralytics turns the NMS-free (end2end) head off for `format=ncnn`, so the exported graph returns the raw
one-to-many predictions: one row per anchor of (cx, cy, w, h) in input pixels followed by the per-class scores,
already passed through a sigmoid. Pure NCNN may hand the blob back as (4+nc, A) or (A, 4+nc), with or without a
leading batch axis of 1. The helpers below normalise that, run class-wise NMS and undo the letterbox so that the
boxes are in pixels of the original camera frame. Letterbox and box scaling follow Ultralytics' LetterBox and
scale_boxes (auto=False, center=True) so that a frame gives the same boxes as Ultralytics' own pipeline.
"""
from typing import NamedTuple, Sequence

import numpy as np

STRIDES = (8, 16, 32)
_MAX_WH = 7680.0  # class offset for class-wise NMS (Ultralytics uses the same value)


class Letterbox(NamedTuple):
    scale: float
    pad_x: int
    pad_y: int
    new_w: int
    new_h: int


def anchor_count(imgsz: int, strides: Sequence[int] = STRIDES) -> int:
    """Anchors of a square imgsz input: 3549 for 416 (52^2 + 26^2 + 13^2)."""
    return sum((imgsz // s) * (imgsz // s) for s in strides)


def normalize_raw_output(out: np.ndarray, nc: int, imgsz: int = 416) -> np.ndarray:
    """Return the raw output as a C-contiguous float32 (A, 4+nc) array; raise ValueError for any other shape."""
    arr = np.asarray(out, dtype=np.float32)
    while arr.ndim > 2 and arr.shape[0] == 1:
        arr = arr[0]
    rows, cols = anchor_count(imgsz), 4 + nc
    if arr.shape == (cols, rows):
        return np.ascontiguousarray(arr.T)
    if arr.shape == (rows, cols):
        return np.ascontiguousarray(arr)
    raise ValueError(f"raw output shape {np.shape(out)} is neither ({cols}, {rows}) nor ({rows}, {cols})")


def letterbox_params(width: int, height: int, imgsz: int = 416) -> Letterbox:
    """Scale and padding that fit a width x height frame into an imgsz square, centred (Ultralytics LetterBox)."""
    scale = min(imgsz / height, imgsz / width)
    new_w, new_h = int(round(width * scale)), int(round(height * scale))
    pad_x = int(round((imgsz - new_w) / 2 - 0.1))
    pad_y = int(round((imgsz - new_h) / 2 - 0.1))
    return Letterbox(scale, pad_x, pad_y, new_w, new_h)


def nms(boxes: np.ndarray, scores: np.ndarray, iou_thres: float) -> np.ndarray:
    """Greedy NMS over xyxy boxes; returns kept indices, best score first (a box is dropped when IoU > iou_thres)."""
    order = np.argsort(-scores, kind="stable")
    if order.size == 0:
        return order.astype(np.int64)
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.clip(x2 - x1, 0.0, None) * np.clip(y2 - y1, 0.0, None)
    keep = []
    while order.size:
        i = int(order[0])
        keep.append(i)
        rest = order[1:]
        iw = np.clip(np.minimum(x2[i], x2[rest]) - np.maximum(x1[i], x1[rest]), 0.0, None)
        ih = np.clip(np.minimum(y2[i], y2[rest]) - np.maximum(y1[i], y1[rest]), 0.0, None)
        inter = iw * ih
        iou = inter / np.maximum(areas[i] + areas[rest] - inter, 1e-9)
        order = rest[iou <= iou_thres]
    return np.asarray(keep, dtype=np.int64)


def decode_detections(
    raw: np.ndarray,
    conf_thres: float,
    iou_thres: float,
    lb: Letterbox,
    width: int,
    height: int,
    max_det: int = 100,
) -> np.ndarray:
    """(A, 4+nc) raw rows -> (K, 6) float32 rows of x1, y1, x2, y2, conf, cls in frame pixels, best first."""
    scores = raw[:, 4:]
    cls = np.argmax(scores, axis=1)
    conf = scores[np.arange(scores.shape[0]), cls]
    mask = conf > conf_thres
    if not np.any(mask):
        return np.zeros((0, 6), np.float32)
    xywh, conf, cls = raw[mask, :4], conf[mask], cls[mask].astype(np.float32)
    boxes = np.empty_like(xywh)
    boxes[:, :2] = xywh[:, :2] - xywh[:, 2:] / 2.0
    boxes[:, 2:] = xywh[:, :2] + xywh[:, 2:] / 2.0
    keep = nms(boxes + cls[:, None] * _MAX_WH, conf, iou_thres)[:max_det]
    boxes, conf, cls = boxes[keep], conf[keep], cls[keep]
    boxes[:, [0, 2]] = np.clip((boxes[:, [0, 2]] - lb.pad_x) / lb.scale, 0.0, float(width))
    boxes[:, [1, 3]] = np.clip((boxes[:, [1, 3]] - lb.pad_y) / lb.scale, 0.0, float(height))
    return np.concatenate([boxes, conf[:, None], cls[:, None]], axis=1).astype(np.float32)
