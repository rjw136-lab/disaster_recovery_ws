#!/usr/bin/env python3
"""Replay a TB3 capture session through the onboard YOLO26n pipeline (stage 3, #56; design §9 G4-G6).

A session is what scripts/dataset/collect_tb3_frames.py writes: the robot's JPEGs and meta.csv with the header stamp
and the odom pose of each kept frame. Frames are taken at the node's rate (the first frame at least 1/rate after the
previous one) and go through the node's own steps: the upright turn of the sideways camera (rotation_angle, #18),
NCNN FP32 detection, ground projection with the node's guards,
odom placement with the frame's pose, the tracker (3 hits to publish) and the cached_objects payload. Frames
without an odom pose are skipped and counted under 'tf', as the node does when TF has no pose.

Limit: the capture tool keeps at most one frame per 0.5 s and drops frames of a still scene, so a replay sees at most
2 Hz and fewer frames of a parked robot than the node would; a false positive that needs 3 hits within the 5 s
track lifetime is therefore less likely to publish in a replay than on the robot.

Outputs in --out-dir: timeline.json (one entry per chosen frame), replay.mp4 (8 fps: the frame with boxes and
distances next to a 400x400 bird's-eye panel in odom), birdseye.png (final state) and summary.json.

  PYTHONPATH=/hdd/pydeps/ncnn_export python3 scripts/yolo/replay_onboard_pipeline.py \
      --session <raw_tb3>/session_20261207_lab --model-dir <run>/weights/best_ncnn_model \
      --params-yaml <fitted params>.yaml --out-dir <evidence dir>
"""
import argparse
import csv
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "disaster_recovery"))
try:
    from disaster_recovery import onboard_yolo_geometry as geo
    from disaster_recovery import onboard_yolo_runtime as runtime
    from disaster_recovery import onboard_yolo_tracker as trk
    from disaster_recovery.semantic_mapper_core import CameraIntrinsics
except ImportError:
    sys.path.insert(0, _PKG)
    from disaster_recovery import onboard_yolo_geometry as geo
    from disaster_recovery import onboard_yolo_runtime as runtime
    from disaster_recovery import onboard_yolo_tracker as trk
    from disaster_recovery.semantic_mapper_core import CameraIntrinsics

DEFAULT_PARAMS = os.path.join(_PKG, "config", "onboard_yolo_params.yaml")
DROP_REASONS = ("tf", "decode", "horizon", "range")
VIDEO_FPS = 8.0
PANEL = 400
FRAME_H = 480
Pose = Tuple[float, float, float]


@dataclass(frozen=True)
class ReplayFrame:
    path: str
    stamp_s: float
    pose: Optional[Pose]


def load_session(session_dir: str) -> List[ReplayFrame]:
    """meta.csv rows by stamp; a frame's JPEG sits next to meta.csv (capture layout) or in images/."""
    frames = []
    with open(os.path.join(session_dir, "meta.csv"), newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            path = os.path.join(session_dir, row["file"])
            if not os.path.isfile(path):
                path = os.path.join(session_dir, "images", row["file"])
            odom = [row.get(k) or "" for k in ("odom_x", "odom_y", "odom_yaw")]
            pose = None if any(v == "" for v in odom) else (float(odom[0]), float(odom[1]), float(odom[2]))
            raw_stamp = (row.get("stamp_sec") or "").strip()
            stamp_s = float(raw_stamp) if raw_stamp else 0.0
            if stamp_s <= 0.0 and (row.get("recv_time") or "").strip():
                stamp_s = float(row["recv_time"])
            frames.append(ReplayFrame(path=path, stamp_s=stamp_s, pose=pose))
    return sorted(frames, key=lambda fr: fr.stamp_s)


def select_frames(frames: Sequence[ReplayFrame], rate_hz: float) -> List[ReplayFrame]:
    """The first frame, then each first frame at least 1/rate_hz after the previously chosen one."""
    period = 1.0 / float(rate_hz)
    chosen: List[ReplayFrame] = []
    for fr in frames:
        if not chosen or fr.stamp_s >= chosen[-1].stamp_s + period - 1e-9:
            chosen.append(fr)
    return chosen


def make_detector(model_dir: str, threads: int) -> runtime.NcnnDetector:
    """The node's detector, after the same manifest check the node makes."""
    err = runtime.check_manifest(runtime.load_manifest(model_dir))
    if err:
        raise SystemExit(f"model manifest mismatch: {err}")
    det = runtime.NcnnDetector(model_dir, threads=threads)
    err = det.warmup()
    if err:
        raise SystemExit(err)
    return det


def run_replay(frames: Sequence[ReplayFrame], detector: Any, projector: geo.GroundProjector,
               tracker_cfg: trk.TrackerConfig, names: Mapping[int, str], radii: Mapping[int, float], conf: float,
               iou: float, max_det: int, rotation_deg: int = 0, frame_id: str = "odom") -> List[Dict[str, Any]]:
    """One entry per frame: its pose, drop reason, detections (ground point or reject reason) and the payload.

    Frames are turned by rotation_deg before detection; the projector must match the turned image (rotation_deg).
    """
    tracker = trk.OnboardTracker(tracker_cfg)
    timeline: List[Dict[str, Any]] = []
    for fr in frames:
        entry: Dict[str, Any] = {"stamp": fr.stamp_s, "file": os.path.basename(fr.path), "pose": fr.pose,
                                 "dropped": "", "detections": [], "published": None}
        timeline.append(entry)
        if fr.pose is None:
            entry["dropped"] = "tf"
            continue
        bgr = cv2.imread(fr.path, cv2.IMREAD_COLOR)
        if bgr is None:
            entry["dropped"] = "decode"
            continue
        bgr = geo.rotate_frame(bgr, rotation_deg)
        h, w = bgr.shape[:2]
        dets: List[trk.Detection] = []
        for row in np.asarray(detector.detect(bgr, conf, iou, max_det), dtype=np.float64).reshape(-1, 6):
            cls = int(row[5])
            pt, reason = projector.project_box(row[:4].tolist(), w, h)
            item: Dict[str, Any] = {"class_id": cls, "class_name": names.get(cls, str(cls)),
                                    "conf": round(float(row[4]), 4), "box": [round(float(c), 1) for c in row[:4]],
                                    "ground": None, "odom": None, "reject": reason}
            if pt is not None:
                ox, oy = geo.base_to_odom(pt.x, pt.y, fr.pose)
                item["ground"] = {"x": round(pt.x, 4), "y": round(pt.y, 4), "range_m": round(pt.range_m, 4),
                                  "truncated": pt.truncated}
                item["odom"] = [ox, oy]
                dets.append(trk.Detection(class_id=cls, x=ox, y=oy, conf=float(row[4]), truncated=pt.truncated))
            entry["detections"].append(item)
        tracker.update(dets, fr.stamp_s)
        views = tracker.publishable(fr.stamp_s)
        if views:
            entry["published"] = json.loads(trk.build_payload(views, names, radii, frame_id=frame_id))
    return timeline


def summarise(timeline: Sequence[Mapping[str, Any]], names: Mapping[int, str]) -> Dict[str, Any]:
    drops = {k: 0 for k in DROP_REASONS}
    published: Dict[int, set] = {c: set() for c in names}
    for e in timeline:
        if e["dropped"]:
            drops[e["dropped"]] += 1
        for d in e["detections"]:
            if d["reject"]:
                drops[d["reject"]] += 1
        for o in (e["published"] or {}).get("objects", []):
            published.setdefault(int(o["class_id"]), set()).add(int(o["marker_id"]))
    return {
        "frames": len(timeline),
        "processed": sum(1 for e in timeline if not e["dropped"]),
        "detections": sum(len(e["detections"]) for e in timeline),
        "drops": drops,
        "published_messages": sum(1 for e in timeline if e["published"]),
        "published_objects": {names.get(c, str(c)): len(ids) for c, ids in sorted(published.items())},
    }


# ---------------------------------------------------------------- drawing
_CLASS_BGR = {0: (0, 165, 255), 1: (255, 0, 255)}


def _bounds(timeline: Sequence[Mapping[str, Any]]) -> Tuple[float, float, float]:
    """Centre and half-size (m) of a square that holds every pose and 3.5 m around it."""
    pts = [e["pose"][:2] for e in timeline if e["pose"] is not None] or [(0.0, 0.0)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    half = max(max(xs) - min(xs), max(ys) - min(ys)) / 2.0 + 3.5
    return (max(xs) + min(xs)) / 2.0, (max(ys) + min(ys)) / 2.0, half


def birdseye(timeline: Sequence[Mapping[str, Any]], upto: int, size: int,
             view: Tuple[float, float, float]) -> np.ndarray:
    """Odom from above (x up, y left): 1 m grid, path, robot, this frame's ground points, published objects."""
    cx, cy, half = view
    scale = size / (2.0 * half)
    img = np.full((size, size, 3), 30, np.uint8)

    def px(x: float, y: float) -> Tuple[int, int]:
        return int(round(size / 2.0 - (y - cy) * scale)), int(round(size / 2.0 - (x - cx) * scale))

    for g in range(int(math.floor(cx - half)), int(math.ceil(cx + half)) + 1):
        cv2.line(img, px(g, cy - half), px(g, cy + half), (55, 55, 55), 1)
    for g in range(int(math.floor(cy - half)), int(math.ceil(cy + half)) + 1):
        cv2.line(img, px(cx - half, g), px(cx + half, g), (55, 55, 55), 1)
    path = [px(e["pose"][0], e["pose"][1]) for e in timeline[:upto + 1] if e["pose"] is not None]
    for a, b in zip(path, path[1:]):
        cv2.line(img, a, b, (150, 150, 150), 1)
    latest: Dict[int, Mapping[str, Any]] = {}
    for e in timeline[:upto + 1]:
        for o in (e["published"] or {}).get("objects", []):
            latest[int(o["marker_id"])] = o
    for o in latest.values():
        color = _CLASS_BGR.get(int(o["class_id"]), (0, 255, 0))
        cv2.circle(img, px(o["x"], o["y"]), max(2, int(round(o["radius"] * scale))), color, 2)
        cv2.putText(img, f"{int(o['marker_id']) % 10000} h{o['hits']}", px(o["x"] + 0.25, o["y"] - 0.15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)
    cur = timeline[upto] if timeline else None
    if cur is not None:
        for d in cur["detections"]:
            if d["odom"] is not None:
                cv2.circle(img, px(d["odom"][0], d["odom"][1]), 3, (0, 255, 255), -1)
        if cur["pose"] is not None:
            x, y, yaw = cur["pose"]
            tip = px(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw))
            left = px(x + 0.12 * math.cos(yaw + 2.4), y + 0.12 * math.sin(yaw + 2.4))
            right = px(x + 0.12 * math.cos(yaw - 2.4), y + 0.12 * math.sin(yaw - 2.4))
            cv2.fillPoly(img, [np.array([tip, left, right], np.int32)], (255, 160, 60))
    cv2.putText(img, "odom (x up, y left), 1 m grid", (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1,
                cv2.LINE_AA)
    return img


def annotate(bgr: np.ndarray, entry: Mapping[str, Any]) -> np.ndarray:
    img = bgr.copy()
    for d in entry["detections"]:
        x1, y1, x2, y2 = (int(round(c)) for c in d["box"])
        color = _CLASS_BGR.get(int(d["class_id"]), (0, 255, 0)) if not d["reject"] else (128, 128, 128)
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        if d["ground"] is not None:
            label = f"{d['class_name']} {d['conf']:.2f} {d['ground']['range_m']:.2f}m"
            label += " cut" if d["ground"]["truncated"] else ""
        else:
            label = f"{d['class_name']} {d['conf']:.2f} [{d['reject']}]"
        cv2.putText(img, label, (x1, max(12, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    n_pub = len((entry["published"] or {}).get("objects", []))
    cv2.putText(img, f"t {entry['stamp']:.2f}  published {n_pub}" + (f"  [{entry['dropped']}]"
                if entry["dropped"] else ""), (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1,
                cv2.LINE_AA)
    return img


def write_outputs(out_dir: str, frames: Sequence[ReplayFrame], timeline: Sequence[Mapping[str, Any]],
                  summary: Mapping[str, Any], rotation_deg: int = 0) -> None:
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "timeline.json"), "w", encoding="utf-8") as f:
        json.dump(list(timeline), f, indent=1)
    with open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    view = _bounds(timeline)
    writer = None
    try:
        for i, (fr, entry) in enumerate(zip(frames, timeline)):
            bgr = cv2.imread(fr.path, cv2.IMREAD_COLOR)
            if bgr is None:
                bgr = np.zeros((480, 640, 3), np.uint8)
            left = annotate(geo.rotate_frame(bgr, rotation_deg), entry)
            scale = FRAME_H / float(left.shape[0])
            left = cv2.resize(left, (int(round(left.shape[1] * scale)), FRAME_H))
            right = np.full((FRAME_H, PANEL, 3), 30, np.uint8)
            top = (FRAME_H - PANEL) // 2
            right[top:top + PANEL] = birdseye(timeline, i, PANEL, view)
            canvas = np.hstack([left, right])
            if writer is None:
                fourcc = getattr(cv2, "VideoWriter_fourcc")(*"mp4v")
                writer = cv2.VideoWriter(os.path.join(out_dir, "replay.mp4"), fourcc, VIDEO_FPS,
                                         (canvas.shape[1], canvas.shape[0]))
            writer.write(canvas)
    finally:
        if writer is not None:
            writer.release()
    cv2.imwrite(os.path.join(out_dir, "birdseye.png"), birdseye(timeline, max(0, len(timeline) - 1), 600, view))


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", required=True, help="capture session folder (meta.csv + JPEGs)")
    ap.add_argument("--model-dir", required=True, help="NCNN model folder")
    ap.add_argument("--params-yaml", default=DEFAULT_PARAMS, help="node params YAML (fitted extrinsics)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--conf", type=float, default=None, help="override conf_thres")
    ap.add_argument("--rate", type=float, default=None, help="override rate_hz")
    ap.add_argument("--threads", type=int, default=None, help="override num_threads")
    ap.add_argument("--camera-height", type=float, default=None, help="override camera_height_m")
    ap.add_argument("--camera-pitch", type=float, default=None, help="override camera_pitch_deg")
    ap.add_argument("--camera-yaw", type=float, default=None, help="override camera_yaw_deg")
    ap.add_argument("--camera-roll", type=float, default=None, help="override camera_roll_deg")
    ap.add_argument("--offset-x", type=float, default=None, help="override camera_offset_x_m")
    ap.add_argument("--offset-y", type=float, default=None, help="override camera_offset_y_m")
    ap.add_argument("--rotation", type=int, default=None, choices=geo.ROTATIONS,
                    help="override rotation_angle (0 for frames that are already upright)")
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    with open(args.params_yaml, encoding="utf-8") as f:
        p = dict(yaml.safe_load(f)["onboard_yolo_ncnn_node"]["ros__parameters"])
    for key, value in (("conf_thres", args.conf), ("rate_hz", args.rate), ("num_threads", args.threads),
                       ("camera_height_m", args.camera_height), ("camera_pitch_deg", args.camera_pitch),
                       ("camera_yaw_deg", args.camera_yaw), ("camera_roll_deg", args.camera_roll),
                       ("camera_offset_x_m", args.offset_x), ("camera_offset_y_m", args.offset_y),
                       ("rotation_angle", args.rotation)):
        if value is not None:
            p[key] = value
    p.setdefault("camera_roll_deg", 0.0)
    if not float(p["camera_height_m"]) > 0.0:
        raise SystemExit("camera_height_m is not calibrated (<= 0): pass --camera-height or a fitted params YAML")

    rotation = int(p.get("rotation_angle", 0))
    projector = geo.GroundProjector(
        CameraIntrinsics(fx=float(p["fx"]), fy=float(p["fy"]), cx=float(p["cx"]), cy=float(p["cy"]),
                         width=int(p["image_width"]), height=int(p["image_height"])),
        [float(c) for c in p["dist_coeffs"]],
        geo.CameraExtrinsics(height_m=float(p["camera_height_m"]), pitch_deg=float(p["camera_pitch_deg"]),
                             yaw_deg=float(p["camera_yaw_deg"]), offset_x_m=float(p["camera_offset_x_m"]),
                             offset_y_m=float(p["camera_offset_y_m"]), roll_deg=float(p["camera_roll_deg"])),
        geo.GroundGuards(min_depression_deg=float(p["min_depression_deg"]), min_range_m=float(p["min_range_m"]),
                         max_range_m=float(p["max_range_m"]), bottom_margin_px=int(p["bottom_margin_px"])),
        rotation_deg=rotation)
    cfg = trk.TrackerConfig(
        median_window=int(p["median_window"]), ema_alpha=float(p["ema_alpha"]), track_ttl_s=float(p["track_ttl_s"]),
        gates_m={0: float(p["assoc_gate_low_obstacle_m"]), 1: float(p["assoc_gate_person_m"])},
        min_publish_hits=int(p["min_publish_hits"]), low_conf_hits_threshold=int(p["low_conf_hits_threshold"]),
        marker_id_offset=int(p["marker_id_offset"]), run_index=0)
    radii = {0: float(p["ch1_radius_m"]), 1: float(p["ch2_radius_m"])}

    detector = make_detector(args.model_dir, int(p["num_threads"]))
    names = {int(k): str(v) for k, v in dict(detector.names).items()}
    frames = select_frames(load_session(args.session), float(p["rate_hz"]))
    timeline = run_replay(frames, detector, projector, cfg, names, radii, float(p["conf_thres"]),
                          float(p["iou_thres"]), int(p["max_det"]), rotation_deg=rotation,
                          frame_id=str(p.get("odom_frame", "odom")))
    summary = summarise(timeline, names)
    summary.update({"session": os.path.basename(os.path.normpath(args.session)), "rate_hz": float(p["rate_hz"]),
                    "conf_thres": float(p["conf_thres"]), "rotation_angle": rotation,
                    "extrinsics": {k: float(p[k]) for k in ("camera_height_m", "camera_pitch_deg", "camera_yaw_deg",
                                                            "camera_roll_deg", "camera_offset_x_m",
                                                            "camera_offset_y_m")}})
    write_outputs(args.out_dir, frames, timeline, summary, rotation_deg=rotation)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
