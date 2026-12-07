#!/usr/bin/env python3
"""README figures for the onboard YOLO26n detector (#55, #56, #59): learning curves, an epoch-evolution GIF and a
replay GIF.

curves     reads an Ultralytics results.csv (committed copy:
           benchmark_results/learning_curve_histories/onboard_yolo_v3/results.csv) and draws loss, mAP and
           precision/recall per epoch. It marks the close-mosaic window (the last --close-mosaic epochs), the epoch
           with the highest validation mAP50-95 (what Ultralytics saves as best.pt) and the deployed last epoch.
           Runs on the host (matplotlib only).
evolution  runs the periodic checkpoints of one training run on the same TB3 frames and writes one GIF frame per
           checkpoint, plus a PNG that stacks all of them. Ultralytics saves epoch{N}.pt after N+1 epochs (N counts
           from 0), so epoch0.pt is the model after 1 epoch. Frames are turned upright the way the node does
           (rotation 270, the camera is mounted sideways, #18). Needs ultralytics (the ROS container); the
           checkpoints and frames stay outside the repository.
replay     redraws saved runs of scripts/yolo/replay_onboard_pipeline.py (their timeline.json) from the raw session
           frames and joins them into one GIF. Detections, distances and published objects come from the timeline,
           i.e. from the run on the unmodified frames; nothing is detected again. --mosaic pixelates a box of one
           frame (upright-frame pixels) before the boxes and labels are drawn, to hide a face; such frames are
           labelled "face pixelated". Needs cv2, PyYAML and ffmpeg (the ROS container).

  python3 scripts/yolo/render_onboard_yolo_figures.py curves \\
      --csv benchmark_results/learning_curve_histories/onboard_yolo_v3/results.csv \\
      --out docs/images/evidence_onboard_yolo/onboard_yolo_v3_learning_curves.png
  python3 scripts/yolo/render_onboard_yolo_figures.py evolution --weights-dir <run>/weights \\
      --frame <raw_tb3>/session_20261207_g4-obj-121cm/000004.jpg --label "box 1.21 m" ... \\
      --out docs/images/evidence_onboard_yolo/onboard_yolo_v3_epoch_evolution.gif
  python3 scripts/yolo/render_onboard_yolo_figures.py replay \
      --segment <evidence>/replay_v3_last_roll_g4-obj-121cm <raw_tb3>/session_20261207_g4-obj-121cm "box 1.21 m" \
      --mosaic 0:000000.jpg:105,0,162,32 --out docs/images/evidence_onboard_yolo/onboard_yolo_g4_replay.gif
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import tempfile
from typing import Dict, List, Mapping, Sequence, Set, Tuple

import numpy as np

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "disaster_recovery"))
try:
    from disaster_recovery import onboard_yolo_geometry as geo
except ImportError:
    sys.path.insert(0, _PKG)
    from disaster_recovery import onboard_yolo_geometry as geo

# (checkpoint file, epochs trained) for save_period 20 over 100 epochs; last.pt is the final epoch.
DEFAULT_CHECKPOINTS = ("epoch0.pt:1", "epoch20.pt:21", "epoch40.pt:41", "epoch60.pt:61", "epoch80.pt:81",
                       "last.pt:100")
CLASS_COLORS_BGR = {0: (0, 140, 255), 1: (80, 200, 60)}  # low_obstacle orange, person green
MAP50_95 = "metrics/mAP50-95(B)"


def load_results(path: str) -> Dict[str, List[float]]:
    """Columns of an Ultralytics results.csv as float lists (header names stripped of padding)."""
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise ValueError(f"{path}: no rows")
    cols: Dict[str, List[float]] = {}
    for key in rows[0]:
        name = key.strip()
        cols[name] = [float(r[key]) for r in rows]
    return cols


def best_epoch(cols: Dict[str, List[float]]) -> int:
    """Epoch with the highest validation mAP50-95 (the first one on ties), as Ultralytics picks best.pt."""
    values = cols[MAP50_95]
    idx = max(range(len(values)), key=lambda i: (values[i], -i))
    return int(cols["epoch"][idx])


def plot_curves(cols: Dict[str, List[float]], out: str, close_mosaic: int, title: str) -> Tuple[int, int]:
    """Write the 3-panel learning curve PNG and return (best epoch, last epoch)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ep = cols["epoch"]
    last = int(ep[-1])
    best = best_epoch(cols)
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8))
    panels = (
        ("Loss (train / val)", (("train/box_loss", "train box", "C0", "-"), ("val/box_loss", "val box", "C0", "--"),
                                ("train/cls_loss", "train cls", "C3", "-"), ("val/cls_loss", "val cls", "C3", "--"))),
        ("Validation mAP", (("metrics/mAP50(B)", "mAP50", "C2", "-"), (MAP50_95, "mAP50-95", "C4", "-"))),
        ("Validation precision / recall", (("metrics/precision(B)", "precision", "C1", "-"),
                                           ("metrics/recall(B)", "recall", "C5", "-"))),
    )
    for ax, (name, series) in zip(axes, panels):
        for key, label, color, style in series:
            ax.plot(ep, cols[key], style, color=color, label=label, linewidth=1.6)
        ax.axvspan(last - close_mosaic + 0.5, last + 0.5, color="0.85", zorder=0,
                   label=f"close mosaic (last {close_mosaic} ep)")
        ax.axvline(best, color="0.35", linestyle=":", linewidth=1.2, label=f"best.pt (ep {best})")
        ax.axvline(last, color="k", linestyle="-.", linewidth=1.2, label=f"deployed last.pt (ep {last})")
        ax.set_title(name)
        ax.set_xlabel("epoch")
        ax.set_xlim(0.5, last + 0.5)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="best")
    fig.suptitle(title)
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return best, last


def parse_checkpoints(specs: Sequence[str]) -> List[Tuple[str, int]]:
    """'file.pt:epochs' pairs."""
    out: List[Tuple[str, int]] = []
    for spec in specs:
        name, _, epochs = spec.rpartition(":")
        if not name or not epochs.isdigit():
            raise ValueError(f"checkpoint spec {spec!r} is not file.pt:epochs")
        out.append((name, int(epochs)))
    return out


def draw_panel(img: np.ndarray, dets: Sequence[Tuple[float, float, float, float, float, int]],
               names: Dict[int, str], label: str, height: int) -> np.ndarray:
    """Boxes and a caption on a copy of img, scaled to the given height."""
    import cv2

    canvas = img.copy()
    for x1, y1, x2, y2, conf, cls in dets:
        color = CLASS_COLORS_BGR.get(cls, (255, 255, 255))
        cv2.rectangle(canvas, (int(x1), int(y1)), (int(x2), int(y2)), color, 3)
        text = f"{names.get(cls, str(cls))} {conf:.2f}"
        cv2.putText(canvas, text, (int(x1), max(18, int(y1) - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2,
                    cv2.LINE_AA)
    scale = height / canvas.shape[0]
    canvas = cv2.resize(canvas, (int(round(canvas.shape[1] * scale)), height), interpolation=cv2.INTER_AREA)
    bar = np.full((34, canvas.shape[1], 3), 30, dtype=np.uint8)
    cv2.putText(bar, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 235, 235), 1, cv2.LINE_AA)
    return np.vstack([bar, canvas])


def render_evolution(weights_dir: str, checkpoints: Sequence[Tuple[str, int]], frames: Sequence[str],
                     labels: Sequence[str], out_gif: str, out_png: str, rotation: int, conf: float, imgsz: int,
                     total_epochs: int, panel_height: int) -> List[List[int]]:
    """Write the GIF and the stacked PNG; return detections per checkpoint per frame (counts)."""
    import cv2
    from PIL import Image
    from ultralytics import YOLO

    images = []
    for path in frames:
        bgr = cv2.imread(path)
        if bgr is None:
            raise FileNotFoundError(path)
        images.append(geo.rotate_frame(bgr, rotation))
    rows: List[np.ndarray] = []
    counts: List[List[int]] = []
    for ckpt, epochs in checkpoints:
        model = YOLO(os.path.join(weights_dir, ckpt))
        names = {int(k): str(v) for k, v in model.names.items()}
        panels = []
        row_counts = []
        for img, label in zip(images, labels):
            res = model.predict(img, imgsz=imgsz, conf=conf, device="cpu", verbose=False)[0]
            dets = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), float(c), int(k))
                    for b, c, k in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist(), res.boxes.cls.tolist())]
            row_counts.append(len(dets))
            panels.append(draw_panel(img, dets, names, label, panel_height))
        body = np.hstack(panels)
        head = np.full((44, body.shape[1], 3), 15, dtype=np.uint8)
        cv2.putText(head, f"after {epochs} / {total_epochs} epochs ({ckpt}), conf >= {conf:.2f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        rows.append(np.vstack([head, body]))
        counts.append(row_counts)
    os.makedirs(os.path.dirname(os.path.abspath(out_gif)), exist_ok=True)
    pil = [Image.fromarray(cv2.cvtColor(r, cv2.COLOR_BGR2RGB)) for r in rows]
    durations = [1000] * (len(pil) - 1) + [2500]
    pil[0].save(out_gif, save_all=True, append_images=pil[1:], duration=durations, loop=0, optimize=True)
    cv2.imwrite(out_png, np.vstack(rows))
    return counts


MosaicBoxes = Dict[Tuple[int, str], List[Tuple[int, int, int, int]]]


def parse_mosaic(specs: Sequence[str]) -> MosaicBoxes:
    """'SEGMENT:FILE:x1,y1,x2,y2' (segment index from 0, upright-frame pixels) -> boxes to pixelate per frame."""
    out: MosaicBoxes = {}
    for spec in specs:
        parts = spec.split(":")
        if len(parts) != 3:
            raise ValueError(f"mosaic spec is SEGMENT:FILE:x1,y1,x2,y2, got {spec!r}")
        coords = [int(v) for v in parts[2].split(",")]
        if len(coords) != 4 or coords[2] <= coords[0] or coords[3] <= coords[1]:
            raise ValueError(f"mosaic box needs x1 < x2 and y1 < y2, got {spec!r}")
        out.setdefault((int(parts[0]), parts[1]), []).append((coords[0], coords[1], coords[2], coords[3]))
    return out


def pixelate(img: np.ndarray, box: Tuple[int, int, int, int], block: int) -> np.ndarray:
    """Copy of img whose box is replaced by block x block squares (a mosaic over a face)."""
    import cv2

    h, w = img.shape[:2]
    x1, y1, x2, y2 = max(0, box[0]), max(0, box[1]), min(w, box[2]), min(h, box[3])
    out = img.copy()
    if x2 <= x1 or y2 <= y1:
        return out
    small = cv2.resize(out[y1:y2, x1:x2], (max(1, (x2 - x1) // block), max(1, (y2 - y1) // block)),
                       interpolation=cv2.INTER_AREA)
    out[y1:y2, x1:x2] = cv2.resize(small, (x2 - x1, y2 - y1), interpolation=cv2.INTER_NEAREST)
    return out


def render_replay(segments: Sequence[Tuple[str, str, str]], mosaic: Mapping[Tuple[int, str],
                  Sequence[Tuple[int, int, int, int]]], out_gif: str, rotation: int, fps: float, width: int,
                  block: int) -> List[int]:
    """Write the joined replay GIF; return the number of frames per segment."""
    import cv2

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import replay_onboard_pipeline as rp

    canvases: List[np.ndarray] = []
    counts: List[int] = []
    used: Set[Tuple[int, str]] = set()
    for si, (replay_dir, session_dir, label) in enumerate(segments):
        with open(os.path.join(replay_dir, "timeline.json"), encoding="utf-8") as fh:
            timeline = json.load(fh)
        view = rp._bounds(timeline)
        for i, entry in enumerate(timeline):
            path = os.path.join(session_dir, str(entry["file"]))
            bgr = cv2.imread(path, cv2.IMREAD_COLOR)
            if bgr is None:
                raise FileNotFoundError(path)
            upright = geo.rotate_frame(bgr, rotation)
            key = (si, str(entry["file"]))
            boxes = mosaic.get(key, [])
            for box in boxes:
                upright = pixelate(upright, box, block)
            if boxes:
                used.add(key)
            left = rp.annotate(upright, entry)
            scale = rp.FRAME_H / float(left.shape[0])
            left = cv2.resize(left, (int(round(left.shape[1] * scale)), rp.FRAME_H))
            right = np.full((rp.FRAME_H, rp.PANEL, 3), 30, np.uint8)
            top = (rp.FRAME_H - rp.PANEL) // 2
            right[top:top + rp.PANEL] = rp.birdseye(timeline, i, rp.PANEL, view)
            text = label + ("  (face pixelated)" if boxes else "")
            cv2.putText(right, text, (8, rp.FRAME_H - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1,
                        cv2.LINE_AA)
            canvases.append(np.hstack([left, right]))
        counts.append(len(timeline))
    missing = sorted(set(mosaic) - used)
    if missing:
        raise ValueError(f"mosaic boxes for frames not in any timeline: {missing}")
    os.makedirs(os.path.dirname(os.path.abspath(out_gif)), exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for k, canvas in enumerate(canvases):
            cv2.imwrite(os.path.join(tmp, f"{k:04d}.png"), canvas)
        graph = (f"scale={width}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
                 "[b][p]paletteuse=dither=bayer")
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", f"{fps:g}", "-i",
                        os.path.join(tmp, "%04d.png"), "-filter_complex", graph, "-loop", "0", out_gif],
                       check=True)
    return counts


def main(argv: Sequence[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("curves")
    c.add_argument("--csv", required=True)
    c.add_argument("--out", required=True)
    c.add_argument("--close-mosaic", type=int, default=15)
    c.add_argument("--title", default="Onboard YOLO26n v3 (imgsz 416, 2 classes) - 100 epochs on V100")
    e = sub.add_parser("evolution")
    e.add_argument("--weights-dir", required=True)
    e.add_argument("--checkpoint", action="append", default=None, help="file.pt:epochs (repeatable)")
    e.add_argument("--frame", action="append", required=True)
    e.add_argument("--label", action="append", required=True)
    e.add_argument("--out", required=True, help="GIF path; a PNG with the same stem is written next to it")
    e.add_argument("--rotation", type=int, default=270)
    e.add_argument("--conf", type=float, default=0.30)
    e.add_argument("--imgsz", type=int, default=416)
    e.add_argument("--total-epochs", type=int, default=100)
    e.add_argument("--panel-height", type=int, default=400)
    r = sub.add_parser("replay")
    r.add_argument("--segment", nargs=3, action="append", required=True,
                   metavar=("REPLAY_DIR", "SESSION_DIR", "LABEL"))
    r.add_argument("--mosaic", action="append", default=[], help="SEGMENT:FILE:x1,y1,x2,y2 (repeatable)")
    r.add_argument("--out", required=True)
    r.add_argument("--rotation", type=int, default=270)
    r.add_argument("--fps", type=float, default=2.0)
    r.add_argument("--width", type=int, default=640)
    r.add_argument("--block", type=int, default=8, help="mosaic square size in upright-frame pixels")
    args = ap.parse_args(argv)
    if args.cmd == "curves":
        best, last = plot_curves(load_results(args.csv), args.out, args.close_mosaic, args.title)
        print(f"wrote {args.out} (best epoch {best}, last epoch {last})")
        return 0
    if args.cmd == "replay":
        segments = [(str(a), str(b), str(c)) for a, b, c in args.segment]
        frames = render_replay(segments, parse_mosaic(args.mosaic), args.out, args.rotation, args.fps,
                               args.width, args.block)
        print(f"wrote {args.out} (frames per segment {frames})")
        return 0
    if len(args.frame) != len(args.label):
        ap.error("give one --label per --frame")
    checkpoints = parse_checkpoints(args.checkpoint or DEFAULT_CHECKPOINTS)
    out_png = os.path.splitext(args.out)[0] + ".png"
    counts = render_evolution(args.weights_dir, checkpoints, args.frame, args.label, args.out, out_png,
                              args.rotation, args.conf, args.imgsz, args.total_epochs, args.panel_height)
    for (ckpt, epochs), row in zip(checkpoints, counts):
        print(f"{ckpt} ({epochs} ep): detections per frame {row}")
    print(f"wrote {args.out} and {out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
