#!/usr/bin/env python3
"""Live training progress for a YOLO run: last epoch row from results.csv + log tail + GPU state.

Redraws every --interval seconds until Ctrl-C (or once with --once). results.csv only gets a
row after each epoch finishes validation, so the log tail (last --log-lines lines of the nohup
log) is what shows per-batch progress and ETA while an epoch is still running.

  python3 scripts/yolo/watch_train_progress.py \
      --run-dir /home/jwroh/hdd/datasets/disaster_416/runs/v4_pilot_chair_backpack \
      --log /home/jwroh/hdd/qwencode_work/pilot_v4_train.log --interval 5
"""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
import time
from typing import List, Optional

# Ultralytics 8.4.x + YOLO26: l1 loss instead of dfl, metrics carry a "(B)" suffix.
KEEP_COLS = ("epoch", "train/box_loss", "train/cls_loss", "train/l1_loss",
             "metrics/precision(B)", "metrics/recall(B)", "metrics/mAP50(B)", "metrics/mAP50-95(B)",
             "val/box_loss", "val/cls_loss", "val/l1_loss")
_WARNED_COLS = False


def gpu_line() -> str:
    try:
        out = subprocess.run(
            ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu",
             "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:
        return "gpu: n/a"
    if not out:
        return "gpu: n/a"
    util, used, total, temp = [t.strip() for t in out.split(",")]
    return f"gpu: {util}% | {used}/{total} MiB | {temp}C"


def tail_lines(path: str, n: int) -> List[str]:
    if not path or not os.path.isfile(path):
        return []
    with open(path, "rb") as fh:
        fh.seek(0, os.SEEK_END)
        size = fh.tell()
        chunk = b""
        while size > 0 and chunk.count(b"\n") <= n:
            step = min(65536, size)
            size -= step
            fh.seek(size)
            chunk = fh.read(step) + chunk
    lines = [ln.rstrip("\n") for ln in chunk.decode("utf-8", "replace").splitlines() if ln.strip()]
    return lines[-n:]


def last_epoch_row(run_dir: str) -> Optional[List[str]]:
    path = os.path.join(run_dir, "results.csv")
    if not os.path.isfile(path):
        return None
    with open(path, newline="", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    if len(rows) < 2:
        return None
    header, last = rows[0], rows[-1]
    idx = {name: i for i, name in enumerate(header)}
    global _WARNED_COLS
    missing = [col for col in KEEP_COLS if col not in idx]
    if missing and not _WARNED_COLS:
        _WARNED_COLS = True
        print(f"watch: results.csv header missing: {', '.join(missing)}", file=sys.stderr)
    return [f"{col}={last[idx[col]].strip()}" for col in KEEP_COLS if col in idx]


def render(run_dir: str, log: str, log_lines: int) -> None:
    parts = [f"== watch_train_progress  {time.strftime('%H:%M:%S')}", gpu_line()]
    row = last_epoch_row(run_dir)
    if row:
        parts.append("epoch: " + "  ".join(row))
    else:
        parts.append("epoch: (results.csv yok — ilk epoch dogrulaması bekleniyor)")
    tail = tail_lines(log, log_lines)
    if tail:
        parts.append("log:")
        parts.extend("  " + ln for ln in tail)
    else:
        parts.append("log: (yok veya boş)")
    text = "\n".join(parts)
    sys.stdout.write("\x1b[2J\x1b[H" + text + "\n")
    sys.stdout.flush()


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", required=True, help="Ultralytics run folder (contains results.csv)")
    ap.add_argument("--log", default="", help="training nohup log to tail for batch progress")
    ap.add_argument("--interval", type=float, default=5.0)
    ap.add_argument("--log-lines", type=int, default=4)
    ap.add_argument("--once", action="store_true")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if not os.path.isdir(args.run_dir):
        raise SystemExit(f"run dir yok: {args.run_dir}")
    if args.once:
        render(args.run_dir, args.log, args.log_lines)
        return 0
    try:
        while True:
            render(args.run_dir, args.log, args.log_lines)
            time.sleep(args.interval)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
