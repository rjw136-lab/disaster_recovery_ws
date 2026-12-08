#!/usr/bin/env python3
"""Train the onboard YOLO26n (2 classes, imgsz 416) on a disaster_416 build.

Fixed hyperparameters: imgsz 416 (the NCNN model is exported and run at the same size), optimizer SGD, lrf 0.01,
mosaic 1.0, flipud 0.0, fliplr 0.5 and Ultralytics' HSV augmentation (hsv_h 0.015, hsv_s 0.7, hsv_v 0.4, written out
so that a change of Ultralytics' defaults does not change the run). Tunable schedule defaults match the v3 recipe
(#59): --lr0 0.003, --cos-lr (disable with --no-cos-lr), --close-mosaic 15, 100 epochs.
Defaults now use the v3 recipe; to reproduce v1/v2, pass --lr0 0.01 --no-cos-lr --close-mosaic 10.
The dataset must name exactly the classes the onboard node maps: 0 low_obstacle (Ch1), 1 person (Ch2).

Run inside the ROS container (Ultralytics and CUDA live there), with the data and the runs on the HDD, e.g.
  taskset -c 10-15 python3 scripts/yolo/train_yolo26n_416.py \
      --data /hdd/datasets/disaster_416/<build>/disaster_416.yaml --out /hdd/datasets/disaster_416/runs --name <run>
--save-period (default 10) keeps weights/epochN.pt so the same test frames can be rendered per epoch.
--motion-blur-aug opts in to albumentations motion-blur and low-light augmentation (off by default; needs
albumentations in the training container, fed to Ultralytics through its augmentations cfg key).
--dry-run prints the arguments without importing Ultralytics. The run folder gets train_config.json (arguments,
git commit, versions) next to Ultralytics' own args.yaml.
"""
import argparse
import json
import os
import subprocess
import sys
from typing import Any, Dict, List, Optional

import yaml

IMGSZ = 416
CLASSES = {0: "low_obstacle", 1: "person"}
SPEC_HYPERPARAMETERS: Dict[str, Any] = {
    "imgsz": IMGSZ,
    "optimizer": "SGD",
    "lrf": 0.01,
    "mosaic": 1.0,
    "hsv_h": 0.015,
    "hsv_s": 0.7,
    "hsv_v": 0.4,
    "flipud": 0.0,
    "fliplr": 0.5,
}


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", required=True, help="dataset yaml written by build_disaster_416.py")
    ap.add_argument("--out", required=True, help="Ultralytics project folder for the runs (on the HDD)")
    ap.add_argument("--name", required=True, help="run name; an existing run of that name is an error")
    ap.add_argument("--weights", default="yolo26n.pt", help="start weights (COCO-pretrained YOLO26n)")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--lr0", type=float, default=0.003, help="initial SGD learning rate (v3 recipe default 0.003)")
    ap.add_argument("--cos-lr", dest="cos_lr", action="store_true", default=True,
                    help="use cosine learning-rate schedule (default: on)")
    ap.add_argument("--no-cos-lr", dest="cos_lr", action="store_false",
                    help="disable cosine learning-rate schedule")
    ap.add_argument("--close-mosaic", type=int, default=15,
                    help="disable mosaic augmentation for the last N epochs (default 15)")
    ap.add_argument("--device", default="0", help="CUDA device index, or cpu")
    ap.add_argument("--workers", type=int, default=6, help="dataloader workers (match the CPUs given by taskset)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--fraction", type=float, default=1.0, help="fraction of the train split (smoke runs only)")
    ap.add_argument("--save-period", type=int, default=10,
                    help="keep weights/epochN.pt every N epochs (about 5 MB each) for the per-epoch evolution "
                         "video; -1 keeps only best.pt and last.pt")
    ap.add_argument("--motion-blur-aug", action="store_true",
                    help="opt-in albumentations motion-blur and low-light augmentation (MotionBlur, "
                         "RandomBrightnessContrast, GaussNoise) via the Ultralytics augmentations cfg key; "
                         "off by default so existing v3/v4 calls are unchanged")
    ap.add_argument("--dry-run", action="store_true")
    return ap.parse_args(argv)


def check_dataset_classes(data_yaml: str) -> Dict[int, str]:
    """Return the dataset's names; exit unless they are exactly CLASSES."""
    with open(data_yaml, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    raw = cfg.get("names", {})
    names = {int(k): str(v) for k, v in (raw.items() if isinstance(raw, dict) else enumerate(raw))}
    if names != CLASSES or int(cfg.get("nc", len(names))) != len(CLASSES):
        raise SystemExit(f"{data_yaml}: classes {names} (nc {cfg.get('nc')}), expected {CLASSES}")
    return names


def build_motion_blur_augmentations() -> List[Any]:
    """Albumentations transforms for --motion-blur-aug.

    Fed to Ultralytics through its augmentations cfg key (8.4.212: cfg/__init__.py allows the custom key,
    trainer.py serializes the transforms with A.to_dict, augment.py's Albumentations wrapper applies them).
    """
    try:
        import albumentations as A
    except ImportError as exc:
        raise SystemExit("--motion-blur-aug requires albumentations in the training container "
                         "(python3 -m pip install albumentations)") from exc
    return [
        A.MotionBlur(blur_limit=(3, 9), p=0.25),
        A.RandomBrightnessContrast(brightness_limit=(-0.35, 0.15), contrast_limit=0.20, p=0.35),
        A.GaussNoise(p=0.15),
    ]


def build_train_kwargs(args: argparse.Namespace) -> Dict[str, Any]:
    kwargs: Dict[str, Any] = {
        "data": os.path.abspath(args.data),
        "epochs": int(args.epochs),
        "batch": int(args.batch),
        "lr0": float(args.lr0),
        "cos_lr": bool(args.cos_lr),
        "close_mosaic": int(args.close_mosaic),
        "device": args.device,
        "workers": int(args.workers),
        "seed": int(args.seed),
        "deterministic": True,
        "fraction": float(args.fraction),
        "save_period": int(args.save_period),
        "project": os.path.abspath(args.out),
        "name": args.name,
        "exist_ok": False,
        "plots": True,
    }
    kwargs.update(SPEC_HYPERPARAMETERS)
    return kwargs


def _git_commit() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        return subprocess.run(["git", "-C", here, "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    check_dataset_classes(args.data)
    kwargs = build_train_kwargs(args)
    if args.motion_blur_aug:
        kwargs["augmentations"] = build_motion_blur_augmentations()

    def json_safe(d: Dict[str, Any]) -> Dict[str, Any]:
        out = dict(d)
        if "augmentations" in out:
            out["augmentations"] = [type(t).__name__ for t in out["augmentations"]]
        return out

    if args.dry_run:
        print(json.dumps({"weights": args.weights, **json_safe(kwargs)}, indent=2))
        return 0
    if os.path.exists(os.path.join(kwargs["project"], args.name)):
        raise SystemExit(f"run folder {os.path.join(kwargs['project'], args.name)} exists; pick another --name")
    import torch
    import ultralytics
    from ultralytics import YOLO

    model = YOLO(args.weights)
    model.train(**kwargs)
    trainer = model.trainer
    save_dir = str(trainer.save_dir) if trainer is not None else os.path.join(kwargs["project"], args.name)
    record = {
        "weights": args.weights,
        "motion_blur_aug": bool(args.motion_blur_aug),
        "train_kwargs": json_safe(kwargs),
        "git_commit": _git_commit(),
        "ultralytics": ultralytics.__version__,
        "torch": torch.__version__,
        "python": sys.version.split()[0],
    }
    with open(os.path.join(save_dir, "train_config.json"), "w", encoding="utf-8") as f:
        json.dump(record, f, indent=2)
    print(f"best weights: {os.path.join(save_dir, 'weights', 'best.pt')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
