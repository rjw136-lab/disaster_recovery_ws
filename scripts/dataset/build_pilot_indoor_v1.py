#!/usr/bin/env python3
"""Build the isolated pilot indoor dataset (chair legs + floor backpacks) on top of disaster_416.

Inputs (all read-only):
  --raw-root      root of roboflow_pilot_raw (download_roboflow.py output folders)
  --staging-root  root of pseudo_label_persons.py --roboflow-src outputs
                  (chair_legs_pseudo, backpack_n01jj_pseudo)
  --baseline      disaster_416 build (build_v3_clean): regression val/test + train merge source
  --out           NEW pilot build folder (existing folder is an error)
  --leg4-staging optional extra chair-leg dataset staging folder (skipped by default)
  --dry-run       compute and print all filter counts, write nothing

Filters (pilot spec 2026-12-08):
  #1 chair legs (staging): drop images with >= 2 black corners (8x8 patch per corner,
     mean < 3.0 and std < 2.0), cap 600 (uniform stride).
  #2 backpack primary (raw export): keep images with >= 1 backpack box whose IoU == 0.0
     against every person box in the same image; remap backpack -> 0, person -> 1, drop the
     other classes; consecutive dHash dedup (8x8 dHash, Hamming <= 6); cap 400.
  #3 backpack supplement (staging): uniform subsample 60.
  #4 optional leg dataset (staging): black-corner filter, dHash dedup, cap 300.
  Kept new images: SHA-256 dedup against baseline val+test, then 90% train / 10% val_ood (seed 0).

Run inside the ROS container (numpy + PIL live there):
  python3 scripts/dataset/build_pilot_indoor_v1.py \
      --raw-root /hdd/datasets/roboflow_pilot_raw \
      --staging-root /hdd/datasets/disaster_416_pilot_staging \
      --baseline /hdd/datasets/disaster_416/build_v3_clean \
      --out /hdd/datasets/disaster_416/build_pilot_indoor_v1
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import random
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml
from PIL import Image

IMAGE_EXTS = ('.jpg', '.jpeg', '.png', '.JPG', '.JPEG', '.PNG')
SPLITS = ('train', 'valid', 'test')


def find_image(img_dir: str, stem: str) -> Optional[str]:
    for ext in IMAGE_EXTS:
        cand = os.path.join(img_dir, stem + ext)
        if os.path.isfile(cand):
            return cand
    return None


def read_label_lines(label_path: str) -> List[str]:
    if not os.path.isfile(label_path):
        return []
    with open(label_path, encoding='utf-8') as fh:
        return [ln for ln in fh if ln.strip()]


def black_corner_count(image_path: str) -> int:
    """Number of 8x8 corner patches that are pure black (mean < 3.0 and std < 2.0)."""
    arr = np.asarray(Image.open(image_path).convert('L'), dtype=np.float64)
    h, w = arr.shape
    if h < 16 or w < 16:
        return 4
    corners = (arr[0:8, 0:8], arr[0:8, w - 8:w], arr[h - 8:h, 0:8], arr[h - 8:h, w - 8:w])
    n = 0
    for patch in corners:
        if patch.mean() < 3.0 and patch.std() < 2.0:
            n += 1
    return n


def dhash64(image_path: str) -> int:
    im = Image.open(image_path).convert('L').resize((9, 8), Image.Resampling.BILINEAR)
    px = list(im.getdata())
    bits = 0
    for r in range(8):
        for c in range(8):
            bits = (bits << 1) | (1 if px[r * 9 + c] < px[r * 9 + c + 1] else 0)
    return bits


def hamming(a: int, b: int) -> int:
    return bin(a ^ b).count('1')


def yolo_to_xyxy(line: str) -> Optional[Tuple[int, float, float, float, float]]:
    parts = line.split()
    if len(parts) != 5:
        return None
    try:
        cls = int(float(parts[0]))
        cx, cy, bw, bh = (float(v) for v in parts[1:5])
    except ValueError:
        return None
    return cls, cx - bw / 2.0, cy - bh / 2.0, cx + bw / 2.0, cy + bh / 2.0


def xyxy_to_yolo_line(cls: int, x0: float, y0: float, x1: float, y1: float) -> str:
    return f'{cls} {(x0 + x1) / 2.0:.6f} {(y0 + y1) / 2.0:.6f} {x1 - x0:.6f} {y1 - y0:.6f}\n'


def box_iou(a: Sequence[float], b: Sequence[float]) -> float:
    """IoU of xyxy boxes; 0.0 when they do not overlap."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    if inter <= 0.0:
        return 0.0
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def stride_take(n: int, k: int) -> List[int]:
    """Exactly min(n, k) evenly spread indices, deterministic."""
    if n <= k:
        return list(range(n))
    chosen: List[int] = []
    seen = set()
    for i in range(k):
        j = int(round(i * (n - 1) / (k - 1))) if k > 1 else 0
        while j in seen and j < n:
            j += 1
        if j < n and j not in seen:
            seen.add(j)
            chosen.append(j)
    return sorted(seen)


class Entry:
    __slots__ = ('tag', 'image', 'label_lines', 'split')

    def __init__(self, tag: str, image: str, label_lines: List[str], split: str):
        self.tag = tag
        self.image = image
        self.label_lines = label_lines
        self.split = split


def collect_staging(staging_dir: str, tag: str) -> Tuple[List[Entry], Dict[str, int]]:
    """Staging from pseudo_label_persons.py: labels already remapped to 0/1."""
    if not os.path.isdir(staging_dir):
        raise SystemExit(f'staging yok: {staging_dir} (run pseudo_label_persons.py first)')
    entries: List[Entry] = []
    stats: Dict[str, int] = {}
    for split in SPLITS:
        lbl_dir = os.path.join(staging_dir, split, 'labels')
        img_dir = os.path.join(staging_dir, split, 'images')
        if not os.path.isdir(lbl_dir):
            continue
        kept = dropped = 0
        for lp in sorted(os.listdir(lbl_dir)):
            if not lp.endswith('.txt'):
                continue
            stem = lp[:-4]
            ip = find_image(img_dir, stem)
            if ip is None:
                dropped += 1
                continue
            lines = read_label_lines(os.path.join(lbl_dir, lp))
            cls = {int(float(ln.split()[0])) for ln in lines if ln.split()}
            if cls - {0, 1}:
                dropped += 1
                continue
            entries.append(Entry(tag, ip, lines, split))
            kept += 1
        stats[split] = {'kept': kept, 'dropped': dropped}
    stats['total'] = len(entries)
    return entries, stats


def collect_backpack_primary(raw_dir: str, tag: str) -> Tuple[List[Entry], Dict[str, int]]:
    """Raw abandoned-w7arq export: IoU==0 backpack-vs-person filter + remap backpack/person."""
    yaml_path = os.path.join(raw_dir, 'data.yaml')
    with open(yaml_path, encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    names = cfg['names']
    if isinstance(names, dict):
        names = [names[i] for i in sorted(names, key=int)]
    id_of = {name: i for i, name in enumerate(names)}
    for need in ('backpack', 'person'):
        if need not in id_of:
            raise SystemExit(f'{yaml_path}: class {need!r} yok')
    bid, pid = id_of['backpack'], id_of['person']

    stats: Dict[str, int] = {'scanned': 0, 'no_backpack': 0, 'iou_overlap': 0, 'dhash_dup': 0, 'cap': 0}
    pool: List[Entry] = []
    hashes: List[int] = []
    for split in SPLITS:
        lbl_dir = os.path.join(raw_dir, split, 'labels')
        img_dir = os.path.join(raw_dir, split, 'images')
        if not os.path.isdir(lbl_dir):
            continue
        for lp in sorted(os.listdir(lbl_dir)):
            if not lp.endswith('.txt'):
                continue
            stem = lp[:-4]
            ip = find_image(img_dir, stem)
            if ip is None:
                continue
            stats['scanned'] += 1
            lines = read_label_lines(os.path.join(lbl_dir, lp))
            boxes = [b for b in (yolo_to_xyxy(ln) for ln in lines) if b]
            backpack = [b for b in boxes if b[0] == bid]
            persons = [b for b in boxes if b[0] == pid]
            if not backpack:
                stats['no_backpack'] += 1
                continue
            # keep only a backpack box with IoU == 0.0 against every person box (no worn bags)
            if not any(all(box_iou(b[1:], p[1:]) == 0.0 for p in persons) for b in backpack):
                stats['iou_overlap'] += 1
                continue
            new_lines = [xyxy_to_yolo_line(0 if b[0] == bid else 1, *b[1:])
                         for b in boxes if b[0] in (bid, pid)]
            pool.append(Entry(tag, ip, new_lines, split))
            hashes.append(dhash64(ip))
    # consecutive dHash dedup in pool order
    kept: List[Entry] = []
    kept_hashes: List[int] = []
    for e, h in zip(pool, hashes):
        if kept_hashes and hamming(h, kept_hashes[-1]) <= 6:
            stats['dhash_dup'] += 1
            continue
        kept.append(e)
        kept_hashes.append(h)
    take = stride_take(len(kept), 400)
    stats['cap'] = len(kept) - len(take)
    entries = [kept[i] for i in take]
    stats['kept'] = len(entries)
    return entries, stats


def sha256_of(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw-root', required=True)
    ap.add_argument('--staging-root', required=True)
    ap.add_argument('--baseline', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--leg4-staging', default='')
    ap.add_argument('--dry-run', action='store_true')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    chair_raw = os.path.join(args.raw_root, 'hh-hh-nfwyj__table-and-chair-legs-91pwc__v1')
    bp_raw = os.path.join(args.raw_root, 'getting__abandoned-w7arq__v25')
    if not os.path.isdir(chair_raw) or not os.path.isdir(bp_raw):
        raise SystemExit('raw dataset folders missing (run download_roboflow.py first)')

    report: Dict[str, object] = {}

    # #1 chair legs: staging labels + black-corner filter + cap 600
    chair_entries, chair_stats = collect_staging(
        os.path.join(args.staging_root, 'chair_legs_pseudo'), 'c1')
    before = len(chair_entries)
    chair_kept = [e for e in chair_entries if black_corner_count(e.image) < 2]
    chair_dropped_black = before - len(chair_kept)
    take = stride_take(len(chair_kept), 600)
    chair_final = [chair_kept[i] for i in take]
    report['chair_legs'] = {'staging_total': before, 'black_corner_dropped': chair_dropped_black,
                            'cap_dropped': before - chair_dropped_black - len(chair_final),
                            'kept': len(chair_final), 'raw_src': chair_raw}

    # #2 backpack primary
    bp_entries, bp_stats = collect_backpack_primary(bp_raw, 'bp')
    report['backpack_primary'] = bp_stats

    # #3 backpack supplement: uniform 60
    bs_entries, bs_stats = collect_staging(
        os.path.join(args.staging_root, 'backpack_n01jj_pseudo'), 'bs')
    take = stride_take(len(bs_entries), 60)
    bs_final = [bs_entries[i] for i in take]
    report['backpack_supplement'] = {'staging_total': len(bs_entries), 'kept': len(bs_final)}

    new_pool = chair_final + bp_entries + bs_final
    if args.leg4_staging:
        lg4_entries, lg4_stats = collect_staging(args.leg4_staging, 'lg4')
        lg4_kept = [e for e in lg4_entries if black_corner_count(e.image) < 2]
        kept_hashes = []
        ded = []
        for e in lg4_kept:
            h = dhash64(e.image)
            if kept_hashes and hamming(h, kept_hashes[-1]) <= 6:
                continue
            kept_hashes.append(h)
            ded.append(e)
        take = stride_take(len(ded), 300)
        new_pool += [ded[i] for i in take]
        report['leg4'] = {'staging_total': len(lg4_entries), 'kept': len(take)}

    # SHA-256 dedup vs baseline val+test
    base_hashes = set()
    for split in ('val', 'test'):
        img_dir = os.path.join(args.baseline, 'images', split)
        for name in sorted(os.listdir(img_dir)):
            if name.lower().endswith(('.jpg', '.jpeg', '.png')):
                base_hashes.add(sha256_of(os.path.join(img_dir, name)))
    deduped = []
    sha_dropped = 0
    for e in new_pool:
        if sha256_of(e.image) in base_hashes:
            sha_dropped += 1
            continue
        deduped.append(e)
    report['sha256_dedup_dropped'] = sha_dropped

    # 90/10 split
    rng = random.Random(0)
    shuffled = deduped[:]
    rng.shuffle(shuffled)
    n_ood = round(0.10 * len(shuffled))
    val_ood = shuffled[:n_ood]
    train_add = shuffled[n_ood:]
    report['split'] = {'val_ood': len(val_ood), 'train_add': len(train_add)}

    if args.dry_run:
        report['mode'] = 'dry-run'
        print(json.dumps(report, indent=1, ensure_ascii=False))
        return 0

    out = args.out
    if os.path.exists(out):
        raise SystemExit(f'out already exists: {out}')
    for sub in ('images/train', 'labels/train', 'images/val', 'labels/val',
                'images/test', 'labels/test', 'images/val_ood', 'labels/val_ood'):
        os.makedirs(os.path.join(out, sub), exist_ok=True)

    def link_image(src: str, dst_dir: str, new_stem: Optional[str]) -> str:
        ext = os.path.splitext(src)[1]
        stem = new_stem if new_stem else os.path.splitext(os.path.basename(src))[0]
        dst = os.path.join(dst_dir, stem + ext)
        if not os.path.lexists(dst):
            os.symlink(os.path.relpath(src, dst_dir), dst)
        return stem

    # baseline train/val/test: per-file symlinks (cache stays inside the pilot folder)
    for split in ('train', 'val', 'test'):
        b_img = os.path.join(args.baseline, 'images', split)
        b_lbl = os.path.join(args.baseline, 'labels', split)
        for name in sorted(os.listdir(b_img)):
            if not name.lower().endswith(('.jpg', '.jpeg', '.png')):
                continue
            stem = os.path.splitext(name)[0]
            link_image(os.path.join(b_img, name), os.path.join(out, 'images', split), None)
            src_lbl = os.path.join(b_lbl, stem + '.txt')
            if os.path.isfile(src_lbl):
                dst_lbl = os.path.join(out, 'labels', split, stem + '.txt')
                if not os.path.lexists(dst_lbl):
                    os.symlink(os.path.relpath(src_lbl, os.path.dirname(dst_lbl)), dst_lbl)

    def write_new(entries: Sequence[Entry], split: str) -> Tuple[int, int, int]:
        n_img = n_c0 = n_c1 = 0
        for e in entries:
            stem = f"{e.tag}__{os.path.splitext(os.path.basename(e.image))[0]}"
            ext = os.path.splitext(e.image)[1]
            dst = os.path.join(out, 'images', split, stem + ext)
            if not os.path.lexists(dst):
                os.symlink(os.path.relpath(e.image, os.path.dirname(dst)), dst)
            with open(os.path.join(out, 'labels', split, stem + '.txt'), 'w', encoding='utf-8') as fh:
                fh.writelines(e.label_lines)
            n_img += 1
            for ln in e.label_lines:
                if ln.startswith('0 '):
                    n_c0 += 1
                elif ln.startswith('1 '):
                    n_c1 += 1
        return n_img, n_c0, n_c1

    n_tr_img, n_tr_c0, n_tr_c1 = write_new(train_add, 'train')
    n_ood_img, n_ood_c0, n_ood_c1 = write_new(val_ood, 'val_ood')

    # baseline train class counts (for the share report)
    base_train_c0 = base_train_c1 = 0
    base_train_imgs = 0
    b_lbl = os.path.join(args.baseline, 'labels', 'train')
    b_img = os.path.join(args.baseline, 'images', 'train')
    for name in sorted(os.listdir(b_img)):
        if not name.lower().endswith(('.jpg', '.jpeg', '.png')):
            continue
        base_train_imgs += 1
        lp = os.path.join(b_lbl, os.path.splitext(name)[0] + '.txt')
        for ln in read_label_lines(lp):
            if ln.startswith('0 '):
                base_train_c0 += 1
            elif ln.startswith('1 '):
                base_train_c1 += 1

    yaml_path = os.path.join(out, 'disaster_416_pilot_indoor_v1.yaml')
    with open(yaml_path, 'w', encoding='utf-8') as fh:
        fh.write("# Built by scripts/dataset/build_pilot_indoor_v1.py (pilot 2026-12-08).\n")
        fh.write("train: images/train\nval: images/val\ntest: images/test\nval_ood: images/val_ood\n")
        fh.write("nc: 2\nnames:\n  0: low_obstacle\n  1: person\n")

    total_train_imgs = base_train_imgs + n_tr_img
    report['final'] = {
        'train_images': total_train_imgs,
        'train_low_obstacle_boxes': base_train_c0 + n_tr_c0,
        'train_person_boxes': base_train_c1 + n_tr_c1,
        'baseline_train_images': base_train_imgs,
        'baseline_train_c0': base_train_c0,
        'baseline_train_c1': base_train_c1,
        'new_train_images': n_tr_img,
        'new_train_c0': n_tr_c0,
        'new_train_c1': n_tr_c1,
        'new_share_percent': round(100.0 * n_tr_img / total_train_imgs, 2),
        'val_ood_images': n_ood_img,
        'val_ood_c0': n_ood_c0,
        'val_ood_c1': n_ood_c1,
        'yaml': yaml_path,
    }
    report['mode'] = 'build'
    with open(os.path.join(out, 'pilot_build_report.json'), 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=1, ensure_ascii=False)
    print(json.dumps(report, indent=1, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
