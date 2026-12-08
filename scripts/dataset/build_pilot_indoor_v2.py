#!/usr/bin/env python3
"""Build the isolated pilot indoor dataset v2 (office chair + floor backpacks) on top of disaster_416.

Difference from build_pilot_indoor_v1.py: the chair source is the raw Roboflow export
``hello-b8uin/office-chair-uckic`` (classes already labeled chair/person, remapped by name to
0=low_obstacle / 1=person) instead of the pseudo-labeled table-and-chair-legs staging. The backpack
sources (abandoned-w7arq raw with IoU==0 filter, backpack-n01jj staging supplement) and the baseline
merge are unchanged from v1.

Inputs (all read-only):
  --raw-root      root of roboflow_pilot_raw (download_roboflow.py output folders)
  --staging-root  root of pseudo_label_persons.py --roboflow-src outputs (backpack_n01jj_pseudo)
  --baseline      disaster_416 build (build_v3_clean): regression val/test + train merge source
  --out           NEW pilot build folder (existing folder is an error)
  --dry-run       compute and print all filter counts, write nothing

Filters (pilot v2 spec 2026-12-09):
  #1 office chair (raw export): remap chair->0, person->1; drop images with >= 2 black corners
     (8x8 patch per corner, mean < 3.0 and std < 2.0); consecutive 8x8 dHash dedup (Hamming <= 6,
     same convention as v1 backpack/leg4 paths); cap 600 (uniform stride, keep all if <= 600).
  #2 backpack primary (raw export): keep images with >= 1 backpack box whose IoU == 0.0 against
     every person box in the same image; remap backpack -> 0, person -> 1; consecutive dHash dedup;
     cap 400 (v1 code path, imported unchanged).
  #3 backpack supplement (staging): uniform subsample 60 (v1 code path).
  Kept new images: SHA-256 dedup against baseline val+test, then 90% train / 10% val_ood (seed 0).

Run inside the ROS container (numpy + PIL live there):
  python3 scripts/dataset/build_pilot_indoor_v2.py \
      --raw-root /hdd/datasets/roboflow_pilot_raw \
      --staging-root /hdd/datasets/disaster_416_pilot_staging \
      --baseline /hdd/datasets/disaster_416/build_v3_clean \
      --out /hdd/datasets/disaster_416/build_pilot_indoor_v2
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import random
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import yaml

from build_pilot_indoor_v1 import (Entry, SPLITS, black_corner_count, collect_backpack_primary,
                                   collect_staging, dhash64, find_image, hamming, read_label_lines,
                                   sha256_of, stride_take, xyxy_to_yolo_line, yolo_to_xyxy)


def seg_line_to_xyxy(line: str) -> Optional[Tuple[int, float, float, float, float]]:
    """YOLO-seg polygon line (cls + normalized xy pairs) -> axis-aligned bbox; None if not a polygon.

    The v47 export mixes 39 polygon lines (mainly ezgif-frame-* files) into an otherwise detect-format
    label set; dropping them would leave present chairs as empty-label negatives, so convert to bbox.
    """
    parts = line.split()
    if len(parts) < 7 or (len(parts) - 1) % 2 != 0:
        return None
    try:
        cls = int(float(parts[0]))
        xs = [float(v) for v in parts[1::2]]
        ys = [float(v) for v in parts[2::2]]
    except ValueError:
        return None
    return cls, min(xs), min(ys), max(xs), max(ys)


def collect_chair_office(raw_dir: str, tag: str) -> Tuple[List[Entry], Dict[str, int]]:
    """Raw office-chair-uckic export: name-based remap to 0/1 + black-corner/dHash/cap-600 filters."""
    yaml_path = os.path.join(raw_dir, 'data.yaml')
    with open(yaml_path, encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    names = cfg['names']
    if isinstance(names, dict):
        names = [names[i] for i in sorted(names, key=int)]
    id_of = {name: i for i, name in enumerate(names)}
    for need in ('chair', 'person'):
        if need not in id_of:
            raise SystemExit(f'{yaml_path}: class {need!r} yok')
    cid, pid = id_of['chair'], id_of['person']

    stats: Dict[str, int] = {'scanned': 0, 'malformed_boxes': 0, 'boxes_dropped_other': 0,
                             'seg_to_bbox_converted': 0,
                             'black_corner_dropped': 0, 'dhash_dup_dropped': 0, 'cap_dropped': 0,
                             'kept': 0, 'kept_c0': 0, 'kept_c1': 0, 'no_box_kept': 0}
    entries: List[Entry] = []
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
            new_lines = []
            for ln in read_label_lines(os.path.join(lbl_dir, lp)):
                b = yolo_to_xyxy(ln)
                if b is None:
                    b = seg_line_to_xyxy(ln)
                    if b is None:
                        stats['malformed_boxes'] += 1
                        continue
                    stats['seg_to_bbox_converted'] += 1
                if b[0] == cid:
                    new_lines.append(xyxy_to_yolo_line(0, *b[1:]))
                elif b[0] == pid:
                    new_lines.append(xyxy_to_yolo_line(1, *b[1:]))
                else:
                    stats['boxes_dropped_other'] += 1
            entries.append(Entry(tag, ip, new_lines, split))

    kept1 = [e for e in entries if black_corner_count(e.image) < 2]
    stats['black_corner_dropped'] = len(entries) - len(kept1)
    kept2: List[Entry] = []
    hashes: List[int] = []
    for e in kept1:
        h = dhash64(e.image)
        if hashes and hamming(h, hashes[-1]) <= 6:
            stats['dhash_dup_dropped'] += 1
            continue
        kept2.append(e)
        hashes.append(h)
    take = stride_take(len(kept2), 600)
    stats['cap_dropped'] = len(kept2) - len(take)
    final = [kept2[i] for i in take]
    for e in final:
        if not e.label_lines:
            stats['no_box_kept'] += 1
        for ln in e.label_lines:
            if ln.startswith('0 '):
                stats['kept_c0'] += 1
            elif ln.startswith('1 '):
                stats['kept_c1'] += 1
    stats['kept'] = len(final)
    return final, stats


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw-root', required=True)
    ap.add_argument('--staging-root', required=True)
    ap.add_argument('--baseline', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--dry-run', action='store_true')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    chair_cands = sorted(glob.glob(os.path.join(args.raw_root, 'hello-b8uin__office-chair-uckic__v*')))
    bp_raw = os.path.join(args.raw_root, 'getting__abandoned-w7arq__v25')
    if not chair_cands or not os.path.isdir(bp_raw):
        raise SystemExit('raw dataset folders missing (run download_roboflow.py first)')
    chair_raw = chair_cands[-1]

    report: Dict[str, object] = {'chair_raw': chair_raw}

    chair_entries, chair_stats = collect_chair_office(chair_raw, 'oc')
    report['chair_office'] = chair_stats

    bp_entries, bp_stats = collect_backpack_primary(bp_raw, 'bp')
    report['backpack_primary'] = bp_stats

    bs_entries, bs_stats = collect_staging(
        os.path.join(args.staging_root, 'backpack_n01jj_pseudo'), 'bs')
    take = stride_take(len(bs_entries), 60)
    bs_final = [bs_entries[i] for i in take]
    report['backpack_supplement'] = {'staging_total': len(bs_entries), 'kept': len(bs_final)}

    new_pool = chair_entries + bp_entries + bs_final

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

    def link_image(src: str, dst_dir: str) -> str:
        ext = os.path.splitext(src)[1]
        stem = os.path.splitext(os.path.basename(src))[0]
        dst = os.path.join(dst_dir, stem + ext)
        if not os.path.lexists(dst):
            os.symlink(os.path.relpath(src, dst_dir), dst)
        return stem

    baseline_linked = {}
    for split in ('train', 'val', 'test'):
        b_img = os.path.join(args.baseline, 'images', split)
        b_lbl = os.path.join(args.baseline, 'labels', split)
        n = 0
        for name in sorted(os.listdir(b_img)):
            if not name.lower().endswith(('.jpg', '.jpeg', '.png')):
                continue
            stem = os.path.splitext(name)[0]
            link_image(os.path.join(b_img, name), os.path.join(out, 'images', split))
            src_lbl = os.path.join(b_lbl, stem + '.txt')
            if os.path.isfile(src_lbl):
                dst_lbl = os.path.join(out, 'labels', split, stem + '.txt')
                if not os.path.lexists(dst_lbl):
                    os.symlink(os.path.relpath(src_lbl, os.path.dirname(dst_lbl)), dst_lbl)
            n += 1
        baseline_linked[split] = n
    report['baseline_linked'] = baseline_linked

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

    base_train_c0 = base_train_c1 = base_train_imgs = 0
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

    yaml_path = os.path.join(out, 'disaster_416_pilot_indoor_v2.yaml')
    with open(yaml_path, 'w', encoding='utf-8') as fh:
        fh.write("# Built by scripts/dataset/build_pilot_indoor_v2.py (pilot v2 2026-12-09).\n")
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
    with open(os.path.join(out, 'pilot_v2_build_report.json'), 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=1, ensure_ascii=False)
    print(json.dumps(report, indent=1, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
