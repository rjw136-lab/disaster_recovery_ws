#!/usr/bin/env python3
"""Merge ORG, Roboflow fallen-person and TurtleBot3 captures into one YOLO dataset (disaster_416).

Classes: 0 = low_obstacle (Ch1, r=0.22 m), 1 = person (Ch2, r=0.55 m).

Sources
  --org DIR          output of ``org_masks_to_yolo.py convert`` (manifest.csv, images/, labels/; class 0 only).
  --org-person MODE  ORG frames show bystanders with no person label. Choose how to handle them:
                       pseudo   append class-1 boxes from --org-person-labels (pseudo_label_persons.py)
                       exclude  drop every ORG frame that has a pseudo person box
                       none     keep frames as they are (people become background; not recommended)
  --roboflow DIR     a Roboflow "yolov8" export (data.yaml + train/valid/test). Repeatable.
                     Class names are mapped with --rf-person-names / --rf-drop-names; an unknown
                     name stops the build. Polygon labels become boxes; same-class boxes with
                     IoU >= --dedup-iou are merged; byte-identical re-uploads (same name before
                     ``.rf.<hash>``) are kept once with their labels combined.
  --tb3 DIR          folder of collect_tb3_frames.py sessions after labelling. Per session only
                     frames with ``labels/<stem>.txt`` are used (an empty file = background).

Split: every frame belongs to a group (ORG scene, Roboflow video run, TB3 session) and whole
groups go to train/val/test so near-identical frames never straddle splits. Groups are
assigned greedily, largest first, to the split furthest below its target share
(--ratios, default 0.70,0.15,0.15) separately for each source; --split-override pins a group.

Output (--out)::

    images/{train,val,test}/*.jpg   labels/{train,val,test}/*.txt
    disaster_416.yaml               no ``path:`` key, so it resolves next to the yaml on any host
    split_manifest.csv              one row per frame: file, source, group, split, box counts
    build_report.json               per-source / per-split frame and box counts, mix ratios
    viz/<split>/*.jpg               --viz N previews per split for visual review
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import random
import re
import shutil
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

CLASS_NAMES = {0: 'low_obstacle', 1: 'person'}
SPLITS = ('train', 'val', 'test')
IMG_EXTS = ('.jpg', '.jpeg', '.png', '.bmp')
RF_SUFFIX_RE = re.compile(r'\.rf\.[0-9a-f]+\.\w+$', re.IGNORECASE)
RF_STEM_EXT_RE = re.compile(r'_(jpg|jpeg|png|bmp)$', re.IGNORECASE)
DEFAULT_PERSON_NAMES = 'fallen,lying,sitting,standing,fall,stand,0,1,person'
DEFAULT_DROP_NAMES = 'object'

Box = Tuple[int, float, float, float, float]  # class, cx, cy, w, h (normalised)


@dataclass
class Frame:
    source: str
    group: str
    image: str  # absolute source path
    out_stem: str
    boxes: List[Box] = field(default_factory=list)
    split: str = ''


# ---------------------------------------------------------------------------
# Label helpers (unit tested)
# ---------------------------------------------------------------------------
def parse_yolo_line(line: str) -> Optional[Tuple[int, float, float, float, float]]:
    """Parse a YOLO box or polygon line into (cls, cx, cy, w, h); polygons become their bounding box."""
    p = line.split()
    if len(p) < 5:
        return None
    cls = int(float(p[0]))
    vals = [float(v) for v in p[1:]]
    if len(vals) == 4:
        cx, cy, w, h = vals
        x0, y0, x1, y1 = cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2
    else:
        if len(vals) % 2:
            vals = vals[:-1]
        xs, ys = vals[0::2], vals[1::2]
        x0, y0, x1, y1 = min(xs), min(ys), max(xs), max(ys)
    x0, y0 = max(0.0, x0), max(0.0, y0)
    x1, y1 = min(1.0, x1), min(1.0, y1)
    if x1 <= x0 or y1 <= y0:
        return None
    return cls, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0


def box_iou(a: Box, b: Box) -> float:
    ax0, ay0, ax1, ay1 = a[1] - a[3] / 2, a[2] - a[4] / 2, a[1] + a[3] / 2, a[2] + a[4] / 2
    bx0, by0, bx1, by1 = b[1] - b[3] / 2, b[2] - b[4] / 2, b[1] + b[3] / 2, b[2] + b[4] / 2
    iw = max(0.0, min(ax1, bx1) - max(ax0, bx0))
    ih = max(0.0, min(ay1, by1) - max(ay0, by0))
    inter = iw * ih
    union = a[3] * a[4] + b[3] * b[4] - inter
    return inter / union if union > 0 else 0.0


def dedup_boxes(boxes: Sequence[Box], iou_thr: float) -> List[Box]:
    """Drop a box when an already kept box of the same class overlaps it by IoU >= iou_thr."""
    kept: List[Box] = []
    for b in sorted(boxes, key=lambda x: -(x[3] * x[4])):
        if all(k[0] != b[0] or box_iou(k, b) < iou_thr for k in kept):
            kept.append(b)
    return kept


def read_label_file(path: str) -> List[Tuple[int, float, float, float, float]]:
    out = []
    if not os.path.isfile(path):
        return out
    with open(path) as fh:
        for line in fh:
            b = parse_yolo_line(line)
            if b is not None:
                out.append(b)
    return out


def format_boxes(boxes: Iterable[Box]) -> str:
    return ''.join(f'{c} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n' for c, cx, cy, w, h in boxes)


def rf_base_name(fname: str) -> str:
    """'img9333_jpg.rf.<hash>.jpg' -> 'img9333' (the name the image had before Roboflow).

    Re-uploaded files can carry the extension twice ('img8497_jpeg_jpg.rf...'), so strip until stable.
    """
    name = RF_SUFFIX_RE.sub('', fname)
    while True:
        stripped = RF_STEM_EXT_RE.sub('', name)
        if stripped == name:
            return name
        name = stripped


def frame_run_groups(names: Sequence[str], gap: int) -> Dict[str, str]:
    """Group names like 'split5_014' / 'img9333' into runs of consecutive numbers per prefix.

    Frames extracted from one video are numbered consecutively, so a run whose numbers are at
    most ``gap`` apart is treated as one video. Names without a trailing number form one group
    per prefix.
    """
    by_prefix: Dict[str, List[Tuple[int, str]]] = defaultdict(list)
    out: Dict[str, str] = {}
    for n in names:
        m = re.match(r'^(.*?)(\d+)$', n)
        if m and m.group(1):
            by_prefix[m.group(1)].append((int(m.group(2)), n))
        else:
            out[n] = f'{n}'
    for prefix, items in by_prefix.items():
        items.sort()
        run_id, last = 0, None
        for num, n in items:
            if last is not None and num - last > gap:
                run_id += 1
            out[n] = f'{prefix.rstrip("_-")}#{run_id}'
            last = num
    return out


def assign_splits(group_sizes: Dict[str, int], ratios: Sequence[float], seed: int = 0,
                  pinned: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    """Greedy group -> split assignment that tracks the target frame shares."""
    pinned = dict(pinned or {})
    total = float(sum(group_sizes.values())) or 1.0
    target = {s: r * total for s, r in zip(SPLITS, ratios)}
    have = {s: 0.0 for s in SPLITS}
    out: Dict[str, str] = {}
    for g, s in pinned.items():
        if g in group_sizes:
            out[g] = s
            have[s] += group_sizes[g]
    rng = random.Random(seed)
    free = [g for g in group_sizes if g not in out]
    rng.shuffle(free)
    free.sort(key=lambda g: -group_sizes[g])  # stable: ties keep the seeded order
    active = [s for s, r in zip(SPLITS, ratios) if r > 0]
    # make sure every active split gets a group when there are enough groups
    for s in sorted(active, key=lambda s: target[s]):
        if have[s] == 0 and len(free) > 0 and len(group_sizes) >= len(active):
            # the smallest group that still exists, so the large ones stay free for train
            g = free.pop()
            out[g] = s
            have[s] += group_sizes[g]
    for g in free:
        s = max(active, key=lambda s: (target[s] - have[s]) / max(target[s], 1e-9))
        out[g] = s
        have[s] += group_sizes[g]
    return out


# ---------------------------------------------------------------------------
# Source loaders
# ---------------------------------------------------------------------------
def load_org(org_dir: str, person_mode: str, person_labels: Optional[str]) -> Tuple[List[Frame], Dict[str, int]]:
    stats: Counter = Counter()
    frames: List[Frame] = []
    with open(os.path.join(org_dir, 'manifest.csv')) as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        stem = os.path.splitext(os.path.basename(r['image']))[0]
        boxes = [b for b in read_label_file(os.path.join(org_dir, r['label'])) if b[0] == 0]
        if person_mode in ('pseudo', 'exclude'):
            plabel = os.path.join(person_labels, 'labels', f'{stem}.txt')
            if not os.path.isfile(plabel):
                raise SystemExit(f'missing pseudo label {plabel}; run pseudo_label_persons.py on {org_dir}/images')
            persons = [(1,) + b[1:] for b in read_label_file(plabel)]
            if persons:
                stats['frames_with_pseudo_person'] += 1
                if person_mode == 'exclude':
                    stats['frames_excluded_person'] += 1
                    continue
                boxes.extend(persons)  # type: ignore[arg-type]
                stats['pseudo_person_boxes'] += len(persons)
        frames.append(Frame('org', r['group'], os.path.join(org_dir, r['image']), stem, boxes))  # type: ignore[arg-type]
    stats['frames'] = len(frames)
    return frames, dict(stats)


def load_roboflow(rf_dir: str, person_names: set, drop_names: set, dedup_iou: float,
                  frame_gap: int) -> Tuple[List[Frame], Dict[str, int], str]:
    with open(os.path.join(rf_dir, 'data.yaml')) as fh:
        meta = yaml.safe_load(fh)
    names = meta['names']
    names = [names[k] for k in sorted(names)] if isinstance(names, dict) else list(names)
    cls_map: Dict[int, Optional[int]] = {}
    for i, n in enumerate(names):
        key = str(n).strip().lower()
        if key in person_names:
            cls_map[i] = 1
        elif key in drop_names:
            cls_map[i] = None
        else:
            raise SystemExit(f'{rf_dir}: class {n!r} is neither in --rf-person-names nor --rf-drop-names')
    rf = meta.get('roboflow') or {}
    tag = re.sub(r'[^A-Za-z0-9]+', '-', str(rf.get('project') or os.path.basename(rf_dir.rstrip('/')))).strip('-')

    stats: Counter = Counter()
    by_base: Dict[str, Dict[str, object]] = {}
    for sp in ('train', 'valid', 'test'):
        img_dir = os.path.join(rf_dir, sp, 'images')
        if not os.path.isdir(img_dir):
            continue
        for f in sorted(os.listdir(img_dir)):
            if not f.lower().endswith(IMG_EXTS):
                continue
            stats['images_in_export'] += 1
            base = rf_base_name(f)
            lbl = os.path.join(rf_dir, sp, 'labels', os.path.splitext(f)[0] + '.txt')
            boxes = []
            for c, cx, cy, w, h in read_label_file(lbl):
                m = cls_map.get(c)
                if m is None:
                    stats['boxes_dropped_class'] += 1
                    continue
                boxes.append((m, cx, cy, w, h))
            if base in by_base:
                stats['duplicate_uploads_merged'] += 1
                by_base[base]['boxes'].extend(boxes)  # type: ignore[union-attr]
            else:
                by_base[base] = {'image': os.path.join(img_dir, f), 'boxes': boxes}
    groups = frame_run_groups(sorted(by_base), frame_gap)
    frames: List[Frame] = []
    for base, d in sorted(by_base.items()):
        raw = d['boxes']  # type: ignore[assignment]
        boxes = dedup_boxes(raw, dedup_iou)  # type: ignore[arg-type]
        stats['boxes_dedup_removed'] += len(raw) - len(boxes)  # type: ignore[arg-type]
        frames.append(Frame(f'rf:{tag}', f'rf:{tag}:{groups[base]}', str(d['image']),
                            f'rf_{tag}_{base}', boxes))
    stats['frames'] = len(frames)
    stats['groups'] = len(set(groups.values()))
    return frames, dict(stats), tag


def load_tb3(tb3_root: str) -> Tuple[List[Frame], Dict[str, int]]:
    stats: Counter = Counter()
    frames: List[Frame] = []
    for sess in sorted(os.listdir(tb3_root)):
        sdir = os.path.join(tb3_root, sess)
        if not (sess.startswith('session_') and os.path.isdir(sdir)):
            continue
        place = sess.split('_', 2)[2] if sess.count('_') >= 2 else sess
        place = re.sub(r'_\d+$', '', place)  # session_<date>_<place>_2 is the same place
        for f in sorted(os.listdir(sdir)):
            if not f.lower().endswith(IMG_EXTS):
                continue
            stem = os.path.splitext(f)[0]
            lbl = os.path.join(sdir, 'labels', f'{stem}.txt')
            if not os.path.isfile(lbl):
                stats['frames_unlabeled_skipped'] += 1
                continue
            boxes = [b for b in read_label_file(lbl) if b[0] in CLASS_NAMES]
            frames.append(Frame('tb3', f'tb3:{place}', os.path.join(sdir, f), f'tb3_{sess}_{stem}', boxes))  # type: ignore[arg-type]
    stats['frames'] = len(frames)
    return frames, dict(stats)


# ---------------------------------------------------------------------------
def place_file(src: str, dst: str, mode: str) -> None:
    if mode == 'link':
        try:
            os.link(src, dst)
            return
        except OSError:
            pass
    shutil.copy2(src, dst)


def write_viz(frame: Frame, out_dir: str) -> None:
    img = cv2.imread(frame.image, cv2.IMREAD_COLOR)
    if img is None:
        return
    h, w = img.shape[:2]
    colors = {0: (0, 220, 255), 1: (255, 80, 255)}
    for c, cx, cy, bw, bh in frame.boxes:
        p0 = (int((cx - bw / 2) * w), int((cy - bh / 2) * h))
        p1 = (int((cx + bw / 2) * w), int((cy + bh / 2) * h))
        cv2.rectangle(img, p0, p1, colors[c], 2)
        cv2.putText(img, CLASS_NAMES[c], (p0[0], max(p0[1] - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colors[c], 1)
    cv2.putText(img, frame.group, (6, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.imwrite(os.path.join(out_dir, frame.out_stem + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 85])


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', required=True, help='dataset folder to create (must not exist or be empty)')
    p.add_argument('--org', default='', help='org_masks_to_yolo.py convert output')
    p.add_argument('--org-person', choices=('pseudo', 'exclude', 'none'), default=None,
                   help='how to treat unlabelled bystanders in ORG frames (required with --org)')
    p.add_argument('--org-person-labels', default='', help='pseudo_label_persons.py output folder')
    p.add_argument('--roboflow', action='append', default=[], help='Roboflow yolov8 export folder (repeatable)')
    p.add_argument('--rf-person-names', default=DEFAULT_PERSON_NAMES)
    p.add_argument('--rf-drop-names', default=DEFAULT_DROP_NAMES)
    p.add_argument('--rf-frame-gap', type=int, default=5,
                   help='frame numbers at most this far apart belong to the same video group')
    p.add_argument('--tb3', default='', help='folder holding labelled session_* folders')
    p.add_argument('--dedup-iou', type=float, default=0.4,
                   help='Roboflow only: merge same-class boxes overlapping by at least this IoU. 0.4 because the '
                        'kalcetines export double-labels people (\'0\'/\'Fall\', \'1\'/\'Stand\') with boxes that '
                        'differ by up to IoU 0.4-0.8, while clean sources have almost no person pairs above 0.4')
    p.add_argument('--ratios', default='0.70,0.15,0.15', help='train,val,test frame shares per source')
    p.add_argument('--split-override', action='append', default=[],
                   help='pin a group: "<group>=<train|val|test>", e.g. "org:19_TeachingBuilding3_F1Hall=test"')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--files', choices=('link', 'copy'), default='link', help='hard-link images (same disk) or copy')
    p.add_argument('--viz', type=int, default=24, help='previews per split (0 = none)')
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    ratios = [float(x) for x in args.ratios.split(',')]
    if len(ratios) != 3 or abs(sum(ratios) - 1.0) > 1e-6:
        raise SystemExit('--ratios needs three shares that sum to 1')
    pinned: Dict[str, str] = {}
    for item in args.split_override:
        g, _, s = item.rpartition('=')
        if s not in SPLITS or not g:
            raise SystemExit(f'bad --split-override {item!r}')
        pinned[g] = s
    if args.org and args.org_person is None:
        raise SystemExit('--org needs --org-person pseudo|exclude|none')
    if args.org_person in ('pseudo', 'exclude') and not args.org_person_labels:
        raise SystemExit(f'--org-person {args.org_person} needs --org-person-labels')
    if os.path.isdir(args.out) and os.listdir(args.out):
        raise SystemExit(f'{args.out} is not empty; choose a new --out')

    person_names = {s.strip().lower() for s in args.rf_person_names.split(',') if s.strip()}
    drop_names = {s.strip().lower() for s in args.rf_drop_names.split(',') if s.strip()}
    frames: List[Frame] = []
    source_stats: Dict[str, Dict[str, int]] = {}
    if args.org:
        f, s = load_org(args.org, args.org_person, args.org_person_labels or None)
        frames += f
        source_stats['org'] = s
    for rf_dir in args.roboflow:
        f, s, tag = load_roboflow(rf_dir, person_names, drop_names, args.dedup_iou, args.rf_frame_gap)
        frames += f
        source_stats[f'rf:{tag}'] = s
    if args.tb3:
        f, s = load_tb3(args.tb3)
        frames += f
        source_stats['tb3'] = s
    if not frames:
        raise SystemExit('no frames: give at least one of --org, --roboflow, --tb3')
    stems = Counter(fr.out_stem for fr in frames)
    dup = [k for k, n in stems.items() if n > 1]
    if dup:
        raise SystemExit(f'duplicate output names, e.g. {dup[:3]}')

    # split per source, whole groups only
    by_source: Dict[str, Dict[str, int]] = defaultdict(Counter)
    for fr in frames:
        by_source[fr.source][fr.group] += 1
    assignment: Dict[str, str] = {}
    for src, sizes in by_source.items():
        assignment.update(assign_splits(sizes, ratios, args.seed, pinned))
    for fr in frames:
        fr.split = assignment[fr.group]

    for sub in ('images', 'labels'):
        for sp in SPLITS:
            os.makedirs(os.path.join(args.out, sub, sp), exist_ok=True)
    rows = []
    for fr in frames:
        ext = os.path.splitext(fr.image)[1].lower()
        place_file(fr.image, os.path.join(args.out, 'images', fr.split, fr.out_stem + ext), args.files)
        with open(os.path.join(args.out, 'labels', fr.split, fr.out_stem + '.txt'), 'w') as fh:
            fh.write(format_boxes(fr.boxes))
        rows.append({'file': f'images/{fr.split}/{fr.out_stem}{ext}', 'source': fr.source, 'group': fr.group,
                     'split': fr.split, 'n_low_obstacle': sum(b[0] == 0 for b in fr.boxes),
                     'n_person': sum(b[0] == 1 for b in fr.boxes)})
    with open(os.path.join(args.out, 'split_manifest.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)

    with open(os.path.join(args.out, 'disaster_416.yaml'), 'w') as fh:
        fh.write('# Built by scripts/dataset/build_disaster_416.py. No `path:` key: Ultralytics then\n'
                 '# resolves train/val/test next to this file, on the host and inside the container.\n')
        yaml.safe_dump({'train': 'images/train', 'val': 'images/val', 'test': 'images/test',
                        'nc': len(CLASS_NAMES), 'names': CLASS_NAMES}, fh, sort_keys=False)

    table: Dict[str, Dict[str, Dict[str, int]]] = defaultdict(lambda: defaultdict(Counter))
    for r in rows:
        for key in (r['source'], 'ALL'):
            t = table[key][r['split']]
            t['frames'] += 1
            t['low_obstacle'] += r['n_low_obstacle']
            t['person'] += r['n_person']
            t['background'] += (r['n_low_obstacle'] + r['n_person']) == 0
    groups_per_split: Dict[str, Dict[str, List[str]]] = defaultdict(lambda: defaultdict(list))
    for src, sizes in sorted(by_source.items()):
        for g in sorted(sizes):
            groups_per_split[src][assignment[g]].append(f'{g} ({sizes[g]})')
    n_all = len(rows)
    n_tb3 = sum(1 for r in rows if r['source'] == 'tb3')
    report = {
        'params': {k: v for k, v in vars(args).items()},
        'classes': CLASS_NAMES,
        'source_stats': source_stats,
        'per_source_split': {k: {s: dict(v) for s, v in d.items()} for k, d in sorted(table.items())},
        'groups': {k: {s: v for s, v in d.items()} for k, d in groups_per_split.items()},
        'mix': {'frames_total': n_all, 'tb3_share': round(n_tb3 / n_all, 4) if n_all else 0.0,
                'public_share': round(1 - n_tb3 / n_all, 4) if n_all else 0.0},
    }
    with open(os.path.join(args.out, 'build_report.json'), 'w') as fh:
        json.dump(report, fh, indent=2, ensure_ascii=False)

    if args.viz > 0:
        rng = random.Random(args.seed)
        for sp in SPLITS:
            vdir = os.path.join(args.out, 'viz', sp)
            os.makedirs(vdir, exist_ok=True)
            pool = [fr for fr in frames if fr.split == sp]
            for fr in rng.sample(pool, min(args.viz, len(pool))):
                write_viz(fr, vdir)

    print(f"{'source':<34s} {'split':<6s} {'frames':>7s} {'obst':>6s} {'person':>7s} {'bg':>5s}")
    for k, d in sorted(table.items(), key=lambda kv: (kv[0] == 'ALL', kv[0])):
        for sp in SPLITS:
            t = d.get(sp, {})
            print(f"{k:<34s} {sp:<6s} {t.get('frames', 0):7d} {t.get('low_obstacle', 0):6d} "
                  f"{t.get('person', 0):7d} {t.get('background', 0):5d}")
    print(f"TB3 share {report['mix']['tb3_share']:.1%} (target ~30%) -> {args.out}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
