#!/usr/bin/env python3
"""Convert the ORG (Obstacle on Reflective Ground) pixel masks into YOLO boxes.

ORG (Xue et al., IJCV 2023, github.com/xuefeng-cvr/IndoorObstacleDiscovery-RG)
ships 1920x1080 frames and Cityscapes-style masks::

    <org_root>/image/{train,test}/<scene>/<seq>/<scene>_<seq>_<frame>_image.png
    <org_root>/gtCoarse_Segmentation/{train,test}/<scene>/<seq>/<scene>_<seq>_<frame>_gtCoarse_labelIds.png

The meaning of each mask value is not documented, so the converter has two
steps and never guesses the mapping:

1. ``inspect``: print every distinct mask value (or RGB colour) with pixel
   share and frame count, and write colourised previews for a visual check::

       python3 scripts/dataset/org_masks_to_yolo.py inspect --org-root <ORG> --viz-dir <dir>

2. ``convert``: given the confirmed obstacle value(s), every frame becomes a
   TurtleBot3-like image and every obstacle a ``low_obstacle`` (class 0) box::

       python3 scripts/dataset/org_masks_to_yolo.py convert --org-root <ORG> \
           --out <HDD>/datasets/disaster_416/_staging/org --obstacle-values <v>[,<v>...]

   Image pipeline: centre crop to 4:3 (1920x1080 -> 1440x1080) -> resize to
   640x480 (INTER_AREA) -> JPEG q=70, matching camera_ros on the robot.
   Boxes come from connected components of the obstacle mask on the full frame.
   A component is dropped when less than ``--min-retained`` (default 0.30) of
   its pixels survive the crop, or when its box is smaller than
   ``--min-box-px`` at 640x480. Kept boxes are clipped to the crop.

Output: ``images/``, ``labels/`` (YOLO txt, empty file = background frame),
``manifest.csv`` (one row per frame with scene/sequence for the later
scene-level train/val/test split), ``convert_report.json`` and, with
``--viz N``, ``viz/`` previews (green = kept, red = dropped by crop, yellow =
dropped as too small).
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

IMAGE_SUFFIX_RE = re.compile(r'_image\.(png|jpg|jpeg)$', re.IGNORECASE)
NAME_RE = re.compile(r'^(?P<scene>.+)_(?P<seq>\d{3})_(?P<frame>\d+)_image\.(png|jpg|jpeg)$', re.IGNORECASE)
MANIFEST_FIELDS = [
    'image', 'label', 'source', 'orig_split', 'scene', 'sequence', 'frame', 'group',
    'n_boxes', 'n_dropped_cropped', 'n_dropped_small', 'n_dropped_tiny_component',
]
LOW_OBSTACLE_CLASS_ID = 0


# ---------------------------------------------------------------------------
# Geometry (pure functions, unit tested)
# ---------------------------------------------------------------------------
def center_crop_window(width: int, height: int, aspect_w: int = 4, aspect_h: int = 3) -> Tuple[int, int, int, int]:
    """Largest centred window of the given aspect ratio: (x0, y0, w, h)."""
    if width * aspect_h > height * aspect_w:  # too wide -> crop width
        cw = int(round(height * aspect_w / aspect_h))
        ch = height
    else:  # too tall (or exact) -> crop height
        cw = width
        ch = int(round(width * aspect_h / aspect_w))
    x0 = (width - cw) // 2
    y0 = (height - ch) // 2
    return x0, y0, cw, ch


@dataclass
class Component:
    x0: int  # inclusive pixel bounds in the full frame
    y0: int
    x1: int  # exclusive
    y1: int
    area: int  # pixel count of the component in the full frame
    area_in_crop: int = 0
    crop_box: Optional[Tuple[int, int, int, int]] = None  # (x0, y0, x1, y1) of the in-crop pixels, crop coords
    status: str = 'kept'  # kept | cropped | small | small_area | tiny_component

    @property
    def retained(self) -> float:
        return self.area_in_crop / self.area if self.area > 0 else 0.0


def obstacle_components(binary: np.ndarray, crop: Tuple[int, int, int, int],
                        min_component_px: int = 0) -> List[Component]:
    """Connected components (8-connected) of a binary mask with their in-crop share and in-crop box."""
    x0c, y0c, cw, ch = crop
    n, labels, stats, _ = cv2.connectedComponentsWithStats(binary.astype(np.uint8), connectivity=8)
    comps: List[Component] = []
    label_crop = labels[y0c:y0c + ch, x0c:x0c + cw]
    for lab in range(1, n):
        x, y, w, h, area = (int(v) for v in stats[lab])
        comp = Component(x0=x, y0=y, x1=x + w, y1=y + h, area=area)
        if area < min_component_px:
            comp.status = 'tiny_component'
            comps.append(comp)
            continue
        # fast path: component box fully inside the crop
        if x >= x0c and y >= y0c and x + w <= x0c + cw and y + h <= y0c + ch:
            comp.area_in_crop = area
            comp.crop_box = (x - x0c, y - y0c, x + w - x0c, y + h - y0c)
        else:
            ys, xs = np.nonzero(label_crop == lab)
            comp.area_in_crop = int(xs.size)
            if xs.size:
                comp.crop_box = (int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1)
        comps.append(comp)
    return comps


def filter_and_scale(
    comps: Sequence[Component],
    crop: Tuple[int, int, int, int],
    out_w: int,
    out_h: int,
    min_retained: float,
    min_box_px: float,
    min_area_px: float = 0.0,
) -> List[Tuple[float, float, float, float]]:
    """Set each component's status and return kept boxes as normalised YOLO (cx, cy, w, h).

    min_area_px: drop a component whose pixels inside the crop cover less than this area at out_w x out_h (thin
    slivers the crop leaves at its edge, or specks whose box alone passes min_box_px). 0 turns the check off.
    """
    _, _, cw, ch = crop
    sx = out_w / float(cw)
    sy = out_h / float(ch)
    boxes: List[Tuple[float, float, float, float]] = []
    for c in comps:
        if c.status == 'tiny_component':
            continue
        if c.crop_box is None or c.retained < min_retained:
            c.status = 'cropped'
            continue
        bx0, by0, bx1, by1 = c.crop_box
        w_px = (bx1 - bx0) * sx
        h_px = (by1 - by0) * sy
        if w_px < min_box_px or h_px < min_box_px:
            c.status = 'small'
            continue
        if c.area_in_crop * sx * sy < min_area_px:
            c.status = 'small_area'
            continue
        c.status = 'kept'
        cx = (bx0 + bx1) / 2.0 / cw
        cy = (by0 + by1) / 2.0 / ch
        boxes.append((
            min(max(cx, 0.0), 1.0), min(max(cy, 0.0), 1.0),
            min((bx1 - bx0) / float(cw), 1.0), min((by1 - by0) / float(ch), 1.0),
        ))
    return boxes


def yolo_lines(boxes: Iterable[Tuple[float, float, float, float]], class_id: int = LOW_OBSTACLE_CLASS_ID) -> str:
    return ''.join(f'{class_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n' for cx, cy, w, h in boxes)


# ---------------------------------------------------------------------------
# Dataset walking
# ---------------------------------------------------------------------------
def mask_path_for(image_path: str, org_root: str, image_dir: str, mask_dir: str) -> Optional[str]:
    """Map image/<split>/.../<stem>_image.png to gtCoarse_Segmentation/<split>/.../<stem>_gtCoarse_labelIds.png."""
    rel = os.path.relpath(image_path, os.path.join(org_root, image_dir))
    rel_dir, fname = os.path.split(rel)
    stem = IMAGE_SUFFIX_RE.sub('', fname)
    # The released ORG.zip keeps images in <split>/<scene>/<seq>/ but masks one level up in
    # <split>/<scene>/ (the README shows both under <seq>/), so try both.
    for d in (rel_dir, os.path.dirname(rel_dir)):
        cand_dir = os.path.join(org_root, mask_dir, d)
        cand = os.path.join(cand_dir, f'{stem}_gtCoarse_labelIds.png')
        if os.path.isfile(cand):
            return cand
        if os.path.isdir(cand_dir):  # tolerate other Cityscapes-style suffixes
            for f in sorted(os.listdir(cand_dir)):
                if f.startswith(stem + '_') and f.lower().endswith('labelids.png'):
                    return os.path.join(cand_dir, f)
    return None


def iter_images(org_root: str, image_dir: str, splits: Sequence[str]) -> Iterable[Tuple[str, str]]:
    """Yield (split, image_path) sorted for reproducibility."""
    for split in splits:
        base = os.path.join(org_root, image_dir, split)
        if not os.path.isdir(base):
            print(f'[warn] missing split directory: {base}', file=sys.stderr)
            continue
        for dirpath, dirnames, filenames in os.walk(base):
            dirnames.sort()
            for f in sorted(filenames):
                if IMAGE_SUFFIX_RE.search(f):
                    yield split, os.path.join(dirpath, f)


def iter_masks(org_root: str, mask_dir: str, splits: Sequence[str]) -> Iterable[str]:
    for split in splits:
        base = os.path.join(org_root, mask_dir, split)
        if not os.path.isdir(base):
            print(f'[warn] missing split directory: {base}', file=sys.stderr)
            continue
        for dirpath, dirnames, filenames in os.walk(base):
            dirnames.sort()
            for f in sorted(filenames):
                if f.lower().endswith('.png'):
                    yield os.path.join(dirpath, f)


def parse_name(image_path: str) -> Dict[str, str]:
    m = NAME_RE.match(os.path.basename(image_path))
    if m:
        return {'scene': m.group('scene'), 'sequence': m.group('seq'), 'frame': m.group('frame')}
    # fall back to the folder layout image/<split>/<scene>/<seq>/<file>
    parts = os.path.normpath(image_path).split(os.sep)
    stem = IMAGE_SUFFIX_RE.sub('', parts[-1])
    return {'scene': parts[-3] if len(parts) >= 3 else 'unknown',
            'sequence': parts[-2] if len(parts) >= 2 else '000', 'frame': stem}


def read_mask(path: str) -> np.ndarray:
    m = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if m is None:
        raise IOError(f'cannot read mask {path}')
    return m


def mask_values_of(mask: np.ndarray) -> np.ndarray:
    """Single-channel: the value per pixel. Colour: a packed 0xRRGGBB int per pixel."""
    if mask.ndim == 2:
        return mask.astype(np.int64)
    m = mask[..., :3].astype(np.int64)  # OpenCV order B, G, R
    return (m[..., 2] << 16) | (m[..., 1] << 8) | m[..., 0]


def parse_values(text: str) -> List[int]:
    vals: List[int] = []
    for tok in str(text).split(','):
        tok = tok.strip()
        if not tok:
            continue
        if re.fullmatch(r'\d+-\d+', tok):  # inclusive range, e.g. 2-54
            lo, hi = (int(t) for t in tok.split('-'))
            vals.extend(range(lo, hi + 1))
        elif tok.startswith('#'):  # colour as #RRGGBB
            vals.append(int(tok[1:], 16))
        elif ':' in tok:  # colour as R:G:B
            r, g, b = (int(t) for t in tok.split(':'))
            vals.append((r << 16) | (g << 8) | b)
        else:
            vals.append(int(tok))
    return vals


# ---------------------------------------------------------------------------
# inspect
# ---------------------------------------------------------------------------
def _colorize(values: np.ndarray, palette: Dict[int, Tuple[int, int, int]]) -> np.ndarray:
    out = np.zeros(values.shape + (3,), dtype=np.uint8)
    for v, col in palette.items():
        out[values == v] = col
    return out


def cmd_inspect(args: argparse.Namespace) -> int:
    splits = [s for s in args.splits.split(',') if s]
    masks = list(iter_masks(args.org_root, args.mask_dir, splits))
    if not masks:
        print(f'No masks found under {os.path.join(args.org_root, args.mask_dir)} for splits {splits}', file=sys.stderr)
        return 1
    if args.max_masks > 0 and len(masks) > args.max_masks:
        idx = np.linspace(0, len(masks) - 1, args.max_masks).round().astype(int)
        masks = [masks[i] for i in sorted(set(idx.tolist()))]

    pixel_count: Dict[int, int] = defaultdict(int)
    frame_count: Dict[int, int] = defaultdict(int)
    comp_count: Dict[int, int] = defaultdict(int)
    shapes: Dict[str, int] = defaultdict(int)
    is_color = False
    total_px = 0
    for path in masks:
        m = read_mask(path)
        shapes[f'{m.shape} {m.dtype}'] += 1
        is_color = is_color or m.ndim == 3
        vals = mask_values_of(m)
        u, c = np.unique(vals, return_counts=True)
        total_px += vals.size
        for v, n in zip(u.tolist(), c.tolist()):
            pixel_count[v] += n
            frame_count[v] += 1
            nc, _ = cv2.connectedComponents((vals == v).astype(np.uint8), connectivity=8)
            comp_count[v] += nc - 1

    n_img = sum(1 for _ in iter_images(args.org_root, args.image_dir, splits))
    print(f'ORG root      : {args.org_root}')
    print(f'images        : {n_img} under {args.image_dir}/{{{",".join(splits)}}}')
    print(f'masks scanned : {len(masks)} under {args.mask_dir}/')
    print('mask shape/dtype:')
    for k, n in sorted(shapes.items()):
        print(f'  {k:<30s} x{n}')
    print('\nvalue' + (' (#RRGGBB)' if is_color else '') + '   pixel%   frames   frames%   mean_components/frame')
    for v in sorted(pixel_count, key=lambda k: -pixel_count[k]):
        label = f'#{v:06X}' if is_color else str(v)
        print(f'{label:>10s}  {100.0 * pixel_count[v] / total_px:7.3f}  {frame_count[v]:7d}  '
              f'{100.0 * frame_count[v] / len(masks):7.1f}  {comp_count[v] / max(frame_count[v], 1):10.2f}')
    print('\nHint: the obstacle value is usually present in most frames with a small pixel share and '
          'few components per frame; ground/free-space is the large share. Confirm with the --viz-dir '
          'previews, then pass it to `convert --obstacle-values`.')

    if args.viz_dir:
        os.makedirs(args.viz_dir, exist_ok=True)
        rng = np.random.default_rng(0)
        palette: Dict[int, Tuple[int, int, int]] = {}
        for v in pixel_count:
            blue, green, red = (int(x) for x in rng.integers(40, 256, 3))
            palette[v] = (blue, green, red)
        legend_lines = []
        for v, col in sorted(palette.items()):
            label = f'#{v:06X}' if is_color else str(v)
            legend_lines.append(f'{label}: BGR{col}')
        with open(os.path.join(args.viz_dir, 'legend.txt'), 'w') as fh:
            fh.write('\n'.join(legend_lines) + '\n')
        pick = masks[:: max(1, len(masks) // max(args.viz_count, 1))][: args.viz_count]
        for path in pick:
            m = read_mask(path)
            vals = mask_values_of(m)
            color = _colorize(vals, palette)
            img_path = _image_for_mask(path, args)
            if img_path:
                img = cv2.imread(img_path, cv2.IMREAD_COLOR)
                if img is not None and img.shape[:2] == color.shape[:2]:
                    color = cv2.addWeighted(img, 0.5, color, 0.5, 0)
            y = 30
            for v in np.unique(vals).tolist():
                label = f'#{v:06X}' if is_color else str(v)
                cv2.rectangle(color, (10, y - 18), (34, y + 4), palette[v], -1)
                cv2.putText(color, label, (42, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                y += 30
            small = cv2.resize(color, (960, int(960 * color.shape[0] / color.shape[1])), interpolation=cv2.INTER_AREA)
            out = os.path.join(args.viz_dir, os.path.basename(path).replace('.png', '_viz.jpg'))
            cv2.imwrite(out, small, [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(f'\nWrote {len(pick)} previews + legend.txt to {args.viz_dir}')
    return 0


def _image_for_mask(mask_path: str, args: argparse.Namespace) -> Optional[str]:
    rel = os.path.relpath(mask_path, os.path.join(args.org_root, args.mask_dir))
    rel_dir, fname = os.path.split(rel)
    stem = re.sub(r'_gtCoarse.*$', '', fname)
    m = NAME_RE.match(f'{stem}_image.png')
    dirs = [rel_dir] + ([os.path.join(rel_dir, m.group('seq'))] if m else [])
    for d in dirs:
        for ext in ('png', 'jpg', 'jpeg'):
            cand = os.path.join(args.org_root, args.image_dir, d, f'{stem}_image.{ext}')
            if os.path.isfile(cand):
                return cand
    return None


# ---------------------------------------------------------------------------
# convert
# ---------------------------------------------------------------------------
@dataclass
class ConvertConfig:
    org_root: str
    out_dir: str
    image_dir: str
    mask_dir: str
    obstacle_values: List[int]
    out_w: int = 640
    out_h: int = 480
    jpeg_quality: int = 70
    min_retained: float = 0.30
    min_box_px: float = 4.0
    min_area_px: float = 0.0
    min_component_px: int = 0
    split_by_value: bool = False
    viz_names: frozenset = field(default_factory=frozenset)


def convert_one(cfg: ConvertConfig, split: str, image_path: str) -> Dict[str, object]:
    meta = parse_name(image_path)
    out_stem = f"org_{meta['scene']}_{meta['sequence']}_{meta['frame']}"
    row: Dict[str, object] = {
        'image': f'images/{out_stem}.jpg', 'label': f'labels/{out_stem}.txt', 'source': 'org',
        'orig_split': split, 'scene': meta['scene'], 'sequence': meta['sequence'], 'frame': meta['frame'],
        'group': f"org:{meta['scene']}", 'n_boxes': 0, 'n_dropped_cropped': 0, 'n_dropped_small': 0,
        'n_dropped_tiny_component': 0, '_error': '', '_mask_resized': False,
    }
    mpath = mask_path_for(image_path, cfg.org_root, cfg.image_dir, cfg.mask_dir)
    if mpath is None:
        row['_error'] = 'mask_missing'
        return row
    img = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if img is None:
        row['_error'] = 'image_unreadable'
        return row
    mask = read_mask(mpath)
    if mask.shape[:2] != img.shape[:2]:
        mask = cv2.resize(mask, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
        row['_mask_resized'] = True
    values = mask_values_of(mask)
    h, w = img.shape[:2]
    crop = center_crop_window(w, h, cfg.out_w, cfg.out_h)
    if cfg.split_by_value:  # one component set per mask value: touching objects of different ids stay apart
        comps = []
        for v in np.intersect1d(np.unique(values), np.asarray(cfg.obstacle_values, dtype=np.int64)).tolist():
            comps.extend(obstacle_components(values == v, crop, cfg.min_component_px))
    else:
        binary = np.isin(values, np.asarray(cfg.obstacle_values, dtype=np.int64))
        comps = obstacle_components(binary, crop, cfg.min_component_px)
    boxes = filter_and_scale(comps, crop, cfg.out_w, cfg.out_h, cfg.min_retained, cfg.min_box_px, cfg.min_area_px)

    x0, y0, cw, ch = crop
    out_img = cv2.resize(img[y0:y0 + ch, x0:x0 + cw], (cfg.out_w, cfg.out_h), interpolation=cv2.INTER_AREA)
    cv2.imwrite(os.path.join(cfg.out_dir, str(row['image'])), out_img,
                [cv2.IMWRITE_JPEG_QUALITY, cfg.jpeg_quality])
    with open(os.path.join(cfg.out_dir, str(row['label'])), 'w') as fh:
        fh.write(yolo_lines(boxes))

    row['n_boxes'] = len(boxes)
    row['n_dropped_cropped'] = sum(1 for c in comps if c.status == 'cropped')
    row['n_dropped_small'] = sum(1 for c in comps if c.status in ('small', 'small_area'))
    row['n_dropped_tiny_component'] = sum(1 for c in comps if c.status == 'tiny_component')

    if out_stem in cfg.viz_names:
        _write_viz(cfg, out_stem, out_img, comps, crop)
    return row


def _write_viz(cfg: ConvertConfig, stem: str, out_img: np.ndarray, comps: Sequence[Component],
               crop: Tuple[int, int, int, int]) -> None:
    x0, y0, cw, ch = crop
    sx, sy = cfg.out_w / float(cw), cfg.out_h / float(ch)
    vis = out_img.copy()
    colors = {'kept': (0, 220, 0), 'cropped': (0, 0, 255), 'small': (0, 220, 255), 'small_area': (255, 160, 0)}
    for c in comps:
        if c.status not in colors or c.area_in_crop == 0:  # nothing of it is visible in the crop
            continue
        if c.status == 'cropped':  # draw the full (uncropped) box, clipped to the view
            bx0, by0, bx1, by1 = c.x0 - x0, c.y0 - y0, c.x1 - x0, c.y1 - y0
        elif c.crop_box is not None:  # always set once part of the component is inside the crop
            bx0, by0, bx1, by1 = c.crop_box
        else:
            continue
        p0 = (int(round(bx0 * sx)), int(round(by0 * sy)))
        p1 = (int(round(bx1 * sx)) - 1, int(round(by1 * sy)) - 1)
        cv2.rectangle(vis, p0, p1, colors[c.status], 2)
        cv2.putText(vis, f'{c.status} {c.retained:.2f}', (max(p0[0], 0), max(p0[1] - 4, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, colors[c.status], 1)
    cv2.imwrite(os.path.join(cfg.out_dir, 'viz', f'{stem}.jpg'), vis, [cv2.IMWRITE_JPEG_QUALITY, 90])


def _convert_star(job):
    return convert_one(*job)


def cmd_convert(args: argparse.Namespace) -> int:
    obstacle_values = parse_values(args.obstacle_values)
    if not obstacle_values:
        print('--obstacle-values is empty; run `inspect` first and pass the confirmed value(s).', file=sys.stderr)
        return 2
    out_w, out_h = (int(v) for v in args.out_size.lower().split('x'))
    splits = [s for s in args.splits.split(',') if s]
    jobs_list = list(iter_images(args.org_root, args.image_dir, splits))
    if not jobs_list:
        print('No ORG images found.', file=sys.stderr)
        return 1
    if args.limit > 0:
        jobs_list = jobs_list[: args.limit]

    os.makedirs(os.path.join(args.out, 'images'), exist_ok=True)
    os.makedirs(os.path.join(args.out, 'labels'), exist_ok=True)
    viz_names: frozenset = frozenset()
    if args.viz > 0:
        os.makedirs(os.path.join(args.out, 'viz'), exist_ok=True)
        step = max(1, len(jobs_list) // args.viz)
        viz_names = frozenset(
            'org_{scene}_{sequence}_{frame}'.format(**parse_name(p)) for _, p in jobs_list[::step][: args.viz])
    cfg = ConvertConfig(
        org_root=args.org_root, out_dir=args.out, image_dir=args.image_dir, mask_dir=args.mask_dir,
        obstacle_values=obstacle_values, out_w=out_w, out_h=out_h, jpeg_quality=args.jpeg_quality,
        min_retained=args.min_retained, min_box_px=args.min_box_px, min_area_px=args.min_area_px,
        min_component_px=args.min_component_px,
        split_by_value=args.split_by_value, viz_names=viz_names,
    )
    jobs = [(cfg, split, p) for split, p in jobs_list]
    if args.workers > 1:
        with ProcessPoolExecutor(max_workers=args.workers) as ex:
            rows = list(ex.map(_convert_star, jobs, chunksize=8))
    else:
        rows = [_convert_star(j) for j in jobs]

    errors = [r for r in rows if r['_error']]
    ok_rows = [r for r in rows if not r['_error']]
    with open(os.path.join(args.out, 'manifest.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=MANIFEST_FIELDS, extrasaction='ignore')
        wr.writeheader()
        wr.writerows(ok_rows)

    per_scene: Dict[str, Dict[str, int]] = defaultdict(lambda: defaultdict(int))
    for r in ok_rows:
        s = per_scene[str(r['scene'])]
        s['frames'] += 1
        s['boxes'] += int(r['n_boxes'])
        s['background_frames'] += int(r['n_boxes']) == 0
        s['orig_split_' + str(r['orig_split'])] += 1
    totals = {
        'frames_total': len(rows), 'frames_converted': len(ok_rows), 'frames_failed': len(errors),
        'boxes_kept': sum(int(r['n_boxes']) for r in ok_rows),
        'boxes_dropped_cropped': sum(int(r['n_dropped_cropped']) for r in ok_rows),
        'boxes_dropped_small': sum(int(r['n_dropped_small']) for r in ok_rows),
        'components_dropped_tiny': sum(int(r['n_dropped_tiny_component']) for r in ok_rows),
        'background_frames': sum(1 for r in ok_rows if int(r['n_boxes']) == 0),
        'masks_resized': sum(1 for r in ok_rows if r['_mask_resized']),
    }
    report = {
        'params': {
            'org_root': os.path.abspath(args.org_root), 'image_dir': args.image_dir, 'mask_dir': args.mask_dir,
            'splits': splits, 'obstacle_values': obstacle_values, 'out_size': [out_w, out_h],
            'crop_aspect': f'{out_w}:{out_h}', 'jpeg_quality': args.jpeg_quality,
            'min_retained': args.min_retained, 'min_box_px': args.min_box_px, 'min_area_px': args.min_area_px,
            'min_component_px': args.min_component_px, 'split_by_value': args.split_by_value,
            'class_id': LOW_OBSTACLE_CLASS_ID,
            'class_name': 'low_obstacle',
        },
        'totals': totals,
        'per_scene': {k: dict(v) for k, v in sorted(per_scene.items())},
        'errors': [{'image': r['image'], 'error': r['_error']} for r in errors[:200]],
    }
    with open(os.path.join(args.out, 'convert_report.json'), 'w') as fh:
        json.dump(report, fh, indent=2)

    print(json.dumps(totals, indent=2))
    print(f'{len(per_scene)} scenes -> {args.out}')
    if errors:
        print(f'[warn] {len(errors)} frames failed (see convert_report.json errors)', file=sys.stderr)
    return 0 if ok_rows else 1


# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)

    def common(sp):
        sp.add_argument('--org-root', required=True, help='folder that contains image/ and gtCoarse_Segmentation/')
        sp.add_argument('--image-dir', default='image')
        sp.add_argument('--mask-dir', default='gtCoarse_Segmentation')
        sp.add_argument('--splits', default='train,test', help='comma list of ORG split folders')

    sp = sub.add_parser('inspect', help='list distinct mask values before choosing the obstacle mapping')
    common(sp)
    sp.add_argument('--max-masks', type=int, default=400, help='evenly sample this many masks (0 = all)')
    sp.add_argument('--viz-dir', default='', help='write colourised previews + legend.txt here')
    sp.add_argument('--viz-count', type=int, default=12)
    sp.set_defaults(func=cmd_inspect)

    sp = sub.add_parser('convert', help='write 640x480 JPEG + YOLO labels for the confirmed obstacle values')
    common(sp)
    sp.add_argument('--out', required=True, help='staging output folder (e.g. .../_staging/org)')
    sp.add_argument('--obstacle-values', required=True,
                    help='mask value(s) meaning obstacle: "2", "2,3" or a range "2-54"; '
                         'colour masks as "#RRGGBB" or "R:G:B"')
    sp.add_argument('--split-by-value', action='store_true',
                    help='box each obstacle value separately (ORG: value = object type_ID + 1), so touching '
                         'objects of different types are not merged into one box')
    sp.add_argument('--out-size', default='640x480')
    sp.add_argument('--jpeg-quality', type=int, default=70)
    sp.add_argument('--min-retained', type=float, default=0.30,
                    help='drop a component if less than this share of its pixels lies inside the crop')
    sp.add_argument('--min-box-px', type=float, default=4.0, help='drop boxes narrower/shorter than this at out-size')
    sp.add_argument('--min-area-px', type=float, default=0.0,
                    help='drop a component whose in-crop pixels cover less than this area at out-size (0 = off)')
    sp.add_argument('--min-component-px', type=int, default=0,
                    help='ignore mask specks below this many pixels (full-res) before boxing')
    sp.add_argument('--workers', type=int, default=max(1, min(8, (os.cpu_count() or 2) // 2)))
    sp.add_argument('--limit', type=int, default=0, help='convert only the first N frames (dry run)')
    sp.add_argument('--viz', type=int, default=40, help='write N evenly spaced box previews to viz/ (0 = none)')
    sp.set_defaults(func=cmd_convert)
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
