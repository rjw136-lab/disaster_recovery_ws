#!/usr/bin/env python3
"""Regression tests for GitHub Codex review fixes #64 (data pipeline 1·2·3·6 and runtime 4·7)."""
import csv
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DATASET_SCRIPTS = os.path.join(WS_ROOT, 'scripts', 'dataset')
if DATASET_SCRIPTS not in sys.path:
    sys.path.insert(0, DATASET_SCRIPTS)

import build_disaster_416 as bd  # noqa: E402
import pseudo_label_persons as plp  # noqa: E402


def _write_solid_img(path: Path, val: int, h: int = 48, w: int = 64) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    img = np.full((h, w, 3), val, dtype=np.uint8)
    img[0:10, 0:10] = (val, (val + 40) % 256, (val + 80) % 256)
    cv2.imwrite(str(path), img)


# ---------------------------------------------------------------------------
# Item 1: Verify image identity (SHA-256) before merging same-basename Roboflow uploads
# ---------------------------------------------------------------------------


def test_codex_1_same_basename_distinct_images_kept_separate_in_same_group(tmp_path: Path) -> None:
    """Distinct images sharing a pre-Roboflow basename must not merge boxes, must keep separate stems,
    and must stay in the same split group to prevent train/val/test leakage."""
    rf = tmp_path / 'rf_collide'
    (rf / 'train' / 'images').mkdir(parents=True)
    (rf / 'train' / 'labels').mkdir(parents=True)
    (rf / 'data.yaml').write_text(
        "names: ['person']\nroboflow:\n  project: collide-test\n", encoding='utf-8'
    )

    # Pair A: two DISTINCT images sharing basename 'img100'
    _write_solid_img(rf / 'train' / 'images' / 'img100_jpg.rf.aaa111.jpg', val=30)
    (rf / 'train' / 'labels' / 'img100_jpg.rf.aaa111.txt').write_text('0 0.2 0.2 0.1 0.1\n', encoding='utf-8')
    _write_solid_img(rf / 'train' / 'images' / 'img100_jpg.rf.bbb222.jpg', val=200)
    (rf / 'train' / 'labels' / 'img100_jpg.rf.bbb222.txt').write_text('0 0.8 0.8 0.1 0.1\n', encoding='utf-8')

    # Pair B: two BYTE-IDENTICAL images sharing basename 'img200' -> still merged
    _write_solid_img(rf / 'train' / 'images' / 'img200_jpg.rf.ccc333.jpg', val=120)
    (rf / 'train' / 'labels' / 'img200_jpg.rf.ccc333.txt').write_text('0 0.5 0.5 0.2 0.2\n', encoding='utf-8')
    raw_bytes = (rf / 'train' / 'images' / 'img200_jpg.rf.ccc333.jpg').read_bytes()
    (rf / 'train' / 'images' / 'img200_jpg.rf.ddd444.jpg').write_bytes(raw_bytes)
    (rf / 'train' / 'labels' / 'img200_jpg.rf.ddd444.txt').write_text('0 0.5 0.5 0.2 0.2\n', encoding='utf-8')

    out = tmp_path / 'ds_out'
    assert bd.main(['--out', str(out), '--roboflow', str(rf), '--ratios', '0.5,0.25,0.25', '--viz', '0']) == 0

    with open(out / 'split_manifest.csv', encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))

    # img100 kept as 2 distinct frames, img200 merged into 1 -> 3 total frames
    assert len(rows) == 3
    img100_rows = [r for r in rows if 'img100' in r['file']]
    assert len(img100_rows) == 2
    # Each img100 frame keeps only its own 1 box (never merged into 2 boxes)
    assert all(r['n_person'] == '1' for r in img100_rows)
    # Distinct hashes sharing basename stay in the SAME split group (zero split leakage)
    assert len({r['group'] for r in img100_rows}) == 1
    assert len({r['split'] for r in img100_rows}) == 1
    # Labels of the two img100 outputs stay disjoint around (0.2, 0.2) vs (0.8, 0.8)
    centers = sorted(
        float((out / r['file'].replace('images/', 'labels/', 1).rsplit('.', 1)[0]).with_suffix('.txt')
              .read_text(encoding='utf-8').split()[1])
        for r in img100_rows
    )
    assert centers == pytest.approx([0.2, 0.8], abs=1e-4)

    report = json.loads((out / 'build_report.json').read_text(encoding='utf-8'))
    stats = report['source_stats']['rf:collide-test']
    assert stats['duplicate_uploads_merged'] == 1
    assert stats['same_basename_distinct_images'] == 1


# ---------------------------------------------------------------------------
# Item 2: TB3 frame orientation normalization (image + YOLO boxes + raw guard)
# ---------------------------------------------------------------------------


def test_codex_2_tb3_rotate_270_rotates_image_and_boxes_and_guards_raw_session(tmp_path: Path) -> None:
    """--tb3-rotate-deg 270 turns sideways 640x480 TB3 frames upright (480x640) and transforms YOLO boxes;
    raw collect_tb3_frames sessions (with session.json) fail loudly if --tb3-rotate-deg 0 leaves W > H."""
    tb3 = tmp_path / 'raw_tb3'
    sess = tb3 / 'session_20261208_lab'
    (sess / 'labels').mkdir(parents=True)
    # Create an asymmetric sideways 480(H) x 640(W) image with a bright marker at top-right (u=600, v=40)
    raw_img = np.zeros((480, 640, 3), dtype=np.uint8)
    raw_img[20:60, 580:620] = (0, 255, 0)
    cv2.imwrite(str(sess / '000000.jpg'), raw_img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    # Box centered on that marker: cx = 600/640 = 0.9375, cy = 40/480 = 0.083333, w = 40/640 = 0.0625, h = 40/480
    (sess / 'labels' / '000000.txt').write_text('0 0.9375 0.083333 0.0625 0.083333\n', encoding='utf-8')
    (sess / 'session.json').write_text(json.dumps({'topic': '/camera/image_raw/compressed'}), encoding='utf-8')

    # Without --tb3-rotate-deg on raw sideways session -> SystemExit guard
    with pytest.raises(SystemExit):
        bd.main(['--out', str(tmp_path / 'ds_fail'), '--tb3', str(tb3), '--ratios', '1,0,0', '--viz', '0'])

    # With --tb3-rotate-deg 270 -> image becomes 640(H) x 480(W) and box lands on the green marker
    out = tmp_path / 'ds_rot'
    assert bd.main([
        '--out', str(out), '--tb3', str(tb3), '--tb3-rotate-deg', '270', '--ratios', '1,0,0', '--viz', '0',
    ]) == 0
    out_img_path = out / 'images' / 'train' / 'tb3_session_20261208_lab_000000.jpg'
    rot_img = cv2.imread(str(out_img_path))
    assert rot_img is not None and rot_img.shape == (640, 480, 3)

    lbl_text = (out / 'labels' / 'train' / 'tb3_session_20261208_lab_000000.txt').read_text(encoding='utf-8').strip()
    cls_s, cx_s, cy_s, bw_s, bh_s = lbl_text.split()
    assert cls_s == '0'
    cx, cy, bw, bh = float(cx_s), float(cy_s), float(bw_s), float(bh_s)
    # 270 deg (= 90 CCW): (cx, cy, w, h) -> (cy, 1 - cx, h, w)
    assert (cx, cy, bw, bh) == pytest.approx((0.083333, 1.0 - 0.9375, 0.083333, 0.0625), abs=1e-4)
    # Green marker pixel must sit right at the transformed box center!
    px_x, px_y = int(round(cx * 480)), int(round(cy * 640))
    assert int(rot_img[px_y, px_x, 1]) > 200


def test_codex_2_tb3_rotate_90_270_guards_already_portrait_session(tmp_path: Path) -> None:
    """Already upright portrait TB3 sessions (H > W) must fail loudly under --tb3-rotate-deg 90/270
    to prevent silent double-rotation, unless --allow-unrotated-tb3 overrides."""
    tb3 = tmp_path / 'staged_tb3'
    sess = tb3 / 'session_20261208_upright'
    (sess / 'labels').mkdir(parents=True)
    _write_solid_img(sess / '000000.jpg', val=120, h=640, w=480)
    (sess / 'labels' / '000000.txt').write_text('', encoding='utf-8')

    with pytest.raises(SystemExit):
        bd.main([
            '--out', str(tmp_path / 'ds_double'), '--tb3', str(tb3),
            '--tb3-rotate-deg', '270', '--ratios', '1,0,0', '--viz', '0',
        ])

    assert bd.main([
        '--out', str(tmp_path / 'ds_override'), '--tb3', str(tb3),
        '--tb3-rotate-deg', '270', '--allow-unrotated-tb3', '--ratios', '1,0,0', '--viz', '0',
    ]) == 0


# ---------------------------------------------------------------------------
# Item 3: Convert Roboflow segmentation polygons to enclosing YOLO boxes in pseudo_label_persons
# ---------------------------------------------------------------------------


def test_codex_3_pseudo_label_converts_polygon_labels_to_enclosing_boxes(tmp_path: Path) -> None:
    """filter_remap_label_lines must convert >5-token polygon lines to enclosing (cx, cy, w, h) boxes."""
    lbl = tmp_path / 'poly.txt'
    # Class 2 polygon spanning x in [0.1, 0.5], y in [0.2, 0.8] -> box (0.3, 0.5, 0.4, 0.6)
    # Class 6 normal box -> kept verbatim
    # Class 99 excluded -> dropped
    lbl.write_text(
        '2 0.1 0.2 0.5 0.2 0.5 0.8 0.1 0.8\n'
        '6 0.25 0.75 0.20 0.10\n'
        '99 0.1 0.1 0.2 0.1 0.2 0.2 0.1 0.2\n',
        encoding='utf-8',
    )
    lines = plp.filter_remap_label_lines(str(lbl), {2, 6}, low_class_id=0)
    assert len(lines) == 2
    p0 = lines[0].split()
    assert p0[0] == '0'
    assert [float(v) for v in p0[1:]] == pytest.approx([0.3, 0.5, 0.4, 0.6], abs=1e-5)
    assert lines[1].strip() == '0 0.25 0.75 0.20 0.10'


# ---------------------------------------------------------------------------
# Item 6: pseudo_label_persons --roboflow-src output consumable by build_disaster_416 with defaults
# ---------------------------------------------------------------------------


def test_codex_6_pseudo_label_output_consumed_by_builder_default_options(tmp_path: Path) -> None:
    """build_disaster_416 --roboflow must accept 'low_obstacle' + 'person' from pseudo_label_persons by default."""
    src = tmp_path / 'odsr_src'
    (src / 'train' / 'images').mkdir(parents=True)
    (src / 'train' / 'labels').mkdir(parents=True)
    _write_solid_img(src / 'train' / 'images' / '000001.jpg', val=90, h=416, w=416)
    (src / 'train' / 'labels' / '000001.txt').write_text('2 0.5 0.7 0.2 0.1\n', encoding='utf-8')
    (src / 'data.yaml').write_text(
        yaml.safe_dump({'nc': 3, 'names': ['slipper', 'chair', 'wire'], 'roboflow': {'project': 'odsr-mini'}}),
        encoding='utf-8',
    )

    def fake_predict(paths):
        return [((416, 416), [[100.0, 50.0, 200.0, 350.0]], [0.9]) for _ in paths]

    staged = tmp_path / 'odsr_staged'
    plp.run_roboflow_filter_and_pseudo(
        str(src), str(staged), {2}, fake_predict, project_name='odsr-mini-pseudo', batch=1
    )

    out = tmp_path / 'ds_default'
    # No --rf-class-map needed!
    assert bd.main(['--out', str(out), '--roboflow', str(staged), '--ratios', '1,0,0', '--viz', '0']) == 0
    with open(out / 'split_manifest.csv', encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 1
    assert rows[0]['n_low_obstacle'] == '1' and rows[0]['n_person'] == '1'


# ---------------------------------------------------------------------------
# Item 4: dynamic_tracker non-finite stamp must not double-predict state
# ---------------------------------------------------------------------------


def test_codex_4_dynamic_tracker_nonfinite_stamp_freezes_state_no_double_predict() -> None:
    """Non-finite scan_stamp_sec must increment missed_ticks and drop stale tracks without advancing
    (x, y, vx, vy), so the next finite scan predicts once over (next_stamp - _last_scan_stamp)."""
    import math
    from disaster_recovery.dynamic_tracker import DynamicObstacleTracker, TrackedObstacle

    tracker = DynamicObstacleTracker()
    tracker._last_scan_stamp = 2.0
    tracker.tracks[1] = TrackedObstacle(
        track_id=1,
        x=1.5,
        y=0.0,
        vx=0.5,
        vy=0.0,
        radius=0.18,
        P_4x4=np.diag([0.002, 0.002, 0.02, 0.02]),
        last_update_stamp=2.0,
        age=6,
        hits=6,
        is_confirmed=True,
    )

    # First NaN scan: missed_ticks 0 -> 1, physical state stays anchored at t=2.0 (x=1.5, vx=0.5)
    tracks = tracker.update(0.0, 0.0, 0.0, [3.0] * 360, scan_stamp_sec=math.nan)
    assert len(tracks) == 1
    assert tracker._last_scan_stamp == pytest.approx(2.0)
    assert tracks[0].missed_ticks == 1
    assert tracks[0].x == pytest.approx(1.5, abs=1e-12)
    assert tracks[0].vx == pytest.approx(0.5, abs=1e-12)
    assert tracks[0].last_update_stamp == pytest.approx(2.0, abs=1e-12)

    # Next finite scan at t=2.4 (empty detections -> pure coast over dt=0.4s): matches single 0.4s predict
    ref = DynamicObstacleTracker()
    ref._last_scan_stamp = 2.0
    ref.tracks[1] = TrackedObstacle(
        track_id=1,
        x=1.5,
        y=0.0,
        vx=0.5,
        vy=0.0,
        radius=0.18,
        P_4x4=np.diag([0.002, 0.002, 0.02, 0.02]),
        last_update_stamp=2.0,
        age=6,
        hits=6,
        is_confirmed=True,
    )
    t_after = tracker.update(0.0, 0.0, 0.0, [3.0] * 360, scan_stamp_sec=2.4)
    r_after = ref.update(0.0, 0.0, 0.0, [3.0] * 360, scan_stamp_sec=2.4)
    assert len(t_after) == 1 and len(r_after) == 1
    assert t_after[0].x == pytest.approx(r_after[0].x, abs=1e-9)
    assert t_after[0].vx == pytest.approx(r_after[0].vx, abs=1e-9)

    # Repeated NaN scans still expire track past max_coast_ticks (2)
    tracker.update(0.0, 0.0, 0.0, [3.0] * 360, scan_stamp_sec=math.nan)
    assert len(tracker.tracks) == 0


# ---------------------------------------------------------------------------
# Item 7: onboard_yolo_tracker must not recycle marker IDs past 10,000 tracks
# ---------------------------------------------------------------------------


def test_codex_7_onboard_tracker_marker_ids_never_recycle_past_10000() -> None:
    """Tracks past seq=10,000 must stay monotonic and never reuse earlier marker_ids."""
    from disaster_recovery.onboard_yolo_tracker import OnboardTracker, TrackerConfig

    tr = OnboardTracker(TrackerConfig(run_index=12345))
    first_id = tr._new_id()
    assert first_id == 90000 + 12345 * 10000 + 1

    tr._seq = 9999
    id_10000 = tr._new_id()
    id_10001 = tr._new_id()
    assert id_10000 == 90000 + 12345 * 10000 + 10000
    assert id_10001 == 90000 + 12345 * 10000 + 10001
    assert len({first_id, id_10000, id_10001}) == 3
