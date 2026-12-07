"""Unit tests for scripts/dataset (TB3 frame collector helpers, ORG mask -> YOLO converter)."""
import csv
import json
import os
import sys

import cv2
import numpy as np
import pytest

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DATASET_SCRIPTS = os.path.join(WS_ROOT, 'scripts', 'dataset')
if DATASET_SCRIPTS not in sys.path:
    sys.path.insert(0, DATASET_SCRIPTS)

import collect_tb3_frames as ctf  # noqa: E402
import org_masks_to_yolo as org  # noqa: E402


# ---------------------------------------------------------------------------
# collect_tb3_frames
# ---------------------------------------------------------------------------
def _jpeg(img, q=70):
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])
    assert ok
    return buf.tobytes()


def test_jpeg_size_reads_sof_header():
    data = _jpeg(np.zeros((480, 640, 3), np.uint8))
    assert ctf.jpeg_size(data) == (640, 480)
    assert ctf.jpeg_size(b'\x89PNG\r\n\x1a\n') is None
    assert ctf.jpeg_size(b'') is None


def test_jpeg_thumbnail_is_one_eighth_gray():
    thumb = ctf.jpeg_thumbnail(_jpeg(np.full((480, 640, 3), 128, np.uint8)))
    assert thumb is not None and thumb.shape == (60, 80)


def test_deduper_interval_and_similarity():
    d = ctf.FrameDeduper(min_interval_s=0.5, diff_threshold=6.0)
    a = np.full((60, 80), 100, np.uint8)
    b = np.full((60, 80), 103, np.uint8)  # diff 3 < 6
    c = np.full((60, 80), 120, np.uint8)  # diff 20 vs a
    keep, score = d.consider(0.0, a)
    assert keep and np.isnan(score)
    keep, score = d.consider(0.2, c)  # inside the interval: skipped before any diff
    assert not keep and np.isnan(score)
    keep, score = d.consider(0.6, b)
    assert not keep and score == pytest.approx(3.0)
    keep, score = d.consider(0.7, c)  # interval measured from last *kept* frame (t=0.0)
    assert keep and score == pytest.approx(20.0)
    assert (d.n_seen, d.n_kept, d.n_skipped_interval, d.n_skipped_similar) == (4, 2, 1, 1)


def test_session_dir_never_overwrites(tmp_path):
    a = ctf.make_session_dir(str(tmp_path), '20261203', 'corridor 3F/glossy')
    b = ctf.make_session_dir(str(tmp_path), '20261203', 'corridor 3F/glossy')
    assert os.path.basename(a) == 'session_20261203_corridor-3F-glossy'
    assert os.path.basename(b) == 'session_20261203_corridor-3F-glossy_2'
    with pytest.raises(ValueError):
        ctf.sanitize_place(' / ')


# ---------------------------------------------------------------------------
# org_masks_to_yolo: geometry
# ---------------------------------------------------------------------------
def test_center_crop_window():
    assert org.center_crop_window(1920, 1080) == (240, 0, 1440, 1080)
    assert org.center_crop_window(640, 480) == (0, 0, 640, 480)
    assert org.center_crop_window(1000, 1000) == (0, 125, 1000, 750)
    assert org.center_crop_window(1920, 1080, 640, 480) == (240, 0, 1440, 1080)


def _boxes_for(binary, min_retained=0.30, min_box_px=4.0):
    crop = org.center_crop_window(binary.shape[1], binary.shape[0])
    comps = org.obstacle_components(binary, crop)
    boxes = org.filter_and_scale(comps, crop, 640, 480, min_retained, min_box_px)
    return comps, boxes


def test_component_mostly_outside_crop_is_dropped():
    m = np.zeros((1080, 1920), bool)
    m[500:600, 140:240 + 20] = True  # 120 px wide, 20 px (16.7%) inside the crop (x >= 240)
    comps, boxes = _boxes_for(m)
    assert boxes == []
    assert comps[0].status == 'cropped'
    assert comps[0].retained == pytest.approx(20 / 120)


def test_component_partly_cropped_is_clipped_and_kept():
    m = np.zeros((1080, 1920), bool)
    m[500:600, 200:300] = True  # 100 px wide, 60 inside (x 240..299)
    comps, boxes = _boxes_for(m)
    assert comps[0].status == 'kept' and comps[0].retained == pytest.approx(0.6)
    assert len(boxes) == 1
    cx, cy, w, h = boxes[0]
    assert w == pytest.approx(60 / 1440)
    assert h == pytest.approx(100 / 1080)
    assert cx == pytest.approx(30 / 1440)
    assert cy == pytest.approx(550 / 1080)


def test_retained_threshold_boundary():
    m = np.zeros((1080, 1920), bool)
    m[500:600, 170:270] = True  # exactly 30 of 100 columns inside
    comps, boxes = _boxes_for(m)
    assert comps[0].retained == pytest.approx(0.30) and len(boxes) == 1


def test_small_box_dropped_after_resize():
    m = np.zeros((1080, 1920), bool)
    m[500:506, 900:960] = True  # 6 px tall at 1080 -> 2.7 px at 480
    comps, boxes = _boxes_for(m)
    assert boxes == [] and comps[0].status == 'small'


def test_two_components_give_two_boxes_and_yolo_text():
    m = np.zeros((1080, 1920), bool)
    m[100:200, 400:500] = True
    m[800:900, 1200:1300] = True
    _, boxes = _boxes_for(m)
    assert len(boxes) == 2
    lines = org.yolo_lines(boxes).splitlines()
    assert all(line.startswith('0 ') and len(line.split()) == 5 for line in lines)


def test_parse_values_and_color_packing():
    assert org.parse_values('2, 3') == [2, 3]
    assert org.parse_values('2-5,9') == [2, 3, 4, 5, 9]
    assert org.parse_values('#FF0080') == [0xFF0080]
    assert org.parse_values('255:0:128') == [0xFF0080]
    bgr = np.zeros((1, 1, 3), np.uint8)
    bgr[0, 0] = (128, 0, 255)  # B, G, R
    assert org.mask_values_of(bgr)[0, 0] == 0xFF0080


# ---------------------------------------------------------------------------
# org_masks_to_yolo: end to end on a synthetic ORG tree
# ---------------------------------------------------------------------------
def _make_fake_org(root, n_frames=3):
    scenes = [('train', '16_ResearchBuilding_F8'), ('test', '19_TeachingBuilding3_F1Hall')]
    for split, scene in scenes:
        img_dir = os.path.join(root, 'image', split, scene, '001')
        msk_dir = os.path.join(root, 'gtCoarse_Segmentation', split, scene, '001')
        os.makedirs(img_dir)
        os.makedirs(msk_dir)
        for f in range(1, n_frames + 1):
            stem = f'{scene}_001_{f:07d}'
            img = np.full((1080, 1920, 3), 90, np.uint8)
            mask = np.zeros((1080, 1920), np.uint8)
            mask[700:1080, :] = 1  # "ground"
            if f != n_frames:  # last frame is background only
                mask[800:900, 900:1000] = 2  # obstacle in the crop
                mask[600:700, 0:250] = 2  # obstacle mostly outside the crop (10/250 inside)
            cv2.imwrite(os.path.join(img_dir, f'{stem}_image.png'), img)
            cv2.imwrite(os.path.join(msk_dir, f'{stem}_gtCoarse_labelIds.png'), mask)


def test_inspect_and_convert_end_to_end(tmp_path, capsys):
    root = str(tmp_path / 'ORG')
    _make_fake_org(root)

    assert org.main(['inspect', '--org-root', root, '--viz-dir', str(tmp_path / 'inspect')]) == 0
    out = capsys.readouterr().out
    assert 'masks scanned : 6' in out
    for v in ('0', '1', '2'):
        assert any(line.split()[:1] == [v] for line in out.splitlines())
    assert os.path.isfile(tmp_path / 'inspect' / 'legend.txt')

    out_dir = str(tmp_path / 'staging_org')
    assert org.main(['convert', '--org-root', root, '--out', out_dir, '--obstacle-values', '2',
                     '--workers', '1', '--viz', '2']) == 0

    with open(os.path.join(out_dir, 'manifest.csv')) as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 6
    assert {r['group'] for r in rows} == {'org:16_ResearchBuilding_F8', 'org:19_TeachingBuilding3_F1Hall'}
    for r in rows:
        img = cv2.imread(os.path.join(out_dir, r['image']))
        assert img is not None and img.shape == (480, 640, 3)
        with open(os.path.join(out_dir, r['label'])) as fh:
            lines = fh.read().splitlines()
        if r['frame'].endswith('3'):
            assert lines == [] and r['n_boxes'] == '0'
        else:
            assert len(lines) == 1 and r['n_dropped_cropped'] == '1'
            cls, cx, cy, w, h = lines[0].split()
            assert cls == '0'
            assert float(cx) == pytest.approx((950 - 240) / 1440, abs=1e-5)
            assert float(w) == pytest.approx(100 / 1440, abs=1e-5)

    with open(os.path.join(out_dir, 'convert_report.json')) as fh:
        report = json.load(fh)
    assert report['totals']['boxes_kept'] == 4
    assert report['totals']['boxes_dropped_cropped'] == 4
    assert report['totals']['background_frames'] == 2
    assert len(os.listdir(os.path.join(out_dir, 'viz'))) == 2


def test_released_layout_masks_above_seq_and_split_by_value(tmp_path):
    """ORG.zip keeps masks in <split>/<scene>/ while images sit in <split>/<scene>/<seq>/."""
    root = str(tmp_path / 'ORG')
    scene = '22_ParkBuilding_F1Hall'
    img_dir = os.path.join(root, 'image', 'test', scene, '007')
    msk_dir = os.path.join(root, 'gtCoarse_Segmentation', 'test', scene)
    os.makedirs(img_dir)
    os.makedirs(msk_dir)
    stem = f'{scene}_007_0000012'
    mask = np.ones((1080, 1920), np.uint8)
    mask[800:900, 900:1000] = 10  # two different objects that touch
    mask[800:900, 1000:1100] = 33
    cv2.imwrite(os.path.join(img_dir, f'{stem}_image.png'), np.zeros((1080, 1920, 3), np.uint8))
    cv2.imwrite(os.path.join(msk_dir, f'{stem}_gtCoarse_labelIds.png'), mask)

    image_path = os.path.join(img_dir, f'{stem}_image.png')
    assert org.mask_path_for(image_path, root, 'image', 'gtCoarse_Segmentation') == \
        os.path.join(msk_dir, f'{stem}_gtCoarse_labelIds.png')

    merged = str(tmp_path / 'merged')
    split = str(tmp_path / 'split')
    common = ['--org-root', root, '--obstacle-values', '2-54', '--workers', '1', '--viz', '0', '--splits', 'test']
    assert org.main(['convert', '--out', merged] + common) == 0
    assert org.main(['convert', '--out', split, '--split-by-value'] + common) == 0
    label = f'labels/org_{stem}.txt'
    with open(os.path.join(merged, label)) as fh:
        assert len(fh.read().splitlines()) == 1
    with open(os.path.join(split, label)) as fh:
        assert len(fh.read().splitlines()) == 2


def test_convert_requires_values(tmp_path):
    root = str(tmp_path / 'ORG')
    _make_fake_org(root, n_frames=1)
    assert org.main(['convert', '--org-root', root, '--out', str(tmp_path / 'o'), '--obstacle-values', ' ']) == 2


# ---------------------------------------------------------------------------
# build_disaster_416
# ---------------------------------------------------------------------------
import build_disaster_416 as bd  # noqa: E402


def test_parse_yolo_line_box_and_polygon():
    assert bd.parse_yolo_line('3 0.5 0.5 0.2 0.4') == pytest.approx((3, 0.5, 0.5, 0.2, 0.4))
    polygon = bd.parse_yolo_line('2 0.1 0.2 0.3 0.2 0.3 0.6 0.1 0.6')
    assert polygon is not None
    c, cx, cy, w, h = polygon
    assert c == 2 and (cx, cy, w, h) == pytest.approx((0.2, 0.4, 0.2, 0.4))
    clipped = bd.parse_yolo_line('0 -0.1 0.5 0.4 0.2')
    assert clipped is not None and clipped[1:] == pytest.approx((0.05, 0.5, 0.1, 0.2))
    assert bd.parse_yolo_line('0 0.5 0.5') is None


def test_dedup_boxes_same_class_only():
    a = (1, 0.5, 0.5, 0.2, 0.2)
    b = (1, 0.505, 0.5, 0.2, 0.2)
    c = (0, 0.5, 0.5, 0.2, 0.2)
    assert bd.dedup_boxes([a, b, c], 0.8) == [a, c] or bd.dedup_boxes([a, b, c], 0.8) == [b, c]
    assert len(bd.dedup_boxes([a, (1, 0.8, 0.8, 0.1, 0.1)], 0.8)) == 2


def test_rf_base_name_and_frame_runs():
    assert bd.rf_base_name('img9333_jpg.rf.1526ef07e3aba4e05b116c27b9c03ef5.jpg') == 'img9333'
    assert bd.rf_base_name('split7_014_png.rf.feddb9e8.jpg') == 'split7_014'
    assert bd.rf_base_name('img8497_jpeg_jpg.rf.0a1b2c.jpg') == 'img8497'
    g = bd.frame_run_groups(['img10', 'img12', 'img30', 'split5_001', 'split5_002', 'split6_001', 'foo'], gap=5)
    assert g['img10'] == g['img12'] != g['img30']
    assert g['split5_001'] == g['split5_002'] != g['split6_001']
    assert g['foo'] == 'foo'


def test_assign_splits_whole_groups_and_ratios():
    sizes = {f'g{i}': n for i, n in enumerate([400, 300, 100, 60, 50, 40, 30, 20])}
    a = bd.assign_splits(sizes, (0.7, 0.15, 0.15), seed=0)
    assert set(a) == set(sizes) and set(a.values()) == {'train', 'val', 'test'}
    share = {s: sum(n for g, n in sizes.items() if a[g] == s) / 1000 for s in bd.SPLITS}
    assert share['train'] >= 0.55
    pinned = bd.assign_splits(sizes, (0.7, 0.15, 0.15), seed=0, pinned={'g0': 'test'})
    assert pinned['g0'] == 'test'
    assert bd.assign_splits(sizes, (0.7, 0.15, 0.15), seed=3) == bd.assign_splits(sizes, (0.7, 0.15, 0.15), seed=3)


def _write_img(path, h=48, w=64):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, np.full((h, w, 3), 100, np.uint8))


def test_build_end_to_end(tmp_path):
    # ORG staging with 3 scenes
    org_dir = tmp_path / 'org'
    rows = []
    for s in range(3):
        for f in range(4):
            stem = f'org_scene{s}_001_{f:07d}'
            _write_img(str(org_dir / 'images' / f'{stem}.jpg'))
            os.makedirs(org_dir / 'labels', exist_ok=True)
            (org_dir / 'labels' / f'{stem}.txt').write_text('0 0.5 0.8 0.1 0.05\n')
            rows.append({'image': f'images/{stem}.jpg', 'label': f'labels/{stem}.txt', 'group': f'org:scene{s}'})
    with open(org_dir / 'manifest.csv', 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=['image', 'label', 'group'])
        wr.writeheader()
        wr.writerows(rows)
    pseudo = tmp_path / 'pseudo' / 'labels'
    os.makedirs(pseudo)
    for r in rows:
        stem = os.path.splitext(os.path.basename(r['image']))[0]
        (pseudo / f'{stem}.txt').write_text('1 0.2 0.5 0.1 0.4\n' if stem.endswith('0000000') else '')

    # Roboflow export: polygon labels, duplicate classes, a dropped class, a re-upload
    rf = tmp_path / 'rf'
    (rf).mkdir()
    (rf / 'data.yaml').write_text("names: ['0', 'Fall', 'object']\nroboflow:\n  project: fallen-person-x\n")
    for sp, nums in (('train', [100, 101, 102]), ('valid', [200, 201]), ('test', [300])):
        for n in nums:
            for h in ('aaa', 'bbb') if n == 100 else ('aaa',):
                name = f'img{n}_jpg.rf.{h}'
                _write_img(str(rf / sp / 'images' / f'{name}.jpg'))
                os.makedirs(rf / sp / 'labels', exist_ok=True)
                (rf / sp / 'labels' / f'{name}.txt').write_text(
                    '0 0.4 0.4 0.6 0.4 0.6 0.6 0.4 0.6\n1 0.5 0.5 0.2 0.2\n2 0.5 0.01 1.0 0.002\n')

    # TB3 sessions: one labelled, one frame unlabeled
    tb3 = tmp_path / 'tb3'
    for sess in ('session_20261203_corridor', 'session_20261203_corridor_2', 'session_20261204_lobby'):
        _write_img(str(tb3 / sess / '000000.jpg'))
        _write_img(str(tb3 / sess / '000001.jpg'))
        os.makedirs(tb3 / sess / 'labels')
        (tb3 / sess / 'labels' / '000000.txt').write_text('')

    out = tmp_path / 'ds'
    assert bd.main(['--out', str(out), '--org', str(org_dir), '--org-person', 'pseudo',
                    '--org-person-labels', str(tmp_path / 'pseudo'), '--roboflow', str(rf),
                    '--tb3', str(tb3), '--viz', '2']) == 0
    with open(out / 'split_manifest.csv') as fh:
        man = list(csv.DictReader(fh))
    assert sum(r['source'] == 'org' for r in man) == 12
    rf_rows = [r for r in man if r['source'] == 'rf:fallen-person-x']
    assert len(rf_rows) == 6  # img100 re-upload kept once
    assert all(r['n_person'] == '1' for r in rf_rows)  # '0' and 'Fall' merged, 'object' dropped
    assert sum(r['source'] == 'tb3' for r in man) == 3
    tb3_groups = {r['group'] for r in man if r['source'] == 'tb3'}
    assert tb3_groups == {'tb3:corridor', 'tb3:lobby'}
    for g in {r['group'] for r in man}:
        assert len({r['split'] for r in man if r['group'] == g}) == 1  # a group never straddles splits
    assert sum(int(r['n_person']) for r in man if r['source'] == 'org') == 3
    for r in man:
        lbl = out / r['file'].replace('images/', 'labels/', 1).rsplit('.', 1)[0]
        assert os.path.isfile(str(lbl) + '.txt')
    import yaml
    y = yaml.safe_load((out / 'disaster_416.yaml').read_text())
    assert 'path' not in y and y['names'] == {0: 'low_obstacle', 1: 'person'} and y['nc'] == 2
    report = json.loads((out / 'build_report.json').read_text())
    assert report['source_stats']['rf:fallen-person-x']['duplicate_uploads_merged'] == 1

    # an unknown Roboflow class must stop the build
    (rf / 'data.yaml').write_text("names: ['Fall', 'chair']\n")
    with pytest.raises(SystemExit):
        bd.main(['--out', str(tmp_path / 'ds2'), '--roboflow', str(rf)])
    # --org needs an explicit person policy
    with pytest.raises(SystemExit):
        bd.main(['--out', str(tmp_path / 'ds3'), '--org', str(org_dir)])


# ---------------------------------------------------------------------------
# Stage 1 additions: in-crop area filter, numeric class maps, empty frames after remapping, class ratio cap,
# public : TB3 mix
# ---------------------------------------------------------------------------
def test_thin_component_with_too_little_area_in_crop_is_dropped():
    m = np.zeros((1080, 1920), bool)
    for i in range(100):  # a 1 px diagonal: a 100x100 box at full size, 100 px of area
        m[400 + i, 800 + i] = True
    crop = org.center_crop_window(1920, 1080)
    kept = org.filter_and_scale(org.obstacle_components(m, crop), crop, 640, 480, 0.30, 4.0)
    assert len(kept) == 1  # the filter is off by default
    comps = org.obstacle_components(m, crop)
    # 100 px * (640 / 1440) * (480 / 1080) = 19.75 px at 640x480
    assert org.filter_and_scale(comps, crop, 640, 480, 0.30, 4.0, min_area_px=20.0) == []
    assert comps[0].status == 'small_area'
    assert len(org.filter_and_scale(org.obstacle_components(m, crop), crop, 640, 480, 0.30, 4.0,
                                    min_area_px=19.0)) == 1


def _org_staging(root, n_scenes, n_frames, label='0 0.5 0.8 0.1 0.05\n'):
    rows = []
    os.makedirs(root / 'labels', exist_ok=True)
    for s in range(n_scenes):
        for f in range(n_frames):
            stem = f'org_scene{s}_001_{f:07d}'
            _write_img(str(root / 'images' / f'{stem}.jpg'))
            (root / 'labels' / f'{stem}.txt').write_text(label)
            rows.append({'image': f'images/{stem}.jpg', 'label': f'labels/{stem}.txt', 'group': f'org:scene{s}'})
    with open(root / 'manifest.csv', 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=['image', 'label', 'group'])
        wr.writeheader()
        wr.writerows(rows)
    return root


def _rf_export(root, names, labels):
    """labels: {image number: label text}; one train split."""
    root.mkdir()
    (root / 'data.yaml').write_text(f'names: {names!r}\nroboflow:\n  project: rf-x\n')
    os.makedirs(root / 'train' / 'labels')
    for n, text in labels.items():
        _write_img(str(root / 'train' / 'images' / f'img{n}_jpg.rf.aaa.jpg'))
        (root / 'train' / 'labels' / f'img{n}_jpg.rf.aaa.txt').write_text(text)
    return root


def _manifest(out):
    with open(out / 'split_manifest.csv') as fh:
        return list(csv.DictReader(fh))


def test_rf_class_map_by_index_and_frames_emptied_by_the_map_are_dropped(tmp_path):
    rf = _rf_export(tmp_path / 'rfexp', ['0', '1', 'Fall', 'Stand', 'object'], {
        10: '0 0.5 0.5 0.2 0.2\n',  # person
        20: '4 0.5 0.5 0.2 0.2\n',  # only 'object': nothing left after the map
        30: '',                     # unlabelled in the export
        40: '1 0.3 0.3 0.1 0.1\n4 0.6 0.6 0.1 0.1\n',
    })
    out = tmp_path / 'ds'
    assert bd.main(['--out', str(out), '--roboflow', str(rf), '--rf-class-map', 'rfexp=0:1,1:1',
                    '--ratios', '1,0,0', '--viz', '0']) == 0
    man = _manifest(out)
    assert sorted(r['file'].rsplit('/', 1)[1] for r in man) == ['rf_rf-x_img10.jpg', 'rf_rf-x_img40.jpg']
    assert all(r['n_person'] == '1' and r['n_low_obstacle'] == '0' for r in man)
    stats = json.loads((out / 'build_report.json').read_text())['source_stats']['rf:rf-x']
    assert stats['frames_emptied_by_map_dropped'] == 1 and stats['frames_unlabelled_dropped'] == 1
    assert stats['boxes_dropped_class'] == 2

    kept = tmp_path / 'ds_keep'
    assert bd.main(['--out', str(kept), '--roboflow', str(rf), '--rf-class-map', 'rfexp=0:1,1:1',
                    '--no-drop-empty-after-remap', '--ratios', '1,0,0', '--viz', '0']) == 0
    names = sorted(r['file'].rsplit('/', 1)[1] for r in _manifest(kept))
    assert names == ['rf_rf-x_img10.jpg', 'rf_rf-x_img20.jpg', 'rf_rf-x_img40.jpg']  # unlabelled still dropped


def test_rf_class_map_rejects_a_bad_spec(tmp_path):
    with pytest.raises(SystemExit):
        bd.parse_class_map('rfexp=0:2')  # only 0 and 1 exist
    with pytest.raises(SystemExit):
        bd.parse_class_map('0:1')  # no export folder
    assert bd.parse_class_map('rfexp=0:1, 3:0') == ('rfexp', {0: 1, 3: 0})


def test_class_ratio_cap_drops_only_public_frames_with_the_capped_class_alone(tmp_path):
    org_dir = _org_staging(tmp_path / 'org', n_scenes=1, n_frames=4)
    rf = _rf_export(tmp_path / 'rfexp', ['person'], {n: '0 0.5 0.5 0.2 0.2\n' for n in range(10)})
    out = tmp_path / 'ds'
    assert bd.main(['--out', str(out), '--org', str(org_dir), '--org-person', 'none', '--roboflow', str(rf),
                    '--rf-class-map', 'rfexp=0:1', '--class-ratio-cap', 'person=1.0', '--ratios', '1,0,0',
                    '--viz', '0']) == 0
    man = _manifest(out)
    assert sum(r['source'] == 'org' for r in man) == 4
    assert sum(int(r['n_person']) for r in man) == 4  # <= 1.0 x 4 low_obstacle boxes
    report = json.loads((out / 'build_report.json').read_text())
    assert report['caps']['train']['person']['frames_removed'] == 6


def test_tb3_share_subsamples_public_frames_and_never_tb3(tmp_path):
    org_dir = _org_staging(tmp_path / 'org', n_scenes=1, n_frames=20)
    tb3 = tmp_path / 'tb3'
    for sess in ('session_20261203_corridor', 'session_20261204_lobby'):
        for i in range(3):
            _write_img(str(tb3 / sess / f'{i:06d}.jpg'))
            os.makedirs(tb3 / sess / 'labels', exist_ok=True)
            (tb3 / sess / 'labels' / f'{i:06d}.txt').write_text('' if i == 0 else '0 0.5 0.8 0.1 0.05\n')
    out = tmp_path / 'ds'
    assert bd.main(['--out', str(out), '--org', str(org_dir), '--org-person', 'none', '--tb3', str(tb3),
                    '--tb3-share', '0.3', '--ratios', '1,0,0', '--viz', '0']) == 0
    man = _manifest(out)
    assert sum(r['source'] == 'tb3' for r in man) == 6
    assert sum(r['source'] == 'org' for r in man) == 14  # round(6 * 0.7 / 0.3)
    mix = json.loads((out / 'build_report.json').read_text())['mix']
    assert mix['tb3_share'] == pytest.approx(0.3) and mix['public_frames_removed'] == 6

    # without TB3 frames the public frames stay and the report says the target was not met
    alone = tmp_path / 'ds_alone'
    assert bd.main(['--out', str(alone), '--org', str(org_dir), '--org-person', 'none', '--tb3-share', '0.3',
                    '--ratios', '1,0,0', '--viz', '0']) == 0
    assert len(_manifest(alone)) == 20
    assert json.loads((alone / 'build_report.json').read_text())['mix']['tb3_target_met'] is False


# ---------------------------------------------------------------------------
# pseudo_label_persons: Roboflow ODSR class filtering + person pseudo-labels
# ---------------------------------------------------------------------------
def test_pseudo_label_roboflow_filters_classes_and_appends_persons(tmp_path):
    """ODSR-style multi-class export keeps only --keep-classes -> 0, drops excluded frames, adds person -> 1."""
    import yaml
    import pseudo_label_persons as plp

    src = tmp_path / 'agv__odsr-ihs__v1'
    for sp, items in {
        'train': {
            '000001': '0 0.5 0.5 0.1 0.1\n5 0.3 0.3 0.1 0.1\n',     # slippers + socks only -> dropped
            '000002': '2 0.25 0.75 0.20 0.10\n0 0.8 0.8 0.1 0.1\n',  # wire kept (0), slipper dropped
            '000003': '12 0.60 0.50 0.15 0.25\n6 0.10 0.20 0.05 0.05\n',  # trashcan + clutter -> two 0s
        },
        'valid': {
            '000004': '10 0.40 0.40 0.30 0.20\n',  # book kept (0)
        },
        'test': {
            '000005': '1 0.5 0.5 0.4 0.4\n',  # chair only -> dropped
        },
    }.items():
        os.makedirs(src / sp / 'images', exist_ok=True)
        os.makedirs(src / sp / 'labels', exist_ok=True)
        for stem, txt in items.items():
            _write_img(str(src / sp / 'images' / f'{stem}.jpg'), w=416, h=416)
            (src / sp / 'labels' / f'{stem}.txt').write_text(txt, encoding='utf-8')
    (src / 'data.yaml').write_text(yaml.safe_dump({
        'train': '../train/images', 'val': '../valid/images', 'test': '../test/images',
        'nc': 17, 'names': [str(i) for i in range(17)],
        'roboflow': {'workspace': 'agv', 'project': 'odsr-ihs', 'version': 1, 'license': 'CC BY 4.0'},
    }), encoding='utf-8')

    def fake_predict(paths):
        out = []
        for p in paths:
            stem = os.path.splitext(os.path.basename(p))[0]
            if stem == '000002':
                # One valid person box + one tiny box (< 6 px) that must be filtered out
                out.append(((416, 416), [[100.0, 50.0, 200.0, 350.0], [10.0, 10.0, 14.0, 20.0]], [0.85, 0.70]))
            else:
                out.append(((416, 416), [], []))
        return out

    dst = tmp_path / 'odsr_ihs_4cls_pseudo'
    report = plp.run_roboflow_filter_and_pseudo(
        str(src), str(dst), plp.parse_keep_classes('2,6,10,12'), fake_predict,
        project_name='odsr-ihs-4cls-pseudo', batch=2,
    )
    assert report['frames'] == 3 and report['low_obstacle_boxes'] == 4
    assert report['frames_with_person'] == 1 and report['person_boxes'] == 1
    assert sorted(os.listdir(dst / 'train' / 'labels')) == ['000002.txt', '000003.txt']
    assert sorted(os.listdir(dst / 'valid' / 'labels')) == ['000004.txt']
    assert os.listdir(dst / 'test' / 'labels') == []

    # Check exact remapped low_obstacle + normalized person box
    lbl2 = (dst / 'train' / 'labels' / '000002.txt').read_text(encoding='utf-8').splitlines()
    assert lbl2[0] == '0 0.25 0.75 0.20 0.10'
    assert len(lbl2) == 2 and lbl2[1].startswith('1 ')
    xc, yc, bw, bh = [float(v) for v in lbl2[1].split()[1:]]
    assert (xc, yc, bw, bh) == pytest.approx((150.0 / 416.0, 200.0 / 416.0, 100.0 / 416.0, 300.0 / 416.0), abs=1e-5)

    # Symlinks are relative and resolve to existing source images
    link = dst / 'train' / 'images' / '000002.jpg'
    assert link.is_symlink() and not os.path.isabs(os.readlink(link)) and link.is_file()

    dy = yaml.safe_load((dst / 'data.yaml').read_text(encoding='utf-8'))
    assert dy['nc'] == 2 and dy['names'] == ['low_obstacle', 'person']
    assert dy['roboflow'] == {
        'workspace': 'agv', 'project': 'odsr-ihs-4cls-pseudo', 'version': 1, 'license': 'CC BY 4.0',
    }

    with pytest.raises(ValueError):
        plp.parse_keep_classes('')
    with pytest.raises(ValueError):
        plp.parse_keep_classes('2,-1')
