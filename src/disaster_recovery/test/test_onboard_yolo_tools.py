"""Unit tests for the onboard YOLO26n stage 2 tools: NCNN output decoding (package) and scripts/yolo helpers."""
import os
import sys

import numpy as np
import pytest

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
for _path in (os.path.join(WS_ROOT, 'scripts', 'yolo'), os.path.join(WS_ROOT, 'src', 'disaster_recovery')):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from disaster_recovery import onboard_yolo_decode as dec  # noqa: E402
import eval_empty_scene_fp as fp  # noqa: E402
import export_ncnn_fp32 as exp  # noqa: E402
import train_yolo26n_416 as tr  # noqa: E402


# ---------------------------------------------------------------------------
# onboard_yolo_decode: shapes
# ---------------------------------------------------------------------------
def test_anchor_count_matches_spec_for_416():
    assert dec.anchor_count(416) == 52 * 52 + 26 * 26 + 13 * 13 == 3549
    assert dec.anchor_count(320) == 40 * 40 + 20 * 20 + 10 * 10


@pytest.mark.parametrize('shape', [(6, 3549), (1, 6, 3549), (3549, 6), (1, 3549, 6)])
def test_normalize_raw_output_accepts_2d_and_3d_layouts(shape):
    rng = np.random.default_rng(0)
    canon = rng.random((3549, 6), dtype=np.float32)
    raw = canon.T if shape[-1] == 3549 else canon
    out = dec.normalize_raw_output(raw.reshape(shape), nc=2, imgsz=416)
    assert out.shape == (3549, 6) and out.dtype == np.float32 and out.flags['C_CONTIGUOUS']
    np.testing.assert_array_equal(out, canon)


@pytest.mark.parametrize('shape', [(6, 3548), (7, 3549), (2, 6, 3549), (3549,)])
def test_normalize_raw_output_rejects_other_shapes(shape):
    with pytest.raises(ValueError):
        dec.normalize_raw_output(np.zeros(shape, np.float32), nc=2, imgsz=416)


def test_letterbox_params_for_imx219_frame():
    lb = dec.letterbox_params(640, 480, 416)
    assert lb.scale == pytest.approx(0.65)
    assert (lb.new_w, lb.new_h, lb.pad_x, lb.pad_y) == (416, 312, 0, 52)


def test_letterbox_params_match_ultralytics_letterbox():
    augment = pytest.importorskip('ultralytics.data.augment')
    for w, h in ((640, 480), (1440, 1080), (333, 777), (416, 416), (1000, 37)):
        img = np.zeros((h, w, 3), np.uint8)
        img[:, :] = 7
        boxed = augment.LetterBox((416, 416), auto=False, scaleup=True, center=True)(image=img)
        lb = dec.letterbox_params(w, h, 416)
        rows = np.nonzero(boxed[:, :, 0] == 7)[0]
        cols = np.nonzero(boxed[:, :, 0] == 7)[1]
        assert (rows.min(), cols.min()) == (lb.pad_y, lb.pad_x)
        assert (rows.max() - rows.min() + 1, cols.max() - cols.min() + 1) == (lb.new_h, lb.new_w)


# ---------------------------------------------------------------------------
# onboard_yolo_decode: NMS and decoding
# ---------------------------------------------------------------------------
def test_nms_keeps_best_of_overlapping_boxes():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], np.float32)
    scores = np.array([0.6, 0.9, 0.5], np.float32)
    assert dec.nms(boxes, scores, 0.5).tolist() == [1, 2]
    assert dec.nms(boxes, scores, 0.99).tolist() == [1, 0, 2]
    assert dec.nms(np.zeros((0, 4), np.float32), np.zeros(0, np.float32), 0.5).tolist() == []


def _raw(rows, nc=2, imgsz=416):
    raw = np.zeros((dec.anchor_count(imgsz), 4 + nc), np.float32)
    for i, (cx, cy, w, h, scores) in enumerate(rows):
        raw[i, :4] = (cx, cy, w, h)
        raw[i, 4:] = scores
    return raw


def test_decode_detections_is_classwise_and_undoes_letterbox():
    lb = dec.letterbox_params(640, 480, 416)
    raw = _raw([
        (208, 208, 65, 65, (0.9, 0.1)),      # low_obstacle at the frame centre, 100x100 px in the frame
        (210, 208, 65, 65, (0.1, 0.8)),      # same place, person: another class, kept
        (209, 208, 65, 65, (0.7, 0.0)),      # duplicate low_obstacle, suppressed
        (20, 60, 10, 10, (0.2, 0.1)),        # below the confidence threshold
    ])
    det = dec.decode_detections(raw, conf_thres=0.25, iou_thres=0.7, lb=lb, width=640, height=480)
    assert det.shape == (2, 6)
    assert det[:, 5].tolist() == [0.0, 1.0]
    np.testing.assert_allclose(det[0, :4], [270, 190, 370, 290], atol=1e-3)
    assert det[0, 4] == pytest.approx(0.9) and det[1, 4] == pytest.approx(0.8)


def test_decode_detections_clips_to_frame_and_caps_count():
    lb = dec.letterbox_params(640, 480, 416)
    raw = _raw([(5, 60, 40, 40, (0.95, 0.0))] + [(30 + 12 * k, 300, 10, 10, (0.5, 0.0)) for k in range(20)])
    det = dec.decode_detections(raw, conf_thres=0.25, iou_thres=0.7, lb=lb, width=640, height=480, max_det=5)
    assert det.shape == (5, 6)
    assert det[:, 0].min() >= 0.0 and det[:, 1].min() >= 0.0
    assert det[:, 2].max() <= 640.0 and det[:, 3].max() <= 480.0
    assert det[0, 4] == pytest.approx(0.95)


def test_decode_detections_empty():
    lb = dec.letterbox_params(640, 480, 416)
    det = dec.decode_detections(_raw([]), conf_thres=0.25, iou_thres=0.7, lb=lb, width=640, height=480)
    assert det.shape == (0, 6)


# ---------------------------------------------------------------------------
# train_yolo26n_416
# ---------------------------------------------------------------------------
def _data_yaml(tmp_path, names='  0: low_obstacle\n  1: person\n', nc=2):
    p = tmp_path / 'data.yaml'
    p.write_text(f'train: images/train\nval: images/val\nnc: {nc}\nnames:\n{names}')
    return str(p)


def test_train_kwargs_pin_the_spec_hyperparameters(tmp_path):
    args = tr.parse_args(['--data', _data_yaml(tmp_path), '--out', str(tmp_path / 'runs'), '--name', 'v0'])
    kw = tr.build_train_kwargs(args)
    assert kw['imgsz'] == 416 and kw['optimizer'] == 'SGD' and kw['lr0'] == 0.003 and kw['epochs'] == 100
    assert kw['lrf'] == 0.01 and kw['cos_lr'] is True and kw['close_mosaic'] == 15
    assert kw['mosaic'] == 1.0 and (kw['hsv_h'], kw['hsv_s'], kw['hsv_v']) == (0.015, 0.7, 0.4)
    assert kw['flipud'] == 0.0 and kw['fliplr'] == 0.5
    assert kw['project'] == str(tmp_path / 'runs') and kw['name'] == 'v0' and kw['exist_ok'] is False
    assert kw['seed'] == 0 and kw['deterministic'] is True


def test_train_schedule_cli_overrides(tmp_path):
    base = ['--data', _data_yaml(tmp_path), '--out', str(tmp_path / 'runs'), '--name', 'v0']
    kw = tr.build_train_kwargs(tr.parse_args(base + ['--lr0', '0.01', '--no-cos-lr', '--close-mosaic', '10']))
    assert kw['lr0'] == pytest.approx(0.01) and kw['cos_lr'] is False and kw['close_mosaic'] == 10
    kw2 = tr.build_train_kwargs(tr.parse_args(base + ['--cos-lr']))
    assert kw2['cos_lr'] is True


def test_train_keeps_epoch_checkpoints_for_the_evolution_video(tmp_path):
    base = ['--data', _data_yaml(tmp_path), '--out', str(tmp_path / 'runs'), '--name', 'v0']
    assert tr.build_train_kwargs(tr.parse_args(base))['save_period'] == 10
    assert tr.build_train_kwargs(tr.parse_args(base + ['--save-period', '5']))['save_period'] == 5
    assert tr.build_train_kwargs(tr.parse_args(base + ['--save-period', '-1']))['save_period'] == -1


def test_train_rejects_dataset_with_other_classes(tmp_path):
    for names, nc in (('  0: person\n  1: low_obstacle\n', 2), ('  0: low_obstacle\n', 1)):
        with pytest.raises(SystemExit):
            tr.check_dataset_classes(_data_yaml(tmp_path, names, nc))
    assert tr.check_dataset_classes(_data_yaml(tmp_path)) == {0: 'low_obstacle', 1: 'person'}


# ---------------------------------------------------------------------------
# export_ncnn_fp32
# ---------------------------------------------------------------------------
PARAM_TEXT = """7767517
5 6
Input                    in0                      0 1 in0
Convolution              conv_0                   1 1 in0 1 0=16 1=3 11=3 2=1 12=1 3=2 13=2 4=1 14=1 15=1 16=1 5=1 6=432
Split                    splitncnn_0              1 2 1 2 3
Sigmoid                  sigmoid_0                1 1 2 4
BinaryOp                 add_0                    2 1 3 4 out0 0=0
"""


def test_read_param_io_finds_input_and_output_blobs(tmp_path):
    p = tmp_path / 'model.ncnn.param'
    p.write_text(PARAM_TEXT)
    assert exp.read_param_io(str(p)) == (['in0'], ['out0'])


def test_read_param_io_rejects_wrong_magic(tmp_path):
    p = tmp_path / 'model.ncnn.param'
    p.write_text('123\n0 0\n')
    with pytest.raises(ValueError):
        exp.read_param_io(str(p))


# ---------------------------------------------------------------------------
# eval_empty_scene_fp
# ---------------------------------------------------------------------------
def _det(*boxes):
    return np.array([[*b, 0.9, c] for *b, c in boxes], np.float32).reshape(-1, 6)


def test_persistent_tracks_need_min_hits_consecutive_frames():
    a, b = (100, 100, 150, 150, 0), (300, 300, 340, 360, 1)
    frames = [_det(a), _det(a, b), _det(a), _det(), _det(b), _det(b)]
    assert fp.count_persistent_tracks(frames, min_hits=3, iou_thres=0.3) == 1   # a in frames 0-2
    assert fp.count_persistent_tracks(frames, min_hits=2, iou_thres=0.3) == 2   # a, then b in frames 4-5
    assert fp.count_persistent_tracks(frames, min_hits=1, iou_thres=0.3) == 3   # a, b (frame 1), b again
    assert fp.count_persistent_tracks([], min_hits=3, iou_thres=0.3) == 0


def test_persistent_tracks_do_not_join_other_classes_or_far_boxes():
    a, a_moved, a_other = (100, 100, 150, 150, 0), (400, 400, 450, 450, 0), (100, 100, 150, 150, 1)
    assert fp.count_persistent_tracks([_det(a), _det(a_moved), _det(a)], min_hits=2, iou_thres=0.3) == 0
    assert fp.count_persistent_tracks([_det(a), _det(a_other), _det(a)], min_hits=2, iou_thres=0.3) == 0
