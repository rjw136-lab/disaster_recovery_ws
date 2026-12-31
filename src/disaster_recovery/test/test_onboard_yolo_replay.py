"""Onboard YOLO26n stage 3, task 7: replaying a TB3 capture session through the onboard pipeline (#56, G4-G6)."""
import csv
import json
import os
import sys

import cv2
import numpy as np
import pytest

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
for _path in (os.path.join(WS_ROOT, 'scripts', 'yolo'), os.path.join(WS_ROOT, 'src', 'disaster_recovery')):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import replay_onboard_pipeline as rp  # noqa: E402
from disaster_recovery.onboard_yolo_geometry import CameraExtrinsics, GroundGuards, GroundProjector  # noqa: E402
from disaster_recovery.onboard_yolo_tracker import Detection, OnboardTracker, TrackerConfig  # noqa: E402
from disaster_recovery.semantic_mapper_core import CameraIntrinsics  # noqa: E402

BOX = [300.0, 250.0, 340.0, 277.1, 0.9, 0.0]
NAMES = {0: 'low_obstacle', 1: 'person'}
RADII = {0: 0.22, 1: 0.55}


class FakeDetector:
    names = NAMES
    imgsz = 416

    def warmup(self):
        return None

    def detect(self, bgr, conf_thres, iou_thres, max_det):
        return np.array([BOX], np.float32)


def _session(root, n=5, step_s=0.5):
    """A capture session as collect_tb3_frames.py writes it: JPEGs next to meta.csv, odom poses 0.1 m apart."""
    os.makedirs(root, exist_ok=True)
    with open(os.path.join(root, 'meta.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['file', 'seq', 'stamp_sec', 'odom_x', 'odom_y', 'odom_yaw'])
        w.writeheader()
        for i in range(n):
            name = f'{i:06d}.jpg'
            cv2.imwrite(os.path.join(root, name), np.zeros((480, 640, 3), np.uint8))
            w.writerow({'file': name, 'seq': i, 'stamp_sec': f'{100.0 + i * step_s:.3f}',
                        'odom_x': f'{0.1 * i:.6f}', 'odom_y': '0.000000', 'odom_yaw': '0.000000'})
    return str(root)


def _projector():
    k = CameraIntrinsics(fx=530.0, fy=530.0, cx=320.0, cy=240.0, width=640, height=480)
    return GroundProjector(k, [0.0] * 5, CameraExtrinsics(height_m=0.14, pitch_deg=0.0), GroundGuards())


def test_select_frames_respects_rate():
    frames = [rp.ReplayFrame(path=f'{i}.jpg', stamp_s=i / 15.0, pose=(0.0, 0.0, 0.0)) for i in range(31)]
    chosen = rp.select_frames(frames, 2.5)
    stamps = [f.stamp_s for f in chosen]
    assert len(stamps) == 6
    assert all(b - a >= 0.4 - 1e-9 for a, b in zip(stamps, stamps[1:]))


def test_load_session_reads_capture_layout(tmp_path):
    root = _session(tmp_path / 'session_20261207_lab')
    with open(os.path.join(root, 'meta.csv'), 'a', newline='') as f:
        f.write('000005.jpg,5,102.500,,,\n')  # a frame captured before odom arrived
    cv2.imwrite(os.path.join(root, '000005.jpg'), np.zeros((480, 640, 3), np.uint8))
    frames = rp.load_session(root)
    assert [f.stamp_s for f in frames] == pytest.approx([100.0, 100.5, 101.0, 101.5, 102.0, 102.5])
    assert frames[1].pose == pytest.approx((0.1, 0.0, 0.0)) and frames[-1].pose is None
    assert all(os.path.isfile(f.path) for f in frames)


def test_replay_publishes_after_three_frames(tmp_path):
    frames = rp.load_session(_session(tmp_path / 'session'))
    cfg = TrackerConfig(run_index=1)
    proj = _projector()
    timeline = rp.run_replay(frames, FakeDetector(), proj, cfg, NAMES, RADII, conf=0.4, iou=0.7, max_det=50)
    assert [t['published'] is None for t in timeline] == [True, True, False, False, False]

    pt, _ = proj.project_box(BOX[:4], 640, 480)
    assert pt is not None
    ref = OnboardTracker(cfg)
    for i in range(3):
        ref.update([Detection(class_id=0, x=pt.x + 0.1 * i, y=pt.y, conf=0.9, truncated=False)], 100.0 + 0.5 * i)
    (view,) = ref.publishable(101.0)
    (obj,) = timeline[2]['published']['objects']
    assert obj['x'] == pytest.approx(round(view.x, 4), abs=1e-6) and obj['marker_id'] == view.marker_id
    det = timeline[2]['detections'][0]
    assert det['reject'] == '' and det['odom'][0] == pytest.approx(pt.x + 0.2)


def test_cli_writes_outputs(tmp_path, monkeypatch):
    session = _session(tmp_path / 'session', n=8)
    out = tmp_path / 'out'
    monkeypatch.setattr(rp, 'make_detector', lambda model_dir, threads: FakeDetector())
    assert rp.main(['--session', session, '--model-dir', 'unused', '--out-dir', str(out),
                    '--camera-height', '0.14', '--rotation', '0']) == 0
    for name in ('timeline.json', 'replay.mp4', 'birdseye.png', 'summary.json'):
        assert (out / name).is_file() and (out / name).stat().st_size > 0, name
    summary = json.loads((out / 'summary.json').read_text())
    assert summary['processed'] == 8 and summary['published_objects'] == {'low_obstacle': 1, 'person': 0}
    assert cv2.imread(str(out / 'birdseye.png')) is not None


def test_cli_refuses_uncalibrated_camera(tmp_path, monkeypatch):
    """Without a calibrated camera_height_m (> 0) the replay would only measure noise, so CLI must refuse."""
    import yaml

    with open(rp.DEFAULT_PARAMS, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    params['onboard_yolo_ncnn_node']['ros__parameters']['camera_height_m'] = 0.0
    uncal_yaml = tmp_path / 'uncalibrated.yaml'
    uncal_yaml.write_text(yaml.safe_dump(params))

    monkeypatch.setattr(rp, 'make_detector', lambda model_dir, threads: FakeDetector())
    with pytest.raises(SystemExit, match='camera_height_m'):
        rp.main(['--session', _session(tmp_path / 's'), '--model-dir', 'unused',
                 '--params-yaml', str(uncal_yaml), '--out-dir', str(tmp_path / 'o')])


def test_replay_turns_frames_upright(tmp_path, monkeypatch):
    """Capture sessions hold the sideways camera's raw JPEGs (#18); 270 deg CCW turns top-left to bottom-left."""
    session_dir = _session(tmp_path / 's', n=3)
    raw = np.zeros((480, 640, 3), np.uint8)
    raw[5:25, 10:30] = 255
    for i in range(3):
        cv2.imwrite(os.path.join(session_dir, f'{i:06d}.jpg'), raw)
    shapes = []
    ccw_hits = 0

    class Recording(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            nonlocal ccw_hits
            shapes.append(bgr.shape)
            if bgr.shape == (640, 480, 3) and int(bgr[619, 15, 0]) > 200 and int(bgr[20, 464, 0]) < 50:
                ccw_hits += 1
            return np.array([[220.0, 330.0, 260.0, 356.1, 0.9, 0.0]], np.float32)

    monkeypatch.setattr(rp, 'make_detector', lambda model_dir, threads: Recording())
    assert rp.main(['--session', session_dir, '--model-dir', 'unused', '--out-dir', str(tmp_path / 'o'),
                    '--camera-height', '0.14', '--camera-pitch', '0.0', '--camera-yaw', '0.0',
                    '--camera-roll', '0.0', '--offset-x', '0.04', '--offset-y', '0.0']) == 0
    assert shapes and set(shapes) == {(640, 480, 3)} and ccw_hits == 3
    summary = json.loads((tmp_path / 'o' / 'summary.json').read_text())
    assert summary['rotation_angle'] == 270
    assert summary['published_objects'] == {'low_obstacle': 1, 'person': 0}
    timeline = json.loads((tmp_path / 'o' / 'timeline.json').read_text())
    # The upright principal row is 639 - 320. Apply the tracker EMA to the odometry medians.
    forward = 0.04 + 0.14 * 507.0 / (356.1 - 319.0)
    tracked = 0.7 * 0.10 + 0.3 * (0.7 * 0.05)
    assert timeline[2]['published']['objects'][0]['x'] == pytest.approx(forward + tracked, abs=0.02)


def test_load_session_falls_back_to_recv_time_when_stamp_zero(tmp_path):
    root = tmp_path / 'zero_stamp'
    os.makedirs(root)
    with open(root / 'meta.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['file', 'seq', 'stamp_sec', 'recv_time', 'odom_x', 'odom_y', 'odom_yaw'])
        w.writeheader()
        for i in range(3):
            name = f'{i:06d}.jpg'
            cv2.imwrite(str(root / name), np.zeros((480, 640, 3), np.uint8))
            w.writerow({'file': name, 'seq': i, 'stamp_sec': '0.000000', 'recv_time': f'{1000.0 + 0.5 * i:.6f}',
                        'odom_x': '0.0', 'odom_y': '0.0', 'odom_yaw': '0.0'})
    frames = rp.load_session(str(root))
    assert [f.stamp_s for f in frames] == pytest.approx([1000.0, 1000.5, 1001.0])


def test_replay_uses_custom_odom_frame(tmp_path, monkeypatch):
    import yaml

    session = _session(tmp_path / 's', n=3)
    with open(rp.DEFAULT_PARAMS, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    params['onboard_yolo_ncnn_node']['ros__parameters']['odom_frame'] = 'custom_odom'
    params['onboard_yolo_ncnn_node']['ros__parameters']['camera_height_m'] = 0.14
    params['onboard_yolo_ncnn_node']['ros__parameters']['rotation_angle'] = 0
    params_path = tmp_path / 'params.yaml'
    params_path.write_text(yaml.safe_dump(params))
    out = tmp_path / 'out'
    monkeypatch.setattr(rp, 'make_detector', lambda model_dir, threads: FakeDetector())
    assert rp.main(['--session', session, '--model-dir', 'unused', '--params-yaml', str(params_path),
                    '--out-dir', str(out)]) == 0
    timeline = json.loads((out / 'timeline.json').read_text())
    assert timeline[2]['published']['frame_id'] == 'custom_odom'


def test_replay_reads_camera_roll_deg_from_yaml(tmp_path, monkeypatch):
    """Replay must load camera_roll_deg from the params YAML and apply it to ground projection."""
    import yaml

    class OffCenterDetector(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            # Bottom centre (480, 300) is 160 px right of cx=320 so roll shifts ground x significantly.
            return np.array([[460.0, 250.0, 500.0, 300.0, 0.9, 0.0]], np.float32)

    session = _session(tmp_path / 's_roll', n=3)
    with open(rp.DEFAULT_PARAMS, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    p = params['onboard_yolo_ncnn_node']['ros__parameters']
    p['camera_height_m'] = 0.14
    p['camera_pitch_deg'] = 4.0
    p['camera_yaw_deg'] = 0.0
    p['camera_roll_deg'] = -2.0
    p['rotation_angle'] = 0
    params_path = tmp_path / 'params_roll.yaml'
    params_path.write_text(yaml.safe_dump(params))

    out = tmp_path / 'out_roll'
    monkeypatch.setattr(rp, 'make_detector', lambda model_dir, threads: OffCenterDetector())
    assert rp.main(['--session', session, '--model-dir', 'unused', '--params-yaml', str(params_path),
                    '--out-dir', str(out)]) == 0
    summary = json.loads((out / 'summary.json').read_text())
    assert summary['extrinsics']['camera_roll_deg'] == pytest.approx(-2.0)

    k = CameraIntrinsics(fx=p['fx'], fy=p['fy'], cx=320.0, cy=240.0, width=640, height=480)
    ext = CameraExtrinsics(height_m=0.14, pitch_deg=4.0, yaw_deg=0.0, roll_deg=-2.0,
                           offset_x_m=float(p['camera_offset_x_m']), offset_y_m=float(p['camera_offset_y_m']))
    expected, reason = GroundProjector(k, [0.0] * 5, ext, GroundGuards()).project_pixel(480.0, 300.0, 640, 480)
    assert reason == '' and expected is not None
    timeline = json.loads((out / 'timeline.json').read_text())
    det_g = timeline[0]['detections'][0]['ground']
    assert det_g['x'] == pytest.approx(expected.x, abs=1e-4)
    assert det_g['y'] == pytest.approx(expected.y, abs=1e-4)
