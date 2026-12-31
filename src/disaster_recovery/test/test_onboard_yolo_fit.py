"""Onboard YOLO26n stage 3, task 6: fitting camera height, pitch and yaw from floor tape marks (#56, design §7)."""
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

import fit_camera_extrinsics as fit  # noqa: E402
from disaster_recovery.onboard_yolo_geometry import (  # noqa: E402
    CameraExtrinsics,
    GroundGuards,
    GroundProjector,
    rotate_camera,
)
from disaster_recovery.semantic_mapper_core import unrotate_point  # noqa: E402
from disaster_recovery.semantic_mapper_core import CameraIntrinsics  # noqa: E402

K = CameraIntrinsics(fx=507.0, fy=507.0, cx=320.0, cy=240.0, width=640, height=480)       # as in the shipped YAML
DIST = [0.0] * 5
# The tape layout of design §7: straight ahead of the wheel axle, plus +-0.5 m at 1.5 m.
TAPE = [(0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (3.0, 0.0), (1.5, 0.5), (1.5, -0.5)]
TRUE = CameraExtrinsics(height_m=0.152, pitch_deg=3.5, yaw_deg=-1.2, offset_x_m=0.04, offset_y_m=0.0)


def _marks(noise_px=0.0, seed=0):
    proj = GroundProjector(K, DIST, TRUE, GroundGuards())
    rng = np.random.default_rng(seed)
    marks = []
    for x, y in TAPE:
        u, v = proj.pixel_of_ground_point(x, y, K.width, K.height)
        noise = rng.uniform(-noise_px, noise_px, size=2) if noise_px else np.zeros(2)
        marks.append((u + float(noise[0]), v + float(noise[1]), x, y))
    return marks


def test_fit_recovers_known_extrinsics():
    """From the level guess (0.14 m, 0, 0) the far mark starts above the horizon; the fit must still converge."""
    ext, residuals = fit.fit_extrinsics(_marks(), K, DIST, offset_x_m=0.04, offset_y_m=0.0)
    assert ext.height_m == pytest.approx(TRUE.height_m, abs=1e-4)
    assert ext.pitch_deg == pytest.approx(TRUE.pitch_deg, abs=1e-3)
    assert ext.yaw_deg == pytest.approx(TRUE.yaw_deg, abs=1e-3)
    assert residuals.shape == (len(TAPE),) and float(np.max(residuals)) < 1e-6


def test_fit_with_pixel_noise():
    """Half a pixel of clicking error moves pitch by less than 0.15 deg and height by less than 5 mm."""
    ext, residuals = fit.fit_extrinsics(_marks(noise_px=0.5, seed=7), K, DIST, offset_x_m=0.04, offset_y_m=0.0)
    assert abs(ext.pitch_deg - TRUE.pitch_deg) < 0.15
    assert abs(ext.height_m - TRUE.height_m) < 0.005
    assert np.all(np.isfinite(residuals))


def test_load_marks_rejects_missing_columns(tmp_path):
    good = tmp_path / 'good.csv'
    good.write_text('u,v,x_m,y_m\n320.0,400.5,0.5,0.0\n331.2,300.0,1.5,-0.5\n')
    assert fit.load_marks(str(good)) == [(320.0, 400.5, 0.5, 0.0), (331.2, 300.0, 1.5, -0.5)]
    bad = tmp_path / 'bad.csv'
    bad.write_text('u,v,y_m\n320.0,400.5,0.0\n')
    with pytest.raises(ValueError, match='x_m'):
        fit.load_marks(str(bad))


def test_cli_maps_raw_marks_with_rotation(tmp_path):
    """Tape is clicked on the photo as saved (the sideways camera, #18); the CLI turns the marks upright like the node
    turns its frames (rotation_angle 270 in the shipped YAML) and draws on the upright photo."""
    k_up, dist_up = rotate_camera(K, DIST, 270)
    proj = GroundProjector(k_up, dist_up, TRUE, GroundGuards())
    rows = []
    for x, y in TAPE:
        ur, vr = proj.pixel_of_ground_point(x, y, k_up.width, k_up.height)
        u, v = unrotate_point(ur, vr, K.width, K.height, 270)
        rows.append(f'{u:.6f},{v:.6f},{x},{y}')
    marks = tmp_path / 'tape.csv'
    marks.write_text('u,v,x_m,y_m\n' + '\n'.join(rows) + '\n')
    photo = tmp_path / 'raw.png'
    cv2.imwrite(str(photo), np.zeros((480, 640, 3), np.uint8))
    out = tmp_path / 'fit.json'
    assert fit.main(['--marks', str(marks), '--image', str(photo), '--out-png', str(tmp_path / 'fit.png'),
                     '--json', str(out), '--offset-x', '0.04', '--offset-y', '0.0']) == 0
    doc = json.loads(out.read_text())
    assert doc['rotation_angle'] == 270 and doc['pass'] is True
    assert doc['camera_height_m'] == pytest.approx(TRUE.height_m, abs=1e-4)
    assert doc['camera_pitch_deg'] == pytest.approx(TRUE.pitch_deg, abs=1e-3)
    assert doc['camera_yaw_deg'] == pytest.approx(TRUE.yaw_deg, abs=1e-3)
    drawn = cv2.imread(str(tmp_path / 'fit.png'))
    assert drawn is not None and drawn.shape == (640, 480, 3)


def test_fit_with_distortion_and_rotation(tmp_path):
    """Non-zero radial/tangential distortion with 270 deg rotation recovers height, pitch and yaw accurately."""
    import yaml

    dist = [-0.21, 0.05, 0.0012, -0.0007, 0.01]
    k_up, dist_up = rotate_camera(K, dist, 270)
    proj = GroundProjector(k_up, dist_up, TRUE, GroundGuards())
    rows = []
    for x, y in TAPE:
        ur, vr = fit._reprojected_pixel(proj, x, y, k_up, dist_up)
        u, v = unrotate_point(ur, vr, K.width, K.height, 270)
        rows.append(f'{u:.6f},{v:.6f},{x},{y}')
    marks = tmp_path / 'tape_dist.csv'
    marks.write_text('u,v,x_m,y_m\n' + '\n'.join(rows) + '\n')
    with open(fit.DEFAULT_PARAMS, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    params['onboard_yolo_ncnn_node']['ros__parameters']['dist_coeffs'] = dist
    params_path = tmp_path / 'params.yaml'
    params_path.write_text(yaml.safe_dump(params))
    out = tmp_path / 'fit_dist.json'
    assert fit.main(['--marks', str(marks), '--params-yaml', str(params_path), '--json', str(out),
                     '--offset-x', '0.04', '--offset-y', '0.0']) == 0
    doc = json.loads(out.read_text())
    assert doc['pass'] is True
    assert doc['camera_height_m'] == pytest.approx(TRUE.height_m, abs=1e-4)
    assert doc['camera_pitch_deg'] == pytest.approx(TRUE.pitch_deg, abs=1e-3)
    assert doc['camera_yaw_deg'] == pytest.approx(TRUE.yaw_deg, abs=1e-3)


def test_cli_fails_when_over_3cm_or_no_near_marks(tmp_path):
    """CLI must exit 1 when a near mark exceeds 3 cm, when no mark is within 2 m, or when < 3 marks are given."""
    proj = GroundProjector(K, DIST, TRUE, GroundGuards())

    # 1. Corrupt 1.5 m mark by 15 px -> > 3 cm residual
    rows = []
    for x, y in TAPE:
        u, v = proj.pixel_of_ground_point(x, y, K.width, K.height)
        if (x, y) == (1.5, 0.0):
            v += 15.0
        rows.append(f'{u:.6f},{v:.6f},{x},{y}')
    bad_csv = tmp_path / 'bad.csv'
    bad_csv.write_text('u,v,x_m,y_m\n' + '\n'.join(rows) + '\n')
    out_bad = tmp_path / 'bad.json'
    assert fit.main(['--marks', str(bad_csv), '--rotation', '0', '--json', str(out_bad)]) == 1
    assert json.loads(out_bad.read_text())['pass'] is False

    # 2. Only far marks (> 2 m) -> must not pass
    far_rows = []
    for x, y in [(2.5, 0.0), (3.0, 0.0), (2.5, 0.5)]:
        u, v = proj.pixel_of_ground_point(x, y, K.width, K.height)
        far_rows.append(f'{u:.6f},{v:.6f},{x},{y}')
    far_csv = tmp_path / 'far.csv'
    far_csv.write_text('u,v,x_m,y_m\n' + '\n'.join(far_rows) + '\n')
    out_far = tmp_path / 'far.json'
    assert fit.main(['--marks', str(far_csv), '--rotation', '0', '--json', str(out_far)]) == 1
    assert json.loads(out_far.read_text())['pass'] is False

    # 3. Fewer than 3 marks -> under-verified, must not pass
    few_csv = tmp_path / 'few.csv'
    few_csv.write_text('u,v,x_m,y_m\n' + '\n'.join(rows[:2]) + '\n')
    out_few = tmp_path / 'few.json'
    assert fit.main(['--marks', str(few_csv), '--rotation', '0', '--json', str(out_few)]) == 1
    assert json.loads(out_few.read_text())['pass'] is False


def test_fit_recovers_known_extrinsics_with_roll():
    """Fit must recover all 4 parameters (height, pitch, yaw, roll) with roll accurate within 1e-3 deg."""
    true_roll = CameraExtrinsics(height_m=0.111, pitch_deg=5.75, yaw_deg=-0.5, roll_deg=-1.0,
                                 offset_x_m=0.10, offset_y_m=-0.0115)
    proj = GroundProjector(K, DIST, true_roll, GroundGuards())
    marks = [(*proj.pixel_of_ground_point(x, y, K.width, K.height), x, y) for x, y in TAPE]
    ext, residuals = fit.fit_extrinsics(marks, K, DIST, offset_x_m=0.10, offset_y_m=-0.0115)
    assert ext.height_m == pytest.approx(true_roll.height_m, abs=1e-4)
    assert ext.pitch_deg == pytest.approx(true_roll.pitch_deg, abs=1e-3)
    assert ext.yaw_deg == pytest.approx(true_roll.yaw_deg, abs=1e-3)
    assert ext.roll_deg == pytest.approx(true_roll.roll_deg, abs=1e-3)
    assert float(np.max(residuals)) < 1e-6


def test_fit_cli_recovers_roll_with_distortion_and_270_rotation(tmp_path):
    """CLI must recover (h, pitch, yaw, roll) and write camera_roll_deg under distortion + 270 deg rotation."""
    import yaml

    dist = [-0.21, 0.05, 0.0012, -0.0007, 0.01]
    true_roll = CameraExtrinsics(height_m=0.111, pitch_deg=5.75, yaw_deg=-0.5, roll_deg=-1.0,
                                 offset_x_m=0.10, offset_y_m=-0.0115)
    k_up, dist_up = rotate_camera(K, dist, 270)
    proj = GroundProjector(k_up, dist_up, true_roll, GroundGuards())
    rows = []
    for x, y in TAPE:
        ur, vr = fit._reprojected_pixel(proj, x, y, k_up, dist_up)
        u, v = unrotate_point(ur, vr, K.width, K.height, 270)
        rows.append(f'{u:.6f},{v:.6f},{x},{y}')
    marks = tmp_path / 'tape_roll.csv'
    marks.write_text('u,v,x_m,y_m\n' + '\n'.join(rows) + '\n')
    with open(fit.DEFAULT_PARAMS, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    params['onboard_yolo_ncnn_node']['ros__parameters']['dist_coeffs'] = dist
    params_path = tmp_path / 'params.yaml'
    params_path.write_text(yaml.safe_dump(params))
    out = tmp_path / 'fit_roll.json'
    assert fit.main(['--marks', str(marks), '--params-yaml', str(params_path), '--json', str(out),
                     '--offset-x', '0.10', '--offset-y', '-0.0115']) == 0
    doc = json.loads(out.read_text())
    assert doc['pass'] is True
    assert doc['camera_height_m'] == pytest.approx(true_roll.height_m, abs=1e-4)
    assert doc['camera_pitch_deg'] == pytest.approx(true_roll.pitch_deg, abs=1e-3)
    assert doc['camera_yaw_deg'] == pytest.approx(true_roll.yaw_deg, abs=1e-3)
    assert doc['camera_roll_deg'] == pytest.approx(true_roll.roll_deg, abs=1e-3)
