"""Onboard YOLO26n stage 3, task 6: fitting camera height, pitch and yaw from floor tape marks (#56, design §7)."""
import os
import sys

import numpy as np
import pytest

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
for _path in (os.path.join(WS_ROOT, 'scripts', 'yolo'), os.path.join(WS_ROOT, 'src', 'disaster_recovery')):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import fit_camera_extrinsics as fit  # noqa: E402
from disaster_recovery.onboard_yolo_geometry import CameraExtrinsics, GroundGuards, GroundProjector  # noqa: E402
from disaster_recovery.semantic_mapper_core import CameraIntrinsics  # noqa: E402

K = CameraIntrinsics(fx=530.0, fy=530.0, cx=320.0, cy=240.0, width=640, height=480)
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
