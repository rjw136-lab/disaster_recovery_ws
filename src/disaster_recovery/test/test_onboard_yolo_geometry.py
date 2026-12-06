"""Onboard YOLO26n stage 3, task 2: ground back-projection of a box's bottom centre into base_footprint (#56).

Intrinsics 530/530/320/240 at 640x480 (the robot's imx219 yaml), zero distortion, lens 0.14 m above the floor and
0.04 m ahead of the base origin unless a test says otherwise.
"""
import math
import os
import sys

import numpy as np
import pytest

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from disaster_recovery.onboard_yolo_geometry import (  # noqa: E402
    CameraExtrinsics,
    GroundGuards,
    GroundProjector,
    base_to_odom,
)
from disaster_recovery.semantic_mapper_core import CameraIntrinsics  # noqa: E402

W, H = 640, 480
K = CameraIntrinsics(fx=530.0, fy=530.0, cx=320.0, cy=240.0, width=W, height=H)


def _projector(pitch_deg=0.0, yaw_deg=0.0, offset_y_m=0.0, dist=(0.0, 0.0, 0.0, 0.0, 0.0)):
    ext = CameraExtrinsics(height_m=0.14, pitch_deg=pitch_deg, yaw_deg=yaw_deg, offset_x_m=0.04, offset_y_m=offset_y_m)
    return GroundProjector(K, list(dist), ext, GroundGuards())


def test_level_camera_center_column():
    """A level camera sees the floor 0.07 normalised units below the centre at t = 0.14 / 0.07 = 2.0 m from the lens,
    which sits 0.04 m ahead of the base origin."""
    pt, reason = _projector().project_pixel(320.0, 240.0 + 530.0 * 0.07, W, H)

    assert reason == '' and pt is not None
    assert pt.x == pytest.approx(2.04, abs=1e-6)
    assert pt.y == pytest.approx(0.0, abs=1e-9)
    assert pt.range_m == pytest.approx(2.04)
    assert pt.truncated is False


def test_round_trip_with_pitch_and_yaw():
    proj = _projector(pitch_deg=6.0, yaw_deg=-2.0, offset_y_m=0.01)
    for x, y in [(0.8, 0.3), (1.5, -0.4), (2.5, 0.0)]:
        u, v = proj.pixel_of_ground_point(x, y, W, H)
        pt, reason = proj.project_pixel(u, v, W, H)
        assert reason == '' and pt is not None, (x, y, reason)
        assert pt.x == pytest.approx(x, abs=1e-6) and pt.y == pytest.approx(y, abs=1e-6)


def test_horizon_and_upward_rays_rejected():
    """The horizon row, rows above it and rays less than 1 degree below it are rejected without a division by zero."""
    proj = _projector()
    with np.errstate(all='raise'):
        for v in (240.0, 100.0, 240.0 + 530.0 * math.tan(math.radians(0.9))):
            assert proj.project_pixel(320.0, v, W, H) == (None, 'horizon'), v


def test_range_guard():
    level = _projector()
    assert level.project_pixel(*level.pixel_of_ground_point(3.2, 0.0, W, H), W, H) == (None, 'range')
    pt, reason = level.project_pixel(*level.pixel_of_ground_point(2.9, 0.0, W, H), W, H)
    assert reason == '' and pt is not None and pt.x == pytest.approx(2.9, abs=1e-6)
    steep = _projector(pitch_deg=30.0)
    assert steep.project_pixel(*steep.pixel_of_ground_point(0.15, 0.0, W, H), W, H) == (None, 'range')


def test_bottom_cut_marks_truncated():
    """A box whose bottom edge is within 8 px of the frame's bottom is cut off: the point is kept but flagged."""
    proj = _projector()  # level: the bottom rows land 0.33-0.36 m ahead, inside the range guard
    pt, reason = proj.project_box([300.0, 300.0, 340.0, 475.0], W, H)
    assert reason == '' and pt is not None and pt.truncated is True
    pt, reason = proj.project_box([300.0, 300.0, 340.0, 471.0], W, H)
    assert reason == '' and pt is not None and pt.truncated is False


def test_scaled_intrinsics():
    """A 320x240 frame uses the intrinsics scaled to it: half the pixel coordinates give the same ground point."""
    proj = _projector(pitch_deg=4.0)
    full, _ = proj.project_pixel(400.0, 300.0, W, H)
    half, _ = proj.project_pixel(200.0, 150.0, W // 2, H // 2)
    assert full is not None and half is not None
    assert half.x == pytest.approx(full.x, abs=1e-6) and half.y == pytest.approx(full.y, abs=1e-6)


def test_distortion_path_used():
    """Barrel distortion moves an off-centre pixel's ground point; on the principal-point column x_n stays 0."""
    plain, distorted = _projector(pitch_deg=8.0), _projector(pitch_deg=8.0, dist=(-0.2, 0.0, 0.0, 0.0, 0.0))
    a, _ = plain.project_pixel(500.0, 400.0, W, H)
    b, _ = distorted.project_pixel(500.0, 400.0, W, H)
    assert a is not None and b is not None
    assert abs(a.x - b.x) > 1e-3 and abs(a.y - b.y) > 1e-3
    c, _ = distorted.project_pixel(320.0, 400.0, W, H)
    assert c is not None and c.y == pytest.approx(0.0, abs=1e-9)


def test_base_to_odom():
    x, y = base_to_odom(1.0, 0.0, (1.0, 2.0, math.pi / 2.0))
    assert x == pytest.approx(1.0) and y == pytest.approx(3.0)
