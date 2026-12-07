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


@pytest.mark.parametrize('rot', [0, 90, 180, 270])
def test_rotate_pixel_matches_cv2_rotate_and_host_unrotate(rot):
    """The robot's camera is mounted sideways (#18): frames are turned like the Host's rotate_image before detection.
    rotate_pixel must put a raw pixel where cv2.rotate puts it, and undo semantic_mapper_core.unrotate_point."""
    from disaster_recovery.onboard_yolo_geometry import rotate_frame, rotate_pixel
    from disaster_recovery.semantic_mapper_core import unrotate_point
    raw = np.zeros((H, W), np.uint8)
    for u, v in [(0, 0), (37, 411), (639, 5), (320, 240), (600, 479)]:
        raw[:] = 0
        raw[v, u] = 255
        turned = rotate_frame(raw, rot)
        vr, ur = (int(i) for i in np.unravel_index(int(np.argmax(turned)), turned.shape))
        assert rotate_pixel(u, v, W, H, rot) == (ur, vr)
        assert unrotate_point(float(ur), float(vr), W, H, rot) == (u, v)


@pytest.mark.parametrize('rot', [0, 90, 180, 270])
def test_rotate_camera_matches_projection(rot):
    """A 3D point seen by the raw camera (with distortion) lands in the turned image where the turned camera puts it."""
    import cv2
    from disaster_recovery.onboard_yolo_geometry import rotate_camera, rotate_pixel
    k = CameraIntrinsics(fx=531.0, fy=529.0, cx=322.5, cy=238.0, width=W, height=H)
    dist = [-0.21, 0.05, 0.0012, -0.0007, 0.01]
    k_rot, dist_rot = rotate_camera(k, dist, rot)
    assert (k_rot.width, k_rot.height) == ((H, W) if rot in (90, 270) else (W, H))
    axes = {0: lambda x, y: (x, y), 90: lambda x, y: (-y, x), 180: lambda x, y: (-x, -y), 270: lambda x, y: (y, -x)}

    def project(kk, dd, pts):
        cam = np.array([[kk.fx, 0.0, kk.cx], [0.0, kk.fy, kk.cy], [0.0, 0.0, 1.0]])
        img, _ = cv2.projectPoints(np.asarray(pts, np.float64), np.zeros(3), np.zeros(3), cam, np.asarray(dd))
        return img.reshape(-1, 2)

    rng = np.random.default_rng(1)
    pts = np.column_stack([rng.uniform(-0.4, 0.4, 20), rng.uniform(-0.3, 0.3, 20), rng.uniform(1.0, 3.0, 20)])
    raw_px = project(k, dist, pts)
    turned_pts = [(*axes[rot](x, y), z) for x, y, z in pts]
    turned_px = project(k_rot, dist_rot, turned_pts)
    for (u, v), (ur, vr) in zip(raw_px, turned_px):
        want = rotate_pixel(u, v, W, H, rot)
        assert ur == pytest.approx(want[0], abs=1e-6) and vr == pytest.approx(want[1], abs=1e-6)


def test_analytic_pitch_yaw_and_lateral_signs():
    """Independently check downward pitch, leftward yaw and right-pixel -> negative-y signs (not self-inverse)."""
    # 1. Downward pitch 10 deg: optical axis (cx, cy) hits z = 0 at h / tan(10 deg) ahead of lens.
    pitched = _projector(pitch_deg=10.0)
    pt, reason = pitched.project_pixel(320.0, 240.0, W, H)
    assert reason == '' and pt is not None
    expected_r = 0.14 / math.tan(math.radians(10.0))
    assert pt.x == pytest.approx(0.04 + expected_r, abs=1e-6)
    assert pt.y == pytest.approx(0.0, abs=1e-9)

    # 2. Level camera, pixel right (+x_n = 0.1) and below (+y_n = 0.1) centre -> base y < 0 (right).
    level = _projector()
    pt, reason = level.project_pixel(320.0 + 53.0, 240.0 + 53.0, W, H)
    assert reason == '' and pt is not None
    assert pt.x == pytest.approx(0.04 + 1.4, abs=1e-6)
    assert pt.y == pytest.approx(-0.14, abs=1e-6)

    # 3. Leftward yaw +15 deg with downward pitch 10 deg -> optical axis hits base y > 0 (left).
    yawed = _projector(pitch_deg=10.0, yaw_deg=15.0)
    pt, reason = yawed.project_pixel(320.0, 240.0, W, H)
    assert reason == '' and pt is not None
    assert pt.x == pytest.approx(0.04 + expected_r * math.cos(math.radians(15.0)), abs=1e-6)
    assert pt.y == pytest.approx(expected_r * math.sin(math.radians(15.0)), abs=1e-6)
    assert pt.y > 0.0


def test_scaled_with_rotation_matches_raw_scale_then_rotate():
    """Scaling a 640x480 camera to a half-size rotated 240x320 frame must match raw scaled() then rotate_camera()."""
    from disaster_recovery.onboard_yolo_geometry import rotate_camera

    ext = CameraExtrinsics(height_m=0.14, pitch_deg=4.0, yaw_deg=-1.0, offset_x_m=0.04)
    dist = [-0.15, 0.02, 0.001, -0.0005, 0.0]
    proj = GroundProjector(K, dist, ext, GroundGuards(), rotation_deg=270)
    k_ref, dist_ref = rotate_camera(K.scaled(320, 240), dist, 270)
    ref = GroundProjector(k_ref, dist_ref, ext, GroundGuards())

    pt, reason = proj.project_pixel(120.0, 200.0, 240, 320)
    ref_pt, ref_reason = ref.project_pixel(120.0, 200.0, 240, 320)
    assert reason == '' and ref_reason == '' and pt is not None and ref_pt is not None
    assert pt.x == pytest.approx(ref_pt.x, abs=1e-9)
    assert pt.y == pytest.approx(ref_pt.y, abs=1e-9)


def test_pixel_of_ground_point_rejects_behind_camera():
    proj = _projector(pitch_deg=0.0)
    with pytest.raises(ValueError):
        proj.pixel_of_ground_point(-1.0, 0.0, W, H)
    with pytest.raises(ValueError):
        proj.pixel_of_ground_point(0.04, 0.0, W, H)


def test_roll_zero_is_bitwise_identical_and_sign_is_right_handed():
    """roll_deg=0.0 must be bit-for-bit identical to R_z @ R_y; positive roll rotates clockwise looking forward."""
    p, y = math.radians(5.5), math.radians(-1.2)
    r_y = np.array([[math.cos(p), 0.0, math.sin(p)], [0.0, 1.0, 0.0], [-math.sin(p), 0.0, math.cos(p)]])
    r_z = np.array([[math.cos(y), -math.sin(y), 0.0], [math.sin(y), math.cos(y), 0.0], [0.0, 0.0, 1.0]])
    expected_rot = r_z @ r_y

    ext0 = CameraExtrinsics(height_m=0.14, pitch_deg=5.5, yaw_deg=-1.2, roll_deg=0.0, offset_x_m=0.04)
    proj0 = GroundProjector(K, [0.0] * 5, ext0, GroundGuards())
    assert np.array_equal(proj0._rot, expected_rot)

    # Positive roll about +x (forward): camera tilts clockwise looking ahead, so a level floor seam tilts up on the
    # right (smaller v for y < 0) and down on the left (larger v for y > 0).
    ext_pos = CameraExtrinsics(height_m=0.14, pitch_deg=6.0, yaw_deg=0.0, roll_deg=2.0, offset_x_m=0.04)
    proj_pos = GroundProjector(K, [0.0] * 5, ext_pos, GroundGuards())
    _, v_left = proj_pos.pixel_of_ground_point(1.2, 0.3, W, H)
    _, v_right = proj_pos.pixel_of_ground_point(1.2, -0.3, W, H)
    assert v_left > v_right

    # Negative roll (-1.0 deg): opposite slope (matches raw camera tilted CCW looking ahead).
    ext_neg = CameraExtrinsics(height_m=0.14, pitch_deg=6.0, yaw_deg=-0.5, roll_deg=-1.0, offset_x_m=0.04)
    proj_neg = GroundProjector(K, [0.0] * 5, ext_neg, GroundGuards())
    _, v_left_n = proj_neg.pixel_of_ground_point(1.2, 0.3, W, H)
    _, v_right_n = proj_neg.pixel_of_ground_point(1.2, -0.3, W, H)
    assert v_right_n > v_left_n


def test_round_trip_with_roll_distortion_and_270_rotation():
    """Round-trip project_pixel <-> pixel_of_ground_point holds with roll=-1 deg, distortion and 270 deg rotation."""
    import cv2
    from disaster_recovery.onboard_yolo_geometry import rotate_camera

    dist = [-0.18, 0.04, 0.001, -0.0006, 0.005]
    ext = CameraExtrinsics(height_m=0.112, pitch_deg=5.75, yaw_deg=-0.5, roll_deg=-1.0,
                           offset_x_m=0.10, offset_y_m=-0.0115)
    proj = GroundProjector(K, dist, ext, GroundGuards(), rotation_deg=270)
    k_up, dist_up = rotate_camera(K, dist, 270)
    cam = np.array([[k_up.fx, 0.0, k_up.cx], [0.0, k_up.fy, k_up.cy], [0.0, 0.0, 1.0]])

    for x, y in [(0.6, 0.0), (1.2, 0.3), (1.2, -0.3), (1.8, 0.3), (1.8, -0.3)]:
        u_ideal, v_ideal = proj.pixel_of_ground_point(x, y, k_up.width, k_up.height)
        pts = np.array([[(u_ideal - k_up.cx) / k_up.fx, (v_ideal - k_up.cy) / k_up.fy, 1.0]])
        distorted, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), cam, np.asarray(dist_up, dtype=np.float64))
        u_d, v_d = float(distorted[0, 0, 0]), float(distorted[0, 0, 1])
        pt, reason = proj.project_pixel(u_d, v_d, k_up.width, k_up.height)
        assert reason == '' and pt is not None, (x, y, reason)
        assert pt.x == pytest.approx(x, abs=1e-5) and pt.y == pytest.approx(y, abs=1e-5)
