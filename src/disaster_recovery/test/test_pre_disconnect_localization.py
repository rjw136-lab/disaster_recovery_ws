"""TDD tests for pre-disconnect Keyframe SE(2) MAP Point-to-Line ICP localization (Commit 2)."""

from __future__ import annotations

import collections
import math
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from disaster_recovery.recovery_controller import RecoveryController, SystemState
from disaster_recovery.scan_matching import KeyframeScanOdometryCorrector, pl_icp_se2_map


def _simulate_room_scan(
    x: float,
    y: float,
    theta: float,
    walls: list,
    n_rays: int = 180,
    max_range: float = 3.5,
    noise_std: float = 0.0,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Ray-cast 2D line-segment walls from robot pose (x, y, theta) into body frame."""
    angles = np.linspace(-math.pi, math.pi, n_rays, endpoint=False)
    pts = []
    for a in angles:
        world_a = theta + a
        dx = math.cos(world_a)
        dy = math.sin(world_a)
        best_t = max_range + 1.0
        for x1, y1, x2, y2 in walls:
            sx = x2 - x1
            sy = y2 - y1
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-12:
                continue
            rx = x1 - x
            ry = y1 - y
            t = (rx * sy - ry * sx) / denom
            u = (rx * dy - ry * dx) / denom
            if 0.08 <= t <= max_range and 0.0 <= u <= 1.0 and t < best_t:
                best_t = t
        if best_t <= max_range:
            r = best_t + (float(rng.normal(0.0, noise_std)) if (noise_std > 0.0 and rng is not None) else 0.0)
            if 0.12 <= r <= max_range:
                pts.append((r * math.cos(a), r * math.sin(a)))
    return np.asarray(pts, dtype=np.float32)


def _l_room_walls() -> list:
    """Non-degenerate L-shaped indoor room with an interior pillar."""
    return [
        (-1.0, -1.5, 4.5, -1.5),
        (4.5, -1.5, 4.5, 3.5),
        (4.5, 3.5, 1.5, 3.5),
        (1.5, 3.5, 1.5, 1.2),
        (1.5, 1.2, -1.0, 1.2),
        (-1.0, 1.2, -1.0, -1.5),
        # Interior box obstacle for rich geometry
        (1.8, -0.6, 2.3, -0.6),
        (2.3, -0.6, 2.3, -0.1),
        (2.3, -0.1, 1.8, -0.1),
        (1.8, -0.1, 1.8, -0.6),
    ]


def test_pl_icp_se2_map_recovers_known_se2_transform_with_bias() -> None:
    """MAP Point-to-Line ICP must accurately recover SE(2) motion despite biased odom initial guess."""
    walls = _l_room_walls()
    ref_pts = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=180)
    true_dx, true_dy, true_dth = 0.28, 0.04, 0.18
    cur_pts = _simulate_room_scan(true_dx, true_dy, true_dth, walls, n_rays=180)

    # Biased wheel-odometry prior (25% translation slip, 0.12 rad yaw error)
    odom_guess = (0.21, 0.0, 0.06)
    dx, dy, dth, ok, stats = pl_icp_se2_map(cur_pts, ref_pts, odom_prior=odom_guess)
    assert ok is True
    assert math.hypot(dx - true_dx, dy - true_dy) < 0.03
    assert abs(dth - true_dth) < 0.02
    assert stats["final_err"] <= stats["initial_err"]


def test_keyframe_corrector_reduces_accumulated_slip_and_yaw_drift() -> None:
    """Over a curved multi-meter outbound trajectory with slip + yaw bias, corrector cuts error sharply."""
    walls = _l_room_walls()
    rng = np.random.default_rng(20261222)
    corrector = KeyframeScanOdometryCorrector()

    tx, ty, tth = 0.0, 0.0, 0.0
    ox, oy, oth = 0.0, 0.0, 0.0

    # 30 steps: move forward into room and turn left around pillar
    for step in range(30):
        v_true = 0.10
        w_true = 0.04 if step < 12 else (0.14 if step < 22 else 0.02)
        dt = 0.5
        # True pose update
        tx += v_true * dt * math.cos(tth + 0.5 * w_true * dt)
        ty += v_true * dt * math.sin(tth + 0.5 * w_true * dt)
        tth = math.atan2(math.sin(tth + w_true * dt), math.cos(tth + w_true * dt))

        # Corrupted wheel odometry (18% forward slip + systematic yaw bias)
        v_odom = v_true * 0.82
        w_odom = w_true * 0.78 - 0.035
        ox += v_odom * dt * math.cos(oth + 0.5 * w_odom * dt)
        oy += v_odom * dt * math.sin(oth + 0.5 * w_odom * dt)
        oth = math.atan2(math.sin(oth + w_odom * dt), math.cos(oth + w_odom * dt))

        scan = _simulate_room_scan(tx, ty, tth, walls, n_rays=180, noise_std=0.008, rng=rng)
        ex, ey, eth, _updated = corrector.update(ox, oy, oth, scan)

    odom_pos_err = math.hypot(ox - tx, oy - ty)
    corr_pos_err = math.hypot(ex - tx, ey - ty)
    odom_yaw_err = abs(math.atan2(math.sin(oth - tth), math.cos(oth - tth)))
    corr_yaw_err = abs(math.atan2(math.sin(eth - tth), math.cos(eth - tth)))

    assert odom_pos_err > 0.40
    assert corr_pos_err < 0.25 * odom_pos_err
    assert corr_yaw_err < 0.25 * odom_yaw_err


def test_keyframe_corrector_stable_in_1d_degenerate_parallel_tunnel() -> None:
    """In a featureless parallel-wall tunnel, MAP prior must prevent longitudinal drift runaway."""
    tunnel_walls = [
        (-5.0, 0.75, 10.0, 0.75),
        (-5.0, -0.75, 10.0, -0.75),
    ]
    corrector = KeyframeScanOdometryCorrector()
    tx, ty, tth = 0.0, 0.0, 0.0
    ox, oy, oth = 0.0, 0.0, 0.0

    for _ in range(12):
        # True straight motion; odom has small yaw drift but accurate longitudinal distance
        tx += 0.20
        ox += 0.20 * math.cos(oth)
        oy += 0.20 * math.sin(oth)
        oth += 0.025
        scan = _simulate_room_scan(tx, ty, tth, tunnel_walls, n_rays=180)
        ex, ey, eth, _ = corrector.update(ox, oy, oth, scan)

    # Longitudinal position must stay close to true (no sliding runaway along featureless wall)
    assert abs(ex - tx) < 0.15
    # Lateral and yaw error must be strongly reduced compared to pure drifting odometry
    assert abs(ey - ty) < abs(oy - ty)
    assert abs(math.atan2(math.sin(eth - tth), math.cos(eth - tth))) < 0.05


def test_keyframe_corrector_fails_closed_on_degenerate_or_corrupted_scan() -> None:
    """Non-finite, tiny, or spiked scans must never corrupt the SE(2) correction."""
    walls = _l_room_walls()
    corrector = KeyframeScanOdometryCorrector()
    scan0 = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=180)
    corrector.update(0.0, 0.0, 0.0, scan0)

    # Too few points -> no corruption
    ex, ey, eth, updated = corrector.update(0.30, 0.0, 0.0, np.zeros((5, 2), dtype=np.float32))
    assert updated is False
    assert math.hypot(ex - 0.30, ey) < 1e-9

    # Non-finite scan -> no corruption
    bad_scan = scan0.copy()
    bad_scan[0, 0] = np.nan
    ex2, ey2, eth2, updated2 = corrector.update(0.35, 0.0, 0.0, bad_scan)
    assert updated2 is False
    assert math.isfinite(ex2) and math.isfinite(ey2) and math.isfinite(eth2)


def test_downsampling_keeps_geometry_from_every_bearing() -> None:
    """A 300-beam scan whose only x-information sits in the last bearings must still recover x motion."""
    walls = [
        (-3.0, -1.0, 3.0, -1.0),    # right wall: seen first, says nothing about x
        (0.5, 1.0, 0.5, 3.0),       # left side, bearings 45-180 deg: the only surfaces that fix x
        (-0.5, 1.0, -0.5, 3.0),
    ]
    ref_pts = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=600)
    cur_pts = _simulate_room_scan(0.15, 0.0, 0.0, walls, n_rays=600)
    assert 180 < len(cur_pts) < 360 and 180 < len(ref_pts) < 360

    dx, dy, _dth, ok, _stats = pl_icp_se2_map(cur_pts, ref_pts, odom_prior=(0.0, 0.0, 0.0))
    assert ok is True
    assert abs(dx - 0.15) < 0.02
    assert abs(dy) < 0.02


def _box(cx: float, cy: float, side: float) -> list:
    """Four wall segments of an axis-aligned square obstacle."""
    h = 0.5 * side
    corners = [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]
    return [(*corners[i], *corners[(i + 1) % 4]) for i in range(4)]


def test_small_moving_object_does_not_drag_a_parked_robot() -> None:
    """Beside one long wall only the passer-by has x-structure; it must not be mistaken for robot motion."""
    rng = np.random.default_rng(20261222)
    corrector = KeyframeScanOdometryCorrector()
    worst = 0.0
    for k in range(80):
        walls = [(-50.0, 1.5, 50.0, 1.5), *_box(-1.0 + 0.12 * 0.2 * k, 0.8, 0.30)]
        scan = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=360, noise_std=0.01, rng=rng)
        ex, ey, _eth, _ = corrector.update(0.0, 0.0, 0.0, scan)
        worst = max(worst, math.hypot(ex, ey))
    assert corrector.update_count > 60
    assert worst < 0.10


def _final_error_after_outage(outage_scan) -> tuple:
    """Drive 0.9 m while the wheels report a 0.45 rad spin that never happened during an 8-scan LiDAR outage."""
    walls = _l_room_walls()
    rng = np.random.default_rng(20261222)
    corrector = KeyframeScanOdometryCorrector()
    tx = ox = oy = oth = 0.0
    for k in range(45):
        tx += 0.02
        outage = 15 <= k < 23
        oth += 0.45 / 8.0 if outage else 0.0
        ox += 0.02 * math.cos(oth)
        oy += 0.02 * math.sin(oth)
        scan = _simulate_room_scan(tx, 0.0, 0.0, walls, n_rays=360, noise_std=0.01, rng=rng)
        ex, ey, eth, _ = corrector.update(ox, oy, oth, outage_scan(k, scan, rng) if outage else scan)
    return math.hypot(ex - tx, ey), abs(eth)


def test_rejected_scans_do_not_freeze_wheel_slip_into_the_keyframe() -> None:
    """Garbage scans must not turn a dead-reckoned pose into the reference for every later scan."""
    def garbage(k: int, _scan: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        a = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        r = 0.5 + 0.4 * np.sin(3.0 * a + k) + rng.normal(0.0, 0.05, 360)
        return np.column_stack((r * np.cos(a), r * np.sin(a))).astype(np.float32)

    pos_err, yaw_err = _final_error_after_outage(garbage)
    assert pos_err < 0.05
    assert yaw_err < 0.05


def test_sparse_scans_do_not_freeze_wheel_slip_into_the_keyframe() -> None:
    """Scans too thin to estimate surface normals carry no evidence and must not move the reference."""
    pos_err, yaw_err = _final_error_after_outage(lambda _k, scan, _rng: scan[::9])
    assert pos_err < 0.05
    assert yaw_err < 0.05


def test_scan_without_surface_normals_is_never_a_keyframe() -> None:
    """A sparse first scan cannot be matched against, so the first usable scan must become the reference."""
    walls = _l_room_walls()
    corrector = KeyframeScanOdometryCorrector()
    scan = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=360)
    corrector.update(0.0, 0.0, 0.0, scan[::9])
    corrector.update(0.0, 0.0, 0.0, scan)
    moved = _simulate_room_scan(0.10, 0.0, 0.0, walls, n_rays=360)
    ex, ey, _eth, updated = corrector.update(0.05, 0.0, 0.0, moved)
    assert updated is True
    assert math.hypot(ex - 0.10, ey) < 0.02


def test_reference_recovers_after_travelling_out_of_keyframe_overlap() -> None:
    """Once the wheels report more than 0.65 m without a match, the corrector must re-anchor and track again."""
    walls = _l_room_walls()
    corrector = KeyframeScanOdometryCorrector()
    corrector.update(0.0, 0.0, 0.0, _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=360))
    elsewhere = _box(0.0, 0.0, 1.1)
    results = [
        corrector.update(0.10 * k, 0.0, 0.0, _simulate_room_scan(0.0, 0.0, 0.0, elsewhere, n_rays=360))[3]
        for k in range(1, 10)
    ]
    assert not any(results[:7])
    assert corrector.keyframe_count == 2


def _make_ctrl(enabled: bool, scan_offset_x_m: float) -> RecoveryController:
    """RecoveryController with just the attributes cb_scan needs, without a ROS node."""
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.NORMAL_TELEOP
    c.enable_pre_disconnect_scan_matching = enabled
    c.pre_disconnect_scan_offset_x_m = scan_offset_x_m
    c._pre_disconnect_corrector = KeyframeScanOdometryCorrector()
    c.odom_initialized = True
    c.raw_odom_x = 0.0
    c.raw_odom_y = 0.0
    c.raw_odom_theta = 0.0
    c.current_x = 0.0
    c.current_y = 0.0
    c.current_theta = 0.0
    c.corr_x = 0.0
    c.corr_y = 0.0
    c.corr_th = 0.0
    c.last_logged_x = 0.0
    c.last_logged_y = 0.0
    c.last_logged_theta = 0.0
    c.log_dist_th = 0.30
    c.log_angle_th = math.radians(25.0)
    c.waypoint_stack = collections.deque()
    c.start_pose = None
    c.start_scan_pts = None
    c.latest_scan_pts = None
    c.latest_raw_ranges = []
    c.latest_scan_pose = None
    c.latest_scan_stamp_sec = None
    c.latest_scan_spike_ratio = 0.0
    c.latest_scan_angle_min = -math.pi
    c.latest_scan_angle_increment = 2.0 * math.pi / 360.0
    c.enable_lidar_despike = False
    c.smoke_lidar_noise_prob = 0.0
    c._scan_tick_seq = 0
    c.lidar_fov = math.radians(20.0)
    c.lidar_min_dist = 0.12
    c.lidar_danger_dist = 0.25
    c.td3_clearance_dist = 0.42
    c.enable_lidar_slip_residual = False
    c._prev_slip_scan_pts = None
    c._prev_slip_scan_stamp = None
    c.actual_v = 0.0
    c.actual_w = 0.0
    c.scan_match_count = 0
    c.dynamic_tracker = None
    c.local_planner = None
    c.crossing_scheduler = None
    c.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9))
    c.get_logger = lambda: SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)
    return c


def _make_scan_msg(walls: list, tx: float, ty: float, tth: float, t_sec: float) -> SimpleNamespace:
    """LaserScan of a sensor at (tx, ty, tth)."""
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    ranges = []
    for a in angles:
        wa = tth + a
        dx, dy = math.cos(wa), math.sin(wa)
        best_t = 3.6
        for x1, y1, x2, y2 in walls:
            sx, sy = x2 - x1, y2 - y1
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-12:
                continue
            rx, ry = x1 - tx, y1 - ty
            t = (rx * sy - ry * sx) / denom
            u = (rx * dy - ry * dx) / denom
            if 0.08 <= t <= 3.5 and 0.0 <= u <= 1.0 and t < best_t:
                best_t = t
        ranges.append(best_t if best_t <= 3.5 else float("inf"))
    sec = int(t_sec)
    nsec = int(round((t_sec - sec) * 1e9))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec)),
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / 360.0,
        range_min=0.12,
        range_max=3.5,
        ranges=ranges,
    )


def test_recovery_controller_pre_disconnect_hook_respects_flag() -> None:
    """RecoveryController cb_scan must update SE(2) correction in NORMAL_TELEOP iff flag is enabled."""
    walls = _l_room_walls()
    c_off = _make_ctrl(False, 0.0)
    c_on = _make_ctrl(True, 0.0)
    points_seen = []

    class _RecordingCorrector(KeyframeScanOdometryCorrector):
        def update(self, raw_x, raw_y, raw_th, scan_pts, spike_ratio=0.0):
            points_seen.append(len(scan_pts))
            return super().update(raw_x, raw_y, raw_th, scan_pts, spike_ratio)

    c_on._pre_disconnect_corrector = _RecordingCorrector()
    tx = ty = tth = 0.0
    ox = oy = oth = 0.0

    for k in range(12):
        tx += 0.12 * math.cos(tth)
        ty += 0.12 * math.sin(tth)
        tth = math.atan2(math.sin(tth + 0.04), math.cos(tth + 0.04))
        ox += 0.095 * math.cos(oth)
        oy += 0.095 * math.sin(oth)
        oth = math.atan2(math.sin(oth + 0.01), math.cos(oth + 0.01))
        msg = _make_scan_msg(walls, tx, ty, tth, 1.0 + 0.2 * k)
        for ctrl in (c_off, c_on):
            ctrl.raw_odom_x, ctrl.raw_odom_y, ctrl.raw_odom_theta = ox, oy, oth
            cc, sc = math.cos(ctrl.corr_th), math.sin(ctrl.corr_th)
            ctrl.current_x = ctrl.corr_x + ox * cc - oy * sc
            ctrl.current_y = ctrl.corr_y + ox * sc + oy * cc
            ctrl.current_theta = math.atan2(math.sin(oth + ctrl.corr_th), math.cos(oth + ctrl.corr_th))
            ctrl.cb_scan(msg)

    assert c_off.corr_x == 0.0 and c_off.corr_y == 0.0 and c_off.corr_th == 0.0
    assert c_on.scan_match_count > 0
    err_off = math.hypot(c_off.current_x - tx, c_off.current_y - ty)
    err_on = math.hypot(c_on.current_x - tx, c_on.current_y - ty)
    assert err_on < 0.35 * err_off
    # The matcher needs every beam: at half density distant walls lose their surface normals.
    assert c_on.latest_scan_pts is not None
    assert points_seen[-1] > 1.8 * len(c_on.latest_scan_pts)


def _base_pose_error_after_half_a_turn(scan_offset_x_m: float) -> float:
    """Turn on the spot by 180 degrees with exact wheels and a LiDAR 32 mm behind base_link."""
    walls = _l_room_walls()
    ctrl = _make_ctrl(True, scan_offset_x_m)
    for k in range(19):
        th = math.radians(10.0 * k)
        ctrl.raw_odom_theta = th
        ctrl.current_x, ctrl.current_y = ctrl.corr_x, ctrl.corr_y
        ctrl.current_theta = th + ctrl.corr_th
        ctrl.cb_scan(_make_scan_msg(walls, -0.032 * math.cos(th), -0.032 * math.sin(th), th, 1.0 + 0.2 * k))
    assert ctrl.scan_match_count >= 15
    return math.hypot(ctrl.current_x, ctrl.current_y)


def test_turning_on_the_spot_does_not_move_the_corrected_base_pose() -> None:
    """Matched in the sensor frame, half a turn moves base_link by twice the lever arm; in its own frame it stays."""
    assert _base_pose_error_after_half_a_turn(0.0) == pytest.approx(0.064, abs=0.005)
    assert _base_pose_error_after_half_a_turn(-0.032) < 0.005


@pytest.mark.parametrize("option, expected", [(None, -0.032), ("pre_disconnect_scan_offset_x_m:=-0.05", -0.05)])
def test_scan_offset_parameter(option: str | None, expected: float) -> None:
    """The offset defaults to the LiDAR position of the TurtleBot3 Burger; the matching itself stays opt-in."""
    rclpy.init(args=["--ros-args", "-p", option] if option else None)
    try:
        node = RecoveryController()
        assert node.pre_disconnect_scan_offset_x_m == expected
        assert node.enable_pre_disconnect_scan_matching is False
        assert node.enable_return_keyframe_scan_matching is False
        assert node.apply_lidar_offset_to_return_pipeline is False
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_sync_external_correction_updates_keyframe_est_without_snapback() -> None:
    """External waypoint ICP updates must shift the active keyframe estimate so the next scan does not snap back."""
    walls = _l_room_walls()
    corrector = KeyframeScanOdometryCorrector()
    scan = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=360)
    corrector.update(0.0, 0.0, 0.0, scan)
    corrector.sync_external_correction(0.25, -0.10, 0.05)
    ex, ey, eth, updated = corrector.update(0.0, 0.0, 0.0, scan)
    assert updated is True
    assert math.hypot(ex - 0.25, ey - (-0.10)) < 0.02
    assert abs(eth - 0.05) < 0.02


@pytest.mark.parametrize("slip", [(0.0, 0.0, 0.15), (0.20, 0.0, 0.0), (0.12, -0.08, -0.12)])
@pytest.mark.parametrize("change", [(0.0, 0.0, 0.0), (0.06, -0.04, 0.05)])
def test_sync_external_correction_keeps_slip_already_corrected_since_the_keyframe(
    slip: tuple[float, float, float], change: tuple[float, float, float]
) -> None:
    """Wheels slip on a parked robot and the scans correct it; an external update then moves the pose by its own change.

    `change` is a world-frame rigid motion (x, y, yaw) on top of the correction. Rebuilding the keyframe pose from the
    raw odometry put the whole slip back into the pose (#112).
    """
    walls = _l_room_walls()
    scan = _simulate_room_scan(0.0, 0.0, 0.0, walls, n_rays=360)
    corrector = KeyframeScanOdometryCorrector()
    corrector.update(0.0, 0.0, 0.0, scan)
    for k in range(1, 5):       # below the keyframe thresholds: the first scan stays the keyframe
        ex, ey, eth, updated = corrector.update(k / 4 * slip[0], k / 4 * slip[1], k / 4 * slip[2], scan)
        assert updated is True
    assert corrector.keyframe_count == 1
    assert math.hypot(ex, ey) < 0.02 and abs(eth) < 0.01

    c, s = math.cos(change[2]), math.sin(change[2])
    corrector.sync_external_correction(
        change[0] + c * corrector.corr_x - s * corrector.corr_y,
        change[1] + s * corrector.corr_x + c * corrector.corr_y,
        corrector.corr_th + change[2],
    )
    want = (change[0] + c * ex - s * ey, change[1] + s * ex + c * ey, eth + change[2])
    for got in (corrector.apply_correction(*slip), corrector.update(*slip, scan)):
        assert math.hypot(got[0] - want[0], got[1] - want[1]) < 0.015
        assert abs(got[2] - want[2]) < 0.01


def test_return_phase_keyframe_scan_matching_blocks_in_place_wheel_spin_drift() -> None:
    """During BACKTRACKING_HYBRID, wheel spin without body rotation must not drift heading when return PL-ICP is on."""
    walls = _l_room_walls()
    ctrl = _make_ctrl(True, -0.032)
    ctrl.enable_return_keyframe_scan_matching = True
    ctrl.state = SystemState.BACKTRACKING_HYBRID
    # Robot stays physically at (0, 0, 0) while wheels report a bogus 1.5 rad spin (N056 failure mechanism)
    for k in range(16):
        bogus_th = 0.10 * k
        ctrl.raw_odom_x, ctrl.raw_odom_y, ctrl.raw_odom_theta = 0.0, 0.0, bogus_th
        ctrl.current_x, ctrl.current_y = ctrl.corr_x, ctrl.corr_y
        ctrl.current_theta = math.atan2(math.sin(bogus_th + ctrl.corr_th), math.cos(bogus_th + ctrl.corr_th))
        ctrl.cb_scan(_make_scan_msg(walls, -0.032, 0.0, 0.0, 1.0 + 0.2 * k))
    assert ctrl.scan_match_count >= 12
    assert abs(ctrl.current_theta) < 0.05
    assert math.hypot(ctrl.current_x, ctrl.current_y) < 0.03


def test_apply_lidar_offset_to_return_pipeline_keeps_sensor_fallback_unshifted() -> None:
    """Shifting latest_scan_pts to base_link must not double-shift the sensor-frame fallback used by the CBF."""
    walls = _l_room_walls()
    ctrl_raw = _make_ctrl(False, -0.032)
    ctrl_raw.apply_lidar_offset_to_return_pipeline = False
    ctrl_base = _make_ctrl(False, -0.032)
    ctrl_base.apply_lidar_offset_to_return_pipeline = True
    msg = _make_scan_msg(walls, 0.0, 0.0, 0.0, 1.0)
    ctrl_raw.cb_scan(msg)
    ctrl_base.cb_scan(msg)
    assert ctrl_raw.latest_scan_pts is not None and ctrl_base.latest_scan_pts is not None
    assert ctrl_base._latest_scan_pts_sensor is not None
    dx = ctrl_base.latest_scan_pts[:, 0] - ctrl_raw.latest_scan_pts[:, 0]
    dy = ctrl_base.latest_scan_pts[:, 1] - ctrl_raw.latest_scan_pts[:, 1]
    assert np.allclose(dx, -0.032, atol=1e-5)
    assert np.allclose(dy, 0.0, atol=1e-6)
    assert np.allclose(ctrl_base._latest_scan_pts_sensor, ctrl_raw.latest_scan_pts, atol=1e-6)


@pytest.mark.parametrize("unusable", ["no returns", "bad angles"])
def test_unusable_scan_discards_the_sensor_frame_points(unusable: str) -> None:
    """The sensor-frame copy of the scan points must not outlive latest_scan_pts (#112)."""
    ctrl = _make_ctrl(False, -0.032)
    ctrl.cb_scan(_make_scan_msg(_l_room_walls(), 0.0, 0.0, 0.0, 1.0))
    assert ctrl.latest_scan_pts is not None and ctrl._latest_scan_pts_sensor is not None
    msg = _make_scan_msg(_l_room_walls(), 0.0, 0.0, 0.0, 1.2)
    if unusable == "no returns":
        msg.ranges = [float("inf")] * len(msg.ranges)
    else:
        msg.angle_increment = float("nan")
    ctrl.cb_scan(msg)
    assert ctrl.latest_scan_pts is None
    assert ctrl._latest_scan_pts_sensor is None


def test_reset_leaves_no_old_scan_for_the_cbf_with_default_options() -> None:
    """After an episode reset and before the next scan, a wall seen earlier must not steer the robot (#112)."""
    rclpy.init(args=["--ros-args", "-p", "enable_cbf_safety_shield:=true", "-p", "recovery_strategy:=proposed"])
    try:
        node = RecoveryController()
        assert node.apply_lidar_offset_to_return_pipeline is False
        assert node.enable_return_keyframe_scan_matching is False
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        node.cb_odometry(odom)
        node.cb_scan(_make_scan_msg([(0.16, -1.0, 0.16, 1.0)], 0.0, 0.0, 0.0, 1.0))
        assert node._apply_cbf_safety_shield(0.2, 0.0, now_sec=1.02)[0] < 0.0     # the wall pushes the robot back
        node.cb_reset_episode(Bool(data=True))
        node.cb_odometry(odom)      # the reset waits for fresh odometry; no scan has arrived yet
        v, w = node._apply_cbf_safety_shield(0.2, 0.0, now_sec=1.10)
        assert v > 0.0 and w == 0.0     # forward, below 0.2 only by the shield's acceleration limit
        node.destroy_node()
    finally:
        rclpy.shutdown()
