"""TDD tests for pre-disconnect Keyframe SE(2) MAP Point-to-Line ICP localization (Commit 2)."""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np
import pytest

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


def test_recovery_controller_pre_disconnect_hook_respects_flag() -> None:
    """RecoveryController cb_scan must update SE(2) correction in NORMAL_TELEOP iff flag is enabled."""
    import collections
    from types import SimpleNamespace
    from disaster_recovery.recovery_controller import RecoveryController, SystemState

    walls = _l_room_walls()

    def _make_ctrl(enabled: bool) -> RecoveryController:
        c = RecoveryController.__new__(RecoveryController)
        c.state = SystemState.NORMAL_TELEOP
        c.enable_pre_disconnect_scan_matching = enabled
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
        c.semantic_cache = None
        c.local_planner = None
        c.crossing_scheduler = None
        c.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9))
        c.get_logger = lambda: SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)
        return c

    def _make_scan_msg(tx: float, ty: float, tth: float, t_sec: float) -> SimpleNamespace:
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

    c_off = _make_ctrl(False)
    c_on = _make_ctrl(True)
    tx = ty = tth = 0.0
    ox = oy = oth = 0.0

    for k in range(12):
        tx += 0.12 * math.cos(tth)
        ty += 0.12 * math.sin(tth)
        tth = math.atan2(math.sin(tth + 0.04), math.cos(tth + 0.04))
        ox += 0.095 * math.cos(oth)
        oy += 0.095 * math.sin(oth)
        oth = math.atan2(math.sin(oth + 0.01), math.cos(oth + 0.01))
        msg = _make_scan_msg(tx, ty, tth, 1.0 + 0.2 * k)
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

