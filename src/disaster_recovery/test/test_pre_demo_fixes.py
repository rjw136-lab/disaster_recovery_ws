#!/usr/bin/env python3
"""Focused unit tests for minimal pre-demo fixes in local_grid_planner.py, recovery_controller.py,
and cbf_safety_shield.py."""

import collections
import math
from pathlib import Path
import runpy
import sys
import types
from typing import Any, List
import numpy as np
import pytest

from disaster_recovery.cbf_safety_shield import DiscreteSoftCBFShield
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_controller import (
    SCAN_STALE_TIMEOUT_S,
    TELEOP_DEADMAN_TIMEOUT_S,
    RecoveryController,
)
from disaster_recovery.recovery_math import normalize_angle
from disaster_recovery.recovery_types import SystemState, Waypoint


def _raycast(ox, oy, th, segments, n_rays=360, max_range=3.5):
    angles = np.linspace(0.0, 2.0 * math.pi, n_rays, endpoint=False)
    wa = th + angles
    dx, dy = np.cos(wa), np.sin(wa)
    ranges = np.full(n_rays, np.inf, dtype=np.float64)
    for (x1, y1, x2, y2) in segments:
        sx, sy = x2 - x1, y2 - y1
        denom = dx * sy - dy * sx
        valid = np.abs(denom) > 1e-12
        qx, qy = x1 - ox, y1 - oy
        t = np.where(valid, (qx * sy - qy * sx) / np.where(valid, denom, 1.0), np.inf)
        u = np.where(valid, (qx * dy - qy * dx) / np.where(valid, denom, 1.0), -1.0)
        hit = valid & (t > 0.0) & (t <= max_range) & (u >= 0.0) & (u <= 1.0)
        ranges = np.where(hit & (t < ranges), t, ranges)
    return angles, ranges


def _ranges_to_pts(angles, ranges, min_r=0.12, max_r=3.5):
    eff = np.where(np.isfinite(ranges) & (ranges > 0.0) & (ranges < min_r), min_r, ranges)
    sr, sa = eff[::2], angles[::2]
    m = np.isfinite(sr) & (sr >= min_r) & (sr <= max_r)
    return (
        np.column_stack((sr[m] * np.cos(sa[m]), sr[m] * np.sin(sa[m]))).astype(np.float32)
        if np.any(m)
        else None
    )


def _make_bare_controller():
    ctrl = object.__new__(RecoveryController)
    ctrl.state = SystemState.NORMAL_TELEOP
    ctrl.log_dist_th = 0.30
    ctrl.log_angle_th = math.radians(25.0)
    ctrl.corr_x = 0.0
    ctrl.corr_y = 0.0
    ctrl.corr_th = 0.0
    ctrl.odom_initialized = False
    ctrl.waypoint_stack = collections.deque()
    ctrl.last_logged_x = 0.0
    ctrl.last_logged_y = 0.0
    ctrl.last_logged_theta = 0.0
    ctrl.start_pose = None
    ctrl.start_scan_pts = None
    ctrl.latest_scan_pts = None
    ctrl.latest_raw_ranges = []
    ctrl.latest_scan_angle_min = 0.0
    ctrl.latest_scan_angle_increment = None
    ctrl.local_planner = ProposedRecoveryPlanner()

    class _DummyLogger:
        def info(self, *a, **k):
            pass

        def warn(self, *a, **k):
            pass

    ctrl.get_logger = lambda: _DummyLogger()
    return ctrl


def _odom_msg(x, y, yaw):
    msg = types.SimpleNamespace()
    msg.pose = types.SimpleNamespace(
        pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=float(x), y=float(y)),
            orientation=types.SimpleNamespace(
                x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
            ),
        )
    )
    msg.twist = types.SimpleNamespace(
        twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(x=0.0),
            angular=types.SimpleNamespace(z=0.0),
        )
    )
    return msg


def test_rotate_align_pi_latch_prevents_sign_chatter():
    """Heading jitter crossing +/-pi during ROTATE_ALIGN must keep a consistent turn direction."""
    planner = ProposedRecoveryPlanner()
    signs = []
    for rth in (0.01, -0.01, 0.02, -0.02, 0.005, -0.005):
        tag, v_cmd, w_cmd, _ = planner._step_track_subgoal(
            rx=0.0, ry=0.0, rth=rth,
            v_max=0.12, w_max=0.45,
            front_min=0.50, left_min=0.35, right_min=0.35, rear_min=1.50,
            sub_x=-1.0, sub_y=0.0,
        )
        assert tag == "ROTATE_ALIGN"
        assert v_cmd == 0.0
        signs.append(1 if w_cmd > 0 else -1)
    assert len(set(signs)) == 1, f"Turn direction flipped near +/-pi: {signs}"


def test_deadend_reverse_then_turn_in_widening_corridor():
    """In a 0.34 m dead-end opening to a 1.20 m room behind, robot reverses out first then turns cleanly."""
    segments = [
        (0.18, -0.17, 0.18, 0.17),
        (-0.40, 0.17, 0.18, 0.17),
        (-0.40, -0.17, 0.18, -0.17),
        (-0.40, 0.17, -0.40, 0.60),
        (-0.40, -0.17, -0.40, -0.60),
        (-2.00, 0.60, -0.40, 0.60),
        (-2.00, -0.60, -0.40, -0.60),
    ]
    dt = 0.10
    planner = ProposedRecoveryPlanner(unstuck_window_sec=2.8)
    shield = DiscreteSoftCBFShield(v_min=-0.10, v_max=0.12, w_max=0.45, dt_default=dt)

    rx, ry, rth = 0.0, 0.0, 0.0
    start_pose = Waypoint(-1.5, 0.0, math.pi)
    wp_stack = collections.deque([start_pose, Waypoint(-1.0, 0.0, 0.0), Waypoint(-0.5, 0.0, 0.0)])
    saw_reverse = False
    saw_turn = False
    last_v, last_w = 0.0, 0.0
    prev_cbf: Any = None

    for k in range(120):
        now_sec = k * dt
        ang, rng = _raycast(rx - 0.032 * math.cos(rth), ry - 0.032 * math.sin(rth), rth, segments)
        tag, vn, wn, _ = planner.step(
            rx=rx, ry=ry, rth=rth, waypoint_stack=wp_stack, start_pose=start_pose,
            scan_pts=_ranges_to_pts(ang, rng), v_max=0.12, w_max=0.45, now_sec=now_sec,
            wp_reach_radius=0.08, docking_dist_th=0.50, raw_ranges=rng,
            cbf_intervened=bool(prev_cbf.intervened) if prev_cbf else False,
            cbf_max_slack=float(prev_cbf.max_slack) if prev_cbf else 0.0,
            cbf_singularity=float(prev_cbf.lateral_singularity) if prev_cbf else 0.0,
            applied_v=last_v, applied_w=last_w,
        )
        res = shield.filter(
            v_nom=vn, w_nom=wn, rx=rx, ry=ry, rth=rth, dt=dt, scan_ranges=rng,
            angle_min=0.0, angle_increment=2.0 * math.pi / len(rng), lifo_waypoints=wp_stack, now_sec=now_sec,
        )
        prev_cbf = res
        last_v, last_w = res.v, res.w
        if last_v < -0.05:
            saw_reverse = True
        if saw_reverse and tag == "ROTATE_ALIGN" and abs(last_w) > 0.20:
            saw_turn = True
        rx += last_v * math.cos(rth) * dt
        ry += last_v * math.sin(rth) * dt
        rth = normalize_angle(rth + last_w * dt)

    assert saw_reverse, "Robot failed to reverse out of narrow dead-end"
    assert saw_turn, "Robot failed to transition to ROTATE_ALIGN after clearing narrow pinch"
    assert rx < -0.45, f"Robot did not exit dead-end: rx={rx:.3f}"


def test_escape_escalation_does_not_drive_forward_into_narrow_deadend():
    """Escalation level >= 1 must not command forward +0.06 m/s into a narrow pinch when rear is clear."""
    planner = ProposedRecoveryPlanner()
    planner._escape_start = 0.0
    planner._escape_until = 5.0
    planner._escape_reverse_dur = 1.8
    planner._escape_escalation_level = 1
    planner._escape_stall_since = 2.0
    planner._escape_stall_xy = (0.0, 0.0)
    planner._escape_stall_th = 0.0
    wp_stack = collections.deque([Waypoint(-1.0, 0.0, 0.0)])

    tag, v_esc, _w_esc, _ = planner._step_escape(
        rx=0.0, ry=0.0, rth=0.0, waypoint_stack=wp_stack,
        v_max=0.12, w_max=0.45, now_sec=2.1,
        applied_v=0.0, applied_w=0.0,
        front_min=0.30, rear_min=1.50, eff_left=0.16, eff_right=0.16, side_min=0.16,
    )
    assert tag == "ESCAPE"
    assert v_esc <= 0.0, f"Escalation level 1 drove forward ({v_esc}) into narrow dead-end with clear rear"


def test_cb_odometry_suppresses_inplace_rotation_duplicates():
    """360-degree pure in-place rotation must not append duplicate co-located waypoints."""
    ctrl = _make_bare_controller()
    ctrl.cb_odometry(_odom_msg(0.0, 0.0, 0.0))
    ctrl.cb_odometry(_odom_msg(0.4, 0.0, 0.0))
    assert len(ctrl.waypoint_stack) == 2

    for deg in range(10, 370, 10):
        ctrl.cb_odometry(_odom_msg(0.4, 0.0, math.radians(deg)))

    assert len(ctrl.waypoint_stack) == 2, f"Expected 2 WPs after in-place 360 spin, got {len(ctrl.waypoint_stack)}"
    assert ctrl.waypoint_stack[0].x == 0.0 and ctrl.waypoint_stack[0].y == 0.0


def test_cb_odometry_loop_closure_prunes_open_loop_and_preserves_start_pose():
    """Returning near an earlier open-space waypoint prunes the loop while preserving waypoint_stack[0]."""
    ctrl = _make_bare_controller()
    ctrl.local_planner.grid.update_scan(0.0, 0.0, 0.0, None)
    ctrl.local_planner.grid.observed_free.fill(1.0)
    poses = [
        (0.0, 0.0, 0.0),
        (0.4, 0.0, 0.0),
        (0.8, 0.0, 0.0),
        (0.8, 0.4, math.pi / 2),
        (0.4, 0.4, math.pi),
        (0.1, 0.4, math.pi),
        (0.1, 0.05, -math.pi / 2),
    ]
    for x, y, th in poses:
        ctrl.cb_odometry(_odom_msg(x, y, th))

    assert len(ctrl.waypoint_stack) == 1, f"Loop should prune back to start_pose, got len={len(ctrl.waypoint_stack)}"
    assert ctrl.waypoint_stack[0] is ctrl.start_pose


def test_cb_odometry_loop_closure_blocked_across_wall():
    """Record-time loop-closure must NOT prune across an occupied wall cell."""
    ctrl = _make_bare_controller()
    ctrl.local_planner.grid.update_scan(0.0, 0.0, 0.0, None)
    for wx in np.linspace(-0.2, 0.2, 20):
        ix, iy = ctrl.local_planner.grid.world_to_grid(float(wx), 0.15)
        if ctrl.local_planner.grid.in_bounds(ix, iy):
            ctrl.local_planner.grid.occ[ix, iy] = 1.0

    poses = [
        (0.0, 0.0, 0.0),
        (0.4, 0.0, 0.0),
        (0.8, 0.0, 0.0),
        (0.8, 0.3, math.pi / 2),
        (0.4, 0.3, math.pi),
        (0.0, 0.3, math.pi),
    ]
    for x, y, th in poses:
        ctrl.cb_odometry(_odom_msg(x, y, th))

    assert len(ctrl.waypoint_stack) == 6, f"Wall guard failed; stack pruned to {len(ctrl.waypoint_stack)}"


def test_deadend_asymmetric_offset_centers_instead_of_crashing():
    """In a 0.34 m corridor starting off-center (ry=-0.025, rth=+0.05), reverse centering moves toward centerline."""
    segments = [
        (0.18, -0.17, 0.18, 0.17),
        (-2.00, 0.17, 0.18, 0.17),
        (-2.00, -0.17, 0.18, -0.17),
    ]
    dt = 0.10
    planner = ProposedRecoveryPlanner(unstuck_window_sec=2.8)
    shield = DiscreteSoftCBFShield(v_min=-0.10, v_max=0.12, w_max=0.45, dt_default=dt)

    rx, ry, rth = 0.0, -0.025, 0.05
    init_abs_ry = abs(ry)
    start_pose = Waypoint(-1.5, 0.0, math.pi)
    wp_stack = collections.deque([start_pose, Waypoint(-1.0, 0.0, 0.0), Waypoint(-0.5, 0.0, 0.0)])
    last_v, last_w = 0.0, 0.0
    prev_cbf: Any = None
    max_slack_seen = 0.0

    for k in range(80):
        now_sec = k * dt
        ang, rng = _raycast(rx - 0.032 * math.cos(rth), ry - 0.032 * math.sin(rth), rth, segments)
        _tag, vn, wn, _ = planner.step(
            rx=rx, ry=ry, rth=rth, waypoint_stack=wp_stack, start_pose=start_pose,
            scan_pts=_ranges_to_pts(ang, rng), v_max=0.12, w_max=0.45, now_sec=now_sec,
            wp_reach_radius=0.08, docking_dist_th=0.50, raw_ranges=rng,
            cbf_intervened=bool(prev_cbf.intervened) if prev_cbf else False,
            cbf_max_slack=float(prev_cbf.max_slack) if prev_cbf else 0.0,
            cbf_singularity=float(prev_cbf.lateral_singularity) if prev_cbf else 0.0,
            applied_v=last_v, applied_w=last_w,
        )
        res = shield.filter(
            v_nom=vn, w_nom=wn, rx=rx, ry=ry, rth=rth, dt=dt, scan_ranges=rng,
            angle_min=0.0, angle_increment=2.0 * math.pi / len(rng), lifo_waypoints=wp_stack, now_sec=now_sec,
        )
        prev_cbf = res
        max_slack_seen = max(max_slack_seen, res.max_slack)
        last_v, last_w = res.v, res.w
        rx += last_v * math.cos(rth) * dt
        ry += last_v * math.sin(rth) * dt
        rth = normalize_angle(rth + last_w * dt)

    assert abs(ry) < init_abs_ry, f"Robot did not center toward y=0: final ry={ry:.4f} (init={-init_abs_ry:.4f})"
    assert rx < -0.45, f"Robot did not exit dead-end: rx={rx:.3f}"
    assert max_slack_seen < 1e-4, f"CBF slack breached wall during asymmetric reverse: max_slack={max_slack_seen:.5f}"


def test_open_room_single_wall_rotates_instead_of_deadend_reverse():
    """Near a single wall (left=0.16m, right=2.0m open) with subgoal behind, robot must ROTATE_ALIGN away from wall."""
    planner = ProposedRecoveryPlanner()
    tag, v_cmd, w_cmd, _ = planner._step_track_subgoal(
        rx=0.0, ry=0.0, rth=0.0,
        v_max=0.12, w_max=0.45,
        front_min=0.50, left_min=0.16, right_min=2.00, rear_min=1.50,
        sub_x=-1.0, sub_y=0.0,
        eff_left=0.16, eff_right=2.00,
    )
    assert tag == "ROTATE_ALIGN", f"Expected ROTATE_ALIGN near single wall, got {tag}"
    assert v_cmd == 0.0
    assert w_cmd < 0.0, f"Expected CW turn away from left wall (w < 0), got w={w_cmd:.3f}"


@pytest.mark.parametrize("left,right,sign", [(0.15, 0.25, 1), (0.25, 0.15, -1)])
@pytest.mark.parametrize("mode", ["escape", "astar_failed", "track_subgoal"])
def test_deadend_reverse_steering(mode, left, right, sign):
    planner = ProposedRecoveryPlanner()
    common = dict(rx=0.0, ry=0.0, rth=0.0, v_max=0.12, w_max=0.45,
                  front_min=0.16, rear_min=1.0, eff_left=left, eff_right=right)
    wp = Waypoint(-1.0, 0.0, 0.0)
    if mode == "escape":
        result = planner._step_escape(**common, waypoint_stack=[wp], now_sec=0.1,
                                      applied_v=None, applied_w=None, side_min=min(left, right))
    elif mode == "astar_failed":
        result = planner._step_astar_failed(**common, now_sec=0.1, left_min=left, right_min=right,
                                            wp_list=[wp], allow_shortcuts=False)
    else:
        result = planner._step_track_subgoal(**common, left_min=left, right_min=right,
                                             sub_x=wp.x, sub_y=wp.y)
    tag, v, w, _ = result
    assert tag == "ESCAPE"
    assert v < 0.0
    assert sign * w > 0.0


def test_inplace_rotation_preserves_top_waypoint_theta_for_icp():
    """Pure in-place 360 spin must neither grow waypoint_stack nor mutate waypoint_stack[-1].theta."""
    ctrl = _make_bare_controller()
    fake_scan = np.array([[1.0, 0.0], [0.0, 1.0]], dtype=np.float32)
    ctrl.latest_scan_pts = fake_scan
    ctrl.cb_odometry(_odom_msg(0.0, 0.0, 0.0))
    ctrl.cb_odometry(_odom_msg(0.4, 0.0, 0.0))
    assert len(ctrl.waypoint_stack) == 2
    assert ctrl.waypoint_stack[-1].theta == pytest.approx(0.0, abs=1e-6)
    assert ctrl.waypoint_stack[-1].scan_pts is fake_scan

    for deg in range(15, 375, 15):
        ctrl.cb_odometry(_odom_msg(0.4, 0.0, math.radians(deg)))
        assert ctrl.waypoint_stack[-1].theta == pytest.approx(0.0, abs=1e-6)
        assert ctrl.waypoint_stack[-1].scan_pts is fake_scan

    assert len(ctrl.waypoint_stack) == 2
    assert ctrl.waypoint_stack[-1].theta == pytest.approx(0.0, abs=1e-6)


def test_record_los_clear_fails_closed_without_sensor_and_blocks_thin_wall():
    """_is_record_los_clear must fail-closed with no sensor/grid evidence and reject a thin wall 0.03m ahead of WP."""
    ctrl = _make_bare_controller()
    ctrl.current_x = 0.0
    ctrl.current_y = 0.0
    ctrl.current_theta = 0.0
    ctrl.latest_scan_pts = None
    ctrl.local_planner.grid.reset()  # initialized == False

    # 1. No grid and no scan -> fail-closed (False)
    assert ctrl._is_record_los_clear(0.25, 0.0) is False

    # 2. Scan with thin wall at x = 0.22 m (0.03 m in front of candidate WP at x = 0.25 m) -> False
    ctrl.latest_scan_pts = np.array([[0.22, 0.0], [0.22, 0.01], [0.22, -0.01]], dtype=np.float32)
    assert ctrl._is_record_los_clear(0.25, 0.0) is False

    # 3. Scan with no return in cone and uninitialized grid and no raw_ranges -> fail-closed (False)
    ctrl.latest_scan_pts = np.array([[0.0, 1.0], [0.0, -1.0]], dtype=np.float32)
    ctrl.latest_raw_ranges = []
    assert ctrl._is_record_los_clear(0.25, 0.0) is False


@pytest.mark.parametrize("pose,yaw,clear", [
    ((0.151, 0.0), 0.0, False),
    ((0.15, 0.0), 0.0, True),
    ((0.0, 0.0, -0.251), 0.0, False),
    ((0.0, 0.0, 0.25), 0.0, True),
    ((0.0, 0.0, math.pi - 0.05), -math.pi + 0.05, True),
])
def test_record_los_scan_pose_without_grid(pose, yaw, clear):
    ctrl = _make_bare_controller()
    ctrl.current_x = ctrl.current_y = 0.0
    ctrl.current_theta = yaw
    ctrl.latest_scan_pose = pose
    ctrl.latest_scan_pts = np.array([[1.0, 0.0]])
    assert ctrl._is_record_los_clear(0.25 * math.cos(yaw), 0.25 * math.sin(yaw)) is clear


@pytest.mark.parametrize("ranges,clear", [
    (None, False), ([], False), ([np.inf, 1.0], True),
    ([0.15, np.inf], False), ([np.nan, np.inf], False),
])
def test_record_los_raw_array_without_grid(ranges, clear):
    ctrl = _make_bare_controller()
    ctrl.current_x = ctrl.current_y = ctrl.current_theta = 0.0
    ctrl.latest_scan_pts = np.array([[0.0, 1.0]])
    ctrl.latest_raw_ranges = np.asarray(ranges) if ranges is not None else None
    assert ctrl._is_record_los_clear(0.25, 0.0) is clear


# ---------------------------------------------------------------------------
# Regression tests pinning the pre-demo safety fixes: H-1 /scan freshness
# watchdog, H-2 teleop dead-man, N-1 despike snapshot reset, the +/-pi
# asymmetric ROTATE_ALIGN latch, the rear-wall reverse block, and
# shield.reset() cache clearing.
# ---------------------------------------------------------------------------

_SCAN_INC = 2.0 * math.pi / 360.0
_WATCHDOG_NOW_SEC = 10.0


class _FakeTime:
    def __init__(self, sec):
        self.nanoseconds = int(sec * 1e9)


def _clock_at(sec):
    return lambda: types.SimpleNamespace(now=lambda: _FakeTime(sec))


def _silent_logger():
    return types.SimpleNamespace(
        info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None
    )


def _stop_spy() -> Any:
    box = {"calls": 0}

    def _call():
        box["calls"] += 1

    spy: Any = _call
    spy.box = box
    return spy


def _make_watchdog_ctrl(stamp_sec):
    """Bare controller in BACKTRACKING_HYBRID with usable pose and finite scan angles; the planner stub
    records every step() call so a halted tick is distinguishable from a driven one."""
    c = RecoveryController.__new__(RecoveryController)
    c.recovery_strategy = "proposed"
    c.state = SystemState.BACKTRACKING_HYBRID
    c.current_x = 0.0
    c.current_y = 0.0
    c.current_theta = 0.0
    c.latest_scan_angle_min = 0.0
    c.latest_scan_angle_increment = _SCAN_INC
    c.latest_raw_ranges = [2.0] * 360
    c.latest_scan_pts = None
    c.latest_scan_stamp_sec = stamp_sec
    c.latest_scan_spike_ratio = 0.0
    c.latest_dynamic_tracks = []
    c.latest_dynamic_ch3 = None
    c.latest_cbf_result = None
    c.dynamic_tracker = None
    c.context_rl_policy = None
    c.crossing_scheduler = None
    c.enable_semantic_astar_cost = False
    c.enable_cbf_safety_shield = False
    c.cbf_shield = None
    c.min_effective_linear_vel = 0.0
    c.min_effective_angular_vel = 0.0
    c.v_max = 0.20
    c.w_max = 0.65
    c.cbf_v_min = -0.06
    c.wp_reach_radius = 0.10
    c.docking_dist_th = 0.50
    c.last_cmd_v = 0.0
    c.last_cmd_w = 0.0
    c.waypoint_stack = collections.deque([types.SimpleNamespace(x=2.0, y=0.0)])
    c.active_target_wp = c.waypoint_stack[-1]
    c.start_pose = None
    c._icp_section_ms_total = 0.0
    c._icp_section_ms_max = 0.0
    c._icp_section_count = 0
    c._icp_section_last_log = 0.0
    c._last_planner_diag_log_sec = 0.0
    c.published = []
    c.pub_cmd_vel = types.SimpleNamespace(
        publish=lambda m: c.published.append((float(m.linear.x), float(m.angular.z)))
    )
    c.get_clock = _clock_at(_WATCHDOG_NOW_SEC)
    c.get_logger = _silent_logger
    c.stop_robot = _stop_spy()
    planner_steps = {"n": 0}

    def _step(**kwargs):
        planner_steps["n"] += 1
        return ("NORMAL", 0.10, 0.0, (1.0, 0.0))

    c.local_planner = types.SimpleNamespace(observe=lambda *a, **k: None, step=_step)
    c._planner_steps = planner_steps
    c.perform_scan_matching_correction = lambda: None
    return c


def _make_teleop_watchdog_ctrl(nonzero, rx_sec):
    """Bare controller in NORMAL_TELEOP with the full attribute set _tick_teleop_watchdog reads when the
    dead-man does not fire, so the inert cases exercise the whole block."""
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.NORMAL_TELEOP
    c._last_teleop_nonzero = nonzero
    c._last_teleop_rx_sec = rx_sec
    c.current_x = 0.0
    c.current_y = 0.0
    c.current_theta = 0.0
    c.odom_initialized = True
    c.latest_raw_ranges = []
    c.latest_scan_pts = None
    c.recovery_strategy = "baseline"
    c.enable_teleop_rl_warmup = False
    c.dynamic_tracker = None
    c.local_planner = None
    c.heartbeat_timeout = 3.0
    c.current_gas_level = 0.0
    c.gas_threshold = 0.40
    c.last_gas_time = None
    c.gas_stale_timeout = 2.0
    c.gas_stale_triggers = False
    c.get_clock = _clock_at(_WATCHDOG_NOW_SEC)
    c.get_logger = _silent_logger
    c.stop_robot = _stop_spy()
    return c


def test_scan_stale_proposed_path_halts_on_frozen_scan_and_drives_on_fresh():
    """H-1: a /scan older than SCAN_STALE_TIMEOUT_S halts backtracking; a fresh scan still drives."""
    c = _make_watchdog_ctrl(_WATCHDOG_NOW_SEC - (SCAN_STALE_TIMEOUT_S + 0.1))
    result = c._tick_proposed_recovery(_FakeTime(_WATCHDOG_NOW_SEC))
    assert result is True
    assert c.stop_robot.box["calls"] == 1
    assert c.published == []
    assert c._planner_steps["n"] == 0

    c = _make_watchdog_ctrl(_WATCHDOG_NOW_SEC)
    result = c._tick_proposed_recovery(_FakeTime(_WATCHDOG_NOW_SEC))
    assert result is True
    assert c.stop_robot.box["calls"] == 0
    assert len(c.published) == 1
    assert c._planner_steps["n"] == 1


def test_no_scan_ever_halts_the_return_until_the_first_scan():
    """A LiDAR that never sent a scan must not let the robot return blind, on either path (#119)."""
    c = _make_watchdog_ctrl(None)
    assert c._tick_proposed_recovery(_FakeTime(_WATCHDOG_NOW_SEC)) is True
    assert c._tick_method_a_input_guard() is True
    assert c.stop_robot.box["calls"] == 2
    assert c.published == []
    assert c._planner_steps["n"] == 0

    c.latest_scan_stamp_sec = _WATCHDOG_NOW_SEC
    assert c._tick_method_a_input_guard() is False
    assert c._tick_proposed_recovery(_FakeTime(_WATCHDOG_NOW_SEC)) is True
    assert c._planner_steps["n"] == 1


def test_scan_stale_inert_on_nonfinite_stamp():
    """A NaN/Inf scan stamp must stay inert (fail-open) on the proposed path, exactly as today."""
    for stamp in (math.nan, math.inf):
        c = _make_watchdog_ctrl(stamp)
        result = c._tick_proposed_recovery(_FakeTime(_WATCHDOG_NOW_SEC))
        assert result is True, stamp
        assert c.stop_robot.box["calls"] == 0, stamp
        assert len(c.published) == 1, stamp


def test_scan_stale_method_a_guard_halts_on_frozen_scan_and_passes_fresh():
    """H-1 baseline path: same frozen-/scan halt, and ages at or below the timeout pass through."""
    c = _make_watchdog_ctrl(_WATCHDOG_NOW_SEC - (SCAN_STALE_TIMEOUT_S + 0.1))
    assert c._tick_method_a_input_guard() is True
    assert c.stop_robot.box["calls"] == 1

    for age in (0.0, SCAN_STALE_TIMEOUT_S):
        c = _make_watchdog_ctrl(_WATCHDOG_NOW_SEC - age)
        assert c._tick_method_a_input_guard() is False, age
        assert c.stop_robot.box["calls"] == 0, age

    for stamp in (math.nan, math.inf):
        c = _make_watchdog_ctrl(stamp)
        assert c._tick_method_a_input_guard() is False, stamp
        assert c.stop_robot.box["calls"] == 0, stamp


def test_wasd_cruise_refreshes_remote_command_until_link_loss(monkeypatch):
    # Replace the ROS transport only. Exercise both endpoints and the real watchdog.
    def twist():
        return types.SimpleNamespace(linear=types.SimpleNamespace(x=0.0), angular=types.SimpleNamespace(z=0.0))

    for name, module in {
        "rclpy": types.ModuleType("rclpy"),
        "rclpy.node": types.SimpleNamespace(Node=object),
        "geometry_msgs.msg": types.SimpleNamespace(Twist=twist),
        "std_msgs.msg": types.SimpleNamespace(Header=types.SimpleNamespace),
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    script = Path(__file__).resolve().parents[3] / "scripts" / "host" / "wasd_teleop.py"
    cls = runpy.run_path(str(script))["WASDTeleopNode"]
    node = cls.__new__(cls)
    ctrl = _make_teleop_watchdog_ctrl(nonzero=False, rx_sec=None)
    forwarded: List[Any] = []
    direct: List[Any] = []
    ctrl.pub_cmd_vel = types.SimpleNamespace(publish=forwarded.append)
    node.pub_remote = types.SimpleNamespace(publish=ctrl.cb_remote_teleop)
    node.pub_direct = types.SimpleNamespace(publish=direct.append)
    node.pub_heartbeat = types.SimpleNamespace(publish=lambda hdr: None)
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))
    node.cruise = node.heartbeat_active = True
    node.hb_seq = 0
    ctrl.get_clock = _clock_at(0.0)
    node.set_vel(0.14, -0.2, "cruise")
    for tick in range(1, 21):
        now = tick / 10
        ctrl.get_clock = _clock_at(now)
        node._on_heartbeat_tick()
        assert not ctrl._tick_teleop_watchdog(_FakeTime(now), 0.0)
    assert (forwarded[-1].linear.x, forwarded[-1].angular.z) == (0.14, -0.2)
    assert len(direct) == 1  # Periodic refreshes go through the controller's arbitration.

    for cruise, link_active in [(False, True), (True, False)]:
        node.cruise, node.heartbeat_active = cruise, link_active
        count = len(forwarded)
        node._on_heartbeat_tick()
        assert len(forwarded) == count
    node.cruise = node.heartbeat_active = True

    # Dropping remote commands must halt even while heartbeat continues.
    node.pub_remote = types.SimpleNamespace(publish=lambda msg: None)
    node._on_heartbeat_tick()
    assert ctrl._tick_teleop_watchdog(_FakeTime(3.01), 0.0)
    assert ctrl.stop_robot.box["calls"] == 1


def test_teleop_deadman_halts_after_nonzero_command_goes_silent():
    """H-2: a non-zero teleop that stops arriving for > TELEOP_DEADMAN_TIMEOUT_S halts and re-arms."""
    c = _make_teleop_watchdog_ctrl(
        nonzero=True, rx_sec=_WATCHDOG_NOW_SEC - (TELEOP_DEADMAN_TIMEOUT_S + 0.1)
    )
    result = c._tick_teleop_watchdog(_FakeTime(_WATCHDOG_NOW_SEC), 0.0)
    assert result is True
    assert c.stop_robot.box["calls"] == 1
    assert c._last_teleop_nonzero is False


def test_teleop_deadman_inert_without_arm_or_timestamp():
    """Dead-man stays inert at/below the timeout, without a received timestamp, and on zero-command history."""
    for age in (0.0, TELEOP_DEADMAN_TIMEOUT_S):
        c = _make_teleop_watchdog_ctrl(nonzero=True, rx_sec=_WATCHDOG_NOW_SEC - age)
        assert c._tick_teleop_watchdog(_FakeTime(_WATCHDOG_NOW_SEC), 0.0) is False, age
        assert c.stop_robot.box["calls"] == 0, age

    c = _make_teleop_watchdog_ctrl(nonzero=True, rx_sec=None)
    assert c._tick_teleop_watchdog(_FakeTime(_WATCHDOG_NOW_SEC), 0.0) is False
    assert c.stop_robot.box["calls"] == 0

    c = _make_teleop_watchdog_ctrl(nonzero=False, rx_sec=_WATCHDOG_NOW_SEC - 10.0)
    assert c._tick_teleop_watchdog(_FakeTime(_WATCHDOG_NOW_SEC), 0.0) is False
    assert c.stop_robot.box["calls"] == 0


def test_reset_trial_runtime_state_clears_despike_snapshot_and_teleop_tracking():
    """N-1: episode reset must drop the despike temporal snapshot and the teleop dead-man tracking."""
    c = RecoveryController.__new__(RecoveryController)
    c._prev_despike_scan = (np.array([1.0, 2.0]), 1.0)
    c._last_teleop_rx_sec = 5.0
    c._last_teleop_nonzero = True
    c.latest_scan_stamp_sec = 99.0
    c.context_rl_policy = None
    c.dynamic_tracker = None
    c.cbf_shield = None

    c._reset_trial_runtime_state(
        clear_stack=False, clear_sensors=False, reset_corr=False, await_fresh_odom=False
    )

    assert c._prev_despike_scan is None
    assert c._last_teleop_rx_sec is None
    assert c._last_teleop_nonzero is False
    assert c.latest_scan_stamp_sec is None


def test_rotate_align_asymmetric_latch_turns_toward_wider_side():
    """Mirror of the single-wall test: gap on the left (2.0 m), wall on the right (0.16 m) must latch CCW."""
    planner = ProposedRecoveryPlanner()
    tag, v_cmd, w_cmd, _ = planner._step_track_subgoal(
        rx=0.0, ry=0.0, rth=0.0,
        v_max=0.12, w_max=0.45,
        front_min=0.50, left_min=2.00, right_min=0.16, rear_min=1.50,
        sub_x=-1.0, sub_y=0.0,
        eff_left=2.00, eff_right=0.16,
    )
    assert tag == "ROTATE_ALIGN", f"Expected ROTATE_ALIGN near single wall, got {tag}"
    assert v_cmd == 0.0
    assert w_cmd > 0.0, f"Expected CCW turn toward the wider left gap (w > 0), got w={w_cmd:.3f}"


def test_rotate_align_asymmetric_latch_is_noise_immune_near_pi():
    """Heading jitter crossing +/-pi must not flip the clearance-based latch direction (left=2.0, right=0.16)."""
    planner = ProposedRecoveryPlanner()
    signs = []
    for rth in (0.01, -0.01, 0.02, -0.02, 0.005, -0.005):
        tag, v_cmd, w_cmd, _ = planner._step_track_subgoal(
            rx=0.0, ry=0.0, rth=rth,
            v_max=0.12, w_max=0.45,
            front_min=0.50, left_min=2.00, right_min=0.16, rear_min=1.50,
            sub_x=-1.0, sub_y=0.0,
            eff_left=2.00, eff_right=0.16,
        )
        assert tag == "ROTATE_ALIGN"
        assert v_cmd == 0.0
        signs.append(1 if w_cmd > 0 else -1)
    assert set(signs) == {1}, f"Latch direction flipped or wrong near +/-pi with asymmetric gap: {signs}"


def test_shield_blocks_reverse_into_wall_0p15m_behind():
    """A wall 0.15 m directly behind must block a nominal reverse command outright (rear reverse block)."""
    segments = [(-0.15, -0.60, -0.15, 0.60)]
    shield = DiscreteSoftCBFShield(v_min=-0.10, v_max=0.12, w_max=0.45, dt_default=0.10)
    ang, rng = _raycast(-0.032, 0.0, 0.0, segments)
    res = shield.filter(
        v_nom=-0.10, w_nom=0.0, rx=0.0, ry=0.0, rth=0.0, dt=0.10, scan_ranges=rng,
        angle_min=0.0, angle_increment=2.0 * math.pi / len(rng),
        lifo_waypoints=collections.deque(), now_sec=0.0,
    )
    assert shield._last_rear_min_m < shield.rear_reverse_block_m, (
        f"Rear block not armed: rear_min={shield._last_rear_min_m:.4f} "
        f">= block={shield.rear_reverse_block_m}"
    )
    assert res.v >= 0.0, f"Reverse leaked into a wall 0.15 m behind: v={res.v:.4f}"
    assert res.intervened


def test_shield_reset_clears_qp_cache_and_episode_stats():
    """After one solved filter() tick, reset() must drop the cached QP rows/bounds and episode counters."""
    shield = DiscreteSoftCBFShield(v_min=-0.10, v_max=0.12, w_max=0.45, dt_default=0.10)
    ang, rng = _raycast(-0.032, 0.0, 0.0, [(0.40, -0.60, 0.40, 0.60)])
    shield.filter(
        v_nom=0.10, w_nom=0.0, rx=0.0, ry=0.0, rth=0.0, dt=0.10, scan_ranges=rng,
        angle_min=0.0, angle_increment=2.0 * math.pi / len(rng),
        lifo_waypoints=collections.deque(), now_sec=0.0,
    )
    assert shield._last_A is not None and shield._last_A.shape[0] > 0
    assert shield._last_b is not None
    assert shield._last_u_lo is not None
    assert shield._last_u_hi is not None

    shield.reset()

    assert shield._last_A is None
    assert shield._last_b is None
    assert shield._last_u_lo is None
    assert shield._last_u_hi is None
    assert shield._last_rear_min_m == math.inf
    assert shield._rev_hyst_ticks == 0
    assert shield.total_steps == 0


@pytest.mark.parametrize("rub_wall", [True, False], ids=["wall-rubbing", "44cm-corridor"])
def test_teleop_breadcrumb_return(rub_wall):
    ctrl = _make_bare_controller()
    walls = [(-2.0, 0.22, 3.0, 0.22)]
    if not rub_wall:
        walls.append((-2.0, -0.22, 3.0, -0.22))

    def record(x, y, th):
        ang, rng = _raycast(x, y, th, walls)
        ctrl.latest_scan_pts = _ranges_to_pts(ang, rng)
        ctrl.latest_raw_ranges = rng
        ctrl.latest_scan_pose = (x, y, th)
        ctrl.cb_odometry(_odom_msg(x, y, th))

    for x in (0.0, 0.32, 0.64):
        record(x, 0.0, 0.0)
    if rub_wall:
        for _ in range(8):
            record(0.77, 0.10, 0.9)
            record(0.60, 0.08, -0.9)
            assert len(ctrl.waypoint_stack) == 3
    for x in (0.96, 1.28, 1.60):
        record(x, 0.0, 0.0)
    assert [wp.x for wp in ctrl.waypoint_stack] == [0.0, 0.32, 0.64, 0.96, 1.28, 1.60]

    # Replay legacy wall-side breadcrumbs as well as the newly recorded corridor.
    if rub_wall:
        ctrl.waypoint_stack.insert(4, Waypoint(0.85, 0.10, 0.0))
        ctrl.waypoint_stack.insert(4, Waypoint(0.99, 0.12, 0.0))
    planner = ctrl.local_planner
    shield = DiscreteSoftCBFShield(v_min=-0.10, v_max=0.12, w_max=0.45, dt_default=0.1)
    total_yaw_change = 0.0
    x, y, th = 1.6, 0.0, math.pi
    for k in range(200):
        ang, rng = _raycast(x, y, th, walls)
        tag, v, w, _ = planner.step(
            x, y, th, ctrl.waypoint_stack, ctrl.start_pose, _ranges_to_pts(ang, rng),
            0.12, 0.45, k * 0.1, 0.08, 0.28, raw_ranges=rng,
        )
        if tag == "ARRIVED":
            break
        cmd = shield.filter(v_nom=v, w_nom=w, rx=x, ry=y, rth=th, dt=0.1, scan_ranges=rng,
                            angle_min=0.0, angle_increment=2 * math.pi / len(rng),
                            lifo_waypoints=ctrl.waypoint_stack, now_sec=k * 0.1)
        dx = cmd.v * math.cos(th) * 0.1
        assert dx <= 1e-6
        x += dx
        y += cmd.v * math.sin(th) * 0.1
        total_yaw_change += abs(cmd.w) * 0.1
        th = normalize_angle(th + cmd.w * 0.1)
        assert abs(y) < 0.08
    assert total_yaw_change < math.pi / 2
    assert tag == "ARRIVED" and math.hypot(x, y) <= 0.28
    assert ctrl.waypoint_stack[0] is ctrl.start_pose


@pytest.mark.parametrize("wall", [True, False], ids=["thin-wall", "unobserved"])
def test_recovery_requires_visible_breadcrumb(wall):
    planner = ProposedRecoveryPlanner()
    home = Waypoint(0.24, 0.0, 0.0)
    route = [home, Waypoint(0.32, 0.1, 0.0), Waypoint(0.28, 0.0, 0.0)]
    stack = collections.deque(route)
    planner.grid.update_scan(0.0, 0.0, 0.0, None)
    if wall:
        planner.grid.observed_free.fill(1.0)
        ix, _ = planner.grid.world_to_grid(0.12, 0.0)
        planner.grid.occ[ix, :] = 1.0
    assert planner._step_prune_reached(0.0, 0.0, stack, home, 0.08, 0.3) is None
    assert list(stack) == route
    planner._step_prune_buried(0.0, 0.0, stack, 0, planner.grid.occ > 0.35)
    assert list(stack) == route


def test_cooldown_tracks_visible_clear_waypoint_past_wall_side_cluster():
    planner = ProposedRecoveryPlanner()
    grid = planner.grid
    grid.update_scan(0.0, 0.0, 0.0, None)
    grid.observed_free.fill(1.0)
    _, iy = grid.world_to_grid(0.0, 0.20)
    grid.occ[:, iy] = 1.0
    route = [Waypoint(-2.0, 0.0, 0.0), Waypoint(0.62, 0.0, 0.0), Waypoint(0.57, 0.16, 0.0)]
    assert planner._astar_candidates(0.0, 0.0, route, False, len(route))[0] == 1


def test_short_teleop_reversal_keeps_only_visible_anchor():
    ctrl = _make_bare_controller()
    for x in (0.0, 0.4):
        ctrl.cb_odometry(_odom_msg(x, 0.0, 0.0))
    for _ in range(8):
        for x in (0.72, 0.4):
            ctrl.latest_scan_pose = (x, 0.0, 0.0)
            ctrl.latest_scan_pts = np.array([[2.0, 0.0], [-2.0, 0.0]], dtype=np.float32)
            ctrl.cb_odometry(_odom_msg(x, 0.0, 0.0))
        assert [wp.x for wp in ctrl.waypoint_stack] == [0.0, 0.4]


def test_record_los_rejects_initialized_unobserved_grid():
    ctrl = _make_bare_controller()
    ctrl.current_x = ctrl.current_y = ctrl.current_theta = 0.0
    ctrl.local_planner.grid.update_scan(0.0, 0.0, 0.0, None)
    assert not ctrl._is_record_los_clear(0.04, 0.0)


def test_buried_waypoint_kept_without_observed_alternative():
    planner = ProposedRecoveryPlanner()
    route = [Waypoint(-2.0, 0.0, 0.0), Waypoint(0.5, 0.0, 0.0)]
    stack = collections.deque(route)
    planner.step(0.0, 0.0, 0.0, stack, route[0], np.array([[0.5, 0.0]], dtype=np.float32),
                 0.20, 0.65, 10.0, 0.10, 0.45)
    assert list(stack) == route
