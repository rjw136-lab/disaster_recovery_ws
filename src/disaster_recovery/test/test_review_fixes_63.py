#!/usr/bin/env python3
"""Regression tests for external review fixes #63 (P1-1, P2-1, P2-5)."""
from collections import deque
import math
import time
from types import SimpleNamespace
from typing import Any, List, Optional, Tuple

import numpy as np
import pytest

from disaster_recovery.cbf_safety_shield import DiscreteSoftCBFShield
from disaster_recovery.dynamic_tracker import DynamicObstacleTracker
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_controller import RecoveryController
from disaster_recovery.recovery_types import SystemState, Waypoint
from disaster_recovery.semantic_object_cache import SemanticObjectCache


def _open_ring_scan(radius_m: float = 3.5) -> np.ndarray:
    return np.asarray(
        [
            (radius_m * math.cos(math.radians(a)), radius_m * math.sin(math.radians(a)))
            for a in range(360)
        ],
        dtype=np.float32,
    )


# ---------------------------------------------------------------------------
# P1-1: _astar_pass_a bounds guard for world_to_grid goal_ij
# ---------------------------------------------------------------------------


def test_p1_1_no_shortcut_positive_out_of_grid_waypoint_no_crash() -> None:
    """P1-1: no-shortcut + stack top at +3.6 m must not raise IndexError in _astar_pass_a."""
    planner = ProposedRecoveryPlanner()
    planner._no_shortcut_until = 1e9
    stack = deque([
        Waypoint(2.0, 0.0, 0.0, None),
        Waypoint(1.0, 0.05, 0.0, None),
        Waypoint(3.6, 0.05, 0.0, None),
    ])
    scan = _open_ring_scan(3.5)

    status, v_cmd, w_cmd, subgoal = planner.step(
        rx=0.0,
        ry=0.0,
        rth=0.0,
        waypoint_stack=stack,
        start_pose=stack[0],
        scan_pts=scan,
        v_max=0.2,
        w_max=0.65,
        now_sec=0.5,
        wp_reach_radius=0.08,
        docking_dist_th=0.5,
        raw_ranges=[3.5] * 360,
    )

    assert isinstance(status, str) and len(status) > 0
    assert math.isfinite(v_cmd) and math.isfinite(w_cmd)
    if subgoal is not None:
        sg_ix, sg_iy = planner.grid.world_to_grid(subgoal[0], subgoal[1])
        assert planner.grid.in_bounds(sg_ix, sg_iy)


def test_p1_1_no_shortcut_negative_out_of_grid_waypoint_not_wrapped_in_pass_a() -> None:
    """P1-1: negative out-of-grid waypoint (-3.4 m -> ix=-10) must not wrap-index hard_blocked in _astar_pass_a."""
    planner = ProposedRecoveryPlanner()
    planner.grid.update_scan(0.0, 0.0, 0.0, _open_ring_scan(3.5))
    hard_blocked = np.zeros((planner.grid.n, planner.grid.n), dtype=bool)
    soft_cost = np.zeros((planner.grid.n, planner.grid.n), dtype=np.float32)

    # Waypoint(-3.4, 0.05) maps to ix=-10, iy=76 on a 150x150 grid centered at (0, 0).
    # In numpy, hard_blocked[-10, 76] silently aliases hard_blocked[140, 76].
    wp_neg = Waypoint(-3.4, 0.05, 0.0, None)
    neg_ix, neg_iy = planner.grid.world_to_grid(wp_neg.x, wp_neg.y)
    assert neg_ix < 0
    hard_blocked[neg_ix + planner.grid.n, neg_iy] = True

    start_ij = planner.grid.world_to_grid(0.0, 0.0)
    blocked_top: List[int] = []
    path, chosen_idx = planner._astar_pass_a(
        rx=0.0,
        ry=0.0,
        waypoint_list=[wp_neg],
        hard_blocked=hard_blocked,
        soft_cost=soft_cost,
        start_ij=start_ij,
        m=1,
        hard_flat=hard_blocked.ravel().tolist(),
        soft_flat=soft_cost.ravel().tolist(),
        astar_budget=10000,
        axial_core_mask=None,
        astar_hw=1.75,
        pass_a_groups=[([0], time.perf_counter() + 0.5)],
        blocked_top_candidates=blocked_top,
    )

    assert path is None and chosen_idx is None
    assert blocked_top == [], "out-of-grid negative index must be skipped before reading hard_blocked"

    # End-to-end step with no-shortcut and -3.4 m stack top keeps subgoal inside the grid.
    planner._no_shortcut_until = 1e9
    stack = deque([
        Waypoint(2.0, 0.0, 0.0, None),
        Waypoint(1.0, 0.05, 0.0, None),
        Waypoint(-3.4, 0.05, 0.0, None),
    ])
    status, v_cmd, w_cmd, subgoal = planner.step(
        rx=0.0,
        ry=0.0,
        rth=0.0,
        waypoint_stack=stack,
        start_pose=stack[0],
        scan_pts=_open_ring_scan(3.5),
        v_max=0.2,
        w_max=0.65,
        now_sec=0.5,
        wp_reach_radius=0.08,
        docking_dist_th=0.5,
        raw_ranges=[3.5] * 360,
    )
    assert isinstance(status, str) and len(status) > 0
    assert math.isfinite(v_cmd) and math.isfinite(w_cmd)
    assert subgoal is not None
    sg_ix, sg_iy = planner.grid.world_to_grid(subgoal[0], subgoal[1])
    assert planner.grid.in_bounds(sg_ix, sg_iy)


def test_p1_1_pass_a_skips_margin_border_cells() -> None:
    """P1-1: _astar_pass_a uses margin=2 matching allow_shortcuts, skipping ix=1 / ix=n-2."""
    planner = ProposedRecoveryPlanner()
    planner.grid.update_scan(0.0, 0.0, 0.0, _open_ring_scan(3.5))
    hard_blocked = np.zeros((planner.grid.n, planner.grid.n), dtype=bool)
    soft_cost = np.zeros((planner.grid.n, planner.grid.n), dtype=np.float32)

    bx, by = planner.grid.grid_to_world(1, planner.grid.n // 2)
    wp_border = Waypoint(bx, by, 0.0, None)
    start_ij = planner.grid.world_to_grid(0.0, 0.0)
    blocked_top: List[int] = []
    path, chosen_idx = planner._astar_pass_a(
        rx=0.0,
        ry=0.0,
        waypoint_list=[wp_border],
        hard_blocked=hard_blocked,
        soft_cost=soft_cost,
        start_ij=start_ij,
        m=1,
        hard_flat=hard_blocked.ravel().tolist(),
        soft_flat=soft_cost.ravel().tolist(),
        astar_budget=10000,
        axial_core_mask=None,
        astar_hw=1.75,
        pass_a_groups=[([0], time.perf_counter() + 0.5)],
        blocked_top_candidates=blocked_top,
    )

    assert path is None and chosen_idx is None
    assert blocked_top == []


def test_p1_1_allow_shortcuts_behavior_unchanged() -> None:
    """P1-1: allow_shortcuts path (_no_shortcut_until=0.0) keeps selecting in-bounds breadcrumbs."""
    scan = _open_ring_scan(3.5)
    for far_x in (3.6, -3.4):
        planner = ProposedRecoveryPlanner()
        planner._no_shortcut_until = 0.0
        stack = deque([
            Waypoint(2.0, 0.0, 0.0, None),
            Waypoint(1.0, 0.05, 0.0, None),
            Waypoint(far_x, 0.05, 0.0, None),
        ])
        status, v_cmd, w_cmd, subgoal = planner.step(
            rx=0.0,
            ry=0.0,
            rth=0.0,
            waypoint_stack=stack,
            start_pose=stack[0],
            scan_pts=scan,
            v_max=0.2,
            w_max=0.65,
            now_sec=0.5,
            wp_reach_radius=0.08,
            docking_dist_th=0.5,
            raw_ranges=[3.5] * 360,
        )
        assert status == "ASTAR_TRACK"
        assert math.isfinite(v_cmd) and math.isfinite(w_cmd)
        assert subgoal is not None
        sg_ix, sg_iy = planner.grid.world_to_grid(subgoal[0], subgoal[1])
        assert planner.grid.in_bounds(sg_ix, sg_iy)


# ---------------------------------------------------------------------------
# P2-1 & P2-5: scan_angles_finite_f32 and zero angle_increment fail-safe
# ---------------------------------------------------------------------------

_LDS01_INC = 2.0 * math.pi / 360.0


class _FakeTime:
    def __init__(self, ns: float) -> None:
        self.nanoseconds = ns

    def __sub__(self, other: "_FakeTime") -> "_FakeTime":
        return _FakeTime(self.nanoseconds - other.nanoseconds)


class _FakeClock:
    def __init__(self, sec: float = 100.0) -> None:
        self._sec = sec

    def now(self) -> _FakeTime:
        return _FakeTime(self._sec * 1e9)


class _FakeLogger:
    def info(self, *_args: Any, **_kwargs: Any) -> None:
        pass

    def warn(self, *_args: Any, **_kwargs: Any) -> None:
        pass

    def error(self, *_args: Any, **_kwargs: Any) -> None:
        pass


class _CapturePub:
    def __init__(self) -> None:
        self.msgs: List[Any] = []

    def publish(self, msg: Any) -> None:
        self.msgs.append(msg)


def _make_proposed_ctrl() -> Tuple[Any, List[Tuple[float, float]]]:
    c: Any = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.BACKTRACKING_HYBRID
    c.previous_state = SystemState.BACKTRACKING_HYBRID
    c.recovery_strategy = "proposed"
    c.enable_semantic_astar_cost = True
    c.enable_cbf_safety_shield = True
    c.enable_context_rl = False
    c.enable_teleop_rl_warmup = False
    c.enable_lidar_despike = False
    c.enable_lidar_slip_residual = False
    c.enable_spatiotemporal_dynamic_control = True
    c.smoke_lidar_noise_prob = 0.0
    c.odom_initialized = True
    c.heartbeat_received_once = True
    c.heartbeat_timeout = 1.0e9
    c.last_heartbeat_time = _FakeTime(0.0)
    c.last_gas_time = None
    c.gas_stale_timeout = 1.0e9
    c.gas_threshold = 0.5
    c.current_gas_level = 0.0
    c.fault_reason = "NONE"
    c.link_restore_confirm_sec = 1.2
    c._link_restored_timer = None
    c._scan_tick_seq = 0
    c.aruco_docking_complete = False
    c.corr_x = 0.0
    c.corr_y = 0.0
    c.corr_th = 0.0
    c.current_x = 2.0
    c.current_y = 0.0
    c.current_theta = math.pi
    c.actual_v = 0.0
    c.actual_w = 0.0
    c.last_cmd_v = 0.0
    c.last_cmd_w = 0.0
    c.max_linear_vel = 0.2
    c.max_angular_vel = 0.65
    c.min_linear_vel = 0.03
    c.min_angular_vel = 0.08
    c.wp_reach_radius = 0.25
    c.docking_dist_th = 0.35
    c.lidar_min_dist = 0.12
    c.lidar_fov = 0.6
    c.lidar_danger_dist = 0.25
    c.td3_clearance_dist = 0.40
    c.cbf_inner_loop_hz = 10.0
    c.obstacle_detected = False
    c.td3_obstacle_detected = False
    c.latest_scan_spike_ratio = 0.0
    c.latest_raw_ranges = []
    c.latest_scan_angle_min = 0.0
    c.latest_scan_angle_increment = None
    c.latest_scan_pose = (2.0, 0.0, math.pi)
    c.latest_scan_stamp_sec = 100.0
    c.latest_scan_pts = None
    c.start_scan_pts = None
    c._prev_slip_scan_pts = None
    c._prev_slip_scan_stamp = None
    c.latest_dynamic_tracks = []
    c.latest_dynamic_ch3 = None
    c.latest_cbf_result = None
    c.latest_rl_alpha = 0.0
    c.context_rl_policy = None
    c.td3_policy = None
    c.semantic_cache = SemanticObjectCache()
    c.local_planner = ProposedRecoveryPlanner()
    c.dynamic_tracker = DynamicObstacleTracker()
    c.cbf_shield = DiscreteSoftCBFShield()
    c.start_pose = Waypoint(0.0, 0.0, 0.0)
    c.waypoint_stack = deque([c.start_pose, Waypoint(1.0, 0.0, 0.0)])
    c.active_target_wp = c.waypoint_stack[-1]
    c.last_logged_x = 2.0
    c.last_logged_y = 0.0
    c.last_logged_theta = math.pi
    c.log_dist_th = 0.3
    c.log_angle_th = 0.5
    c.last_odom_corr_time = _FakeTime(0.0)
    c.scan_match_interval = 1.0e9
    c.pub_cmd_vel = _CapturePub()
    c.pub_status = _CapturePub()
    c.pub_dock_trigger = _CapturePub()
    c._clock = _FakeClock(100.0)
    c._logger = _FakeLogger()
    c.get_clock = lambda: c._clock
    c.get_logger = lambda: c._logger
    c._publish_status = lambda *_a, **_k: None
    c._publish_dynamic_markers = lambda *_a, **_k: None
    c.perform_scan_matching_correction = lambda: None
    cmds: List[Tuple[float, float]] = []
    c.stop_robot = lambda: cmds.append((0.0, 0.0))
    return c, cmds


@pytest.mark.parametrize(
    "n_rays, angle_min, angle_inc, expected",
    [
        (360, 0.0, _LDS01_INC, True),
        (360, 0.0, 1.0e35, True),
        (360, 0.0, 1.0e37, False),
        (360, 0.0, -1.0e37, False),
        (2, float(np.finfo(np.float32).max), 1.0e37, False),
        (1, float(np.finfo(np.float32).max), 0.0, True),
        (1, 1.0e39, 0.0, False),
        (1, 0.0, 1.0e39, False),
        (360, math.nan, _LDS01_INC, False),
        (360, math.inf, _LDS01_INC, False),
        (360, -math.inf, _LDS01_INC, False),
        (360, 0.0, math.nan, False),
        (360, 0.0, math.inf, False),
        (360, 0.0, -math.inf, False),
        (0, 0.0, _LDS01_INC, True),
        (0, 0.0, None, False),
        (0, math.nan, _LDS01_INC, False),
        (2, 0.0, 0.0, False),
        (360, 0.0, 0.0, False),
        (360, 0.0, -0.0, False),
        (360, 0.0, 1.0e-50, False),
        (0, 0.0, 0.0, True),
        (1, 0.0, 0.0, True),
        (1, 0.0, None, True),
        (360, 0.0, None, True),
    ],
)
def test_p2_1_scan_angles_finite_f32_boundaries(
    n_rays: int,
    angle_min: float,
    angle_inc: Optional[float],
    expected: bool,
) -> None:
    """P2-1: recovery_math.scan_angles_finite_f32 and DynamicObstacleTracker._angles_finite_f32 match."""
    from disaster_recovery.recovery_math import scan_angles_finite_f32

    assert scan_angles_finite_f32(n_rays, angle_min, angle_inc) is expected
    tracker = DynamicObstacleTracker()
    assert tracker._angles_finite_f32(n_rays, angle_min, angle_inc) is expected


def test_p2_1_controller_scan_angles_finite_rejects_f32_overflow_1e37(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """P2-1: 1e37 * 359 fits float64 but overflows float32; controller must reject and fail-safe stop."""
    c, cmds = _make_proposed_ctrl()
    step_calls: List[Any] = []
    real_step = c.local_planner.step

    def _spy_step(**kwargs: Any) -> Any:
        step_calls.append(kwargs)
        return real_step(**kwargs)

    monkeypatch.setattr(c.local_planner, "step", _spy_step)
    bad_scan = SimpleNamespace(
        ranges=[0.17] + [2.0] * 359,
        angle_min=0.0,
        angle_increment=1.0e37,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
    )
    c.cb_scan(bad_scan)
    assert c._scan_angles_finite() is False
    assert c.latest_scan_pts is None
    assert c.obstacle_detected is True
    assert c.td3_obstacle_detected is True

    c.control_loop()
    assert cmds == [(0.0, 0.0)]
    assert c.latest_cbf_result is not None and c.latest_cbf_result.nonfinite_input is True
    assert step_calls == []


def test_p2_1_controller_scan_angles_finite_accepts_lds01_and_initial_none() -> None:
    """P2-1/P2-5: pre-scan None state and normal LDS-01 scan both pass _scan_angles_finite()."""
    c, _ = _make_proposed_ctrl()
    assert c.latest_scan_angle_increment is None
    assert c.latest_raw_ranges == []
    assert c._scan_angles_finite() is True

    good_scan = SimpleNamespace(
        ranges=[2.0] * 360,
        angle_min=0.0,
        angle_increment=_LDS01_INC,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
    )
    c.cb_scan(good_scan)
    assert c._scan_angles_finite() is True
    assert c.latest_scan_pts is not None
    assert c.obstacle_detected is False


@pytest.mark.parametrize("n_rays", [2, 360], ids=["2_rays", "360_rays"])
def test_p2_5_cb_scan_zero_angle_increment_multi_ray_fails_safe(
    monkeypatch: pytest.MonkeyPatch,
    n_rays: int,
) -> None:
    """P2-5: angle_increment=0.0 with >=2 rays must fail-safe instead of collapsing all rays to angle_min."""
    c, cmds = _make_proposed_ctrl()
    step_calls: List[Any] = []
    real_step = c.local_planner.step

    def _spy_step(**kwargs: Any) -> Any:
        step_calls.append(kwargs)
        return real_step(**kwargs)

    monkeypatch.setattr(c.local_planner, "step", _spy_step)
    zero_inc_scan = SimpleNamespace(
        ranges=[2.0] * n_rays,
        angle_min=0.0,
        angle_increment=0.0,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
    )
    c.cb_scan(zero_inc_scan)
    assert c._scan_angles_finite() is False
    assert c.latest_scan_pts is None
    assert c.obstacle_detected is True
    assert c.td3_obstacle_detected is True

    c.control_loop()
    assert cmds == [(0.0, 0.0)]
    assert c.latest_cbf_result is not None and c.latest_cbf_result.nonfinite_input is True
    assert step_calls == []

    # Subsequent valid LDS-01 scan restores normal operation.
    good_scan = SimpleNamespace(
        ranges=[2.0] * 360,
        angle_min=0.0,
        angle_increment=_LDS01_INC,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=102, nanosec=0)),
    )
    c.cb_scan(good_scan)
    assert c._scan_angles_finite() is True
    assert c.latest_scan_pts is not None


def test_p2_5_cb_scan_zero_angle_increment_single_ray_stays_usable() -> None:
    """P2-5: single-ray scan has only angle_min bearing, so angle_increment=0.0 stays usable."""
    c, _ = _make_proposed_ctrl()
    one_ray_scan = SimpleNamespace(
        ranges=[2.0],
        angle_min=0.0,
        angle_increment=0.0,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
    )
    c.cb_scan(one_ray_scan)
    assert c._scan_angles_finite() is True


def _teleop_tracker_occupancy(angle_increment: float) -> int:
    """Occupied tracker cells after one NORMAL_TELEOP tick on a 360-ray scan at 1 m."""
    c, _ = _make_proposed_ctrl()
    c.state = SystemState.NORMAL_TELEOP
    c.previous_state = SystemState.NORMAL_TELEOP
    c.local_grid_res_m = 0.04
    scan = SimpleNamespace(
        ranges=[1.0] * 360,
        angle_min=0.0,
        angle_increment=angle_increment,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=0)),
    )
    c.cb_scan(scan)
    c.control_loop()
    return int(np.count_nonzero(c.dynamic_tracker.static_occ))


def test_p2_5_teleop_tracker_ignores_zero_angle_increment_multi_ray() -> None:
    """P2-5: NORMAL_TELEOP updates the tracker without _scan_angles_finite(); a 0-increment scan must not collapse
    every ray onto angle_min there either (the tracker's own check must reject it, as it does for inf)."""
    assert _teleop_tracker_occupancy(_LDS01_INC) > 50
    assert _teleop_tracker_occupancy(math.inf) == 0
    assert _teleop_tracker_occupancy(0.0) == 0
