"""Regression tests for non-finite and out-of-range input follow-ups (#58).

Covers every item deferred from the 5th independent review of PR #1 (#50):
1. quaternion_to_yaw returns NaN when any quaternion component is non-finite.
2. cb_remote_teleop publishes (0, 0) and keeps last_cmd_v/w finite on non-finite Twist.
3. cb_gas does not record local gas hazards while the pose is unusable.
4. Proposed recovery unusable-pose guard reuses CBF _fail_safe_stop memory semantics.
5. Finite but overflowing angle_increment is handled like non-finite bearings across
   dynamic_tracker, cbf_safety_shield, and recovery_controller.cb_scan.
6. dynamic_tracker.update / project_ch3 / get_extrapolated_tracks handle non-finite timestamps.
7. cbf_safety_shield Ch1 and dynamic overflow checks use products instead of ** 2.
"""
import collections
import math
import sys
from types import SimpleNamespace
from typing import Any, List, Tuple

import numpy as np
import pytest

from disaster_recovery.cbf_safety_shield import DiscreteSoftCBFShield
from disaster_recovery.dynamic_tracker import DynamicObstacleTracker
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_controller import (
    RecoveryController,
    SemanticObjectCache,
    SystemState,
    Waypoint,
    quaternion_to_yaw,
)

_SCAN_INC = 2.0 * math.pi / 360.0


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
    """Minimal RecoveryController configured for proposed recovery control_loop() tests."""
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
    c.latest_raw_ranges = [2.0] * 360
    c.latest_scan_angle_min = 0.0
    c.latest_scan_angle_increment = _SCAN_INC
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
    c.waypoint_stack = collections.deque([c.start_pose, Waypoint(1.0, 0.0, 0.0)])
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


def _make_moving_scan(cx: float, cy: float, radius: float = 0.18, n_rays: int = 360) -> List[float]:
    """Synthetic 360-ray scan around the origin with a circular obstacle at (cx, cy)."""
    angles = np.arange(n_rays, dtype=np.float64) * (2.0 * math.pi / float(n_rays))
    ranges = np.full(n_rays, 3.0, dtype=np.float64)
    for i, ang in enumerate(angles):
        dx = math.cos(float(ang))
        dy = math.sin(float(ang))
        b = -(cx * dx + cy * dy)
        c_term = cx * cx + cy * cy - radius * radius
        disc = b * b - c_term
        if disc >= 0.0:
            t = -b - math.sqrt(disc)
            if 0.12 <= t < ranges[i]:
                ranges[i] = t
    return [float(r) for r in ranges]


def _warm_confirmed_tracker() -> DynamicObstacleTracker:
    """Create a tracker holding at least one confirmed moving track at t = 2.0 s."""
    tracker = DynamicObstacleTracker()
    empty = [3.0] * 360
    for k in range(3):
        tracker.update(0.0, 0.0, 0.0, empty, scan_stamp_sec=0.2 * k)
    for k in range(1, 9):
        t = 0.4 + 0.2 * k
        cx = 1.2 + 0.08 * k
        cy = 0.4
        tracker.update(0.0, 0.0, 0.0, _make_moving_scan(cx, cy), scan_stamp_sec=t)
    confirmed = [trk for trk in tracker.tracks.values() if trk.is_confirmed]
    assert confirmed, "precondition: tracker must hold at least one confirmed moving track"
    return tracker


# ---------------------------------------------------------------------------
# Item 1: quaternion_to_yaw
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "q",
    [
        (0.0, 0.0, math.inf, 1.0),
        (0.0, 0.0, -math.inf, 1.0),
        (1.0, math.inf, 0.0, 1.0),
        (math.inf, 1.0, 0.0, 1.0),
        (0.0, 0.0, 1.0, math.inf),
        (math.nan, 0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0, math.nan),
    ],
    ids=["qz_inf", "qz_-inf", "qy_inf", "qx_inf", "qw_inf", "qx_nan", "qw_nan"],
)
def test_quaternion_to_yaw_returns_nan_for_any_nonfinite_component(
    q: Tuple[float, float, float, float],
) -> None:
    """#58 item 1: quaternion_to_yaw(0, 0, inf, 1.0) returned 2.356 instead of NaN."""
    yaw = quaternion_to_yaw(*q)
    assert math.isnan(yaw), f"expected NaN for {q}, got {yaw}"


def test_quaternion_to_yaw_nonfinite_triggers_odometry_pose_usable_guard() -> None:
    """#58 item 1 integration: inf orientation in cb_odometry must make _pose_usable() False."""
    c, _ = _make_proposed_ctrl()
    msg = SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=1.0, y=0.5, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.inf, w=1.0),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=0.0),
                angular=SimpleNamespace(z=0.0),
            )
        ),
    )
    c.cb_odometry(msg)
    assert math.isnan(c.current_theta)
    assert not c._pose_usable()


# ---------------------------------------------------------------------------
# Item 2(a): cb_remote_teleop non-finite Twist
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "lx, ly, lz, ax, ay, az",
    [
        (math.nan, 0.0, 0.0, 0.0, 0.0, 0.0),
        (0.1, 0.0, 0.0, 0.0, 0.0, math.inf),
        (-math.inf, 0.0, 0.0, 0.0, 0.0, 0.1),
        (0.1, math.nan, 0.0, 0.0, 0.0, 0.0),
    ],
    ids=["v_nan", "w_inf", "v_-inf", "ly_nan"],
)
def test_cb_remote_teleop_nonfinite_twist_publishes_zero_and_keeps_last_cmd_finite(
    lx: float, ly: float, lz: float, ax: float, ay: float, az: float
) -> None:
    """#58 item 2(a): non-finite Twist must publish (0, 0) and must not store NaN/inf in last_cmd_v/w."""
    c, _ = _make_proposed_ctrl()
    c.state = SystemState.NORMAL_TELEOP
    c.last_cmd_v = 0.12
    c.last_cmd_w = -0.25
    pub = _CapturePub()
    c.pub_cmd_vel = pub

    bad = SimpleNamespace(
        linear=SimpleNamespace(x=lx, y=ly, z=lz),
        angular=SimpleNamespace(x=ax, y=ay, z=az),
    )
    c.cb_remote_teleop(bad)

    assert len(pub.msgs) == 1
    sent = pub.msgs[0]
    assert float(sent.linear.x) == 0.0 and float(sent.angular.z) == 0.0
    assert math.isfinite(c.last_cmd_v) and math.isfinite(c.last_cmd_w)
    assert (c.last_cmd_v, c.last_cmd_w) == (0.0, 0.0)


def test_cb_remote_teleop_finite_twist_still_forwards_in_normal_teleop() -> None:
    """Guard: finite Twist forwarding in NORMAL_TELEOP stays unchanged."""
    c, _ = _make_proposed_ctrl()
    c.state = SystemState.NORMAL_TELEOP
    pub = _CapturePub()
    c.pub_cmd_vel = pub
    good = SimpleNamespace(
        linear=SimpleNamespace(x=0.14),
        angular=SimpleNamespace(z=-0.31),
    )
    c.cb_remote_teleop(good)
    assert pub.msgs == [good]
    assert (c.last_cmd_v, c.last_cmd_w) == (0.14, -0.31)


# ---------------------------------------------------------------------------
# Item 3: cb_gas unusable pose guard
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("bad_x", [1.0e308, 1.0e6, math.nan, math.inf], ids=["1e308", "1e6", "nan", "inf"])
def test_cb_gas_ignores_unusable_pose_and_avoids_cbf_lock_or_planner_overflow(bad_x: float) -> None:
    """#58 item 3: cb_gas(0.9) while pose is unusable must not poison semantic_cache."""
    c, _ = _make_proposed_ctrl()
    c.current_x = bad_x
    c.current_y = 0.0
    c.current_theta = 0.0

    c.cb_gas(SimpleNamespace(data=0.9))

    ch1_obs, ch2_haz = c.semantic_cache.get_channel_tuples()
    assert ch2_haz == [], f"gas hazard recorded at unusable pose {bad_x}: {ch2_haz}"

    # Recover pose to origin: CBF must not fail-safe lock and planner must not raise OverflowError.
    c.current_x = 0.0
    c.current_y = 0.0
    c.current_theta = 0.0
    _, cbf_ch2 = c.semantic_cache.get_cbf_channel_tuples()
    res = c.cbf_shield.filter(
        v_nom=0.15,
        w_nom=0.0,
        rx=0.0,
        ry=0.0,
        rth=0.0,
        scan_ranges=[2.0] * 360,
        angle_min=0.0,
        angle_increment=_SCAN_INC,
        ch2_hazards=cbf_ch2,
        now_sec=101.0,
    )
    assert not res.nonfinite_input and res.v > 0.05

    status_tag, v_p, w_p, _ = c.local_planner.step(
        rx=0.0,
        ry=0.0,
        rth=0.0,
        waypoint_stack=c.waypoint_stack,
        start_pose=c.start_pose,
        scan_pts=None,
        v_max=0.2,
        w_max=0.65,
        now_sec=101.0,
        wp_reach_radius=0.25,
        docking_dist_th=0.35,
        raw_ranges=[2.0] * 360,
        semantic_obstacles=ch1_obs,
        semantic_hazards=ch2_haz,
    )
    assert isinstance(status_tag, str) and math.isfinite(v_p) and math.isfinite(w_p)


# ---------------------------------------------------------------------------
# Item 4: Proposed unusable-pose guard reuses CBF _fail_safe_stop
# ---------------------------------------------------------------------------


def test_proposed_unusable_pose_guard_matches_cbf_fail_safe_stop_memory() -> None:
    """#58 item 4: finite out-of-range pose (1e6) in proposed guard must leave CBF memory
    identical to a _fail_safe_stop tick instead of running the normal QP."""
    c_far, cmds_far = _make_proposed_ctrl()
    c_nan, cmds_nan = _make_proposed_ctrl()

    for ctrl in (c_far, c_nan):
        ctrl.cbf_shield._prev_v = 0.18
        ctrl.cbf_shield._prev_w = 0.40
        ctrl.cbf_shield._rev_hyst_ticks = 2
        ctrl.cbf_shield._last_tan_sign = 1.0
        ctrl.cbf_shield._last_filter_sec = 99.9

    c_far.current_x = 1.0e6
    c_nan.current_x = math.nan

    c_far.control_loop()
    c_nan.control_loop()

    assert cmds_far == [(0.0, 0.0)]
    assert cmds_nan == [(0.0, 0.0)]
    res_far = c_far.latest_cbf_result
    res_nan = c_nan.latest_cbf_result
    assert res_far is not None and res_nan is not None
    assert res_far.nonfinite_input is True
    assert (res_far.v, res_far.w) == (0.0, 0.0)
    assert c_far.cbf_shield.nonfinite_input_steps == 1
    assert c_far.cbf_shield._prev_v == 0.0
    assert c_far.cbf_shield._prev_w == 0.0
    assert c_far.cbf_shield._rev_hyst_ticks == 0
    assert c_far.cbf_shield._last_tan_sign == 0.0
    assert np.array_equal(c_far.cbf_shield._last_u_lo, np.zeros(2, dtype=np.float64))
    assert np.array_equal(c_far.cbf_shield._last_u_hi, np.zeros(2, dtype=np.float64))
    assert c_far.cbf_shield._prev_v == c_nan.cbf_shield._prev_v
    assert c_far.cbf_shield._prev_w == c_nan.cbf_shield._prev_w
    assert c_far.cbf_shield._rev_hyst_ticks == c_nan.cbf_shield._rev_hyst_ticks
    assert c_far.cbf_shield._last_tan_sign == c_nan.cbf_shield._last_tan_sign
    assert c_far.cbf_shield.nonfinite_input_steps == c_nan.cbf_shield.nonfinite_input_steps


# ---------------------------------------------------------------------------
# Item 5: Finite huge angle_increment overflow across tracker, CBF, cb_scan
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("bad_inc", [1.0e37, 1.0e308, -1.0e37], ids=["1e37", "1e308", "-1e37"])
def test_dynamic_tracker_overflowing_angle_increment_coasts_like_missed_scan(bad_inc: float) -> None:
    """#58 item 5 (tracker): finite huge angle_increment overflows float32 LUT; must coast like missed scan."""
    tracker = _warm_confirmed_tracker()
    cached_cos_before = tracker._cached_cos.copy()
    cached_sin_before = tracker._cached_sin.copy()
    prev_missed = {tid: trk.missed_ticks for tid, trk in tracker.tracks.items()}

    tracks = tracker.update(
        0.0,
        0.0,
        0.0,
        [1.5] * 360,
        scan_stamp_sec=2.2,
        angle_min=0.0,
        angle_increment=bad_inc,
    )
    assert tracks, "existing confirmed track should coast for one missed scan"
    for trk in tracks:
        assert math.isfinite(trk.x) and math.isfinite(trk.y)
        if trk.track_id in prev_missed:
            assert trk.missed_ticks == prev_missed[trk.track_id] + 1
    assert np.array_equal(tracker._cached_cos, cached_cos_before)
    assert np.array_equal(tracker._cached_sin, cached_sin_before)

    tracker._get_trig_lut(360, 0.0, bad_inc)
    assert np.array_equal(tracker._cached_cos, cached_cos_before)
    assert np.array_equal(tracker._cached_sin, cached_sin_before)


@pytest.mark.parametrize(
    "angle_min, angle_inc",
    [(0.0, 1.0e308), (0.0, -1.0e308), (1.79e308, 1.0e306)],
    ids=["inc_1e308", "inc_-1e308", "sum_overflow"],
)
def test_cbf_shield_overflowing_angle_increment_fails_safe(angle_min: float, angle_inc: float) -> None:
    """#58 item 5 (CBF): overflowing angle_increment with 0.13 m wall must fail-safe stop, not pass v=0.2."""
    shield = DiscreteSoftCBFShield()
    wall = [0.13] * 360
    res = shield.filter(
        v_nom=0.2,
        w_nom=0.0,
        rx=0.0,
        ry=0.0,
        rth=0.0,
        scan_ranges=wall,
        angle_min=angle_min,
        angle_increment=angle_inc,
        now_sec=10.0,
    )
    assert (res.v, res.w) == (0.0, 0.0)
    assert res.nonfinite_input is True

    shield.build_constraints(
        rx=0.0,
        ry=0.0,
        rth=0.0,
        scan_ranges=wall,
        angle_min=angle_min,
        angle_increment=angle_inc,
    )
    assert shield._last_obstacle_unplaceable is True
    assert shield._cos_lut is None or bool(np.all(np.isfinite(shield._cos_lut)))


def test_controller_cb_scan_and_loop_drop_overflowing_angle_increment(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """#58 item 5 (cb_scan): angle_increment=1e308 must be dropped like non-finite bearings."""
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
        angle_increment=1.0e308,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
    )
    c.cb_scan(bad_scan)
    assert c.latest_scan_pts is None
    assert c.obstacle_detected is True
    assert c.td3_obstacle_detected is True
    assert c._scan_angles_finite() is False

    c.control_loop()
    assert cmds == [(0.0, 0.0)]
    assert c.latest_cbf_result is not None and c.latest_cbf_result.nonfinite_input is True
    assert step_calls == []


# ---------------------------------------------------------------------------
# Item 6: dynamic_tracker non-finite scan_stamp_sec and now_sec
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("bad_stamp", [math.nan, math.inf, -math.inf], ids=["nan", "inf", "-inf"])
def test_dynamic_tracker_nonfinite_scan_stamp_coasts_without_corrupting_clock(bad_stamp: float) -> None:
    """#58 item 6 (update): non-finite scan_stamp_sec must coast tracks without poisoning _last_scan_stamp."""
    tracker = _warm_confirmed_tracker()
    stamp_before = tracker._last_scan_stamp
    assert stamp_before is not None and math.isfinite(stamp_before)
    n_tracks_before = len(tracker.tracks)
    prev_missed = {tid: trk.missed_ticks for tid, trk in tracker.tracks.items()}

    tracks = tracker.update(0.0, 0.0, 0.0, [2.0] * 360, scan_stamp_sec=bad_stamp)
    assert tracker._last_scan_stamp == stamp_before
    assert len(tracks) == n_tracks_before
    for trk in tracks:
        assert math.isfinite(trk.x) and math.isfinite(trk.y)
        assert math.isfinite(trk.last_update_stamp)
        assert trk.missed_ticks == prev_missed[trk.track_id] + 1

    # Next finite scan must advance normally without triggering a spurious backward-clock wipe.
    next_stamp = stamp_before + 0.2
    next_tracks = tracker.update(0.0, 0.0, 0.0, _make_moving_scan(1.92, 0.4), scan_stamp_sec=next_stamp)
    assert tracker._last_scan_stamp == pytest.approx(next_stamp)
    assert next_tracks, "tracks must survive into the next finite scan"
    for trk in next_tracks:
        assert math.isfinite(trk.x) and math.isfinite(trk.y) and math.isfinite(trk.last_update_stamp)


@pytest.mark.parametrize("bad_now", [math.inf, -math.inf, math.nan], ids=["inf", "-inf", "nan"])
def test_dynamic_tracker_project_ch3_and_extrapolate_nonfinite_now_sec(bad_now: float) -> None:
    """#58 item 6 (project_ch3 / extrapolate): non-finite now_sec must return empty zero patch / empty tracks."""
    tracker = _warm_confirmed_tracker()
    ch3 = tracker.project_ch3(0.0, 0.0, 0.0, now_sec=bad_now)
    assert ch3.shape == (12, 12) and ch3.dtype == np.float32
    assert float(np.max(np.abs(ch3))) == 0.0
    assert tracker._extrap_cache_stamp is None or math.isfinite(tracker._extrap_cache_stamp)
    assert tracker.get_extrapolated_tracks(now_sec=bad_now) == []


# ---------------------------------------------------------------------------
# Item 7: CBF Ch1 and dynamic obstacle overflow checks use products, not ** 2
# ---------------------------------------------------------------------------


def test_cbf_ch1_and_dynamic_overflow_guard_uses_product_and_keeps_finite_bit_parity() -> None:
    """#58 item 7: Ch1 and dynamic overflow guards must not raise OverflowError from float ** 2."""
    m = math.sqrt(sys.float_info.max)
    # Choose l_f large enough that (l_f - (-m)) steps past sqrt(DBL_MAX): ** 2 raises OverflowError, * gives inf.
    shield = DiscreteSoftCBFShield(l_f=3.0e138)
    assert math.isfinite(m * m)
    assert not math.isfinite((shield.l_f + m) * (shield.l_f + m))

    res_ch1 = shield.filter(
        v_nom=0.15,
        w_nom=0.0,
        rx=0.0,
        ry=0.0,
        rth=0.0,
        ch1_obstacles=[(-m, 0.0, m)],
        now_sec=1.0,
    )
    assert (res_ch1.v, res_ch1.w) == (0.0, 0.0) and res_ch1.nonfinite_input is True

    res_dyn = shield.filter(
        v_nom=0.15,
        w_nom=0.0,
        rx=0.0,
        ry=0.0,
        rth=0.0,
        dynamic_obstacles=[(-m, 0.0, 0.0, 0.0, m, 0.0)],
        now_sec=1.1,
    )
    assert (res_dyn.v, res_dyn.w) == (0.0, 0.0) and res_dyn.nonfinite_input is True
