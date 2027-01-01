"""Safety watchdogs added to RecoveryController: H-1 /scan freshness, H-2 teleop dead-man, N-1 despike reset.

H-1: a /scan older than SCAN_STALE_TIMEOUT_S must halt backtracking instead of driving on frozen ranges, in both
_tick_proposed_recovery and _tick_method_a_input_guard. So must a None stamp: no /scan has ever arrived (#119).
Non-finite stamps must stay inert. H-2: a non-zero /cmd_vel_remote that stops arriving for longer than
TELEOP_DEADMAN_TIMEOUT_S must halt the robot and re-arm only on the next non-zero command. N-1:
_reset_trial_runtime_state must clear the despike snapshot and the teleop dead-man tracking.
"""
import collections
import math
from types import SimpleNamespace

from disaster_recovery.recovery_controller import (
    SCAN_STALE_TIMEOUT_S,
    TELEOP_DEADMAN_TIMEOUT_S,
    RecoveryController,
    SystemState,
)

_SCAN_INC = 2.0 * math.pi / 360.0
_NOW_SEC = 10.0


class _FakeTime:
    def __init__(self, sec):
        self.nanoseconds = int(sec * 1e9)


def _clock_at(sec):
    return lambda: SimpleNamespace(now=lambda: _FakeTime(sec))


class _StopSpy:
    def __init__(self):
        self.calls = 0

    def __call__(self):
        self.calls += 1


def _silent_logger():
    return SimpleNamespace(
        info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None
    )


def _twist(v, w):
    return SimpleNamespace(
        linear=SimpleNamespace(x=v, y=0.0, z=0.0),
        angular=SimpleNamespace(x=0.0, y=0.0, z=w),
    )


def _make_backtracking_ctrl(stamp_sec):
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
    c.waypoint_stack = collections.deque([SimpleNamespace(x=2.0, y=0.0)])
    c.active_target_wp = c.waypoint_stack[-1]
    c.start_pose = None
    c._icp_section_ms_total = 0.0
    c._icp_section_ms_max = 0.0
    c._icp_section_count = 0
    c._icp_section_last_log = 0.0
    c._last_planner_diag_log_sec = 0.0
    c.published = []
    c.pub_cmd_vel = SimpleNamespace(
        publish=lambda m: c.published.append((float(m.linear.x), float(m.angular.z)))
    )
    c.get_clock = _clock_at(_NOW_SEC)
    c.get_logger = _silent_logger
    c.stop_robot = _StopSpy()
    planner_steps = {"n": 0}

    def _step(**kwargs):
        planner_steps["n"] += 1
        return ("NORMAL", 0.10, 0.0, (1.0, 0.0))

    c.local_planner = SimpleNamespace(observe=lambda *a, **k: None, step=_step)
    c._planner_steps = planner_steps
    c.perform_scan_matching_correction = lambda: None
    return c


def _make_teleop_ctrl(nonzero, rx_sec):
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
    c.get_clock = _clock_at(_NOW_SEC)
    c.get_logger = _silent_logger
    c.stop_robot = _StopSpy()
    return c


def test_tick_proposed_recovery_halts_on_stale_scan():
    c = _make_backtracking_ctrl(_NOW_SEC - (SCAN_STALE_TIMEOUT_S + 0.1))

    result = c._tick_proposed_recovery(_FakeTime(_NOW_SEC))

    assert result is True
    assert c.stop_robot.calls == 1
    assert c.published == []
    assert c._planner_steps["n"] == 0


def test_tick_proposed_recovery_drives_on_fresh_scan():
    c = _make_backtracking_ctrl(_NOW_SEC)

    result = c._tick_proposed_recovery(_FakeTime(_NOW_SEC))

    assert result is True
    assert c.stop_robot.calls == 0
    assert len(c.published) == 1
    assert c._planner_steps["n"] == 1


def test_tick_proposed_recovery_halts_without_any_scan():
    c = _make_backtracking_ctrl(None)

    assert c._tick_proposed_recovery(_FakeTime(_NOW_SEC)) is True
    assert c.stop_robot.calls == 1
    assert c.published == []


def test_tick_proposed_recovery_ignores_nonfinite_stamp():
    for stamp in (math.nan, math.inf):
        c = _make_backtracking_ctrl(stamp)

        result = c._tick_proposed_recovery(_FakeTime(_NOW_SEC))

        assert result is True, stamp
        assert c.stop_robot.calls == 0, stamp
        assert len(c.published) == 1, stamp


def test_tick_method_a_input_guard_halts_on_stale_scan():
    c = _make_backtracking_ctrl(_NOW_SEC - (SCAN_STALE_TIMEOUT_S + 0.1))

    assert c._tick_method_a_input_guard() is True
    assert c.stop_robot.calls == 1


def test_tick_method_a_input_guard_passes_at_and_below_timeout():
    for age in (0.0, SCAN_STALE_TIMEOUT_S):
        c = _make_backtracking_ctrl(_NOW_SEC - age)

        assert c._tick_method_a_input_guard() is False, age
        assert c.stop_robot.calls == 0, age


def test_tick_method_a_input_guard_halts_without_any_scan():
    c = _make_backtracking_ctrl(None)

    assert c._tick_method_a_input_guard() is True
    assert c.stop_robot.calls == 1


def test_tick_method_a_input_guard_ignores_nonfinite_stamp():
    for stamp in (math.nan, math.inf):
        c = _make_backtracking_ctrl(stamp)

        assert c._tick_method_a_input_guard() is False, stamp
        assert c.stop_robot.calls == 0, stamp


def test_teleop_deadman_halts_after_nonzero_command_goes_silent():
    c = _make_teleop_ctrl(nonzero=True, rx_sec=_NOW_SEC - (TELEOP_DEADMAN_TIMEOUT_S + 0.1))

    result = c._tick_teleop_watchdog(_FakeTime(_NOW_SEC), 0.0)

    assert result is True
    assert c.stop_robot.calls == 1
    assert c._last_teleop_nonzero is False


def test_teleop_deadman_inert_at_and_below_timeout():
    for age in (0.0, TELEOP_DEADMAN_TIMEOUT_S):
        c = _make_teleop_ctrl(nonzero=True, rx_sec=_NOW_SEC - age)

        assert c._tick_teleop_watchdog(_FakeTime(_NOW_SEC), 0.0) is False, age
        assert c.stop_robot.calls == 0, age


def test_teleop_deadman_requires_a_received_timestamp():
    c = _make_teleop_ctrl(nonzero=True, rx_sec=None)

    assert c._tick_teleop_watchdog(_FakeTime(_NOW_SEC), 0.0) is False
    assert c.stop_robot.calls == 0


def test_teleop_deadman_ignores_zero_command_history():
    c = _make_teleop_ctrl(nonzero=False, rx_sec=_NOW_SEC - 10.0)

    assert c._tick_teleop_watchdog(_FakeTime(_NOW_SEC), 0.0) is False
    assert c.stop_robot.calls == 0


def test_cb_remote_teleop_tracks_finite_nonzero_command():
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.NORMAL_TELEOP
    c.last_cmd_v = 0.0
    c.last_cmd_w = 0.0
    c.published = []
    c.pub_cmd_vel = SimpleNamespace(publish=lambda m: c.published.append(m))
    c.get_clock = _clock_at(100.0)

    msg = _twist(0.14, -0.31)
    c.cb_remote_teleop(msg)

    assert c.published == [msg]
    assert (c.last_cmd_v, c.last_cmd_w) == (0.14, -0.31)
    assert c._last_teleop_rx_sec == 100.0
    assert c._last_teleop_nonzero is True


def test_cb_remote_teleop_zero_command_disarms_deadman():
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.NORMAL_TELEOP
    c.last_cmd_v = 0.1
    c.last_cmd_w = 0.0
    c.published = []
    c.pub_cmd_vel = SimpleNamespace(publish=lambda m: c.published.append(m))
    c.get_clock = _clock_at(100.0)
    c._last_teleop_rx_sec = 50.0
    c._last_teleop_nonzero = True

    c.cb_remote_teleop(_twist(0.0, 0.0))

    assert c._last_teleop_rx_sec == 100.0
    assert c._last_teleop_nonzero is False


def test_cb_remote_teleop_nonfinite_command_leaves_tracking_untouched():
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.NORMAL_TELEOP
    c.last_cmd_v = 0.1
    c.last_cmd_w = -0.2
    c.published = []
    c.pub_cmd_vel = SimpleNamespace(publish=lambda m: c.published.append(m))
    c.get_clock = _clock_at(100.0)
    c._last_teleop_rx_sec = 50.0
    c._last_teleop_nonzero = True

    c.cb_remote_teleop(_twist(math.nan, 0.0))

    assert len(c.published) == 1
    assert (c.last_cmd_v, c.last_cmd_w) == (0.0, 0.0)
    assert c._last_teleop_rx_sec == 50.0
    assert c._last_teleop_nonzero is True


def test_reset_trial_runtime_state_clears_despike_snapshot_and_teleop_tracking():
    c = RecoveryController.__new__(RecoveryController)
    c._prev_despike_scan = ((1.0, 2.0), 1.0)
    c._last_teleop_rx_sec = 5.0
    c._last_teleop_nonzero = True
    c.context_rl_policy = None
    c.dynamic_tracker = None
    c.cbf_shield = None

    c._reset_trial_runtime_state(
        clear_stack=False, clear_sensors=False, reset_corr=False, await_fresh_odom=False
    )

    assert c._prev_despike_scan is None
    assert c._last_teleop_rx_sec is None
    assert c._last_teleop_nonzero is False


def test_timeout_constants_pin_the_wasd_publish_window():
    # wasd_teleop releases non-cruise commands after AUTO_STOP_TIMEOUT = 0.50 s
    # (scripts/host/wasd_teleop.py); the dead-man must sit strictly above it.
    assert TELEOP_DEADMAN_TIMEOUT_S > 0.50
    assert SCAN_STALE_TIMEOUT_S == 0.5
