#!/usr/bin/env python3
"""
Regression unit tests for physical TurtleBot3 Burger field-test fixes:
  1. Open-corner A* timeout starvation, phantom 5.0 open-space soft moat,
     path_ij=None bang-bang left_min>=right_min limit cycle, ROTATE_ALIGN
     hysteresis, and open-corner 4-Ch RL vs A* steering cancellation guard.
  2. ArUco docking cancellation (/aruco/dock_trigger=False) on heartbeat link
     restoration / backup timeout / episode reset, immediate stop in
     aruco_docking.py, and stale /aruco/dock_complete guard.
"""

import collections
import math
from types import SimpleNamespace
from typing import Any, cast
import numpy as np

from std_msgs.msg import Bool
from geometry_msgs.msg import Twist

from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner, RollingLocalGrid
from disaster_recovery.recovery_controller import (
    RecoveryController,
    SemanticObjectCache,
    SystemState,
    Waypoint,
)
from disaster_recovery.aruco_docking import ArUcoDockingNode


class _FakeClockTime:
    def __init__(self, sec: float):
        self.nanoseconds = int(round(sec * 1e9))

    def __sub__(self, other):
        return _FakeClockTime((self.nanoseconds - other.nanoseconds) / 1e9)


class _FakeClock:
    def __init__(self, sec: float = 100.0):
        self._sec = float(sec)

    def now(self):
        return _FakeClockTime(self._sec)


class _FakeLogger:
    def __init__(self):
        self.messages = []

    def info(self, msg, **kwargs):
        self.messages.append(("INFO", msg))

    def warn(self, msg, **kwargs):
        self.messages.append(("WARN", msg))

    def error(self, msg, **kwargs):
        self.messages.append(("ERROR", msg))


class _FakePub:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def _make_l_corner_walls() -> np.ndarray:
    """Build synthetic L-corner room walls matching session_20261201_162709 geometry."""
    pts = []
    # Corridor along x from -2.6 to -0.6 (south wall y=-1.85, north wall y=-0.73 for x<-1.15)
    for t in np.linspace(0.0, 1.0, 90):
        pts.append([-2.6 + 2.0 * t, -1.85])
        pts.append([-2.6 + 1.45 * t, -0.73])
        # Diagonal exit corridor heading up-right toward (-0.54, 0.01) -> (0, 0)
        pts.append([-1.15 + 0.70 * t, -0.73 + 1.15 * t])
        pts.append([-0.60 + 0.70 * t, -1.85 + 1.65 * t])
        # Inner corner wall separating (-1.20, -1.29) from (0.0, 0.0)
        pts.append([-0.55, -1.85 + 1.50 * t])
    return np.asarray(pts, dtype=np.float32)


def _scan_from_world_pts(world_pts: np.ndarray, rx: float, ry: float, rth: float) -> np.ndarray:
    dx = world_pts[:, 0] - rx
    dy = world_pts[:, 1] - ry
    d = np.hypot(dx, dy)
    m = (d >= 0.13) & (d <= 3.5)
    ca, sa = math.cos(-rth), math.sin(-rth)
    lx = dx[m] * ca - dy[m] * sa
    ly = dx[m] * sa + dy[m] * ca
    return np.column_stack((lx, ly)).astype(np.float32)


def test_build_cost_maps_no_open_space_soft_moat():
    """Robot-center safeguard must NOT paint soft_cost=5.0 on open space around the robot."""
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    angs = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
    open_pts = np.column_stack((1.2 * np.cos(angs), 1.2 * np.sin(angs))).astype(np.float32)
    grid.update_scan(0.0, 0.0, 0.0, open_pts)

    hard, soft = grid.build_cost_maps(0.0, 0.0, tight=False)
    sx, sy = grid.world_to_grid(0.0, 0.0)
    assert not bool(hard[sx, sy])
    assert float(soft[sx, sy]) == 0.0, f"Expected 0.0 open-space soft_cost at robot, got {soft[sx, sy]}"
    assert float(soft[sx + 2, sy]) == 0.0

    # An observed obstacle at (0.15, 0.0) inflates onto (0.08, 0.0) (only ~0.04-0.07 m from obstacle,
    # inside CBF r_safe_static=0.133 m). When the robot at (0.0, 0.0) is not trapped inside hard_blocked,
    # the safeguard must NOT open that CBF-violating cell.
    grid_near = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    grid_near.update_scan(0.0, 0.0, 0.0, np.array([[0.15, 0.0]], dtype=np.float32))
    hn, _ = grid_near.build_cost_maps(0.0, 0.0, tight=False)
    bx, by = grid_near.world_to_grid(0.08, 0.0)
    assert bool(hn[bx, by]), "Safeguard must not unblock cells inside r_safe_static=0.133 m of observed obstacle"

    # When the robot ITSELF actually brushes an obstacle's inflated halo (obstacle at 0.09 m),
    # strictly outward escape cells are downgraded with soft_cost >= 5.0 while inward cells stay blocked.
    grid_brush = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    grid_brush.update_scan(0.0, 0.0, 0.0, np.array([[0.09, 0.0]], dtype=np.float32))
    hb, sb = grid_brush.build_cost_maps(0.0, 0.0, tight=False)
    in_x, in_y = grid_brush.world_to_grid(0.04, 0.0)
    out_x, out_y = grid_brush.world_to_grid(0.0, 0.04)
    assert bool(hb[in_x, in_y]), "Inward cell closer to obstacle must stay hard_blocked"
    assert not bool(hb[out_x, out_y]), "Strictly outward cell from brushed halo must open for A* escape"
    assert float(sb[out_x, out_y]) >= 5.0


def test_open_corner_no_v0_oscillation_with_blocked_shortcuts():
    """
    Reproduce session_20261201_162709 L-corner (-1.20, -1.29, yaw=0) with blocked cross-corner
    shortcuts: planner must round the open corner smoothly without A* starvation, ESCAPE, or w flip-flops.
    """
    walls = _make_l_corner_walls()
    for shortcut_dist in (2.5, 1.6):
        planner = ProposedRecoveryPlanner(
            size_m=6.0,
            resolution_m=0.04,
            inflation_radius_m=0.095,
            lookahead_m=0.45,
            shortcut_rejoin_dist_m=shortcut_dist,
            unstuck_window_sec=12.0,
            phase2b_mode=True,
        )
        wps = collections.deque([
            Waypoint(0.00, 0.00, 0.0),
            Waypoint(-0.10, -0.01, 0.44),
            Waypoint(-0.21, -0.15, 1.38),
            Waypoint(-0.32, 0.06, 2.73),
            Waypoint(-0.54, 0.01, -2.23),
            Waypoint(-0.68, -0.26, -2.03),
            Waypoint(-0.80, -0.54, -2.08),
            Waypoint(-0.96, -0.80, -2.33),
        ])
        start_pose = wps[0]
        rx, ry, rth = -1.20, -1.29, 0.0
        w_sign_reversals = 0
        prev_w_sign = 0
        escape_ticks = 0
        max_v = 0.0

        for i in range(60):
            sc = _scan_from_world_pts(walls, rx, ry, rth)
            tag, v, w, sub = planner.step(
                rx=rx,
                ry=ry,
                rth=rth,
                waypoint_stack=wps,
                start_pose=start_pose,
                scan_pts=sc,
                v_max=0.15,
                w_max=0.75,
                now_sec=100.0 + i * 0.1,
                wp_reach_radius=0.12,
                docking_dist_th=0.50,
            )
            if tag == "ESCAPE":
                escape_ticks += 1
            max_v = max(max_v, v)
            cur_sign = 1 if w > 0.12 else (-1 if w < -0.12 else 0)
            if cur_sign != 0 and prev_w_sign != 0 and cur_sign != prev_w_sign:
                w_sign_reversals += 1
            if cur_sign != 0:
                prev_w_sign = cur_sign

            rth += w * 0.1
            rx += v * math.cos(rth) * 0.1
            ry += v * math.sin(rth) * 0.1

        disp = math.hypot(rx - (-1.20), ry - (-1.29))
        assert escape_ticks == 0, f"shortcut_dist={shortcut_dist}: unexpected ESCAPE ticks={escape_ticks}"
        assert w_sign_reversals <= 1, f"shortcut_dist={shortcut_dist}: excessive w reversals={w_sign_reversals}"
        assert max_v >= 0.08, f"shortcut_dist={shortcut_dist}: robot stayed stuck at low v (max_v={max_v:.3f})"
        assert disp >= 0.50, (
            f"shortcut_dist={shortcut_dist}: failed to round corner (disp={disp:.2f}m, end=({rx:.2f},{ry:.2f}))")
        assert ry > -0.90, f"shortcut_dist={shortcut_dist}: did not advance into +y exit leg (ry={ry:.2f})"


def test_astar_none_open_space_fallback_and_blocked_hysteresis(monkeypatch):
    """
    Even if _plan_topological_astar returns (None, None):
      1) In open space (min_lidar >= 0.50m), planner tracks waypoint smoothly without v=0 bang-bang.
      2) When genuinely blocked ahead (front_min < 0.25m), fallback latches turn direction with hysteresis.
    """
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    monkeypatch.setattr(planner, "_plan_topological_astar", lambda *a, **k: (None, None))

    # 1) Open corridor with symmetric side walls at y=+/-0.55m; waypoint is at +60 deg left
    xs = np.linspace(-1.0, 2.0, 60)
    open_corr = np.vstack([
        np.column_stack((xs, np.full_like(xs, 0.55))),
        np.column_stack((xs, np.full_like(xs, -0.55))),
    ]).astype(np.float32)
    wps = collections.deque([Waypoint(2.0, 2.0, 0.0), Waypoint(0.5, 0.85, 0.0)])

    # Sweep yaw across [-10 deg, +10 deg]: old code flipped w sign at +/-5 deg with v=0!
    for deg in (-10.0, -5.0, 0.0, 5.0, 10.0):
        rth = math.radians(deg)
        ca, sa = math.cos(-rth), math.sin(-rth)
        rot_pts = np.column_stack((
            open_corr[:, 0] * ca - open_corr[:, 1] * sa,
            open_corr[:, 0] * sa + open_corr[:, 1] * ca,
        )).astype(np.float32)
        tag, v, w, sub = planner.step(
            rx=0.0, ry=0.0, rth=rth,
            waypoint_stack=wps, start_pose=wps[0],
            scan_pts=rot_pts, v_max=0.15, w_max=0.75,
            now_sec=10.0 + (deg + 10.0) * 0.05,
            wp_reach_radius=0.12, docking_dist_th=0.50,
        )
        assert tag in ("ASTAR_TRACK", "ROTATE_ALIGN")
        assert w > 0.30, f"At yaw={deg} deg expected consistent +w toward left WP, got w={w:.3f}"
        if tag == "ASTAR_TRACK":
            assert v > 0.03

    # 2) Genuinely blocked ahead (0.18m) with slight left/right flicker (0.52 vs 0.56): direction stays latched
    # Narrow 0.15 m wall post keeps side sectors open: fallback uses latched-turn path, not dead-end centering
    planner.reset()
    wall_front = np.column_stack((np.full(15, 0.18), np.linspace(-0.075, 0.075, 15)))
    side_a = np.vstack([wall_front, [[0.0, 0.56], [0.0, -0.52]]]).astype(np.float32)
    side_b = np.vstack([wall_front, [[0.0, 0.52], [0.0, -0.56]]]).astype(np.float32)
    tag_a, v_a, w_a, _ = planner.step(
        0.0, 0.0, 0.0, wps, wps[0], side_a, 0.15, 0.75, 20.0, 0.12, 0.50
    )
    tag_b, v_b, w_b, _ = planner.step(
        0.0, 0.0, 0.0, wps, wps[0], side_b, 0.15, 0.75, 20.1, 0.12, 0.50
    )
    assert tag_a == "ESCAPE" and tag_b == "ESCAPE"
    assert v_a < 0.0 and v_b < 0.0
    assert w_a * w_b > 0.0, f"Expected latched turn dir under 4cm noise, got w_a={w_a}, w_b={w_b}"


def test_rotate_align_hysteresis_prevents_boundary_chattering():
    """Enter ROTATE_ALIGN at |alpha|>1.15 and remain until |alpha|<=0.85 to eliminate chattering."""
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    angs = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
    open_pts = np.column_stack((2.0 * np.cos(angs), 2.0 * np.sin(angs))).astype(np.float32)
    wps = collections.deque([Waypoint(0.0, 1.5, 0.0)])

    # Facing -0.35 rad while goal is at +pi/2 (1.57 rad) -> alpha = +1.92 > 1.15 -> ROTATE_ALIGN
    tag1, v1, w1, _ = planner.step(0.0, 0.0, -0.35, wps, wps[0], open_pts, 0.15, 0.75, 1.0, 0.12, 0.50)
    assert tag1 == "ROTATE_ALIGN" and v1 == 0.0 and w1 > 0.5

    # Heading rotates to +0.57 rad -> alpha = 1.00 rad (in hysteresis band 0.85 < 1.00 <= 1.15) -> stays ROTATE_ALIGN
    tag2, v2, w2, _ = planner.step(0.0, 0.0, 0.57, wps, wps[0], open_pts, 0.15, 0.75, 1.1, 0.12, 0.50)
    assert tag2 == "ROTATE_ALIGN" and v2 == 0.0 and w2 > 0.5

    # Heading rotates to +0.85 rad -> alpha = 0.72 rad <= 0.85 -> cleanly exits to ASTAR_TRACK
    tag3, v3, w3, _ = planner.step(0.0, 0.0, 0.85, wps, wps[0], open_pts, 0.15, 0.75, 1.2, 0.12, 0.50)
    assert tag3 == "ASTAR_TRACK" and v3 > 0.05 and w3 > 0.3


def test_open_corner_rl_astar_steering_cancellation_guard():
    """In open static corners (no semantic/dynamic hazards), opposing 4-Ch RL must not cancel A* turning."""
    ctrl = object.__new__(RecoveryController)
    clk = _FakeClock(100.0)
    ctrl.get_clock = lambda: clk
    ctrl.get_logger = lambda: _FakeLogger()
    ctrl.pub_cmd_vel = _FakePub()
    ctrl.pub_system_status = _FakePub()
    ctrl.pub_dock_trigger = _FakePub()
    ctrl.state = SystemState.BACKTRACKING_HYBRID
    ctrl.fault_reason = "HEARTBEAT_TIMEOUT"
    ctrl.last_heartbeat_time = _FakeClockTime(90.0)  # disconnected
    ctrl.current_gas_level = 0.0
    ctrl.gas_threshold = 0.40
    ctrl.recovery_strategy = "proposed_rl"
    ctrl.enable_phase2b_envelope = True
    ctrl.is_phase2b = True
    ctrl.enable_cbf_safety_shield = True
    ctrl.enable_dynamic_tracker = False
    ctrl.enable_spatiotemporal_dynamic_control = False
    ctrl.enable_semantic_astar_cost = False
    ctrl.enable_dynamic_headon_hold = False
    ctrl.enable_lidar_slip_residual = False
    ctrl.enable_scan_matching = False
    ctrl.use_semantic_rl_policy = True
    ctrl.use_aruco_docking = True
    ctrl.v_max = 0.15
    ctrl.w_max = 0.75
    ctrl.cbf_v_min = -0.08
    ctrl.min_effective_linear_vel = 0.025
    ctrl.min_effective_angular_vel = 0.08
    ctrl.wp_reach_radius = 0.12
    ctrl.docking_dist_th = 0.50
    ctrl.alpha_valve_deadband = 0.02
    ctrl.alpha_max_step_base = 0.15
    ctrl.alpha_max_step_sem_gain = 0.10
    ctrl.odom_initialized = True
    ctrl.current_x = -1.20
    ctrl.current_y = -1.29
    ctrl.current_theta = 0.0
    ctrl.actual_v = 0.05
    ctrl.actual_w = 0.0
    ctrl.last_cmd_v = 0.05
    ctrl.last_cmd_w = 0.0
    ctrl.recovery_step_count = 10
    ctrl._prev_front_min = 0.55
    ctrl._prev_front_time = 99.9
    ctrl._prev_alpha_rl = 0.70
    ctrl._prev_escape_count = 0
    ctrl._rl_cooldown_until = 0.0
    ctrl._rl_lockout_anchor = None
    ctrl._rl_lockout_until = 0.0
    ctrl._dynamic_hold_until = 0.0
    ctrl._dynamic_hold_cooldown_until = 0.0
    ctrl._icp_section_ms_total = 0.0
    ctrl._icp_section_ms_max = 0.0
    ctrl._icp_section_count = 0
    ctrl._icp_section_last_log = 0.0
    ctrl._icp_run_count = 0
    ctrl._icp_skip_count = 0
    ctrl.icp_degenerate = False
    ctrl.latest_scan_pts = None
    ctrl.latest_scan_stamp_sec = 100.0
    ctrl.latest_raw_ranges = [0.60] * 360
    ctrl.latest_scan_spike_ratio = 0.0
    ctrl.latest_scan_angle_min = 0.0
    ctrl.latest_scan_angle_increment = 2.0 * math.pi / 360.0
    ctrl.latest_dynamic_tracks = []
    ctrl.latest_dynamic_ch3 = None
    ctrl.dynamic_tracker = None
    ctrl.crossing_scheduler = None
    ctrl.cbf_shield = None
    ctrl.latest_cbf_result = None
    ctrl.semantic_cache = SemanticObjectCache()
    ctrl.start_pose = Waypoint(0.0, 0.0, 0.0)
    ctrl.waypoint_stack = collections.deque([ctrl.start_pose, Waypoint(-0.80, -0.54, 0.0)])
    ctrl.active_target_wp = ctrl.waypoint_stack[-1]

    # Stub planner returning sharp open-corner left turn, and stub 4-Ch RL opposing it
    stub_planner = SimpleNamespace(
        last_clearances=(0.55, 0.65, 0.65, 0.80),
        last_used_tight_pass=False,
        escape_count=0,
        _repeat_escape_count=0,
        step=lambda **kwargs: ("ASTAR_TRACK", 0.08, 0.75, (-0.80, -0.54)),
    )
    stub_rl = SimpleNamespace(
        patch_channels=4,
        last_ch123_peak=0.0,
        predict=lambda **kwargs: (0.15, -0.10),
        observe=lambda **kwargs: None,
    )
    ctrl.local_planner = cast(Any, stub_planner)
    ctrl.context_rl_policy = cast(Any, stub_rl)

    ctrl.control_loop()
    assert len(ctrl.pub_cmd_vel.msgs) == 1
    cmd = ctrl.pub_cmd_vel.msgs[0]
    assert cmd.angular.z >= 0.44, f"Expected preserved left corner turn >=0.44, got {cmd.angular.z:.3f}"
    assert 0.04 <= cmd.linear.x <= 0.10, f"Expected corner-regulated speed, got {cmd.linear.x:.3f}"


def _make_minimal_recovery_controller_for_aruco(state: str):
    ctrl = object.__new__(RecoveryController)
    ctrl._route_localizer = None      # as __init__ leaves it when enable_route_localizer is off
    clk = _FakeClock(200.0)
    ctrl._fake_clock = clk
    ctrl.get_clock = lambda: clk
    ctrl.get_logger = lambda: _FakeLogger()
    ctrl.pub_cmd_vel = _FakePub()
    ctrl.pub_system_status = _FakePub()
    ctrl.pub_dock_trigger = _FakePub()
    ctrl.state = state
    ctrl.previous_state = SystemState.BACKTRACKING_HYBRID
    ctrl.fault_reason = "HEARTBEAT_TIMEOUT"
    ctrl.last_heartbeat_time = _FakeClockTime(199.9)
    ctrl.current_gas_level = 0.0
    ctrl.gas_threshold = 0.40
    ctrl.gas_stale_timeout = 2.0
    ctrl.gas_stale_triggers = False
    ctrl.last_gas_time = None
    ctrl.heartbeat_timeout = 3.0
    ctrl.clear_stack_on_link_restore = False
    ctrl.reset_corr_on_episode = True
    ctrl.docking_dist_th = 0.50
    ctrl.aruco_timeout = 12.0
    ctrl.aruco_start_time = _FakeClockTime(195.0)
    ctrl.aruco_docking_complete = False
    ctrl.odom_initialized = True
    ctrl.raw_odom_x = -0.36
    ctrl.raw_odom_y = -0.26
    ctrl.raw_odom_theta = 0.2
    ctrl.current_x = -0.36
    ctrl.current_y = -0.26
    ctrl.current_theta = 0.2
    ctrl.corr_x = 0.0
    ctrl.corr_y = 0.0
    ctrl.corr_th = 0.0
    ctrl.scan_match_count = 0
    ctrl.latest_scan_pts = None
    ctrl.latest_raw_ranges = []
    ctrl.start_pose = Waypoint(0.0, 0.0, 0.0)
    ctrl.start_scan_pts = None
    ctrl.waypoint_stack = collections.deque([ctrl.start_pose])
    ctrl.active_target_wp = None
    ctrl.recovery_strategy = "proposed_rl"
    ctrl.enable_teleop_rl_warmup = False
    ctrl.local_planner = None
    ctrl.context_rl_policy = None
    ctrl.dynamic_tracker = None
    ctrl.cbf_shield = None
    ctrl.crossing_scheduler = None
    ctrl.semantic_cache = SemanticObjectCache()
    ctrl.latest_dynamic_tracks = []
    ctrl.latest_dynamic_ch3 = None
    ctrl._link_restored_timer = None
    return ctrl


def test_heartbeat_restore_cancels_aruco_docking_and_ignores_stale_complete():
    """Restoring heartbeat during ARUCO_DOCKING must publish /aruco/dock_trigger=False and reject stale complete."""
    ctrl = _make_minimal_recovery_controller_for_aruco(SystemState.ARUCO_DOCKING)

    # First control_loop tick starts link restoration timer
    ctrl._fake_clock._sec = 200.0
    ctrl.last_heartbeat_time = _FakeClockTime(199.95)
    ctrl.control_loop()
    assert ctrl.state == SystemState.ARUCO_DOCKING

    # After > 1.2s of steady heartbeat, transitions to NORMAL_TELEOP and cancels ArUco docking
    ctrl._fake_clock._sec = 201.4
    ctrl.last_heartbeat_time = _FakeClockTime(201.35)
    ctrl.control_loop()

    assert ctrl.state == SystemState.NORMAL_TELEOP
    assert len(ctrl.pub_dock_trigger.msgs) >= 1
    assert ctrl.pub_dock_trigger.msgs[-1].data is False

    # Stale /aruco/dock_complete arriving after returning to NORMAL_TELEOP must be ignored
    stale = Bool()
    stale.data = True
    ctrl.cb_dock_complete(stale)
    assert ctrl.state == SystemState.NORMAL_TELEOP
    assert ctrl.aruco_docking_complete is False


def test_aruco_backup_timeout_cancels_docking():
    """Backup timeout in ARUCO_DOCKING must also emit /aruco/dock_trigger=False."""
    ctrl = _make_minimal_recovery_controller_for_aruco(SystemState.ARUCO_DOCKING)
    ctrl._fake_clock._sec = 215.0
    ctrl.last_heartbeat_time = _FakeClockTime(190.0)  # still disconnected
    ctrl.aruco_start_time = _FakeClockTime(200.0)     # elapsed = 15s > 12s
    ctrl.control_loop()

    assert ctrl.state == SystemState.MISSION_COMPLETE
    assert len(ctrl.pub_dock_trigger.msgs) == 1
    assert ctrl.pub_dock_trigger.msgs[0].data is False


def test_aruco_docking_node_stops_immediately_on_false_trigger_and_retriggers():
    """aruco_docking.py must immediately stop search rotation on False trigger and allow re-triggering."""
    node = object.__new__(ArUcoDockingNode)
    clk = _FakeClock(50.0)
    node.get_clock = lambda: clk
    node.get_logger = lambda: _FakeLogger()
    node.pub_cmd_vel = _FakePub()
    node.pub_complete = _FakePub()
    node.pub_debug_img = _FakePub()
    node.docking_active = False
    node.docking_complete = False
    node.dock_trigger_time = None
    node.consecutive_aligned_frames = 0
    node.required_aligned_frames = 10
    node.search_sweep_direction = 1.0
    node.w_search = 0.18
    node.search_timeout = 10.0
    node.marker_id = 0
    node.camera_calibrated = False
    node.fallback_camera_matrix = np.eye(3, dtype=np.float64)
    node.fallback_dist_coeffs = np.zeros((5, 1), dtype=np.float64)
    node.camera_rotation = 0
    node.aruco_detector = SimpleNamespace(detectMarkers=lambda gray: ([], None, []))
    node.bridge = SimpleNamespace(
        imgmsg_to_cv2=lambda msg, desired_encoding='bgr8': np.zeros((32, 32, 3), dtype=np.uint8),
        cv2_to_imgmsg=lambda img, encoding='bgr8': img,
    )

    # 1) Start docking trigger -> active and sweeps when marker absent
    msg_on = Bool()
    msg_on.data = True
    node.cb_trigger(msg_on)
    assert node.docking_active is True
    node.cb_image(object())
    assert len(node.pub_cmd_vel.msgs) == 1
    assert abs(node.pub_cmd_vel.msgs[-1].angular.z - 0.18) < 1e-6

    # 2) Cancel trigger (False) -> immediately deactivates and publishes Twist(0, 0)
    msg_off = Bool()
    msg_off.data = False
    node.cb_trigger(msg_off)
    assert node.docking_active is False
    assert node.docking_complete is False
    assert node.dock_trigger_time is None
    assert len(node.pub_cmd_vel.msgs) == 2
    stop_cmd = node.pub_cmd_vel.msgs[-1]
    assert isinstance(stop_cmd, Twist)
    assert stop_cmd.linear.x == 0.0 and stop_cmd.angular.z == 0.0

    # 3) Subsequent camera frames must NOT spin the robot or emit dock_complete even past 10s
    clk._sec = 65.0
    node.cb_image(object())
    assert len(node.pub_cmd_vel.msgs) == 2
    assert len(node.pub_complete.msgs) == 0

    # 4) Redundant False when already inactive must NOT spam /cmd_vel (preserves teleop)
    node.cb_trigger(msg_off)
    assert len(node.pub_cmd_vel.msgs) == 2

    # 5) Re-triggering True for a subsequent recovery works cleanly
    node.docking_complete = True  # even if an earlier mission had completed
    node.cb_trigger(msg_on)
    assert node.docking_active is True
    assert node.docking_complete is False


def test_aruco_docking_rejects_zero_camera_info_and_scales_intrinsics():
    """cb_camera_info must ignore uncalibrated all-zero K and scale intrinsics across resolutions."""
    node = object.__new__(ArUcoDockingNode)
    node.get_logger = lambda: _FakeLogger()
    node.camera_matrix = None
    node.dist_coeffs = None
    node.camera_calibrated = False
    node.camera_info_width = 0
    node.camera_info_height = 0
    node.fallback_width = 640
    node.fallback_height = 480
    node._invalid_cam_info_warned = False
    node.fallback_camera_matrix = np.array(
        [[530.0, 0.0, 320.0], [0.0, 530.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64
    )
    node.fallback_dist_coeffs = np.zeros((5, 1), dtype=np.float64)

    # 1) Uncalibrated camera_info (K=zeros, D=[]) must be ignored
    zero_info = SimpleNamespace(k=[0.0] * 9, d=[], width=0, height=0)
    node.cb_camera_info(zero_info)
    assert node.camera_calibrated is False
    assert node.camera_matrix is None

    # 2) Fallback intrinsics auto-scale to 320x240 when image is half resolution
    k_320, d_320 = node._get_effective_intrinsics(320, 240)
    assert math.isclose(k_320[0, 0], 265.0, abs_tol=1e-6)
    assert math.isclose(k_320[1, 1], 265.0, abs_tol=1e-6)
    assert math.isclose(k_320[0, 2], 160.0, abs_tol=1e-6)
    assert math.isclose(k_320[1, 2], 120.0, abs_tol=1e-6)
    assert d_320.shape[0] == 5

    # 3) Valid 640x480 camera_info is accepted and auto-scaled if a 320x240 frame arrives
    valid_info = SimpleNamespace(
        k=[530.0, 0.0, 320.0, 0.0, 530.0, 240.0, 0.0, 0.0, 1.0],
        d=[0.0, 0.0, 0.0, 0.0, 0.0],
        width=640,
        height=480,
    )
    node.cb_camera_info(valid_info)
    assert node.camera_calibrated is True
    k_640, _ = node._get_effective_intrinsics(640, 480)
    assert math.isclose(k_640[0, 0], 530.0, abs_tol=1e-6)
    assert math.isclose(k_640[0, 2], 320.0, abs_tol=1e-6)

    k_half, _ = node._get_effective_intrinsics(320, 240)
    assert math.isclose(k_half[0, 0], 265.0, abs_tol=1e-6)
    assert math.isclose(k_half[0, 2], 160.0, abs_tol=1e-6)
