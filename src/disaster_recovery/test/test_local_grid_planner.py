#!/usr/bin/env python3
"""
Unit tests for Proposed Layer-2 Planner:
- RollingLocalGrid ray-carving, recentering, and C-space inflation
- 8-connected 2D A* obstacle-detour planning around concave walls
- Unstuck reverse-and-pivot escape trigger
- Topological breadcrumb shortcutting & safe arrival handoff
"""

import collections
import math
import time
import types
import numpy as np
import pytest

import disaster_recovery.local_grid_planner as lgp
from disaster_recovery.local_grid_planner import (
    RollingLocalGrid,
    ProposedRecoveryPlanner,
    astar_2d,
)
from disaster_recovery.recovery_controller import Waypoint


def test_rolling_grid_recenter_and_ray_carving():
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.10, inflation_radius_m=0.15)
    pts = np.column_stack((np.full(20, 1.25), np.linspace(-0.25, 0.25, 20))).astype(np.float32)
    grid.update_scan(0.0, 0.0, 0.0, pts)

    ix, iy = grid.world_to_grid(1.25, 0.05)
    assert grid.in_bounds(ix, iy)
    assert grid.occ[ix, iy] > 0.8

    # Move robot 1.5m along +y and ensure recentering preserves obstacle location
    grid.update_scan(0.0, 1.5, 0.0, None)
    ix2, iy2 = grid.world_to_grid(1.25, 0.05)
    assert grid.in_bounds(ix2, iy2)
    assert grid.occ[ix2, iy2] > 0.6


def test_astar_2d_detours_u_shaped_barrier():
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.10, inflation_radius_m=0.15)
    grid._recenter(0.0, 0.0)

    # Build a concave barrier blocking direct path from (0, 0) to (1.8, 0)
    barrier_x = np.concatenate([
        np.full(15, 0.9),
        np.linspace(0.3, 0.9, 10),
        np.linspace(0.3, 0.9, 10),
    ])
    barrier_y = np.concatenate([
        np.linspace(-0.7, 0.7, 15),
        np.full(10, 0.7),
        np.full(10, -0.7),
    ])
    pts = np.column_stack((barrier_x, barrier_y)).astype(np.float32)
    grid.update_scan(0.0, 0.0, 0.0, pts)

    hard_blocked, soft_cost = grid.build_cost_maps(0.0, 0.0)
    s_ij = grid.world_to_grid(0.0, 0.0)
    g_ij = grid.world_to_grid(1.8, 0.0)

    path, cost = astar_2d(hard_blocked, soft_cost, s_ij, g_ij)
    assert path is not None and cost < float("inf")
    assert path[0] == s_ij and path[-1] == g_ij
    # Verify path physically routes outside y = +/-0.7 barrier
    world_ys = [grid.grid_to_world(ix, iy)[1] for ix, iy in path]
    assert max(abs(y) for y in world_ys) > 0.75


def test_planner_blocks_forward_ramming_and_triggers_unstuck_escape():
    planner = ProposedRecoveryPlanner(unstuck_window_sec=2.0, unstuck_min_disp_m=0.06)
    stack = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    start_pose = stack[0]

    # Obstacle wall dead ahead at 0.16m (left side slightly wider than right)
    wall_y = np.linspace(-0.35, 0.10, 15)
    wall_pts = np.column_stack((np.full_like(wall_y, 0.16), wall_y)).astype(np.float32)

    tag, v, w, _ = planner.step(
        rx=1.5, ry=0.0, rth=0.0,
        waypoint_stack=stack, start_pose=start_pose,
        scan_pts=wall_pts, v_max=0.20, w_max=0.65,
        now_sec=10.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert v <= 0.0  # Must NEVER command positive velocity into 0.16m obstacle

    # Simulate stalling at the same pose across unstuck window -> triggers ESCAPE
    tag2, v2, w2, _ = planner.step(
        rx=1.51, ry=0.0, rth=0.0,
        waypoint_stack=stack, start_pose=start_pose,
        scan_pts=wall_pts, v_max=0.20, w_max=0.65,
        now_sec=12.5, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag2 == "ESCAPE"
    assert v2 < 0.0  # Clear rear -> backs out smoothly


def test_planner_shortcut_and_arrival_handoff():
    planner = ProposedRecoveryPlanner()
    # Straight open hallway breadcrumbs from (0,0) to (2.5,0)
    stack = collections.deque([
        Waypoint(0.0, 0.0, 0.0),
        Waypoint(0.8, 0.0, 0.0),
        Waypoint(1.6, 0.0, 0.0),
        Waypoint(2.4, 0.0, 0.0),
    ])
    start_pose = stack[0]

    # Clear hallway walls on sides at y=+/-1.2m so rays carve observed free space
    side_x = np.linspace(-2.5, 1.5, 25)
    scan_pts = np.vstack([
        np.column_stack((side_x, np.full_like(side_x, 1.2))),
        np.column_stack((side_x, np.full_like(side_x, -1.2))),
        np.column_stack((np.full(10, 3.0), np.linspace(-1.0, 1.0, 10))),
    ]).astype(np.float32)

    # Robot facing -pi (toward base camp (0,0)) from (2.2, 0.0)
    tag, v, w, subgoal = planner.step(
        rx=2.2, ry=0.0, rth=math.pi,
        waypoint_stack=stack, start_pose=start_pose,
        scan_pts=scan_pts, v_max=0.20, w_max=0.65,
        now_sec=1.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag == "ASTAR_TRACK"
    assert v > 0.15
    assert subgoal is not None and subgoal[0] < 2.2

    # Near base camp -> ARRIVED
    stack_home = collections.deque([start_pose])
    tag_end, v_end, _, _ = planner.step(
        rx=0.25, ry=0.0, rth=math.pi,
        waypoint_stack=stack_home, start_pose=start_pose,
        scan_pts=scan_pts, v_max=0.20, w_max=0.65,
        now_sec=5.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag_end == "ARRIVED"
    assert v_end == 0.0


def test_narrow_indoor_gap_beside_rock_and_cross_wall_guard():
    planner = ProposedRecoveryPlanner()  # defaults: 6.6m, 0.05m res, 0.10m inflation

    # 0.85m wide corridor (y=-0.10..0.75) with a 0.18m-radius rock at (0.0, 0.42)
    # Bottom gap = (0.42-0.18) - (-0.10) = 0.34m; test even tighter 0.28m gap (y=-0.04..0.75, bottom=0.28m)
    xs = np.linspace(-1.5, 1.5, 80)
    angs = np.linspace(-math.pi, math.pi, 48, endpoint=False)
    pts_world = np.vstack([
        np.column_stack((xs, np.full_like(xs, -0.04))),
        np.column_stack((xs, np.full_like(xs, 0.75))),
        np.column_stack((0.18 * np.cos(angs), 0.42 + 0.18 * np.sin(angs))),
    ])
    # Convert to robot frame at (-0.6, 0.12, yaw=0)
    pts_robot = (pts_world - np.array([-0.6, 0.12])).astype(np.float32)
    planner.observe(-0.6, 0.12, 0.0, pts_robot)

    hard, soft = planner.grid.build_cost_maps(-0.6, 0.12)
    stack = [Waypoint(-2.0, -0.5, 0.0)] + [Waypoint(-0.8 + 0.35 * k, 0.25, 0.0) for k in range(6)]
    path, chosen_idx = planner._plan_topological_astar(-0.6, 0.12, stack, hard, soft)
    assert path is not None and chosen_idx is not None
    assert chosen_idx != 0  # Must NOT jump/fallback blindly across room wall to idx=0


def test_front_pin_emits_negative_unpin_velocity():
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    # Wall at 0.12m directly in front while rear is completely open
    wall_y = np.linspace(-0.20, 0.20, 15)
    scan_pts = np.column_stack((np.full_like(wall_y, 0.12), wall_y)).astype(np.float32)
    tag, v, w, _ = planner.step(
        rx=1.5, ry=0.0, rth=0.0,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=scan_pts, v_max=0.20, w_max=0.65,
        now_sec=1.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag == "ESCAPE"
    assert v < 0.0
    # Centered reverse: symmetric dead-end walls cancel the steer term (0.40 * (r_clr - l_clr) == 0)
    assert abs(w) <= 0.02
    assert planner.last_stuck_reason == "DEADEND_REVERSE"


def test_sub_lidar_plinth_virtual_obstacle_detour():
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(0.0, 2.0, 0.0), Waypoint(0.0, 0.2, 0.0)])
    # Open 2D LiDAR (everything > 0.5m)
    angs = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    open_scan = np.column_stack((1.8 * np.cos(angs), 1.8 * np.sin(angs))).astype(np.float32)

    # First forward tick records heading dir (facing +y, yaw=pi/2)
    tag1, v1, _, _ = planner.step(
        rx=0.0, ry=0.0, rth=math.pi / 2.0,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=open_scan, v_max=0.20, w_max=0.65,
        now_sec=0.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag1 == "ASTAR_TRACK" and v1 > 0.05

    # Simulate physical stall (no displacement after unstuck_window_sec)
    tag_esc, v_esc, _, _ = planner.step(
        rx=0.01, ry=0.01, rth=math.pi / 2.0,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=open_scan, v_max=0.20, w_max=0.65,
        now_sec=3.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag_esc == "ESCAPE" and v_esc < 0.0

    # After escape finishes, robot has backed up slightly and should detour laterally around virtual barrier
    tag_detour, _, _, subgoal = planner.step(
        rx=0.01, ry=-0.12, rth=math.pi / 2.0,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=open_scan, v_max=0.20, w_max=0.65,
        now_sec=5.5, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag_detour in ("ASTAR_TRACK", "ROTATE_ALIGN")
    assert subgoal is not None and abs(subgoal[0]) > 0.10


def test_narrow_gap_stall_does_not_seal_corridor_with_virtual_barrier():
    planner = ProposedRecoveryPlanner(unstuck_window_sec=2.0, unstuck_min_disp_m=0.06)
    stack = collections.deque([Waypoint(-1.5, 0.0, 0.0), Waypoint(1.5, 0.0, 0.0)])

    # 0.30m narrow pinch visible on 2D LiDAR (walls/rock at y = +/-0.15m in robot frame, open ahead)
    xs = np.linspace(-0.5, 1.5, 30)
    pinch_scan = np.vstack([
        np.column_stack((xs, np.full_like(xs, 0.15))),
        np.column_stack((xs, np.full_like(xs, -0.15))),
    ]).astype(np.float32)

    planner.step(
        rx=0.0, ry=0.0, rth=math.pi,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=pinch_scan, v_max=0.20, w_max=0.65,
        now_sec=0.0, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    # Trigger displacement stall inside narrow gap -> should escape WITHOUT sealing the gap
    tag_esc, _, _, _ = planner.step(
        rx=0.01, ry=0.0, rth=math.pi,
        waypoint_stack=stack, start_pose=stack[0],
        scan_pts=pinch_scan, v_max=0.20, w_max=0.65,
        now_sec=2.5, wp_reach_radius=0.10, docking_dist_th=0.45,
    )
    assert tag_esc == "ESCAPE"
    assert len(planner._virtual_obstacles) == 0
    assert len(planner.last_clearances) == 4
    assert isinstance(planner.last_used_tight_pass, bool)


def test_house_corridor_tight_gap_rock_traversal():
    """Verify TB3 passes a 0.31m corridor rock gap without chord-clipping or rock-WP deadlock."""
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    start = Waypoint(-2.0, -0.5, 0.0)
    wps = collections.deque([
        start,
        Waypoint(0.84, 0.08, 0.0),
        Waypoint(0.57, 0.22, 0.0),
        Waypoint(0.28, 0.32, 0.0),
        Waypoint(0.03, 0.39, 0.0),   # buried inside r=0.18m rock at (0.011, 0.389)
        Waypoint(-0.26, 0.34, 0.0),
        Waypoint(-0.56, 0.36, 0.0),
    ])

    def _scan_corridor(rx: float, ry: float, rth: float) -> np.ndarray:
        pts = []
        for k in range(360):
            ang = -math.pi + 2.0 * math.pi * k / 360.0
            ga = rth + ang
            ca, sa = math.cos(ga), math.sin(ga)
            best_t = 3.5
            if sa < -1e-6:
                t = (-0.10 - ry) / sa
                hx = rx + t * ca
                if 0.05 < t < best_t and -4.27 <= hx <= 1.52:
                    best_t = t
            if sa > 1e-6:
                t = (0.85 - ry) / sa
                hx = rx + t * ca
                if 0.05 < t < best_t and -0.12 <= hx <= 2.38:
                    best_t = t
            ocx, ocy = rx - 0.011, ry - 0.389
            b = ocx * ca + ocy * sa
            c = ocx * ocx + ocy * ocy - 0.18 * 0.18
            disc = b * b - c
            if disc >= 0.0:
                t_hit = -b - math.sqrt(disc)
                if 0.05 < t_hit < best_t:
                    best_t = t_hit
            if 0.12 <= best_t <= 3.5:
                pts.append([best_t * math.cos(ang), best_t * math.sin(ang)])
        return np.array(pts, dtype=np.float32)

    rx, ry, rth = -0.60, 0.36, 0.05
    passed = False
    for t_i in range(220):
        sc_pts = _scan_corridor(rx, ry, rth)
        _, v, w, _ = planner.step(rx, ry, rth, wps, start, sc_pts, 0.20, 0.65, t_i * 0.1, 0.10, 0.50)
        rth += w * 0.1
        rx += v * math.cos(rth) * 0.1
        ry += v * math.sin(rth) * 0.1
        dxr, dyr = rx - 0.011, ry - 0.389
        dr = math.hypot(dxr, dyr)
        if dr < 0.27:
            rx = 0.011 + dxr / max(dr, 1e-6) * 0.27
            ry = 0.389 + dyr / max(dr, 1e-6) * 0.27
        if ry < -0.01:
            ry = -0.01
        if rx > -0.12 and ry > 0.76:
            ry = 0.76
        if rx > 0.45:
            passed = True
            break
    assert passed, f"Failed to traverse house corridor gap; stopped at ({rx:.2f}, {ry:.2f})"


def test_axial_sweep_soft_costmap_preemptive_lateral_detour_and_narrow_gate_preserved():
    """
    Verify Step B axial sweep-band soft costmap:
      1) In a wide gauntlet-like corridor, an axial reciprocating obstacle (|d_path . u_hat| >= 0.65)
         projects its sweep band (half-width r_obs + 0.22 m) onto soft_cost ONLY, causing A* to
         proactively detour laterally outside the sweep lane while hard_blocked is bit-identical.
      2) In a narrow corridor, hard_blocked stays untouched so A* never seals the passage.
    """
    from disaster_recovery.dynamic_tracker import TrackedObstacle

    # Wide corridor: y in [-1.25, +1.25], robot at (0.0, 0.0) heading +x toward (2.5, 0.0)
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    xs = np.linspace(-1.0, 3.0, 100)
    wide_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, -1.25))),
        np.column_stack((xs, np.full_like(xs, 1.25))),
    ]).astype(np.float32)
    planner.observe(0.0, 0.0, 0.0, wide_walls)

    wps_wide = collections.deque([
        Waypoint(2.4, 0.0, 0.0),
        Waypoint(1.6, 0.0, 0.0),
        Waypoint(0.8, 0.0, 0.0),
    ])

    # Confirmed axial harmonic track oscillating along x around (1.20, 0.0) with A=0.93 m, omega=0.45
    axial_trk = TrackedObstacle(
        track_id=1,
        x=1.20,
        y=0.0,
        vx=0.41,
        vy=0.0,
        radius=0.21,
        P_4x4=np.diag([0.002, 0.002, 0.01, 0.01]).astype(np.float64),
        last_update_stamp=10.0,
        age=25,
        hits=25,
        is_confirmed=True,
        consecutive_hits=25,
        imm_valid=True,
        imm_u_hat=(1.0, 0.0),
        imm_p_c=(1.20, 0.0),
        imm_amp=0.93,
        imm_omega=0.45,
        imm_phi=0.0,
        imm_t_ref=10.0,
        imm_mu_cv=0.02,
        imm_mu_harm=0.98,
        imm_sigma_h0=0.03,
        imm_sigma_omega=0.02,
    )

    hard_base, soft_base = planner.grid.build_cost_maps(0.0, 0.0, waypoint_list=list(wps_wide))
    hard_dyn, soft_dyn = planner.grid.build_cost_maps(
        0.0, 0.0, dynamic_obstacles=[axial_trk], waypoint_list=list(wps_wide)
    )

    # Hard costmap MUST be bit-exact identical (soft cost ONLY)
    assert np.array_equal(hard_base, hard_dyn), "Axial sweep projection must never modify hard_blocked"

    # Soft cost along centerline of sweep segment [0.27, 2.13] must be elevated
    ix_mid, iy_mid = planner.grid.world_to_grid(1.20, 0.0)
    ix_end, iy_end = planner.grid.world_to_grid(1.95, 0.0)
    assert float(soft_dyn[ix_mid, iy_mid]) > 1.5
    assert float(soft_dyn[ix_end, iy_end]) > 1.5
    # Outside sweep band (|y| > r_obs + 0.22 = 0.43 m), soft cost stays near zero
    ix_out, iy_out = planner.grid.world_to_grid(1.20, 0.60)
    assert float(soft_dyn[ix_out, iy_out]) == 0.0

    # A* path with axial sweep soft cost must detour laterally outside sweep band
    s_ij = planner.grid.world_to_grid(0.0, 0.0)
    g_ij = planner.grid.world_to_grid(2.4, 0.0)
    path_base, _ = astar_2d(hard_base, soft_base, s_ij, g_ij, max_expansions=10000)
    path_dyn, _ = astar_2d(hard_dyn, soft_dyn, s_ij, g_ij, max_expansions=10000)
    assert path_base is not None and path_dyn is not None

    ys_base = [abs(planner.grid.grid_to_world(ix, iy)[1]) for ix, iy in path_base]
    ys_dyn = [abs(planner.grid.grid_to_world(ix, iy)[1]) for ix, iy in path_dyn]
    assert max(ys_base) < 0.20
    assert max(ys_dyn) >= 0.42, f"Expected A* lateral detour >= 0.42 m outside sweep band, got {max(ys_dyn):.3f} m"
    assert max(ys_dyn) > max(ys_base) + 0.25

    # Planner step() should also emit a laterally steered subgoal
    tag, v_cmd, w_cmd, subgoal = planner.step(
        rx=0.0, ry=0.0, rth=0.0,
        waypoint_stack=wps_wide, start_pose=wps_wide[0],
        scan_pts=wide_walls, v_max=0.20, w_max=0.65,
        now_sec=10.0, wp_reach_radius=0.10, docking_dist_th=0.45,
        dynamic_obstacles=[axial_trk],
    )
    assert tag == "ASTAR_TRACK" and subgoal is not None
    assert abs(subgoal[1]) > 0.15, f"Expected pre-emptive lateral subgoal offset, got y={subgoal[1]:.3f}"

    # 2) Narrow corridor (total width 0.64 m: y in [-0.32, +0.32]) must NEVER be sealed
    planner_narrow = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    narrow_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, -0.32))),
        np.column_stack((xs, np.full_like(xs, 0.32))),
    ]).astype(np.float32)
    planner_narrow.observe(0.0, 0.0, 0.0, narrow_walls)
    hard_n_base, _ = planner_narrow.grid.build_cost_maps(0.0, 0.0, waypoint_list=list(wps_wide))
    hard_n_dyn, soft_n_dyn = planner_narrow.grid.build_cost_maps(
        0.0, 0.0, dynamic_obstacles=[axial_trk], waypoint_list=list(wps_wide)
    )
    assert np.array_equal(hard_n_base, hard_n_dyn)
    sn_ij = planner_narrow.grid.world_to_grid(0.0, 0.0)
    gn_ij = planner_narrow.grid.world_to_grid(2.4, 0.0)
    path_narrow, _ = astar_2d(hard_n_dyn, soft_n_dyn, sn_ij, gn_ij, max_expansions=10000)
    assert path_narrow is not None, "Soft axial sweep band must never block a narrow corridor"


def test_stepB4_axial_sweep_band_blocks_diagonal_subgoal_penetration():
    """
    Verify Step B-4 (a): in a gauntlet-like wide corridor with an axial reciprocating cylinder
    (r=0.18 m -> band_half_w=0.52 m, w_band=3.8 > max_soft=3.6), hard_blocked stays bit-identical
    while _extract_safe_subgoal refuses diagonal chords penetrating the rail and maintains >= 0.48 m
    lateral clearance across both curved bypass checks and closed-loop traversal.
    """
    from disaster_recovery.dynamic_tracker import TrackedObstacle

    def _chord_min_dist_to_rail(
        x0: float, y0: float, x1: float, y1: float, ax: float, ay: float, bx: float, by: float
    ) -> float:
        abx, aby = bx - ax, by - ay
        ab2 = max(abx * abx + aby * aby, 1e-6)
        best = float("inf")
        for a in np.linspace(0.0, 1.0, 101):
            cx = x0 + float(a) * (x1 - x0)
            cy = y0 + float(a) * (y1 - y0)
            t = min(1.0, max(0.0, ((cx - ax) * abx + (cy - ay) * aby) / ab2))
            best = min(best, math.hypot(cx - (ax + t * abx), cy - (ay + t * aby)))
        return best

    # Gauntlet top corridor: baffle_ne at y=1.50, outer north wall at y=4.30;
    # dyn_obs_1 sweeps x in [0.567, 2.433] along y=2.65 with r=0.18 m.
    xs = np.linspace(-1.0, 4.0, 125)
    world_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, 1.50))),
        np.column_stack((xs, np.full_like(xs, 4.30))),
    ]).astype(np.float32)

    def _scan_from(rx: float, ry: float, rth: float) -> np.ndarray:
        dx = world_walls[:, 0] - rx
        dy = world_walls[:, 1] - ry
        d = np.hypot(dx, dy)
        m = (d >= 0.13) & (d <= 3.5)
        ca, sa = math.cos(-rth), math.sin(-rth)
        lx = dx[m] * ca - dy[m] * sa
        ly = dx[m] * sa + dy[m] * ca
        return np.column_stack((lx, ly)).astype(np.float32)

    ax, ay, bx = 1.50 - 0.933, 2.65, 1.50 + 0.933
    gauntlet_trk = TrackedObstacle(
        track_id=1,
        x=1.50,
        y=2.65,
        vx=0.42,
        vy=0.0,
        radius=0.18,
        P_4x4=np.diag([0.002, 0.002, 0.01, 0.01]).astype(np.float64),
        last_update_stamp=10.0,
        age=25,
        hits=25,
        is_confirmed=True,
        consecutive_hits=25,
        imm_valid=True,
        imm_u_hat=(1.0, 0.0),
        imm_p_c=(1.50, 2.65),
        imm_amp=0.933,
        imm_omega=0.45,
        imm_phi=0.0,
        imm_t_ref=10.0,
        imm_mu_cv=0.01,
        imm_mu_harm=0.99,
        imm_sigma_h0=0.03,
        imm_sigma_omega=0.02,
    )
    wps = [
        Waypoint(-1.0, 2.65, math.pi),
        Waypoint(0.0, 2.65, math.pi),
        Waypoint(1.2, 2.65, math.pi),
        Waypoint(2.4, 2.65, math.pi),
    ]

    # 1) Costmap checks: hard_blocked bit-identical, centerline w_band=3.8 > 3.6, core > 3.6, outside == 0
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    rx0, ry0, rth0 = 3.05, 2.65, math.pi
    planner.observe(rx0, ry0, rth0, _scan_from(rx0, ry0, rth0))
    hard_base, _ = planner.grid.build_cost_maps(rx0, ry0, waypoint_list=wps)
    hard_dyn, soft_dyn = planner.grid.build_cost_maps(
        rx0, ry0, dynamic_obstacles=[gauntlet_trk], waypoint_list=wps
    )
    assert np.array_equal(hard_base, hard_dyn), "Axial sweep band must NEVER modify hard_blocked"
    c_ix, c_iy = planner.grid.world_to_grid(1.50, 2.65)
    assert float(soft_dyn[c_ix, c_iy]) > 3.70, f"Expected w_band ~3.8 at rail center, got {soft_dyn[c_ix, c_iy]:.3f}"
    k_ix, k_iy = planner.grid.world_to_grid(1.50, 2.65 + 0.44)
    assert float(soft_dyn[k_ix, k_iy]) > 0.80, (
        f"Expected elevated axial band soft_cost at 0.44 m, got {soft_dyn[k_ix, k_iy]:.3f}"
    )
    assert planner.grid._last_axial_core_mask is not None and bool(planner.grid._last_axial_core_mask[k_ix, k_iy])
    o_ix, o_iy = planner.grid.world_to_grid(1.50, 2.65 + 0.56)
    assert float(soft_dyn[o_ix, o_iy]) == 0.0, (
        f"Expected 0 soft_cost outside 0.52 m band, got {soft_dyn[o_ix, o_iy]:.3f}"
    )

    def _chord_min_lat_along_rail(
        x0: float, y0: float, x1: float, y1: float, ax: float, ay: float, bx: float
    ) -> float:
        best = float("inf")
        for a in np.linspace(0.0, 1.0, 101):
            cx = x0 + float(a) * (x1 - x0)
            cy = y0 + float(a) * (y1 - y0)
            if ax <= cx <= bx:
                best = min(best, abs(cy - ay))
        return best

    # 2) Direct _extract_safe_subgoal check on a curved path bending around the sweep rail body:
    #    From (2.52, 2.73) curving out to (2.52, 3.17) and west along (2.04, 3.17), a naive chord
    #    to (2.04, 3.17) slices across the rail body x in [2.04, 2.433] at dy ~ 0.16 m;
    #    _extract_safe_subgoal must reject that chord and stay >= 0.48 m clear along the rail body.
    curved_pts_w = [
        (2.52, 2.73),
        (2.52, 2.81),
        (2.52, 2.89),
        (2.52, 2.97),
        (2.52, 3.05),
        (2.52, 3.13),
        (2.48, 3.17),
        (2.40, 3.17),
        (2.32, 3.17),
        (2.24, 3.17),
        (2.16, 3.17),
        (2.08, 3.17),
        (2.00, 3.17),
    ]
    curved_ij = [planner.grid.world_to_grid(wx, wy) for wx, wy in curved_pts_w]
    sub_curved = planner._extract_safe_subgoal(curved_ij, hard_dyn, soft_dyn)
    chord_lat_curved = _chord_min_lat_along_rail(
        curved_pts_w[0][0], curved_pts_w[0][1], sub_curved[0], sub_curved[1], ax, ay, bx
    )
    assert chord_lat_curved >= 0.48, (
        f"_extract_safe_subgoal diagonally penetrated rail body: chord_lat={chord_lat_curved:.3f} m < 0.48 m, "
        f"sub={sub_curved}"
    )

    # 3) Full closed-loop rollout approaching from outside the band (3.10, 2.65) -> (0.0, 2.65):
    #    Robot path along the sweep segment x in [ax, bx] AND every outside-band subgoal chord
    #    crossing x in [ax, bx] must maintain >= 0.48 m lateral clearance without stalling.
    planner_cl = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    rx, ry, rth = 3.10, 2.65, math.pi
    wps_cl = collections.deque([
        Waypoint(0.0, 2.65, math.pi),
        Waypoint(1.2, 2.65, math.pi),
        Waypoint(2.4, 2.65, math.pi),
    ])
    min_lateral_along_rail = float("inf")
    min_chord_along_rail = float("inf")
    reached = False
    for step_i in range(220):
        sc = _scan_from(rx, ry, rth)
        tag, v_cmd, w_cmd, sub = planner_cl.step(
            rx=rx,
            ry=ry,
            rth=rth,
            waypoint_stack=wps_cl,
            start_pose=wps_cl[0],
            scan_pts=sc,
            v_max=0.20,
            w_max=0.65,
            now_sec=10.0 + step_i * 0.10,
            wp_reach_radius=0.15,
            docking_dist_th=0.35,
            dynamic_obstacles=[gauntlet_trk],
        )
        assert tag != "ESCAPE", f"Unexpected ESCAPE at step {step_i} ({rx:.2f}, {ry:.2f})"
        if tag == "ARRIVED":
            reached = True
            break
        assert sub is not None
        if abs(ry - 2.65) >= 0.50 or rx > bx:
            cl = _chord_min_lat_along_rail(rx, ry, sub[0], sub[1], ax, ay, bx)
            if math.isfinite(cl):
                min_chord_along_rail = min(min_chord_along_rail, cl)
        if ax <= rx <= bx:
            min_lateral_along_rail = min(min_lateral_along_rail, abs(ry - 2.65))
        rth += w_cmd * 0.10
        rx += v_cmd * math.cos(rth) * 0.10
        ry += v_cmd * math.sin(rth) * 0.10
        if math.hypot(rx - 0.0, ry - 2.65) < 0.28:
            reached = True
            break

    assert reached, f"Failed to reach goal around gauntlet axial sweep; ended at ({rx:.2f}, {ry:.2f})"
    assert min_lateral_along_rail >= 0.48, (
        f"Closed-loop trajectory along rail violated >= 0.48 m lateral clearance: {min_lateral_along_rail:.3f} m"
    )
    assert min_chord_along_rail >= 0.48, (
        f"Subgoal chord along rail penetrated within 0.48 m: {min_chord_along_rail:.3f} m"
    )


def test_stepB4_inside_axial_band_clean_lateral_escape_and_narrow_corridor_unblocked():
    """
    Verify Step B-4 (b):
      1) When the robot is ALREADY inside the 0.52 m axial sweep band at detection time
         (dead center, laterally offset, or pinned against a wall on one side), _extract_safe_subgoal
         and step() never return an empty subgoal or stall/deadlock in place; the robot smoothly
         exits laterally into the clear side lane.
      2) In a 0.64 m narrow corridor, hard_blocked is untouched and both A* and closed-loop step()
         traverse cleanly without budget exhaustion or corridor sealing.
    """
    from disaster_recovery.dynamic_tracker import TrackedObstacle

    xs = np.linspace(-1.0, 4.0, 125)
    wide_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, 1.50))),
        np.column_stack((xs, np.full_like(xs, 4.30))),
    ]).astype(np.float32)

    def _scan_walls(walls_arr: np.ndarray, rx: float, ry: float, rth: float) -> np.ndarray:
        dx = walls_arr[:, 0] - rx
        dy = walls_arr[:, 1] - ry
        d = np.hypot(dx, dy)
        m = (d >= 0.13) & (d <= 3.5)
        ca, sa = math.cos(-rth), math.sin(-rth)
        return np.column_stack((dx[m] * ca - dy[m] * sa, dx[m] * sa + dy[m] * ca)).astype(np.float32)

    gauntlet_trk = TrackedObstacle(
        track_id=2,
        x=1.00,
        y=2.65,
        vx=0.40,
        vy=0.0,
        radius=0.18,
        P_4x4=np.diag([0.002, 0.002, 0.01, 0.01]).astype(np.float64),
        last_update_stamp=10.0,
        age=25,
        hits=25,
        is_confirmed=True,
        consecutive_hits=25,
        imm_valid=True,
        imm_u_hat=(1.0, 0.0),
        imm_p_c=(1.50, 2.65),
        imm_amp=0.933,
        imm_omega=0.45,
        imm_phi=0.0,
        imm_t_ref=10.0,
        imm_mu_cv=0.01,
        imm_mu_harm=0.99,
        imm_sigma_h0=0.03,
        imm_sigma_omega=0.02,
    )

    # 1) Inside-band start poses: center (dy=0.0), +0.15 m, +0.30 m, and -0.10 m with south wall at y=2.25
    asym_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, 2.25))),
        np.column_stack((xs, np.full_like(xs, 4.30))),
    ]).astype(np.float32)
    inside_cases = [
        ("center", wide_walls, 1.90, 2.65),
        ("offset_pos_015", wide_walls, 1.90, 2.80),
        ("offset_pos_030", wide_walls, 1.90, 2.95),
        ("south_wall_cross_center", asym_walls, 1.90, 2.55),
    ]
    for case_name, walls_arr, sx0, sy0 in inside_cases:
        planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
        rx, ry, rth = sx0, sy0, math.pi
        wps = collections.deque([
            Waypoint(0.0, 2.65, math.pi),
            Waypoint(1.0, 2.65, math.pi),
        ])
        exited_band = False
        for step_i in range(120):
            sc = _scan_walls(walls_arr, rx, ry, rth)
            tag, v_cmd, w_cmd, sub = planner.step(
                rx=rx,
                ry=ry,
                rth=rth,
                waypoint_stack=wps,
                start_pose=wps[0],
                scan_pts=sc,
                v_max=0.20,
                w_max=0.65,
                now_sec=10.0 + step_i * 0.10,
                wp_reach_radius=0.15,
                docking_dist_th=0.35,
                dynamic_obstacles=[gauntlet_trk],
            )
            assert tag in ("ASTAR_TRACK", "ROTATE_ALIGN", "ARRIVED"), (
                f"[{case_name}] Stalled/escaped inside axial band at step {step_i}: tag={tag}"
            )
            assert sub is not None, f"[{case_name}] Empty subgoal inside axial band at step {step_i}"
            assert math.hypot(sub[0] - rx, sub[1] - ry) >= 0.06, (
                f"[{case_name}] Subgoal stuck at robot position ({rx:.2f}, {ry:.2f}) -> {sub}"
            )
            if step_i == 0:
                # First subgoal must already point away from the rail centerline
                assert abs(sub[1] - 2.65) > abs(ry - 2.65) + 0.08, (
                    f"[{case_name}] Initial escape subgoal did not move laterally outward: ry={ry:.2f}, sub={sub}"
                )
            rth += w_cmd * 0.10
            rx += v_cmd * math.cos(rth) * 0.10
            ry += v_cmd * math.sin(rth) * 0.10
            if abs(ry - 2.65) >= 0.48:
                exited_band = True
                break
        assert exited_band, f"[{case_name}] Failed to exit 0.52 m axial band cleanly; ended at ({rx:.2f}, {ry:.2f})"

    # 2) Narrow corridor (0.64 m wide: y in [2.33, 2.97]) must NEVER be sealed by w_band or band_half_w
    narrow_walls = np.vstack([
        np.column_stack((xs, np.full_like(xs, 2.33))),
        np.column_stack((xs, np.full_like(xs, 2.97))),
    ]).astype(np.float32)
    planner_n = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    rx, ry, rth = 2.80, 2.65, math.pi
    wps_n = collections.deque([
        Waypoint(0.20, 2.65, math.pi),
        Waypoint(1.40, 2.65, math.pi),
    ])
    planner_n.observe(rx, ry, rth, _scan_walls(narrow_walls, rx, ry, rth))
    h_base, _ = planner_n.grid.build_cost_maps(rx, ry, waypoint_list=list(wps_n))
    h_dyn, s_dyn = planner_n.grid.build_cost_maps(
        rx, ry, dynamic_obstacles=[gauntlet_trk], waypoint_list=list(wps_n)
    )
    assert np.array_equal(h_base, h_dyn), "Narrow corridor hard_blocked must stay bit-identical"
    path_n, _ = astar_2d(
        h_dyn,
        s_dyn,
        planner_n.grid.world_to_grid(rx, ry),
        planner_n.grid.world_to_grid(0.40, 2.65),
        max_expansions=10000,
    )
    assert path_n is not None and len(path_n) > 0, "A* must traverse 0.64 m narrow corridor within budget"

    traversed_narrow = False
    for step_i in range(180):
        sc = _scan_walls(narrow_walls, rx, ry, rth)
        tag, v_cmd, w_cmd, sub = planner_n.step(
            rx=rx,
            ry=ry,
            rth=rth,
            waypoint_stack=wps_n,
            start_pose=wps_n[0],
            scan_pts=sc,
            v_max=0.20,
            w_max=0.65,
            now_sec=10.0 + step_i * 0.10,
            wp_reach_radius=0.15,
            docking_dist_th=0.35,
            dynamic_obstacles=[gauntlet_trk],
        )
        assert tag != "ESCAPE", f"Narrow corridor sealed/escaped at step {step_i} ({rx:.2f}, {ry:.2f})"
        if tag == "ARRIVED" or rx < 0.55:
            traversed_narrow = True
            break
        rth += w_cmd * 0.10
        rx += v_cmd * math.cos(rth) * 0.10
        ry += v_cmd * math.sin(rth) * 0.10
    assert traversed_narrow, f"Failed to traverse narrow corridor; ended at ({rx:.2f}, {ry:.2f})"


def test_empty_semantic_lists_identical_to_none_and_zero_overhead():
    """Verify semantic_obstacles=[] and semantic_hazards=[] match None bit-for-bit."""
    pts = np.column_stack((np.full(15, 1.15), np.linspace(-0.20, 0.20, 15))).astype(np.float32)

    grid_none = RollingLocalGrid(size_m=6.0, resolution_m=0.10, inflation_radius_m=0.15)
    grid_empty = RollingLocalGrid(size_m=6.0, resolution_m=0.10, inflation_radius_m=0.15)
    grid_none.update_scan(0.0, 0.0, 0.0, pts)
    grid_empty.update_scan(0.0, 0.0, 0.0, pts)

    hb_none, sc_none = grid_none.build_cost_maps(
        0.0, 0.0, semantic_obstacles=None, semantic_hazards=None
    )
    hb_empty, sc_empty = grid_empty.build_cost_maps(
        0.0, 0.0, semantic_obstacles=[], semantic_hazards=[]
    )
    assert np.array_equal(hb_none, hb_empty)
    assert np.array_equal(sc_none, sc_empty)

    planner_none = ProposedRecoveryPlanner()
    planner_empty = ProposedRecoveryPlanner()
    planner_none.replan_period_sec = 0.0
    planner_none.replan_displacement_m = 0.0
    planner_empty.replan_period_sec = 0.0
    planner_empty.replan_displacement_m = 0.0
    wps_none = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(1.2, 0.0, 0.0), Waypoint(2.2, 0.0, 0.0)])
    wps_empty = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(1.2, 0.0, 0.0), Waypoint(2.2, 0.0, 0.0)])

    res_none = planner_none.step(
        rx=2.0, ry=0.0, rth=math.pi,
        waypoint_stack=wps_none, start_pose=wps_none[0], scan_pts=pts,
        v_max=0.20, w_max=0.65, now_sec=5.0, wp_reach_radius=0.15, docking_dist_th=0.35,
        semantic_obstacles=None, semantic_hazards=None,
    )
    res_empty = planner_empty.step(
        rx=2.0, ry=0.0, rth=math.pi,
        waypoint_stack=wps_empty, start_pose=wps_empty[0], scan_pts=pts,
        v_max=0.20, w_max=0.65, now_sec=5.0, wp_reach_radius=0.15, docking_dist_th=0.35,
        semantic_obstacles=[], semantic_hazards=[],
    )
    assert res_none == res_empty
    assert planner_none.last_path_ij == planner_empty.last_path_ij
    assert planner_none._astar_cache_maps is not None and planner_empty._astar_cache_maps is not None
    assert np.array_equal(planner_none._astar_cache_maps[0], planner_empty._astar_cache_maps[0])
    assert np.array_equal(planner_none._astar_cache_maps[1], planner_empty._astar_cache_maps[1])


# --- #52: characterisation of branches no scenario reaches, before refactor stage S2 splits them -------------------
# Expected values were recorded from 9546ad9 and are compared to 1e-12; bit identity is the replay gate's job.

def _pinned(value):
    """An expected number, or tuple of numbers, compared to 1e-12; None stays None."""
    return None if value is None else pytest.approx(value, rel=1e-12, abs=1e-12)


class _TickingClock:
    """perf_counter stand-in: advances a fixed step on every read and counts the reads."""

    def __init__(self, step_s: float) -> None:
        self.t = 1000.0
        self.step_s = step_s
        self.reads = 0

    def __call__(self) -> float:
        self.reads += 1
        self.t += self.step_s
        return self.t


def _planner_at_origin(disks=(), walls=(), **kwargs):
    """A planner whose 6 m grid is centred on the world origin (cell (75, 75)) and cost maps built around (0, 0).

    ``disks`` holds (x, y, r_in, r_out): cells whose centre lies r_in..r_out m from (x, y) become occupied.
    ``walls`` holds (x0, x1, y0, y1): cells whose centre lies in that box become occupied.
    """
    planner = ProposedRecoveryPlanner(**kwargs)
    grid = planner.grid
    grid._recenter(0.0, 0.0)
    cx = (grid.origin_ix + np.arange(grid.n) + 0.5) * grid.res
    cy = (grid.origin_iy + np.arange(grid.n) + 0.5) * grid.res
    for x, y, r_in, r_out in disks:
        d = np.hypot(cx[:, None] - x, cy[None, :] - y)
        grid.occ[(d >= r_in) & (d <= r_out)] = 1.0
    for x0, x1, y0, y1 in walls:
        grid.occ[np.ix_((cx >= x0) & (cx <= x1), (cy >= y0) & (cy <= y1))] = 1.0
    hard, soft = grid.build_cost_maps(0.0, 0.0)
    return planner, hard, soft


def _waypoints(points):
    return [Waypoint(x, y, 0.0) for x, y in points]


def _plan(planner, hard, soft, points, **kwargs):
    """_plan_topological_astar from (0, 0), by default with budgets far too large to cut any search short."""
    kwargs.setdefault("deadline", time.perf_counter() + 60.0)
    kwargs.setdefault("fallback_budget_sec", 1.0)
    return planner._plan_topological_astar(0.0, 0.0, _waypoints(points), hard, soft, **kwargs)


def _path_summary(result):
    path, idx = result
    return (idx, None) if path is None else (idx, len(path), path[0], path[-1])


def test_astar_empty_list_and_expired_deadline():
    """#52: no breadcrumbs gives (None, None); a deadline already past skips pass A and goes to the fallback.

    The expired deadline stops the candidate loop before any A* search, so the fallback's first choice, the
    trailing breadcrumb m-2 = 1, is planned within the fallback budget.
    """
    planner, hard, soft = _planner_at_origin()
    assert _plan(planner, hard, soft, []) == (None, None)
    result = _plan(
        planner, hard, soft, [(-1.0, 0.5), (0.8, 0.6), (1.4, -0.4)],
        allow_shortcuts=False, deadline=time.perf_counter() - 1.0,
    )
    assert _path_summary(result) == (1, 21, (75, 75), (95, 90))


def test_astar_trailing_breadcrumbs_outside_rejoin_radius():
    """#52: the last two breadcrumbs stay candidates outside the rejoin radius as long as they are inside the grid.

    With shortcut_rejoin_dist_m = 0.8 m, both lie 1.5 m away; the stack top sits on an occupied blob. (a) m-2 is
    free, so pass A plans to it. (b) With m-2 buried too, pass A sets the blocked top aside and pass B plans to the
    nearest free cell beside it.
    """
    points = [(-5.0, 0.0), (1.5, 0.0), (1.2, 0.9)]
    planner, hard, soft = _planner_at_origin([(1.2, 0.9, 0.0, 0.12)], shortcut_rejoin_dist_m=0.8)
    assert hard[planner.grid.world_to_grid(1.2, 0.9)]  # precondition: the stack top is blocked
    assert _path_summary(_plan(planner, hard, soft, points)) == (1, 38, (75, 75), (112, 75))
    planner, hard, soft = _planner_at_origin(
        [(1.2, 0.9, 0.0, 0.12), (1.5, 0.0, 0.0, 0.12)], shortcut_rejoin_dist_m=0.8
    )
    assert _path_summary(_plan(planner, hard, soft, points)) == (2, 41, (75, 75), (108, 94))


def test_astar_pass_b_relaxes_buried_stack_top():
    """#52: pass B moves a buried stack top to the nearest free cell within 0.60 m (15 cells) and plans to it.

    A 0.32 m occupied disk around the top blocks every cell within 6 cells of it, so the free cell lies on ring 7;
    breadcrumb 0 is outside the grid, so pass A has only the blocked top to look at.
    """
    planner, hard, soft = _planner_at_origin([(1.2, 0.0, 0.0, 0.32)])
    top = planner.grid.world_to_grid(1.2, 0.0)
    assert top == (105, 75)
    assert planner._nearest_free_cell(hard, top, max_radius_cells=6) is None  # precondition: buried past 6 cells
    assert _path_summary(_plan(planner, hard, soft, [(-4.0, 0.0), (1.2, 0.0)])) == (1, 44, (75, 75), (111, 82))


def test_astar_fallback_projects_far_breadcrumb():
    """#52: with every breadcrumb outside the grid, the fallback projects m-2 = 4 onto the grid and plans to it.

    Breadcrumb 4 at (5, 3) m is scaled by 2.65 / 5 onto (2.65, 1.59) m; the fallback order (m-2, m-3, m-5, m-1)
    tries it first.
    """
    planner, hard, soft = _planner_at_origin()
    points = [(-9.0, 1.0), (-8.0, -3.0), (7.0, 6.0), (-6.0, 6.0), (5.0, 3.0), (0.5, -7.0)]
    assert _path_summary(_plan(planner, hard, soft, points)) == (4, 67, (75, 75), (141, 114))


def test_astar_returns_none_when_everything_blocked():
    """#52: a closed ring of rock 0.30-0.36 m around the robot leaves every breadcrumb unreachable."""
    planner, hard, soft = _planner_at_origin([(0.0, 0.0, 0.30, 0.36)])
    points = [(-1.5, 0.0), (1.0, 1.0), (1.5, -0.5)]
    assert not any(hard[planner.grid.world_to_grid(x, y)] for x, y in points)  # precondition: the goals are free
    assert _plan(planner, hard, soft, points) == (None, None)


def test_nearest_free_cell_and_project_into_grid():
    """#52: the two goal-relaxation helpers on hand-made masks and points."""
    planner = ProposedRecoveryPlanner()
    planner.grid._recenter(0.0, 0.0)
    free = np.zeros((150, 150), dtype=bool)
    block = free.copy()
    block[38:43, 48:53] = True
    assert planner._nearest_free_cell(free, (40, 50)) == (40, 50)
    assert planner._nearest_free_cell(block, (40, 50)) == (37, 50)  # ring 3: the first of the four cells 3 away
    assert planner._nearest_free_cell(np.ones((150, 150), dtype=bool), (40, 50), max_radius_cells=2) is None
    assert planner._nearest_free_cell(free, (0, 0)) == (1, 1)  # clipped one cell inside the edge
    assert planner._project_into_grid(0.0, 0.0, 1.0, 0.5) == (100, 87)
    assert planner._project_into_grid(0.0, 0.0, 10.0, -4.0) == (141, 48)  # scaled by 2.65 / 10


def test_astar_budget_with_ticking_clock(monkeypatch):
    """#52: under a clock that advances 1 ms per read, the 35 ms plan budget cuts a long detour short.

    A wall at x = 0.45..0.55 m, y = -2.4..2.4 m hides breadcrumb 0 at (1.5, 0) m: given time, A* reaches it the
    long way round. Under the ticking clock its candidate slice is half of the budget, the search stops there, and
    breadcrumb 1 behind the robot is planned within the rest. The number of clock reads pins the bookkeeping.
    """
    planner, hard, soft = _planner_at_origin(walls=[(0.45, 0.55, -2.4, 2.4)])
    points = [(1.5, 0.0), (-0.6, 0.3)]
    assert _path_summary(_plan(planner, hard, soft, points)) == (0, 139, (75, 75), (112, 75))  # precondition
    clock = _TickingClock(0.001)
    # C uses CLOCK_MONOTONIC. test_fast_paths_identical covers real deadlines in both implementations.
    monkeypatch.setattr(lgp.recovery_math, "FAST_PATHS", None)
    monkeypatch.setattr(lgp, "time", types.SimpleNamespace(perf_counter=clock))
    result = planner._plan_topological_astar(0.0, 0.0, _waypoints(points), hard, soft)
    assert _path_summary(result) == (1, 16, (75, 75), (60, 82))
    assert clock.reads == 22


def _tick(planner, stack, now, rx=0.0, ry=0.0, rth=0.0, scan=None, start_pose=None, **kwargs):
    """One planner.step at (rx, ry, rth) with the keywords of the tests above: v_max 0.20, w_max 0.65."""
    return planner.step(
        rx=rx, ry=ry, rth=rth, waypoint_stack=stack, start_pose=start_pose, scan_pts=scan,
        v_max=0.20, w_max=0.65, now_sec=now, wp_reach_radius=0.10, docking_dist_th=0.45, **kwargs,
    )


def _sector_scan(front, left, right, rear):
    """Robot-frame scan with one hit per clearance sector: ahead, 60 deg left, 60 deg right and behind (m)."""
    c, s = math.cos(math.radians(60.0)), math.sin(math.radians(60.0))
    return np.array([[front, 0.0], [left * c, left * s], [right * c, -right * s], [-rear, 0.0]], dtype=np.float32)


def _polar(r, deg):
    return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))


def _check_tick(result, tag, v, w, subgoal):
    assert result[0] == tag
    assert result[1:3] == _pinned((v, w))
    assert result[3] == _pinned(subgoal)


def test_step_empty_stack_arrives_or_reinserts_start():
    """#52: an empty breadcrumb stack falls back to the start pose, or arrives when there is none.

    (a) A start pose 1.3 m away becomes the only breadcrumb and is planned to. (b) Without a start pose the tick
    reports ARRIVED and clears the mode and stuck reason left by earlier ticks.
    """
    planner = ProposedRecoveryPlanner()
    home = Waypoint(1.2, 0.5, 0.0)
    stack: collections.deque = collections.deque()
    result = _tick(planner, stack, 10.0, start_pose=home)
    assert list(stack) == [home]
    _check_tick(result, "ASTAR_TRACK", 0.14142135623730953, 0.65, (0.5, 0.5))

    planner = ProposedRecoveryPlanner()
    planner.planner_mode, planner.last_stuck_reason = "STUCK", "DISP"
    _check_tick(_tick(planner, collections.deque(), 10.0), "ARRIVED", 0.0, 0.0, None)
    assert (planner.planner_mode, planner.last_stuck_reason) == ("NORMAL", "NONE")


def test_step_oscillation_history_edge_cases():
    """#52: the oscillation history restarts when time runs backwards and takes v = w = 0 for a zero time step.

    (a) Three ticks at 10.0-10.2 s, then one at 9.0 s: the history is cleared before the new sample goes in.
    (b) A second tick at the same time stamp, 5 cm and 0.1 rad further on, has no time step to divide by.
    """
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(-2.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    for now in (10.0, 10.1, 10.2):
        _tick(planner, stack, now, start_pose=stack[0])
    assert len(planner._osc_hist) == 3  # precondition
    _tick(planner, stack, 9.0, start_pose=stack[0])
    assert len(planner._osc_hist) == 1
    assert planner._osc_hist[0][0] == _pinned(9.0)

    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(-2.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    _tick(planner, stack, 5.0, start_pose=stack[0])
    _tick(planner, stack, 5.0, rx=0.05, rth=0.1, start_pose=stack[0])
    assert planner._osc_hist[-1] == _pinned((5.0, 0.05, 0.0, 0.1, 0.0, 0.0))


def test_step_repeated_escape_at_same_spot():
    """#52: a second escape where the first one started counts as a repeat.

    The ticks of test_planner_blocks_forward_ramming_and_triggers_unstuck_escape start the first escape at
    (1.51, 0). After it ends, the robot is still there with an open scan and the displacement watchdog fires again:
    the repeat (count 1, odd, sides balanced) flips the turn, reverses for 1.05 s of a 2.25 s escape, and the new
    virtual barrier 0.19 m ahead pushes the oldest of eight live ones out.
    """
    planner = ProposedRecoveryPlanner(unstuck_window_sec=2.0, unstuck_min_disp_m=0.06)
    stack = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    wall_y = np.linspace(-0.35, 0.10, 15)
    wall_pts = np.column_stack((np.full_like(wall_y, 0.16), wall_y)).astype(np.float32)
    _tick(planner, stack, 10.0, rx=1.5, scan=wall_pts, start_pose=stack[0])
    assert _tick(planner, stack, 12.5, rx=1.51, scan=wall_pts, start_pose=stack[0])[0] == "ESCAPE"
    assert planner._repeat_escape_count == 0 and planner._escape_until < 15.0  # precondition: first escape over
    planner._virtual_obstacles = [(-2.0, -2.0 + 0.1 * k, 100.0) for k in range(8)]
    result = _tick(planner, stack, 15.0, rx=1.52, scan=_sector_scan(1.8, 1.8, 1.8, 1.8), start_pose=stack[0])
    _check_tick(result, "ESCAPE", -0.14, -0.2, None)
    assert planner.last_stuck_reason == "DISP"
    assert planner._repeat_escape_count == 1
    assert len(planner._virtual_obstacles) == 8
    assert planner._virtual_obstacles[0] == _pinned((-2.0, -1.9, 100.0))
    assert planner._virtual_obstacles[-1] == _pinned((1.71, 0.0, 24.0))
    assert planner._escape_reverse_dur == _pinned(1.05)
    assert planner._escape_until - 15.0 == _pinned(2.25)
    assert planner._escape_turn_dir == _pinned(-1.0)


def test_step_escape_stall_escalation():
    """#52: an escape without a stall anchor sets one; a stall at escalation 2 with balanced sides flips the turn.

    (a) An escape entered with _escape_stall_since unset records time, place and heading. (b) 0.8 s later at the
    same pose the stall escalates (2 -> 3), extends the escape by 0.75 s and, both sides open and equal, reverses
    the turn; the escalated escape pivots at w_max while creeping forward.
    """
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(-1.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    scan = _sector_scan(1.8, 1.8, 1.8, 1.8)
    planner._escape_start, planner._escape_until = 10.0, 11.5
    assert planner._escape_stall_since is None  # precondition
    result = _tick(planner, stack, 10.0, rx=1.0, rth=0.3, scan=scan, start_pose=stack[0])
    _check_tick(result, "ESCAPE", -0.14, 0.2, None)
    assert planner._escape_stall_since == _pinned(10.0)
    assert planner._escape_stall_xy == _pinned((1.0, 0.0))
    assert planner._escape_stall_th == _pinned(0.3)

    planner._escape_escalation_level = 2
    result = _tick(planner, stack, 10.8, rx=1.0, rth=0.3, scan=scan, start_pose=stack[0])
    _check_tick(result, "ESCAPE", 0.06, -0.65, None)
    assert planner._escape_turn_dir == _pinned(-1.0)
    assert planner._escape_escalation_level == 3
    assert planner._escape_until == _pinned(12.25)
    assert planner._escape_ext_used == _pinned(0.75)
    assert len(stack) == 2  # the top, 1.0 m away, is kept


def test_step_phase2b_repeat_escape_slow_reverse():
    """#52: Phase 2-B after two repeated escapes.

    (a) The stall that escalates 1 -> 2 pops the stack top 0.7 m away and bans shortcuts for 8 s (#53: only on the
    escalating tick; both sides open and equal, the turn reverses).
    (b) At escalation 0 with the rear open the reverse phase runs at -0.09 m/s instead of -0.14 m/s.
    """
    def escaping(level, stalled_since=None):
        planner = ProposedRecoveryPlanner(phase2b_mode=True)
        planner._repeat_escape_count, planner._escape_escalation_level = 2, level
        planner._escape_start, planner._escape_until = 20.0, 22.0
        if stalled_since is not None:
            planner._escape_stall_since, planner._escape_stall_xy = stalled_since, (1.0, 0.0)
            planner._escape_stall_th = 0.0
        stack = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(1.7, 0.0, 0.0)])
        result = _tick(planner, stack, 20.0, rx=1.0, scan=_sector_scan(1.8, 1.8, 1.8, 1.8), start_pose=stack[0])
        return planner, stack, result

    planner, stack, result = escaping(1, stalled_since=19.2)
    _check_tick(result, "ESCAPE", 0.06, -0.65, None)
    assert planner._escape_escalation_level == 2
    assert len(stack) == 1
    assert planner._no_shortcut_until == _pinned(28.0)

    planner, stack, result = escaping(0)
    _check_tick(result, "ESCAPE", -0.09, 0.2, None)
    assert len(stack) == 2


def test_step_escape_pops_one_breadcrumb_per_escalation():
    """#53: the tick that reaches escalation 2 pops the stack top once; later ticks at that level pop nothing.

    The robot stalls at (1.0, 0) with breadcrumbs 0.6, 0.7 and 0.9 m ahead (none inside the 0.55 m reach prune).
    The escalating tick drops the 0.6 m top. The next two ticks, still at escalation 2 with the stall timer just
    restarted, used to drop the 0.7 m breadcrumb as well (and stop only at 0.9 m > 0.85 m); they must keep it.
    """
    planner = ProposedRecoveryPlanner()
    home = Waypoint(-1.0, 0.0, 0.0)
    stack = collections.deque([home, Waypoint(1.9, 0.0, 0.0), Waypoint(1.7, 0.0, 0.0), Waypoint(1.6, 0.0, 0.0)])
    scan = _sector_scan(1.8, 1.8, 1.8, 1.8)
    planner._escape_start, planner._escape_until = 9.0, 11.5
    planner._escape_escalation_level = 1
    planner._escape_stall_since, planner._escape_stall_xy, planner._escape_stall_th = 9.2, (1.0, 0.0), 0.0

    assert _tick(planner, stack, 10.0, rx=1.0, scan=scan, start_pose=home)[0] == "ESCAPE"
    assert planner._escape_escalation_level == 2
    assert [wp.x for wp in stack] == [-1.0, 1.9, 1.7]
    for now in (10.1, 10.2):
        assert _tick(planner, stack, now, rx=1.0, scan=scan, start_pose=home)[0] == "ESCAPE"
        assert planner._escape_escalation_level == 2
        assert [wp.x for wp in stack] == [-1.0, 1.9, 1.7]


def _first_escape_in_corridor(half, speed_at, cbf_max_slack, ticks=80):
    """Drive along walls at y = +-half m, heading +x, at speed_at(tick) m/s whatever the planner commands.

    The planner has the real robot's settings (recovery_params_real.yaml: 4 cm cells, 0.095 m inflation, a 4.5 s
    unstuck window, 0.06 m minimum displacement, Phase 2-B); the robot moves as if the shield or the motors held it
    to that speed. Breadcrumbs lie ahead every 0.6 m, home 3.6 m ahead. Returns (seconds, stuck reason) of the
    first ESCAPE tick, or None after `ticks` ticks at 10 Hz.
    """
    planner = ProposedRecoveryPlanner(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095,
                                      unstuck_window_sec=4.5, unstuck_min_disp_m=0.06, phase2b_mode=True)
    xs = np.arange(-1.0, 4.0, 0.02)
    walls = np.concatenate([np.column_stack([xs, np.full_like(xs, half)]),
                            np.column_stack([xs, np.full_like(xs, -half)])])
    home = Waypoint(3.6, 0.0, 0.0)
    stack = collections.deque([home] + [Waypoint(x, 0.0, 0.0) for x in (3.0, 2.4, 1.8, 1.2, 0.6)])
    rx = 0.0
    for k in range(ticks):
        rel = walls - np.array([rx, 0.0])
        scan = rel[np.hypot(rel[:, 0], rel[:, 1]) < 3.4].astype(np.float32)
        tag = _tick(planner, stack, 10.0 + 0.1 * k, rx=rx, scan=scan, start_pose=home,
                    cbf_intervened=cbf_max_slack > 0.0, cbf_max_slack=cbf_max_slack,
                    applied_v=speed_at(k), applied_w=0.0)[0]
        if tag == "ESCAPE":
            return round(0.1 * k, 1), planner.last_stuck_reason
        rx += 0.1 * speed_at(k)
    return None


@pytest.mark.parametrize("half, cbf_max_slack", [(0.14, 0.0), (0.15, 0.01)])
def test_side_pin_spares_steady_creep_in_narrow_corridor(half, cbf_max_slack):
    """#53: creeping steadily at 0.04 m/s through a 0.28 m corridor, or a 0.30 m one under a CBF lock, is progress.

    The side pin used to demand 0.22 m within 3.0 s (2.5 s under a CBF lock), a 0.073 m/s (0.088 m/s) floor, and
    reversed this creep out of the corridor at 3.0 s (2.5 s). Over 8 s the robot covers 0.32 m and never escapes.
    """
    assert _first_escape_in_corridor(half, lambda k: 0.04, cbf_max_slack) is None


@pytest.mark.parametrize("half, cbf_max_slack, pin_sec", [(0.14, 0.0, 3.0), (0.15, 0.01, 2.5)])
def test_side_pin_fires_when_creep_stops_in_narrow_corridor(half, cbf_max_slack, pin_sec):
    """#53: the same creep stopping after 2 s (0.10 m) is a side pin no later than the pin time after the stop.

    The 4.5 s watchdog cannot catch it before 9 s: its first window ends after 0.10 m of travel.
    """
    escape = _first_escape_in_corridor(half, lambda k: 0.05 if k < 20 else 0.0, cbf_max_slack)
    assert escape is not None
    assert escape[1] == "SIDE_PIN"
    assert escape[0] <= 2.0 + pin_sec


def test_side_pin_fires_on_bounded_reciprocation():
    """#53: rocking +-0.07 m (2 s period) beside a wall 0.12 m away gains no ground after its first swing.

    The 2026-12-01 field stall rocked like this, up to 0.12 m net within a 3 s window, for about 27 s. The side pin
    must fire by 4 s, 3.0 s after the swing's farthest gain; restarting the pin on every 0.06 m of motion would
    restart it on every swing and never fire.
    """
    planner = ProposedRecoveryPlanner()
    fired = None
    for k in range(60):
        t = 0.1 * k
        rx = 1.0 + 0.07 * math.sin(math.pi * t)
        side_pin = planner._step_stuck_detectors(rx, 0.0, 100.0 + t, 0.0, 0.0, 1.0, 0.12)[3]
        if side_pin:
            fired = t
            break
    assert fired is not None
    assert fired <= 4.0


def test_step_front_contact_reason():
    """#52: a front contact held 0.3 s (past 0.20 s, short of the 0.45 s escape) marks the tick STUCK/FRONT_CONTACT.

    A 0.10 m-wide post 0.12 m ahead keeps both side sectors empty, so the narrow dead-end branch cannot
    preempt the mark; the side pin has not lasted 1 s and two samples cannot oscillate, so the pre-stuck
    reason is the front contact.
    """
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
    wall_y = np.linspace(-0.05, 0.05, 15)
    scan = np.column_stack((np.full_like(wall_y, 0.12), wall_y)).astype(np.float32)
    _tick(planner, stack, 1.0, rx=1.5, scan=scan, start_pose=stack[0])
    _tick(planner, stack, 1.3, rx=1.5, scan=scan, start_pose=stack[0])
    assert (planner.planner_mode, planner.last_stuck_reason) == ("STUCK", "FRONT_CONTACT")


def test_step_tight_pass_replan_is_adopted(monkeypatch):
    """#52: when pass 1 finds no path, the tight-inflation pass 2 result is adopted and flagged.

    The instance's A* returns (None, None) on its first call and plans normally on the second, on the tight maps.
    """
    planner = ProposedRecoveryPlanner()
    calls = [0]

    def first_call_fails(*args, **kwargs):
        calls[0] += 1
        if calls[0] == 1:
            return None, None
        return ProposedRecoveryPlanner._plan_topological_astar(planner, *args, **kwargs)

    monkeypatch.setattr(planner, "_plan_topological_astar", first_call_fails)
    stack = collections.deque([Waypoint(1.2, 0.4, 0.0)])
    result = _tick(planner, stack, 10.0, start_pose=Waypoint(-5.0, 0.0, 0.0))
    assert calls[0] == 2
    assert planner.last_used_tight_pass is True
    _check_tick(result, "ASTAR_TRACK", 0.15314097295792223, 0.65, (0.5, 0.42))


def test_step_prunes_buried_stack_top():
    """#52: a stack top within 0.70 m that the scan puts on rock is popped when no shortcut was taken.

    A scan hit marks the top breadcrumb 0.5 m ahead as occupied. A* takes breadcrumb 0, 2 m behind: too far
    (>= 1.35 m) for the shortcut pop, so the buried-top rule removes the top.
    """
    planner = ProposedRecoveryPlanner()
    stack = collections.deque([Waypoint(-2.0, 0.0, 0.0), Waypoint(0.5, 0.0, 0.0)])
    # The rear ray confirms the route to the retained breadcrumb.
    scan = np.array([[0.5, 0.0], [-3.0, 0.0]], dtype=np.float32)
    result = _tick(planner, stack, 10.0, scan=scan, start_pose=stack[0])
    assert planner._last_chosen_idx == 0  # precondition
    assert len(stack) == 1
    _check_tick(result, "ROTATE_ALIGN", 0.0, 0.65, (-0.46, 0.02))


def test_step_astar_failure_fallback_branches(monkeypatch):
    """#52: the tick after A* has failed (on both passes), one case per branch of the fallback.

    Sector clearances in m are (front, left, right, rear); the breadcrumb is at (1.0, -0.3), to the right.
    (a) Open space: drive at the breadcrumb, v capped at 0.65 v_max. (b) Blocked, no latched turn, left wider by
    >= 0.10: turn left. (b') Sides within 0.10: turn toward the breadcrumb. (c) Latched left, right wider by
    > 0.16: switch right. (d) The mirror image. (e) Rear blocked, front >= 0.24: creep forward, turn harder.
    (e') Neither backing nor creeping is safe: pivot in place.
    """
    blocked = "ASTAR_BLOCKED"
    cases = [
        # (front, left, right, rear), heading, latched turn; expected tick, turn, forward heading, reason
        ((1.5, 1.5, 1.5, 1.5), -0.25, None,
         ("ASTAR_TRACK", 0.13, -0.07254939033626742, (1.0, -0.3)), None, -0.25, "NONE"),
        ((0.20, 0.40, 0.25, 1.5), 0.0, None, ("ESCAPE", -0.09, 0.55, None), 1.0, None, blocked),
        ((0.20, 0.40, 0.35, 1.5), 0.0, None, ("ESCAPE", -0.09, -0.55, None), -1.0, None, blocked),
        ((0.20, 0.25, 0.45, 1.5), 0.0, 1.0, ("ESCAPE", -0.09, -0.55, None), -1.0, None, blocked),
        ((0.20, 0.45, 0.25, 1.5), 0.0, -1.0, ("ESCAPE", -0.09, 0.55, None), 1.0, None, blocked),
        ((0.30, 0.40, 0.40, 0.12), 0.0, None, ("ESCAPE", 0.055, -0.65, None), -1.0, None, blocked),
        ((0.30, 0.40, 0.40, 0.20), 0.0, None, ("ESCAPE", 0.0, -0.55, None), -1.0, None, blocked),
    ]
    for sectors, rth, latched, tick, turn, forward, reason in cases:
        planner = ProposedRecoveryPlanner()
        monkeypatch.setattr(planner, "_plan_topological_astar", lambda *args, **kwargs: (None, None))
        planner._fallback_turn_dir = latched
        stack = collections.deque([Waypoint(-2.0, 0.0, 0.0), Waypoint(1.0, -0.3, 0.0)])
        _check_tick(_tick(planner, stack, 10.0, rth=rth, scan=_sector_scan(*sectors), start_pose=stack[0]), *tick)
        assert planner._fallback_turn_dir == _pinned(turn)
        assert planner._last_fwd_pose_dir == _pinned(forward)
        assert planner.last_stuck_reason == reason


def test_step_front_pin_pivot_while_tracking():
    """#52: with an A* path but an obstacle within 0.165 m ahead, the tick pivots instead of driving.

    (a) The subgoal lies 0.70 rad left, at least 0.25 rad off, so the pivot follows it, although a hit 0.17 m away
    at 80 deg makes the left sector the narrower one. (b) The subgoal lies 0.20 rad right, within 0.25 rad, so the
    wider sector decides: left, against the subgoal side. (c) With the obstacle within 0.14 m and 0.30 m free
    behind, the pivot also backs off at -0.06 m/s.
    """
    cases = [
        # robot-frame scan hits, breadcrumb y, subgoal at least 0.25 rad off; expected tick
        ([(0.15, -0.10), _polar(0.17, 80.0), (-3.0, 0.0)], 0.8, True, ("ROTATE_ALIGN", 0.0, 0.55, (0.5, 0.42))),
        ([(0.15, 0.10), _polar(0.17, -60.0), (-3.0, 0.0)], -0.1, False, ("ROTATE_ALIGN", 0.0, 0.55, (0.5, -0.1))),
        ([(0.13, 0.10), (-0.30, 0.0)], 0.0, True, ("ROTATE_ALIGN", -0.06, -0.55, (0.34, -0.1))),
    ]
    for hits, goal_y, steep, tick in cases:
        planner = ProposedRecoveryPlanner()
        stack = collections.deque([Waypoint(1.5, goal_y, 0.0)])
        scan = np.array(hits, dtype=np.float32)
        result = _tick(planner, stack, 10.0, scan=scan, start_pose=Waypoint(-5.0, 0.0, 0.0))
        sub = planner.last_subgoal
        assert planner.last_clearances[0] < 0.165 and sub is not None  # precondition: front pin with an A* path
        assert (abs(math.atan2(sub[1], sub[0])) >= 0.25) == steep  # precondition: which pivot rule applies
        _check_tick(result, *tick)


def test_step_budget_with_ticking_clock(monkeypatch):
    """#52: one replanning tick under a clock that advances 1 ms per read.

    A wall at x = 0.25..0.35 m across the grid has a 0.16 m gap at y = 0: closed at the normal 0.085 m inflation,
    open at the tight 0.058 m. Pass 1 searches the near side until its 35 ms (and its fallback's 5 ms) run out;
    pass 2, on the tight maps, threads the gap before the 65 ms total runs out, and its path is adopted.
    """
    planner, _, _ = _planner_at_origin(walls=[(0.25, 0.35, -3.0, -0.09), (0.25, 0.35, 0.09, 3.0)])
    clock = _TickingClock(0.001)
    # C uses CLOCK_MONOTONIC. test_fast_paths_identical covers real deadlines in both implementations.
    monkeypatch.setattr(lgp.recovery_math, "FAST_PATHS", None)
    monkeypatch.setattr(lgp, "time", types.SimpleNamespace(perf_counter=clock))
    stack = collections.deque([Waypoint(0.7, 0.0, 0.0)])
    result = _tick(planner, stack, 10.0, start_pose=Waypoint(-5.0, 0.0, 0.0))
    _check_tick(result, "ASTAR_TRACK", 0.1987767469347238, 0.19365013705431738, (0.18, 0.02))
    assert planner.last_used_tight_pass is True
    assert clock.reads == 64


def test_cost_maps_rare_branches():
    """#52: build_cost_maps on inputs the scenarios never produce.

    (a) A semantic obstacle, a hazard and a parked track 10 m away lie outside the grid and are skipped; a track
    leaving the grid at x = 2.7 m keeps a sweep band whose middle and far probe points lie outside it, and with no
    breadcrumbs the band direction runs from the robot to the sweep centre. (b) The same track unconfirmed adds
    nothing. (c) An explicit path direction (1, 0) sets the band direction. (d) Two breadcrumbs on one spot give
    no tangent, so the direction runs from the robot to the first of them.
    """
    from disaster_recovery.dynamic_tracker import TrackedObstacle

    def track(x, vx, confirmed=True):
        return TrackedObstacle(
            track_id=1, x=x, y=0.5, vx=vx, vy=0.0, radius=0.18,
            P_4x4=np.diag([0.002, 0.002, 0.01, 0.01]).astype(np.float64),
            last_update_stamp=10.0, age=25, hits=25, is_confirmed=confirmed,
        )

    def maps(**kwargs):
        grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
        grid._recenter(0.0, 0.0)
        hard, soft = grid.build_cost_maps(0.0, 0.0, **kwargs)
        core = grid._last_axial_core_mask
        flags = (int(hard.sum()), grid._last_axial_band_active, None if core is None else int(core.sum()))
        return flags, (float(soft.sum()), float(soft.max()))

    far = [(10.0, 0.0, 0.1)]
    flags, soft = maps(
        semantic_obstacles=far, semantic_hazards=far, dynamic_obstacles=[track(10.0, 0.0), track(2.7, 0.6)]
    )
    assert flags == (0, True, 200)
    assert soft == _pinned((649.0906982421875, 3.799999952316284))

    flags, soft = maps(dynamic_obstacles=[track(2.7, 0.6, confirmed=False)])
    assert flags == (0, False, None)
    assert soft == _pinned((0.0, 0.0))

    flags, soft = maps(dynamic_obstacles=[track(1.0, 0.4)], path_dir=(1.0, 0.0))
    assert flags == (0, True, 500)
    assert soft == _pinned((1542.1336669921875, 3.799999952316284))

    flags, soft = maps(
        dynamic_obstacles=[track(1.0, 0.4)], waypoint_list=[Waypoint(1.0, 1.0, 0.0), Waypoint(1.0, 1.0, 0.0)]
    )
    assert flags == (0, True, 500)
    assert soft == _pinned((1542.1336669921875, 3.799999952316284))


@pytest.mark.parametrize("phase2b", [False, True])
def test_update_scan_gives_the_same_grids_whatever_their_memory_layout(phase2b: bool) -> None:
    # update_scan writes the ray-carved cells through flat views of the grids (#52, Task 19): grids that are not
    # C-contiguous must come out of it bit for bit as C-contiguous ones do, across a recenter too.
    angles = np.linspace(-math.pi, math.pi, 90, endpoint=False)
    ranges = 0.6 + 1.4 * (0.5 + 0.5 * np.sin(3.0 * angles))
    pts = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles))).astype(np.float32)
    grids = [RollingLocalGrid(size_m=6.0, resolution_m=0.10, inflation_radius_m=0.15, phase2b_mode=phase2b)
             for _ in range(2)]
    for grid in grids:
        grid.update_scan(0.0, 0.0, 0.0, pts)
    grids[1].occ = np.asfortranarray(grids[1].occ)
    grids[1].observed_free = np.asfortranarray(grids[1].observed_free)
    for rx, ry, rth in ((0.05, 0.0, 0.1), (0.4, 0.3, 0.5), (0.45, 0.3, 0.6)):
        for grid in grids:
            grid.update_scan(rx, ry, rth, pts)
    for name in ("occ", "observed_free"):
        c_grid, other = getattr(grids[0], name), getattr(grids[1], name)
        assert other.dtype == c_grid.dtype == np.float32
        assert other.tobytes() == c_grid.tobytes()
