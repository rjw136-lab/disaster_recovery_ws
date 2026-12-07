#!/usr/bin/env python3
"""Regression tests for external review fixes #63 (P1-1, P2-1, P2-5)."""
from collections import deque
import math
import time
from typing import List

import numpy as np

from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_types import Waypoint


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
