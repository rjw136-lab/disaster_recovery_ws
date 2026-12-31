"""TDD tests for deterministic expansion-budget A* planning (Commit 1).

Verifies that when deterministic_astar_budget=True:
1. Wall-clock jitter / adversarial perf_counter jumps cannot alter path, chosen_idx,
   tight-pass selection, or expansion counts.
2. Shortcut candidates cannot starve trailing breadcrumbs under a fixed expansion budget.
3. Pass 2 (tight C-space pass) triggers deterministically without consulting wall clock.
4. Default mode (deterministic_astar_budget=False) preserves existing wall-clock behavior, including a 65 ms budget
   that starts before the first cost map is built.
5. The optional per-tick cap bounds all searches of one tick together, fallbacks included (#107).
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any, List, Optional, Tuple

import numpy as np
import pytest
import rclpy

from disaster_recovery import local_grid_planner as lgp
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_controller import RecoveryController
from disaster_recovery.recovery_types import Waypoint


def _build_corridor_scene(planner: ProposedRecoveryPlanner) -> deque:
    """Create a repeatable indoor obstacle map with a blocked shortcut and open return path."""
    # Place walls around y = +/- 0.45 m and a vertical divider wall blocking direct shortcut
    pts: List[List[float]] = []
    for x in np.linspace(-0.2, 2.6, 57):
        pts.append([float(x), 0.50])
        pts.append([float(x), -0.50])
    # Partial baffle at x = 1.1 blocking y in [-0.50, 0.08], forcing detour around +y
    for y in np.linspace(-0.48, 0.08, 15):
        pts.append([1.10, float(y)])
    scan_world = np.asarray(pts, dtype=np.float32)
    rx, ry, rth = 2.0, 0.0, math.pi
    c, s = math.cos(-rth), math.sin(-rth)
    dx = scan_world[:, 0] - rx
    dy = scan_world[:, 1] - ry
    scan_body = np.column_stack((c * dx - s * dy, s * dx + c * dy)).astype(np.float32)
    planner.observe(rx, ry, rth, scan_body)
    return deque(
        [
            Waypoint(0.0, 0.0, 0.0),
            Waypoint(0.6, 0.22, 0.0),
            Waypoint(1.1, 0.28, 0.0),
            Waypoint(1.5, 0.22, 0.0),
            Waypoint(1.85, 0.05, 0.0),
        ]
    )


def test_deterministic_mode_invariant_to_adversarial_wall_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    """Adversarial perf_counter jumps (+5.0 s per call) must NOT change deterministic A* output."""
    p_normal = ProposedRecoveryPlanner()
    p_normal.configure_deterministic_astar_budget(
        enabled=True,
        max_expansions_total=12000,
        max_expansions_per_candidate=4000,
    )
    wps_normal = _build_corridor_scene(p_normal)
    _, _, path_ref, idx_ref, _, _ = p_normal._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps_normal, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )
    exp_ref = p_normal.last_astar_expansions
    tight_ref = p_normal.last_used_tight_pass
    assert path_ref is not None and len(path_ref) > 0
    assert idx_ref is not None
    assert exp_ref > 0

    # Now make time.perf_counter jump +5.0 seconds on EVERY single call!
    ticks = {"t": 100.0}

    def adversarial_perf_counter() -> float:
        ticks["t"] += 5.0
        return ticks["t"]

    monkeypatch.setattr(lgp.time, "perf_counter", adversarial_perf_counter)

    p_jitter = ProposedRecoveryPlanner()
    p_jitter.configure_deterministic_astar_budget(
        enabled=True,
        max_expansions_total=12000,
        max_expansions_per_candidate=4000,
    )
    wps_jitter = _build_corridor_scene(p_jitter)
    _, _, path_jit, idx_jit, _, _ = p_jitter._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps_jitter, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )

    assert path_jit == path_ref
    assert idx_jit == idx_ref
    assert p_jitter.last_used_tight_pass == tight_ref
    assert p_jitter.last_astar_expansions == exp_ref


def test_default_wall_clock_mode_still_times_out_under_clock_jump(monkeypatch: pytest.MonkeyPatch) -> None:
    """Control test: default wall-clock mode (False) still aborts when perf_counter jumps past deadline."""
    ticks = {"t": 100.0}

    def huge_jump() -> float:
        ticks["t"] += 5.0
        return ticks["t"]

    monkeypatch.setattr(lgp.time, "perf_counter", huge_jump)
    p_default = ProposedRecoveryPlanner()
    wps = _build_corridor_scene(p_default)
    _, _, path_ij, idx, _, _ = p_default._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )
    assert path_ij is None and idx is None


def _plan_with_slow_cost_maps(monkeypatch: pytest.MonkeyPatch, cost_map_sec: float) -> Optional[List[Tuple[int, int]]]:
    """Default-mode plan on a fake clock: 3 ms per clock read, plus cost_map_sec inside every cost map build."""
    clock = {"now": 100.0}

    def perf_counter() -> float:
        clock["now"] += 0.003
        return clock["now"]

    planner = ProposedRecoveryPlanner()
    wps = _build_corridor_scene(planner)
    build_cost_maps = planner.grid.build_cost_maps

    def slow_build_cost_maps(*args: Any, **kwargs: Any) -> Any:
        clock["now"] += cost_map_sec
        return build_cost_maps(*args, **kwargs)

    monkeypatch.setattr(planner.grid, "build_cost_maps", slow_build_cost_maps)
    # C uses CLOCK_MONOTONIC. test_fast_paths_identical covers real deadlines in both implementations.
    monkeypatch.setattr(lgp.recovery_math, "FAST_PATHS", None)
    monkeypatch.setattr(lgp.time, "perf_counter", perf_counter)
    path_ij = planner._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )[2]
    return path_ij


def test_default_mode_charges_first_cost_map_to_total_deadline(monkeypatch: pytest.MonkeyPatch) -> None:
    """The 65 ms default budget starts before the first cost map, so a 70 ms build leaves nothing for A*."""
    assert _plan_with_slow_cost_maps(monkeypatch, cost_map_sec=0.0)
    assert _plan_with_slow_cost_maps(monkeypatch, cost_map_sec=0.070) is None


def test_deterministic_mode_never_reads_the_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    """Deterministic planning must not even read perf_counter, so no deadline can creep into its result."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(enabled=True)
    wps = _build_corridor_scene(planner)

    def forbidden_clock() -> float:
        raise AssertionError("deterministic A* read the wall clock")

    monkeypatch.setattr(lgp.time, "perf_counter", forbidden_clock)
    path_ij = planner._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )[2]
    assert path_ij


def test_deterministic_budget_prevents_shortcut_starvation_of_trailing_waypoints() -> None:
    """Blocked early shortcuts must not starve reachable trailing breadcrumbs."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(
        enabled=True,
        max_expansions_total=6000,
        max_expansions_per_candidate=2000,
        shortcut_fraction=0.55,
    )
    # Build an impermeable wall at x=1.0 separating early waypoints from robot at x=2.0
    pts: List[List[float]] = []
    for y in np.linspace(-2.0, 2.0, 100):
        pts.append([1.0, float(y)])
    scan_world = np.asarray(pts, dtype=np.float32)
    rx, ry, rth = 2.0, 0.0, math.pi
    c, s = math.cos(-rth), math.sin(-rth)
    dx = scan_world[:, 0] - rx
    dy = scan_world[:, 1] - ry
    scan_body = np.column_stack((c * dx - s * dy, s * dx + c * dy)).astype(np.float32)
    planner.observe(rx, ry, rth, scan_body)

    wps = deque(
        [
            Waypoint(0.0, 0.0, 0.0),   # unreachable behind full wall
            Waypoint(0.3, 0.2, 0.0),   # unreachable behind full wall
            Waypoint(0.6, -0.2, 0.0),  # unreachable behind full wall
            Waypoint(1.45, 0.0, 0.0),  # reachable trailing m-2
            Waypoint(1.75, 0.0, 0.0),  # reachable trailing m-1
        ]
    )
    _, _, path_ij, chosen_idx, _, _ = planner._step_plan_path(
        rx=2.0, ry=0.0, waypoint_stack=wps, now_sec=12.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )
    assert path_ij is not None and len(path_ij) > 0
    assert chosen_idx in (3, 4)
    # Total expansions must stay bounded by total + fallback cap
    assert planner.last_astar_expansions <= 6000 + planner.deterministic_fallback_expansions


def test_deterministic_pass2_tight_corridor_invariant_to_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    """Tight gap (~0.30 m) requiring Pass 2 must succeed deterministically even under huge clock jumps."""
    ticks = {"t": 0.0}

    def jump_clock() -> float:
        ticks["t"] += 10.0
        return ticks["t"]

    monkeypatch.setattr(lgp.time, "perf_counter", jump_clock)

    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(
        enabled=True,
        max_expansions_total=16000,
        max_expansions_per_candidate=6000,
    )
    # Full-width wall at x=1.0 with narrow opening at y in (-0.08, +0.08):
    # At res=0.04, normal inflation (0.085 m -> 2.125 cells) seals y=0,
    # whereas tight inflation (0.058 m -> 1.45 cells) opens the center cell.
    pts: List[List[float]] = []
    for y in list(np.linspace(-2.9, -0.08, 80)) + list(np.linspace(0.08, 2.9, 80)):
        pts.append([1.0, float(y)])
    scan_world = np.asarray(pts, dtype=np.float32)
    rx, ry, rth = 1.6, 0.0, math.pi
    c, s = math.cos(-rth), math.sin(-rth)
    dx = scan_world[:, 0] - rx
    dy = scan_world[:, 1] - ry
    scan_body = np.column_stack((c * dx - s * dy, s * dx + c * dy)).astype(np.float32)
    planner.observe(rx, ry, rth, scan_body)

    wps = deque([Waypoint(0.4, 0.0, 0.0)])
    _, _, path_ij, chosen_idx, _, _ = planner._step_plan_path(
        rx=1.6, ry=0.0, waypoint_stack=wps, now_sec=15.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )
    assert path_ij is not None and len(path_ij) > 0
    assert chosen_idx == 0
    assert planner.last_used_tight_pass is True


def _plan_out_of_a_sealed_room(planner: ProposedRecoveryPlanner) -> Tuple[Optional[List[Tuple[int, int]]], int]:
    """Plan from inside a closed 3.6 m x 3.6 m room: every search runs dry. Returns (path, expansions of the tick)."""
    side = np.linspace(-1.8, 1.8, 180)
    edge = np.full_like(side, 1.8)
    walls = np.vstack([np.column_stack(pair) for pair in ((side, edge), (side, -edge), (edge, side), (-edge, side))])
    planner.observe(0.0, 0.0, 0.0, walls.astype(np.float32))
    wps = deque(Waypoint(2.5, y, 0.0) for y in (-1.5, -0.9, -0.3, 0.3, 0.9, 1.5))
    path_ij = planner._step_plan_path(
        rx=0.0, ry=0.0, waypoint_stack=wps, now_sec=10.0,
        semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None,
    )[2]
    return path_ij, planner.last_astar_expansions


def test_total_budget_alone_does_not_bound_a_tick() -> None:
    """Why the cap exists: the fallback budget comes on top of max_expansions_total and does not shrink with it."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(enabled=True, max_expansions_total=3000)
    path_ij, expansions = _plan_out_of_a_sealed_room(planner)
    assert path_ij is None
    assert expansions > 3000


@pytest.mark.parametrize("cap", [1, 2, 777, 3000, 12000])
def test_per_tick_cap_bounds_all_searches_of_a_tick(cap: int) -> None:
    """Shortcuts, blocked top, fallback and tight pass together never expand more cells than the cap."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(enabled=True, max_expansions_per_tick=cap)
    path_ij, expansions = _plan_out_of_a_sealed_room(planner)
    assert path_ij is None
    assert 0.9 * cap - 1 <= expansions <= cap
    half_fallback = planner.deterministic_fallback_expansions - planner.deterministic_fallback_expansions // 2
    assert planner.deterministic_max_expansions_total + half_fallback == cap


def test_per_tick_cap_keeps_the_proportions_of_the_budgets() -> None:
    """A tenth of the default worst case (26000 cells) leaves a tenth of each budget."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(enabled=True, max_expansions_per_tick=2600)
    assert planner.deterministic_max_expansions_total == 2400
    assert planner.deterministic_max_expansions_per_candidate == 1000
    assert planner.deterministic_fallback_expansions == 400


@pytest.mark.parametrize("cap", [None, 26000, 100000])
def test_cap_above_the_worst_case_changes_nothing(cap: Optional[int]) -> None:
    """No cap, or one the default budgets already respect, keeps the default budgets."""
    planner = ProposedRecoveryPlanner()
    planner.configure_deterministic_astar_budget(enabled=True, max_expansions_per_tick=cap)
    assert planner.deterministic_max_expansions_total == 24000
    assert planner.deterministic_max_expansions_per_candidate == 10000
    assert planner.deterministic_fallback_expansions == 4000


@pytest.mark.parametrize("cap", [0, -5])
def test_per_tick_cap_must_be_positive(cap: int) -> None:
    """A cap without any search is a configuration mistake, not a way to switch the planner off."""
    with pytest.raises(ValueError):
        ProposedRecoveryPlanner().configure_deterministic_astar_budget(enabled=True, max_expansions_per_tick=cap)


def test_controller_parameter_sets_the_cap() -> None:
    """astar_max_expansions_per_tick: 0 (default) means no cap; it reaches the planner in deterministic mode only."""
    expected = {
        (): (False, 24000, 4000),
        ("astar_max_expansions_per_tick:=2600",): (False, 24000, 4000),
        ("astar_deterministic_budget:=true",): (True, 24000, 4000),
        ("astar_deterministic_budget:=true", "astar_max_expansions_per_tick:=2600"): (True, 2400, 400),
    }
    for options, want in expected.items():
        args = ["--ros-args", "-p", "recovery_strategy:=proposed"]
        for option in options:
            args += ["-p", option]
        rclpy.init(args=args)
        try:
            node = RecoveryController()
            planner = node.local_planner
            assert planner is not None
            assert (
                planner.deterministic_astar_budget,
                planner.deterministic_max_expansions_total,
                planner.deterministic_fallback_expansions,
            ) == want
            node.destroy_node()
        finally:
            rclpy.shutdown()
