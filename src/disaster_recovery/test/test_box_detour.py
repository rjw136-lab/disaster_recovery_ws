"""The end of the old path may be inside a camera-only obstacle."""

import numpy as np
import pytest

from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_types import Waypoint
from disaster_recovery.return_clearance import ReturnClearance


def _scene():
    planner = ProposedRecoveryPlanner(
        resolution_m=.04, inflation_radius_m=.095, lookahead_m=.45, shortcut_rejoin_dist_m=1.6)
    planner.configure_deterministic_astar_budget(max_expansions_per_tick=2000)
    grid = planner.grid
    grid.initialized = True
    grid.observed_free[:62, :] = 1.
    stack = [Waypoint(*grid.grid_to_world(i, 50), 0.) for i in (85, 68, 61)]
    discs = [(*grid.grid_to_world(64, 50), .18)]
    return planner, grid, stack, discs


def _plan(p, stack, discs, t, active=True):
    goal = (stack[-1].x, stack[-1].y) if active else None
    pos = p.grid.grid_to_world(50, 50)
    return p._step_plan_path(*pos, stack, t, discs, None, None, camera_detour_goal=goal)


def test_only_the_local_leg_is_accepted_and_rechecked():
    p, g, stack, discs = _scene()
    assert _plan(p, stack, discs, 17.9, False)[3] == 2
    _, _, leg, idx, hard, _ = _plan(p, stack, discs, 18.)
    assert idx is None and len(leg) == 12
    assert p.last_used_camera_leg
    assert all(not hard[pt] and g.observed_free[pt] > .25 for pt in leg)
    assert p._astar_cache is None and 0 < p.last_astar_expansions <= 2000
    p._step_prune_buried(*g.grid_to_world(50, 50), stack, idx, hard)
    assert len(stack) == 3
    g.observed_free[55, 45] = 0.  # Aim crosses this cell between the old half-cell samples.
    assert _plan(p, stack, discs, 18.1)[3] == 2
    assert not p.last_used_camera_leg
    g.observed_free.fill(1.)
    assert _plan(p, stack, discs, 17.)[3] == 0


@pytest.mark.parametrize('value', [0., .25, np.nan, np.inf])
def test_every_cell_on_the_actual_steering_chord_must_be_observed(value):
    p, g, _, _ = _scene()
    hard = np.zeros_like(g.occ, dtype=bool)
    start = g.grid_to_world(20, 20)
    assert p._observed_chord(*start, (31, 24), hard)
    g.observed_free[21, 21] = value
    assert not p._observed_chord(*start, (31, 24), hard)
    g.observed_free[21, 21] = 1.
    hard[21, 21] = True
    assert not p._observed_chord(*start, (31, 24), hard)
    hard.fill(False)
    hard[21, 20] = True
    assert not p._observed_chord(*start, (25, 25), hard)  # diagonal corner
    assert p._observed_chord(*start, (20, 24), hard)


def test_box_leg_never_uses_an_unobserved_tail_or_skips_a_reachable_goal():
    p, g, stack, discs = _scene()
    g.observed_free[51, 49] = 0.
    assert _plan(p, stack, discs, 20.)[3] is not None
    g.observed_free.fill(1.)
    assert _plan(p, stack, discs, 21.)[3] == 0
    assert p.last_astar_expansions <= 2000


def test_current_box_and_breadcrumb_must_match_and_expiry_still_holds():
    g = ReturnClearance(.02, .098, .04)
    key = (.55, .1, .54, .1)
    for t in range(36):
        assert not g.camera_stalled(t, 2., t <= 18, 4.5, covered=key)
        assert g.camera_detour_goal(t, 4.5) == (key[:2] if t >= 18 else None)
        if t == 18:
            g.camera_leg_selected(t, 4.5)
    assert g.camera_stalled(36., 2., False, 4.5, covered=key)
    assert g.camera_detour_goal(36., 4.5) is None
    g.reset()
    assert g.camera_detour_goal(36., 4.5) is None


@pytest.mark.parametrize('event', ['new_box', 'new_waypoint', 'absent', 'progress', 'gap', 'rewind'])
def test_no_transfer_of_detour_to_a_different_situation(event):
    g = ReturnClearance(.02, .098, .04)
    key = (.55, .1, .54, .1)
    for t in range(19):
        assert not g.camera_stalled(t, 2., True, 4.5, covered=key)
    assert g.camera_detour_goal(18., 4.5) == key[:2]
    g.camera_leg_selected(18., 4.5)
    now = {'gap': 21., 'rewind': 4.}.get(event, 19.)
    other = {'new_box': key[:2] + (.66, .1), 'new_waypoint': (.4, .1) + key[2:], 'absent': None}.get(event, key)
    assert not g.camera_stalled(now, 1.9 if event == 'progress' else 2., False, 4.5, covered=other)
    assert g.camera_detour_goal(now, 4.5) is None
    assert g.camera_detour_goal(now + .1, 4.5) is None


@pytest.mark.parametrize('position,mask', [
    ((20, 20.5), (19, 20)), ((20., 20.), (20, 19)), ((20., 20.), (19, 19)),
    ((20., 20.), (19, 20)), ((20., 20.), (20, 20)),
])
def test_departure_on_grid_boundary_needs_all_touching_cells(position, mask):
    p, g, _, _ = _scene()
    hard = np.zeros_like(g.occ, dtype=bool)
    x, y = (g.origin_ix + position[0]) * g.res, (g.origin_iy + position[1]) * g.res
    assert p._observed_chord(x, y, (25, 26), hard)
    hard[mask] = True
    assert not p._observed_chord(x, y, (25, 26), hard)


@pytest.mark.parametrize('blocked_diagonal', [True, False])
def test_rejected_camera_leg_cannot_take_over_after_sideways_escape(blocked_diagonal):
    guard = ReturnClearance(.02, .098, .04)
    key = (.55, .0, 1.4, .0)
    for t in range(19):
        assert not guard.camera_stalled(t, 2., True, 4.5, covered=key)
    assert guard.camera_detour_goal(18., 4.5) == key[:2]
    # At t=18 the straight and parallel lines are blocked. No candidate was selected.
    assert not guard.camera_stalled(18.1, 2., blocked_diagonal, 4.5, covered=key, needs_detour=False)
    assert guard.camera_detour_goal(18.1, 4.5) is None
    if blocked_diagonal:
        # Clearing just the parallel line must not reset the old no-progress clock.
        assert guard.camera_since == 0.


def test_rejected_camera_leg_does_not_latch_at_deadline_when_the_way_clears():
    guard = ReturnClearance(.02, .098, .04)
    key = (.55, .0, 1.4, .0)
    for t in range(36):
        assert not guard.camera_stalled(t, 2., True, 4.5, covered=key)
    assert guard.camera_detour_goal(35., 4.5) == key[:2]
    assert not guard.camera_stalled(36., 2., False, 4.5, covered=key, needs_detour=False)
    assert not guard.blocked


def test_camera_leg_is_cleared_on_progress_before_new_attempt():
    guard = ReturnClearance(.02, .098, .04)
    key = (.55, .0, 1.4, .0)
    for t in range(19):
        assert not guard.camera_stalled(t, 2., True, 4.5, covered=key)
    guard.camera_leg_selected(18., 4.5)
    assert not guard.camera_stalled(19., 1.90, True, 4.5, covered=key)
    # The next attempt gets no continuation until a fresh leg passes.
    for t in range(20, 38):
        assert not guard.camera_stalled(t, 1.90, True, 4.5, covered=key)
    assert guard.camera_detour_goal(37., 4.5) == key[:2]
    guard.camera_leg_selected(36., 4.5)  # late notification
    assert not guard.camera_stalled(38., 1.90, False, 4.5, covered=key, needs_detour=False)
    assert guard.camera_detour_goal(38., 4.5) is None


def _controller():
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from disaster_recovery.recovery_controller import RecoveryController
    from disaster_recovery.low_box_memory import LowBoxMemory

    ctrl = SimpleNamespace(
        _return_clearance=ReturnClearance(.02, .098, .04), start_pose=Waypoint(2., 0., 0.),
        current_x=0., current_y=0., current_theta=0., raw_odom_x=0., raw_odom_y=0., raw_odom_theta=0.,
        fault_reason='HEARTBEAT_TIMEOUT', _low_boxes=LowBoxMemory(), wp_reach_radius=.10,
        waypoint_stack=[Waypoint(.55, .0, 0.)], crossing_scheduler=None,
        local_grid_inflation_m=.095, unstuck_window_sec=4.5, shortcut_rejoin_dist_m=1.6)
    ctrl._box_geometry = lambda: RecoveryController._box_geometry(ctrl)
    return ctrl, ctrl._return_clearance, lambda now: RecoveryController._return_stalled(ctrl, now)


def test_every_measured_footprint_must_still_match_the_blockage():
    from disaster_recovery.low_box_memory import _Disc
    ctrl, guard, stalled = _controller()
    ctrl._low_boxes._fixed = [_Disc(.54, 0., .17, 0.), _Disc(.46, -.08, .10, 0.)]
    for now in range(19):
        assert not stalled(now)
    assert guard.camera_detour_goal(18., 4.5) == (.55, .0)
    ctrl._low_boxes._fixed[-1] = _Disc(.48, .05, .12, 18.)
    assert not stalled(19.)
    assert guard.camera_detour_goal(19., 4.5) is None
    assert guard.camera_since == 0.  # A new footprint cannot prolong the progress deadline.
    for now in range(20, 36):
        assert not stalled(now)
    assert stalled(36.)


@pytest.mark.parametrize('shift', [False, True])
def test_obstruction_and_waypoint_must_agree_on_a_stable_footprint(shift):
    from disaster_recovery.low_box_memory import _Disc
    ctrl, guard, stalled = _controller()
    ctrl._low_boxes._fixed = ([_Disc(.5, .195, .1, 0.), _Disc(.5, -.195, .1, 0.)] if shift
                              else [_Disc(.5, 0., .1, 0.), _Disc(.5, .45, .1, 0.)])
    ctrl.current_y = -.01 if shift else 0.
    ctrl.waypoint_stack = [Waypoint(.5, .0 if shift else .45, 0.)]
    for now in range(18):
        assert not stalled(now)
        assert guard.camera_detour_goal(now, 4.5) is None
    if shift:
        ctrl.current_y = .01
    assert not stalled(18.)
    assert guard.camera_detour_goal(18., 4.5) is None
    assert guard.camera_since == 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_sideways_clearance_is_progress_even_when_the_diagonal_home_is_blocked(side):
    from disaster_recovery.low_box_memory import _Disc
    ctrl, guard, stalled = _controller()
    ctrl._low_boxes._fixed = [_Disc(.55, 0., .17, 0.)]
    ctrl.waypoint_stack = [Waypoint(.85, 0., 0.), Waypoint(.55, 0., 0.)]
    for now in range(36):
        if now == 15:
            ctrl.current_y = ctrl.raw_odom_y = side * .36
        if now == 25:
            ctrl.current_y = ctrl.raw_odom_y = 0.
        assert not stalled(now)
        assert guard.camera_since == 0.
        assert guard.camera_detour_goal(now, 4.5) is None
    assert stalled(36.)
