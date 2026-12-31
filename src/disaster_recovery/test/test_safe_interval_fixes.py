"""Regression tests for SIPP fixes R1-R10 (det/j0 -> det/j8).

Every test is constructed to fail on the unfixed baseline (det/j0, and R8-R10 also on det/j4-j5)
and pass on det/j8.
"""
import math
from types import SimpleNamespace

import numpy as np

from disaster_recovery import safe_interval_planner as sip
from disaster_recovery import safe_interval_search as py_search
from disaster_recovery import safe_intervals_c as c_search
from disaster_recovery.dynamic_tracker import TrackedObstacle, fit_pca_and_harmonic_imm
from disaster_recovery.local_grid_planner import RollingLocalGrid
from disaster_recovery.safe_interval_planner import SafeIntervalDriver, TimedPlan, movers_from_tracks, wall_distance_map
from disaster_recovery.safe_interval_search import HALF_N, N, NW, POINT_ERROR_M, RES_M, WALL_POINT_M, build_motions


def _grid_of(walls):
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    grid._recenter(0.0, 0.0)
    for x0, x1, y0, y1 in walls:
        for x in np.arange(x0 + 0.02, x1, 0.04):
            for y in np.arange(y0 + 0.02, y1, 0.04):
                ix, iy = grid.world_to_grid(float(x), float(y))
                if grid.in_bounds(ix, iy):
                    grid.occ[ix, iy] = 1.0
    return grid


def _harmonic_track(x0, y_amp, omega, phase, now, radius=0.21, seen=20.0, number=1, noise=0.0, seed=1):
    rng = np.random.default_rng(seed)
    ts = np.arange(now - min(seen, 16.0), now + 1e-9, 0.2)
    pts = np.column_stack((np.full_like(ts, x0), y_amp * np.sin(omega * ts + phase)))
    if noise > 0.0:
        pts = pts + rng.normal(0.0, noise, pts.shape)
    hist = tuple((float(t), float(x), float(y)) for t, (x, y) in zip(ts, pts))
    y_now = y_amp * math.sin(omega * now + phase)
    vy_now = y_amp * omega * math.cos(omega * now + phase)
    trk = TrackedObstacle(
        number, x0, y_now, 0.0, vy_now, radius,
        np.diag([2e-4, 2e-4, 2e-3, 2e-3]), now, len(ts), len(ts), True,
        max_speed_seen=max(0.2, abs(vy_now)), pos_history=hist,
    )
    fit = fit_pca_and_harmonic_imm(hist, 0.0, vy_now)
    for k in ("valid", "u_hat", "p_c", "amp", "omega", "phi", "t_ref", "mu_cv", "mu_harm",
              "sigma_h0", "sigma_omega", "harm_rmse"):
        setattr(trk, "imm_" + k, fit[k])
    return trk


def _unknown_track(x, y, vx, vy, now, radius=0.21, number=99):
    hist = tuple((now - 0.2 * (5 - k), x - vx * 0.2 * (5 - k), y - vy * 0.2 * (5 - k)) for k in range(6))
    return TrackedObstacle(
        number, x, y, vx, vy, radius,
        np.diag([5e-4, 5e-4, 5e-3, 5e-3]), now, 6, 6, True,
        max_speed_seen=max(0.2, math.hypot(vx, vy)), pos_history=hist,
    )


def test_r1_way_past_extends_path_past_obstacle_line():
    """R1: A* path ending on a mover's swing line must be extended via waypoint_stack past the crossing."""
    now = 100.0
    trk = _harmonic_track(x0=2.15, y_amp=0.38, omega=0.95, phase=0.0, now=now)
    grid = _grid_of([(2.05, 2.25, 0.60, 1.6), (2.05, 2.25, -1.6, -0.60)])
    # A* path ends right on the swing line x=2.15, while waypoint_stack continues home toward x=0.0.
    path = [(3.0 - 0.1 * k, 0.0) for k in range(9)] + [(2.15, 0.0)]
    waypoints = [SimpleNamespace(x=0.3 * k, y=0.0) for k in range(11)]  # front is home (0, 0)
    drv = SafeIntervalDriver(0.21, planning_s=0.0, back_max=0.06)
    drv.step(3.0, 0.0, math.pi, 0.18, 0.55, now, [trk],
             path_world=path, waypoint_stack=waypoints, local_grid=grid)
    assert drv._goal is not None
    assert drv._goal[0] < 1.80, f"Goal stuck on obstacle line: {drv._goal}"
    assert drv.plan is not None and drv.plan.reaches_goal


def test_r2_lasting_requires_infinite_safe_interval_not_horizon():
    """R2: A plan ending at finite HORIZON_S=30.0 on a mover's line is NOT lasting (must require inf)."""
    poses = np.array([[0.0, 0.0, 0.0]])
    speeds = np.array([[0.0, 0.0]])
    finite_plan = TimedPlan(0.0, poses, speeds, False, 30.0, 10)
    inf_plan = TimedPlan(0.0, poses, speeds, False, math.inf, 10)
    assert not finite_plan.lasting
    assert inf_plan.lasting

    # Also verify Python and C search() do not claim goal reached when the entire 3x3 goal zone ends at t=30.0 s.
    moves = build_motions(0.18, 0.55, 0.21, (0.020, 0.060), 0.06)
    clear = np.full((NW, NW), 0.32, dtype=np.float64)
    goal = (HALF_N + 4, HALF_N)
    gx, gy = goal
    nf = 2 * N - 1
    table = {
        2 * (gx + dx) * nf + 2 * (gy + dy): ((0.0, 30.0),)
        for dx in (-1, 0, 1) for dy in (-1, 0, 1)
    }
    close = np.zeros((N, N), dtype=bool)
    res_py = py_search.search(moves, clear, table, 0.0, goal, 0.18 * 0.95, 0.55 * 0.90, 0.18, close, 4000)
    assert res_py is not None and not res_py[1]
    if c_search.LIB is not None:
        # Build matching C interval table via safe_intervals with a mover sweeping the 3x3 goal zone at t=30.0 s.
        m = py_search.Mover(
            a=np.array([[10.0, 10.0]] * (py_search.STEPS - 1) + [[4 * RES_M, -0.20]]),
            b=np.array([[10.0, 10.0]] * (py_search.STEPS - 1) + [[4 * RES_M, 0.20]]),
            reach=np.full(py_search.STEPS, 0.20),
            touch=0.20, track_id=1, known=True,
        )
        u = (np.arange(nf) - 2 * HALF_N) * py_search.FINE_M
        px, py = np.meshgrid(u, u, indexing="ij")
        c_tbl = c_search.safe_intervals(px.ravel(), py.ravel(), [m], (0.0, 0.0))
        res_c = c_search.search(moves, clear, c_tbl, 0.0, goal, 0.18 * 0.95, 0.55 * 0.90, 0.18, close, 4000)
        assert res_c is not None and not res_c[1]


def test_r3_noisy_scan_subgrid_preserves_doorway_width_and_c_dist_grid_parity():
    """R3: Single noisy LiDAR hit crossing a 4 cm boundary must not shrink doorway clearance by 4-5 cm."""
    grid = _grid_of([(-0.08, 0.08, 0.56, 1.40), (-0.08, 0.08, -1.40, -0.56)])
    # A single noisy ray lands 3 mm across the 0.56 m cell boundary at y=0.557 m.
    seen = np.array([[0.0, 0.557], [0.0, -0.557], [0.0, 0.565], [0.0, -0.565]], dtype=np.float64)
    wfn = wall_distance_map(grid, None, [], None, seen)
    d = float(wfn(np.array([0.0]), np.array([0.35]))[0])
    # True distance to 0.557 m is 0.207 m. On j0 (4 cm cell [0.52,0.56] + EDGE=0.5), d drops to ~0.16 m!
    assert d >= 0.185, f"Noisy scan ray shrank doorway clearance to {d:.4f} m"

    # C si_dist_grid must exist and match Python dist_grid bit-for-bit.
    assert hasattr(c_search, "dist_grid")
    rng = np.random.default_rng(7)
    for shape, dens, edge in [((150, 150), 0.05, 0.5), ((300, 300), 0.005, 0.0), ((75, 75), 0.0, 0.0)]:
        occ = rng.random(shape) < dens
        a = py_search.dist_grid(occ, 0.02, edge)
        b = c_search.dist_grid(occ, 0.02, edge)
        assert a.dtype == b.dtype == np.float32 and np.array_equal(a, b)


def test_r4_anisotropic_uncertainty_keeps_transverse_margin_bounded():
    """R4: Known harmonic uncertainty grows along swing axis u_hat, keeping transverse reach <= 1.5 cm."""
    now = 100.0
    trk = _harmonic_track(x0=0.0, y_amp=0.38, omega=0.95, phase=0.0, now=now, noise=0.015, seed=3)
    trk.imm_sigma_h0 = 0.045
    trk.imm_sigma_omega = 0.015
    movers = movers_from_tracks([trk], now, 1.0)
    m = movers[0]
    transverse = float(m.reach[-1] - m.touch - POINT_ERROR_M)
    along_len = float(np.hypot(*(m.b[-1] - m.a[-1])))
    assert transverse <= 0.0155, f"Transverse inflation too large: {transverse:.4f} m"
    assert along_len >= 0.04, f"Along-axis uncertainty segment missing: {along_len:.4f} m"


def test_r5_initial_root_turn_rejects_wall_sweeping_rear_circle():
    """R5: Root initial 180 deg turn must reject sweeping rear circle (-0.06 m) into a parallel wall."""
    moves = build_motions(0.20, 0.65, 0.21, (0.020, 0.060), 0.06)
    # Tight dead-end slot: top wall y=+0.14 (x>=-0.02), bottom wall y=-0.20 (x>=-0.02), front wall x=+0.25.
    # Wide open toward -x. At h=4 (180 deg), both circles sit at y=0 and rear is at x=+0.06 (clear=0.19>=0.16),
    # so FWD(-x) is clear — BUT the 0 -> 180 deg root spin sweeps rear circle (-0.06) to y=+0.06 (clear=0.08 m!).
    u = (np.arange(NW) - 4 * HALF_N) * WALL_POINT_M
    lx, ly = np.meshgrid(u, u, indexing="ij")
    d_top = np.hypot(np.maximum(0.0, -0.02 - lx), np.maximum(0.0, 0.14 - ly))
    d_bot = np.hypot(np.maximum(0.0, -0.02 - lx), np.maximum(0.0, ly + 0.20))
    d_frt = np.clip(0.25 - lx, 0.0, 0.32)
    raw = np.minimum(np.minimum(np.minimum(d_top, d_bot), d_frt), 0.32)
    excused = (lx * lx + ly * ly <= (0.16 + 0.06) ** 2) & (raw >= 0.14 - 0.015)
    clear = np.where(excused, np.maximum(raw, 0.16), raw)
    close = np.zeros((N, N), dtype=bool)
    goal = (HALF_N - 15, HALF_N)
    res_py = py_search.search(moves, clear, {}, 0.0, goal, 0.20 * 0.95, 0.65 * 0.90, 0.16, close, 4000)
    assert res_py is not None and res_py[1]
    assert res_py[0][0][2] != 4, "Root 180 deg turn (h=4) swept rear circle to 0.08 m from wall"
    if c_search.LIB is not None:
        empty_tbl = c_search.safe_intervals(np.zeros(1), np.zeros(1), [], (0.0, 0.0))
        res_c = c_search.search(moves, clear, empty_tbl, 0.0, goal, 0.20 * 0.95, 0.65 * 0.90, 0.16, close, 4000)
        assert res_c is not None and res_c[1] and res_c[0][0][2] != 4


def test_r6_away_known_mover_chooses_larger_gap_direction():
    """R6: In AWAY mode with a known mover, compare 2 s forward vs reverse gap instead of instantaneous sign."""
    now = 100.0
    # Known mover slightly ahead (+0.15 m in x) moving away in +x; second known mover right behind (-0.38 m).
    # Instantaneous ahead > 0 would reverse (-0.06) straight into the rear mover; 2 s lookahead picks forward (+0.18).
    ts = np.arange(py_search.STEPS) * py_search.DT
    m_front = py_search.Mover(
        a=np.column_stack((0.40 + 0.35 * ts, np.zeros_like(ts))),
        b=np.column_stack((0.40 + 0.35 * ts, np.zeros_like(ts))),
        reach=np.full(py_search.STEPS, 0.35), touch=0.33, track_id=1, known=True,
    )
    m_rear = py_search.Mover(
        a=np.column_stack((-0.42 + 0.05 * ts, np.zeros_like(ts))),
        b=np.column_stack((-0.42 + 0.05 * ts, np.zeros_like(ts))),
        reach=np.full(py_search.STEPS, 0.35), touch=0.33, track_id=2, known=True,
    )
    drv = SafeIntervalDriver(0.21, planning_s=0.0, back_max=0.06)
    drv.plan = None
    dec = drv._follow(0.0, 0.0, 0.0, 0.18, 0.55, now, (1.0, 0.0), [m_front, m_rear])
    assert dec.mode == "AWAY" and dec.v_ref > 0.0, f"Expected forward AWAY, got v_ref={dec.v_ref}"


def test_r7_distant_unknown_track_does_not_block_level1_at_current_gate():
    """R7: An unknown track far behind the robot must not force all_known=False and block level 1."""
    now = 100.0
    # Narrow doorway with a known obstacle at x=0.0 that needs level 1 (tight phase/margin).
    # Place an unrelated unknown track 2.5 m behind the robot at x=-3.5 m.
    grid = _grid_of([(-0.08, 0.08, 0.54, 1.5), (-0.08, 0.08, -1.5, -0.54)])
    known = _harmonic_track(x0=0.0, y_amp=0.36, omega=0.95, phase=0.0, now=now, radius=0.21, number=1)
    # Give known track slightly larger sigma so level 0 cannot cross but level 1 can.
    known.imm_sigma_h0 = 0.09
    known.imm_sigma_omega = 0.03
    far_unknown = _unknown_track(-3.5, 0.0, 0.0, 0.30, now, radius=0.21, number=2)
    way = np.column_stack((np.linspace(-0.75, 1.0, 20), np.zeros(20)))
    speeds = (0.18, 0.55, 0.21, (0.020, 0.060), 0.06)
    plan_alone, lvl_alone = sip._make_plan(
        now, (-0.75, 0.0, 0.0), (1.0, 0.0), 0.0, speeds, [known], grid, None, (), (), 1.0, way, 12000,
    )
    plan_with_far, lvl_with_far = sip._make_plan(
        now, (-0.75, 0.0, 0.0), (1.0, 0.0), 0.0, speeds, [known, far_unknown], grid, None, (), (), 1.0, way, 12000,
    )
    assert plan_alone is not None and plan_alone.reaches_goal and lvl_alone >= 1
    assert plan_with_far is not None and plan_with_far.reaches_goal, (
        f"Distant unknown track blocked level 1 (got level={lvl_with_far}, reaches_goal=False)"
    )


def test_r8_clear_goal_avoids_false_walled_drop_to_10cm():
    """R8: A goal cell sitting inside post-disconnect debris must not trigger walled=True and wall_m=0.10 m."""
    now = 100.0
    # Wide-open doorway at x=0.0, PLUS a small debris block sitting directly on the nominal goal (1.0, 0.0).
    grid = _grid_of([
        (-0.08, 0.08, 0.62, 1.6), (-0.08, 0.08, -1.6, -0.62),
        (0.92, 1.12, -0.10, 0.10),
    ])
    trk = _harmonic_track(x0=0.0, y_amp=0.35, omega=0.95, phase=0.0, now=now, radius=0.21, number=1)
    way = np.column_stack((np.linspace(-0.80, 1.0, 20), np.zeros(20)))
    speeds = (0.20, 0.65, 0.21, (0.020, 0.060), 0.06)
    plan, _ = sip._make_plan(
        now, (-0.80, 0.0, 0.0), (1.0, 0.0), 0.0, speeds, [trk], grid, None, (), (), 1.0, way, 12000,
    )
    assert plan is not None and plan.reaches_goal
    assert plan.wall_m >= sip.WALLS_M[1], f"Obstructed goal falsely dropped wall_m to {plan.wall_m}"


def test_r9_finish_checks_post_end_dwell_before_adopting_non_lasting_plan():
    """R9: _finish must check post-end dwell on non-lasting >=3 s plans before replacing a safe lasting plan."""
    from concurrent.futures import Future

    now = 100.0
    # Obstacle sweeps through (0.0, 0.0) at t=4.5 s (step 90), staying far away for t<=4.0 s and away from x=1.5 m.
    ts = np.arange(py_search.STEPS) * py_search.DT
    ox = np.where(ts < 4.2, -1.5, np.where(ts < 5.0, 0.0, -1.5))
    mover = py_search.Mover(
        a=np.column_stack((ox, np.zeros_like(ts))),
        b=np.column_stack((ox, np.zeros_like(ts))),
        reach=np.full(py_search.STEPS, 0.35), touch=0.33, track_id=1, known=True,
    )
    # Current lasting plan passes mover safely (+0.15 m clearance) and ends at safe x=1.5 m.
    old_x = np.linspace(0.0, 1.5, 100)
    old_poses = np.column_stack((old_x, np.full_like(old_x, 0.48), np.zeros_like(old_x)))
    old_plan = TimedPlan(now, old_poses, np.zeros((100, 2)), True, math.inf, 10)
    # Candidate non-lasting plan lasts 4.0 s (81 poses >= 3.0 s) and stops at (0.0, 0.0) where mover hits at 4.5 s.
    # On j0/j5, _and_stay(new.poses) adds 0 tail frames (>3.0 s), so least_gap ignores t=4.5 s and takes the trap.
    new_poses = np.column_stack((np.linspace(0.5, 0.0, 81), np.zeros(81), np.zeros(81)))
    new_plan = TimedPlan(now, new_poses, np.zeros((81, 2)), False, 4.5, 10)

    drv = SafeIntervalDriver(0.21, planning_s=0.0, back_max=0.06)
    drv.plan = old_plan
    fut: Future = Future()
    fut.set_result((new_plan, 0))
    drv._job = sip._Job(now, "wall", fut)
    ahead = drv._ahead(old_plan, 0, 0.0)
    drv._finish(ahead, 0.0, 0.48, 0.0, now, [mover], "wall")
    assert drv.plan is old_plan, "_finish replaced a safe lasting plan with a doomed 4.0 s non-lasting trap"


def test_r10_better_upgrades_10cm_plan_and_prepare_prewarms_paces():
    """R10: _better upgrades emergency 0.10 m plans to >=0.16 m; prepare() pre-warms lower pace tables."""
    drv = SafeIntervalDriver(0.21, planning_s=0.4, in_thread=True, back_max=0.06)
    try:
        poses_short = np.zeros((100, 3))
        poses_long = np.zeros((140, 3))
        drv.plan = TimedPlan(0.0, poses_short, np.zeros((100, 2)), True, math.inf, 10, wall_m=0.10)
        drv.level = 0
        safer = TimedPlan(0.4, poses_long, np.zeros((140, 2)), True, math.inf, 10, wall_m=0.18)
        assert drv._better(safer, 0), "_better refused to upgrade 0.10 m wall-skimming plan to 0.18 m"

        sip._motions.cache_clear()
        drv.prepare(0.18, 0.55)
        for fut in getattr(drv, "_warm", ()):
            fut.result(timeout=15.0)
        info = sip._motions.cache_info()
        assert info.currsize >= 4, f"prepare() only warmed {info.currsize} pace table(s)"
    finally:
        drv.reset()
        if drv._pool is not None:
            drv._pool.shutdown(wait=False)
