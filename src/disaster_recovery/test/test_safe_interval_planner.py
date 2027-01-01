"""Past obstacles that swing to and fro (#150): plans and closed-loop drives, judged by a geometry of their own."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from disaster_recovery import safe_interval_planner as sip
from disaster_recovery.dynamic_tracker import TrackedObstacle, fit_pca_and_harmonic_imm
from disaster_recovery.local_grid_planner import RollingLocalGrid
from disaster_recovery.safe_interval_planner import SafeIntervalDriver
from disaster_recovery.safe_interval_search import FINE_M

BODY = math.hypot(0.102, 0.070)         # wheel axis to the rear corners of the collision model
DOOR = [(-0.1, 0.1, 0.575, 1.6), (-0.1, 0.1, -1.6, -0.575)]
CORRIDOR = [(-2.4, 2.4, 0.60, 0.72), (-2.4, 2.4, -0.72, -0.60)]


def across(phase):
    """In front of the door, 6.6 s, up to 0.36 m/s."""
    return lambda t: (-0.35, 0.379 * math.sin(0.95 * t + phase))


def along(phase):
    """Along the corridor, 14 s, up to 0.42 m/s."""
    return lambda t: (0.933 * math.sin(0.45 * t + phase), 0.0)


def grid_of(walls):
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    grid._recenter(0.0, 0.0)
    for x0, x1, y0, y1 in walls:
        for x in np.arange(x0 + 0.02, x1, 0.04):
            for y in np.arange(y0 + 0.02, y1, 0.04):
                ix, iy = grid.world_to_grid(float(x), float(y))
                if grid.in_bounds(ix, iy):
                    grid.occ[ix, iy] = 1.0
    return grid


def track(place, now, radius, seen=20.0, rng=None, number=1):
    """What the tracker knows after seeing the obstacle for so long at 5 Hz, 1 cm off now and then."""
    ts = np.arange(now - min(seen, 16.0), now + 1e-9, 0.2)
    pts = np.array([place(t) for t in ts]) + (0.0 if rng is None else rng.normal(0.0, 0.01, (len(ts), 2)))
    hist = tuple((float(t), float(x), float(y)) for t, (x, y) in zip(ts, pts))
    a, b = place(now - 0.05), place(now + 0.05)
    vx, vy = (b[0] - a[0]) / 0.1, (b[1] - a[1]) / 0.1
    x, y = place(now)
    trk = TrackedObstacle(number, x, y, vx, vy, radius, np.diag([2e-4, 2e-4, 2e-3, 2e-3]), now, len(ts), len(ts), True,
                          max_speed_seen=max(0.2, math.hypot(vx, vy)), pos_history=hist)
    fit = fit_pca_and_harmonic_imm(hist, vx, vy)
    for k in ("valid", "u_hat", "p_c", "amp", "omega", "phi", "t_ref", "mu_cv", "mu_harm", "sigma_h0", "sigma_omega",
              "harm_rmse"):
        setattr(trk, "imm_" + k, fit[k])
    return trk


def wall_gap(x, y, walls):
    return min((math.hypot(max(a - x, 0.0, x - b), max(c - y, 0.0, y - d)) for a, b, c, d in walls), default=9.0)


def drive(place, radius, walls, start, goal, limit=60.0, pace=1.0, seen=20.0, hidden=lambda t: False, seed=1,
          push=None):
    """
    The driver alone at 10 Hz on a robot that takes 0.2 s to reach a speed and gets pace times what it was told.

    Returns the least distance to the obstacle and to the walls, the time to the goal (None: not reached) and the modes.
    """
    rng, driver, grid = np.random.default_rng(seed), SafeIntervalDriver(0.21), grid_of(walls)
    x, y, th = start
    v = w = 0.0
    gap, wall, modes = math.inf, math.inf, []
    path = [(start[0] + s * (goal[0] - start[0]), start[1] + s * (goal[1] - start[1])) for s in np.linspace(0, 1, 60)]
    for k in range(int(limit * 10)):
        now = 100.0 + 0.1 * k
        rest = [p for p in path if math.hypot(p[0] - goal[0], p[1] - goal[1]) <= math.hypot(x - goal[0], y - goal[1])]
        tracks = [] if hidden(now - 100.0) else [track(place, now, radius, seen + 0.1 * k, rng)]
        dec = driver.step(x, y, th, 0.20, 0.65, now, tracks, path_world=rest or [goal], local_grid=grid)
        if dec.active:
            want_v, want_w = dec.v_ref, dec.w_ref
        else:       # the A* planner: straight on along the way
            turn = math.atan2(goal[1] - y, goal[0] - x) - th
            turn = math.atan2(math.sin(turn), math.cos(turn))
            want_v, want_w = (0.2 if abs(turn) < 0.5 else 0.0), max(-0.65, min(0.65, 2.0 * turn))
        assert abs(want_v) + 0.08 * abs(want_w) <= 0.2801
        modes.append(dec.mode)
        if push is not None:
            want_v = push(now - 100.0, want_v)
        for i in range(10):
            v += max(-0.01, min(0.01, pace * want_v - v))
            w += max(-0.0325, min(0.0325, want_w - w))
            x, y, th = x + 0.01 * v * math.cos(th), y + 0.01 * v * math.sin(th), th + 0.01 * w
            o = place(now + 0.01 * (i + 1))
            gap = min(gap, math.hypot(x - o[0], y - o[1]) - radius - BODY)
            wall = min(wall, wall_gap(x, y, walls))
        if math.hypot(x - goal[0], y - goal[1]) < 0.20:
            return gap, wall, 0.1 * (k + 1), modes
    return gap, wall, None, modes


PHASES = [k * math.pi / 4 for k in range(8)]


@pytest.mark.parametrize("phase", PHASES)
def test_through_the_door(phase):
    gap, wall, time, _ = drive(across(phase), 0.21, DOOR, (-1.4, 0.0, 0.0), (1.2, 0.0))
    assert time is not None and time < 45.0
    assert gap > 0.02 and wall > 0.09


@pytest.mark.parametrize("phase", PHASES)
def test_along_the_corridor(phase):
    gap, wall, time, _ = drive(along(phase), 0.18, CORRIDOR, (-1.9, 0.0, 0.0), (1.9, 0.0))
    assert time is not None and time < 45.0
    assert gap > 0.02 and wall > 0.09


@pytest.mark.parametrize("phase", PHASES)
def test_a_robot_slower_than_planned(phase):
    """75 % of the speed it was told: the wait rule before this one drove into the obstacle at 22 of 36 phases."""
    gap, _, time, _ = drive(across(phase), 0.21, DOOR, (-1.4, 0.0, 0.0), (1.2, 0.0), pace=0.75)
    assert time is not None and gap > 0.0


@pytest.mark.parametrize("phase", PHASES)
def test_the_filter_holds_the_robot_after_it_set_off(phase):
    """Stopped for 1 s in front of the swing: the gap that was there is gone, and so is the plan."""
    gap, _, time, _ = drive(across(phase), 0.21, DOOR, (-1.4, 0.0, 0.0), (1.2, 0.0),
                            push=lambda t, v: 0.0 if 2.5 <= t < 3.5 else v)
    assert time is not None and gap > 0.0


@pytest.mark.parametrize("side", (1.0, -1.0))
@pytest.mark.parametrize("heading", (0.0, 1.57, 3.14))
def test_in_the_middle_of_the_swing_it_does_not_stay(side, heading):
    """The obstacle has just gone by and is back in 4.7 s. The rule before stopped here: nothing came in 4.5 s."""
    def place(t):
        return side * 0.933 * math.sin(0.45 * (t - 100.0) + 0.503), 0.0

    gap, _, time, _ = drive(place, 0.18, CORRIDOR, (0.0, 0.0, heading), (1.9, 0.0))
    assert time is not None and gap > 0.0


def test_hidden_for_a_moment_it_is_still_there():
    """At the edge, about to cross: one scan without the obstacle must not send the robot off."""
    for phase in PHASES:
        gap, _, time, modes = drive(across(phase), 0.21, DOOR, (-1.4, 0.0, 0.0), (1.2, 0.0),
                                    hidden=lambda t: 2.0 <= t < 4.0 or (t > 1.0 and round(t * 10) % 7 == 0))
        assert time is not None and gap > 0.0
        assert "INACTIVE" not in modes[5:50]        # the first plan takes 0.4 s


def test_a_known_swing_is_remembered_while_it_is_hidden_and_forgotten_when_it_is_gone():
    """Out of sight for 6 s behind debris it was forgotten, and the robot drove into its line (B131d10)."""
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    for wall_at, kept in ((0.6, True), (2.0, False)):       # a wall in front of the obstacle, or behind its empty place
        driver, grid = SafeIntervalDriver(0.21), grid_of([])
        trk = track(across(1.0), 100.0, 0.21)
        driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [trk], path_world=path, local_grid=grid)
        beams = np.linspace(-1.2, 1.2, 140)
        scan = np.column_stack((np.full(140, wall_at), wall_at * np.tan(beams)))
        for k in range(1, 120):
            dec = driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0 + 0.1 * k, [], path_world=path, local_grid=grid,
                              scan_pts=scan)
        assert bool(driver._memory) == kept
        assert dec.active == kept


def test_forecast_wrong_it_is_looked_for_behind_what_hides_it():
    """
    A swing of 1.1 m was seen up to 0.4 m and taken for a shorter one. It went on behind a box, was not where it should
    have been, was forgotten after 1 s, and came out when the robot was in its way (B033d10).
    """
    def seen(t):        # turns back at x = 0.45, or so it seems
        return 0.45 * math.sin(0.95 * (t - 100.0) + 1.2), 0.0

    path = [(0.0, 0.9 - 0.04 * k) for k in range(46)]
    beams = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    for box, kept in ((True, True), (False, False)):        # with nothing to hide it, it is gone
        driver, grid = SafeIntervalDriver(0.21), grid_of([])
        trk = track(seen, 100.0, 0.18)
        driver.step(0.0, 0.9, -1.57, 0.2, 0.65, 100.0, [trk], path_world=path, local_grid=grid)
        far = np.full(len(beams), 2.8)
        if box:         # to the left of the robot, in front of the line beyond x = 0.6
            far[(beams > 0.55) & (beams < 1.3)] = 0.55
        scan = np.column_stack((far * np.cos(beams), far * np.sin(beams)))
        for k in range(1, 80):
            now = 100.0 + 0.1 * k
            dec = driver.step(0.0, 0.9, -1.57, 0.2, 0.65, now, [], path_world=path, local_grid=grid, scan_pts=scan)
        assert bool(driver._memory) == kept and dec.active == kept
        if kept:        # crossing its line takes longer than it needs to come out
            assert not driver.plan.reaches_goal and np.abs(driver.plan.poses[:, 1]).min() > 0.30


def test_close_to_a_wall_it_can_still_leave():
    """15 cm from a door post, facing it, no motion was allowed any more, and the robot stood there to the end."""
    wall = [(-0.8, 0.8, -0.30, -0.18)]
    for heading in (-1.5, -0.8, 0.0, 1.5, 3.0):
        driver, grid = SafeIntervalDriver(0.21, planning_s=0.0), grid_of(wall)
        trk = track(lambda t: (1.3, 0.3 + 0.379 * math.sin(0.95 * t)), 100.0, 0.21)
        path = [(0.04 * k, 0.1) for k in range(60)]
        driver.step(0.0, -0.02, heading, 0.2, 0.65, 100.0, [trk], path_world=path, local_grid=grid)
        assert driver.plan.reaches_goal, heading


def test_no_way_round_through_places_out_of_sight():
    """
    The LiDAR sees the wall 1.5 m to either side of the door; past that everything looks free. The robot is too slow for
    the gaps. A plan round the end of the wall that is in sight sent it away from the door, again and again.
    """
    wall = [(-0.1, 0.1, 0.55, 2.0), (-0.1, 0.1, -2.0, -0.55)]
    driver, grid = SafeIntervalDriver(0.21, planning_s=0.0), grid_of(wall)
    path = [(-0.9 + 0.04 * k, 0.0) for k in range(60)]
    for v in (0.06, 0.18):
        trk = track(lambda t: (0.35, 0.379 * math.sin(0.95 * t)), 100.0, 0.21)
        driver.reset()
        driver.step(-0.9, 0.0, 0.0, v, 0.55, 100.0, [trk], path_world=path, local_grid=grid)
        assert np.abs(driver.plan.poses[:, 1]).max() < 1.1, v


@pytest.mark.parametrize("v", (0.17, 0.19))
def test_a_side_offset_is_gone_before_the_next_door_post(v):
    """8 cm beside the plan. It was still 5 cm after 0.8 m, and the safety filter held the robot next to the post."""
    t = np.arange(0.0, 8.0, sip.DT)
    poses = np.stack((v * t, 0.0 * t, 0.0 * t), axis=1)
    driver = SafeIntervalDriver(0.21)
    driver.plan = sip.TimedPlan(100.0, poses, np.stack((v + 0.0 * t, 0.0 * t), axis=1), True, sip.HORIZON_S, 1)
    movers = sip.movers_from_tracks([track(along(0.0), 100.0, 0.18)], 100.0, 1.0)
    x, y, th, turn = 0.0, 0.08, 0.0, 0.0
    beside = []
    for k in range(70):
        dec = driver._follow(x, y, th, 0.2, 0.65, 100.0 + 0.1 * k, (1.5, 0.0), movers)
        for _ in range(10):
            turn += max(-0.0325, min(0.0325, dec.w_ref - turn))
            x, y, th = x + 0.01 * dec.v_ref * math.cos(th), y + 0.01 * dec.v_ref * math.sin(th), th + 0.01 * turn
        beside.append((x, y))
    assert all(abs(y) < 0.015 for x, y in beside if x > 0.75) and min(y for _, y in beside) > -0.015


def test_a_corrected_frame_moves_all_that_is_remembered():
    """Plan, way, lattice and obstacle all turn with the map: the same picture gives the same command."""
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    trk = track(across(1.0), 100.0, 0.21)
    out = []
    for turn in (0.0, 0.7):
        driver, c, s = SafeIntervalDriver(0.21), math.cos(turn), math.sin(turn)
        driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [trk], path_world=path, local_grid=grid_of([]))
        driver.sync_icp_correction((0.0, 0.0, 0.0), (0.3, -0.2, turn))
        mem = driver._memory[1][0]
        there = [(0.3 + c * x - s * y, -0.2 + s * x + c * y) for x, y in path]
        at = there[0]
        for k in range(1, 12):
            dec = driver.step(at[0], at[1], turn, 0.2, 0.65, 100.0 + 0.1 * k, [], path_world=there,
                              local_grid=grid_of([]))
        last = mem.pos_history[-1]
        out.append((dec.v_ref, dec.w_ref, driver._axis - turn, mem.vx * c + mem.vy * s))
        assert math.hypot(last[1] - mem.x, last[2] - mem.y) < 0.03
    assert np.allclose(out[0][:3], out[1][:3], atol=0.02) and out[0][3] == pytest.approx(out[1][3], abs=1e-6)


def test_the_way_ends_where_the_obstacle_comes():
    """
    The A* path ended at a waypoint in the door, on the line of the obstacle. No plan could end safely there, and the
    robot waited in front of the door until the time was up, 17 of 24 times at 0.18 m/s.
    """
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(27)]          # to x = -0.36, the obstacle swings at -0.35
    left = [SimpleNamespace(x=x, y=0.0) for x in (2.0, 1.5, 1.0, 0.5, 0.0, -0.36)]         # home first
    for waypoints, there in ((left, True), (left[-1:], False)):
        driver = SafeIntervalDriver(0.21, planning_s=0.0)
        driver.step(-1.4, 0.0, 0.0, 0.18, 0.55, 100.0, [track(across(1.0), 100.0, 0.21)], path_world=path,
                    waypoint_stack=waypoints, local_grid=grid_of(DOOR))
        assert driver.plan.reaches_goal == there
    x, y, _ = driver.plan.poses[-1]
    assert x < -0.6         # without them it waits in a safe place


def test_with_nowhere_to_go_it_backs_off():
    """First seen 1 m ahead, coming straight at the robot. It turns back at x = 0.2: who stands still there gets hit."""
    def place(t):
        return 0.2 + 0.933 - 0.933 * math.sin(0.45 * (t - 100.0) + 0.1), 0.0

    walls = [(-2.4, 2.4, 0.30, 0.42), (-2.4, 2.4, -0.42, -0.30)]        # too narrow to step aside
    gap, wall, _, modes = drive(place, 0.18, walls, (0.0, 0.0, 0.0), (2.0, 0.0), seen=1.0, limit=5.0)
    assert "AWAY" in modes
    assert gap > 0.0 and wall > 0.09


def test_an_obstacle_seen_for_a_moment_only():
    """Its line is known but not where it turns: the robot leaves that line, or stays off it, until it is."""
    for phase in PHASES:
        gap, _, _, modes = drive(along(phase), 0.18, [], (-1.7, 0.5, 0.0), (1.7, -0.5), seen=1.2, limit=40.0)
        assert gap > 0.0
        assert "HOLD" in modes or "WAIT" in modes or "GO" in modes


def test_no_moving_obstacle_no_say():
    driver, grid = SafeIntervalDriver(0.21), grid_of(DOOR)
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    assert not driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [], path_world=path, local_grid=grid).active
    far = track(lambda t: (-0.35, 2.6 + 0.379 * math.sin(0.95 * t)), 100.0, 0.21)
    assert not driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [far], path_world=path, local_grid=grid).active
    assert driver.plan is None and driver.searches == 0


def test_door_posts_stay_although_the_obstacle_turns_back_next_to_them():
    class Background:
        res, n, origin_ix, origin_iy, static_occ_thresh = 0.04, 150, -75, -75, 0.75

    grid = grid_of(DOOR + [(-0.45, -0.25, 0.30, 0.42)])     # and what it left on the map where it is now
    walls = grid_of(DOOR)
    background = Background()
    background.static_occ = walls.occ
    background.origin_ix, background.origin_iy = walls.origin_ix, walls.origin_iy
    place = across(0.0)
    now = 100.0 + (math.pi / 2 - (0.95 * 100.0) % (2 * math.pi)) / 0.95
    lookup = sip.wall_distance_map(grid, background, [track(place, now, 0.21)], None)
    at = lambda x, y: float(lookup(np.array([x]), np.array([y]))[0])  # noqa: E731
    assert at(-0.06, 0.60) == 0.0
    assert at(-0.35, 0.36) > 0.15


def test_a_wall_that_comes_into_sight_changes_the_plan():
    """A plan made before the far corner of a door post was in sight went on 12 cm past it. There the safety filter
    stopped the robot, and the obstacle came back: 17 contacts of 17 in 144 drives."""
    driver, empty = SafeIntervalDriver(0.21, planning_s=0.0), grid_of([])
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [track(across(1.0), 100.0, 0.21)], path_world=path, local_grid=empty)
    plan = driver.plan
    way = plan.poses[np.hypot(plan.poses[:, 0] + 1.4, plan.poses[:, 1]) > 0.5]
    x, y, _ = way[len(way) // 2]
    post = np.column_stack((np.full(20, x + 1.4), y + 0.10 + 0.01 * np.arange(20)))     # what the LiDAR sees now
    for k in range(1, 6):
        now = 100.0 + 0.1 * k
        driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, now, [track(across(1.0), now, 0.21)], path_world=path,
                    local_grid=empty, scan_pts=post)
        if driver.plan is not plan:
            break
    assert driver.plan is not plan
    ends = [(p[0] + e * math.cos(p[2]), p[1] + e * math.sin(p[2])) for p in driver.plan.poses for e in (0.020, -0.060)]
    assert min(math.hypot(a - x, max(y + 0.10 - b, 0.0, b - y - 0.29)) for a, b in ends) > 0.14


def test_a_plan_made_in_a_thread_is_the_same_plan():
    """The robot goes on while its thread plans. What comes out must not depend on what the control loop does then."""
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    drivers = [SafeIntervalDriver(0.21), SafeIntervalDriver(0.21, in_thread=True)]
    grids = [grid_of(DOOR), grid_of(DOOR)]
    for k in range(20):
        now = 100.0 + 0.1 * k
        for driver, grid in zip(drivers, grids):
            trk = track(across(1.0), now, 0.21)
            driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, now, [trk], path_world=path, local_grid=grid)
            if driver._job is not None and driver._pool is not None:
                trk.x, trk.imm_amp = 5.0, 2.0           # the tracker goes on with its track
                kept = grid.occ.copy()
                grid.occ[:] = 1.0                       # and the map is drawn anew
                driver._job.result.result(timeout=20.0)
                grid.occ[:] = kept
        a, b = drivers
        assert (a.plan is None) == (b.plan is None)
        if a.plan is not None:
            np.testing.assert_array_equal(a.plan.poses, b.plan.poses)
    assert drivers[1].plan is not None


def test_a_plan_in_the_making_moves_with_the_corrected_map():
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    plans = []
    for moved in (False, True):
        driver, grid = SafeIntervalDriver(0.21), grid_of(DOOR)
        trk = track(across(1.0), 100.0, 0.21)
        driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [trk], path_world=path, local_grid=grid)
        assert driver.plan is None
        if moved:
            driver.sync_icp_correction((0.0, 0.0, 0.0), (0.02, 0.01, 0.0))
        dx, dy = (0.02, 0.01) if moved else (0.0, 0.0)
        now = 100.0 + driver.planning_s
        far = track(lambda t: (across(1.0)(t)[0] + dx, across(1.0)(t)[1] + dy), now, 0.21)
        driver.step(-1.4 + dx, dy, 0.0, 0.2, 0.65, now, [far], path_world=path, local_grid=grid)
        plans.append(driver.plan.poses)
    np.testing.assert_allclose(plans[1][:, :2], plans[0][:, :2] + [0.02, 0.01], atol=1e-9)


def test_a_plan_that_comes_too_late_is_not_used():
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    driver, grid = SafeIntervalDriver(0.21, in_thread=True), grid_of(DOOR)
    driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [track(across(1.0), 100.0, 0.21)], path_world=path, local_grid=grid)
    driver._job.result.result(timeout=20.0)
    driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 101.0, [track(across(1.0), 101.0, 0.21)], path_world=path, local_grid=grid)
    assert driver.plan is None and driver.planning_s > 0.9


def test_a_post_wiped_from_the_map_is_still_known_from_the_scan():
    grid = grid_of([])
    seen = np.array([[0.50, 0.30], [0.50, 0.32]])
    lookup = sip.wall_distance_map(grid, None, [], None, seen)
    at = lambda x, y: float(lookup(np.array([x]), np.array([y]))[0])  # noqa: E731
    assert at(0.50, 0.31) < 0.03 and at(0.50, 0.10) < 0.22 and at(0.0, 0.0) == pytest.approx(0.32)


def test_the_plan_moves_with_the_corrected_map():
    driver, grid = SafeIntervalDriver(0.21, planning_s=0.0), grid_of(DOOR)
    path = [(-1.4 + 0.04 * k, 0.0) for k in range(60)]
    driver.step(-1.4, 0.0, 0.0, 0.2, 0.65, 100.0, [track(across(1.0), 100.0, 0.21)], path_world=path, local_grid=grid)
    before = driver.plan.poses.copy()
    driver.sync_icp_correction((0.0, 0.0, 0.0), (0.05, -0.02, math.pi / 2))
    after = driver.plan.poses
    np.testing.assert_allclose(after[:, 0], 0.05 - before[:, 1], atol=1e-12)
    np.testing.assert_allclose(after[:, 1], -0.02 + before[:, 0], atol=1e-12)
    np.testing.assert_allclose(after[:, 2], before[:, 2] + math.pi / 2, atol=1e-12)


def test_safe_times_against_their_definition():
    """Every safe time of some points, found again by trying all steps."""
    c = np.array([along(0.3)(k * sip.DT) for k in range(sip.STEPS)])
    mover = sip.Mover(c, c + [0.0, 0.1], np.full(sip.STEPS, 0.36), 0.304, 1, True)
    px, py = np.array([0.0, 0.5, 1.2, 0.3, 2.0]), np.array([0.0, 0.2, 0.1, 0.45, 0.0])
    table = sip.safe_intervals(px, py, [mover], (0.25, 0.6))
    for i in range(5):
        near = np.array([math.hypot(px[i] - a[0], max(0.0, abs(py[i] - a[1] - 0.05) - 0.05)) < 0.36 for a in c])
        free = np.array([not near[max(0, k - 5): k + 13].any() for k in range(sip.STEPS)])
        spans = table.get(i)
        assert (spans is None) == (not near.any())
        if spans is not None:
            told = np.zeros(sip.STEPS, dtype=bool)
            for a, b in spans:
                told[int(round(a / sip.DT)): int(round(b / sip.DT)) + 1] = True
            np.testing.assert_array_equal(told, free)


def test_motions_end_on_the_lattice_and_spare_the_wheels():
    for v_max, w_max in ((0.20, 0.65), (0.18, 0.55)):
        for h, row in enumerate(sip.build_motions(v_max, w_max, 0.21)):
            for m in row:
                assert m.poses[-1, 0] == pytest.approx(m.di * sip.RES_M, abs=1e-9)
                assert m.poses[-1, 1] == pytest.approx(m.dj * sip.RES_M, abs=1e-9)
                turned = math.remainder(m.poses[-1, 2] - m.h1 * math.pi / 4, 2 * math.pi)
                assert abs(turned) < 1e-9
                d = np.diff(m.poses[:-1], axis=0) / sip.DT
                assert (np.hypot(d[:, 0], d[:, 1]) + 0.08 * np.abs(d[:, 2]) <= 0.21).all()
                for t, (x, y) in zip(np.minimum(np.arange(len(m.poses)) * sip.DT, m.duration), m.poses[:, :2]):
                    ok = [math.hypot(x - i * FINE_M, y - j * FINE_M) <= sip.POINT_ERROR_M + 1e-6
                          for i, j, a, b in m.touches if a - 0.006 <= t <= b + 0.006]
                    assert any(ok)


@pytest.mark.parametrize("omega, amp", ((0.95, 0.379), (0.45, 0.933), (0.61, 0.5)))
def test_the_swing_is_found_as_it_is(omega, amp):
    """The frequency came from a list 0.04 rad/s apart: 0.45 was taken for 0.467, 18 cm off after 4.5 s (#149)."""
    for phase in PHASES:
        ts = np.arange(0.0, 14.01, 0.2)
        fit = fit_pca_and_harmonic_imm([(t, 1.0, amp * math.sin(omega * t + phase)) for t in ts])
        assert fit["omega"] == pytest.approx(omega, abs=0.002)
        q = np.arange(0.0, 4.51, 0.1)
        told = fit["p_c"][1] + fit["u_hat"][1] * fit["amp"] * np.sin(fit["omega"] * q + fit["phi"])
        assert np.abs(told - amp * np.sin(omega * (ts[-1] + q) + phase)).max() < 0.02
