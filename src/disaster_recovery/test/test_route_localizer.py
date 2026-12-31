"""The route localizer (Phase 5) in small worlds of straight walls, where the true pose is known exactly."""

import math

import numpy as np
import pytest

from disaster_recovery.route_localizer import Anchor, Match, RouteLocalizer, Surfaces, between, compose, surface_normals

SENSOR = (-0.032, 0.0)
ANGLES = 6.28 * np.arange(360) / 359


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


# A corridor of 12 m with two niches and a cupboard, open into a room at the far end
WORLD = box(-1.0, -0.8, 12.0, 0.8) + box(2.0, 0.55, 2.6, 0.8) + box(6.5, -0.8, 7.3, -0.5) + box(9.0, 0.6, 9.3, 0.8)


def look(pose, world, rng=None, tilt=None):
    """Points of one scan in base_link, in beam order: 360 rays of at most 3.5 m with 1 cm of noise."""
    ox, oy, th = compose(pose, (*SENSOR, 0.0))
    dx, dy = np.cos(ANGLES + th), np.sin(ANGLES + th)
    best: np.ndarray = np.full(360, np.inf)
    for x0, y0, x1, y1 in world:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            r = ((x0 - ox) * ey - (y0 - oy) * ex) / den
            s = ((x0 - ox) * dy - (y0 - oy) * dx) / den
        best = np.where((r > 0.12) & (s >= 0) & (s <= 1) & (r < best), r, best)
    if rng is not None:
        best = best + rng.normal(0, 0.01, 360)
    if tilt is not None:
        best = np.minimum(best, tilt)
    ok = best <= 3.5
    return np.stack((best[ok] * np.cos(ANGLES[ok]) + SENSOR[0], best[ok] * np.sin(ANGLES[ok]) + SENSOR[1]), 1)


class Drive:
    """A robot that drives, its odometry with an error of scale, and the localizer that listens."""

    def __init__(self, world, gyro=0.0, wheels=0.0, seed=1):
        self.world, self.gyro, self.wheels, self.rng = world, gyro, wheels, np.random.default_rng(seed)
        self.true = self.raw = (0.0, 0.0, 0.0)
        self.t = 0.0
        self.loc = RouteLocalizer(SENSOR)
        for _ in range(3):
            self.tick(0.0, 0.0, True)

    def tick(self, way, turn, out, wheel_way=None, tilt=None):
        """One scan period: way in metres, turn in radians. wheel_way: what the wheels say when they slip or are
        pushed."""
        self.true = compose(self.true, (way, 0.0, turn))
        said = way if wheel_way is None else wheel_way
        self.raw = compose(self.raw, (said * (1 + self.wheels), 0.0, turn * (1 + self.gyro)))
        self.t += 0.2
        return self.loc.update(self.t, self.raw, look(self.true, self.world, self.rng, tilt), out)

    def go(self, metres, out, **k):
        for _ in range(int(round(abs(metres) / 0.036))):
            self.tick(math.copysign(0.036, metres), 0.0, out, **k)

    def turn(self, angle, out):
        for _ in range(int(round(abs(angle) / 0.12))):
            self.tick(0.0, math.copysign(0.12, angle), out)

    @property
    def error(self):
        return math.hypot(self.loc.pose[0] - self.true[0], self.loc.pose[1] - self.true[1])


def test_between_undoes_compose():
    a, b = (1.0, -2.0, 0.7), (0.3, 0.4, -1.1)
    assert between(a, compose(a, b)) == pytest.approx(b)


def test_normals_of_a_noisy_wall_point_at_the_sensor():
    pts, nor = surface_normals(look((0.0, 0.0, 0.0), [(-3.0, 0.5, 3.0, 0.5)], np.random.default_rng(0)), SENSOR)
    assert len(pts) > 60
    assert (nor[:, 1] < 0).all()
    assert np.degrees(np.std(np.arcsin(nor[:, 0]))) < 5.0


def test_comes_home_with_a_gyro_that_is_one_per_cent_off():
    d = Drive(WORLD, gyro=0.01, wheels=0.01)
    d.go(9.0, True)
    d.turn(math.pi, False)
    d.go(9.0, False)
    raw_error = math.hypot(d.raw[0] - d.true[0], d.raw[1] - d.true[1])
    assert raw_error > 0.2
    assert d.error < 0.02


def test_learns_the_scale_of_the_gyro():
    d = Drive(WORLD, gyro=0.008)
    d.go(2.0, True)
    for _ in range(4):
        d.turn(math.pi, True)
    assert d.loc.x[3] == pytest.approx(0.008 / 1.008, abs=0.002)


def test_a_bare_corridor_does_not_invent_a_place_along_it():
    """Two parallel walls and nothing else: the wheels alone know how far it went, and the scan must not contradict
    them."""
    d = Drive([(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)])
    d.go(8.0, True)
    assert abs(d.loc.pose[0] - d.true[0]) < 0.05
    assert abs(d.loc.pose[1] - d.true[1]) < 0.02
    assert d.loc.P[0, 0] > 25 * d.loc.P[1, 1]  # and it knows that it does not know


def test_follows_the_scan_when_something_pushes_the_robot():
    d = Drive(WORLD)
    d.go(8.0, True)
    for _ in range(10):
        d.tick(0.028, 0.0, True, wheel_way=0.0)
    assert d.error < 0.05  # of 0.28 m


def test_something_that_moves_along_a_bare_corridor_does_not_drag_it():
    walls = [(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)]
    d = Drive(walls)
    for k in range(200):
        x = 1.6 + 0.05 * k
        d.world = walls + box(x, -0.2, x + 0.3, 0.2)
        d.tick(0.036, 0.0, True)
    assert abs(d.loc.pose[0] - d.true[0]) < 0.10


def test_something_that_crosses_a_corridor_is_no_door_frame():
    """A box that comes and goes beside the robot must not send the robot to another niche that looks the same."""
    niches = [w for k in range(6) for w in box(2.0 * k + 1.0, 0.55, 2.0 * k + 1.3, 0.8)]
    walls = [(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)] + niches
    d = Drive(walls)
    d.go(6.0, True)
    for k in range(60):
        x, y = d.true[0] + 1.0 - 0.01 * k, 0.4 * math.sin(0.2 * k)
        d.world = walls + box(x, y - 0.2, x + 0.3, y + 0.2)
        d.tick(0.02, 0.0, True)
        assert d.error < 0.05


def test_spinning_wheels_on_a_tilted_robot_do_not_move_it():
    """Climbing on debris the LiDAR sees the floor and the wheels turn on the spot; standing level again it is found
    where it was."""
    d = Drive(WORLD)
    d.go(4.0, True)
    known = len(d.loc.anchors)
    for _ in range(60):
        d.tick(0.0, 0.0, True, wheel_way=0.04, tilt=0.9 + 0.3 * np.sin(ANGLES))
    assert math.hypot(d.raw[0] - d.true[0], d.raw[1] - d.true[1]) > 2.0
    for _ in range(3):
        d.tick(0.0, 0.0, True)
    assert d.error < 0.03
    assert len(d.loc.anchors) == known


def test_finds_the_place_again_after_a_slip_of_half_a_metre():
    d = Drive(WORLD)
    d.go(8.0, True)
    d.turn(math.pi, False)
    d.go(1.0, False)
    for _ in range(12):
        d.tick(0.036, 0.0, False, wheel_way=0.08, tilt=0.8 + 0.2 * np.cos(ANGLES))  # nothing to match meanwhile
    assert d.error > 0.4
    d.go(1.0, False)
    assert d.error < 0.03


def test_new_debris_and_a_detour_do_not_mislead_it():
    d = Drive(WORLD, gyro=0.005)
    d.go(9.0, True)
    d.world = WORLD + box(4.0, -0.3, 4.3, 0.0) + box(1.0, 0.1, 1.2, 0.4)
    d.turn(math.pi, False)
    d.go(3.5, False)
    d.turn(-0.6, False)
    d.go(0.8, False)
    d.turn(1.2, False)
    d.go(0.8, False)
    d.turn(-0.6, False)
    d.go(3.0, False)
    assert d.error < 0.03


def test_too_few_points_leave_the_odometry_alone():
    loc = RouteLocalizer(SENSOR)
    loc.update(0.0, (0.0, 0.0, 0.0), np.zeros((0, 2)), True)
    assert not loc.update(0.2, (0.04, 0.0, 0.0), np.array([[1.0, 0.0]] * 5), True)
    assert loc.pose == pytest.approx((0.04, 0.0, 0.0), abs=1e-3)
    assert loc.reason == 'too few points'


def test_finds_the_route_again_metres_away_from_where_the_wheels_put_it():
    """Wheels that spin for three metres on debris, the link lost, and the robot comes free only on its way home."""
    d = Drive(WORLD)
    d.go(8.0, True)
    d.turn(math.pi, True)
    for _ in range(75):
        d.tick(0.0, 0.0, True, wheel_way=-0.04, tilt=0.9 + 0.3 * np.sin(ANGLES))
    for _ in range(40):
        d.tick(0.036, 0.0, False, tilt=0.9 + 0.3 * np.sin(ANGLES))
    assert d.error > 1.0
    assert d.loc.lost
    d.go(5.0, False)
    assert d.error < 0.03
    assert not d.loc.lost


def test_an_encoder_that_jumps_does_not_carry_the_robot_away():
    d = Drive(WORLD)
    d.go(3.0, True)
    d.tick(0.0, 0.0, True, wheel_way=15.0)
    d.go(1.0, True)
    assert d.error < 0.03


# ---------------------------------------------------------------- what two independent audits found (26 December 2026)


def predicted(x, P, raw, dt=0.2):
    loc = RouteLocalizer(SENSOR)
    loc.start_from((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    loc.x, loc.P = np.array(x, dtype=float), np.array(P, dtype=float)
    loc._predict(raw, dt)
    return loc


def test_the_covariance_follows_the_derivatives_of_the_prediction():
    x, raw, h = np.array([0.3, -0.2, 0.6, 0.027, -0.018]), (0.085, 0.023, 0.47), 1e-6
    F = np.stack([(predicted(x + d, np.zeros((5, 5)), raw).x - predicted(x - d, np.zeros((5, 5)), raw).x) / (2 * h)
                  for d in h * np.eye(5)], 1)
    noise = predicted(x, np.zeros((5, 5)), raw).P
    A = np.random.default_rng(0).normal(size=(5, 5))
    assert np.abs(predicted(x, A @ A.T, raw).P - noise - F @ A @ A.T @ F.T).max() < 1e-7


def test_the_pose_between_two_scans_is_the_one_the_next_scan_starts_from():
    x, raw = np.array([0.3, -0.2, 0.6, 0.027, -0.018]), (0.085, 0.023, 0.47)
    loc = predicted(x, np.zeros((5, 5)), raw)
    before = RouteLocalizer(SENSOR)
    before.start_from((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    before.x = x.copy()
    assert before.at(raw) == pytest.approx(loc.pose, abs=1e-12)


def test_the_scale_of_the_gyro_counts_for_whole_turns_too():
    loc, raw = RouteLocalizer(SENSOR), (0.0, 0.0, 0.0)
    loc.start_from(raw, raw, 0.0)
    loc.x[3] = 0.01
    for _ in range(40):
        raw = compose(raw, (0.0, 0.0, 2 * math.pi / 40))
        loc._predict(raw, 0.2)
        loc.raw = raw
    assert loc._heading() == pytest.approx(-0.02 * math.pi, abs=1e-9)


def test_an_odometry_that_starts_again_from_zero_does_not_turn_the_robot():
    d = Drive(WORLD)
    d.go(5.0, True)
    d.turn(math.pi, False)
    d.go(2.0, False)
    d.raw = (0.0, 0.0, 0.0)
    for _ in range(5):
        d.tick(0.0, 0.0, False)
    assert d.error < 0.03
    assert abs(math.remainder(d.loc.pose[2] - d.true[2], 2 * math.pi)) < 0.03
    assert not d.loc.lost


def test_without_returns_it_knows_that_it_is_lost_and_finds_the_place_again():
    """Seven metres of open floor, and half a metre of slip that no scan shows."""
    walls = [(-1.0, -0.8, 4.0, -0.8), (-1.0, 0.8, 4.0, 0.8), (-1.0, -0.8, -1.0, 0.8)] + box(1.5, 0.55, 2.0, 0.8)
    walls += [(12.0, -0.8, 16.0, -0.8), (12.0, 0.8, 16.0, 0.8), (16.0, -0.8, 16.0, 0.8)]
    d = Drive(walls)
    d.go(14.0, True)
    d.turn(math.pi, False)
    d.go(5.0, False)
    assert d.loc.lost
    d.go(0.5, False, wheel_way=0.0)
    d.go(7.0, False)
    assert d.error < 0.03
    assert not d.loc.lost


def test_a_wall_hides_the_anchors_behind_it():
    """The next corridor, one metre beside, looks the same: standing there is not standing here."""
    d = Drive(WORLD)
    d.go(5.0, True)
    scan = look((3.0, 0.0, 0.0), [(-1.0, -0.4, 12.0, -0.4), (-1.0, 0.4, 12.0, 0.4)], d.rng)
    assert d.loc._around((3.0, 1.1, 0.0), scan) == []


def test_what_stood_still_is_not_hidden_by_what_did_not():
    wall = Anchor((0.0, 0.0, 0.0), np.array([[1.0, 0.5]]), np.array([[-1.0, 0.0]]), np.array([1.0]))
    guest = Anchor((0.0, 0.0, 0.0), np.array([[1.0, 0.5]]), np.array([[0.0, -1.0]]), np.array([0.1]))
    both = Surfaces([wall, guest])
    j, _ = both.nearest(np.array([1.0]), np.array([0.5]), 0.10, False)
    assert both.trust[j[0]] == 1.0


def test_one_weak_mark_is_pulled_onto_and_not_overshot():
    """Four points across a corridor of two hundred along it, 8 cm away, and a prediction that hardly knows the
    place."""
    along = np.linspace(-1.5, 1.5, 100)
    ref = np.vstack((np.stack((along, 0 * along - 0.8), 1), np.stack((along, 0 * along + 0.8), 1),
                     [[1.2, y] for y in (-0.03, -0.01, 0.01, 0.03)]))
    nor = np.vstack((np.tile([0.0, 1.0], (100, 1)), np.tile([0.0, -1.0], (100, 1)), np.tile([-1.0, 0.0], (4, 1))))
    loc = RouteLocalizer(SENSOR)
    loc.start_from((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    loc.anchors = [Anchor((0.0, 0.0, 0.0), ref, nor, np.ones(204))]
    loc.where = np.zeros((1, 2))
    loc.weight = np.ones(204)
    m = loc._lay_over(ref - [0.08, 0.0], nor, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                      np.linalg.inv(np.diag([0.5, 0.5, 0.05]) ** 2), [0], 0.35)
    assert m is not None
    assert m.pose[0] == pytest.approx(0.08, abs=0.005)


def test_doubtful_anchors_do_not_become_sure_on_the_way_back():
    """Taken while the wheels were spinning, they lie in the wrong place and still agree with themselves."""
    d = Drive(WORLD)
    d.go(6.0, True)
    d.loc.doubtful, d.loc.doubtful_scans = len(d.loc.anchors) - 10, [0, 0]
    d.loc.sure = d.loc.anchors[d.loc.doubtful - 1].pose
    d.turn(math.pi, False)
    d.go(0.9, False)
    assert d.loc.doubtful is not None
    d.go(3.4, False)  # past them, on anchors that were never in doubt
    assert d.loc.doubtful is None
    assert d.error < 0.03


def test_doubtful_anchors_that_were_passed_unseen_do_not_keep_it_from_coming_home():
    """Found on 26 December: one doubtful anchor at the far end, and the robot stood before the start for minutes."""
    d = Drive(WORLD)
    d.go(6.0, True)
    d.turn(math.pi, False)
    d.go(1.6, False)
    d.loc.doubtful = len(d.loc.anchors) - 1  # out of reach by now, like the last place that was sure
    d.loc.sure = d.loc.anchors[-2].pose
    d.go(1.5, False)
    assert d.loc.doubtful is None
    assert d.loc.sure_of_home
    assert d.error < 0.03


def test_a_start_with_few_points_is_still_a_start():
    """Three short pieces of wall: too little to look for the robot with, enough to stop at."""
    few = [(-0.6, -0.30, -0.6, 0.0), (0.2, 0.9, 0.5, 0.9), (0.4, -1.0, 0.7, -1.0)]
    d = Drive(few + box(2.0, 0.55, 2.6, 0.8) + [(1.5, -0.8, 9.0, -0.8), (1.5, 0.8, 9.0, 0.8), (9.0, -0.8, 9.0, 0.8)])
    d.go(4.0, True)
    d.turn(math.pi, False)
    d.go(4.0, False)
    assert d.error < 0.05
    assert d.loc.sure_of_home


def test_a_long_way_without_a_scan_that_fits_is_not_the_start():
    d = Drive(WORLD)
    d.go(4.0, True)
    d.turn(math.pi, False)
    d.world = []
    d.go(4.0, False)
    assert not d.loc.sure_of_home


def test_empty_scans_neither_spend_nor_restore_the_way_allowed_while_lost():
    d = Drive(WORLD)
    d.go(1.0, True)
    for k in range(250):
        # Three metres with a view, four without, then another three with a view.
        d.world = [] if 75 <= k < 175 else WORLD
        d.tick(0.0, 0.0, False, wheel_way=(-1)**k * 0.04, tilt=0.4 if d.world else None)
        if k == 174:
            assert d.loc.lost and not d.loc.hold
    assert d.loc.hold
    d.world = []
    d.tick(0.0, 0.0, False)
    assert d.loc.hold
    d.world = WORLD
    d.tick(0.0, 0.0, False)
    assert not d.loc.lost and not d.loc.hold


@pytest.mark.parametrize('crossed', [True, False])
def test_a_new_wall_in_a_known_gap_or_outside_the_route(crossed):
    d = Drive(WORLD)
    d.go(1.0, True)
    if crossed:
        d.world = []
        d.go(8.0, True)
    d.world = [(1.0, 1.5, 10.0, 1.5)]
    d.go(-6.0 if crossed else 6.0, False)
    assert d.loc.lost
    assert d.loc.hold == (not crossed)


def test_newly_visible_wall_does_not_break_the_chain_of_anchors():
    angles = np.linspace(-0.5, 0.5, 19)
    x, y = 3.6 * np.cos(angles), 3.6 * np.sin(angles)
    d = Drive([(-1.0, -0.32, -1.0, 0.32)] + list(zip(x[:-1], y[:-1], x[1:], y[1:])))
    d.go(0.65, True)
    assert not d.loc.lost and d.error < 0.03


def test_limit_counts_the_return_even_if_outbound_wheels_spun():
    d = Drive(WORLD)
    d.go(1.0, True)
    for _ in range(110):
        d.tick(0.0, 0.0, True, wheel_way=0.04, tilt=0.4)
    for _ in range(100):
        d.tick(0.0, 0.0, False, wheel_way=-0.04, tilt=0.4)
    assert d.loc.lost and not d.loc.hold
    for _ in range(30):
        d.tick(0.0, 0.0, False, wheel_way=-0.04, tilt=0.4)
    assert d.loc.hold


def test_jump_and_blank_scan_prevent_departure():
    d = Drive(WORLD)
    d.go(1.0, True)
    d.world = []
    d.tick(0.0, 0.0, False, wheel_way=15.0)
    assert d.loc.hold and not d.loc.sure_of_home


# Round 1, C: a carried robot and a single crate in place of a pair.
def rock(seed):
    """A way between two walls of rock, 4.4 m apart, with two boxes: no two metres look the same."""
    g, x = np.random.default_rng(seed), np.arange(-2.0, 18.0, 0.8)
    walls = box(3.2, 0.8, 3.7, 1.3) + box(8.4, -1.2, 8.9, -0.7)
    for side in (-2.2, 2.2):
        y = side + g.uniform(-0.25, 0.25, len(x))
        walls += list(zip(x[:-1], y[:-1], x[1:], y[1:]))
    return walls


@pytest.mark.parametrize('seed', [2, 3, 4])
def test_a_robot_that_was_carried_is_found_and_never_sure_of_a_wrong_place(seed):
    """Moved 3.5 m on by hand. It was looked for no farther than the wheels had gone, so never where it was; and a scan
    of which two fifths fitted, and none of the marks, made it sure of the start 3 m away from it."""
    d = Drive(rock(seed))
    d.go(11.0, True)
    d.turn(math.pi, False)
    d.true = compose(d.true, (3.5, 0.0, 0.0))
    d.go(0.2, False)
    assert d.loc.lost
    for _ in range(100):
        d.tick(0.036, 0.0, False)
        assert d.loc.lost or d.error < 0.10
    assert not d.loc.lost


def test_a_crate_that_looks_like_another_is_not_the_other():
    """Every crate had another one opposite it. One that stands alone is somewhere else, however well it fits."""
    d = Drive([w for x, y in ((3.0, 0.7), (3.2, -1.3), (6.0, 0.7), (6.6, -1.3)) for w in box(x, y, x + 0.8, y + 0.5)])
    d.go(9.0, True)
    d.turn(math.pi, False)
    d.world = box(5.2, 0.7, 6.0, 1.2)
    d.go(0.5, False)
    for _ in range(120):
        d.tick(0.036, 0.0, False)
        assert d.loc.lost


def test_parallel_walls_cannot_clear_a_jump_along_a_corridor():
    d = Drive([(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)])
    d.go(1.0, True)
    d.true = compose(d.true, (2.0, 0.0, 0.0))
    d.tick(0.0, 0.0, False, wheel_way=15.0)
    assert d.error > 1.9
    assert d.loc.hold and not d.loc.sure_of_home
    for _ in range(6):
        d.tick(0.0, 0.0, False)
        assert not d.loc.sure_of_home
    assert not d.loc.hold and d.loc.lost


# ---------------------------------------------------------------- a robot that has lost its place (B122 and B002)

TILTED = 0.9 + 0.3 * np.sin(ANGLES)


def test_a_scan_of_the_floor_does_not_turn_the_robot_against_its_gyro():
    """B122: on debris three scans in a row fitted with another heading, 32 deg in all. The gyro knew better."""
    d = Drive(WORLD)
    d.go(4.0, True)
    for _ in range(4):
        d.tick(0.0, 0.0, True, wheel_way=0.04, tilt=TILTED)
    assert d.loc.lost
    for _ in range(4):
        d.t += 0.2
        d.loc.update(d.t, d.raw, look(compose(d.true, (0.0, 0.0, 0.25)), WORLD, d.rng), True)
    assert abs(math.remainder(d.loc.pose[2] - d.true[2], 2 * math.pi)) < 0.10


def test_going_on_through_a_hall_full_of_new_debris_is_not_going_astray():
    """The reckoning is right, and nothing it sees was there on the way out: that speaks against nothing."""
    walls = [(-1.0, -0.8, 4.0, -0.8), (-1.0, 0.8, 4.0, 0.8), (-1.0, -0.8, -1.0, 0.8)] + box(1.5, 0.55, 2.0, 0.8)
    walls += [(18.0, -0.8, 22.0, -0.8), (18.0, 0.8, 22.0, 0.8), (22.0, -0.8, 22.0, 0.8)]
    d = Drive(walls)
    d.go(20.0, True)
    d.turn(math.pi, False)
    d.world = walls + [w for k in range(9) for w in box(5.0 + 1.4 * k, 0.4 * (-1) ** k, 5.4 + 1.4 * k, 0.9 * (-1) ** k)]
    lost = 0
    for _ in range(int(19.0 / 0.036)):
        d.tick(0.036, 0.0, False)
        lost += d.loc.lost
        assert not d.loc.hold
    assert lost > 200
    assert d.error < 0.05
    assert not d.loc.lost


def test_where_everything_that_should_be_there_is_missing_it_has_gone_astray():
    d = Drive(rock(2))
    d.go(14.0, True)
    d.turn(math.pi, False)
    d.world = [(-30.0, -0.7, 50.0, -0.7), (-30.0, 0.9, 50.0, 0.9), (5.0, -0.7, 5.0, 0.9)]  # a bare corridor
    d.go(4.5, False)
    assert d.loc.lost and not d.loc.hold
    d.go(1.5, False)
    assert d.loc.hold


# ---------------------------------------------------------------- not how much is known, but what is missing


@pytest.mark.parametrize('seed', [2, 3, 4])
def test_two_metres_beside_its_route_it_is_found(seed):
    """Most of what it sees from there no anchor saw. The boxes that should be in view are all there."""
    g, x, walls = np.random.default_rng(seed), np.arange(-2.0, 18.0, 0.8), []
    for side in (-2.6, 4.6):
        y = side + g.uniform(-0.3, 0.3, len(x))
        walls += list(zip(x[:-1], y[:-1], x[1:], y[1:]))
    walls += [w for a, b in ((2.0, -1.5), (5.0, 1.0), (8.0, -1.4), (11.0, 1.2)) for w in box(a, b, a + 0.6, b + 0.4)]
    d = Drive(walls)
    d.go(11.0, True)
    d.turn(math.pi, False)
    d.true = compose(d.true, (2.0, -2.0, 0.0))
    found = None
    for k in range(60):
        d.tick(0.036, 0.0, False)
        assert d.loc.lost or d.error < 0.10 or k < 4
        found = k if found is None and k > 4 and not d.loc.lost else found
    assert found is not None
    assert d.error < 0.05


@pytest.mark.parametrize('seed', [2, 3])
def test_new_walls_do_not_hide_a_place_where_everything_else_still_is(seed):
    walls = rock(seed)
    d = Drive(walls)
    d.go(11.0, True)
    d.turn(math.pi, False)
    d.true = compose(d.true, (2.2, 0.3, 0.0))
    d.world = walls + box(6.0, -2.0, 6.4, -0.3) + box(7.2, 0.2, 7.6, 2.0)
    d.go(2.0, False)
    assert not d.loc.lost
    assert d.error < 0.05


@pytest.mark.parametrize('seed', [2, 3])
def test_where_every_point_fits_a_way_without_marks_is_known_too(seed):
    """The wheels spin for 3.4 m between two walls of rock and nothing else, and it slides half a metre."""
    d = Drive(rock(seed))
    d.go(8.0, True)
    d.turn(math.pi, True)
    d.go(4.5, True)
    for _ in range(100):
        d.tick(0.0, 0.0, True, wheel_way=0.034, tilt=TILTED)
    d.true = compose(d.true, (0.0, 0.55, 0.0))
    for _ in range(12):
        d.tick(0.0, 0.0, False)     # it does not have to drive for it
    assert not d.loc.lost
    assert d.error < 0.05


def test_new_debris_around_the_start_does_not_keep_it_from_coming_home():
    """A third of what it sees was there before, and all of that still is."""
    old = box(-0.9, 0.5, -0.5, 0.8) + box(0.3, -1.2, 0.7, -0.9) + box(2.0, 0.55, 2.6, 0.8)
    old += [(1.5, -0.8, 9.0, -0.8), (1.5, 0.8, 9.0, 0.8), (9.0, -0.8, 9.0, 0.8)]
    new = ((-1.7, -1.0), (-0.8, -1.4), (0.6, 1.0), (-1.6, 0.1), (-0.2, 1.4), (1.2, -1.8), (-1.8, 1.2), (0.1, -2.0),
           (1.0, 1.9))
    d = Drive(old)
    d.go(4.0, True)
    d.turn(math.pi, False)
    d.world = old + [w for x, y in new for w in box(x, y, x + 0.5, y + 0.5)]
    d.go(4.0, False)
    for _ in range(10):
        d.tick(0.0, 0.0, False)
        assert d.loc.sure_of_home
    assert d.error < 0.03


def test_what_comes_into_range_puts_no_anchor_in_doubt():
    """An anchor at the origin saw a box. Two metres on, the robot sees it still, and a wall that was out of reach."""
    crate, wall = box(1.0, 0.8, 1.6, 1.2), [(4.6, -2.0, 4.6, 2.5)]
    d = Drive(crate + wall)
    loc, d.true = d.loc, (1.9, 0.0, 0.0)
    pts, nor = surface_normals(look(d.true, d.world, d.rng), SENSOR)
    loc.weight = np.ones(len(pts))
    m = loc._lay_over(pts, nor, d.true, d.true, np.linalg.inv(np.diag([0.1, 0.1, 0.05]) ** 2), [0], 0.15)
    assert m is not None and m.share < 0.40
    assert loc._share_in_range(m, [0], pts) > 0.70


@pytest.mark.parametrize('thrown', [True, False])
def test_an_odometry_that_jumped_is_worth_nothing_only_where_the_place_is_another(thrown):
    """B002: thrown three metres, it drove on for minutes. An odometry that starts again in the middle of a hall, where
    nothing can be seen, says nothing about the robot."""
    walls = [(-1.0, -0.8, 4.0, -0.8), (-1.0, 0.8, 4.0, 0.8), (-1.0, -0.8, -1.0, 0.8)] + box(1.5, 0.55, 2.0, 0.8)
    walls += [(12.0, -0.8, 16.0, -0.8), (12.0, 0.8, 16.0, 0.8), (16.0, -0.8, 16.0, 0.8)] + box(13.0, 0.5, 13.5, 0.8)
    d = Drive(walls)
    d.go(15.0, True)
    d.turn(math.pi, False)
    d.go(1.0 if thrown else 7.0, False)
    if thrown:
        d.world = [(-30.0, -3.0, 50.0, -3.0), (-30.0, 2.9, 50.0, 2.9)]
    d.raw = (0.0, 0.0, 0.0)
    for _ in range(6):
        d.tick(0.0, 0.0, False)
    assert d.loc.lost
    assert d.loc.hold == thrown
    assert not d.loc.sure_of_home
    if not thrown:
        d.go(7.0, False)
        assert not d.loc.lost
        assert d.loc.sure_of_home
        assert d.error < 0.05


def test_first_move_after_a_stationary_recovery_checks_the_new_view():
    d = Drive(WORLD)
    d.go(1.0, True)
    for _ in range(5):
        d.tick(0.0, 0.0, False, tilt=0.4)
    assert d.loc.lost
    for _ in range(6):
        d.tick(0.0, 0.0, False)
    assert not d.loc.lost and d.error < 0.03
    d.tick(0.036, 0.0, False, tilt=0.4)
    assert d.loc.lost and not d.loc.hold and not d.loc.sure_of_home
    d.tick(0.0, 0.0, False)
    assert not d.loc.hold and not d.loc.lost
    d.tick(0.036, 0.0, False)
    assert not d.loc.hold and d.error < 0.03


@pytest.mark.parametrize('pairs', [26, 30])
def test_perfect_share_on_a_small_patch_without_marks(monkeypatch, pairs):
    # Isolate the far-candidate decision. In B141 all 26 pairs agreed at the wrong place.
    d = Drive(WORLD)
    loc = d.loc
    loc.misses, loc.unsure_m, loc.accepted = 9, 8.0, False
    pts, nor = surface_normals(look(d.true, WORLD), SENSOR)
    pick = np.linspace(0, len(pts) - 1, pairs, dtype=int)
    loc.weight = np.ones(pairs)
    m = Match((1.5, 0.0, 0.0), np.eye(3) * 1e4, 1.0, 0.01, (0.19, 0.8), (1.0, 0.0), pairs)
    monkeypatch.setattr(loc, '_lay_over', lambda *args: m)
    monkeypatch.setattr(loc, '_expected', lambda *args: (0, 1.0, 0.0, 0.09))
    for _ in range(5):
        loc._search(pts[pick], nor[pick], pts)
    assert loc.lost == (pairs < 30)


# ---------------------------------------------------------------- what an independent review found (27 December 2026)


def test_an_odometry_that_starts_again_in_a_hall_on_the_way_out_does_not_strand_the_robot():
    """The anchors after the hall never became part of the route: nine metres on, every scan fitting and the place
    right to 9 cm, it stood still for good when the link broke."""
    walls = [(-1.0, -0.8, 4.0, -0.8), (-1.0, 0.8, 4.0, 0.8), (-1.0, -0.8, -1.0, 0.8)] + box(1.5, 0.55, 2.0, 0.8)
    walls += [(12.0, -0.8, 22.0, -0.8), (12.0, 0.8, 22.0, 0.8), (22.0, -0.8, 22.0, 0.8)] + box(13.0, 0.5, 13.5, 0.8)
    d = Drive(walls + box(16.0, -0.8, 16.6, -0.5))
    d.go(8.0, True)
    d.raw = (0.0, 0.0, 0.0)
    d.go(9.0, True)
    d.turn(math.pi, False)
    assert not d.loc.hold and not d.loc.lost
    d.go(17.0, False)
    assert d.loc.sure_of_home and d.error < 0.05


def test_new_anchors_after_a_jump_show_the_way_back_but_not_the_start():
    """A bare corridor behind the hall: they are part of the route, and the place along them is still unconfirmed."""
    walls = [(-1.0, -0.8, 4.0, -0.8), (-1.0, 0.8, 4.0, 0.8), (-1.0, -0.8, -1.0, 0.8)]
    d = Drive(walls + [(12.0, -0.8, 60.0, -0.8), (12.0, 0.8, 60.0, 0.8)])
    d.go(8.0, True)
    d.raw = (0.0, 0.0, 0.0)
    d.loc.update(d.t + 0.2, d.raw, look(d.true, d.world, d.rng), True)
    d.loc.doubtful, d.loc.doubtful_scans = 5, [20, 20]
    d.loc._settle()
    assert d.loc.doubtful is None and d.loc.broke and not d.loc.sure_of_home


def test_a_link_that_comes_back_for_a_moment_does_not_give_another_five_metres():
    d = Drive(WORLD)
    d.go(1.0, True)
    for k in range(135):
        d.tick(0.0, 0.0, False, wheel_way=(-1)**k * 0.04, tilt=0.4)
    assert d.loc.hold
    for _ in range(5):
        d.tick(0.0, 0.0, True, tilt=0.4)
    d.tick(0.0, 0.0, False, tilt=0.4)
    assert d.loc.lost and d.loc.hold
    d.tick(0.0, 0.0, True)
    assert not d.loc.lost and d.loc.strayed == 0.0


def test_a_jump_before_the_way_begins_leaves_no_trace():
    d = Drive([(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)])
    d.loc.reset()
    d.loc.start_from((0.4, 0.1, 0.9), (0.4, 0.1, 0.9), 0.0)
    d.loc.rebase((0.4, 0.1, 0.9), (0.0, 0.0, 0.0))
    d.loc.start_from((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.2)
    d.t, d.raw = 0.2, (0.0, 0.0, 0.0)
    d.go(1.0, True)
    d.go(-1.0, False)
    assert not d.loc.lost and d.loc.sure_of_home


def test_walls_that_fit_do_not_hide_that_every_mark_is_missing():
    """Moved on by a metre while the odometry started again, it kept a route that is a metre too short. On the way back
    not one of 300 marks was there for 129 scans, and it was sure of the start a metre before it: every wall that
    fitted cleared the votes of the search."""
    d = Drive(WORLD)
    d.go(6.0, True)
    d.true, d.raw = compose(d.true, (1.0, 0.0, 0.0)), (0.0, 0.0, 0.0)
    d.go(3.0, True)
    assert d.error > 0.9
    d.turn(math.pi, False)
    d.go(9.0, False)
    assert d.error < 0.05
    d.go(1.0, False)
    assert d.loc.sure_of_home and d.error < 0.05


def test_k_votes_expire_when_a_search_loses_its_view(monkeypatch):
    # Four votes, no returns, then a single false but identical far hypothesis.
    d = Drive(WORLD)
    loc = d.loc
    loc.adrift, loc.accepted = 8, False
    pts, nor = surface_normals(look(d.true, WORLD), SENSOR)
    pick = np.linspace(0, len(pts) - 1, 30, dtype=int)
    loc.weight = np.ones(30)
    wrong = Match((1.5, 0., 0.), np.eye(3) * 1e4, 1., .01, (.19, .8), (1., 0.), 30)
    monkeypatch.setattr(loc, '_lay_over', lambda *args: wrong)
    monkeypatch.setattr(loc, '_expected', lambda *args: (0, 1., 0., .09))
    for _ in range(4):
        loc._now_sure()
        loc._search(pts[pick], nor[pick], pts)
    assert loc.agreed == 4
    for _ in range(3):
        d.world = []
        d.tick(0., 0., False)
    loc._search(pts[pick], nor[pick], pts)
    assert d.error < .02 and loc.agreed == 1


def test_k_ending_drift_or_rebasing_discards_the_previous_candidate():
    d = Drive(WORLD)
    loc = d.loc
    loc.adrift, loc.agreed, loc.found = 8, 4, (1., 0., 0.)
    d.tick(0., 0., False)
    assert loc.adrift < 8 and loc.found is None and loc.agreed == 0
    loc.adrift, loc.agreed, loc.found = 8, 4, (1., 0., 0.)
    loc.rebase(d.raw, (2., 0., 0.))
    assert loc.found is None and loc.agreed == 0


def test_k_missing_marks_block_home_even_when_no_other_candidate_wins():
    walls = [(-10., -.8, 18., -.8), (-10., .8, 18., .8)]
    d = Drive(walls + box(.8, .35, 1.4, .8))
    d.go(3., True)
    d.world = walls
    d.go(-3., False)
    assert d.loc.adrift >= 8 and not d.loc.sure_of_home


def test_k_no_anchors_is_not_proof_of_arrival_after_metres_on_wheels():
    d = Drive([])
    d.go(.36, True)
    d.go(-.36, False)
    assert d.loc.sure_of_home
    d.go(3., True)
    d.go(1., True, wheel_way=0.)
    d.go(-3., False)
    assert d.error > .9 and not d.loc.sure_of_home


def test_k_a_stationary_fix_elsewhere_needs_a_fit_from_a_new_position():
    d = Drive(WORLD)
    d.go(3., True)
    d.true = compose(d.true, (-1., 0., 0.))  # carried, and the wheels do not say so
    for _ in range(5):
        d.tick(0., 0., False, tilt=.4)
    assert d.loc.lost
    for _ in range(15):
        d.tick(0., 0., False)
    assert not d.loc.lost and not d.loc.hold and d.error < .02 and not d.loc.sure_of_home
    d.go(-.18, False)
    assert not d.loc.sure_of_home
    # Another occlusion at the predicted pose cannot waive or restart the original distance check.
    for _ in range(5):
        d.tick(0., 0., False, tilt=.4)
    assert d.loc.lost and d.loc.contradicted
    for _ in range(5):
        d.tick(0., 0., False)
    assert not d.loc.lost and not d.loc.sure_of_home
    d.go(-.18, False)
    assert d.loc.sure_of_home and d.error < .02


def test_people_who_step_up_to_the_robot_at_the_start_do_not_keep_it_from_arriving():
    """24 closed loops: they hid the walls for some seconds and left. 17 times the robot then stood 9 cm from the start,
    right to a few millimetres, and waited for good to drive 0.30 m."""
    d = Drive(WORLD)
    d.go(2., True)
    d.go(-1.94, False)
    for _ in range(10):
        d.tick(0., 0., False, tilt=.4)
    assert d.loc.lost and not d.loc.sure_of_home
    for _ in range(5):
        d.tick(0., 0., False)
    assert d.loc.sure_of_home and d.error < .02


@pytest.mark.parametrize('carried', [False, True])
def test_one_familiar_crate_after_a_conflict_does_not_identify_the_start(carried):
    """The same crate is visible at both sites. Only the second site also has two walls.
    At home the same partial match can be caused by a temporary obstruction."""
    crate = box(.45, .5, 1.45, 1.3)
    corner = [(-1.5, -1.5, -1.5, 1.5), (-1.5, 1.5, 1.5, 1.5)]
    world = crate + [(x, y + 6., u, v + 6.) for x, y, u, v in crate + corner]
    d = Drive(world)
    d.go(2., True)
    d.go(-1.94, False)
    for _ in range(10):
        d.tick(0., 0., False, tilt=.4)
    assert d.loc.lost and d.loc.contradicted
    predicted = d.loc.pose
    if carried:
        d.true = compose(d.true, (0., 6., 0.))
    else:
        d.world = world + corner
    for _ in range(10):
        d.tick(0., 0., False)
        assert not d.loc.lost and d.loc._same(predicted, d.loc.pose)
        assert math.hypot(*d.loc.pose[:2]) < .1 and d.loc.last.share < .4
        assert not d.loc.sure_of_home
    if carried:
        assert d.error > 5.9
    else:
        d.world = world
        for _ in range(5):
            d.tick(0., 0., False)
        assert d.loc.sure_of_home and d.error < .02


def test_k_a_far_beam_cannot_wrap_or_index_past_the_search_map():
    d = Drive(WORLD)
    d.loc.misses = 9
    pts, nor = surface_normals(look(d.true, WORLD), SENSOR)
    d.loc.weight = np.ones(len(pts))
    d.loc._search(pts * 8, nor, pts)
    assert d.loc.lost


def test_k_jump_wall_support_allows_a_bounded_return_after_ten_seconds():
    # An end feature is missing, both side walls still agree. A jump forbids arrival.
    walls = [(-10., -.8, 18., -.8), (-10., .8, 18., .8)]
    d = Drive(walls + box(.8, .35, 1.4, .8))
    d.go(2., True)
    d.world, d.raw = walls, (0., 0., 0.)
    for _ in range(50):
        d.tick(0., 0., False)
        assert d.loc.hold
    for _ in range(2):
        d.tick(0., 0., False)
    assert not d.loc.hold and d.loc.broke and not d.loc.sure_of_home
    for k in range(130):
        d.tick(0., 0., False, wheel_way=(-1)**k * .04)
    assert d.loc.hold and not d.loc.sure_of_home
    d.tick(0., 0., True)
    d.tick(0., 0., False)
    assert d.loc.hold


def test_k_a_jump_without_any_familiar_surface_stays_stopped():
    d = Drive(WORLD)
    d.go(1., True)
    d.raw, d.world = (0., 0., 0.), []
    for _ in range(60):
        d.tick(0., 0., False)
    assert d.loc.hold and not d.loc.sure_of_home


def test_k_short_round_trip_without_an_anchor_checks_each_leg():
    # open1 loses the link after 0.74 m. Neither leg exceeds the existing 1 m odometric fallback.
    d = Drive([])
    d.go(.74, True)
    d.go(-.74, False)
    assert d.loc.sure_of_home
    d.go(.40, True)
    d.go(-.40, False)
    assert not d.loc.sure_of_home  # toggling the link did not start a new mission


def test_k_old_votes_expire_even_if_no_scan_callback_arrived():
    d = Drive(WORLD)
    d.loc.adrift, d.loc.agreed, d.loc.found = 10, 4, (1., 0., 0.)
    d.t += 2.
    d.tick(0., 0., False)
    assert d.loc.found is None and d.loc.agreed == 0


def test_k_a_known_empty_hall_is_not_a_timed_wall_probe():
    entry = [(-1., -.8, 4., -.8), (-1., .8, 4., .8), (-1., -.8, -1., .8)]
    d = Drive(entry + [(18., -.8, 22., -.8), (18., .8, 22., .8), (22., -.8, 22., .8)])
    d.go(21., True)
    d.turn(math.pi, False)
    d.go(7., False)
    d.raw = (0., 0., 0.)
    d.go(5.5, False)
    assert d.loc.broke and not d.loc.hold and not d.loc.sure_of_home
    d.go(8.5, False)
    assert d.loc.sure_of_home and d.error < .05


def test_k_stationary_search_can_change_places_while_the_walls_still_fit(monkeypatch):
    # A drift search can overturn the prediction without ever entering lost.
    d = Drive(WORLD)
    d.go(1., True)
    loc = d.loc
    loc.adrift = 10

    def relocate(*args):
        loc.x[0] -= 1.
        loc.adrift = 0

    monkeypatch.setattr(loc, '_search', relocate)
    d.tick(0., 0., False)
    assert not loc.lost and d.error > .9 and not loc.sure_of_home
