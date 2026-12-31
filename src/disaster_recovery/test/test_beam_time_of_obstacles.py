"""An obstacle moves on during the 0.2 s in which the LDS-01 turns once (#152)."""
import math
from typing import Any, List, Tuple

import numpy as np
import pytest

from disaster_recovery.dynamic_tracker import DynamicObstacleTracker, TrackedObstacle, predict_track_trajectory

BEAM_S = 0.2 / 360
PERIOD_S, REACH_M, RADIUS_M = 12.0, 0.8, 0.10          # 0.42 m/s at the most


def swing(t: np.ndarray) -> np.ndarray:
    return REACH_M * np.sin(2.0 * math.pi * t / PERIOD_S)


def one_turn(stamp: float, heading: float, away: float, beam_s: float) -> Any:
    """Ranges in a round room of 3 m; the obstacle swings along y at x = away. Beam k was taken k * beam_s ago."""
    k = np.arange(360)
    a, y = heading + np.radians(k), swing(stamp - k * beam_s)
    along, side = away * np.cos(a) + y * np.sin(a), -away * np.sin(a) + y * np.cos(a)
    with np.errstate(invalid="ignore"):
        return np.where((np.abs(side) < RADIUS_M) & (along > 0.0), along - np.sqrt(RADIUS_M ** 2 - side ** 2), 3.0)


def late_by(beam_s: float, told: float, turn: float = 0.0) -> List[Tuple[float, float, float]]:
    """Errors in m in the plane after the first 10 s: of the swing now and 2 s later, of the filtered place."""
    tracker, out = DynamicObstacleTracker(lidar_offset_x_m=0.0), []
    for n in range(120):
        stamp, heading = 100.0 + 0.2 * n, turn * 0.2 * n
        tracker.update(0.0, 0.0, heading, one_turn(stamp, heading, 0.9, beam_s), stamp, angle_min=0.0,
                       angle_increment=math.radians(1.0), beam_s=told)
        known = [t for t in tracker.tracks.values() if t.is_confirmed]
        if n >= 50:
            assert len(known) == 1, n
            now, later = predict_track_trajectory(known[0], [0.0, 2.0]).centers
            out.append((math.hypot(now[0] - 0.9, now[1] - swing(np.array(stamp))),
                        math.hypot(later[0] - 0.9, later[1] - swing(np.array(stamp + 2.0))),
                        math.hypot(known[0].x - 0.9, known[0].y - swing(np.array(stamp)))))
            assert not told or known[0].radius == pytest.approx(RADIUS_M, abs=0.005), n
    return out


@pytest.mark.parametrize("turn", [0.0, 0.3])
def test_an_obstacle_is_where_it_was_seen_at_the_moment_of_its_beam(turn: float) -> None:
    """Straight ahead the first and the last beam meet: 0.2 s, or 8 cm, lie between its two sides there."""
    now, later, place = np.array(late_by(BEAM_S, BEAM_S, turn)).T
    assert np.quantile(now, 0.9) < 0.01 and np.quantile(later, 0.9) < 0.02 and place.max() < 0.025
    before = np.array(late_by(BEAM_S, 0.0, turn)).T
    assert np.quantile(before[1], 0.9) > 0.04       # 0.39 m if the robot does not turn


@pytest.mark.parametrize("beam", [5, 180, 340])
def test_what_comes_nearer_and_stops_is_not_taken_for_a_moving_thing(beam: int) -> None:
    """0.28 m/s towards the robot until 0.4 s, then it stands. The times of the beams must not add to its speed."""
    tracker, a = DynamicObstacleTracker(lidar_offset_x_m=0.0), math.radians(beam)
    k = np.arange(360)
    for n in range(12):
        away = 1.6 - 0.28 * np.minimum(0.4, 0.2 * n - k * BEAM_S)
        side = away * np.sin(a - np.radians(k))
        with np.errstate(invalid="ignore"):
            near = away * np.cos(a - np.radians(k)) - np.sqrt(0.12 ** 2 - side ** 2)
            ranges: Any = np.where((np.abs(side) < 0.12) & (np.cos(a - np.radians(k)) > 0.0), near, 3.0)
        tracker.update(0.0, 0.0, 0.0, ranges, 100.0 + 0.2 * n, angle_min=0.0, angle_increment=math.radians(1.0),
                       beam_s=BEAM_S)
        if n >= 4:
            assert not any(t.is_confirmed for t in tracker.tracks.values()), n


@pytest.mark.parametrize("beam", [20, 180, 340])
def test_what_stops_is_soon_where_it_stands(beam: int) -> None:
    """It comes at 0.4 m/s until 1.2 s. Told nothing of the beams, the tracker was up to 8 cm behind it on the way."""
    tracker, a, k, off = DynamicObstacleTracker(lidar_offset_x_m=0.0), math.radians(beam), np.arange(360), []
    for n in range(12):
        away = 1.65 - 0.4 * np.minimum(0.2 * n - k * BEAM_S, 1.2)
        side = away * np.sin(a - np.radians(k))
        with np.errstate(invalid="ignore"):
            near = away * np.cos(a - np.radians(k)) - np.sqrt(0.12 ** 2 - side ** 2)
            ranges: Any = np.where((np.abs(side) < 0.12) & (np.cos(a - np.radians(k)) > 0.0), near, 3.0)
        tracker.update(0.0, 0.0, 0.0, ranges, 100.0 + 0.2 * n, angle_min=0.0, angle_increment=math.radians(1.0),
                       beam_s=BEAM_S)
        if n >= 5:
            trk, = tracker.tracks.values()
            off.append(abs(math.hypot(trk.x, trk.y) - (1.65 - 0.4 * min(0.2 * n, 1.2))))
    assert max(off[:2]) < 0.03 and max(off) < 0.07 and max(off[4:]) < 0.02, off


def _farthest_off(things: Any, scans: Tuple[int, int]) -> Tuple[float, int]:
    """How far the tracker puts the first of the things (radius, way) from where it is, and how often over 10 cm."""
    tracker, k, off = DynamicObstacleTracker(lidar_offset_x_m=0.0), np.arange(360), []
    for n in range(scans[1]):
        t, ranges = 0.2 * n, np.full(360, 3.0)
        for radius, way in things:
            x, y = way(t - k * BEAM_S)
            cos, sin = np.cos(np.radians(k)), np.sin(np.radians(k))
            along, side = x * cos + y * sin, y * cos - x * sin
            with np.errstate(invalid="ignore"):
                near = np.where((np.abs(side) < radius) & (along > 0.0), along - np.sqrt(radius ** 2 - side ** 2), 3.0)
            ranges = np.minimum(ranges, near)
        tracker.update(0.0, 0.0, 0.0, ranges.tolist(), 100.0 + t, angle_min=0.0, angle_increment=math.radians(1.0),
                       beam_s=BEAM_S)
        known = [trk for trk in tracker.tracks.values() if trk.is_confirmed]
        if n >= scans[0] and known:
            x, y = things[0][1](np.array([t]))
            off.append(min(math.hypot(trk.x - x[0], trk.y - y[0]) for trk in known))
    return max(off), sum(away > 0.10 for away in off)


def test_a_post_that_comes_into_sight_does_not_take_the_place_of_what_passes_it() -> None:
    """Its points were moved along with the obstacle, which then was put 67 cm off."""
    off, often = _farthest_off([
        (0.10, lambda t: (np.full_like(t, 0.9), -0.75 + 0.45 * t)),
        (0.08, lambda t: (np.where(t > 1.5, 1.08, 50.0), np.full_like(t, -0.22)))], (6, 16))
    assert off < 0.35 and often <= 2, (off, often)


@pytest.mark.parametrize("speed", [0.4, 0.0, -0.4])
def test_points_that_fit_the_circle_already_stay(speed: float) -> None:
    """Known to go left at 0.4 m/s, it does so, has stopped or has turned back. 10 cm in radius, straight ahead."""
    tracker, k = DynamicObstacleTracker(lidar_offset_x_m=0.0), np.arange(360)
    tracker.tracks[0] = TrackedObstacle(0, 1.0, 0.0, 0.0, 0.4, 0.1, np.eye(4), 100.0, 9, 9, True)
    age, side = k * BEAM_S, np.radians(np.where(k > 180, k - 360, k))
    off = np.sin(side) + speed * age * np.cos(side)
    seen = np.abs(off) < 0.099
    away = np.cos(side[seen]) - speed * age[seen] * np.sin(side[seen]) - np.sqrt(0.01 - off[seen] ** 2)
    pts = np.column_stack((away * np.cos(side[seen]), away * np.sin(side[seen])))
    before, ages = pts.copy(), age[seen].copy()
    tracker._bring_to_one_moment(pts, ages, 100.0)
    assert np.ptp(ages) < 1e-9 and (np.abs(pts - before).max() > 0.02) == (speed > 0.0)


def test_each_point_goes_with_the_nearest_obstacle_only() -> None:
    """Two obstacles 5 cm apart, one going left and one slowly right, and a post 20 cm from the edge of one."""
    tracker = DynamicObstacleTracker(lidar_offset_x_m=0.0)
    turn, age = np.radians([-80.0, -40.0, 0.0, 40.0, 80.0]), np.array([0.2, 0.0, 0.2, 0.0, 0.1])
    at_01, seen = [], []
    for tid, (y, vy) in enumerate([(0.0, 0.4), (0.25, -0.1)]):
        tracker.tracks[tid] = TrackedObstacle(tid, 1.0, y, 0.0, vy, 0.1, np.eye(4), 100.0, 9, 9, True)
        near = np.column_stack((1.0 - 0.1 * np.cos(turn), y + 0.1 * np.sin(turn)))
        seen.append(near - age[:, None] * [0.0, vy])
        at_01.append(near - 0.1 * np.array([0.0, vy]))
    pts, ages = np.vstack((*seen, [[1.0, -0.3]])), np.array([*age, *age, 0.15])
    tracker._bring_to_one_moment(pts, ages, 100.0)
    assert pts == pytest.approx(np.vstack((*at_01, [[1.0, -0.3]]))) and ages == pytest.approx([0.1] * 10 + [0.15])


@pytest.mark.parametrize("stop", [12.0, 1e9])
def test_what_swings_and_then_stops(stop: float) -> None:
    """Straight ahead, where its place was 11 cm off without the times of the beams."""
    off, _ = _farthest_off([(0.10, lambda t: (
        np.full_like(t, 0.9), 0.8 * np.sin(2.0 * math.pi * np.minimum(t, stop) / 12.0)))], (55, 75))
    assert off < 0.08, off


@pytest.mark.parametrize("ages", [(0.0, 0.0), (0.0, 0.195), (0.19, 0.01), (0.1, 0.1)])
def test_the_filter_gives_the_exact_answer_for_places_seen_earlier(ages: Tuple[float, float]) -> None:
    """Two places of a thing at constant speed, seen that long before two scans: the answer is known in closed form."""
    tracker = DynamicObstacleTracker(lidar_offset_x_m=0.0, q_acc_base=1e-9, beta_damping=1e-9)
    seen, noise, any_speed = (0.50, 0.53), tracker.meas_noise_std_m, tracker.init_vel_std_mps
    for n in range(2):
        tracker._kf_step_and_associate([(1.0, seen[n], 0.1)], 0.2, 100.0 + 0.2 * n, ages=[ages[n]])
    trk, = tracker.tracks.values()
    H = np.array([[1.0, -0.2 - ages[0]], [1.0, -ages[1]]])          # place and speed at the second scan
    information = H.T @ H / noise ** 2 + np.diag([0.0, any_speed ** -2])
    place, speed = np.linalg.solve(information, H.T @ np.array(seen) / noise ** 2)
    assert (trk.y, trk.vy) == pytest.approx((place, speed), abs=1e-6)
    assert trk.P_4x4[np.ix_([1, 3], [1, 3])] == pytest.approx(np.linalg.inv(information), rel=1e-4)


def test_the_times_of_the_places_never_run_backwards() -> None:
    """From the last beams of one turn to the first of the next, with a turn that took a little less than 0.2 s."""
    tracker = DynamicObstacleTracker(lidar_offset_x_m=0.0)
    for n in range(12):
        ranges: Any = np.full(360, 3.0)
        ranges[range(353, 360) if n % 2 else range(7)] = 1.0
        tracker.update(0.0, 0.0, 0.0, ranges, 100.0 + 0.189083 * n, angle_min=0.0, angle_increment=math.radians(1.0),
                       beam_s=BEAM_S)
        for trk in tracker.tracks.values():
            assert (np.diff([q[0] for q in trk.pos_history]) > 0.0).all(), n


def test_scans_that_are_taken_at_once_are_left_alone() -> None:
    assert np.array(late_by(0.0, 0.0)).max() < 0.005
