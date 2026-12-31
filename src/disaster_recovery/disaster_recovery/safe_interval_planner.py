"""
Past obstacles that swing to and fro: when to go, where to wait and when to step aside (#150).

A plan is a list of poses in time, found by safe interval path planning (safe_interval_search.py) in the forecast of the
tracker. The driver follows it, checks it against every new forecast and replaces it when it no longer holds. Used only
while a confirmed moving obstacle comes near the way or the robot. Everywhere else the A* planner drives.
"""

from __future__ import annotations

import copy
import math
import sys
import threading
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

import numpy as np

from .crossing_lane_scheduler import CrossingDecision
from .dynamic_tracker import predict_track_trajectory
from .safe_interval_search import (
    BODY_RADIUS_M, DT, HALF_N, HALF_TRACK_M, HORIZON_S, N, NF, NW, POINT_ERROR_M, RES_M, STEPS, TURN_EXTRA_S,
    WALL_POINT_M, Motion, Mover, Table, _departure, _wrap, build_motions,
)
from .safe_intervals_c import between_cells, dist_grid, safe_intervals, search

__all__ = ["HALF_TRACK_M", "HORIZON_S", "SafeIntervalDriver", "on_known_wall"]

CLOSE_M = 0.18              # nearer than this to where an obstacle comes, the safety filter turns a waiting robot away
# Least distance (m) to a wall from the middle of either circle of the safety filter: the first that leaves a way.
# The filter may see them 2 cm closer than they are; at 0.155 m it still stopped the robot next to gate posts. The
# last one is for places that are narrower than that, not for getting past an obstacle sooner.
WALLS_M = (0.18, 0.16, 0.10)
# How far (m) from the way back a plan may go. What the LiDAR has not seen counts as free: a plan went round a door that
# was hard to pass through a wall out of sight, the robot met the wall, came back, and made the same plan again
WAY_M = 1.0
EDGE = 0.5                  # of a cell: a wall seen by the LiDAR may lie anywhere in its cell of the map


@dataclass
class TimedPlan:
    t0: float
    poses: np.ndarray       # (k, 3) every DT, world
    speeds: np.ndarray      # (k, 2) v, w
    reaches_goal: bool
    safe_until: float       # time from t0 until which its last place is safe
    expansions: int
    pace: float = 1.0       # share of the full speed it was made for
    wall_m: float = WALLS_M[0]      # least distance to a wall it was made with

    @property
    def duration(self) -> float:
        return (len(self.poses) - 1) * DT

    @property
    def lasting(self) -> bool:
        """Whether the robot may stay where the plan ends."""
        return math.isinf(self.safe_until)


def _comes_close(px: np.ndarray, py: np.ndarray, movers: Sequence[Mover]) -> np.ndarray:
    """Which places an obstacle comes nearer to than CLOSE_M beyond its reach, at any time."""
    out = np.zeros(px.shape, dtype=bool)
    for m in movers:
        far = float(m.reach.max()) + CLOSE_M
        lo, hi = np.minimum(m.a, m.b).min(axis=0) - far, np.maximum(m.a, m.b).max(axis=0) + far
        box = (px >= lo[0]) & (px <= hi[0]) & (py >= lo[1]) & (py <= hi[1])
        a, d, r = m.a[::4], (m.b - m.a)[::4], m.reach[::4] + CLOSE_M
        qx, qy = px[box][:, None] - a[None, :, 0], py[box][:, None] - a[None, :, 1]
        s = np.clip((qx * d[None, :, 0] + qy * d[None, :, 1]) / np.maximum((d * d).sum(axis=1), 1e-12), 0.0, 1.0)
        out[box] |= ((qx - s * d[None, :, 0]) ** 2 + (qy - s * d[None, :, 1]) ** 2 < r ** 2).any(axis=1)
    return out


def _wait_further_away(steps: List[Tuple[float, Optional[Motion], int]], table: Table,
                       close: np.ndarray) -> List[Tuple[float, Optional[Motion], int]]:
    """
    The same plan with its waits moved back to places that no obstacle comes close to.

    The search waits as late as it can, right at the edge. There the safety filter turned the robot away from the
    obstacle, time after time, and it was never ready when the gap came.
    """
    out, near = list(steps), close.ravel()
    for i in range(1, len(out)):
        start, motion, cell = out[i]
        before = out[i - 1]
        assert motion is not None
        wait = start - (before[0] + before[1].duration if before[1] is not None else before[0])
        if wait < 0.2 or not near[cell]:
            continue
        for j in range(i - 1, 0, -1):
            t, moved, at = out[j]
            assert moved is not None
            base = 2 * (at // N) * NF + 2 * (at % N)
            if _departure(table, base, moved, t + wait, t + wait) is None:
                break
            here = table.get(base)
            earlier = out[j - 1]
            since = earlier[0] + (earlier[1].duration if earlier[1] is not None else 0.0)
            if here is not None and not any(a <= since + 1e-9 and b >= t + wait - 1e-9 for a, b in here):
                continue
            if not near[at] or j == 1:
                out[j:i] = [(q + wait, m, c) for q, m, c in out[j:i]]
                break
    return out


class Lattice:
    """The places of one search, around the robot, turned by axis (rad), and how far they are from the walls."""

    def __init__(self, pose: Tuple[float, float, float], goal: Tuple[float, float], axis: float,
                 wall_distance: Callable[[np.ndarray, np.ndarray], np.ndarray],
                 circles: Tuple[float, float] = (0.020, 0.060)) -> None:
        self.pose, self.axis = pose, axis
        x0, y0, th0 = pose
        c, s = math.cos(axis), math.sin(axis)
        u = (np.arange(NW) - 4 * HALF_N) * WALL_POINT_M
        lx, ly = np.meshgrid(u, u, indexing="ij")
        px, py = x0 + c * lx - s * ly, y0 + s * lx + c * ly
        self.clear = wall_distance(px, py)
        ends = np.array([circles[0], -circles[1]])
        here = float(wall_distance(x0 + ends * math.cos(th0), y0 + ends * math.sin(th0)).min())
        # Standing closer to a wall than it should, the robot may still move off, but neither circle any closer.
        # 0.015 m covers the WALL_POINT_M / sqrt(2) = 0.0141 m quantization of wall lookup points during initial turns.
        self.excused = (lx * lx + ly * ly <= (0.16 + max(circles)) ** 2) & (self.clear >= here - 0.015)
        self.px, self.py = px[::2, ::2], py[::2, ::2]
        gx, gy = c * (goal[0] - x0) + s * (goal[1] - y0), -s * (goal[0] - x0) + c * (goal[1] - y0)
        shrink = min(1.0, (HALF_N - 1) * RES_M / max(1e-9, abs(gx), abs(gy)))
        self.goal = (HALF_N + int(round(gx * shrink / RES_M)), HALF_N + int(round(gy * shrink / RES_M)))

    def keep_to(self, way: np.ndarray) -> None:
        """Bar the places further than WAY_M from the points (k, 2) of the way and from the robot."""
        x, y = self.px[::2, ::2, None], self.py[::2, ::2, None]
        near = (x[..., 0] - self.pose[0]) ** 2 + (y[..., 0] - self.pose[1]) ** 2 <= WAY_M ** 2
        near |= ((x - way[:, 0]) ** 2 + (y - way[:, 1]) ** 2 <= WAY_M ** 2).any(axis=2)
        at = (np.arange(NW) + 2) // 4       # the wall points around each lattice point
        self.clear = np.where(near[np.ix_(at, at)], self.clear, 0.0)


def timed_plan(
    now: float,
    lattice: Lattice,
    movers: Sequence[Mover],
    limits: Tuple[float, float],
    pads: Tuple[float, float],
    motions: List[List[Motion]],
    close: np.ndarray,
    most: int,
) -> Optional[TimedPlan]:
    """
    Plan to the goal of the lattice past the movers.

    limits: v_max, w_max (m/s, rad/s). close: lattice points that an obstacle comes close to.
    most: places searched at the most.
    """
    table = safe_intervals(lattice.px.ravel(), lattice.py.ravel(), movers, pads)
    v, w = 0.95 * limits[0], 0.90 * limits[1]
    out, walled, wall = None, False, WALLS_M[0]
    for wall_m in WALLS_M:
        if wall_m < WALLS_M[1] and out is not None and not walled:
            break
        clear = np.where(lattice.excused, np.maximum(lattice.clear, wall_m), lattice.clear)
        found = search(motions, clear, table, lattice.pose[2] - lattice.axis, lattice.goal, v, w, wall_m, close, most)
        if found is None:
            return None
        walled = found[4]
        if out is None or (found[1] and not out[1]):
            out, wall = found, wall_m
        if out[1]:
            break
    assert out is not None
    plan = _timed_plan(now, lattice.pose, lattice.axis, (_wait_further_away(out[0], table, close), *out[1:4]), w)
    plan.wall_m = wall
    return plan


def _timed_plan(now: float, pose: Tuple[float, float, float], axis: float,
                found: Tuple[List[Tuple[float, Optional[Motion], int]], bool, float, int], w: float) -> TimedPlan:
    """The steps of the search as poses and speeds every DT, in the world."""
    steps, reached, safe_until, expansions = found
    x0, y0, th0 = pose
    knots: List[np.ndarray] = [np.array([[0.0, 0.0, 0.0, th0 - axis]])]
    h = steps[0][2]
    off = _wrap(h * math.pi / 4 - (th0 - axis))
    turn = 0.0 if abs(off) <= 0.12 else abs(off) / w + TURN_EXTRA_S
    if turn > 0.0:
        knots.append(np.array([[turn, 0.0, 0.0, th0 - axis + off]]))
    theta = th0 - axis + off
    for start, motion, cell in steps[1:]:
        assert motion is not None
        bx, by = (cell // N - HALF_N) * RES_M, (cell % N - HALF_N) * RES_M
        ts = np.minimum(np.arange(len(motion.poses)) * DT, motion.duration)
        rel = motion.poses[:, 2] - motion.poses[0, 2]
        knots.append(np.column_stack((start + ts, bx + motion.poses[:, 0], by + motion.poses[:, 1], theta + rel)))
        theta += float(rel[-1])
    k = np.concatenate(knots)
    t = np.arange(0.0, k[-1, 0] + DT, DT)
    q = np.stack([np.interp(t, k[:, 0], k[:, i]) for i in (1, 2, 3)], axis=1)
    c, s = math.cos(axis), math.sin(axis)
    poses = np.stack((x0 + c * q[:, 0] - s * q[:, 1], y0 + s * q[:, 0] + c * q[:, 1], q[:, 2] + axis), axis=1)
    d = np.diff(poses, axis=0, append=poses[-1:]) / DT
    ahead = d[:, 0] * np.cos(poses[:, 2]) + d[:, 1] * np.sin(poses[:, 2])
    return TimedPlan(now, poses, np.column_stack((ahead, d[:, 2])), reached, safe_until, expansions)


def movers_from_tracks(tracks: Sequence[Any], now: float, margin: float) -> List[Mover]:
    """
    Where the tracked obstacles can be. margin scales the allowance for the error of the forecast (1 = one deviation).

    A swing seen for half a period is known: both ends were seen, or nearly. Of any other obstacle only its line is
    known; it can be anywhere on it that its speed allows, and it can turn back.
    """
    out = []
    taus = np.arange(STEPS) * DT
    for trk in tracks:
        touch = float(trk.radius) + BODY_RADIUS_M
        late = max(0.0, now - float(trk.last_update_stamp))
        known = swing_is_known(trk)
        if known:
            p = predict_track_trajectory(trk, taus + late)
            sig = np.minimum(0.12, p.sigmas)
            u = np.asarray(trk.imm_u_hat, dtype=np.float64)
            u_norm = float(np.hypot(u[0], u[1]))
            if u_norm >= 1e-9:
                u = u / u_norm
                # Transverse error (p_c, radius, axis tilt) stays bounded (~1.5 cm) while phase/frequency
                # uncertainty grows along the swing axis u_hat.
                perp = np.minimum(0.015, sig)
                along = (margin * (sig - perp))[:, None]
                a, b = p.centers - along * u, p.centers + along * u
                reach = touch + POINT_ERROR_M + margin * perp
            else:
                a = b = p.centers
                reach = touch + POINT_ERROR_M + margin * sig
        else:
            u = np.array([trk.vx, trk.vy], dtype=np.float64)
            speed = float(np.hypot(u[0], u[1]))
            u = u / speed if speed >= 0.10 else np.asarray(trk.imm_u_hat, dtype=np.float64)
            far = np.minimum(1.5, max(0.15, min(0.5, max(speed, float(trk.max_speed_seen)))) * (taus + late))[:, None]
            here = np.array([trk.x, trk.y], dtype=np.float64)
            a, b = here - far * u, here + far * u
            reach = np.full(STEPS, touch + POINT_ERROR_M + 0.03 * margin)
        out.append(Mover(a, b, reach, touch, int(trk.track_id), known))
    return out


def swing_is_known(trk: Any) -> bool:
    hist = trk.pos_history
    return bool(
        trk.imm_valid and trk.imm_mu_harm >= 0.8 and trk.imm_harm_rmse <= 0.05 and len(hist) >= 10
        and (hist[-1][0] - hist[0][0]) * trk.imm_omega >= 2.8
    )


def _and_stay(poses: np.ndarray, seconds: float = 3.0) -> np.ndarray:
    """The poses, and the last one kept until the given time if they end sooner."""
    more = int(round(seconds / DT)) - len(poses)
    return np.concatenate((poses, np.repeat(poses[-1:], more, axis=0))) if more > 0 else poses


def _way_gone(path: np.ndarray) -> np.ndarray:
    """How far (m) along a path of (k, 2) points each of them is."""
    gone = np.zeros(len(path))
    gone[1:] = np.cumsum(np.hypot(*np.diff(path, axis=0).T))
    return gone


def _near_any(path: np.ndarray, movers: Sequence[Mover]) -> np.ndarray:
    """Which points (k, 2) an obstacle comes near at any time."""
    out = np.zeros(len(path), dtype=bool)
    for m in movers:
        q = path[:, None, :] - m.a[None, ::5]
        d = (m.b - m.a)[None, ::5]
        part = np.clip((q * d).sum(axis=2) / np.maximum((d * d).sum(axis=2), 1e-12), 0.0, 1.0)[..., None]
        out |= (np.hypot(*np.moveaxis(q - part * d, 2, 0)) < m.touch + 0.12).any(axis=1)
    return out


def way_past(path: np.ndarray, waypoints: Sequence[Any], movers: Sequence[Mover]) -> np.ndarray:
    """
    The way, lengthened until 0.5 m of it lie past the last place that an obstacle comes near.

    The A* path ends at a waypoint. Where that lies in the way of an obstacle no plan can end safely, and the robot
    waited in front of the door for good. The waypoints (home first) go on from there as the robot came.
    """
    if not len(path):
        return path
    left = [np.array([float(w.x), float(w.y)]) for w in waypoints]
    if left:
        dists = [float(np.hypot(*(w - path[-1]))) for w in left]
        idx = int(np.argmin(dists))
        past = dists[idx] <= 0.20 or (
            idx > 0 and float(np.dot(left[idx] - path[-1], left[idx - 1] - left[idx])) < 0.0
        )
        left = left[:idx] if past else left[: idx + 1]
    more = 0.0
    while left and more < 3.5 and _near_any(path[_way_gone(path) >= _way_gone(path)[-1] - 0.5], movers).any():
        step = left.pop() - path[-1]
        far = float(np.hypot(*step))
        if far < 1e-6:
            continue
        n = max(1, int(math.ceil(far / 0.08)))
        path = np.concatenate((path, path[-1] + step * (np.arange(1, n + 1) / n)[:, None]))
        more += far
    return path


def least_gap(poses: np.ndarray, first: int, movers: Sequence[Mover]) -> float:
    """Least distance (m) between robot and obstacles along poses given every DT, the first at forecast step first."""
    gap = math.inf
    k = np.minimum(first + np.arange(len(poses)), STEPS - 1)
    for m in movers:
        a, d = m.a[k], m.b[k] - m.a[k]
        q = poses[:, :2] - a
        s = np.clip((q * d).sum(axis=1) / np.maximum((d * d).sum(axis=1), 1e-12), 0.0, 1.0)[:, None]
        gap = min(gap, float(np.hypot(*(q - s * d).T).min()) - m.touch)
    return gap


def _in_plain_sight(dx: float, dy: float, heading: float, radius: float, scan: np.ndarray) -> bool:
    """Whether the LiDAR looks through the place (dx, dy) from the robot: nothing in front of it, and nothing on it."""
    d = math.hypot(dx, dy)
    if not radius + 0.15 < d < 3.0 or not len(scan):
        return False
    turn = np.arctan2(scan[:, 1], scan[:, 0]) + heading - math.atan2(dy, dx)
    there = np.abs(np.arctan2(np.sin(turn), np.cos(turn))) < 0.7 * math.asin(radius / d)
    far = np.hypot(scan[there, 0], scan[there, 1])
    # Beams without a return are not among the points: some that came back from behind it are needed to say so
    return bool(len(far) >= 3 and far.min() > d + radius)


def hiding_places(trk: Any, now: float, rx: float, ry: float, rth: float, scan: Optional[np.ndarray]) -> List[Any]:
    """
    The obstacle where it may be hidden: at the first places on its line, to either side of where it was seen last, that
    the LiDAR does not look through. It may come out of there at any time. Empty: its line is in plain sight for 1 m.
    """
    ux, uy = trk.imm_u_hat
    out = []
    for side in (1.0, -1.0):
        for s in np.arange(0.0, 1.01, 0.1):
            x, y = trk.x + side * s * ux, trk.y + side * s * uy
            if scan is None or not _in_plain_sight(x - rx, y - ry, rth, float(trk.radius), scan):
                ghost = copy.copy(trk)
                ghost.x, ghost.y, ghost.vx, ghost.vy, ghost.last_update_stamp = x, y, 0.2 * ux, 0.2 * uy, now
                ghost.imm_valid = ghost.is_confirmed = False        # nobody has seen it there
                out.append(ghost)
                break
    return out


class _MapCopy:
    """A grid map as it is now, for a thread to read while the map goes on changing."""

    def __init__(self, grid: Any, field: str) -> None:
        for name in ("res", "n", "origin_ix", "origin_iy", "static_occ_thresh"):
            if hasattr(grid, name):
                setattr(self, name, getattr(grid, name))
        setattr(self, field, np.array(getattr(grid, field)))


def _points(walls: Sequence[Tuple[float, np.ndarray]]) -> Optional[np.ndarray]:
    return np.concatenate([q for _, q in walls]) if walls else None


@lru_cache(maxsize=16)
def _motions(v_max: float, w_max: float, wheel_max: float, circles: Tuple[float, float],
             back_max: float) -> List[List[Motion]]:
    return build_motions(v_max, w_max, wheel_max, circles, back_max)


# Building six tables in Python can keep the Pi's timer thread waiting for the
# GIL repeatedly in a single callback. Only shorten the interpreter time slice
# during background preparation. It is process-wide, so count overlapping jobs.
_WARM_SLICE_S = 0.0001
_warm_lock = threading.Lock()
_warming = 0
_restore_slice: Optional[Tuple[float, float]] = None


def _prepare_motions(v_max: float, w_max: float, wheel_max: float, circles: Tuple[float, float],
                     back_max: float) -> List[List[Motion]]:
    global _warming, _restore_slice
    with _warm_lock:
        if not _warming:
            previous = sys.getswitchinterval()
            if previous > _WARM_SLICE_S:
                sys.setswitchinterval(_WARM_SLICE_S)
                _restore_slice = previous, sys.getswitchinterval()
        _warming += 1
    try:
        return _motions(v_max, w_max, wheel_max, circles, back_max)
    finally:
        with _warm_lock:
            _warming -= 1
            if not _warming and _restore_slice is not None:
                previous, applied = _restore_slice
                _restore_slice = None
                if sys.getswitchinterval() == applied:
                    sys.setswitchinterval(previous)


def _clear_goal(lattice: Lattice, close: np.ndarray) -> None:
    """If the chosen goal lies inside a wall or debris (e.g. an outbound waypoint after drift/debris),
    move it to the nearest reachable cell that is clear of walls and obstacles, so _time_to_goal does not
    falsely mark the whole doorway walled-off and drop wall_m to 0.10 m."""
    gx, gy = lattice.goal
    if lattice.clear[4 * gx, 4 * gy] >= WALLS_M[1]:
        return
    lat_clear = lattice.clear[::4, ::4]
    centre = (HALF_N, HALF_N)
    ii, jj = np.meshgrid(np.arange(N), np.arange(N), indexing="ij")
    d2g = (ii - gx) ** 2 + (jj - gy) ** 2
    for thr in (WALLS_M[0], WALLS_M[1]):
        free = lat_clear >= thr - 0.06
        seen = np.zeros((N, N), dtype=bool)
        seen[centre] = True
        q = [centre]
        head = 0
        while head < len(q):
            cx, cy = q[head]
            head += 1
            for dx in (-1, 0, 1):
                nx = cx + dx
                if not (0 <= nx < N):
                    continue
                for dy in (-1, 0, 1):
                    ny = cy + dy
                    if (dx or dy) and 0 <= ny < N and not seen[nx, ny] and free[nx, ny]:
                        seen[nx, ny] = True
                        q.append((nx, ny))
        cand = seen & (lat_clear >= thr) & (~close) & (d2g <= (0.8 / RES_M) ** 2)
        if cand.any():
            ci, cj = np.nonzero(cand)
            best = int(np.argmin(d2g[ci, cj]))
            lattice.goal = (int(ci[best]), int(cj[best]))
            return


def _make_plan(start: float, pose: Tuple[float, float, float], goal: Tuple[float, float], axis: float,
               speeds: Tuple[float, float, float, Tuple[float, float], float], tracks: Sequence[Any], grid: Any,
               tracker: Optional[Any], semantic: Sequence[Tuple[float, float, float]],
               walls: Sequence[Tuple[float, np.ndarray]], pace: float, way: np.ndarray, most: int,
               ) -> Tuple[Optional[TimedPlan], int]:
    """The plan with the widest margins for which the robot is safe now and at the end; with less if need be."""
    v_max, w_max = speeds[:2]
    moves = _motions(*speeds)
    lattice = Lattice(pose, goal, axis, wall_distance_map(grid, tracker, tracks, semantic, _points(walls)), speeds[3])
    lattice.keep_to(way)
    movers_full = movers_from_tracks(tracks, start, 1.0)
    all_known = all(
        m.known for m in movers_full
        if SafeIntervalDriver._comes_near(pose[0], pose[1], way, [m])
    )
    close = _comes_close(lattice.px[::2, ::2], lattice.py[::2, ::2], movers_full)
    _clear_goal(lattice, close)
    best: Tuple[Optional[TimedPlan], int] = (None, 0)
    for level, (margin, *pads) in enumerate(SafeIntervalDriver.LEVELS):
        movers = movers_full if level == 0 else movers_from_tracks(tracks, start, margin)
        plan = timed_plan(start, lattice, movers, (v_max, w_max), (pads[0], pads[1]), moves, close, most)
        if plan is None:
            continue
        plan.pace = pace
        if plan.reaches_goal:
            return plan, level
        if best[0] is None or (plan.lasting and not best[0].lasting) or (
                not best[0].lasting and plan.safe_until > best[0].safe_until + 0.5):
            best = (plan, level)
        if best[0] is not None and best[0].lasting and (level >= 1 or not all_known):
            return best
    return best


@dataclass
class _Job:
    """A plan in the making: it starts at the time start, from where the robot will be by then."""

    start: float
    reason: str
    result: Any             # Future of (plan, level)
    moved: Tuple[float, float, float] = (0.0, 0.0, 0.0)     # correction of the frame since: x, y, turn
    waits: bool = False     # the wider search of a waiting robot: being late with it says nothing about the others


class SafeIntervalDriver:
    """
    Drives the robot past moving obstacles. Takes the place of CrossingLaneScheduler and is asked the same way.

    A plan takes 0.1-0.5 s on the Raspberry Pi. It is made for the moment planning_s from now while the robot goes on
    with the one it has; a control loop that waited for it instead drove into the walls in 23 of 48 simulated corridors.
    """

    REPLAN_S = 1.0
    OFF_TRACK_M = 0.10
    OFF_HEADING = 0.40
    WALL_CHECK_S = 0.4      # walls come into sight on the way: how often the plan is checked against them
    WALL_SLACK_M = 0.012    # how much closer a wall may turn out to be before the plan is given up
    WALLS_SEEN_S = 3.0      # how long a scan counts for where the walls are
    REMEMBER_S = 30.0       # a known swing that is hidden goes on as it did: 10 s ahead it is still good to 3 cm
    GONE_S = 1.0            # where it should be in plain sight and is not for this long, it is forgotten
    # Allowance for the forecast; how much earlier and later (s) than planned the robot may be. It is late, not early:
    # the safety filter stops it for a moment next to an obstacle or a door post, and nothing makes it faster.
    LEVELS = ((1.0, 0.25, 0.25), (0.4, 0.15, 0.15), (0.0, 0.05, 0.05))

    def __init__(self, wheel_speed_max: float = 0.21, circles: Tuple[float, float] = (0.020, 0.060),
                 planning_s: float = 0.4, in_thread: bool = False, back_max: float = 0.10) -> None:
        """
        planning_s: how long before its start a plan is begun. in_thread: compute it beside the control loop, as the
        robot needs it; otherwise at once, for simulations that wait for the controller, and used only planning_s later.
        back_max: speed (m/s) that the safety filter lets the robot back away with. Plans that counted on 0.095 m/s
        where it allowed 0.06 came out of the way too late.
        """
        self.wheel_max = float(wheel_speed_max) if wheel_speed_max > 0.0 else 0.21
        self._base_planning_s = float(planning_s)
        self.planning_s, self.back_max = float(planning_s), float(back_max)
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="sipp") if in_thread else None
        self.circles = (float(circles[0]), float(circles[1]))
        self._warm: List[Future[Any]] = []
        self.reset()

    def prepare(self, v_max: float, w_max: float) -> None:
        """Work out the motions before they are needed: that takes the Raspberry Pi 0.35 s per pace."""
        if self._pool is not None:
            for warm in self._warm:
                warm.cancel()
            self._warm = [
                self._pool.submit(_prepare_motions, v_max * p, w_max, self.wheel_max, self.circles, self.back_max)
                for p in (1.0, 0.90, 0.85, 0.80, 0.75, 0.70)
            ]

    def close(self) -> None:
        """Cancel queued work when the owning node goes away."""
        if self._pool is not None:
            # Join a running startup table to restore the interpreter time slice.
            # A normal plan clears _warm before submission. Do not wait on a search.
            self._pool.shutdown(wait=bool(self._warm), cancel_futures=True)
            self._warm = []

    def reset(self) -> None:
        for warm in self._warm:
            warm.cancel()
        self._warm = []
        old_job = getattr(self, "_job", None)
        if old_job is not None:
            old_job.result.cancel()
        self.planning_s = self._base_planning_s
        self.plan: Optional[TimedPlan] = None
        self.last_decision = CrossingDecision(active=False, mode="INACTIVE")
        self._memory: Dict[int, Tuple[Any, float]] = {}
        self._missed: Dict[int, float] = {}         # since when a remembered obstacle is not where it should be
        self._astray: Set[int] = set()      # remembered ones that were not where they should be: hidden on their line
        self._walls: List[Tuple[float, np.ndarray]] = []        # points of the latest scans, world
        self._goal: Optional[Tuple[float, float]] = None
        self._axis = 0.0
        self._speed = 0.0
        self.pace = 1.0         # share of the speed asked for that the robot really makes
        self._been: List[Tuple[float, float, float, float]] = []        # time, place and speed asked for, last 2 s
        self._job: Optional[_Job] = None
        self._last_search = -math.inf
        self._last_wall_check = -math.inf
        self._last_near = -math.inf
        self.level = 0
        self.searches = 0

    @property
    def active(self) -> bool:
        return self.last_decision.active

    def sync_icp_correction(self, old_corr: Tuple[float, float, float], new_corr: Tuple[float, float, float]) -> None:
        """Move the plan and the remembered obstacles with the corrected frame."""
        turn = _wrap(new_corr[2] - old_corr[2])
        c, s = math.cos(turn), math.sin(turn)
        tx = new_corr[0] - (c * old_corr[0] - s * old_corr[1])
        ty = new_corr[1] - (s * old_corr[0] + c * old_corr[1])

        def move(x: Any, y: Any) -> Tuple[Any, Any]:
            return tx + c * x - s * y, ty + s * x + c * y

        if self.plan is not None:
            p = self.plan.poses
            self.plan.poses = np.column_stack((*move(p[:, 0], p[:, 1]), p[:, 2] + turn))
        if self._job is not None:
            x, y, a = self._job.moved
            self._job.moved = (*move(x, y), a + turn)
        if self._goal is not None:
            self._goal = move(*self._goal)
        self._axis = _wrap(self._axis + turn)
        self._been = [(t, *move(x, y), v) for t, x, y, v in self._been]
        self._walls = [(t, np.column_stack(move(q[:, 0], q[:, 1]))) for t, q in self._walls]
        for trk, _ in self._memory.values():
            trk.x, trk.y = move(trk.x, trk.y)
            trk.vx, trk.vy = c * trk.vx - s * trk.vy, s * trk.vx + c * trk.vy
            trk.imm_p_c = move(*trk.imm_p_c)
            ux, uy = trk.imm_u_hat
            trk.imm_u_hat = (c * ux - s * uy, s * ux + c * uy)
            if getattr(trk, "pos_history", None):
                trk.pos_history = tuple((ht, *move(hx, hy)) for ht, hx, hy in trk.pos_history)

    def step(
        self,
        rx: float,
        ry: float,
        rth: float,
        v_max: float,
        w_max: float,
        now_sec: float,
        confirmed_tracks: Sequence[Any],
        path_world: Optional[Sequence[Tuple[float, float]]] = None,
        waypoint_stack: Optional[Sequence[Any]] = None,
        subgoal_xy: Optional[Tuple[float, float]] = None,
        local_grid: Optional[Any] = None,
        dynamic_tracker: Optional[Any] = None,
        scan_pts: Optional[np.ndarray] = None,
        scan_corrupted: bool = False,
        semantic_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        applied_v: Optional[float] = None,
    ) -> CrossingDecision:
        """
        One control tick. Inactive: no moving obstacle comes near the way, the A* planner drives.

        scan_pts: what the LiDAR sees, in the robot frame of this tick.
        applied_v: speed of the last command sent, after the safety filter.
        """
        self._walls = [q for q in self._walls if now_sec - self.WALLS_SEEN_S <= q[0] <= now_sec]
        if scan_pts is not None and len(scan_pts):
            c, s = math.cos(rth), math.sin(rth)
            q = np.asarray(scan_pts, dtype=np.float64)
            seen = np.column_stack((rx + c * q[:, 0] - s * q[:, 1], ry + s * q[:, 0] + c * q[:, 1]))
            self._walls.append((now_sec, seen))
        self._speed = max(0.0, float(applied_v or 0.0))
        if applied_v is not None and self._been:
            self._been[-1] = (*self._been[-1][:3], float(applied_v))
        tracks = self._tracks(confirmed_tracks, now_sec, rx, ry, rth, scan_pts)
        if local_grid is None or not tracks:
            return self._stand_down()
        movers = movers_from_tracks(tracks, now_sec, 1.0)
        path = np.asarray(path_world, dtype=np.float64).reshape(-1, 2) if path_world is not None else np.zeros((0, 2))
        near = self._comes_near(rx, ry, path, movers)
        if near:
            self._last_near = now_sec
        elif now_sec - self._last_near > 0.5:
            return self._stand_down()
        known = [t for t in tracks if swing_is_known(t)]
        if known:           # the lattice lies along a swing, and so along or square to the walls that guide it
            self._axis = math.atan2(known[0].imm_u_hat[1], known[0].imm_u_hat[0])
        elif self.plan is None:
            self._axis = math.atan2(tracks[0].vy, tracks[0].vx)
        path = way_past(path, waypoint_stack or (), movers)
        goal = self._choose_goal(rx, ry, path, movers, waypoint_stack, subgoal_xy)
        if goal is None:
            return self._stand_down()

        k, reason, ahead = self._judge(
            rx, ry, rth, now_sec, movers, tracks, local_grid, dynamic_tracker, semantic_obstacles)
        if reason and self._job is None:
            stay_first = least_gap(_and_stay(np.array([[rx, ry, rth]])), 0, movers) if self.plan is None else 1.0
            self._begin(reason, k, rx, ry, rth, v_max, w_max, now_sec, goal, path, tracks, local_grid, dynamic_tracker,
                        semantic_obstacles, stay_first)
        late_discard = False
        if self._job is not None and now_sec >= self._job.start - 1e-6 and self._job.result.done():
            late_discard = self._finish(ahead, rx, ry, rth, now_sec, movers, reason)
        if self.plan is None and (self._job is not None or late_discard):
            stay = least_gap(_and_stay(np.array([[rx, ry, rth]])), 0, movers)
            if stay > 0.05:         # if not, away from here without waiting for it
                mode = "WAIT" if stay < 0.5 else "INACTIVE"
                self.last_decision = CrossingDecision(active=stay < 0.5, mode=mode, target_xy=goal)
                return self.last_decision
        return self._follow(rx, ry, rth, v_max, w_max, now_sec, goal, movers)

    def _judge(self, rx: float, ry: float, rth: float, now: float, movers: Sequence[Mover], tracks: Sequence[Any],
               grid: Any, tracker: Optional[Any], semantic: Optional[Sequence[Tuple[float, float, float]]],
               ) -> Tuple[int, str, Optional[np.ndarray]]:
        """Where in the plan the robot is, why it needs another one ("": it does not), and where it is going."""
        plan = self.plan
        if plan is None:
            return 0, "none", None
        k = min(int(round((now - plan.t0) / DT)), len(plan.poses) - 1)
        ref = plan.poses[k]
        self._measure_pace(now, rx, ry)
        ahead = self._ahead(plan, k, math.cos(ref[2]) * (ref[0] - rx) + math.sin(ref[2]) * (ref[1] - ry))
        reason = ""
        if math.hypot(ref[0] - rx, ref[1] - ry) > self.OFF_TRACK_M or abs(_wrap(ref[2] - rth)) > self.OFF_HEADING:
            reason = "off"
        elif least_gap(ahead, 0, movers) < 0.5 * POINT_ERROR_M * self.LEVELS[self.level][0]:
            reason = "unsafe"
        elif k + int(round(self.planning_s / DT)) >= len(plan.poses) - 1 and plan.reaches_goal:
            reason = "done"
        elif now - self._last_wall_check >= self.WALL_CHECK_S - 1e-9 and self._cuts_a_wall(
                plan, k, rx, ry, now, tracks, grid, tracker, semantic):
            reason = "wall"
        elif now - self._last_search >= self.REPLAN_S - 1e-9:
            reason = "again"
        return k, reason, ahead

    def _begin(self, reason: str, k: int, rx: float, ry: float, rth: float, v_max: float, w_max: float, now: float,
               goal: Tuple[float, float], path: np.ndarray, tracks: Sequence[Any], grid: Any, tracker: Optional[Any],
               semantic: Optional[Sequence[Tuple[float, float, float]]], stay_first: float = 1.0) -> None:
        """Begin a plan that starts planning_s from now."""
        self._last_search = now
        self.searches += 1
        # Standing where nothing comes, with no way found yet, the robot can take its time over a wider search
        old = self.plan
        waits = old is not None and not old.reaches_goal and old.lasting and k >= len(old.poses) - 1
        ahead, most = self.planning_s, 12000
        if waits and ahead > 0.0:
            ahead, most = max(1.0, ahead), 40000
        speeds = (v_max * self._usable_pace(), w_max, self.wheel_max, self.circles, self.back_max)
        pose = (rx, ry, rth)
        if ahead > 0.0:
            if old is not None:             # moved by then as the plan says
                a, b = old.poses[k], old.poses[min(k + int(round(ahead / DT)), len(old.poses) - 1)]
                c, s = math.cos(rth - a[2]), math.sin(rth - a[2])
                dx, dy = b[0] - a[0], b[1] - a[1]
                pose = (rx + c * dx - s * dy, ry + s * dx + c * dy, rth + b[2] - a[2])
            elif self._speed > 0.0 and stay_first >= 0.5:         # the A* planner drives on meanwhile
                pose = (rx + math.cos(rth) * self._speed * ahead, ry + math.sin(rth) * self._speed * ahead, rth)
        start = now + ahead
        way = np.concatenate((path[::3], path[-1:])) if len(path) else np.linspace((rx, ry), goal, 20)
        # What the thread reads must not change under it: the tracker and the maps go on
        work = (start, pose, goal, self._axis, speeds, [copy.copy(t) for t in tracks], _MapCopy(grid, "occ"),
                None if tracker is None else _MapCopy(tracker, "static_occ"), list(semantic or ()), list(self._walls),
                self._usable_pace(), way, most)
        if self._pool is not None:
            for warm in self._warm:
                warm.cancel()
            self._warm = []
            result = self._pool.submit(_make_plan, *work)
        else:
            result = Future()
            result.set_result(_make_plan(*work))
        self._job = _Job(start, reason, result, waits=waits)

    def _finish(self, ahead: Optional[np.ndarray], rx: float, ry: float, rth: float, now: float,
                movers: Sequence[Mover], cur_reason: str = "") -> bool:
        """Take the finished plan, unless the one the robot follows is better. Returns True if discarded as late."""
        job = self._job
        assert job is not None
        self._job = None
        if now - job.start > 0.25:          # too late, the robot is somewhere else: allow more time from now on
            if not job.waits:
                self.planning_s = min(1.0, 1.3 * (self.planning_s + now - job.start))
            return True
        new, level = job.result.result()
        if new is not None and job.moved != (0.0, 0.0, 0.0):
            tx, ty, turn = job.moved
            c, s = math.cos(turn), math.sin(turn)
            p = new.poses
            px, py = tx + c * p[:, 0] - s * p[:, 1], ty + s * p[:, 0] + c * p[:, 1]
            new.poses = np.column_stack((px, py, p[:, 2] + turn))
        if job.reason == "again" and cur_reason not in ("unsafe", "wall"):
            take = self._better(new, level)
        elif ahead is None or job.reason == "off" or (new is not None and new.lasting):
            take = True
        else:
            # Nothing ends in a safe place any more. Stopping half-way is the worst of all where the obstacle comes
            # back: go on as before if that keeps further away from it
            stay = np.array([[rx, ry, rth]]) if new is None else new.poses
            horizon = min(HORIZON_S, max(len(stay), len(ahead)) * DT + 3.0)
            take = least_gap(_and_stay(stay, horizon), 0, movers) > least_gap(_and_stay(ahead, horizon), 0, movers)
        if take:
            self.plan, self.level = new, level
        return False

    def _measure_pace(self, now: float, rx: float, ry: float) -> None:
        """Compare the way made in the last 2 s with the speed asked for, unless a filter stop came between."""
        self._been = [q for q in self._been if q[0] >= now - 2.0 - 1e-6]
        if len(self._been) >= 15 and min(q[3] for q in self._been) >= 0.08:
            places = [q[1:3] for q in self._been] + [(rx, ry)]
            times = [q[0] for q in self._been] + [now]
            steps = [(math.hypot(b[0] - a[0], b[1] - a[1]), q[3] * (tb - ta))
                     for q, a, b, ta, tb in zip(self._been, places, places[1:], times, times[1:]) if tb > ta + 1e-6]
            if steps and min(m / a for m, a in steps) >= 0.40:
                made = sum(m for m, _ in steps)
                asked = sum(a for _, a in steps)
                self.pace += 0.15 * (min(1.0, max(0.5, made / asked)) - self.pace)

    def _cuts_a_wall(self, plan: TimedPlan, k: int, rx: float, ry: float, now: float, tracks: Sequence[Any], grid: Any,
                     tracker: Optional[Any], semantic: Optional[Sequence[Tuple[float, float, float]]]) -> bool:
        """
        Whether the rest of the plan now comes closer to a wall than it was made for.

        A plan is made before all of its way is in sight. The far corner of a door post showed up later, the plan went
        on 12 cm past it, and the safety filter stopped the robot there, in the way of the obstacle.
        """
        self._last_wall_check = now
        p = plan.poses[k: k + int(8.0 / DT)]
        far = np.hypot(p[:, 0] - rx, p[:, 1] - ry) > 0.16       # nothing to be done about the place it is in
        if not far.any():
            return False
        x, y, th = p[far].T
        distance = wall_distance_map(grid, tracker, tracks, semantic, _points(self._walls))
        ends = [distance(x + e * np.cos(th), y + e * np.sin(th)).min() for e in (self.circles[0], -self.circles[1])]
        return bool(min(ends) < plan.wall_m - self.WALL_SLACK_M)

    def _usable_pace(self) -> float:
        return 1.0 if self.pace > 0.90 else round(self.pace * 20.0) / 20.0

    def _ahead(self, plan: TimedPlan, k: int, behind: float) -> np.ndarray:
        """Where the robot will be every DT if it goes on: as late as it is, and as slow as it has been."""
        speed = abs(float(plan.speeds[k, 0]))
        late = max(0.0, behind) / (speed * DT) if speed > 0.05 else 0.0
        pace = min(1.0, self._usable_pace() / plan.pace)
        n = int(math.ceil((len(plan.poses) - 1 - k + late) / pace)) + 1
        idx = np.clip(k - late + pace * np.arange(n), 0.0, len(plan.poses) - 1.0)
        poses = np.stack([np.interp(idx, np.arange(len(plan.poses)), plan.poses[:, i]) for i in range(3)], axis=1)
        return _and_stay(poses)

    def _stand_down(self) -> CrossingDecision:
        if self._job is not None:
            self._job.result.cancel()
        self.plan, self._goal = None, None
        self.last_decision = CrossingDecision(active=False, mode="INACTIVE")
        self._job = None
        return self.last_decision

    def _tracks(self, confirmed: Sequence[Any], now: float, rx: float, ry: float, rth: float,
                scan: Optional[np.ndarray]) -> List[Any]:
        """The confirmed tracks, and the known swings that were lost from sight a moment ago."""
        for trk in confirmed:
            if swing_is_known(trk):
                self._memory[int(trk.track_id)] = (copy.copy(trk), now)
        out = list(confirmed)
        ids = {int(t.track_id) for t in confirmed}
        for key, (trk, seen) in list(self._memory.items()):
            if key in ids:
                self._astray.discard(key)
                self._missed.pop(key, None)
                continue
            places = [trk]
            if key not in self._astray:
                p = predict_track_trajectory(trk, [max(0.0, now - float(trk.last_update_stamp))]).centers[0]
                gone = any(math.hypot(t.x - p[0], t.y - p[1]) < 0.5 and swing_is_known(t) for t in confirmed)
                empty = scan is not None and _in_plain_sight(p[0] - rx, p[1] - ry, rth, float(trk.radius), scan)
                if not empty:
                    self._missed.pop(key, None)
                elif now - self._missed.setdefault(key, now) >= self.GONE_S:
                    # Not where it should be. A swing seen for less than its whole length is forecast to turn back too
                    # soon: it had gone on behind debris, and came out when the robot was in its way (B033d10)
                    self._astray.add(key)
                if not gone:
                    out = [t for t in out if math.hypot(t.x - p[0], t.y - p[1]) >= 0.5]     # the same one, seen anew
            if key in self._astray:
                ux, uy = trk.imm_u_hat
                off = [(t.x - trk.x, t.y - trk.y) for t in confirmed]
                gone = any(abs(dy * ux - dx * uy) < 0.35 and abs(dx * ux + dy * uy) < 2.5 for dx, dy in off)
                places = hiding_places(trk, now, rx, ry, rth, scan)
            if gone or not places or now - seen > self.REMEMBER_S or now < seen:
                del self._memory[key]
                self._missed.pop(key, None)
                self._astray.discard(key)
            else:
                out += places
        return out

    @staticmethod
    def _comes_near(rx: float, ry: float, path: np.ndarray, movers: Sequence[Mover]) -> bool:
        if len(path):
            path = path[_way_gone(path) <= 2.5]
        pts = np.concatenate((np.array([[rx, ry]]), path))
        span = slice(0, None, 5)
        for m in movers:
            until = span if m.known else slice(0, int(4.0 / DT), 5)
            a, d = m.a[until], m.b[until] - m.a[until]
            q = pts[:, None, :] - a[None]
            s = np.clip((q * d[None]).sum(axis=2) / np.maximum((d * d).sum(axis=1), 1e-12), 0.0, 1.0)[..., None]
            if (np.hypot(*np.moveaxis(q - s * d[None], 2, 0)) < m.touch + 0.12).any():
                return True
        return False

    def _choose_goal(self, rx: float, ry: float, path: np.ndarray, movers: Sequence[Mover],
                     waypoint_stack: Optional[Sequence[Any]], subgoal_xy: Optional[Tuple[float, float]],
                     ) -> Optional[Tuple[float, float]]:
        """Half a metre past the last place on the way that an obstacle comes near, or the end of the way."""
        c, s = math.cos(self._axis), math.sin(self._axis)
        if len(path):
            qx, qy = path[:, 0] - rx, path[:, 1] - ry
            far = np.maximum(abs(c * qx + s * qy), abs(c * qy - s * qx))
            inside = np.flatnonzero(far <= (HALF_N - 1) * RES_M)
            if inside.size:
                last = int(inside[-1])
                hit = np.flatnonzero(_near_any(path[: last + 1], movers))
                close = int(hit[-1]) if hit.size else 0
                gone = _way_gone(path)
                k = min(last, int(np.searchsorted(gone, gone[close] + 0.5)))
                self._goal = (float(path[k, 0]), float(path[k, 1]))
                return self._goal
        if self._goal is None:
            if subgoal_xy is not None:
                self._goal = (float(subgoal_xy[0]), float(subgoal_xy[1]))
            elif waypoint_stack:
                self._goal = (float(waypoint_stack[-1].x), float(waypoint_stack[-1].y))
        return self._goal

    def _better(self, new: Optional[TimedPlan], level: int) -> bool:
        old = self.plan
        if new is None or old is None:
            return False
        if new.reaches_goal != old.reaches_goal:
            return new.reaches_goal
        if level > self.level:
            return False
        if not new.reaches_goal:
            return new.t0 >= old.t0 + old.duration - 0.1
        if old.wall_m < WALLS_M[1] <= new.wall_m:
            return True
        return new.t0 + new.duration < old.t0 + old.duration - 0.6

    def _follow(self, rx: float, ry: float, rth: float, v_max: float, w_max: float, now: float,
                goal: Tuple[float, float], movers: Sequence[Mover]) -> CrossingDecision:
        plan = self.plan
        near = min(movers, key=lambda m: float(np.hypot(m.a[0, 0] - rx, m.a[0, 1] - ry)))
        if plan is None or (not plan.lasting and now >= plan.t0 + plan.duration):
            # Nowhere to go in time: away from the obstacle, as far as the safety filter allows. It may turn back just
            # in front of the robot, and standing still for it has cost 5 cm (B033d02)
            ahead = math.cos(rth) * (near.a[0, 0] - rx) + math.sin(rth) * (near.a[0, 1] - ry) > 0.0
            v_away = -self.back_max if ahead else v_max
            if near.known:
                ts = np.arange(min(41, STEPS)) * DT
                c, s = math.cos(rth), math.sin(rth)
                check_movers = movers if all(m.known for m in movers) else [near]
                back_xy = np.column_stack((rx - self.back_max * ts * c, ry - self.back_max * ts * s))
                fwd_xy = np.column_stack((rx + v_max * ts * c, ry + v_max * ts * s))
                g_back = least_gap(back_xy, 0, check_movers)
                g_fwd = least_gap(fwd_xy, 0, check_movers)
                if abs(g_fwd - g_back) > 1e-3:
                    v_away = v_max if g_fwd > g_back else -self.back_max
            self.last_decision = CrossingDecision(True, "AWAY", v_away, 0.0, goal,
                                                  near.track_id, refresh_watchdog=True)
            return self.last_decision
        k = min(int(round((now - plan.t0) / DT)), len(plan.poses) - 1)
        soon = min(k + 2, len(plan.poses) - 1)      # what is asked now moves the robot in the next 0.1 s
        x, y, th = plan.poses[k]
        v, w = plan.speeds[soon]
        c, s = math.cos(rth), math.sin(rth)
        along, across = c * (x - rx) + s * (y - ry), -s * (x - rx) + c * (y - ry)
        turn = _wrap(th - rth)
        if abs(v) > 0.01:
            v = v * math.cos(turn) + 1.5 * along
            # Critically damped at 0.18-0.20 m/s: 90 % of a side offset is gone after 0.5 m. With 2.0 and 12.0 it took
            # 2 m, and the robot passed door posts as far off its way as it had come to them
            w = w + 2.2 * turn + 35.0 * v * across
        else:
            v = 1.0 * along if abs(along) > 0.03 and abs(w) < 0.05 else 0.0
            w = w + 2.0 * turn if abs(w) > 0.05 or abs(turn) > 0.08 else 0.0
        w = max(-w_max, min(w_max, float(w)))
        room = max(0.0, self.wheel_max - HALF_TRACK_M * abs(w))
        v = max(-min(self.back_max, room), min(v_max, room, float(v)))
        self._been.append((now, rx, ry, float(v)))
        moves = np.flatnonzero(np.abs(plan.speeds[k:]).sum(axis=1) > 0.01)
        wait = float(moves[0]) * DT if moves.size else math.inf
        mode = "GO" if wait == 0.0 else ("WAIT" if plan.reaches_goal else "HOLD")
        gap = least_gap(plan.poses[k:], 0, movers)
        self.last_decision = CrossingDecision(True, mode, float(v), float(w), goal, near.track_id, t_launch_sec=wait,
                                              min_clearance_m=gap, refresh_watchdog=True)
        return self.last_decision


def on_known_wall(tracker: Any, wx: np.ndarray, wy: np.ndarray) -> np.ndarray:
    """Which world points lie on cells that the tracker's background map knows as standing still."""
    jx = np.floor(wx / tracker.res).astype(np.int64) - tracker.origin_ix
    jy = np.floor(wy / tracker.res).astype(np.int64) - tracker.origin_iy
    ok = (jx >= 0) & (jx < tracker.n) & (jy >= 0) & (jy < tracker.n)
    wall = np.zeros(len(wx), dtype=bool)
    wall[ok] = tracker.static_occ[jx[ok], jy[ok]] >= tracker.static_occ_thresh
    return wall


def wall_distance_map(grid: Any, tracker: Optional[Any], tracks: Sequence[Any],
                      semantic: Optional[Sequence[Tuple[float, float, float]]],
                      seen: Optional[np.ndarray] = None) -> Callable[[np.ndarray, np.ndarray], np.ndarray]:
    """
    Distance (m, up to 0.32) of world points to what stands still: the grid map and the latest scan points, without the
    trail of the moving obstacles.

    The map alone is not enough: beams that graze a door post wipe its corner out of it again and again. The plan then
    cut the corner, the safety filter, which sees the scan, stopped the robot there, and the obstacle came back.

    A cell on the trail stays if the tracker's background map knows it as a wall: a door post next to which the obstacle
    turns back must not be wiped out.
    """
    occ = np.asarray(grid.occ) >= 0.45
    res, n = float(grid.res), int(grid.n)
    oix, oiy = int(grid.origin_ix), int(grid.origin_iy)

    def _clear_trail(cells: np.ndarray, cell_res: float, ox: int, oy: int) -> np.ndarray:
        ix, iy = np.nonzero(cells)
        if not (ix.size and tracks):
            return cells
        wx, wy = (ix + ox + 0.5) * cell_res, (iy + oy + 0.5) * cell_res
        trail = np.zeros(ix.size, dtype=bool)
        for trk in tracks:
            r = float(trk.radius)
            if trk.is_confirmed:        # where it may be hidden there is something that hides it
                trail |= (wx - trk.x) ** 2 + (wy - trk.y) ** 2 <= (r + 0.08) ** 2
            hist = trk.pos_history
            if hist:
                h = np.asarray(hist, dtype=np.float64)
                hx, hy = h[:, 1], h[:, 2]
                lim = r + 0.06
                box = (
                    (wx >= hx.min() - lim) & (wx <= hx.max() + lim)
                    & (wy >= hy.min() - lim) & (wy <= hy.max() + lim)
                )
                if box.any():
                    trail[box] |= (
                        (wx[box, None] - hx[None, :]) ** 2 + (wy[box, None] - hy[None, :]) ** 2 <= lim * lim
                    ).any(axis=1)
        if tracker is not None and trail.any():
            trail &= ~on_known_wall(tracker, wx, wy)
        out_occ = cells.copy()
        out_occ[ix[trail], iy[trail]] = False
        return out_occ

    occ = _clear_trail(occ, res, oix, oiy)
    dist = dist_grid(occ, res, EDGE)
    # Keep recent scan points on a half-cell (2 cm) subgrid without EDGE inflation so single noisy LiDAR rays
    # crossing a 4 cm boundary cannot pull doorway posts inward by 4-5 cm, while new corners appear immediately.
    dist_seen: Optional[np.ndarray] = None
    res2, oix2, oiy2 = 0.5 * res, 2 * oix, 2 * oiy
    if seen is not None and len(seen):
        n2 = 2 * n
        sx = np.floor(seen[:, 0] / res2).astype(np.int64) - oix2
        sy = np.floor(seen[:, 1] / res2).astype(np.int64) - oiy2
        inside = (sx >= 0) & (sx < n2) & (sy >= 0) & (sy < n2)
        if inside.any():
            occ2 = np.zeros((n2, n2), dtype=bool)
            occ2[sx[inside], sy[inside]] = True
            occ2 = _clear_trail(occ2, res2, oix2, oiy2)
            dist_seen = dist_grid(occ2, res2, 0.0)

    def lookup(px: np.ndarray, py: np.ndarray) -> np.ndarray:
        out = between_cells(dist, res, (oix, oiy), px, py)
        if dist_seen is not None:
            out = np.minimum(out, between_cells(dist_seen, res2, (oix2, oiy2), px, py))
        for ox, oy, r in semantic or ():
            out = np.minimum(out, np.maximum(0.0, np.hypot(px - ox, py - oy) - r))
        return out

    return lookup
