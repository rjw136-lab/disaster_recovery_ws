"""
Safe interval path planning with the robot's heading in the state (#150): the search. safe_interval_planner.py uses it.

Phillips and Likhachev (2011), SIPP: Safe Interval Path Planning for Dynamic Environments, ICRA. A state is a pose of
the lattice and an interval of time in which no obstacle comes near it. From each state the robot waits as short as it
can and makes one motion, so that waiting, going and stepping aside come out of one search. Speeding up and slowing
down (0.2 s) are covered by widening every unsafe time on both sides.

safe_intervals.c does the same faster; a change here has to be made there too (test_safe_intervals_identical.py).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from functools import partial
from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

BODY_RADIUS_M = 0.124       # wheel axis to the rear corners, the farthest points of a Burger: no heading reaches more
HALF_TRACK_M = 0.080
RES_M = 0.08                # lattice of the search; walls and safe times are looked up at points FINE_M apart
FINE_M = 0.04
HALF_N = 37
N = 2 * HALF_N + 1          # 5.9 m wide, centred on the robot
NF = 2 * N - 1
WALL_POINT_M = 0.02         # walls are looked up at points this far apart
NW = 4 * (N - 1) + 1
POINT_ERROR_M = FINE_M * math.sqrt(0.5)     # a place of the robot is at most this far from the point it is looked up at
DT = 0.05
HORIZON_S = 30.0            # two swings of the slowest obstacle
STEPS = int(round(HORIZON_S / DT)) + 1
TURN_EXTRA_S = 0.2
WALL_COMFORT_M = 0.24
DRIVE_COST = 1.0            # of time spent driving, against 1 of waiting
WALL_COST = 1.0             # time next to a wall costs up to this much more
GREED = 1.5                 # weight of the time still to go: fewer places searched, plans at most this much longer
_DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
Interval = Tuple[float, float]
Table = Mapping[int, Tuple[Interval, ...]]


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Mover:
    """Where an obstacle can be at 0, DT, 2 DT, ...: within reach[k] (m, robot included) of the segment a[k]-b[k]."""

    a: np.ndarray           # (STEPS, 2), world
    b: np.ndarray
    reach: np.ndarray       # (STEPS,)
    touch: float            # centre distance at which robot and obstacle meet
    track_id: int
    known: bool


@dataclass(frozen=True)
class Motion:
    kind: str               # FWD, REV, ARC, TURN
    h1: int
    di: int
    dj: int
    duration: float
    cost: float
    touches: Tuple[Tuple[int, int, float, float], ...]      # fine point, from and until when the robot is nearest to it
    walls: Tuple[Tuple[int, int], ...]      # wall points that the two circles of the safety filter pass over
    poses: np.ndarray       # (k, 3) every DT from the start: x, y, heading relative to the lattice point, lattice frame


def _touches(xy: Callable[[float], Tuple[float, float]], duration: float) -> Tuple[Tuple[int, int, float, float], ...]:
    out: List[List[float]] = []
    n = max(1, int(math.ceil(duration / 0.005)))
    for k in range(n + 1):
        t = duration * k / n
        x, y = xy(t)
        p = (int(round(x / FINE_M)), int(round(y / FINE_M)))
        if out and (out[-1][0], out[-1][1]) == p:
            out[-1][3] = t
        else:
            out.append([p[0], p[1], t, t])
    return tuple((int(i), int(j), a, b) for i, j, a, b in out)


def build_motions(v_max: float, w_max: float, wheel_max: float, circles: Tuple[float, float] = (0.020, 0.060),
                  back_max: float = 0.10) -> List[List[Motion]]:
    """
    Motions from each of the 8 headings: one cell ahead or back, 45 degrees while driving, turns on the spot.

    circles: how far (m) the circles of the safety filter lie ahead of and behind the wheel axis. back_max: speed (m/s)
    that the filter lets it back away with.
    """
    v, w, back = 0.95 * v_max, 0.90 * w_max, 0.95 * back_max
    radius = RES_M / math.tan(math.pi / 8)
    w_arc = min(w, v / radius, 0.97 * wheel_max / (radius + HALF_TRACK_M))
    v_arc, extra = radius * w_arc, RES_M * (math.sqrt(2.0) - 1.0)
    motions: List[List[Motion]] = []

    def add(row: List[Motion], kind: str, h1: int, di: int, dj: int, duration: float, cost: float,
            pose: Callable[[float], Tuple[float, float, float]]) -> None:
        poses = np.array([pose(float(t)) for t in np.append(np.arange(0.0, duration - 1e-9, DT), duration)])
        over = {(int(round((x + e * math.cos(q)) / WALL_POINT_M)), int(round((y + e * math.sin(q)) / WALL_POINT_M)))
                for x, y, q in poses for e in (circles[0], -circles[1])}
        row.append(Motion(kind, h1, di, dj, duration, cost, _touches(lambda t: pose(t)[:2], duration),
                          tuple(sorted(over)), poses))

    for h, (dx, dy) in enumerate(_DIRS):
        th = h * math.pi / 4
        row: List[Motion] = []
        step = RES_M * math.hypot(dx, dy)
        ux, uy = math.cos(th), math.sin(th)

        def straight(t: float, speed: float, ux: float = ux, uy: float = uy,
                     th: float = th) -> Tuple[float, float, float]:
            return ux * speed * t, uy * speed * t, th

        add(row, "FWD", h, dx, dy, step / v, DRIVE_COST, partial(straight, speed=v))
        if back > 0.0:
            add(row, "REV", h, -dx, -dy, step / back, DRIVE_COST + 0.3, partial(straight, speed=-back))
        for sign in (1, -1):
            before, after = (0.0, extra) if h % 2 == 0 else (extra, 0.0)
            t_arc = (math.pi / 4) / w_arc
            duration = t_arc + extra / v_arc

            def arc(t: float, th: float = th, sign: int = sign, before: float = before) -> Tuple[float, float, float]:
                s0 = min(before, v_arc * t)
                a = min(math.pi / 4, max(0.0, t - before / v_arc) * w_arc)
                s1 = v_arc * max(0.0, t - before / v_arc - t_arc)
                e = th + sign * a
                return (s0 * math.cos(th) + sign * radius * (math.sin(e) - math.sin(th)) + s1 * math.cos(e),
                        s0 * math.sin(th) - sign * radius * (math.cos(e) - math.cos(th)) + s1 * math.sin(e), e)

            ex, ey, _ = arc(duration)
            di, dj = int(round(ex / RES_M)), int(round(ey / RES_M))
            assert math.hypot(ex - di * RES_M, ey - dj * RES_M) < 1e-9
            add(row, "ARC", (h + sign) % 8, di, dj, duration, DRIVE_COST, arc)
        for turn in (1, -1, 2, -2, 3, -3, 4):
            angle = turn * math.pi / 4
            duration = abs(angle) / w + TURN_EXTRA_S

            def spin(t: float, th: float = th, angle: float = angle,
                     duration: float = duration) -> Tuple[float, float, float]:
                return 0.0, 0.0, th + angle * t / duration

            add(row, "TURN", (h + turn) % 8, 0, 0, duration, 1.0, spin)
        motions.append(row)
    return motions


def safe_intervals(px: np.ndarray, py: np.ndarray, movers: Sequence[Mover],
                   pads: Tuple[float, float]) -> Dict[int, Tuple[Interval, ...]]:
    """
    Safe times of every fine point (flat index, world px, py) that an obstacle comes near. The others are always safe.

    pads: by how much (s) the robot may come earlier and later than planned and still be safe.
    """
    unsafe: Dict[int, np.ndarray] = {}
    early, late = (int(math.ceil(q / DT - 1e-9)) for q in pads)
    for m in movers:
        r = float(m.reach.max())
        lo, hi = np.minimum(m.a, m.b).min(axis=0) - r, np.maximum(m.a, m.b).max(axis=0) + r
        idx = np.flatnonzero((px >= lo[0]) & (px <= hi[0]) & (py >= lo[1]) & (py <= hi[1]))
        if not idx.size:
            continue
        d = m.b - m.a
        len2 = np.maximum((d * d).sum(axis=1), 1e-12)
        qx, qy = px[idx, None] - m.a[None, :, 0], py[idx, None] - m.a[None, :, 1]
        s = np.clip((qx * d[None, :, 0] + qy * d[None, :, 1]) / len2, 0.0, 1.0)
        near = (qx - s * d[None, :, 0]) ** 2 + (qy - s * d[None, :, 1]) ** 2 < m.reach ** 2
        for row in np.flatnonzero(near.any(axis=1)).tolist():
            k = int(idx[row])
            unsafe[k] = near[row] | unsafe[k] if k in unsafe else near[row]
    out: Dict[int, Tuple[Interval, ...]] = {}
    if not unsafe:
        return out
    keys, mask = list(unsafe), np.stack(list(unsafe.values()))
    total = np.concatenate((np.zeros((len(keys), 1), dtype=np.int32), np.cumsum(mask, axis=1, dtype=np.int32)), axis=1)
    at = np.arange(STEPS)
    free = total[:, np.minimum(STEPS, at + late + 1)] == total[:, np.maximum(0, at - early)]
    edge = np.diff(np.pad(free, ((0, 0), (1, 1))).astype(np.int8), axis=1)
    for key, row in zip(keys, edge):
        out[key] = tuple((a * DT, (b - 1) * DT) for a, b in zip(np.flatnonzero(row == 1).tolist(),
                                                                np.flatnonzero(row == -1).tolist()))
    return out


def dist_grid(occ: np.ndarray, res: float, edge: float, max_d: float = 0.32) -> np.ndarray:
    """Euclidean distance (m, float32, up to max_d) to occupied cells on an n x n grid, shifted inward by edge cells."""
    d2 = np.where(occ, np.float32(0.0), np.float32(1e6))
    reach = int(math.ceil(max_d / res)) + 1
    for axis in (0, 1):
        src, d2 = d2, d2.copy()
        for k in range(1, reach):
            plus = src + np.float32((k - edge) ** 2)
            if axis == 0:
                np.minimum(d2[k:], plus[:-k], out=d2[k:])
                np.minimum(d2[:-k], plus[k:], out=d2[:-k])
            else:
                np.minimum(d2[:, k:], plus[:, :-k], out=d2[:, k:])
                np.minimum(d2[:, :-k], plus[:, k:], out=d2[:, :-k])
    return np.minimum(np.sqrt(d2) * np.float32(res), np.float32(max_d))


def between_cells(values: np.ndarray, res: float, origin: Tuple[int, int], px: np.ndarray,
                  py: np.ndarray) -> np.ndarray:
    """The map values (float32, rows along x, first cell origin) at world points, linear between the cell middles."""
    n = len(values)
    fx, fy = px / res - 0.5 - int(origin[0]), py / res - 0.5 - int(origin[1])
    kx, ky = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
    inside = (kx >= 0) & (kx < n - 1) & (ky >= 0) & (ky < n - 1)
    at = np.clip(kx, 0, n - 2) * n + np.clip(ky, 0, n - 2)
    a, b, flat = fx - kx, fy - ky, values.ravel().astype(np.float64)
    here = (1.0 - a) * ((1.0 - b) * flat[at] + b * flat[at + 1]) + a * ((1.0 - b) * flat[at + n] + b * flat[at + n + 1])
    return np.where(inside, here, 0.0)


def _departure(table: Table, base: int, motion: Motion, t: float, latest: float) -> Optional[float]:
    """Earliest start of the motion not before t for which each point is safe all the while the robot is near it."""
    moved = True
    while moved:
        moved = False
        for i, j, first, last in motion.touches:
            spans = table.get(base + i * NF + j)
            if spans is None:
                continue
            for a, b in spans:
                if b >= t + last - 1e-9:
                    if a > t + first + 1e-9:
                        t, moved = a - first, True
                    break
            else:
                return None
        if t > latest + 1e-9:
            return None
    return t


def _time_to_goal(free: np.ndarray, goal: Tuple[int, int], v: float) -> List[float]:
    """Dijkstra from the goal over the 8 neighbours: least driving time of every lattice point, inf without a way."""
    out = [math.inf] * (N * N)
    start = goal[0] * N + goal[1]
    ok = free.ravel().tolist()
    if not ok[start]:
        return out
    out[start] = 0.0
    heap = [(0.0, start)]
    steps = [(dx, dy, dx * N + dy, RES_M * math.hypot(dx, dy) / v) for dx, dy in _DIRS]
    while heap:
        d, c = heapq.heappop(heap)
        if d > out[c]:
            continue
        cx, cy = divmod(c, N)
        for dx, dy, off, dt in steps:
            if 0 <= cx + dx < N and 0 <= cy + dy < N and ok[c + off] and d + dt < out[c + off]:
                out[c + off] = d + dt
                heapq.heappush(heap, (d + dt, c + off))
    return out


def search(
    motions: List[List[Motion]],
    clear: np.ndarray,
    table: Table,
    heading: float,
    goal: Tuple[int, int],
    v: float,
    w: float,
    wall_m: float,
    close: np.ndarray,
    most: int,
) -> Optional[Tuple[List[Tuple[float, Optional[Motion], int]], bool, float, int, bool]]:
    """
    Search from the middle of the lattice at time 0. clear: distance (m) of the wall points to a wall, (NW, NW).

    Returns the steps (start time, motion, lattice point it starts from), whether the goal is reached, until when the
    last place is safe, the expansions (most: at the most so many), and whether walls alone bar the way. None: the robot
    stands where an obstacle is about to come and nothing can be planned.
    Without a way to the goal the plan ends at the place nearest to it that stays safe to the end of the forecast, or,
    if there is none, at the one that stays safe longest.
    """
    lattice = clear[::4, ::4]
    free = lattice >= wall_m - 0.06       # not less than any motion needs: the circles lie next to this point
    to_goal = _time_to_goal(free, goal, v)
    centre = HALF_N * N + HALF_N
    walled = not math.isfinite(to_goal[centre])
    if walled:          # walled off, as far as is known: get as near as possible
        gx, gy = np.meshgrid(np.arange(N) - goal[0], np.arange(N) - goal[1], indexing="ij")
        to_goal = (np.hypot(gx, gy) * RES_M / v).ravel().tolist()
    tight = np.clip((WALL_COMFORT_M - lattice) / (WALL_COMFORT_M - wall_m), 0.0, 1.0)
    rate = (1.0 + WALL_COST * tight).ravel().tolist()
    wall_ok = (clear >= wall_m).ravel().tolist()
    near = close.ravel().tolist()
    always: Tuple[Interval, ...] = ((0.0, math.inf),)
    first = table.get(2 * HALF_N * NF + 2 * HALF_N, always)
    if not first or first[0][0] > 0.0:
        return None

    nodes: List[Tuple[int, int, int, float, float, int, Optional[Motion], float]] = []
    heap: List[Tuple[float, float, int]] = []
    done: Dict[Tuple[int, int, int], float] = {}

    def push(cell: int, h: int, k: int, t: float, g: float, parent: int, motion: Optional[Motion],
             start: float) -> None:
        old = done.get((cell, h, k))
        if old is None or t < old - 1e-9:
            nodes.append((cell, h, k, t, g, parent, motion, start))
            heapq.heappush(heap, (g + GREED * to_goal[cell], t, len(nodes) - 1))

    centre_wall = 4 * HALF_N * NW + 4 * HALF_N
    h0 = min(range(8), key=lambda q: abs(_wrap(q * math.pi / 4 - heading)))
    for h in range(8):
        off = abs(_wrap(h * math.pi / 4 - heading))
        t = 0.0 if off <= 0.12 else off / w + TURN_EXTRA_S
        if t > first[0][1]:
            continue
        if h != h0 and off > 0.12:
            spin = next((m for m in motions[h0] if m.kind == "TURN" and m.h1 == h), None)
            if spin is not None and not all(
                    0 <= 4 * HALF_N + i < NW and 0 <= 4 * HALF_N + j < NW and wall_ok[centre_wall + i * NW + j]
                    for i, j in spin.walls):
                continue
        push(centre, h, 0, t, t * rate[centre], -1, None, 0.0)

    best: Optional[Tuple[Tuple[float, float, float], int, float]] = None
    expansions, found = 0, -1
    while heap and expansions < most:
        _, _, node = heapq.heappop(heap)
        cell, h, k, t, g, _, came, _ = nodes[node]
        old = done.get((cell, h, k))
        if old is not None and t >= old - 1e-9:
            continue
        done[(cell, h, k)] = t
        expansions += 1
        cx, cy = divmod(cell, N)
        base, wall = 2 * cx * NF + 2 * cy, 4 * cx * NW + 4 * cy
        end = table.get(base, always)[k][1]
        lasting = math.isinf(end)
        if lasting and abs(cx - goal[0]) <= 1 and abs(cy - goal[1]) <= 1:
            found = node
            break
        rank = (float(near[cell]), round(to_goal[cell], 2), g) if lasting else (2.0, -end, g)
        if best is None or rank < best[0]:
            best = (rank, node, end)
        for motion in motions[h]:
            if motion.kind == "TURN":
                if ((came is None or came.kind != "TURN") and t + motion.duration <= end + 1e-9
                        and all(0 <= 4 * cx + i < NW and 0 <= 4 * cy + j < NW and wall_ok[wall + i * NW + j]
                                for i, j in motion.walls)):
                    push(cell, motion.h1, k, t + motion.duration, g + motion.duration * rate[cell], node, motion, t)
                continue
            nx, ny = cx + motion.di, cy + motion.dj
            if not (1 <= nx < N - 1 and 1 <= ny < N - 1) or not math.isfinite(to_goal[nx * N + ny]):
                continue
            if not all(0 <= 4 * cx + i < NW and 0 <= 4 * cy + j < NW and wall_ok[wall + i * NW + j]
                       for i, j in motion.walls):
                continue
            cell1 = nx * N + ny
            cost = motion.cost * motion.duration * 0.5 * (rate[cell] + rate[cell1])
            for k1, (a, b) in enumerate(table.get(2 * nx * NF + 2 * ny, always)):
                if b < t + motion.duration - 1e-9:
                    continue
                if a > end + motion.duration + 1e-9:
                    break
                start = _departure(table, base, motion, max(t, a - motion.duration), min(end, b - motion.duration))
                if start is not None:
                    push(cell1, motion.h1, k1, start + motion.duration, g + (start - t) * rate[cell] + cost, node,
                         motion, start)

    if found < 0:
        if best is None:
            return None
        found = best[1]
    end = table.get(2 * (nodes[found][0] // N) * NF + 2 * (nodes[found][0] % N), always)[nodes[found][2]][1]
    reached = (math.isinf(end) and abs(nodes[found][0] // N - goal[0]) <= 1
               and abs(nodes[found][0] % N - goal[1]) <= 1)
    steps: List[Tuple[float, Optional[Motion], int]] = []
    node = found
    while node >= 0:
        _, h, _, _, _, parent, moved, start = nodes[node]
        steps.append((start, moved, nodes[parent][0] if parent >= 0 else h))
        node = parent
    return steps[::-1], reached, end, expansions, walled
