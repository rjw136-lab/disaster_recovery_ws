"""The faster search, matching, visibility check and grid shift give what the plain versions give (#116, #117)."""
import _ctypes
import ctypes
import heapq
import math
import subprocess
import sys
import time
from array import array
from pathlib import Path
from types import SimpleNamespace
from typing import Any, List, Optional, Tuple

import numpy as np
import pytest

from disaster_recovery import recovery_math
from disaster_recovery.dynamic_tracker import take_cells_or_zero
from disaster_recovery.local_grid_planner import STANDS_ON_M, ProposedRecoveryPlanner, _astar_2d_counted
from disaster_recovery.scan_matching import _nearest_points

_STEPS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


@pytest.fixture(scope="session")
def compiled(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    """The C version, built from the sources the way colcon builds it."""
    out = tmp_path_factory.mktemp("fast_paths")
    subprocess.run(
        [sys.executable, "setup.py", "build_ext", "--build-lib", str(out / "lib"), "--build-temp", str(out / "tmp")],
        cwd=Path(__file__).resolve().parents[1], check=True, capture_output=True,
    )
    (library,) = (out / "lib" / "disaster_recovery").glob("_fast_paths*.so")
    return recovery_math.load_fast_paths(str(library))


@pytest.fixture(params=["python", "C"])
def version(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch, compiled: ctypes.CDLL) -> str:
    """Run the test with the Python version and with the C version."""
    monkeypatch.setattr(recovery_math, "FAST_PATHS", compiled if request.param == "C" else None)
    return str(request.param)


def plain_astar(
    hard: np.ndarray, soft: np.ndarray, start: Tuple[int, int], goal: Tuple[int, int], budget: int, weight: float
) -> Tuple[Optional[List[Tuple[int, int]]], float, int]:
    """The search as it was before #116: (path, cost, expansions)."""
    n_x, n_y = hard.shape
    w_h = float(weight) * 1.0001

    def h(ix: int, iy: int) -> float:
        dx, dy = abs(goal[0] - ix), abs(goal[1] - iy)
        return w_h * (max(dx, dy) + 0.41421356 * min(dx, dy))

    g = {start: 0.0}
    parent = {start: start}
    closed = set()
    heap = [(h(*start), 0.0, start[0] * n_y + start[1])]
    expansions = 0
    while heap and expansions < budget:
        _, neg_g, idx = heapq.heappop(heap)
        cell = divmod(idx, n_y)
        if cell in closed:
            continue
        if cell == goal:
            path = [cell]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1], -neg_g, expansions
        closed.add(cell)
        expansions += 1
        for di, dj in _STEPS:
            nxt = (cell[0] + di, cell[1] + dj)
            if not (0 <= nxt[0] < n_x and 0 <= nxt[1] < n_y) or nxt in closed or hard[nxt]:
                continue
            if di and dj and (hard[nxt[0], cell[1]] or hard[cell[0], nxt[1]]):
                continue
            cost = -neg_g + (1.41421356 if di and dj else 1.0) + float(soft[nxt])
            if cost < g.get(nxt, math.inf):
                g[nxt] = cost
                parent[nxt] = cell
                heapq.heappush(heap, (cost + h(*nxt), -cost, nxt[0] * n_y + nxt[1]))
    return None, math.inf, expansions


@pytest.mark.parametrize("seed", range(40))
def test_search_is_the_plain_search(seed: int, version: str) -> None:
    """Same path, cost and expansions: walls, soft halos, starts on the rim or inside a wall, small budgets."""
    rng = np.random.default_rng(seed)
    shape = (int(rng.integers(5, 45)), int(rng.integers(5, 45)))
    hard = rng.random(shape) < rng.choice([0.0, 0.1, 0.3])
    soft = np.where(rng.random(shape) < 0.4, rng.random(shape) * 5.5, 0.0).astype(np.float32)
    if seed % 2:
        soft[:] = 0.0                               # equal costs everywhere: many ties
    for budget in (1, 15, 5000):
        for weight in (1.0, 1.25, 1.75, 1 / 1.0001):      # the last one: equal f with different g
            start, goal = (tuple(int(v) for v in rng.integers(0, shape)) for _ in range(2))
            if hard[goal] or start == goal:
                continue
            count = [0]
            path, cost = _astar_2d_counted(
                hard, soft, (start[0], start[1]), (goal[0], goal[1]), max_expansions=budget, heuristic_weight=weight,
                expansion_counter=count,
            )
            assert (path, cost, count[0]) == plain_astar(
                hard, soft, (start[0], start[1]), (goal[0], goal[1]), budget, weight
            )


def test_flooding_a_full_size_map_is_the_plain_search(version: str) -> None:
    """150 x 150 cells with a walled-in goal: every free cell is searched and the open list outgrows its first size."""
    rng = np.random.default_rng(5)
    hard, soft = np.zeros((150, 150), dtype=bool), (rng.random((150, 150)) * 5.5).astype(np.float32)
    hard[139:144, 139:144] = True
    hard[141, 141] = False
    count = [0]
    path, cost = _astar_2d_counted(
        hard, soft, (75, 75), (141, 141), max_expansions=10 ** 6, heuristic_weight=1.0, expansion_counter=count)
    assert (path, cost, count[0]) == plain_astar(hard, soft, (75, 75), (141, 141), 10 ** 6, 1.0)
    assert count[0] == 150 * 150 - 25


def test_search_stops_at_the_deadline(version: str) -> None:
    """A deadline that has passed stops the search before the first cell, a far one changes nothing."""
    free, count, past = np.zeros((40, 40)), [0], time.perf_counter() - 1
    late = _astar_2d_counted(free > 0, free, (0, 0), (39, 39), deadline=past, expansion_counter=count)
    assert (late, count) == ((None, math.inf), [0])
    in_time = _astar_2d_counted(free > 0, free, (0, 0), (39, 39), deadline=time.perf_counter() + 60)
    assert in_time == _astar_2d_counted(free > 0, free, (0, 0), (39, 39)) and in_time[0] is not None


def test_wrong_sizes_are_refused(compiled: ctypes.CDLL) -> None:
    """The C code trusts the sizes it is given, so the wrapper checks them."""
    with pytest.raises(ValueError):
        recovery_math.fast_astar(compiled, bytes(99), [0.0] * 100, (10, 10), (0, 0), (9, 9), 50, None, 1.0)
    with pytest.raises(ValueError):
        recovery_math.fast_nearest(compiled, np.zeros(3), np.zeros(2), np.zeros(4), np.zeros(4))
    with pytest.raises(ValueError):
        recovery_math.fast_nearest(compiled, np.zeros(3), np.zeros(3), np.zeros(0), np.zeros(0))


def plain_visible(grid: Any, rx: float, ry: float, wp: Any) -> bool:
    """Chord and footprint check as it was before #116, without a scan to confirm gaps."""
    dx, dy = wp.x - rx, wp.y - ry
    steps = max(1, math.ceil(math.hypot(dx, dy) / (0.5 * grid.res)))
    observed = True
    for k in range(steps + 1):
        ix, iy = grid.world_to_grid(rx + dx * k / steps, ry + dy * k / steps)
        if not grid.in_bounds(ix, iy):
            return False
        observed = observed and float(grid.observed_free[ix, iy]) > 0.25
        for di, dj, _ in grid._hard_offsets:
            x, y = ix + di, iy + dj
            if not grid.in_bounds(x, y) or float(grid.occ[x, y]) >= 0.35:
                return False
    return observed


@pytest.mark.parametrize("start, goal", [((-1, 0), (1, 1)), ((0, 2), (1, 1)), ((0, 0), (2, 0)), ((0, 0), (1, -1))])
def test_cells_outside_the_map_are_refused(
    compiled: ctypes.CDLL, start: Tuple[int, int], goal: Tuple[int, int]
) -> None:
    """C would write outside its arrays."""
    with pytest.raises(ValueError):
        recovery_math.fast_astar(compiled, bytes(4), array("d", [1.0] * 4), (2, 2), start, goal, 9, None, 1.0)


@pytest.mark.parametrize("broken", ["cut off", "other library"])
def test_a_broken_compiled_file_leaves_the_python_version(
    broken: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The return must still start, slower, and say why (#118)."""
    library = tmp_path / "_fast_paths.so"
    library.write_bytes(b"\x7fELF" if broken == "cut off" else Path(_ctypes.__file__).read_bytes())
    monkeypatch.setattr("importlib.util.find_spec", lambda _: SimpleNamespace(origin=str(library)))
    with pytest.warns(RuntimeWarning, match="_fast_paths.so"):
        assert recovery_math._find_fast_paths() is None


def test_breadcrumb_visible_is_the_plain_check() -> None:
    """Same answer for free, blocked, unseen and out-of-grid chords; float32(0.35) is below the limit of 0.35."""
    rng = np.random.default_rng(3)
    planner = ProposedRecoveryPlanner()
    grid = planner.grid
    grid._recenter(0.3, -0.2)
    grid.initialized = True
    planner._visibility_scan = None
    answers = []
    for trial in range(600):
        grid.occ[:] = np.where(rng.random(grid.occ.shape) < 0.002, rng.choice([0.34, 0.36, 1.0]), 0.35)
        grid.observed_free[:] = np.where(rng.random(grid.occ.shape) < 0.01 * (trial % 2), 0.25, 0.26)
        reach = 3.4 if trial % 3 == 0 else 0.6
        rx, ry, x, y = (float(v) for v in rng.uniform(-reach, reach, 4))
        wp = SimpleNamespace(x=x, y=y)
        expected = plain_visible(grid, rx, ry, wp)
        if np.hypot(x - rx, y - ry) <= STANDS_ON_M:     # on the spot it need not have been seen, only not be blocked
            seen = grid.observed_free.copy()
            grid.observed_free[:] = 1.0
            expected = plain_visible(grid, rx, ry, wp)
            grid.observed_free[:] = seen
        assert planner._breadcrumb_visible(rx, ry, wp) == expected
        answers.append(expected)
    assert 60 < sum(answers) < 540


def test_nearest_points_is_the_plain_formula(version: str) -> None:
    """Same index (the first of equal ones) and distance, and old content of the work arrays does not matter."""
    rng = np.random.default_rng(4)
    work_x, work_y = np.full((170, 180), np.nan), np.full((170, 180), np.nan)
    for digits in (1, 1, 12, 12):                   # one decimal: many equal distances
        q, ref = np.round(rng.uniform(-3, 3, (170, 2)), digits), np.round(rng.uniform(-3, 3, (180, 2)), digits)
        ddx = q[:, 0][:, None] - ref[None, :, 0]
        ddy = q[:, 1][:, None] - ref[None, :, 1]
        d2 = ddx * ddx + ddy * ddy
        idx, dist = _nearest_points(q[:, 0], q[:, 1], ref[:, 0], ref[:, 1], work_x, work_y)
        assert np.array_equal(idx, np.argmin(d2, axis=1))
        assert np.array_equal(dist, np.sqrt(d2.min(axis=1)))


def test_take_cells_or_zero_is_the_plain_lookup() -> None:
    """Same values and type as a clipped lookup with zero outside, for a grid that is not square."""
    rng = np.random.default_rng(5)
    grids = [rng.random((30, 41)).astype(np.float32) for _ in range(2)]
    ix, iy = rng.integers(-6, 40, (30, 41)), rng.integers(-6, 50, (30, 41))
    inside = (ix >= 0) & (ix < 30) & (iy >= 0) & (iy < 41)
    for grid, got in zip(grids, take_cells_or_zero(ix, iy, *grids)):
        plain = np.where(inside, grid[np.clip(ix, 0, 29), np.clip(iy, 0, 40)], np.float32(0.0))
        assert got.dtype == np.float32
        assert np.array_equal(got, plain)
