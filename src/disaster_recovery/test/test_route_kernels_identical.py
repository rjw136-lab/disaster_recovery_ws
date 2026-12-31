"""route_kernels.c gives what the NumPy code of route_localizer.py gives, to the last bit (#158)."""

import copy
import ctypes
import math
import subprocess
import sys
import threading
import warnings
from collections import Counter
from pathlib import Path
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple, cast

import numpy as np
import pytest

from disaster_recovery import route_kernels as kernels
from disaster_recovery import route_localizer as rl
from disaster_recovery.route_localizer import (
    NORMAL_NOISE, SCAN_SIGMA, SCAN_WEIGHT, Anchor, Match, Pose, RouteLocalizer, Surfaces, _pairs, _scores, _wrap,
    compose, surface_normals,
)
from test_route_localizer import WORLD, Drive, look

NAMES = ("paint", "boxes", "pairs", "cones", "in_view", "field", "score", "normals")


@pytest.fixture(scope="session")
def built(tmp_path_factory: pytest.TempPathFactory) -> ctypes.PyDLL:
    """The C version, built from the sources the way colcon builds it."""
    out = tmp_path_factory.mktemp("route_kernels")
    subprocess.run(
        [sys.executable, "setup.py", "build_ext", "--build-lib", str(out / "lib"), "--build-temp", str(out / "tmp")],
        cwd=Path(__file__).resolve().parents[1], check=True, capture_output=True,
    )
    (library,) = (out / "lib" / "disaster_recovery").glob("_route_kernels*.so")
    return kernels.load(str(library))


class Counted:
    """The library, counting the calls that it answered and those that it refused."""

    def __init__(self, lib: ctypes.PyDLL) -> None:
        self.lib, self.answered, self.refused = lib, Counter(), Counter()  # type: ctypes.PyDLL, Counter, Counter

    def __getattr__(self, name: str) -> Callable[..., Any]:
        real = getattr(self.lib, name)

        def call(*args: Any) -> Any:
            out = real(*args)
            (self.refused if out == -1 else self.answered)[name[3:]] += 1
            return out
        return call


@pytest.fixture
def lib(built: ctypes.PyDLL, monkeypatch: pytest.MonkeyPatch) -> Iterator[Counted]:
    """The C version in use, without the check before the first use."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", True)
    counted = Counted(built)
    monkeypatch.setattr(kernels, "LIB", counted)
    yield counted


def in_python(f: Callable[..., Any], *args: Any) -> Any:
    """The same with the C versions switched off."""
    kept, kernels.LIB = kernels.LIB, None
    try:
        return f(*args)
    finally:
        kernels.LIB = kept


def same(a: Any, b: Any, where: str = "") -> None:
    """Same types, shapes and bytes, all the way down."""
    if isinstance(a, (np.ndarray, np.generic)):
        assert isinstance(b, type(a)) and (a.dtype, a.shape) == (b.dtype, b.shape), where
        assert a.tobytes() == b.tobytes(), where
    elif isinstance(a, float):
        assert isinstance(b, float) and np.float64(a).tobytes() == np.float64(b).tobytes(), (where, a, b)
    elif isinstance(a, (list, tuple)):
        assert len(a) == len(b), where
        for k, (x, y) in enumerate(zip(a, b)):
            same(x, y, f"{where}[{k}]")
    elif isinstance(a, dict):
        assert a.keys() == b.keys(), where
        for k in a:
            same(a[k], b[k], f"{where}.{k}")
    elif hasattr(a, "__dict__"):
        same(vars(a), vars(b), where)
    else:
        assert a == b, (where, a, b)


def plain_nearest(ref: Surfaces, x: np.ndarray, y: np.ndarray, reach: float, exact: bool) -> Any:
    return in_python(ref.nearest, x, y, reach, exact)


def plain_lay_over(
    self: RouteLocalizer,
    pts: np.ndarray,
    nor: np.ndarray,
    guess: Pose,
    expected: Pose,
    prior: np.ndarray,
    chosen: List[int],
    reach: float,
    steps: int = 25,
    pair_cap: int = 20,
) -> Optional[Match]:
    """RouteLocalizer._lay_over() as it was before #158, for both versions of today."""
    ref = self._surfaces(chosen)
    x, x0 = np.array(guess, dtype=float), np.array(expected, dtype=float)
    H: np.ndarray = np.zeros((3, 3))
    kappa = max(
        0.03, 0.5 * reach
    )  # wide at first: door frames that are off by a few centimetres must pull, not drop out
    done, polish = False, 0  # polish: the last steps with the exact nearest points instead of the table
    for _ in range(steps):
        c, s = math.cos(x[2]), math.sin(x[2])
        qx, qy = c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]  # about the robot
        nx, ny = c * nor[:, 0] - s * nor[:, 1], s * nor[:, 0] + c * nor[:, 1]
        j, dist = plain_nearest(ref, qx + x[0], qy + x[1], reach, polish > 0)
        same = (dist <= reach) & (nx * ref.nor[j, 0] + ny * ref.nor[j, 1] > 0.8)
        if same.sum() < min(pair_cap, max(10, len(pts) // 4)):
            return None
        j, ax, ay = j[same], qx[same], qy[same]
        mx, my = ref.nor[j, 0], ref.nor[j, 1]
        e = (ax + x[0] - ref.pts[j, 0]) * mx + (ay + x[1] - ref.pts[j, 1]) * my
        w = self.weight[same] * ref.trust[j] / (1.0 + (e / kappa) ** 2) ** 2
        J = np.stack((mx, my, my * ax - mx * ay), axis=1)
        H = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ e
        # Seen along a bare wall, noise in the normals looks like knowledge of the place along it: take that out of
        # the information and of the pull alike, else a single weak mark is overshot instead of pulled onto
        total = float(w.sum())
        lam, vec = np.linalg.eigh(H[:2, :2])
        keep = np.clip((lam - NORMAL_NOISE * total) / np.maximum(lam, 1e-9), 0.0, 1.0)
        much = H[:, :2] @ vec
        drop = much * ((1.0 - keep) / np.maximum(lam, 1e-9))
        k = SCAN_WEIGHT / SCAN_SIGMA**2
        H, g = k * (H - drop @ much.T), k * (g - drop @ (vec.T @ g[:2]))
        step = -np.linalg.solve(H + prior, g + prior @ np.array([x[0] - x0[0], x[1] - x0[1], _wrap(x[2] - x0[2])]))
        x += step
        small = abs(step[0]) + abs(step[1]) < 5e-4 and abs(step[2]) < 5e-4
        if polish or (small and done and not self.fine):
            polish += 1
            if small or polish > 3:
                break
        elif small and done:
            polish = 1
        done = small and reach <= 0.10
        reach, kappa = max(0.10, 0.7 * reach), max(0.03, 0.7 * kappa)
    fit = np.abs(e) < 0.05
    count = self.weight[same]
    return Match(
        (float(x[0]), float(x[1]), _wrap(float(x[2]))),
        H,
        float(count[fit].sum() / self.weight.sum()),
        float(np.sqrt(np.average(e[fit] ** 2, weights=count[fit]))) if fit.any() else 1.0,
        (float(keep[0] * lam[0] / total), float(keep[1] * lam[1] / total)),
        (float(vec[0, 0]), float(vec[1, 0])),
        int(same.sum()),
    )


def scan(rng: np.random.Generator, dtype: Any = np.float64) -> np.ndarray:
    """A scan somewhere in the corridor or in an empty place, sometimes with only a few beams of it."""
    pts = look((rng.uniform(-0.5, 11.5), rng.uniform(-0.4, 0.4), rng.uniform(-math.pi, math.pi)), WORLD, rng)
    if rng.random() < 0.3:
        pts = pts[np.sort(rng.choice(len(pts), int(rng.integers(3, 40)), replace=False))]
    if rng.random() < 0.2:
        pts = np.round(pts, 2)      # points on a line, twice in the same place, at equal distances
    return pts.astype(dtype)


def anchors(rng: np.random.Generator, many: int) -> List[Anchor]:
    out = []
    for _ in range(many):
        pose = rng.uniform(0, 11), rng.uniform(-0.3, 0.3), rng.uniform(-math.pi, math.pi)
        pts, nor = in_python(surface_normals, look(pose, WORLD, rng), (-0.032, 0.0))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        R = np.array([[c, -s], [s, c]])
        out.append(Anchor(pose, pts @ R.T + np.array(pose[:2]), nor @ R.T, rng.choice([0.1, 1.0], len(pts))))
    return out


@pytest.mark.parametrize("dtype", [np.float32, np.float64])
def test_normals(lib: Counted, dtype: Any) -> None:
    rng = np.random.default_rng(1)
    for _ in range(400):
        pts = scan(rng, dtype)
        same(in_python(surface_normals, pts, (-0.032, 0.01)), surface_normals(pts, (-0.032, 0.01)))
    for n in range(8):
        same(in_python(surface_normals, pts[:n], (0.0, 0.0)), surface_normals(pts[:n], (0.0, 0.0)))
    assert lib.answered["normals"] > 380 and not lib.refused       # fewer than five points have no surface


def test_a_gap_as_wide_as_allowed(lib: Counted) -> None:
    """Beams 0.1 m apart among closer ones lie on one surface, and the next number above 0.1 parts them."""
    for gap, found in ((0.1, 6), (float(np.nextafter(0.1, 1)), 0)):
        wall = np.column_stack(([-0.04, -0.02, 0.0, gap, gap + 0.02, gap + 0.04], np.ones(6)))
        pts = np.vstack((wall, [[3.0, 0.0], [0.0, -3.0], [-3.0, 0.0]]))
        got = surface_normals(pts, (0.0, 0.0))
        same(in_python(surface_normals, pts, (0.0, 0.0)), got)
        assert len(got[0]) == found


def points(x: Any, y: Any) -> np.ndarray:
    return np.column_stack(np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float)))


ZIGZAG: np.ndarray = abs(np.arange(-5, 6)) % 2
# Inputs that meet a limit of surface_normals() exactly, and how many points then lie on a surface
LIMITS: Dict[str, Tuple[np.ndarray, Tuple[float, float], int]] = {
    "spread": (points(np.r_[np.arange(-5, 6) * .021037068374046945, 0.0],
                      np.r_[(ZIGZAG - ZIGZAG.mean()) * .054497706373754846, 0.15]), (0.0, 1.0), 1),
    "wide": (points([-.003464101615137761, -.0017320508075688752, 0.0, .0017320508075688752, .0034641016151377504],
                    0.0), (0.0, 1.0), 4),
    "better": (points(np.arange(-3, 4) * 0.006, [.012110022787174452] + [0.0] * 6), (0.0, 1.0), 7),
    "diagonal": (points(np.arange(-2, 3) / 32, np.arange(-2, 3) / 32), (0.0, 0.0), 3),
    "sensor on the line": (points(np.arange(-2, 3) / 32, 0.0), (0.0, 0.0), 5),
}


@pytest.mark.parametrize("name", LIMITS)
def test_normals_at_their_limits(lib: Counted, name: str) -> None:
    """Each limit itself, and every coordinate one step to either side of it."""
    pts, sensor, found = LIMITS[name]
    assert len(surface_normals(pts, sensor)[0]) == found
    same(in_python(surface_normals, pts, sensor), surface_normals(pts, sensor))
    for i in range(pts.size):
        for to in (-np.inf, np.inf):
            near = pts.copy()
            near.flat[i] = np.nextafter(near.flat[i], to)
            same(in_python(surface_normals, near, sensor), surface_normals(near, sensor))


def test_two_ways_to_round_a_distance(lib: Counted) -> None:
    """The table is asked with hypot(), the exact search with a square root: here one rounds to the reach and the other
    above it. And the ninth point, in the next box, is nearer than the eight before it by the last bit."""
    ref = Surfaces([Anchor((0.0, 0.0, 0.0), np.zeros((1, 2)), np.array([[1.0, 0.0]]), np.ones(1))])
    nor, one = np.array([[1.0, 0.0]]), np.ones(1)
    found: Counter = Counter()
    many = np.random.default_rng(12).uniform(0.03, 0.09, (5000, 2))
    hypot, root = np.hypot(many[:, 0], many[:, 1]), np.sqrt(many[:, 0] ** 2 + many[:, 1] ** 2)
    for k in np.flatnonzero(hypot != root)[:200]:
        pts, reach = many[k:k + 1], float(min(hypot[k], root[k]))
        fast = kernels.pairs(pts, nor, one, ref, 0.05)
        assert fast is not None
        for exact, dist in ((False, hypot[k]), (True, root[k])):
            got = fast.step(np.zeros(3), 1.0, 0.0, reach, 0.05, exact)
            assert got is not None and len(got[0]) == (dist <= reach)
            same(in_python(_pairs, ref, pts, nor, one, np.zeros(3), 1.0, 0.0, reach, 0.05, exact), got)
            found[exact, len(got[0])] += 1
    assert len(found) == 4 and min(found.values()) > 20
    nearer = float(np.nextafter(0.125, 0))
    row = points([0.125] * 8 + [nearer], 0.0)
    ref = Surfaces([Anchor((0.0, 0.0, 0.0), row, np.tile([1.0, 0.0], (9, 1)), np.ones(9))])
    fast = kernels.pairs(np.zeros((1, 2)), nor, one, ref, 0.05)
    assert fast is not None
    got = fast.step(np.zeros(3), 1.0, 0.0, 0.2, 0.05, True)
    assert got is not None and got[0][0] == -nearer


def test_a_match_is_the_one_from_before(lib: Counted) -> None:
    """_lay_over() against its old text, in C and in Python: this also holds what both versions share."""
    rng = np.random.default_rng(11)
    matches = 0
    for _ in range(150):
        loc = RouteLocalizer()
        loc.anchors, loc.fine = anchors(rng, 4), bool(rng.random() < 0.5)
        chosen = [int(k) for k in rng.choice(4, int(rng.integers(1, 4)), replace=False)]
        cap = int(rng.choice([15, 20]))
        pose = loc.anchors[chosen[0]].pose
        pts, nor = surface_normals(look(pose, WORLD, rng), (-0.032, 0.0))
        few = np.sort(rng.permutation(len(pts))[:int(rng.choice([9, 10, 11, 20, 60, 120]))])
        pts, nor, loc.weight = pts[few], nor[few], cast(Any, rng.choice([1.0, 1.7], len(few)))
        guess = compose(pose, (rng.normal(0, 0.05), rng.normal(0, 0.05), rng.normal(0, 0.03)))
        prior, reach = np.linalg.inv(np.diag([0.1, 0.1, 0.05]) ** 2), float(rng.uniform(0.1, 0.4))
        args = pts, nor, guess, guess, prior, chosen, reach, 25, cap
        old = plain_lay_over(loc, *args)
        same(old, loc._lay_over(*args))
        same(old, in_python(loc._lay_over, *args))
        matches += old is not None
    assert 60 < matches < 150


@pytest.mark.parametrize("many, points_used", [(9, None), (10, 10), (20, 20)])
def test_how_few_partners_make_a_match(lib: Counted, many: int, points_used: Optional[int]) -> None:
    """Ten are enough, and what is just 5 cm off does not count as fitting."""
    loc = RouteLocalizer()
    here = 0.0, 0.0, 0.0
    loc.anchors, loc.weight = [Anchor(here, np.zeros((1, 2)), np.array([[1.0, 0.0]]), np.ones(1))], np.ones(many)
    args = points([0.05] * many, 0.0), np.tile([1.0, 0.0], (many, 1)), here, here, np.eye(3), [0], 0.1, 1
    m = loc._lay_over(*args)
    same(plain_lay_over(loc, *args), m)
    assert (m and m.points) == points_used and (m is None or (m.share, m.rms) == (0.0, 1.0))


def test_partners_at_the_limits(lib: Counted) -> None:
    """A distance of just the reach counts, a turn of just 0.8 does not, and of two equally near points the first."""
    line = np.array([[-0.125, 0.0], [0.125, 0.0], [3.0, 0.0]])
    ref = Surfaces([Anchor((0.0, 0.0, 0.0), line, np.array([[1.0, 0.0], [1.0, 0.0], [1.0, 0.0]]), np.ones(3))])
    pts = np.zeros((1, 2))
    for turned, partners in (((1.0, 0.0), 1), ((0.8, 0.6), 0), ((float(np.nextafter(0.8, 1)), 0.6), 1)):
        nor, weight = np.array([turned]), np.ones(1)
        fast = kernels.pairs(pts, nor, weight, ref, 0.05)
        assert fast is not None
        for reach, exact, near in ((0.125, True, 1), (0.125, False, 1), (float(np.nextafter(0.125, 0)), True, 0),
                                   (float(np.nextafter(0.125, 0)), False, 0)):
            got = fast.step(np.zeros(3), 1.0, 0.0, reach, 0.05, exact)
            assert got is not None and len(got[0]) == partners * near
            same(in_python(_pairs, ref, pts, nor, weight, np.zeros(3), 1.0, 0.0, reach, 0.05, exact), got)
            if exact and len(got[0]):
                assert got[0][0] == 0.125       # from the first point, not from the second
    many = np.tile(line[:2], (20, 1))           # equally near ones in several boxes
    ref = Surfaces([Anchor((0.0, 0.0, 0.0), many, np.tile([1.0, 0.0], (40, 1)), np.arange(40) / 40)])
    fast = kernels.pairs(pts, np.array([[1.0, 0.0]]), np.ones(1), ref, 0.05)
    assert fast is not None
    got = fast.step(np.zeros(3), 1.0, 0.0, 0.2, 0.05, True)
    assert got is not None and not got[1][0]    # the trust of the very first


def test_the_rim_of_the_table(lib: Counted, monkeypatch: pytest.MonkeyPatch) -> None:
    """Points just outside the lowest squares are taken for inside: astype() cuts -0.5 to 0. A table never knows
    anything there by itself."""
    rng = np.random.default_rng(10)
    ref = Surfaces(anchors(rng, 1))
    m, (rows, cols) = len(ref.pts), ref.shape
    ref.table[:] = rng.integers(-1, m, len(ref.table))
    square = np.stack(np.meshgrid([-1.5, -1.0, -0.5, 0.0, 0.5, rows - 0.5, rows, rows + 0.5],
                                  [-1.5, -1.0, -0.5, 0.0, 0.5, cols - 0.5, cols, cols + 0.5]), -1).reshape(-1, 2)
    pts = ref.low + 0.05 * square
    ref.nor[:] = 1.0, 0.0
    nor, weight = np.tile([1.0, 0.0], (len(pts), 1)), np.ones(len(pts))
    fast = kernels.pairs(pts, nor, weight, ref, 0.05)
    assert fast is not None
    got = fast.step(np.zeros(3), 1.0, 0.0, 99.0, 0.05, False)
    monkeypatch.setattr(Surfaces, "TABLE_REACH", 100.0)     # so that Python takes the table for this reach, too
    plain = in_python(_pairs, ref, pts, nor, weight, np.zeros(3), 1.0, 0.0, 99.0, 0.05, False)
    same(plain, got)
    assert got is not None and 16 < len(got[0]) < 40


def test_surfaces_and_the_steps_of_a_match(lib: Counted) -> None:
    """Every number that a step hands on, from poses near and far, by the table and by the exact search."""
    rng = np.random.default_rng(2)
    partners = 0
    for _ in range(120):
        known = anchors(rng, int(rng.integers(1, 5)))
        ref = Surfaces(known)
        same(in_python(Surfaces, known), ref)
        pts, nor = in_python(surface_normals, scan(rng), (-0.032, 0.0))
        if not len(pts):
            continue
        weight = rng.choice([1.0, 1.7, 2.3], len(pts))
        fast = kernels.pairs(pts, nor, weight, ref, 0.05)
        assert fast is not None
        for _ in range(12):
            a = known[int(rng.integers(len(known)))].pose
            x = np.array(a) + rng.normal(0, 1, 3) * rng.choice([0.0, 0.05, 0.3])
            c, s = math.cos(x[2]), math.sin(x[2])
            reach = float(rng.choice([0.10, 0.15, 0.2, 0.35]))
            exact = bool(rng.random() < 0.5)
            args = x, c, s, reach, max(0.03, 0.5 * reach)
            got = fast.step(*args, exact or reach > ref.TABLE_REACH)
            assert got is not None
            same(in_python(_pairs, ref, pts, nor, weight, *args, exact), got)
            partners += len(got[0])
    assert partners > 20000 and not lib.refused
    assert lib.answered["paint"] > 100 and lib.answered["pairs"] > 1000


@pytest.mark.parametrize("dtype", [np.float32, np.float64])
def test_which_anchors_are_in_view(lib: Counted, monkeypatch: pytest.MonkeyPatch, dtype: Any) -> None:
    rng = np.random.default_rng(3)
    seen: Counter = Counter()
    real = kernels.in_view

    def in_view(*args: Any) -> Any:
        view = real(*args)
        seen.update(view or ())
        return view
    monkeypatch.setattr(kernels, "in_view", in_view)
    for _ in range(300):
        loc = RouteLocalizer()
        loc.anchors = anchors(rng, 1) * 30
        loc.where = np.column_stack((np.linspace(0, 11, 30), rng.uniform(-2.0, 2.0, 30)))     # some behind the walls
        pose = rng.uniform(0, 11), rng.uniform(-0.5, 0.5), rng.uniform(-math.pi, math.pi)
        pts = look(pose, WORLD, rng).astype(dtype)
        same(in_python(loc._around, pose, pts, 2.5), loc._around(pose, pts, 2.5))
    assert min(seen[True], seen[False]) > 300 and lib.answered["in_view"] >= 250 and not lib.refused


def test_the_middle_of_an_even_number_of_beams(lib: Counted) -> None:
    """Beams on both sides of the limit, in equal numbers: the mean of the two in the middle decides, rounded in the
    type of the scan."""
    rng = np.random.default_rng(4)
    for dtype in (np.float32, np.float64):
        seen: Counter = Counter()
        for _ in range(3000):
            n = 2 * int(rng.integers(1, 6))
            away = float(rng.uniform(0.31, 3.0))
            step = float(np.spacing(np.array(away - 0.10, dtype=dtype)))
            r = np.array(away - 0.10 + step * rng.integers(-2, 3, n), dtype=dtype)
            view = kernels.in_view(np.zeros(n, dtype=dtype), r, [0.0], [away])
            assert view == [float(np.median(r)) > away - 0.10]
            seen[view[0]] += 1
        assert min(seen[True], seen[False]) > 300


def test_an_anchor_just_out_of_the_near_ones(lib: Counted) -> None:
    """At 0.30 m it is no longer in view by itself, and float32 beams are turned by a float32 angle."""
    def chosen(where: Any, beam: Any, dtype: Any) -> List[int]:
        loc = RouteLocalizer((0.0, 0.0))
        loc.anchors, loc.where = anchors(np.random.default_rng(0), 1), np.array([where])
        args = (0.0, 0.0, 0.0), np.array([beam], dtype=dtype)
        same(in_python(loc._around, *args), loc._around(*args))
        return [int(k) for k in loc._around(*args)]
    assert chosen([0.30, 0.0], [0.15, 0.0], np.float64) == []
    assert chosen([float(np.nextafter(0.30, 0)), 0.0], [0.15, 0.0], np.float64) == [0]
    assert chosen([0.5 * math.cos(0.1), 0.5 * math.sin(0.1)], [0.25 * math.cos(0.16), 0.25 * math.sin(0.16)],
                  np.float32) == []


def test_cones_at_their_edges(lib: Counted) -> None:
    edge = np.array([0.06, -0.06, math.pi, -math.pi, 0.0, 2 * math.pi - 0.06, 0.06 - 2 * math.pi])
    bearing = np.concatenate([edge, np.nextafter(edge, 9), np.nextafter(edge, -9), np.linspace(-math.pi, math.pi, 500)])
    towards = [0.0, math.pi, -math.pi, 0.06, -0.06, 3.1, -3.1]
    directions, cone = np.array(towards), np.empty((len(towards), len(bearing)), dtype=bool)
    assert not lib.rk_cones(len(bearing), bearing.ctypes.data, len(towards), directions.ctypes.data, cone.ctypes.data)
    for k, to in enumerate(towards):
        same(np.abs(np.remainder(bearing - to + math.pi, 2 * math.pi) - math.pi) < 0.06, cone[k])


def test_the_map_of_the_wide_search(lib: Counted) -> None:
    rng = np.random.default_rng(5)
    for _ in range(150):
        shift = 2 * np.arange(-9, 10)
        middle = 2 * rng.integers(-80, 80, (int(rng.integers(1, 18)), 2))
        spots = kernels.spots(middle, shift)
        plain = (middle[:, None, None] + np.stack(np.meshgrid(shift, shift), -1)).reshape(-1, 2)
        same(np.unique(plain, axis=0), spots)
        rows, cols = int(rng.integers(40, 90)), int(rng.integers(40, 90))
        cell = np.column_stack((rng.integers(1, rows - 1, 300), rng.integers(1, cols - 1, 300)))
        field = np.zeros(rows * cols, dtype=np.float32)
        for dx, dy in ((x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)):
            at = (cell[:, 0] + dx) * cols + cell[:, 1] + dy
            field[at] = np.maximum(field[at], 1.0 if dx == dy == 0 else 0.4)
        same(field, kernels.field(cell, rows, cols))
        beam = rng.integers(-15, 16, (11, int(rng.integers(25, 61)))) * cols + rng.integers(-15, 16)
        spot = rng.integers(16, rows - 16, 200) * cols + rng.integers(16, cols - 16, 200)
        same(np.stack([field[spot[:, None] + b].mean(1) for b in beam]), kernels.scores(field, spot, beam))
    assert min(lib.answered[k] for k in ("field", "score")) >= 150 and not lib.refused


def states(world: Any, seed: int, dtype: Any) -> List[Dict[str, Any]]:
    """Everything the localizer knows after every scan of a drive: out, back with slipping wheels, lost, found again."""
    out: List[Dict[str, Any]] = []
    real = RouteLocalizer.update

    def update(loc: RouteLocalizer, t: float, raw: Any, pts: np.ndarray, outbound: bool) -> bool:
        used = real(loc, t, raw, pts.astype(dtype), outbound)
        # copies: later scans change the arrays in place. An anchor changes only in its trust, except for the last one
        now = {k: v for k, v in vars(loc).items() if k != "anchors"}
        out.append(copy.deepcopy({**now, "used": used, "lost": loc.lost, "home": loc.sure_of_home, "hold": loc.hold,
                                  "last_one": loc.anchors[-1:], "trust": [a.trust for a in loc.anchors]}))
        return used
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(RouteLocalizer, "update", update)     # before the first scans, which Drive() takes by itself
        drive(Drive(world, gyro=0.004, wheels=0.01, seed=seed))
    return out


def drive(d: Drive) -> None:
    d.go(6.0, True)
    d.go(-1.0, False)
    d.go(-0.3, False, wheel_way=-0.09)      # the wheels spin
    d.go(-2.0, False)
    d.raw = compose(d.raw, (1.5, 0.4, 0.3))     # the odometry jumps
    for _ in range(25):
        d.tick(0.0, 0.0, False)
    d.go(-2.0, False)


@pytest.mark.parametrize("dtype", [np.float32, np.float64])
@pytest.mark.parametrize("seed", [1, 2])
def test_whole_drives(lib: Counted, seed: int, dtype: Any) -> None:
    plain = in_python(states, WORLD, seed, dtype)
    assert not lib.answered
    fast = states(WORLD, seed, dtype)
    assert len(plain) == len(fast) > 300 and sum(k["lost"] for k in plain) > 10
    for k, (a, b) in enumerate(zip(plain, fast)):
        same(a, b, f"scan {k}")
    cones = {"cones"} if dtype is np.float64 else set()
    assert set(lib.answered) | {"cones"} == set(NAMES) and cones <= set(lib.answered) and not lib.refused


def test_arrays_that_c_cannot_read_go_to_python(lib: Counted) -> None:
    rng = np.random.default_rng(6)
    pts = look((0.0, 0.0, 0.0), WORLD, rng)
    plain = in_python(surface_normals, pts, (0.0, 0.0))
    for other in (np.asfortranarray(pts), np.repeat(pts, 2, axis=0)[::2]):
        assert kernels.normals(other, (0.0, 0.0), 9e-4, 16) is None
        same(in_python(surface_normals, other, (0.0, 0.0)), surface_normals(other, (0.0, 0.0)))
    ref, weight = Surfaces(anchors(rng, 2)), np.ones(len(plain[0]))
    assert kernels.pairs(plain[0], plain[1], weight, ref, 0.05) is not None
    for wrong in ((plain[0][:-1], plain[1], weight), (plain[0], plain[1].astype(np.float32), weight),
                  (plain[0], plain[1], weight[:-1]), (plain[0][:0], plain[1][:0], weight[:0])):
        assert kernels.pairs(*wrong, ref, 0.05) is None
    assert not lib.answered["pairs"]


def test_c_refuses_what_lies_outside(lib: Counted) -> None:
    """No index leaves its array, and what C refuses leaves nothing behind."""
    flat, every = np.array([5, 9]), np.array([0, 1])
    assert kernels.paint(12, flat, every, np.array([0, -5])) is not None
    for shifts in ([3], [-6], [2**63 - 1], [-2**63]):
        assert kernels.paint(12, flat, every, np.array(shifts)) is None
    assert kernels.field(np.array([[0, 5]]), 9, 9) is None and kernels.field(np.array([[5, 8]]), 9, 9) is None
    assert kernels.field(np.array([[1, 1]]), 2**32, 2**32) is None and kernels.field(np.array([[1, 1]]), -9, -9) is None
    two = np.zeros(2)
    uneven: List[Tuple[Any, Any]] = [([0.0, 0.0], [1.0]), ([0.0], [1.0, 1.0]), (np.zeros((2, 0)), [1.0, 1.0])]
    for towards, away in uneven:
        assert kernels.in_view(two, two, towards, away) is None
    assert kernels.in_view(two[:, None], two, [0.0, 0.0], [1.0, 1.0]) is None
    for far in (10**9, -2**63):
        assert kernels.spots(np.array([[far, 0], [0, 0]]), 2 * np.arange(-9, 10)) is None
    field, beam = np.zeros(100, dtype=np.float32), np.arange(20)[None]
    assert kernels.scores(field, np.array([80]), beam) is not None
    for spot, b in ((81, beam), (-1, beam), (0, beam - 1), (50, beam + 2**62), (50, beam[:, :7])):
        assert kernels.scores(field, np.array([spot]), b) is None
    ref = Surfaces(anchors(np.random.default_rng(7), 1))
    pts, nor = ref.pts.copy(), ref.nor.copy()
    fast = kernels.pairs(pts, nor, np.ones(len(pts)), ref, 0.05)
    assert fast is not None
    for x in ([1e25, 0.0, 0.0], [math.nan, 0.0, 0.0]):      # nothing is near, and no number is cut to an integer
        got = fast.step(np.array(x), 1.0, 0.0, 0.1, 0.05, False)
        assert got is not None and not len(got[0])
        assert fast.step(np.array([math.nan, 0.0, 0.0]), 1.0, 0.0, 0.1, 0.05, True) is None
    ref.table[:] = len(ref.pts)
    assert fast.step(np.zeros(3), 1.0, 0.0, 0.1, 0.05, False) is None


def test_a_match_goes_on_in_python_when_c_refuses(lib: Counted, monkeypatch: pytest.MonkeyPatch) -> None:
    """In the middle of a match, too, and the result stays the same."""
    rng = np.random.default_rng(8)
    pose = 2.0, 0.1, 0.05
    loc = RouteLocalizer()
    loc.anchors = anchors(rng, 3)
    pts, nor = surface_normals(look(loc.anchors[1].pose, WORLD, rng), (-0.032, 0.0))
    loc.weight, pose = np.ones(len(pts)), compose(loc.anchors[1].pose, (0.04, 0.03, 0.02))
    prior = np.linalg.inv(np.diag([0.1, 0.1, 0.05]) ** 2)
    plain = in_python(loc._lay_over, pts, nor, pose, pose, prior, [1], 0.3)
    assert plain is not None
    real, steps = kernels.Pairs.step, []

    def step(self: kernels.Pairs, *args: Any) -> Any:
        steps.append(args)
        return None if len(steps) % 2 else real(self, *args)
    monkeypatch.setattr(kernels.Pairs, "step", step)
    same(plain, loc._lay_over(pts, nor, pose, pose, prior, [1], 0.3))
    assert len(steps) > 3


def test_scores_for_every_number_of_beams(lib: Counted) -> None:
    """NumPy adds in another order when its buffer is not the usual one: then Python has to answer."""
    rng = np.random.default_rng(9)
    field, spot = rng.random(5000, dtype=np.float32), np.arange(300)
    for beams in range(5, 131):
        beam = rng.integers(0, 4000, (3, beams))
        for size in (16, 32, 48, 4096, 8192, 16384) if beams in (25, 56, 60) else (8192,):
            kept, asked = np.setbufsize(size), sum(lib.answered.values())
            try:
                same(np.stack([field[spot[:, None] + b].mean(1) for b in beam]), _scores(field, spot, beam))
            finally:
                np.setbufsize(kept)
            assert sum(lib.answered.values()) - asked == (size == 8192 and 8 <= beams <= 128)


def test_the_check_before_the_first_use(lib: Counted, monkeypatch: pytest.MonkeyPatch) -> None:
    """It runs every function, passes with the C versions as they are, and switches them off when one bit differs."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    assert rl.use_kernels_if_they_agree() and kernels.LIB is lib
    assert set(lib.answered) == set(NAMES) and not lib.refused
    assert lib.answered["normals"] == 20       # once for every scan: they take the longest in Python
    many = sum(lib.answered.values())
    assert rl.use_kernels_if_they_agree() and sum(lib.answered.values()) == many        # only once
    real = kernels.normals

    def off(*args: Any) -> Any:
        found = real(*args)
        if found is not None and len(found[1]) > 3:
            found[1][3, 0] = np.nextafter(found[1][3, 0], 2)
        return found
    monkeypatch.setattr(kernels, "normals", off)
    starts: List[Callable[[], Any]] = [rl.use_kernels_if_they_agree, RouteLocalizer]
    for start in starts:        # whoever comes first
        monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
        monkeypatch.setattr(kernels, "LIB", lib)
        with pytest.warns(RuntimeWarning, match="do not repeat"):
            start()
        assert kernels.LIB is None and not rl.use_kernels_if_they_agree()


@pytest.mark.parametrize("size", [16, 8192])
def test_the_check_sees_another_order_of_adding(lib: Counted, monkeypatch: pytest.MonkeyPatch, size: int) -> None:
    """Also when NumPy starts with another buffer, for which scores() does not ask C."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    real = kernels.scores

    def one_after_the_other(field: np.ndarray, spot: np.ndarray, beam: np.ndarray) -> Any:
        out = real(field, spot, beam)
        return None if out is None else np.stack(
            [np.cumsum(field[spot[:, None] + b], axis=1, dtype=np.float32)[:, -1] / np.float32(len(b)) for b in beam])
    monkeypatch.setattr(kernels, "scores", one_after_the_other)
    kept = np.setbufsize(size)
    try:
        with pytest.warns(RuntimeWarning, match="do not repeat"):
            assert not rl.use_kernels_if_they_agree()
        assert np.getbufsize() == size
    finally:
        np.setbufsize(kept)


@pytest.mark.parametrize("name", ["field", "spots"])
def test_the_check_sees_one_other_number(lib: Counted, monkeypatch: pytest.MonkeyPatch, name: str) -> None:
    """In the map of the wide search and in its spots, too, of which only the best place reaches the pose."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    real = getattr(kernels, name)

    def off(*args: Any) -> Any:
        out = real(*args)
        if out is not None:
            at = out.size // 2
            out.flat[at] = np.nextafter(out.flat[at], np.float32(2)) if name == "field" else out.flat[at] + 1
        return out
    monkeypatch.setattr(kernels, name, off)
    with pytest.warns(RuntimeWarning, match="do not repeat"):
        assert not rl.use_kernels_if_they_agree()


def test_a_check_that_fails_leaves_the_python_versions(lib: Counted, monkeypatch: pytest.MonkeyPatch) -> None:
    """Also for the localizers after the first one, and the first one starts all the same."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)

    def broken(*args: Any) -> Any:
        raise ZeroDivisionError("on purpose")
    monkeypatch.setattr(kernels, "paint", broken)
    with pytest.warns(RuntimeWarning, match="could not be checked .ZeroDivisionError"):
        RouteLocalizer()
    assert kernels.LIB is None and RouteLocalizer._kernels_checked

    def stopped(*args: Any) -> Any:
        raise KeyboardInterrupt
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    monkeypatch.setattr(kernels, "LIB", lib)
    monkeypatch.setattr(kernels, "paint", stopped)
    with pytest.raises(KeyboardInterrupt):
        RouteLocalizer()
    assert kernels.LIB is None


def test_two_threads_start_together(lib: Counted, monkeypatch: pytest.MonkeyPatch) -> None:
    """The second one waits until the check of the first one is over: in it the C versions are off for a while."""
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    real, seen = rl._short_drive, []

    def drive() -> Any:
        if kernels.LIB is None:
            other = threading.Thread(target=lambda: seen.append((RouteLocalizer(), kernels.LIB)[1]))
            other.start()
            other.join(0.3)
            assert other.is_alive() and not seen
            others.append(other)
        return real()
    others: List[threading.Thread] = []
    monkeypatch.setattr(rl, "_short_drive", drive)
    RouteLocalizer()
    others[0].join()
    assert seen == [lib]


def test_it_is_checked_once_and_says_when_it_is_missing(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(RouteLocalizer, "_kernels_checked", False)
    monkeypatch.setattr(kernels, "LIB", None)
    with pytest.warns(RuntimeWarning, match="not built"):
        RouteLocalizer()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        RouteLocalizer()


def test_a_broken_file_is_not_used(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    broken = tmp_path / "_route_kernels.so"
    broken.write_bytes(b"\x7fELF and then nothing")
    spec: Tuple[Any, ...] = (type("Spec", (), {"origin": str(broken)}),)
    monkeypatch.setattr(kernels.importlib.util, "find_spec", lambda name: spec[0])
    with pytest.warns(RuntimeWarning, match="not usable"):
        assert kernels._find() is None


def test_it_keeps_the_interpreter_lock(built: ctypes.PyDLL) -> None:
    """Given away at every short call, the lock came back up to 5 ms late while the planning thread was busy."""
    assert isinstance(built, ctypes.PyDLL)


def test_search_reuses_surfaces_but_discards_replaced_anchors():
    rng = np.random.default_rng(831)
    loc = RouteLocalizer()
    loc.anchors = anchors(rng, 4)
    loc.where = np.array([a.pose[:2] for a in loc.anchors])
    first = loc._surfaces([1, 0])
    loc._surfaces([2, 3])
    assert loc._surfaces([0, 1]) is first
    loc.doubtful = 1
    loc._forget_doubtful()
    loc.anchors.extend(anchors(rng, 3))
    assert loc._surfaces([0, 1]) is not first
    same(loc._surfaces([0, 1]), Surfaces(loc.anchors[:2]))
    loc.reset()
    assert not loc._recent and loc.known is None


def test_search_polar_view_matches_original_selection():
    loc = RouteLocalizer()
    rng = np.random.default_rng(831)
    loc.anchors = anchors(rng, 30)
    loc.where = np.array([a.pose[:2] for a in loc.anchors])
    for dtype in (np.float32, np.float64):
        for _ in range(20):
            pose = tuple(rng.uniform(-1, 1, 3))
            pts = look(pose, WORLD, rng).astype(dtype)
            assert loc._around(pose, pts, 2.5, loc._polar(pts)) == loc._around(pose, pts, 2.5)
