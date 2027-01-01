"""safe_intervals.c returns what safe_interval_search.py returns, bit for bit (#150)."""
import ctypes
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from disaster_recovery import safe_interval_search as py
from disaster_recovery import safe_intervals_c as fast

SOURCE = Path(py.__file__).with_name("safe_intervals.c")


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no C compiler")
    out = tmp_path_factory.mktemp("c") / "si.so"
    flags = ["-O2", "-ffp-contract=off", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC"]
    subprocess.run([cc, *flags, str(SOURCE), "-o", str(out), "-lm"], check=True)
    return fast.load(str(out))


def scene(rng):
    """Walls, one to three obstacles (a known swing, or one that can be anywhere on its line), a heading and a goal."""
    u = (np.arange(py.NW) - 4 * py.HALF_N) * py.WALL_POINT_M
    lx, ly = np.meshgrid(u, u, indexing="ij")
    clear = np.full(lx.shape, 0.32)
    for _ in range(rng.integers(0, 7)):
        x, y, a, b = *rng.uniform(-2.5, 2.5, 2), *rng.uniform(0.05, 1.2, 2)
        clear = np.minimum(clear, np.hypot(np.maximum(abs(lx - x) - a, 0.0), np.maximum(abs(ly - y) - b, 0.0)))
    t = np.arange(py.STEPS) * py.DT
    movers = []
    for k in range(rng.integers(1, 4)):
        c, d = rng.uniform(-1.6, 1.6, 2), rng.uniform(0.0, math.pi)
        d = np.array([math.cos(d), math.sin(d)])
        touch = rng.uniform(0.25, 0.36)
        if rng.random() < 0.7:
            a = c + np.outer(rng.uniform(0.2, 1.0) * np.sin(rng.uniform(0.3, 1.5) * t + rng.uniform(0.0, 6.3)), d)
            b, reach = a, touch + 0.03 + 0.002 * t
        else:
            far = np.minimum(1.5, rng.uniform(0.15, 0.5) * t)[:, None]
            a, b, reach = c - far * d, c + far * d, np.full(py.STEPS, touch + 0.05)
        movers.append(py.Mover(a, b, reach, touch, k, True))
    goal = tuple(int(q) for q in rng.integers(1, py.N - 1, 2))
    close = rng.random((py.N, py.N)) < 0.2
    return lx[::2, ::2].ravel(), ly[::2, ::2].ravel(), clear, movers, float(rng.uniform(-math.pi, math.pi)), goal, close


@pytest.mark.parametrize("part", range(4))
def test_same_tables_and_same_plans(lib, part):
    rng = np.random.default_rng(150 + part)
    motions = py.build_motions(0.20, 0.65, 0.21), py.build_motions(0.18, 0.55, 0.21, (0.060, 0.020), 0.08)
    seen = {"goal": 0, "place": 0, "none": 0, "cut": 0}
    for k in range(40):
        px, y, clear, movers, heading, goal, close = scene(rng)
        most = int(rng.choice([300, 2500]))
        pads = float(rng.uniform(0.0, 0.3)), float(rng.uniform(0.0, 0.8))
        a = py.safe_intervals(px, y, movers, pads)
        b = fast.safe_intervals(px, y, movers, pads, lib)
        assert dict(b) == a
        args = heading, goal, 0.19, 0.585, float(rng.choice([0.165, 0.145, 0.10])), close, most
        want = py.search(motions[k % 2], clear, a, *args)
        for table in (a, b):
            got = fast.search(motions[k % 2], clear, table, *args, lib)
            assert (got is None) == (want is None)
            if want is not None:
                assert got[1:] == want[1:]
                assert [(s, id(m), c) for s, m, c in got[0]] == [(s, id(m), c) for s, m, c in want[0]]
        if want is None:
            seen["none"] += 1
        else:
            seen["goal" if want[1] else "place"] += 1
            seen["cut"] += want[3] == most
    assert min(seen.values()) >= 1, seen


def test_same_values_between_the_cells(lib):
    rng = np.random.default_rng(7)
    values = rng.uniform(0.0, 0.32, (150, 150)).astype(np.float32)
    px, y = rng.uniform(-4.0, 4.0, (2, 60, 50))
    want = py.between_cells(values, 0.04, (-80, -70), px, y)
    np.testing.assert_array_equal(fast.between_cells(values, 0.04, (-80, -70), px, y, lib), want)
    assert (want > 0.0).any() and (want == 0.0).any()
    x, y = np.array([(-80 + 3.5) * 0.04]), np.array([(-70 + 5.5) * 0.04])
    assert py.between_cells(values, 0.04, (-80, -70), x, y)[0] == pytest.approx(float(values[3, 5]), abs=1e-6)


def test_a_broken_call_is_refused_not_run(lib):
    n = ctypes.c_int32(0)
    assert lib.si_safe_intervals(None, None, 5, None, None, None, 1, 10, 0.05, 0.25, 0.25, None, None, None, None, 0,
                                 ctypes.byref(n)) < 0


def test_without_the_library_python_answers(monkeypatch):
    monkeypatch.setattr(fast, "LIB", None)
    px, y, clear, movers, heading, goal, close = scene(np.random.default_rng(1))
    assert isinstance(fast.safe_intervals(px, y, movers, (0.25, 0.25)), dict)
