"""
safe_intervals.c, loaded with ctypes: safe_intervals(), search() and between_cells() of
safe_interval_search.py, bit for bit but fast (#150).

colcon builds it as disaster_recovery._safe_intervals (setup.py). Without it, or if a call fails for want of memory, the
Python versions answer: the same results, but on the Raspberry Pi far later than a control tick.
"""

from __future__ import annotations

import ctypes
import importlib.util
import threading
import warnings
from typing import Any, Dict, Iterator, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from . import safe_interval_search as py
from .safe_interval_search import Interval, Motion, Mover, Table

_OK, _NO_PLAN, _TOO_SMALL = 0, 1, 2
Found = Optional[Tuple[List[Tuple[float, Optional[Motion], int]], bool, float, int, bool]]


def load(path: str) -> ctypes.CDLL:
    lib = ctypes.CDLL(path)
    p: Any = ctypes.c_void_p
    i: Any = ctypes.c_int32
    f: Any = ctypes.c_double
    lib.si_safe_intervals.argtypes = [p, p, i, p, p, p, i, i, f, f, f, p, p, p, p, i, p]
    lib.si_search.argtypes = [p] * 21 + [i, i, f, i, i] + [f] * 10 + [i, p, p, p, i, p, p, p, p]
    lib.si_between_cells.argtypes = [p, i, f, i, i, p, p, i, p]
    lib.si_dist_grid.argtypes = [p, i, f, f, f, p]
    lib.si_safe_intervals.restype = lib.si_search.restype = lib.si_between_cells.restype = lib.si_dist_grid.restype = i
    return lib


def _find() -> Optional[ctypes.CDLL]:
    spec = importlib.util.find_spec("disaster_recovery._safe_intervals")
    if spec is None or not spec.origin:
        return None
    try:
        return load(spec.origin)
    except (OSError, AttributeError) as e:      # cut off, for another CPU, or without the two functions
        warnings.warn(f"{spec.origin} is not usable: {e}", RuntimeWarning, stacklevel=2)
        return None


LIB = _find()


class IntervalTable(Mapping[int, Tuple[Interval, ...]]):
    """The table of safe_intervals() in arrays: point k is safe always, or from a[n] to b[n], n in at[k]:at[k + 1]."""

    def __init__(self, touched: np.ndarray, at: np.ndarray, a: np.ndarray, b: np.ndarray) -> None:
        self.touched, self.at, self.a, self.b = touched, at, a, b

    def __getitem__(self, key: int) -> Tuple[Interval, ...]:
        if not (0 <= key < len(self.touched) and self.touched[key]):
            raise KeyError(key)
        return tuple((float(self.a[n]), float(self.b[n])) for n in range(self.at[key], self.at[key + 1]))

    def __iter__(self) -> Iterator[int]:
        return iter(np.flatnonzero(self.touched).tolist())

    def __len__(self) -> int:
        return int(np.count_nonzero(self.touched))


def _as_arrays(table: Table) -> IntervalTable:
    if isinstance(table, IntervalTable):
        return table
    size = py.NF * py.NF
    touched, count = np.zeros(size, dtype=np.uint8), np.zeros(size, dtype=np.int32)
    keys = sorted(table)
    for k in keys:
        touched[k], count[k] = 1, len(table[k])
    spans = np.array([span for k in keys for span in table[k]], dtype=np.float64).reshape(-1, 2)
    return IntervalTable(touched, np.concatenate((np.zeros(1, dtype=np.int32), np.cumsum(count, dtype=np.int32))),
                         spans[:, 0].copy(), spans[:, 1].copy())


def _at(x: np.ndarray) -> int:
    return int(x.ctypes.data)


def safe_intervals(px: np.ndarray, py_: np.ndarray, movers: Sequence[Mover], pads: Tuple[float, float],
                   lib: Optional[ctypes.CDLL] = None) -> Table:
    lib = lib or LIB
    if lib is None or not movers:
        return py.safe_intervals(px, py_, movers, pads)
    x, y = np.ascontiguousarray(px, dtype=np.float64), np.ascontiguousarray(py_, dtype=np.float64)
    assert x.ndim == 1 and x.shape == y.shape
    a, b, reach = (np.ascontiguousarray(np.stack([getattr(m, k) for m in movers]), dtype=np.float64)
                   for k in ("a", "b", "reach"))
    assert a.shape == b.shape == (len(movers), py.STEPS, 2) and reach.shape == (len(movers), py.STEPS)
    touched, at, n = np.empty(len(x), dtype=np.uint8), np.empty(len(x) + 1, dtype=np.int32), ctypes.c_int32(0)
    room = len(x)
    while True:
        lo, hi = np.empty(room), np.empty(room)
        state = lib.si_safe_intervals(_at(x), _at(y), len(x), _at(a), _at(b), _at(reach), len(movers), py.STEPS, py.DT,
                                      float(pads[0]), float(pads[1]), _at(touched), _at(at), _at(lo), _at(hi), room,
                                      ctypes.byref(n))
        if state != _TOO_SMALL:
            break
        room = n.value
    if state != _OK:
        return py.safe_intervals(px, py_, movers, pads)
    return IntervalTable(touched, at, lo[: n.value], hi[: n.value])


def dist_grid(occ: np.ndarray, res: float, edge: float, max_d: float = 0.32,
              lib: Optional[ctypes.CDLL] = None) -> np.ndarray:
    lib = lib or LIB
    if lib is None:
        return py.dist_grid(occ, res, edge, max_d)
    flat = np.ascontiguousarray(occ, dtype=np.uint8)
    assert flat.ndim == 2 and flat.shape[0] == flat.shape[1]
    out = np.empty(flat.shape, dtype=np.float32)
    state = lib.si_dist_grid(_at(flat), len(flat), float(res), float(edge), float(max_d), _at(out))
    return out if state == _OK else py.dist_grid(occ, res, edge, max_d)


def between_cells(values: np.ndarray, res: float, origin: Tuple[int, int], px: np.ndarray, py_: np.ndarray,
                  lib: Optional[ctypes.CDLL] = None) -> np.ndarray:
    lib = lib or LIB
    if lib is None:
        return py.between_cells(values, res, origin, px, py_)
    flat = np.ascontiguousarray(values, dtype=np.float32)
    x, y = np.ascontiguousarray(px, dtype=np.float64), np.ascontiguousarray(py_, dtype=np.float64)
    assert flat.ndim == 2 and flat.shape[0] == flat.shape[1] and x.shape == y.shape
    out = np.empty(x.shape)
    state = lib.si_between_cells(_at(flat), len(flat), float(res), int(origin[0]), int(origin[1]), _at(x), _at(y),
                                 x.size, _at(out))
    return out if state == _OK else py.between_cells(values, res, origin, px, py_)


_packed: Dict[int, Tuple[Any, Any]] = {}
_pack_lock = threading.Lock()


def _pack(motions: List[List[Motion]]) -> Tuple[List[Motion], List[np.ndarray]]:
    assert len(motions) == 8
    with _pack_lock:
        known = _packed.get(id(motions))
        if known is not None and known[0] is motions:
            return known[1]
    flat = [m for row in motions for m in row]

    def ends(sizes: List[int]) -> np.ndarray:
        return np.concatenate((np.zeros(1, dtype=np.int32), np.cumsum(sizes, dtype=np.int32)))

    touches = [q for m in flat for q in m.touches]
    walls = [q for m in flat for q in m.walls]
    arrays = [
        ends([len(row) for row in motions]), np.array([m.kind == "TURN" for m in flat], dtype=np.uint8),
        *(np.array([getattr(m, k) for m in flat], dtype=np.int32) for k in ("h1", "di", "dj")),
        *(np.array([getattr(m, k) for m in flat], dtype=np.float64) for k in ("duration", "cost")),
        ends([len(m.touches) for m in flat]),
        *(np.array([q[k] for q in touches], dtype=np.int32) for k in (0, 1)),
        *(np.array([q[k] for q in touches], dtype=np.float64) for k in (2, 3)),
        ends([len(m.walls) for m in flat]), *(np.array([q[k] for q in walls], dtype=np.int32) for k in (0, 1)),
    ]
    with _pack_lock:
        _packed.clear()
        _packed[id(motions)] = (motions, (flat, arrays))
    return flat, arrays


def search(motions: List[List[Motion]], clear: np.ndarray, table: Table, heading: float, goal: Tuple[int, int],
           v: float, w: float, wall_m: float, close: np.ndarray, most: int, lib: Optional[ctypes.CDLL] = None) -> Found:
    lib = lib or LIB
    if lib is None:
        return py.search(motions, clear, table, heading, goal, v, w, wall_m, close, most)
    flat, arrays = _pack(motions)
    walls, near = np.ascontiguousarray(clear, dtype=np.float64), np.ascontiguousarray(close, dtype=np.uint8)
    assert walls.shape == (py.NW, py.NW) and near.shape == (py.N, py.N)
    spans = _as_arrays(table)
    touched = np.ascontiguousarray(spans.touched, dtype=np.uint8)
    at = np.ascontiguousarray(spans.at, dtype=np.int32)
    a = np.ascontiguousarray(spans.a, dtype=np.float64)
    b = np.ascontiguousarray(spans.b, dtype=np.float64)
    assert touched.shape == (py.NF * py.NF,) and at.shape == (py.NF * py.NF + 1,) and a.ndim == 1 and a.shape == b.shape
    room = most + 1
    start, which, cell = np.empty(room), np.empty(room, dtype=np.int32), np.empty(room, dtype=np.int32)
    steps, reached, expansions, end = ctypes.c_int32(0), ctypes.c_int32(0), ctypes.c_int32(0), ctypes.c_double(0.0)
    results: Tuple[Any, ...] = (steps, reached, end, expansions)
    state = lib.si_search(
        *(_at(q) for q in arrays), _at(walls), _at(near), _at(touched), _at(at), _at(a), _at(b), len(a),
        py.N, float(heading), int(goal[0]), int(goal[1]), float(v), float(w), float(wall_m), py.RES_M, 0.06,
        py.WALL_COMFORT_M, py.WALL_COST, py.GREED, py.TURN_EXTRA_S, py.HORIZON_S, int(most),
        _at(start), _at(which), _at(cell), room, *(ctypes.byref(q) for q in results),
    )
    if state == _NO_PLAN:
        return None
    if state != _OK:
        return py.search(motions, clear, table, heading, goal, v, w, wall_m, close, most)
    path: List[Tuple[float, Optional[Motion], int]] = [
        (float(start[k]), flat[which[k]] if which[k] >= 0 else None, int(cell[k])) for k in range(steps.value)]
    return path, bool(reached.value & 1), float(end.value), int(expansions.value), bool(reached.value & 2)
