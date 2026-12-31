"""
route_kernels.c, loaded with ctypes: the loops over points and cells of route_localizer.py, bit for bit but fast (#158).

colcon builds it as disaster_recovery._route_kernels (setup.py). Every function here returns None when the C version is
not there or refuses its input. route_localizer.py then computes the same in Python: the same results, but on the
Raspberry Pi a scan takes longer than a control tick while the robot looks for its place.
"""

import ctypes
import importlib.util
import warnings
from typing import Any, List, Optional, Sequence, Tuple

import numpy as np

_REFUSED = -1
Found = Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]


def load(path: str) -> ctypes.PyDLL:
    """PyDLL keeps the interpreter lock. The calls are short, and after giving the lock away the control loop would wait
    up to 5 ms each time while the thread that plans past moving obstacles computes in Python."""
    lib = ctypes.PyDLL(path)
    n: Any = ctypes.c_int64
    p: Any = ctypes.c_void_p
    f: Any = ctypes.c_double
    i: Any = ctypes.c_int
    for name, takes, gives in (
        ("paint", [n, p, p, n, p, n, p], i),
        ("boxes", [n, p, p], None),
        ("pairs", [n, p, p, p, n, p, p, p, p, n, n, p] + [f] * 9 + [i] + [p] * 5, n),
        ("cones", [n, p, n, p, p], i),
        ("in_view", [n, p, n, p, p, i, p], i),
        ("field", [n, p, n, n, p], i),
        ("score", [n, p, n, p, n, n, p, p], i),
        ("normals", [n, p, p, f, f, f, n, p, p], n),
    ):
        call = getattr(lib, "rk_" + name)
        call.argtypes, call.restype = takes, gives
    return lib


def _find() -> Optional[ctypes.PyDLL]:
    spec = importlib.util.find_spec("disaster_recovery._route_kernels")
    if spec is None or not spec.origin:
        return None
    try:
        return load(spec.origin)
    except (OSError, AttributeError) as e:      # cut off, for another CPU, or without one of the functions
        warnings.warn(f"{spec.origin} is not usable: {e}", RuntimeWarning, stacklevel=2)
        return None


LIB = _find()


def _plain(a: Any, dtype: Any, *shape: int) -> bool:
    """Is it an array of that type and shape that lies in memory as C expects it?"""
    return (type(a) is np.ndarray and a.dtype == dtype and a.shape == shape and a.flags.c_contiguous
            and a.flags.aligned and a.size < 2**30)


def normals(p: np.ndarray, sensor: Tuple[float, float], most_spread: float, beside: int) -> Optional[Any]:
    """surface_normals() of p, float64."""
    lib, n = LIB, len(p)
    if lib is None or not _plain(p, np.float64, n, 2):
        return None
    q, pts, nor = p - p.mean(0), np.empty((n, 2)), np.empty((n, 2))
    found = lib.rk_normals(n, p.ctypes.data, q.ctypes.data, float(sensor[0]), float(sensor[1]), most_spread, beside,
                           pts.ctypes.data, nor.ctypes.data)
    return None if found == _REFUSED else (pts[:found].copy(), nor[:found].copy())


def paint(cells: int, flat: np.ndarray, every: np.ndarray, shifts: np.ndarray) -> Optional[np.ndarray]:
    """A table of so many cells: -1, and every[i] at flat[i] + each of the shifts, one after the other."""
    lib, n = LIB, len(flat)
    if (lib is None or not 0 < cells < 2**30 or not _plain(flat, np.int64, n) or not _plain(every, np.int64, n)
            or not _plain(shifts, np.int64, len(shifts))):
        return None
    table = np.full(cells, -1, dtype=np.int64)
    if lib.rk_paint(n, flat.ctypes.data, every.ctypes.data, cells, table.ctypes.data, len(shifts), shifts.ctypes.data):
        return None
    return table


class Pairs:
    """The points of a scan and their partners among some surfaces, for the steps of one match. It holds the arrays that
    C reads and writes, so it must not outlive a change of them: _lay_over() makes one for itself and drops it."""

    def __init__(self, lib: ctypes.PyDLL, pts: np.ndarray, nor: np.ndarray, weight: np.ndarray, ref: Any,
                 size: float) -> None:
        n, m, (rows, cols) = len(pts), len(ref.pts), (int(k) for k in ref.shape)
        self.box = np.empty(((m + 7) // 8, 4))
        self.reads = pts, nor, weight, ref.pts, ref.nor, ref.trust, self.box, ref.table
        self.e, self.w, self.count, self.J, self.Jw = (np.empty(shape) for shape in (n, n, n, (n, 3), (n, 3)))
        at = [a.ctypes.data for a in self.reads]
        self.known = (n, *at[:3], m, *at[3:7], rows, cols, at[7], float(ref.low[0]), float(ref.low[1]), size)
        self.out = tuple(a.ctypes.data for a in (self.e, self.w, self.count, self.J, self.Jw))
        self.lib = lib
        lib.rk_boxes(m, at[3], at[6])

    def step(self, x: np.ndarray, c: float, s: float, reach: float, kappa: float, exact: bool) -> Optional[Found]:
        """e, w, count, J and J * w of the points that have a partner from the pose x. Overwritten by the next step."""
        n = self.lib.rk_pairs(*self.known, x[0], x[1], c, s, reach, kappa, exact, *self.out)
        return None if n == _REFUSED else (self.e[:n], self.w[:n], self.count[:n], self.J[:n], self.Jw[:n])


def pairs(pts: np.ndarray, nor: np.ndarray, weight: np.ndarray, ref: Any, size: float) -> Optional[Pairs]:
    lib, n, m = LIB, len(pts), len(ref.pts)
    if (lib is None or not n or not m or min(ref.shape) < 1 or len(ref.table) != int(ref.shape[0]) * int(ref.shape[1])
            or not all(_plain(a, np.float64, *shape) for a, shape in (
                (pts, (n, 2)), (nor, (n, 2)), (weight, (n,)), (ref.pts, (m, 2)), (ref.nor, (m, 2)), (ref.trust, (m,))))
            or not _plain(ref.table, np.int64, len(ref.table))):
        return None
    return Pairs(lib, pts, nor, weight, ref, size)


def in_view(bearing: np.ndarray, rng: np.ndarray, towards: Sequence[float],
            away: Sequence[float]) -> Optional[List[bool]]:
    """For each anchor, so far away in that direction: do the beams within 0.06 rad of it reach at least that far?"""
    lib, n, anchors, dtype = LIB, len(bearing), len(towards), bearing.dtype
    single = dtype == np.float32
    directions, distances = np.array(towards, dtype=np.float64), np.array(away, dtype=np.float64)
    if (lib is None or not (single or dtype == np.float64) or not _plain(bearing, dtype, n) or not _plain(rng, dtype, n)
            or directions.shape != (anchors,) or distances.shape != (anchors,)):
        return None
    if single:      # NumPy turns these angles in float32
        turned = np.remainder(bearing - directions.astype(np.float32)[:, None] + np.pi, 2 * np.pi)
        cone = np.ascontiguousarray(np.abs(turned - np.pi) < 0.06)
        rng = rng.astype(np.float64)
    else:
        cone = np.empty((anchors, n), dtype=np.bool_)
        if lib.rk_cones(n, bearing.ctypes.data, anchors, directions.ctypes.data, cone.ctypes.data):
            return None
    view = np.empty(anchors, dtype=np.bool_)
    if lib.rk_in_view(
            n, rng.ctypes.data, anchors, cone.ctypes.data, distances.ctypes.data, single, view.ctypes.data):
        return None
    return [bool(k) for k in view]


def spots(middle: np.ndarray, shift: np.ndarray) -> Optional[np.ndarray]:
    """np.unique() of the pairs middle + (shift, shift): as one whole number each they sort in the same order."""
    if LIB is None or middle.max() > 10**8 or middle.min() < -10**8:
        return None
    low = middle.min(0) + shift[0]
    wide = int(middle[:, 1].max() + shift[-1] - low[1]) + 1
    first = (middle[:, 0] - low[0]) * wide + middle[:, 1] - low[1]
    number = np.unique(first[:, None, None] + shift[:, None] * wide + shift)
    return np.stack((number // wide, number % wide), axis=1) + low


def field(cell: np.ndarray, rows: int, cols: int) -> Optional[np.ndarray]:
    """A flat float32 map with 1 in these cells and 0.4 around them."""
    lib = LIB
    if (lib is None or not _plain(cell, np.int64, len(cell), 2) or not (0 < rows < 2**30 and 0 < cols < 2**30)
            or int(rows) * int(cols) >= 2**30):
        return None
    out = np.zeros(rows * cols, dtype=np.float32)
    return None if lib.rk_field(len(cell), cell.ctypes.data, rows, cols, out.ctypes.data) else out


def scores(known: np.ndarray, spot: np.ndarray, beam: np.ndarray) -> Optional[np.ndarray]:
    """known[spot + b].mean() for the beams b of every turn. NumPy adds in another order when its buffer is not the
    usual one."""
    lib, (turns, beams) = LIB, beam.shape
    if (lib is None or np.getbufsize() != 8192 or not _plain(known, np.float32, len(known))
            or not _plain(spot, np.int64, len(spot)) or not _plain(beam, np.int64, turns, beams)):
        return None
    out = np.empty((turns, len(spot)), dtype=np.float32)
    return None if lib.rk_score(len(known), known.ctypes.data, len(spot), spot.ctypes.data, turns, beams,
                                beam.ctypes.data, out.ctypes.data) else out
