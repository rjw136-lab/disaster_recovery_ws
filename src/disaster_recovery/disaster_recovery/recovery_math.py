"""Angle wrapping, quaternion yaw, motor deadzone compensation, the RL blend gate and the LaserScan range limits of
the recovery controller, and its two heaviest loops in C."""
import ctypes
import importlib.util
import math
import warnings
from array import array
from typing import Any, List, Optional, Sequence, Tuple, cast

import numpy as np


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]; NaN for a non-finite angle."""
    if -math.pi <= angle <= math.pi:
        return angle
    if not math.isfinite(angle):
        # The former while-loop never returned for +/-inf (N1).
        return math.nan
    # One wrap covers every call site (atan2 results, heading differences, scan angles) and keeps the
    # former loop's arithmetic bit for bit; larger angles reduce in O(1) instead of O(|angle|) steps.
    wrapped = angle - 2.0 * math.pi if angle > 0.0 else angle + 2.0 * math.pi
    if -math.pi <= wrapped <= math.pi:
        return wrapped
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_angles(angles: np.ndarray) -> np.ndarray:
    """normalize_angle for every element of a float64 array, with the same bits as calling it element by element.

    The single wrap is the same IEEE subtraction in numpy; the rare angle that needs atan2 still goes through
    math.atan2, because numpy's sin/cos/arctan2 may differ from libm in the last bit.
    """
    out = np.array(angles, dtype=np.float64)
    with np.errstate(invalid="ignore"):
        outside = np.flatnonzero(~((out >= -math.pi) & (out <= math.pi)))
        if outside.size == 0:
            return out
        vals = out[outside]
        finite = np.isfinite(vals)
        wrapped = np.where(vals > 0.0, vals - 2.0 * math.pi, vals + 2.0 * math.pi)
        one_wrap = finite & (wrapped >= -math.pi) & (wrapped <= math.pi)
    res = np.where(one_wrap, wrapped, math.nan)
    for j in np.flatnonzero(finite & ~one_wrap):
        res[j] = math.atan2(math.sin(vals[j]), math.cos(vals[j]))
    out[outside] = res
    return out


def apply_motor_deadzone(
    v_cmd: float,
    w_cmd: float,
    min_v: float = 0.0,
    min_w: float = 0.0,
    v_max: float = 0.20,
    w_max: float = 0.65,
    min_v_reverse: float = -0.10,
    suppress_v_boost: bool = False,
    suppress_w_boost: bool = False,
) -> tuple[float, float]:
    """
    Compensate OpenCR/Dynamixel stiction deadzone while keeping explicit zero holds untouched.
    When suppress_v_boost / suppress_w_boost is True (e.g., CBF decelerated that axis for safety),
    sub-threshold commands clamp to 0.0 instead of boosting upward across the safety barrier.
    """
    v_out = float(v_cmd)
    w_out = float(w_cmd)

    if not (math.isfinite(v_out) and math.isfinite(w_out)):
        return 0.0, 0.0

    if abs(v_out) <= 1e-4 and abs(w_out) <= 1e-4:
        return 0.0, 0.0

    if min_v > 0.0:
        if abs(v_out) <= 0.005:
            v_out = 0.0
        elif abs(v_out) < min_v:
            v_out = 0.0 if suppress_v_boost else math.copysign(min_v, v_out)

    if min_w > 0.0:
        if abs(w_out) <= 0.02:
            w_out = 0.0
        elif abs(w_out) < min_w:
            w_out = 0.0 if suppress_w_boost else math.copysign(min_w, w_out)

    v_out = max(float(min_v_reverse), min(float(v_max), v_out))
    w_out = max(-float(w_max), min(float(w_max), w_out))
    return v_out, w_out


def compute_rl_blend_weight(
    front_min: float,
    side_clearance: float,
    used_tight_pass: bool,
    max_alpha: float = 0.70,
    min_side: Optional[float] = None,
    has_nearby_semantic: bool = False,
    semantic_proximity: Optional[float] = None,
    valve_deadband: float = 0.0,
    prev_alpha: float = 0.0,
) -> float:
    """Gate RL blend weight to 0 in narrow pinches/doorways while smoothly ramping authority near semantic hazards.

    `valve_deadband` shifts the zero-gates by +/-deadband depending on whether the
    blend valve was previously open (hysteresis against threshold chattering).
    """
    if semantic_proximity is None:
        sem_prox = 1.0 if has_nearby_semantic else 0.0
    else:
        sem_prox = max(0.0, min(1.0, float(semantic_proximity)))
    boost_cap = max(max_alpha, 0.82)
    eff_max_alpha = max_alpha + (boost_cap - max_alpha) * sem_prox
    off = float(valve_deadband) if prev_alpha <= 1e-6 else -float(valve_deadband)
    if used_tight_pass or front_min < 0.28 + off or side_clearance < 0.62 + off:
        return 0.0
    if min_side is not None and min_side < 0.19 + off:
        return 0.0
    front_gate = min(1.0, max(0.0, (front_min - 0.28) / (0.45 - 0.28)))
    side_gate = min(1.0, max(0.0, (side_clearance - 0.62) / (0.85 - 0.62)))
    alpha = float(eff_max_alpha * min(front_gate, side_gate))
    if min_side is not None and min_side < 0.32:
        alpha *= max(0.0, (min_side - 0.19) / (0.32 - 0.19))
    return float(alpha)


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract Euler yaw angle from quaternion; return NaN if any component is non-finite (#58)."""
    if not (math.isfinite(qx) and math.isfinite(qy) and math.isfinite(qz) and math.isfinite(qw)):
        return math.nan
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def scan_range_limits(msg: Any) -> Optional[Tuple[float, float]]:
    """(range_min, range_max) of a LaserScan, or None when the message carries no usable limits.

    Usable means finite with 0 <= range_min < range_max. A message that leaves them unset (0.0, 0.0), non-finite or
    reversed has no range to apply: discarding its returns against such limits would discard all of them (#57).
    """
    r_min = float(getattr(msg, "range_min", math.nan))
    r_max = float(getattr(msg, "range_max", math.nan))
    if math.isfinite(r_min) and math.isfinite(r_max) and 0.0 <= r_min < r_max:
        return r_min, r_max
    return None


def scan_angles_finite_f32(
    n_rays: int, angle_min: float, angle_increment: Optional[float]
) -> bool:
    """True iff float32 ray bearings angle_min + arange(n_rays, float32) * float32(inc) stay finite and, with
    two or more rays, float32(inc) is non-zero: a zero increment puts every ray on angle_min (#58, #63)."""
    a_min = float(angle_min)
    if not math.isfinite(a_min):
        return False
    with np.errstate(over="ignore", invalid="ignore"):
        a_min_f32 = np.float32(a_min)
        if not np.isfinite(a_min_f32):
            return False
        if angle_increment is None:
            return n_rays > 0
        inc = float(angle_increment)
        if not math.isfinite(inc):
            return False
        if n_rays <= 0:
            return True
        inc_f32 = np.float32(inc)
        if not np.isfinite(inc_f32):
            return False
        if n_rays > 1 and inc_f32 == 0.0:
            return False
        last = a_min_f32 + np.float32(n_rays - 1) * inc_f32
        return bool(np.isfinite(last))


def load_fast_paths(path: str) -> ctypes.CDLL:
    """
    Open fast_paths.c compiled: the A* search and the nearest-point search, bit for bit as in Python (#117).

    colcon builds it as disaster_recovery._fast_paths (setup.py). Without it, for example when the sources run without
    a build, or if the file is broken, FAST_PATHS is None and the callers use their Python versions: same results, but
    on the Raspberry Pi a full search then takes far longer than a control tick. It sits in this module because
    local_grid_planner may import no other one for it (test_s2_api.py).
    """
    lib = ctypes.CDLL(path)
    ptr, i32, i64, f64 = ctypes.c_void_p, ctypes.c_int32, ctypes.c_int64, ctypes.c_double
    lib.fp_astar.argtypes = [ctypes.c_char_p, ptr, i32, i32, i32, i32, i64, f64, f64, ptr, ptr, ptr]
    lib.fp_astar.restype = i64
    lib.fp_nearest.argtypes = [ptr, ptr, i64, ptr, ptr, i64, ptr, ptr]
    lib.fp_nearest.restype = None
    return lib


def _find_fast_paths() -> Optional[ctypes.CDLL]:
    spec = importlib.util.find_spec("disaster_recovery._fast_paths")
    if spec is None or not spec.origin:
        return None
    try:
        return load_fast_paths(spec.origin)
    except (OSError, AttributeError) as e:      # cut off, for another CPU, or without the two functions
        warnings.warn(f"{spec.origin} is not usable: {e}", RuntimeWarning, stacklevel=2)
        return None


FAST_PATHS = _find_fast_paths()


def fast_astar(
    lib: ctypes.CDLL, hard: Sequence[int], soft: Sequence[float], shape: Tuple[int, int], start: Tuple[int, int],
    goal: Tuple[int, int], max_expansions: int, deadline: Optional[float], weight: float,
) -> Tuple[Optional[List[Tuple[int, int]]], float, int]:
    """(path, cost, expansions). hard and soft are flat, row by row; start and goal lie inside, goal is not hard."""
    n_x, n_y = shape
    hard_bytes: bytes = hard if isinstance(hard, bytes) else bytes(bytearray(hard))
    costs = cast("array[float]", soft) if isinstance(soft, array) and soft.typecode == "d" else array("d", soft)
    if not all(0 <= i < n_x and 0 <= j < n_y for i, j in (start, goal)):
        raise ValueError(f"start {start} or goal {goal} outside a grid of {n_x} x {n_y}")
    if not len(hard_bytes) == len(costs) == n_x * n_y:
        raise ValueError(f"maps of {len(hard_bytes)} and {len(costs)} cells for a grid of {n_x} x {n_y}")
    cells = (ctypes.c_int32 * (n_x * n_y))()
    length, cost = ctypes.c_int32(), ctypes.c_double()
    expansions = lib.fp_astar(
        hard_bytes, costs.buffer_info()[0], n_x, n_y, start[0] * n_y + start[1], goal[0] * n_y + goal[1],
        max_expansions, float("inf") if deadline is None else deadline, weight,
        cells, ctypes.byref(length), ctypes.byref(cost),
    )
    if expansions < 0:
        raise MemoryError("A* search")
    path = [(c // n_y, c % n_y) for c in reversed(cells[:length.value])]
    return path or None, cost.value, expansions


def fast_nearest(
    lib: ctypes.CDLL, qx: np.ndarray, qy: np.ndarray, ref_x: np.ndarray, ref_y: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """Index of the nearest reference point of each query point (finite coordinates), and its distance (m)."""
    qx, qy, ref_x, ref_y = (np.ascontiguousarray(a, dtype=np.float64) for a in (qx, qy, ref_x, ref_y))
    if not (qx.shape == qy.shape == (len(qx),) and ref_x.shape == ref_y.shape == (len(ref_x),) and len(ref_x)):
        raise ValueError("point coordinates must be 1-D, of equal length, with at least one reference point")
    index, distance = np.empty(len(qx), dtype=np.int64), np.empty(len(qx))
    lib.fp_nearest(
        qx.ctypes.data, qy.ctypes.data, len(qx), ref_x.ctypes.data, ref_y.ctypes.data, len(ref_x),
        index.ctypes.data, distance.ctypes.data,
    )
    return index, distance
