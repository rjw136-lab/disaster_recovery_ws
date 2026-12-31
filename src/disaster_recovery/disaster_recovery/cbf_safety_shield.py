#!/usr/bin/env python3
"""
Stage 2 (Phase 4-D): Front/Rear 2-Circle Covering Soft-CBF-QP Safety Shield
with Pure-NumPy 2x2 PDAS (Semismooth Newton) + Armijo 1D Line Search.

Design constraints & mathematical specification:
  - Pure Python + NumPy ONLY (no rclpy, cvxpy, osqp, scipy, or torch).
  - Exact model.sdf TurtleBot3 Burger 2-Circle Covering:
      l_f = +0.020 m, l_r = 0.060 m (s_r = -0.060 m), r_circle = 0.098 m
      Static LiDAR point: r_o = 0.015 m, m_pad = 0.020 m => R_safe,static = 0.133 m
      (2 * R_safe,static = 0.266 m < 0.280 m narrow doorway).
  - Static TF base_scan -> base_footprint (model.sdf L174/L406: x_b = x_s - 0.032, y_b = y_s).
  - Spatial 0.10 m voxel downsampling keeping the nearest 16 distinct voxels to the 2-Circle
    within 1.20 m (replaces coarse 8-sector compression).
  - Rate-invariant continuous decay rates satisfying strict conservatism order:
      gamma_dyn = 3.0 < gamma_static = 6.0 <= gamma_gas = 8.0 [s^-1],
      alpha_i(dt) = 1 - exp(-gamma_i * dt).
  - Explicit inter-step nonholonomic curvature & obstacle acceleration margin:
      eps_inter,m = ||p_k - p_{o,i}|| * (|v_max * w_max| + |s_k| * w_max^2 + |a_{o,max,i}|) * dt,
      eps_dt_slip,m = 2 * ||p_k - p_{o,i}|| * dv_slip + eps_inter,m.
  - Asymmetric Q = diag(w_v, w_w) weighting (default w_v=1.0, w_w=0.05 => 20:1 >= 10:1)
    to compensate the 50:1 front-circle (l_f = 0.020 m) steering-authority imbalance.
  - Onboard MQ-2 Ch2 inside (h < 0) LIFO safe-waypoint escape exception branch:
    temporarily deactivates singular circular repulsion for violated Ch2 zone(s) and
    overrides nominal control monotonically toward the newest uncontaminated LIFO waypoint
    while keeping all LiDAR, Ch1, and dynamic CBF constraints active.
  - Analytic slack elimination delta_m*(u) = max(0, a_m^T u - b_m) solved via reduced-space
    2x2 Primal-Dual Active Set (Semismooth Newton) + Armijo 1D line search on box U.
  - Parameterized v_min (e.g. -0.10 vs 0.0 m/s) with built-in velocity sign-reversal
    (chattering) and intervention telemetry.
"""

from dataclasses import dataclass
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union, cast

import numpy as np

# Measured TurtleBot3 Burger geometry from src/disaster_recovery/models/turtlebot3_burger/model.sdf
DEFAULT_L_F = 0.020
DEFAULT_L_R = 0.060
DEFAULT_R_CIRCLE = 0.098
DEFAULT_STATIC_PT_RADIUS = 0.015
DEFAULT_STATIC_MARGIN = 0.020
DEFAULT_R_SAFE_STATIC = DEFAULT_R_CIRCLE + DEFAULT_STATIC_PT_RADIUS + DEFAULT_STATIC_MARGIN  # 0.133 m

DEFAULT_LIDAR_OFFSET_X = -0.032  # base_scan -> base_footprint x shift (model.sdf L174, L406)
DEFAULT_LIDAR_OFFSET_Y = 0.0

Pose2D = Tuple[float, float, float]

DEFAULT_GAMMA_DYNAMIC = 3.0
DEFAULT_GAMMA_STATIC = 6.0
DEFAULT_GAMMA_GAS = 8.0

DEFAULT_P_DELTA_DYNAMIC = 5000.0
DEFAULT_P_DELTA_STATIC = 2000.0
DEFAULT_P_DELTA_GAS = 400.0

# Asymmetric Q = diag(w_v, w_w) with 20:1 ratio (>= 10:1) to counter l_f = 0.020 m 50:1 leverage gap
DEFAULT_W_V = 1.0
DEFAULT_W_W = 0.05

DEFAULT_SLIP_MARGIN_MPS = 0.005
DEFAULT_A_O_MAX_DYNAMIC = 0.40
DEFAULT_DYNAMIC_MAX_SPEED_MPS = 1.0

DEFAULT_LIDAR_VOXEL_M = 0.10
DEFAULT_LIDAR_MAX_POINTS = 16
DEFAULT_LIDAR_MIN_RANGE_M = 0.12
DEFAULT_LIDAR_MAX_RANGE_M = 1.20

# The MQ-2 escape nominal has no bearing toward a target this close to the robot and returns (0, 0); the target
# selection must therefore never pick one (#50 review 2).
_MQ2_TARGET_DEADBAND_M = 1e-4


def _wrap_angle(angle: float) -> float:
    # O(1) and bounded: the former while-loop never returned for +/-inf and took O(|angle|) steps.
    a = float(angle)
    if -math.pi <= a <= math.pi:
        return a
    if not math.isfinite(a):
        return math.nan
    # One wrap keeps the former loop's a -/+ 2*pi arithmetic bit for bit; larger angles use atan2.
    wrapped = a - 2.0 * math.pi if a > 0.0 else a + 2.0 * math.pi
    if -math.pi <= wrapped <= math.pi:
        return wrapped
    # sin/cos reduce with exact pi; remainder by float(2*pi) drifts for huge |a|.
    return math.atan2(math.sin(a), math.cos(a))


def compute_alpha(gamma: float, dt: float) -> float:
    """Rate-invariant discrete CBF decay factor alpha(dt) = 1 - exp(-gamma * dt)."""
    g = max(0.0, float(gamma))
    dt_c = max(1e-6, float(dt))
    return 1.0 - math.exp(-g * dt_c)


def max_eigenvalue_2x2(cov_2x2: np.ndarray) -> float:
    """Closed-form largest eigenvalue of a symmetric 2x2 covariance matrix (inf if any entry is non-finite)."""
    a = float(cov_2x2[0, 0])
    b = 0.5 * (float(cov_2x2[0, 1]) + float(cov_2x2[1, 0]))
    c = float(cov_2x2[1, 1])
    if not (math.isfinite(a) and math.isfinite(b) and math.isfinite(c)):
        # Unknown uncertainty must not read as zero (max(0.0, nan) == 0.0); callers saturate their padding.
        return math.inf
    disc = math.sqrt(max(0.0, (a - c) * (a - c) + 4.0 * b * b))
    return max(0.0, 0.5 * (a + c + disc))


def _scan_angles_finite(n_rays: int, angle_min: float, angle_increment: Optional[float]) -> bool:
    """True iff angle_min + k * inc stays finite for every ray k in [0, n_rays) (#58)."""
    a_min = float(angle_min)
    if not math.isfinite(a_min):
        return False
    if angle_increment is not None:
        inc_raw = float(angle_increment)
        if not math.isfinite(inc_raw):
            return False
        inc = inc_raw if inc_raw != 0.0 else (2.0 * math.pi / float(max(1, n_rays)))
    else:
        inc = 2.0 * math.pi / float(max(1, n_rays))
    if n_rays > 1:
        span = float(n_rays - 1) * inc
        if not (math.isfinite(span) and math.isfinite(a_min + span)):
            return False
    return True


def _set_anew(was: Sequence[float], now: Sequence[float]) -> bool:
    """Whether the odometry began anew between two poses: no robot gets that far in a tick, or in the age of a scan."""
    return math.hypot(was[0] - now[0], was[1] - now[1]) > 0.12 or abs(_wrap_angle(float(was[2]) - float(now[2]))) > 0.35


def transform_scan_to_base_footprint(
    scan_ranges: Optional[Union[Sequence[float], np.ndarray]] = None,
    angle_min: float = 0.0,
    angle_increment: Optional[float] = None,
    scan_pts_sensor: Optional[np.ndarray] = None,
    lidar_offset_x: float = DEFAULT_LIDAR_OFFSET_X,
    lidar_offset_y: float = DEFAULT_LIDAR_OFFSET_Y,
    min_range: float = DEFAULT_LIDAR_MIN_RANGE_M,
    max_range: float = DEFAULT_LIDAR_MAX_RANGE_M,
    cos_lut: Optional[np.ndarray] = None,
    sin_lut: Optional[np.ndarray] = None,
    origins: Optional[Tuple[np.ndarray, np.ndarray]] = None,
) -> np.ndarray:
    """
    Transform 2D LiDAR observations from `base_scan` frame into `base_footprint` axle frame
    via static TF (x_b = x_s + lidar_offset_x, y_b = y_s + lidar_offset_y; default x_s - 0.032).
    origins: where every beam of scan_ranges starts, instead of that offset; the tables then hold the directions of
    the beams in the axle frame.

    Returns float64 array of shape (K, 2) containing valid points within [min_range, max_range].
    """
    if scan_pts_sensor is not None:
        pts = np.asarray(scan_pts_sensor, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
            return np.empty((0, 2), dtype=np.float64)
        xs = pts[:, 0]
        ys = pts[:, 1]
        r_min_f = float(min_range)
        r_max_f = float(max_range)
        finite = np.isfinite(xs) & np.isfinite(ys)
        in_box = finite & (np.abs(xs) <= r_max_f) & (np.abs(ys) <= r_max_f)
        if not np.any(in_box):
            return np.empty((0, 2), dtype=np.float64)
        r2 = np.full(xs.shape, np.inf, dtype=np.float64)
        r2[in_box] = xs[in_box] * xs[in_box] + ys[in_box] * ys[in_box]
        valid = in_box & (r2 > 1e-12) & (r2 <= r_max_f * r_max_f)
        if not np.any(valid):
            return np.empty((0, 2), dtype=np.float64)
        xv = xs[valid]
        yv = ys[valid]
        r2v = r2[valid]
        ultra = r2v < (r_min_f * r_min_f)
        if np.any(ultra):
            scale = r_min_f / np.sqrt(r2v[ultra])
            xv = xv.copy()
            yv = yv.copy()
            xv[ultra] *= scale
            yv[ultra] *= scale
        out = np.empty((xv.shape[0], 2), dtype=np.float64)
        out[:, 0] = xv + float(lidar_offset_x)
        out[:, 1] = yv + float(lidar_offset_y)
        return out

    if scan_ranges is None:
        return np.empty((0, 2), dtype=np.float64)
    r = np.asarray(scan_ranges, dtype=np.float64)
    n = r.shape[0]
    if n == 0:
        return np.empty((0, 2), dtype=np.float64)

    r_min_f = float(min_range)
    r_max_f = float(max_range)
    valid = np.isfinite(r) & (r > 0.0) & (r <= r_max_f)
    if not np.any(valid):
        return np.empty((0, 2), dtype=np.float64)

    if cos_lut is not None and sin_lut is not None and cos_lut.shape[0] == n:
        c_arr = cos_lut[valid]
        s_arr = sin_lut[valid]
    else:
        if not _scan_angles_finite(n, angle_min, angle_increment):
            return np.empty((0, 2), dtype=np.float64)
        inc = (float(angle_increment)
               if (angle_increment is not None and angle_increment != 0.0) else (2.0 * math.pi / float(n)))
        idx = np.flatnonzero(valid)
        angs = float(angle_min) + idx.astype(np.float64) * inc
        c_arr = np.cos(angs)
        s_arr = np.sin(angs)

    rv = np.maximum(r[valid], r_min_f)
    x0, y0 = (float(lidar_offset_x), float(lidar_offset_y)) if origins is None else (q[valid] for q in origins)
    out = np.empty((rv.shape[0], 2), dtype=np.float64)
    out[:, 0] = rv * c_arr + x0
    out[:, 1] = rv * s_arr + y0
    return out


def voxel_downsample_nearest_2circle(
    pts_body: np.ndarray,
    l_f: float = DEFAULT_L_F,
    l_r: float = DEFAULT_L_R,
    voxel_size: float = DEFAULT_LIDAR_VOXEL_M,
    max_points: int = DEFAULT_LIDAR_MAX_POINTS,
    max_dist_m: float = DEFAULT_LIDAR_MAX_RANGE_M,
) -> np.ndarray:
    """
    Apply spatial voxel downsampling (default 0.10 m) in `base_footprint` coordinates
    and retain up to `max_points` (default 16) nearest distinct voxel representatives
    measured against the Front/Rear 2-Circle pair (p_f = (+l_f, 0), p_r = (-l_r, 0)).

    Within each voxel, the strictly closest point to the 2-Circle is retained so narrow
    doorway jambs and multiple pillars inside the same 45-deg sector are never dropped.
    """
    if pts_body is None or pts_body.shape[0] == 0 or max_points <= 0:
        return np.empty((0, 2), dtype=np.float64)

    xb = pts_body[:, 0]
    yb = pts_body[:, 1]
    yy = yb * yb
    dx_f = xb - float(l_f)
    dx_r = xb + float(l_r)
    d2_min = np.minimum(dx_f * dx_f + yy, dx_r * dx_r + yy)

    max_d2 = float(max_dist_m) * float(max_dist_m)
    in_rad = d2_min <= max_d2
    n_in = int(np.count_nonzero(in_rad))
    if n_in == 0:
        return np.empty((0, 2), dtype=np.float64)

    if n_in < pts_body.shape[0]:
        xb_u = xb[in_rad]
        yb_u = yb[in_rad]
        d2_use = d2_min[in_rad]
    else:
        xb_u = xb
        yb_u = yb
        d2_use = d2_min

    inv_vox = 1.0 / max(1e-4, float(voxel_size))
    order = np.argsort(d2_use)
    vx = np.floor(xb_u * inv_vox).astype(np.int64)
    vy = np.floor(yb_u * inv_vox).astype(np.int64)
    keys = (vx << 32) | (vy & np.int64(0xFFFFFFFF))

    selected_idx: List[int] = []
    seen = set()
    n_tot = order.shape[0]
    chunk = min(n_tot, max(48, max_points * 4))
    start = 0
    while start < n_tot and len(selected_idx) < max_points:
        end = min(n_tot, start + chunk)
        ord_slice = order[start:end]
        for raw_i, k in zip(ord_slice.tolist(), keys[ord_slice].tolist()):
            if k not in seen:
                seen.add(k)
                selected_idx.append(raw_i)
                if len(selected_idx) >= max_points:
                    break
        start = end
        chunk = n_tot - start

    if not selected_idx:
        return np.empty((0, 2), dtype=np.float64)
    out = np.empty((len(selected_idx), 2), dtype=np.float64)
    out[:, 0] = xb_u[selected_idx]
    out[:, 1] = yb_u[selected_idx]
    return out


def compute_kkt_residual(
    u: np.ndarray,
    u_nom: np.ndarray,
    A: np.ndarray,
    b: np.ndarray,
    p_delta: np.ndarray,
    w_v: float,
    w_w: float,
    u_lo: np.ndarray,
    u_hi: np.ndarray,
) -> float:
    """
    Compute exact projected-tangent-cone KKT stationarity residual ||proj_{T_U(u)}(-grad Phi(u))||_2
    for the slack-eliminated piecewise-quadratic Soft-CBF-QP on box U = [u_lo, u_hi].
    """
    u0 = float(u[0])
    u1 = float(u[1])
    g0 = float(w_v) * (u0 - float(u_nom[0]))
    g1 = float(w_w) * (u1 - float(u_nom[1]))

    if A.shape[0] > 0:
        a0 = A[:, 0]
        a1 = A[:, 1]
        viol = a0 * u0 + a1 * u1 - b
        act = viol > 0.0
        if np.any(act):
            pw = p_delta[act] * viol[act]
            g0 += float(np.dot(pw, a0[act]))
            g1 += float(np.dot(pw, a1[act]))

    if not (math.isfinite(g0) and math.isfinite(g1)):
        # At a box face max(0.0, nan) == 0.0 would report a NaN gradient as an exact KKT point.
        return math.inf

    lo0, lo1 = float(u_lo[0]), float(u_lo[1])
    hi0, hi1 = float(u_hi[0]), float(u_hi[1])
    if not (
        math.isfinite(lo0)
        and math.isfinite(lo1)
        and math.isfinite(hi0)
        and math.isfinite(hi1)
        and lo0 <= hi0
        and lo1 <= hi1
    ):
        return math.inf

    if hi0 - lo0 <= 1e-12:
        rg0 = 0.0
    elif u0 <= lo0 + 1e-12:
        rg0 = max(0.0, -g0)
    elif u0 >= hi0 - 1e-12:
        rg0 = max(0.0, g0)
    else:
        rg0 = abs(g0)

    if hi1 - lo1 <= 1e-12:
        rg1 = 0.0
    elif u1 <= lo1 + 1e-12:
        rg1 = max(0.0, -g1)
    elif u1 >= hi1 - 1e-12:
        rg1 = max(0.0, g1)
    else:
        rg1 = abs(g1)

    return math.hypot(rg0, rg1)


def solve_soft_cbf_qp_pdas(
    u_nom: np.ndarray,
    A: np.ndarray,
    b: np.ndarray,
    p_delta: np.ndarray,
    w_v: float,
    w_w: float,
    u_lo: np.ndarray,
    u_hi: np.ndarray,
    max_iters: int = 25,
    kkt_tol: float = 1e-9,
) -> Tuple[np.ndarray, int, float, float, float, int]:
    """
    Pure-NumPy 2x2 Primal-Dual Active Set (Semismooth Newton) + Armijo 1D Line Search
    solving the exact slack-eliminated Soft-CBF-QP:

        min_{u in [u_lo, u_hi]}  0.5 * (u - u_nom)^T Q (u - u_nom)
                               + 0.5 * sum_m p_m * max(0, a_m^T u - b_m)^2

    where delta_m*(u) = max(0, a_m^T u - b_m) and Q = diag(w_v, w_w) > 0.
    A, b and p_delta must be finite (build_constraints guarantees this for finite inputs).
    A non-finite u_nom has no solution: the stop-side point of the box is returned with
    kkt_residual = inf.

    Returns:
        (u_opt, iters, kkt_residual, max_slack, sum_slack_sq, num_active)
    """
    wv = float(w_v)
    ww = float(w_w)
    if np.shape(u_lo) != (2,) or np.shape(u_hi) != (2,):
        return np.zeros(2, dtype=np.float64), 0, math.inf, 0.0, 0.0, 0
    lo0, lo1 = float(u_lo[0]), float(u_lo[1])
    hi0, hi1 = float(u_hi[0]), float(u_hi[1])

    if not (
        math.isfinite(lo0)
        and math.isfinite(lo1)
        and math.isfinite(hi0)
        and math.isfinite(hi1)
        and lo0 <= hi0
        and lo1 <= hi1
    ):
        return np.zeros(2, dtype=np.float64), 0, math.inf, 0.0, 0.0, 0

    def safe_stop():
        return np.array([min(hi0, max(lo0, 0.0)), min(hi1, max(lo1, 0.0))])

    m = b.size
    if np.shape(u_nom) != (2,) or A.shape != (m, 2) or b.shape != (m,) or p_delta.shape != (m,):
        return safe_stop(), 0, math.inf, 0.0, 0.0, 0

    un0, un1 = float(u_nom[0]), float(u_nom[1])
    if not (
        math.isfinite(un0)
        and math.isfinite(un1)
        and math.isfinite(wv)
        and math.isfinite(ww)
        and wv > 0.0
        and ww > 0.0
    ):
        # Box projection would silently map NaN to a box corner (max(lo, nan) == lo, i.e. full reverse).
        return safe_stop(), 0, math.inf, 0.0, 0.0, 0

    # Project nominal command onto box U
    u0 = min(hi0, max(lo0, un0))
    u1 = min(hi1, max(lo1, un1))

    if m == 0:
        return np.array([u0, u1], dtype=np.float64), 0, 0.0, 0.0, 0.0, 0

    # Zero-overhead scalar PDAS + Armijo 1D line search for typical small constraint sets (m <= 128)
    a0l = A[:, 0].tolist()
    a1l = A[:, 1].tolist()
    bl = b.tolist()
    pl = p_delta.tolist()

    act_idx = []
    for i, (av, aw, bound, penalty) in enumerate(zip(a0l, a1l, bl, pl)):
        if not (math.isfinite(av) and math.isfinite(aw) and math.isfinite(bound) and 0.0 <= penalty < math.inf):
            return safe_stop(), 0, math.inf, 0.0, 0.0, 0
        lhs = av * u0 + aw * u1
        if not math.isfinite(lhs):
            return safe_stop(), 0, math.inf, 0.0, 0.0, 0
        if lhs > bound:
            act_idx.append(i)
    if not act_idx:
        # Fast path: clipped nominal command satisfies all CBF inequalities (0 iterations, slack == 0)
        return np.array([u0, u1], dtype=np.float64), 0, 0.0, 0.0, 0.0, 0

    def _eval_obj_only(x0: float, x1: float) -> float:
        dv0 = x0 - un0
        dv1 = x1 - un1
        val = 0.5 * (wv * dv0 * dv0 + ww * dv1 * dv1)
        for i in range(m):
            v_i = a0l[i] * x0 + a1l[i] * x1 - bl[i]
            if v_i > 0.0:
                val += 0.5 * pl[i] * v_i * v_i
        return val

    iters_done = 0
    kkt_res = math.inf

    for it in range(max_iters):
        dv0 = u0 - un0
        dv1 = u1 - un1
        phi = 0.5 * (wv * dv0 * dv0 + ww * dv1 * dv1)
        g0 = wv * dv0
        g1 = ww * dv1
        h00 = wv
        h01 = 0.0
        h11 = ww

        for i in act_idx:
            ai0 = a0l[i]
            ai1 = a1l[i]
            pi = pl[i]
            vi = ai0 * u0 + ai1 * u1 - bl[i]
            pv = pi * vi
            phi += 0.5 * pv * vi
            g0 += pv * ai0
            g1 += pv * ai1
            pa0 = pi * ai0
            h00 += pa0 * ai0
            h01 += pa0 * ai1
            h11 += pi * ai1 * ai1

        if not (
            math.isfinite(phi)
            and math.isfinite(g0)
            and math.isfinite(g1)
            and math.isfinite(h00)
            and math.isfinite(h01)
            and math.isfinite(h11)
        ):
            return safe_stop(), iters_done, math.inf, 0.0, 0.0, len(act_idx)

        # Exact projected-tangent-cone KKT stationarity residual (consistent 1e-12 tolerance & degenerate box)
        fixed0 = (hi0 - lo0) <= 1e-12
        fixed1 = (hi1 - lo1) <= 1e-12

        if fixed0:
            rg0 = 0.0
        elif u0 <= lo0 + 1e-12:
            rg0 = max(0.0, -g0)
        elif u0 >= hi0 - 1e-12:
            rg0 = max(0.0, g0)
        else:
            rg0 = abs(g0)

        if fixed1:
            rg1 = 0.0
        elif u1 <= lo1 + 1e-12:
            rg1 = max(0.0, -g1)
        elif u1 >= hi1 - 1e-12:
            rg1 = max(0.0, g1)
        else:
            rg1 = abs(g1)

        kkt_res = math.hypot(rg0, rg1)
        if kkt_res <= kkt_tol:
            break

        # Reduced-space box active set (binding box coordinates)
        bind0 = fixed0 or (u0 <= lo0 + 1e-12 and g0 > 0.0) or (u0 >= hi0 - 1e-12 and g0 < 0.0)
        bind1 = fixed1 or (u1 <= lo1 + 1e-12 and g1 > 0.0) or (u1 >= hi1 - 1e-12 and g1 < 0.0)

        if bind0 and bind1:
            break
        elif bind0:
            du0 = 0.0
            du1 = -g1 / h11
        elif bind1:
            du0 = -g0 / h00
            du1 = 0.0
        else:
            # Closed-form 2x2 Cramer's rule inverse of SPD generalized Hessian H_A
            det = h00 * h11 - h01 * h01
            if det > 1e-18 * (h00 * h11):
                inv_det = 1.0 / det
                du0 = -(h11 * g0 - h01 * g1) * inv_det
                du1 = -(-h01 * g0 + h00 * g1) * inv_det
            else:
                du0 = -g0 / h00
                du1 = -g1 / h11

        # Compute exact first box-boundary hit step alpha_box in (0, 1) if full step exits U
        alpha_box = 1.0
        if du0 > 1e-15 and u0 + du0 > hi0:
            alpha_box = min(alpha_box, (hi0 - u0) / du0)
        elif du0 < -1e-15 and u0 + du0 < lo0:
            alpha_box = min(alpha_box, (lo0 - u0) / du0)
        if du1 > 1e-15 and u1 + du1 > hi1:
            alpha_box = min(alpha_box, (hi1 - u1) / du1)
        elif du1 < -1e-15 and u1 + du1 < lo1:
            alpha_box = min(alpha_box, (lo1 - u1) / du1)

        # Projected Armijo 1D line search: try full Newton step (1.0), exact box face hit, then halve
        c1 = 1e-4
        accepted = False
        best_u0 = u0
        best_u1 = u1
        best_phi = phi

        # Test alpha = 1.0 first (common case: 1-step exact convergence!)
        c0 = min(hi0, max(lo0, u0 + du0))
        c1_u = min(hi1, max(lo1, u1 + du1))
        slope = g0 * (c0 - u0) + g1 * (c1_u - u1)
        if slope < 0.0:
            phi_c = _eval_obj_only(c0, c1_u)
            if phi_c < best_phi:
                best_phi = phi_c
                best_u0 = c0
                best_u1 = c1_u
            if phi_c <= phi + c1 * slope:
                u0, u1 = c0, c1_u
                accepted = True

        if not accepted and 1e-12 < alpha_box < 1.0 - 1e-12:
            c0 = min(hi0, max(lo0, u0 + alpha_box * du0))
            c1_u = min(hi1, max(lo1, u1 + alpha_box * du1))
            slope = g0 * (c0 - u0) + g1 * (c1_u - u1)
            if slope < 0.0:
                phi_c = _eval_obj_only(c0, c1_u)
                if phi_c < best_phi:
                    best_phi = phi_c
                    best_u0 = c0
                    best_u1 = c1_u
                if phi_c <= phi + c1 * slope:
                    u0, u1 = c0, c1_u
                    accepted = True

        if not accepted:
            alpha = 0.5 * (alpha_box if (1e-12 < alpha_box < 1.0) else 1.0)
            for _ in range(32):
                c0 = min(hi0, max(lo0, u0 + alpha * du0))
                c1_u = min(hi1, max(lo1, u1 + alpha * du1))
                slope = g0 * (c0 - u0) + g1 * (c1_u - u1)
                if slope < 0.0:
                    phi_c = _eval_obj_only(c0, c1_u)
                    if phi_c < best_phi:
                        best_phi = phi_c
                        best_u0 = c0
                        best_u1 = c1_u
                    if phi_c <= phi + c1 * slope or (phi_c < phi and abs(slope) < 1e-14):
                        u0, u1 = c0, c1_u
                        accepted = True
                        break
                alpha *= 0.5
                if alpha < 1e-14:
                    break

        if not accepted:
            if best_phi < phi:
                u0, u1 = best_u0, best_u1
            else:
                break

        iters_done = it + 1
        act_idx = [i for i in range(m) if a0l[i] * u0 + a1l[i] * u1 > bl[i]]

    # Final KKT & slack diagnostics
    g0 = wv * (u0 - un0)
    g1 = ww * (u1 - un1)
    max_slack = 0.0
    sum_slack_sq = 0.0
    num_active = len(act_idx)
    for i in act_idx:
        vi = a0l[i] * u0 + a1l[i] * u1 - bl[i]
        if vi > max_slack:
            max_slack = vi
        sum_slack_sq += vi * vi
        pv = pl[i] * vi
        g0 += pv * a0l[i]
        g1 += pv * a1l[i]

    if not (math.isfinite(g0) and math.isfinite(g1)):
        return safe_stop(), iters_done, math.inf, max_slack, sum_slack_sq, num_active

    if (hi0 - lo0) <= 1e-12:
        rg0 = 0.0
    elif u0 <= lo0 + 1e-12:
        rg0 = max(0.0, -g0)
    elif u0 >= hi0 - 1e-12:
        rg0 = max(0.0, g0)
    else:
        rg0 = abs(g0)

    if (hi1 - lo1) <= 1e-12:
        rg1 = 0.0
    elif u1 <= lo1 + 1e-12:
        rg1 = max(0.0, -g1)
    elif u1 >= hi1 - 1e-12:
        rg1 = max(0.0, g1)
    else:
        rg1 = abs(g1)

    kkt_res = math.hypot(rg0, rg1)
    return np.array([u0, u1], dtype=np.float64), iters_done, kkt_res, max_slack, sum_slack_sq, num_active


@dataclass
class CBFResult:
    """Output and diagnostic telemetry from one Soft-CBF-QP filter step."""

    v: float
    w: float
    v_nom: float
    w_nom: float
    intervened: bool
    intervention_norm: float
    num_constraints: int
    num_active_constraints: int
    max_slack: float
    sum_slack_sq: float
    min_h_static: float
    min_h_dynamic: float
    min_h_gas: float
    pdas_iters: int
    kkt_residual: float
    mq2_escape_active: bool
    mq2_escape_target: Optional[Tuple[float, float]]
    solve_time_ms: float
    lateral_singularity: float = 0.0
    # True when an input was NaN/inf: either the tick failed safe to (0, 0) (command, pose, or an
    # obstacle position/radius) or a conservative substitute was used (dynamic velocity/covariance,
    # MQ-2 escape waypoint).
    nonfinite_input: bool = False


class DiscreteSoftCBFShield:
    """
    Stage 2 Front/Rear 2-Circle Covering Soft-CBF-QP Safety Shield.

    Unifies voxelized static LiDAR points (base_scan -> base_footprint TF), Ch1 low-lying
    obstacles, Ch2 gas/survivor zones (with MQ-2 inside LIFO escape branch), and Stage 1
    confirmed dynamic obstacle tracks into a single 2x2 PDAS Soft-CBF-QP filter.
    """

    def __init__(
        self,
        l_f: float = DEFAULT_L_F,
        l_r: float = DEFAULT_L_R,
        r_circle: float = DEFAULT_R_CIRCLE,
        static_point_radius: float = DEFAULT_STATIC_PT_RADIUS,
        static_margin: float = DEFAULT_STATIC_MARGIN,
        dynamic_margin_base: float = 0.04,
        dynamic_cov_sigma_mult: float = 1.2,
        semantic_margin: float = 0.05,
        lidar_offset_x: float = DEFAULT_LIDAR_OFFSET_X,
        lidar_offset_y: float = DEFAULT_LIDAR_OFFSET_Y,
        v_min: float = -0.10,
        v_max: float = 0.20,
        w_max: float = 0.65,
        gamma_dynamic: float = DEFAULT_GAMMA_DYNAMIC,
        gamma_static: float = DEFAULT_GAMMA_STATIC,
        gamma_gas: float = DEFAULT_GAMMA_GAS,
        p_delta_dynamic: float = DEFAULT_P_DELTA_DYNAMIC,
        p_delta_static: float = DEFAULT_P_DELTA_STATIC,
        p_delta_gas: float = DEFAULT_P_DELTA_GAS,
        front_circle_priority: float = 2.0,
        w_v: float = DEFAULT_W_V,
        w_w: float = DEFAULT_W_W,
        slip_margin_mps: float = DEFAULT_SLIP_MARGIN_MPS,
        a_o_max_dynamic: float = DEFAULT_A_O_MAX_DYNAMIC,
        dynamic_max_speed_mps: float = DEFAULT_DYNAMIC_MAX_SPEED_MPS,
        dynamic_graze_buffer_m: float = 0.06,
        lidar_voxel_m: float = DEFAULT_LIDAR_VOXEL_M,
        lidar_max_points: int = DEFAULT_LIDAR_MAX_POINTS,
        lidar_min_range_m: float = DEFAULT_LIDAR_MIN_RANGE_M,
        lidar_max_range_m: float = DEFAULT_LIDAR_MAX_RANGE_M,
        enable_mq2_lifo_escape: bool = True,
        dt_default: float = 0.10,
        max_pdas_iters: int = 25,
        kkt_tol: float = 1e-9,
        chatter_deadband_mps: float = 0.01,
        rate_penalty_v: float = 0.25,
        rate_penalty_w: float = 0.01,
        rate_penalty_w_static: float = 0.30,
        singularity_rate_v: float = 1.50,
        singularity_rate_w: float = 1.50,
        tangential_steer_gain: float = 0.55,
        reverse_hysteresis_ticks: int = 1,
        rear_reverse_block_m: float = 0.165,
    ) -> None:
        self.l_f = float(l_f)
        self.l_r = float(l_r)
        self.r_circle = float(r_circle)
        self.static_point_radius = float(static_point_radius)
        self.static_margin = float(static_margin)
        self.r_safe_static = self.r_circle + self.static_point_radius + self.static_margin
        self.dynamic_margin_base = float(dynamic_margin_base)
        self.dynamic_cov_sigma_mult = float(dynamic_cov_sigma_mult)
        self.semantic_margin = float(semantic_margin)

        self.lidar_offset_x = float(lidar_offset_x)
        self.lidar_offset_y = float(lidar_offset_y)

        self.v_min = float(v_min)
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        if not (math.isfinite(self.v_min) and math.isfinite(self.v_max) and self.v_min <= 0.0 <= self.v_max):
            # The box must contain the stop command: with v_min > 0 the QP drives on into a breached wall.
            raise ValueError(
                f"v_min and v_max must be finite with v_min <= 0 <= v_max, got ({self.v_min!r}, {self.v_max!r})"
            )
        if not (math.isfinite(self.w_max) and self.w_max > 0.0):
            raise ValueError(f"w_max must be positive and finite, got {self.w_max!r}")
        self._u_lo = np.array([self.v_min, -self.w_max], dtype=np.float64)
        self._u_hi = np.array([self.v_max, self.w_max], dtype=np.float64)
        self._u_lo_buf = self._u_lo.copy()
        self._u_hi_buf = self._u_hi.copy()
        self._u_lo_zero = np.array([0.0, -self.w_max], dtype=np.float64)
        self._u_nom_buf = np.zeros(2, dtype=np.float64)

        self.gamma_dynamic = float(gamma_dynamic)
        self.gamma_static = float(gamma_static)
        self.gamma_gas = float(gamma_gas)
        for name, val in (
            ("gamma_dynamic", self.gamma_dynamic),
            ("gamma_static", self.gamma_static),
            ("gamma_gas", self.gamma_gas),
        ):
            if not (math.isfinite(val) and val >= 0.0):
                raise ValueError(f"{name} must be non-negative and finite, got {val!r}")

        self.p_delta_dynamic = float(p_delta_dynamic)
        self.p_delta_static = float(p_delta_static)
        self.p_delta_gas = float(p_delta_gas)
        for name, val in (
            ("p_delta_dynamic", self.p_delta_dynamic),
            ("p_delta_static", self.p_delta_static),
            ("p_delta_gas", self.p_delta_gas),
        ):
            if not (math.isfinite(val) and val > 0.0):
                # A zero slack penalty makes every CBF row free to violate (v = v_nom into a wall).
                raise ValueError(f"{name} must be positive and finite, got {val!r}")
        # Compensates front (l_f=0.020) vs rear (l_r=0.060) 3:1 steering-leverage asymmetry
        # so equal side-wall grazing never lets rear swing steer the nose into a narrow doorway wall
        self.front_circle_priority = max(1.0, float(front_circle_priority))

        self.w_v = float(w_v)
        self.w_w = float(w_w)
        for name, weight in (("w_v", self.w_v), ("w_w", self.w_w)):
            if not (math.isfinite(weight) and weight > 0.0):
                # Q must be positive definite (R12): 0 divides by zero in the PDAS Newton step, NaN/inf
                # make the solver ignore every CBF row, and a negative weight makes the QP non-convex.
                raise ValueError(f"{name} must be a positive finite QP weight, got {weight!r}")
        self.slip_margin_mps = float(slip_margin_mps)
        self.a_o_max_dynamic = float(a_o_max_dynamic)
        self.dynamic_max_speed_mps = float(dynamic_max_speed_mps)
        if not (math.isfinite(self.dynamic_max_speed_mps) and self.dynamic_max_speed_mps > 0.0):
            raise ValueError(
                f"dynamic_max_speed_mps must be positive and finite, got {self.dynamic_max_speed_mps!r}"
            )
        self.dynamic_graze_buffer_m = float(dynamic_graze_buffer_m)

        self.lidar_voxel_m = float(lidar_voxel_m)
        self.lidar_max_points = int(lidar_max_points)
        self.lidar_min_range_m = float(lidar_min_range_m)
        self.lidar_max_range_m = float(lidar_max_range_m)
        self.enable_mq2_lifo_escape = bool(enable_mq2_lifo_escape)
        self.dt_default = float(dt_default)
        if not (math.isfinite(self.dt_default) and self.dt_default > 0.0):
            raise ValueError(f"dt_default must be positive and finite, got {self.dt_default!r}")
        self.max_pdas_iters = int(max_pdas_iters)
        self.kkt_tol = float(kkt_tol)
        self.chatter_deadband_mps = float(chatter_deadband_mps)
        self.rate_penalty_v = max(0.0, float(rate_penalty_v))
        self.rate_penalty_w = max(0.0, float(rate_penalty_w))
        self.rate_penalty_w_static = max(0.0, float(rate_penalty_w_static))
        self.singularity_rate_v = max(0.0, float(singularity_rate_v))
        self.singularity_rate_w = max(0.0, float(singularity_rate_w))
        self.tangential_steer_gain = max(0.0, float(tangential_steer_gain))
        self.reverse_hysteresis_ticks = max(0, int(reverse_hysteresis_ticks))
        self.rear_reverse_block_m = max(0.0, float(rear_reverse_block_m))

        # Cached trig LUT and LDS-01 (<0.12 m -> inf/0/ultra-close) near-ray latch buffer
        self._lut_key: Optional[Tuple[int, float, float]] = None
        self._cos_lut: Optional[np.ndarray] = None
        self._sin_lut: Optional[np.ndarray] = None
        self._near_ray_ttl: Optional[np.ndarray] = None
        self._near_ray_last_r: Optional[np.ndarray] = None
        self._near_ray_arm_x: Optional[np.ndarray] = None
        self._near_ray_arm_y: Optional[np.ndarray] = None
        self._near_ray_arm_th: Optional[np.ndarray] = None

        # Episode telemetry counters (chattering, intervention, timing)
        self.reset()

    def reset(self) -> None:
        """Clear episode-level chattering and intervention statistics."""
        self.total_steps = 0
        self.intervention_steps = 0
        self.slack_steps = 0
        self.mq2_escape_steps = 0
        self.v_sign_reversals = 0
        self.v_stall_toggles = 0
        self.reverse_steps = 0
        self.nonfinite_input_steps = 0
        self._last_obstacle_unplaceable: bool = False
        self._last_nonfinite_repaired: bool = False
        self._prev_v: Optional[float] = None
        self._prev_w: Optional[float] = None
        self._prev_nonzero_v_sign: int = 0
        self._prev_moving_fwd: Optional[bool] = None
        self._rev_hyst_ticks: int = 0
        self._last_tan_sign: float = 0.0
        self._last_filter_sec: Optional[float] = None
        self._last_rear_min_m: float = math.inf
        self._last_dyn_threat_ycpa: Optional[float] = None
        self._last_has_dyn: bool = False
        self._last_dyn_block_reverse: bool = False
        self._last_lateral_singularity: float = 0.0
        self._last_A: Optional[np.ndarray] = None
        self._last_b: Optional[np.ndarray] = None
        self._last_u_lo: Optional[np.ndarray] = None
        self._last_u_hi: Optional[np.ndarray] = None
        self._static_scan_cache: Optional[Tuple[Any, Any, np.ndarray]] = None
        self._near_places: np.ndarray = np.empty((0, 7))
        self._near_pose: Optional[Pose2D] = None
        self._near_ray_ttl = None
        self._near_ray_last_r = None
        self._near_ray_arm_x = None
        self._near_ray_arm_y = None
        self._near_ray_arm_th = None
        self.sum_abs_dv = 0.0
        self.sum_abs_dw = 0.0
        self.sum_intervention_norm = 0.0
        self.max_slack_seen = 0.0
        self.total_solve_ms = 0.0
        self.max_solve_ms = 0.0

    def get_stats(self) -> Dict[str, float]:
        """Return summary metrics including velocity sign-reversal (chattering) rates."""
        n = self.total_steps
        denom = max(1, n)
        denom_trans = max(1, n - 1)
        return {
            "v_min": self.v_min,
            "total_steps": float(n),
            "intervention_steps": float(self.intervention_steps),
            "intervention_rate_pct": 100.0 * self.intervention_steps / denom,
            "mean_intervention_norm": self.sum_intervention_norm / denom,
            "slack_steps": float(self.slack_steps),
            "max_slack_seen": self.max_slack_seen,
            "mq2_escape_steps": float(self.mq2_escape_steps),
            "v_sign_reversals": float(self.v_sign_reversals),
            "v_sign_reversal_rate_pct": 100.0 * self.v_sign_reversals / denom_trans,
            "v_stall_toggles": float(self.v_stall_toggles),
            "v_stall_toggle_rate_pct": 100.0 * self.v_stall_toggles / denom_trans,
            "reverse_steps": float(self.reverse_steps),
            "reverse_rate_pct": 100.0 * self.reverse_steps / denom,
            "nonfinite_input_steps": float(self.nonfinite_input_steps),
            "mean_abs_dv": self.sum_abs_dv / denom_trans,
            "mean_abs_dw": self.sum_abs_dw / denom_trans,
            "mean_solve_ms": self.total_solve_ms / denom,
            "max_solve_ms": self.max_solve_ms,
        }

    def _get_trig_lut(
        self, n_rays: int, angle_min: float, angle_increment: Optional[float]
    ) -> Tuple[np.ndarray, np.ndarray]:
        if not _scan_angles_finite(n_rays, angle_min, angle_increment):
            nan_arr = np.full(n_rays, np.nan, dtype=np.float64)
            return nan_arr, nan_arr.copy()
        inc = (float(angle_increment)
               if (angle_increment is not None and angle_increment != 0.0) else (2.0 * math.pi / float(n_rays)))
        key = (int(n_rays), round(float(angle_min), 6), round(inc, 8))
        if self._lut_key != key or self._cos_lut is None or self._sin_lut is None:
            angs = float(angle_min) + np.arange(n_rays, dtype=np.float64) * inc
            self._cos_lut = np.cos(angs)
            self._sin_lut = np.sin(angs)
            self._lut_key = key
        return self._cos_lut, self._sin_lut

    def _select_safe_lifo_waypoint(
        self,
        rx: float,
        ry: float,
        rth: float,
        violated_ch2_world: Sequence[Tuple[float, float, float]],
        lifo_waypoints: Optional[Sequence[Any]],
        safe_escape_wp: Optional[Tuple[float, float]],
    ) -> Tuple[float, float]:
        """
        Select the most recent LIFO waypoint outside all violated Ch2 gas zones whose
        robot->waypoint segment neither heads into nor cuts a chord through any violated
        gas zone. Falls back to a radial outward escape target (never a chord-cutting WP)
        if no safe non-chord LIFO waypoint exists, and to a target straight ahead when the
        robot sits on a gas center with no usable LIFO waypoint, so there is always a target.
        A waypoint that is non-finite or within _MQ2_TARGET_DEADBAND_M of the robot is never
        returned: it gives the escape nominal no bearing. A caller's safe_escape_wp is also
        skipped when it lies inside a violated gas zone.

        The radial and straight-ahead fallbacks do not consult the LiDAR: a wall across that
        bearing stops the robot there (the CBF rows still hold) and the escape stalls inside the
        zone, as it did before #50.
        """
        if safe_escape_wp is not None:
            ex, ey = float(safe_escape_wp[0]), float(safe_escape_wp[1])
            if not (math.isfinite(ex) and math.isfinite(ey)):
                # A NaN/inf waypoint has no bearing: fall back to the LIFO / radial selection below.
                self._last_nonfinite_repaired = True
            elif math.hypot(ex - rx, ey - ry) > _MQ2_TARGET_DEADBAND_M and all(
                math.hypot(ex - hx, ey - hy) >= hr for hx, hy, hr in violated_ch2_world
            ):
                return ex, ey
            # A waypoint on the robot (no bearing: the nominal returned (0, 0) every tick) or inside a violated gas
            # zone (e.g. the gas center itself, which the escape kept circling back to) is no escape either
            # (#50 review 2).

        def _is_segment_safe(wx: float, wy: float) -> bool:
            vx = wx - rx
            vy = wy - ry
            seg_len = math.hypot(vx, vy)
            if seg_len <= 0.05:
                return False
            ux = vx / seg_len
            uy = vy / seg_len
            for hx, hy, hr in violated_ch2_world:
                dx_h = hx - rx
                dy_h = hy - ry
                dist_r = math.hypot(dx_h, dy_h)
                if dist_r <= 0.12:
                    # Robot is essentially at gas center (local MQ-2 trigger): any direction moves outward
                    continue
                t_proj = dx_h * ux + dy_h * uy
                cos_to_center = t_proj / dist_r
                # Reject waypoints directed toward the gas center
                if cos_to_center > 0.20:
                    return False
                if t_proj > 0.0:
                    t_clamped = min(seg_len, t_proj)
                    d_seg_min = math.hypot((rx + t_clamped * ux) - hx, (ry + t_clamped * uy) - hy)
                    if d_seg_min < min(dist_r - 0.02, hr):
                        return False
            return True

        best_safe_wp: Optional[Tuple[float, float]] = None
        best_safe_clr = -math.inf
        best_any_wp: Optional[Tuple[float, float]] = None
        best_any_clr = -math.inf

        if lifo_waypoints:
            for wp in reversed(lifo_waypoints):
                if hasattr(wp, "x") and hasattr(wp, "y"):
                    wx, wy = float(wp.x), float(wp.y)
                else:
                    wx, wy = float(wp[0]), float(wp[1])
                if not (math.isfinite(wx) and math.isfinite(wy)):
                    # NaN fails every distance test yet could still win best_any_wp below.
                    self._last_nonfinite_repaired = True
                    continue

                dist_wp = math.hypot(wx - rx, wy - ry)
                min_clr = math.inf
                for hx, hy, hr in violated_ch2_world:
                    r_safe_h = self.r_circle + hr + self.semantic_margin
                    clr = math.hypot(wx - hx, wy - hy) - r_safe_h
                    if clr < min_clr:
                        min_clr = clr

                seg_ok = _is_segment_safe(wx, wy)
                if min_clr > 0.0 and dist_wp > 0.05 and seg_ok:
                    return wx, wy
                if seg_ok and dist_wp > 0.05 and min_clr > best_safe_clr:
                    best_safe_clr = min_clr
                    best_safe_wp = (wx, wy)
                # A breadcrumb or start_pose on the robot (the gas center is the robot's own position when the MQ-2
                # trips) would win here with no bearing and shadow the straight-ahead fallback (#50 review 2).
                if min_clr > best_any_clr and dist_wp > _MQ2_TARGET_DEADBAND_M:
                    best_any_clr = min_clr
                    best_any_wp = (wx, wy)

        if best_safe_wp is not None and best_safe_clr > -0.10:
            return best_safe_wp

        # Radial outward fallback away from violated gas zone center(s) (never cuts a chord)
        out_x = 0.0
        out_y = 0.0
        max_r_safe = 0.0
        for hx, hy, hr in violated_ch2_world:
            dx_o = rx - hx
            dy_o = ry - hy
            d_o = math.hypot(dx_o, dy_o)
            r_safe_h = self.r_circle + hr + self.semantic_margin
            if r_safe_h > max_r_safe:
                max_r_safe = r_safe_h
            if d_o > 1e-4:
                out_x += dx_o / d_o
                out_y += dy_o / d_o
        out_norm = math.hypot(out_x, out_y)
        step_d = max(0.35, max_r_safe + 0.25)
        if out_norm > 1e-4:
            return (rx + (out_x / out_norm) * step_d, ry + (out_y / out_norm) * step_d)

        if best_any_wp is not None:
            return best_any_wp
        # On a gas center with no usable LIFO waypoint there is no radial direction, but every bearing leads out of
        # the zone: go straight ahead, and the radial fallback takes over once off the center. Returning no target
        # froze the robot in the gas (#50 review).
        return (rx + math.cos(rth) * step_d, ry + math.sin(rth) * step_d)

    def _compute_mq2_escape_nominal(
        self,
        rx: float,
        ry: float,
        rth: float,
        target_xy: Tuple[float, float],
    ) -> Tuple[float, float]:
        """Monotonic approach nominal command toward the selected safe LIFO waypoint."""
        dx = float(target_xy[0]) - rx
        dy = float(target_xy[1]) - ry
        dist = math.hypot(dx, dy)
        if dist < _MQ2_TARGET_DEADBAND_M:
            return 0.0, 0.0
        alpha = _wrap_angle(math.atan2(dy, dx) - rth)
        w_esc = max(-self.w_max, min(self.w_max, 1.60 * alpha))
        if abs(alpha) > 1.15:
            v_esc = 0.0
        else:
            v_esc = max(0.0, min(self.v_max, self.v_max * max(0.20, math.cos(alpha))))
        return float(v_esc), float(w_esc)

    @staticmethod
    def _unpack_dynamic_obstacle(obs: Any) -> Tuple[float, float, float, float, float, float]:
        """
        Unpack a TrackedObstacle instance or tuple into (x, y, vx, vy, radius, lam_max_pos_cov).
        """
        if hasattr(obs, "x") and hasattr(obs, "y") and hasattr(obs, "vx") and hasattr(obs, "vy"):
            ox = float(obs.x)
            oy = float(obs.y)
            vx = float(obs.vx)
            vy = float(obs.vy)
            rad = float(getattr(obs, "radius", 0.18))
            P = getattr(obs, "P_4x4", None)
            if P is not None:
                lam_max = max_eigenvalue_2x2(np.asarray(P, dtype=np.float64)[:2, :2])
            else:
                lam_max = float(getattr(obs, "lam_max", 0.0))
            return ox, oy, vx, vy, rad, lam_max

        # Tuple form: (x, y, vx, vy, radius) or (x, y, vx, vy, radius, lam_max_or_cov2x2)
        ox, oy, vx, vy, rad = (
            float(obs[0]),
            float(obs[1]),
            float(obs[2]),
            float(obs[3]),
            float(obs[4]),
        )
        lam_max = 0.0
        if len(obs) >= 6 and obs[5] is not None:
            extra = obs[5]
            if isinstance(extra, np.ndarray) and extra.ndim == 2 and extra.shape[0] >= 2:
                lam_max = max_eigenvalue_2x2(extra[:2, :2])
            else:
                # Kept raw: max(0.0, nan) would turn an unknown covariance into zero padding.
                lam_max = float(extra)
        return ox, oy, vx, vy, rad, lam_max

    def _update_chatter_stats(self, result: CBFResult) -> None:
        self.total_steps += 1
        if result.intervened:
            self.intervention_steps += 1
        if result.nonfinite_input:
            self.nonfinite_input_steps += 1
        if math.isfinite(result.intervention_norm):
            # A NaN command has no defined intervention norm; adding it would poison the episode mean.
            self.sum_intervention_norm += result.intervention_norm
        if result.max_slack > 1e-4:
            self.slack_steps += 1
        if result.max_slack > self.max_slack_seen:
            self.max_slack_seen = result.max_slack
        if result.mq2_escape_active:
            self.mq2_escape_steps += 1
        self.total_solve_ms += result.solve_time_ms
        if result.solve_time_ms > self.max_solve_ms:
            self.max_solve_ms = result.solve_time_ms

        v = result.v
        w = result.w
        if self._prev_v is not None:
            self.sum_abs_dv += abs(v - self._prev_v)
            self.sum_abs_dw += abs(w - cast(float, self._prev_w))
        self._prev_v = v
        self._prev_w = w

        db = self.chatter_deadband_mps
        if v < -db:
            self.reverse_steps += 1
            cur_sign = -1
        elif v > db:
            cur_sign = 1
        else:
            cur_sign = 0

        if cur_sign != 0:
            if self._prev_nonzero_v_sign != 0 and cur_sign != self._prev_nonzero_v_sign:
                self.v_sign_reversals += 1
            self._prev_nonzero_v_sign = cur_sign

        moving_fwd = v > 0.02
        stalled = v <= 0.005
        if self._prev_moving_fwd is None:
            if moving_fwd:
                self._prev_moving_fwd = True
            elif stalled:
                self._prev_moving_fwd = False
        else:
            if self._prev_moving_fwd and stalled:
                self.v_stall_toggles += 1
                self._prev_moving_fwd = False
            elif (not self._prev_moving_fwd) and moving_fwd:
                self.v_stall_toggles += 1
                self._prev_moving_fwd = True

    def _apply_near_ray_latch(
        self,
        ranges: np.ndarray,
        rx: float = 0.0,
        ry: float = 0.0,
        rth: float = 0.0,
        cos_lut: Optional[np.ndarray] = None,
        sin_lut: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """
        Guard against LDS-01 minimum-range blind spot (< 0.12 m returning 0/inf/nan or
        positive ultra-close values 0 < r < min_range) without artificially forcing
        recovered 0.133~0.185 m rays back down to 0.12 m (h < 0):
          - Positive ultra-close returns (0 < r < min_range) are clamped to lidar_min_range_m,
            arm TTL=6, and store last_r = lidar_min_range_m.
          - Close valid hits (min_range <= r < 0.185 m) are checked in base_footprint against
            the 2-Circle safety radius (r_safe_static + 0.004 m hysteresis):
              * If still inside/grazing the 2-Circle safety zone, arm TTL=6 and store the
                actual measured range last_r = r (never clamping to 0.12 m).
              * If recovered outside the 2-Circle safety zone (e.g., side ray >= 0.138 m),
                release the latch immediately (TTL=0) and record the recovered range.
          - Dropouts (<= 0 / inf / nan) on latched rays hold last_r (actual armed distance,
            not blind 0.12 m); TTL decrements once the robot moves/rotates away from the
            armed pose (>= 0.03 m or >= 0.08 rad).
        TTL counts latched filter() calls (control ticks with update_stats), not seconds or scans:
        6 ticks are 0.6 s, about 3 LDS-01 scans at 5 Hz, at the default 10 Hz control rate, so the
        value must be rescaled if cbf_inner_loop_hz changes (R15).
        """
        n = ranges.shape[0]
        if self._near_ray_ttl is None or self._near_ray_ttl.shape[0] != n:
            self._near_ray_ttl = np.zeros(n, dtype=np.int16)
            self._near_ray_last_r = np.full(n, self.lidar_min_range_m, dtype=np.float64)
            self._near_ray_arm_x = np.zeros(n, dtype=np.float64)
            self._near_ray_arm_y = np.zeros(n, dtype=np.float64)
            self._near_ray_arm_th = np.zeros(n, dtype=np.float64)
        ttl = self._near_ray_ttl
        last_r = cast(np.ndarray, self._near_ray_last_r)
        arm_x = cast(np.ndarray, self._near_ray_arm_x)
        arm_y = cast(np.ndarray, self._near_ray_arm_y)
        arm_th = cast(np.ndarray, self._near_ray_arm_th)

        r_min = self.lidar_min_range_m
        rx_f = float(rx)
        ry_f = float(ry)
        rth_f = float(rth)

        finite_pos = np.isfinite(ranges) & (ranges > 0.0)
        ultra_close = finite_pos & (ranges < r_min)
        close_hit = finite_pos & (ranges >= r_min) & (ranges < 0.185)
        clear_hit = finite_pos & (ranges >= 0.185)
        dropped = (~finite_pos) & (ttl > 0)

        if np.any(ultra_close):
            ttl[ultra_close] = 6
            last_r[ultra_close] = r_min
            arm_x[ultra_close] = rx_f
            arm_y[ultra_close] = ry_f
            arm_th[ultra_close] = rth_f

        if np.any(close_hit):
            close_idx = np.flatnonzero(close_hit)
            if cos_lut is None or sin_lut is None or cos_lut.shape[0] != n:
                cos_lut, sin_lut = self._get_trig_lut(n, 0.0, None)
            rc = ranges[close_idx]
            xb_c = rc * cos_lut[close_idx] + self.lidar_offset_x
            yb_c = rc * sin_lut[close_idx] + self.lidar_offset_y
            yy_c = yb_c * yb_c
            d2_min_c = np.minimum((xb_c - self.l_f) ** 2 + yy_c, (xb_c + self.l_r) ** 2 + yy_c)
            d_release_sq = (self.r_safe_static + 0.004) ** 2
            need_arm = d2_min_c < d_release_sq
            if np.any(need_arm):
                arm_idx = close_idx[need_arm]
                ttl[arm_idx] = 6
                last_r[arm_idx] = ranges[arm_idx]
                arm_x[arm_idx] = rx_f
                arm_y[arm_idx] = ry_f
                arm_th[arm_idx] = rth_f
            if np.any(~need_arm):
                rel_idx = close_idx[~need_arm]
                ttl[rel_idx] = 0
                last_r[rel_idx] = ranges[rel_idx]

        ttl[clear_hit] = 0

        has_ultra = bool(np.any(ultra_close))
        has_drop = bool(np.any(dropped))
        if has_ultra or has_drop:
            out = ranges.copy()
            if has_ultra:
                out[ultra_close] = r_min
            if has_drop:
                out[dropped] = last_r[dropped]
                drop_idx = np.flatnonzero(dropped)
                dx = rx_f - arm_x[drop_idx]
                dy = ry_f - arm_y[drop_idx]
                d2 = dx * dx + dy * dy
                dth = np.abs(((rth_f - arm_th[drop_idx] + math.pi) % (2.0 * math.pi)) - math.pi)
                moved_away = (d2 >= 0.03 * 0.03) | (dth >= 0.08)
                if np.any(moved_away):
                    ttl[drop_idx[moved_away]] -= 1
            return out
        return ranges

    def sync_icp_correction(self, old_corr: Pose2D, new_corr: Pose2D) -> None:
        """The pose has been put right by a scan match: the remembered places and poses move with it, like the map.
        Else a robot that stands still seems to have driven away from what is in its blind spot, and the shield lets
        go."""
        turn, places = _wrap_angle(new_corr[2] - old_corr[2]), self._near_places
        c, s = math.cos(turn), math.sin(turn)
        for x, y in ((0, 1), (3, 4)):
            dx, dy = places[:, x] - old_corr[0], places[:, y] - old_corr[1]
            places[:, x], places[:, y] = new_corr[0] + c * dx - s * dy, new_corr[1] + s * dx + c * dy
        places[:, 5] += turn
        if self._near_pose is not None:
            x_was, y_was = self._near_pose[0] - old_corr[0], self._near_pose[1] - old_corr[1]
            self._near_pose = (new_corr[0] + c * x_was - s * y_was, new_corr[1] + s * x_was + c * y_was,
                               self._near_pose[2] + turn)
        if self._near_ray_arm_x is not None and self._near_ray_arm_y is not None and self._near_ray_arm_th is not None:
            arm_x, arm_y = self._near_ray_arm_x - old_corr[0], self._near_ray_arm_y - old_corr[1]
            self._near_ray_arm_x = new_corr[0] + c * arm_x - s * arm_y
            self._near_ray_arm_y = new_corr[1] + s * arm_x + c * arm_y
            self._near_ray_arm_th = np.remainder(self._near_ray_arm_th + turn + math.pi, 2.0 * math.pi) - math.pi

    def _recall_near_points(
        self, pts: np.ndarray, ranges: np.ndarray, angs: np.ndarray, origins: Tuple[np.ndarray, np.ndarray],
        scan_pose: Pose2D, pose: Pose2D,
    ) -> np.ndarray:
        """What stood close to the robot and no beam meets now, in its frame of this moment.

        A post nearer to the LiDAR than 0.12 m gives no return. The memory by beam number (_apply_near_ray_latch) loses
        it as soon as the robot turns: the same beam then sees a wall far away. Here the place is kept (#144) until a
        near point of this scan takes over, until the beams that pass within 2 cm of it on both sides all end behind
        it, or until its ticks run out: 6 after the robot has moved, 30 while it stands. Where the LiDAR is blind they
        do not run, nor while it sees nothing at all, unless a single beam alone has shown the place: the stray
        returns of the LDS-01 are like that, and two of them, ahead and behind, held the robot for good.
        pts: where the beams of this scan end now.
        """
        c, s = math.cos(pose[2]), math.sin(pose[2])
        was = self._near_pose
        if was is not None and _set_anew(was, pose):
            self.sync_icp_correction(was, pose)
        self._near_pose = pose
        # x, y in the odometry frame, ticks left, x, y, yaw of the robot at the scan, whether two beams have shown it
        kept = self._near_places
        kept = kept[np.hypot(kept[:, 0] - pose[0], kept[:, 1] - pose[1]) < 0.5]
        d2 = np.minimum((pts[:, 0] - self.l_f) ** 2, (pts[:, 0] + self.l_r) ** 2) + pts[:, 1] ** 2
        x, y = pts[d2 < (self.r_safe_static + 0.004) ** 2].T
        new = np.empty((len(x), 7))
        new[:, 0], new[:, 1] = pose[0] + c * x - s * y, pose[1] + s * x + c * y
        new[:, 2:6] = 6.0, *scan_pose
        new[:, 6] = ((x[:, None] - pts[:, 0]) ** 2 + (y[:, None] - pts[:, 1]) ** 2 < 0.015 ** 2).sum(1) >= 2
        if len(kept) and len(new):
            same = (kept[:, 0, None] - new[:, 0]) ** 2 + (kept[:, 1, None] - new[:, 1]) ** 2 < 0.015 ** 2
            new[:, 6] = np.maximum(new[:, 6], (same * kept[:, 6, None]).max(0))     # one beam of the two is left
            kept = kept[~same.any(1)]
        if len(kept):
            cs, ss = math.cos(scan_pose[2]), math.sin(scan_pose[2])
            dx, dy = kept[:, 0, None] - scan_pose[0], kept[:, 1, None] - scan_pose[1]
            qx, qy = cs * dx + ss * dy - origins[0], -ss * dx + cs * dy - origins[1]       # from the start of each beam
            along, side = np.cos(angs) * qx + np.sin(angs) * qy, np.cos(angs) * qy - np.sin(angs) * qx
            passing = (along > 0.0) & (np.abs(side) <= 0.02)
            seen = np.where(ranges > 0.0, ranges, np.nan)       # +inf: farther than the LiDAR is trusted, but seen
            # Turning, the robot leaves a gap between the first and the last beam: a post may stand in it
            left = np.where(passing & (side > 1e-6), side, np.inf).min(1)
            right = np.where(passing & (side < -1e-6), -side, np.inf).min(1)
            gone = (~passing | (seen > along + 0.03)).all(1) & (left + right <= 0.012)
            hidden = (passing & (seen < along - 0.03) & (np.abs(side) <= 0.005)).any(1)
            blind = np.where(passing, along, np.inf).min(1) <= self.lidar_min_range_m + 0.001
            turned = np.abs(np.remainder(scan_pose[2] - kept[:, 5] + math.pi, 2.0 * math.pi) - math.pi)
            moved = (np.hypot(scan_pose[0] - kept[:, 3], scan_pose[1] - kept[:, 4]) >= 0.03) | (turned >= 0.08)
            ticks = np.where(moved & ~blind, 1.0, 0.2)
            ticks[(kept[:, 6] > 0.0) & (blind | (np.count_nonzero(ranges > 0.0) < 5))] = 0.0
            kept[:, 2] -= np.where(hidden, 0.0, ticks)
            kept = kept[~gone & (kept[:, 2] > 0.0)]
        dx, dy = kept[:, 0] - pose[0], kept[:, 1] - pose[1]
        kept = np.vstack((kept, new))
        if len(kept) > 300:         # one hides the other, and what is hidden stays: the nearest are enough
            kept = kept[np.argsort(np.hypot(kept[:, 0] - pose[0], kept[:, 1] - pose[1]), kind='stable')[:300]]
        self._near_places = kept
        return np.column_stack((c * dx + s * dy, -s * dx + c * dy))

    def build_constraints(
        self,
        rx: float = 0.0,
        ry: float = 0.0,
        rth: float = 0.0,
        dt: Optional[float] = None,
        scan_ranges: Optional[Union[Sequence[float], np.ndarray]] = None,
        angle_min: float = 0.0,
        angle_increment: Optional[float] = None,
        scan_pts_sensor: Optional[np.ndarray] = None,
        scan_pose: Optional[Tuple[float, float, float]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        ch1_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        ch2_hazards: Optional[Sequence[Tuple[Any, ...]]] = None,
        lifo_waypoints: Optional[Sequence[Any]] = None,
        safe_escape_wp: Optional[Tuple[float, float]] = None,
        use_near_latch: bool = False,
        rays: Optional[Tuple[Any, Any, Any]] = None,
    ) -> Tuple[
        np.ndarray,
        np.ndarray,
        np.ndarray,
        float,
        float,
        float,
        bool,
        Optional[Tuple[float, float]],
    ]:
        """
        Construct the unified 2-Circle linear CBF constraint matrices (A, b, p_delta)
        in robot `base_footprint` coordinates, plus min barrier values and MQ-2 escape state.

        rays: direction, x and y of the start of every beam of scan_ranges in base_footprint at scan_pose, one number
        or one per beam. Without them the beams start at the LiDAR offset, all at once and without a yaw.
        """
        dt_use = max(1e-4, float(self.dt_default if dt is None else dt))
        cos_th = math.cos(float(rth))
        sin_th = math.sin(float(rth))
        rx_f = float(rx)
        ry_f = float(ry)

        # R5: NaN distance tests are False, so a non-finite obstacle would silently drop out of the QP.
        # An obstacle (or scan bearing array) that cannot be placed flags a fail-safe stop in filter();
        # other non-finite fields are replaced by conservative values and only flagged.
        self._last_lateral_singularity = 0.0
        self._last_obstacle_unplaceable = False
        self._last_nonfinite_repaired = False

        # 1. LiDAR points: base_scan -> base_footprint TF + optional near-ray latch +
        #    5 Hz scan-pose ego-motion compensation + 0.10 m voxel nearest-16 downsampling
        static_pts = self._bc_static_points(
            rth, scan_ranges, angle_min, angle_increment, scan_pts_sensor, scan_pose, use_near_latch, cos_th, sin_th,
            rx_f, ry_f, rays
        )

        # Collect non-LiDAR extra obstacles (typically 0..6 items) into compact tuples first
        aodt_static = compute_alpha(self.gamma_static, dt_use) / dt_use
        aodt_dyn = compute_alpha(self.gamma_dynamic, dt_use) / dt_use
        aodt_gas = compute_alpha(self.gamma_gas, dt_use) / dt_use

        # Extra items: (xb, yb, vxb, vyb, r_safe, aodt, p_delta, a_max, cat)
        extra_obs: List[Tuple[float, float, float, float, float, float, float, float, int]] = []

        # 2. Ch1 low-lying semantic obstacles (world -> body frame)
        if ch1_obstacles:
            self._bc_ch1_obstacles(ch1_obstacles, cos_th, sin_th, rx_f, ry_f, aodt_static, extra_obs)

        # 3. Ch2 gas/survivor zones + MQ-2 inside (deep interior / local MQ-2) LIFO escape branch
        mq2_escape_active, mq2_escape_target, min_h_gas = self._bc_ch2_hazards(
            rth, ch2_hazards, lifo_waypoints, safe_escape_wp, cos_th, sin_th, rx_f, ry_f, aodt_gas, extra_obs
        )

        # 4. Stage 1 confirmed dynamic obstacles (world -> body frame)
        _, dyn_rear_aw_zero_flags, dyn_cpa_av_override = self._bc_dynamic_obstacles(
            dynamic_obstacles, cos_th, sin_th, rx_f, ry_f, aodt_dyn, extra_obs
        )

        n_stat = static_pts.shape[0]
        n_ext = len(extra_obs)
        n_obs = n_stat + n_ext
        if n_obs == 0:
            return (
                np.empty((0, 2), dtype=np.float64),
                np.empty((0,), dtype=np.float64),
                np.empty((0,), dtype=np.float64),
                math.inf,
                math.inf,
                min_h_gas,
                mq2_escape_active,
                mq2_escape_target,
            )

        coefficients, min_h_static, min_h_dynamic = self._bc_assemble_rows(
            use_near_latch, dt_use, static_pts, aodt_static, extra_obs,
            dyn_rear_aw_zero_flags, dyn_cpa_av_override,
        )
        A, b_vec, p_vec = coefficients[:, :2], coefficients[:, 2], coefficients[:, 3]
        if not np.isfinite(coefficients).all():
            self._last_obstacle_unplaceable = True

        return (
            A,
            b_vec,
            p_vec,
            min_h_static,
            min_h_dynamic,
            min_h_gas,
            mq2_escape_active,
            mq2_escape_target,
        )

    def _bc_static_points(
        self,
        rth: float,
        scan_ranges: Optional[Union[Sequence[float], np.ndarray]],
        angle_min: float,
        angle_increment: Optional[float],
        scan_pts_sensor: Optional[np.ndarray],
        scan_pose: Optional[Tuple[float, float, float]],
        use_near_latch: bool,
        cos_th: float,
        sin_th: float,
        rx_f: float,
        ry_f: float,
        rays: Optional[Tuple[Any, Any, Any]] = None,
    ) -> np.ndarray:
        """Section 1: LiDAR points in the body frame, latched, scan-pose compensated and voxel downsampled."""
        if scan_pose is not None and not all(math.isfinite(float(q)) for q in scan_pose):
            self._last_obstacle_unplaceable = True      # before the near memory: nothing of this scan may stay there
            self._last_rear_min_m = math.inf
            return np.empty((0, 2), dtype=np.float64)
        cos_lut = None
        sin_lut = None
        origins: Optional[Tuple[np.ndarray, np.ndarray]] = None
        ranges_use: Optional[Union[Sequence[float], np.ndarray]] = scan_ranges
        if scan_pts_sensor is None and scan_ranges is not None and len(scan_ranges) > 0:
            if not _scan_angles_finite(len(scan_ranges), angle_min, angle_increment):
                self._last_obstacle_unplaceable = True
                self._last_rear_min_m = math.inf
                return np.empty((0, 2), dtype=np.float64)
            if rays is None:
                cos_lut, sin_lut = self._get_trig_lut(len(scan_ranges), angle_min, angle_increment)
            else:
                n = len(scan_ranges)
                given = [np.asarray(q, dtype=np.float64) for q in rays]
                if not all(q.shape in ((), (n,)) and np.isfinite(q).all() for q in given):
                    self._last_obstacle_unplaceable = True
                    self._last_rear_min_m = math.inf
                    return np.empty((0, 2), dtype=np.float64)
                angs, x0, y0 = (np.broadcast_to(q, (n,)) for q in given)
                cos_lut, sin_lut, origins = np.cos(angs), np.sin(angs), (x0, y0)
            if use_near_latch and origins is None:
                r_arr = (scan_ranges if (isinstance(scan_ranges, np.ndarray) and scan_ranges.dtype == np.float64)
                         else np.asarray(scan_ranges, dtype=np.float64))
                ranges_use = self._apply_near_ray_latch(
                    r_arr, rx=rx_f, ry=ry_f, rth=float(rth), cos_lut=cos_lut, sin_lut=sin_lut
                )

        # The controller can evaluate multiple commands against one LiDAR frame. Snapshot the
        # effective ranges *after* the near-ray latch, including updates to a reused driver buffer.
        cache_key = None
        if cos_lut is not None and scan_pose is None and rays is None:
            ranges = np.asarray(ranges_use, dtype=np.float64)
            if ranges.ndim == 1:
                raw = ranges.tobytes()
                cache_key = (raw, self.lidar_offset_x, self.lidar_offset_y,
                             self.lidar_min_range_m, self.lidar_max_range_m, self.l_f, self.l_r,
                             self.lidar_voxel_m, self.lidar_max_points)
                cached = self._static_scan_cache
                if cached is not None and cached[0] == cache_key and cached[1] is cos_lut:
                    self._last_rear_min_m = math.inf
                    return cached[2]
                ranges_use = np.frombuffer(raw, dtype=np.float64)

        pts_body = transform_scan_to_base_footprint(
            scan_ranges=ranges_use,
            angle_min=angle_min,
            angle_increment=angle_increment,
            scan_pts_sensor=scan_pts_sensor,
            lidar_offset_x=self.lidar_offset_x,
            lidar_offset_y=self.lidar_offset_y,
            min_range=self.lidar_min_range_m,
            max_range=self.lidar_max_range_m,
            cos_lut=cos_lut,
            sin_lut=sin_lut,
            origins=origins,
        )

        if origins is not None and scan_pose is not None and _set_anew(scan_pose, (rx_f, ry_f, float(rth))):
            scan_pose = None        # the scan is older than that
        # Compensate 5 Hz scan staleness by transforming points from scan_pose into current pose
        if scan_pose is not None and pts_body.shape[0] > 0:
            sx, sy, sth = float(scan_pose[0]), float(scan_pose[1]), float(scan_pose[2])
            dx_w = sx - rx_f
            dy_w = sy - ry_f
            dth = _wrap_angle(sth - float(rth))
            if (abs(dx_w) + abs(dy_w) + abs(dth) > 1e-4) and (dx_w * dx_w + dy_w * dy_w < 0.25):
                cd = math.cos(dth)
                sd = math.sin(dth)
                tx = cos_th * dx_w + sin_th * dy_w
                ty = -sin_th * dx_w + cos_th * dy_w
                xb_s = pts_body[:, 0]
                yb_s = pts_body[:, 1]
                xb_new = cd * xb_s - sd * yb_s + tx
                yb_new = sd * xb_s + cd * yb_s + ty
                pts_body[:, 0] = xb_new
                pts_body[:, 1] = yb_new

        if use_near_latch and origins is not None and cos_lut is not None:
            now = rx_f, ry_f, float(rth)
            then = now if scan_pose is None else (float(scan_pose[0]), float(scan_pose[1]), float(scan_pose[2]))
            pts_body = np.vstack((pts_body, self._recall_near_points(
                pts_body, np.asarray(scan_ranges, dtype=np.float64), angs, origins, then, now)))

        static_pts = voxel_downsample_nearest_2circle(
            pts_body,
            l_f=self.l_f,
            l_r=self.l_r,
            voxel_size=self.lidar_voxel_m,
            max_points=self.lidar_max_points,
            max_dist_m=self.lidar_max_range_m,
        )
        self._last_rear_min_m = math.inf
        if cache_key is not None:
            self._static_scan_cache = (cache_key, cos_lut, static_pts)
        return static_pts

    def _bc_ch1_obstacles(
        self,
        ch1_obstacles: Sequence[Tuple[float, float, float]],
        cos_th: float,
        sin_th: float,
        rx_f: float,
        ry_f: float,
        aodt_static: float,
        extra_obs: List[Tuple[float, float, float, float, float, float, float, float, int]],
    ) -> None:
        """Section 2: append the Ch1 low-lying semantic obstacles, in the body frame, to extra_obs."""
        for ox, oy, rad in ch1_obstacles:
            dxw = float(ox) - rx_f
            dyw = float(oy) - ry_f
            rad_f = float(rad)
            if not (math.isfinite(dxw) and math.isfinite(dyw) and math.isfinite(rad_f) and rad_f >= 0.0):
                self._last_obstacle_unplaceable = True
                continue
            xb = cos_th * dxw + sin_th * dyw
            yb = -sin_th * dxw + cos_th * dyw
            r_safe = self.r_circle + rad_f + self.semantic_margin
            d_c = math.hypot(xb, yb)
            if not (math.isfinite(d_c) and math.isfinite(r_safe * r_safe)):
                self._last_obstacle_unplaceable = True
                continue
            if d_c - r_safe <= 1.50:
                ex_f = self.l_f - xb
                ex_r = -self.l_r - xb
                if not (math.isfinite(ex_f * ex_f + yb * yb) and math.isfinite(ex_r * ex_r + yb * yb)):
                    self._last_obstacle_unplaceable = True
                    continue
                extra_obs.append((xb, yb, 0.0, 0.0, r_safe, aodt_static, self.p_delta_static, 0.0, 0))

    def _bc_ch2_hazards(
        self,
        rth: float,
        ch2_hazards: Optional[Sequence[Tuple[Any, ...]]],
        lifo_waypoints: Optional[Sequence[Any]],
        safe_escape_wp: Optional[Tuple[float, float]],
        cos_th: float,
        sin_th: float,
        rx_f: float,
        ry_f: float,
        aodt_gas: float,
        extra_obs: List[Tuple[float, float, float, float, float, float, float, float, int]],
    ) -> Tuple[bool, Optional[Tuple[float, float]], float]:
        """Section 3: append the Ch2 gas and survivor zones to extra_obs and decide the MQ-2 LIFO escape."""
        mq2_escape_active = False
        mq2_escape_target: Optional[Tuple[float, float]] = None
        min_h_gas = math.inf
        violated_ch2_world: List[Tuple[float, float, float]] = []

        if ch2_hazards:
            for item in ch2_hazards:
                hx_f, hy_f, hr_f = float(item[0]), float(item[1]), float(item[2])
                if not (math.isfinite(hx_f) and math.isfinite(hy_f) and math.isfinite(hr_f) and hr_f >= 0.0):
                    self._last_obstacle_unplaceable = True
                    continue
                # Only GAS_HAZARD entries may hand the robot over to the MQ-2 escape. An entry without the
                # flag is an unknown class and keeps its ordinary Ch2 row (R10).
                allow_mq2 = bool(item[3]) if len(item) >= 4 else False
                is_local_mq2 = bool(item[4]) if len(item) >= 5 else False
                dxw = hx_f - rx_f
                dyw = hy_f - ry_f
                xb = cos_th * dxw + sin_th * dyw
                yb = -sin_th * dxw + cos_th * dyw
                r_safe = self.r_circle + hr_f + self.semantic_margin
                # Products, not ** 2: float ** raises OverflowError instead of returning inf, so the overflow guard
                # below never ran and a zone ~1.3e154 m away killed the node (#50 review 3).
                ex_f = self.l_f - xb
                ex_r = -self.l_r - xb
                d2_f = ex_f * ex_f + yb * yb
                d2_r = ex_r * ex_r + yb * yb
                rs2 = r_safe * r_safe
                if not (math.isfinite(d2_f) and math.isfinite(d2_r) and math.isfinite(rs2)):
                    self._last_obstacle_unplaceable = True
                    continue
                h_min_i = min(d2_f, d2_r) - rs2
                if h_min_i < min_h_gas:
                    min_h_gas = h_min_i

                d_center = math.hypot(xb, yb)
                # Trigger MQ-2 LIFO escape ONLY for GAS_HAZARD entries when either:
                #   (a) locally triggered by onboard MQ-2 while robot center is inside hr (d < hr), OR
                #   (b) robot center is deep inside the actual gas radius hr (singularity risk zone).
                # Outer padding grazing (hr <= d < r_safe) and non-gas classes (person/AUDIO_DISTRESS)
                # MUST retain standard Ch2 CBF repulsion and never invoke mq2_escape.
                deep_gas_r = min(0.75 * hr_f, max(0.50 * hr_f, hr_f - self.r_circle - self.semantic_margin))
                in_mq2_escape_zone = (
                    self.enable_mq2_lifo_escape
                    and allow_mq2
                    and (h_min_i < 0.0)
                    and ((is_local_mq2 and d_center < hr_f) or (d_center < deep_gas_r))
                )
                if in_mq2_escape_zone:
                    violated_ch2_world.append((hx_f, hy_f, hr_f))
                elif d_center - r_safe <= 1.50:
                    extra_obs.append((xb, yb, 0.0, 0.0, r_safe, aodt_gas, self.p_delta_gas, 0.0, 2))

            if violated_ch2_world:
                mq2_escape_active = True
                mq2_escape_target = self._select_safe_lifo_waypoint(
                    rx=rx_f,
                    ry=ry_f,
                    rth=float(rth),
                    violated_ch2_world=violated_ch2_world,
                    lifo_waypoints=lifo_waypoints,
                    safe_escape_wp=safe_escape_wp,
                )
        return mq2_escape_active, mq2_escape_target, min_h_gas

    def _bc_dynamic_obstacles(
        self,
        dynamic_obstacles: Optional[Sequence[Any]],
        cos_th: float,
        sin_th: float,
        rx_f: float,
        ry_f: float,
        aodt_dyn: float,
        extra_obs: List[Tuple[float, float, float, float, float, float, float, float, int]],
    ) -> Tuple[bool, List[bool], List[Optional[Tuple[float, float]]]]:
        """Section 4: append the confirmed dynamic obstacles, in the body frame, to extra_obs."""
        has_dyn = False
        best_dyn_d = 1.25
        best_dyn_ycpa: Optional[float] = None
        dyn_block_reverse = False
        dyn_rear_aw_zero_flags: List[bool] = []
        dyn_cpa_av_override: List[Optional[Tuple[float, float]]] = []
        if dynamic_obstacles:
            l_f_val = self.l_f
            for dob in dynamic_obstacles:
                if hasattr(dob, "is_confirmed") and not bool(dob.is_confirmed):
                    continue
                ox, oy, vx, vy, rad, lam_max = self._unpack_dynamic_obstacle(dob)
                dxw = ox - rx_f
                dyw = oy - ry_f
                if not (math.isfinite(dxw) and math.isfinite(dyw) and math.isfinite(rad) and rad >= 0.0):
                    self._last_obstacle_unplaceable = True
                    continue
                xb = cos_th * dxw + sin_th * dyw
                yb = -sin_th * dxw + cos_th * dyw
                vxb = cos_th * vx + sin_th * vy
                vyb = -sin_th * vx + cos_th * vy
                v_cap = self.dynamic_max_speed_mps
                spd_v = math.hypot(vxb, vyb) if (math.isfinite(vxb) and math.isfinite(vyb)) else math.nan
                if not math.isfinite(spd_v):
                    # Unknown or overflowing velocity: assume worst case, head-on toward the robot at v_cap.
                    self._last_nonfinite_repaired = True
                    d_head = math.hypot(xb, yb)
                    if d_head > 1e-9 and math.isfinite(d_head):
                        vxb = (-xb / d_head) * v_cap
                        vyb = (-yb / d_head) * v_cap
                        spd_v = v_cap
                    else:
                        vxb, vyb, spd_v = 0.0, 0.0, 0.0
                elif spd_v > v_cap:
                    sc_v = v_cap / spd_v
                    vxb *= sc_v
                    vyb *= sc_v
                    spd_v = v_cap
                if math.isfinite(lam_max):
                    sigma_raw = self.dynamic_cov_sigma_mult * math.sqrt(max(0.0, lam_max))
                else:
                    # Unknown position covariance: take the largest (capped) padding.
                    self._last_nonfinite_repaired = True
                    sigma_raw = math.inf
                sigma_pad = min(0.14, sigma_raw)
                m_pad = self.dynamic_margin_base + sigma_pad
                r_safe = self.r_circle + rad + m_pad
                d_o = math.hypot(xb, yb)
                if not (math.isfinite(d_o) and math.isfinite(r_safe * r_safe)):
                    self._last_obstacle_unplaceable = True
                    continue
                if d_o - r_safe <= 2.20:
                    ex_f = self.l_f - xb
                    ex_r = -self.l_r - xb
                    if not (math.isfinite(ex_f * ex_f + yb * yb) and math.isfinite(ex_r * ex_r + yb * yb)):
                        self._last_obstacle_unplaceable = True
                        continue
                    extra_obs.append(
                        (xb, yb, vxb, vyb, r_safe, aodt_dyn, self.p_delta_dynamic, self.a_o_max_dynamic, 1))
                    has_dyn = True
                    front_app_i = (xb > l_f_val) and (((xb - l_f_val) * vxb + yb * vyb) < 0.0)
                    dot_app = xb * vxb + yb * vyb
                    lat_exit_i = False
                    cpa_ov_i: Optional[Tuple[float, float]] = None
                    if (d_o <= r_safe + 1.20) and (spd_v > 0.05) and (dot_app < 0.0):
                        inv_spd = 1.0 / spd_v
                        ux_d = vxb * inv_spd
                        uy_d = vyb * inv_spd
                        d_lat_d = xb * uy_d - yb * ux_d
                        abs_d_lat_d = abs(d_lat_d)
                        if (abs_d_lat_d > 0.02) and (abs_d_lat_d < r_safe + 0.25):
                            exit_align_i = (d_lat_d * (-uy_d)) / abs_d_lat_d
                            if exit_align_i > 0.20:
                                lat_exit_i = True
                                dyn_block_reverse = True
                                if exit_align_i > 0.25:
                                    t_cpa0 = min(0.6, max(0.0, -dot_app / max(spd_v * spd_v, 1e-4)))
                                    av_cpa_i = -2.0 * t_cpa0 * d_lat_d * (-uy_d)
                                    cpa_ov_i = (av_cpa_i, r_safe - 0.03)
                    dyn_rear_aw_zero_flags.append(front_app_i or lat_exit_i)
                    dyn_cpa_av_override.append(cpa_ov_i)
                    if d_o < best_dyn_d and (dot_app < 0.0 or (d_o - r_safe) < 0.20):
                        rvx = vxb - 0.12
                        t_cpa = max(0.0, min(1.5, -(xb * rvx + yb * vyb) / max(rvx * rvx + vyb * vyb, 1e-6)))
                        best_dyn_d = d_o
                        best_dyn_ycpa = yb + vyb * t_cpa
        self._last_dyn_threat_ycpa = best_dyn_ycpa
        self._last_has_dyn = has_dyn
        self._last_dyn_block_reverse = dyn_block_reverse
        return has_dyn, dyn_rear_aw_zero_flags, dyn_cpa_av_override

    def _bc_assemble_rows(
        self,
        use_near_latch: bool,
        dt_use: float,
        static_pts: np.ndarray,
        aodt_static: float,
        extra_obs: List[Tuple[float, float, float, float, float, float, float, float, int]],
        dyn_rear_aw_zero_flags: List[bool],
        dyn_cpa_av_override: List[Optional[Tuple[float, float]]],
    ) -> Tuple[np.ndarray, float, float]:
        """Assemble front rows followed by rear rows in a single coefficient matrix."""
        obstacles = [
            (x, y, 0.0, 0.0, self.r_safe_static, aodt_static, self.p_delta_static, 0.0, 0)
            for x, y in static_pts.tolist()
        ]
        obstacles.extend(extra_obs)
        n_stat = len(static_pts)
        n_obs = len(obstacles)
        dyn_start = n_obs - len(dyn_rear_aw_zero_flags)
        stat_end = n_stat + sum(item[8] == 0 for item in extra_obs)
        min_h_static = min_h_dynamic = math.inf
        rows = []
        static_distances = []
        vw_term = abs(self.v_max * self.w_max)
        w2_term = self.w_max * self.w_max
        for rear, offset in enumerate((self.l_f, -self.l_r)):
            base_rate = 2.0 * self.slip_margin_mps + (vw_term + abs(offset) * w2_term) * dt_use
            floor = ((self.v_max + abs(offset) * self.w_max + self.a_o_max_dynamic * dt_use)
                     * dt_use + self.dynamic_graze_buffer_m)
            distances = []
            for i, (x, y, vx, vy, radius, alpha_dt, penalty, accel, category) in enumerate(obstacles):
                dx = offset - x
                d2 = dx * dx + y * y
                d = math.sqrt(d2)
                h = d2 - radius * radius
                av, aw = -2.0 * dx, 2.0 * offset * y
                margin = d * base_rate
                rhs = alpha_dt * h
                if category == 1:
                    # Empirical dynamic grazing floor in m²/s (#43, #49 R9).
                    margin = max(d * (base_rate + accel * dt_use), floor)
                    rhs -= 2.0 * (dx * vx - y * vy)
                    j = i - dyn_start
                    override = dyn_cpa_av_override[j]
                    if override is not None and d > override[1]:
                        av = override[0]
                    if rear and dyn_rear_aw_zero_flags[j]:
                        aw = 0.0
                    min_h_dynamic = min(min_h_dynamic, h)
                elif category == 0:
                    min_h_static = min(min_h_static, h)
                    distances.append(d)
                    if use_near_latch and rear and i < n_stat and self.v_min < 0.0 and dx > 0.0 and abs(y) <= 0.105:
                        self._last_rear_min_m = min(self._last_rear_min_m, d + self.l_r + self.lidar_offset_x)
                rows.append((av, aw, rhs - margin, penalty if rear else penalty * self.front_circle_priority))
            static_distances.append(distances)

        coefficients = np.asarray(rows, dtype=np.float64)
        if min_h_static < 0.0:
            static = np.asarray(obstacles[:stat_end])
            self._bc_singularity_damping(
                n_obs, static[:, 0], static[:, 1], static[:, 4], coefficients[:, 3], stat_end,
                np.asarray(static_distances[0]), np.asarray(static_distances[1]),
            )
        return coefficients, min_h_static, min_h_dynamic

    def _bc_singularity_damping(
        self,
        n_obs: Any,
        xb_arr: np.ndarray,
        yb_arr: np.ndarray,
        rsafe_arr: np.ndarray,
        p_vec: np.ndarray,
        stat_end: Any,
        d_front_stat: np.ndarray,
        d_rear_stat: np.ndarray,
    ) -> None:
        """Relax the rear slack weights of static rows near the lateral 2-circle singularity."""
        xb_s = xb_arr[:stat_end]
        yb_s = yb_arr[:stat_end]
        rs_s = rsafe_arr[:stat_end]
        d_min_s = np.minimum(d_front_stat, d_rear_stat)
        cand = (np.abs(yb_s) > 0.03) & (d_min_s < rs_s)
        if np.any(cand):
            d_max_s = np.maximum(d_front_stat, d_rear_stat)
            s_viol = np.clip((rs_s - d_min_s) / 0.002, 0.0, 1.0)
            s_front_near = np.clip((rs_s + 0.035 - d_front_stat) / 0.020, 0.0, 1.0)
            s_both = np.clip((rs_s + 0.030 - d_max_s) / 0.025, 0.0, 1.0)
            s_along = (
                np.clip((xb_s + self.l_r + 0.015) / 0.020, 0.0, 1.0)
                * np.clip((self.l_f + 0.040 - xb_s) / 0.025, 0.0, 1.0)
            )
            det = 4.0 * np.abs(yb_s * xb_s) * (self.l_f + self.l_r)
            det_ref = 4.0 * np.maximum(np.abs(yb_s), 0.10) * 0.050 * (self.l_f + self.l_r)
            s_det = np.clip(1.0 - det / np.maximum(det_ref, 1e-9), 0.0, 1.0)
            s_sing = np.where(
                cand,
                np.maximum(s_viol * s_both * s_det, s_viol * s_front_near * s_along),
                0.0,
            )
            sing_max = float(np.max(s_sing))
            if sing_max > 0.0:
                p_vec[n_obs : n_obs + stat_end] *= 1.0 - 0.95 * s_sing
                self._last_lateral_singularity = sing_max

    def filter(
        self,
        v_nom: float,
        w_nom: float,
        rx: float = 0.0,
        ry: float = 0.0,
        rth: float = 0.0,
        dt: Optional[float] = None,
        scan_ranges: Optional[Union[Sequence[float], np.ndarray]] = None,
        angle_min: float = 0.0,
        angle_increment: Optional[float] = None,
        scan_pts_sensor: Optional[np.ndarray] = None,
        scan_pose: Optional[Tuple[float, float, float]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        ch1_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        ch2_hazards: Optional[Sequence[Tuple[Any, ...]]] = None,
        lifo_waypoints: Optional[Sequence[Any]] = None,
        safe_escape_wp: Optional[Tuple[float, float]] = None,
        update_stats: bool = True,
        prefer_no_reverse: bool = False,
        suppress_tangential_steer: bool = False,
        now_sec: Optional[float] = None,
        rays: Optional[Tuple[Any, Any, Any]] = None,
    ) -> CBFResult:
        """
        Filter nominal command (v_nom, w_nom) through the 2-Circle Soft-CBF-QP safety shield.

        rays: where the beams of scan_ranges start and point, see build_constraints().

        now_sec: caller clock (ROS/sim time, seconds). When given, the per-tick memories (previous
        command for rate/slew bounds, reverse hysteresis, tangential-steer sign) are used only if the
        previous filter() call was at most 2.5 control periods (2.5 * dt) earlier; otherwise they are
        ignored as stale.

        Non-finite inputs fail safe (result.nonfinite_input = True): a NaN/inf command, pose, dt
        (or dt <= 0), scan angle_min/angle_increment, or an obstacle whose position/radius is
        non-finite (or overflows squared distance), returns a stop (0, 0); a NaN/inf/overflowing
        dynamic-obstacle velocity or non-finite covariance is replaced by a conservative value, and a
        NaN/inf MQ-2 escape or LIFO waypoint is skipped (the escape then takes another LIFO waypoint,
        the radial target or the straight-ahead target, so it always has one). LiDAR NaN/inf ranges
        are ordinary no-return rays and are filtered as before.

        ch2_hazards: world-frame (x, y, r, is_gas, is_local_mq2) entries. is_gas lets the MQ-2 LIFO
        escape replace the zone's Ch2 row deep inside it; is_local_mq2 marks an onboard MQ-2 trigger.
        Missing flags are False, so a bare (x, y, r) zone always keeps its ordinary Ch2 row.
        """
        t0 = time.perf_counter()

        v_in = float(v_nom)
        w_in = float(w_nom)
        dt_val = self.dt_default if dt is None else float(dt)
        if not (
            math.isfinite(v_in)
            and math.isfinite(w_in)
            and math.isfinite(float(rx))
            and math.isfinite(float(ry))
            and math.isfinite(float(rth))
            and math.isfinite(dt_val)
            and dt_val > 0.0
        ):
            return self._fail_safe_stop(
                t0, v_in, w_in, (dt_val if (math.isfinite(dt_val) and dt_val > 0.0) else None), update_stats, now_sec
            )
        if scan_pts_sensor is None and scan_ranges is not None and len(scan_ranges) > 0:
            if not _scan_angles_finite(len(scan_ranges), angle_min, angle_increment):
                return self._fail_safe_stop(t0, v_in, w_in, dt_val, update_stats, now_sec)

        if update_stats and now_sec is not None and self._last_filter_sec is not None and not (
                0.0 <= float(now_sec) - self._last_filter_sec <= 2.5 * dt_val):
            self._near_pose = None      # it may have driven on in the meantime: no jump of the odometry

        saved_state = None
        if not update_stats:
            saved_state = (
                self._last_obstacle_unplaceable,
                self._last_nonfinite_repaired,
                self._last_rear_min_m,
                self._last_dyn_threat_ycpa,
                self._last_has_dyn,
                self._last_dyn_block_reverse,
                self._last_lateral_singularity,
            )

        try:
            (
                A,
                b_vec,
                p_vec,
                min_h_static,
                min_h_dynamic,
                min_h_gas,
                mq2_escape_active,
                mq2_escape_target,
            ) = self.build_constraints(
                rx=rx,
                ry=ry,
                rth=rth,
                dt=dt_val,
                scan_ranges=scan_ranges,
                angle_min=angle_min,
                angle_increment=angle_increment,
                scan_pts_sensor=scan_pts_sensor,
                scan_pose=scan_pose,
                dynamic_obstacles=dynamic_obstacles,
                ch1_obstacles=ch1_obstacles,
                ch2_hazards=ch2_hazards,
                lifo_waypoints=lifo_waypoints,
                safe_escape_wp=safe_escape_wp,
                use_near_latch=update_stats,
                rays=rays,
            )
            obstacle_unplaceable = self._last_obstacle_unplaceable
            nonfinite_repaired = self._last_nonfinite_repaired
            dyn_block_reverse = self._last_dyn_block_reverse
            sing_max = float(self._last_lateral_singularity)
        finally:
            if saved_state is not None:
                (
                    self._last_obstacle_unplaceable,
                    self._last_nonfinite_repaired,
                    self._last_rear_min_m,
                    self._last_dyn_threat_ycpa,
                    self._last_has_dyn,
                    self._last_dyn_block_reverse,
                    self._last_lateral_singularity,
                ) = saved_state

        if obstacle_unplaceable:
            return self._fail_safe_stop(t0, v_in, w_in, dt_val, update_stats, now_sec)

        v_eff = v_in
        w_eff = w_in
        if mq2_escape_active and mq2_escape_target is not None:
            v_eff, w_eff = self._compute_mq2_escape_nominal(
                rx=float(rx),
                ry=float(ry),
                rth=float(rth),
                target_xy=mq2_escape_target,
            )

        u_nom_buf = self._u_nom_buf
        u_nom_buf[0] = v_eff
        u_nom_buf[1] = w_eff

        # Reverse is blocked (v >= 0) in two cases:
        #  - a laterally exiting dynamic obstacle (_last_dyn_block_reverse): always, even with a breached
        #    barrier, because the obstacle passes behind the robot and backing up re-enters its path;
        #  - prefer_no_reverse (verified crossing HOLD/DASH): only while no barrier is breached
        #    (min_h_dynamic >= 0 and min_h_static >= -0.002); otherwise full reverse stays available.
        block_rev_step = (
            dyn_block_reverse
            or (
                bool(prefer_no_reverse)
                and (min_h_dynamic >= 0.0)
                and (min_h_static >= -0.002)
            )
        )
        u_lo_step = self._u_lo_zero if (block_rev_step and self.v_min < 0.0) else self._u_lo
        v_min_step = 0.0 if (block_rev_step and self.v_min < 0.0) else self.v_min

        if not update_stats:
            return self._filter_probe(
                v_nom, w_nom, t0, A, b_vec, p_vec, min_h_static, min_h_dynamic, min_h_gas, mq2_escape_active,
                mq2_escape_target, nonfinite_repaired, v_eff, w_eff, u_nom_buf, u_lo_step, v_min_step, sing_max
            )

        (
            u_lo_use, u_hi_use, has_nom_viol, w_eff, u_opt, iters, kkt_res, max_slack, sum_slack_sq, n_act
        ) = self._filter_solve(
            dt, suppress_tangential_steer, now_sec, A, b_vec, p_vec, min_h_static, min_h_dynamic, mq2_escape_active,
            v_eff, w_eff, u_nom_buf, u_lo_step, v_min_step, sing_max
        )

        if not math.isfinite(kkt_res):
            return self._fail_safe_stop(t0, v_in, w_in, dt_val, update_stats, now_sec)

        self._last_A = A
        self._last_b = b_vec
        self._last_u_lo = u_lo_use.copy()
        self._last_u_hi = u_hi_use.copy()

        solve_ms = (time.perf_counter() - t0) * 1000.0
        v_out = float(u_opt[0])
        w_out = float(u_opt[1])
        if update_stats:
            if v_out < -self.chatter_deadband_mps:
                self._rev_hyst_ticks = self.reverse_hysteresis_ticks
            elif self._rev_hyst_ticks > 0:
                self._rev_hyst_ticks -= 1
            if not has_nom_viol and min_h_dynamic >= 0.15:
                self._last_tan_sign = 0.0
        interv_norm = math.hypot(v_out - float(v_nom), w_out - float(w_nom))
        intervened = (interv_norm > 1e-4) or mq2_escape_active

        res = CBFResult(
            v=v_out,
            w=w_out,
            v_nom=v_eff,
            w_nom=w_eff,
            intervened=intervened,
            intervention_norm=interv_norm,
            num_constraints=int(A.shape[0]),
            num_active_constraints=n_act,
            max_slack=max_slack,
            sum_slack_sq=sum_slack_sq,
            min_h_static=min_h_static,
            min_h_dynamic=min_h_dynamic,
            min_h_gas=min_h_gas,
            pdas_iters=iters,
            kkt_residual=kkt_res,
            mq2_escape_active=mq2_escape_active,
            mq2_escape_target=mq2_escape_target,
            solve_time_ms=solve_ms,
            lateral_singularity=sing_max,
            nonfinite_input=nonfinite_repaired,
        )

        if update_stats:
            self._update_chatter_stats(res)
        return res

    def _filter_probe(
        self,
        v_nom: float,
        w_nom: float,
        t0: float,
        A: np.ndarray,
        b_vec: np.ndarray,
        p_vec: np.ndarray,
        min_h_static: float,
        min_h_dynamic: float,
        min_h_gas: float,
        mq2_escape_active: bool,
        mq2_escape_target: Optional[Tuple[float, float]],
        nonfinite_repaired: bool,
        v_eff: float,
        w_eff: float,
        u_nom_buf: np.ndarray,
        u_lo_step: np.ndarray,
        v_min_step: float,
        sing_max: float,
    ) -> CBFResult:
        """update_stats=False: solve the QP with the stateless angular weight, leaving the step statistics alone."""
        ww_stateless = self.w_w
        if sing_max > 0.0 and A.shape[0] > 0:
            v_clip = self.v_max if v_eff > self.v_max else (v_min_step if v_eff < v_min_step else v_eff)
            w_clip = self.w_max if w_eff > self.w_max else (-self.w_max if w_eff < -self.w_max else w_eff)
            u_nom_buf[0] = v_clip
            u_nom_buf[1] = w_clip
            if bool((A @ u_nom_buf > b_vec).any()):
                ww_stateless = self.w_w + 0.60 * sing_max
                u_nom_buf[0] = v_eff
                u_nom_buf[1] = (self.w_w * w_eff) / ww_stateless
            else:
                u_nom_buf[0] = v_eff
                u_nom_buf[1] = w_eff
        u_opt, iters, kkt_res, max_slack, sum_slack_sq, n_act = solve_soft_cbf_qp_pdas(
            u_nom=u_nom_buf,
            A=A,
            b=b_vec,
            p_delta=p_vec,
            w_v=self.w_v,
            w_w=ww_stateless,
            u_lo=u_lo_step,
            u_hi=self._u_hi,
            max_iters=self.max_pdas_iters,
            kkt_tol=self.kkt_tol,
        )
        if not math.isfinite(kkt_res):
            return self._fail_safe_stop(t0, v_eff, w_eff, None, False, None)
        solve_ms = (time.perf_counter() - t0) * 1000.0
        v_out = float(u_opt[0])
        w_out = float(u_opt[1])
        interv_norm = math.hypot(v_out - float(v_nom), w_out - float(w_nom))
        intervened = (interv_norm > 1e-4) or mq2_escape_active
        return CBFResult(
            v=v_out,
            w=w_out,
            v_nom=v_eff,
            w_nom=w_eff,
            intervened=intervened,
            intervention_norm=interv_norm,
            num_constraints=int(A.shape[0]),
            num_active_constraints=n_act,
            max_slack=max_slack,
            sum_slack_sq=sum_slack_sq,
            min_h_static=min_h_static,
            min_h_dynamic=min_h_dynamic,
            min_h_gas=min_h_gas,
            pdas_iters=iters,
            kkt_residual=kkt_res,
            mq2_escape_active=mq2_escape_active,
            mq2_escape_target=mq2_escape_target,
            solve_time_ms=solve_ms,
            lateral_singularity=sing_max,
            nonfinite_input=nonfinite_repaired,
        )

    def _filter_solve(
        self,
        dt: Optional[float],
        suppress_tangential_steer: bool,
        now_sec: Optional[float],
        A: np.ndarray,
        b_vec: np.ndarray,
        p_vec: np.ndarray,
        min_h_static: float,
        min_h_dynamic: float,
        mq2_escape_active: bool,
        v_eff: float,
        w_eff: float,
        u_nom_buf: np.ndarray,
        u_lo_step: np.ndarray,
        v_min_step: float,
        sing_max: float,
    ) -> Tuple[np.ndarray, np.ndarray, bool, float, np.ndarray, int, float, float, float, int]:
        """Input bounds, the nominal-violation test and the PDAS QP solve of one updating control step."""
        u_lo_use = u_lo_step
        u_hi_use = self._u_hi
        wv_use = self.w_v
        ww_use = self.w_w

        prev_hist_valid = self._advance_tick_clock(now_sec, dt)

        # Fast-path check: keep exact zero intervention inside safe interior when not in hysteresis
        has_nom_viol = False
        if A.shape[0] > 0:
            v_clip = self.v_max if v_eff > self.v_max else (v_min_step if v_eff < v_min_step else v_eff)
            w_clip = self.w_max if w_eff > self.w_max else (-self.w_max if w_eff < -self.w_max else w_eff)
            u_nom_buf[0] = v_clip
            u_nom_buf[1] = w_clip
            has_nom_viol = bool((A @ u_nom_buf > b_vec).any())
            u_nom_buf[0] = v_eff
            u_nom_buf[1] = w_eff

        hyst_active = False
        if self._rev_hyst_ticks > 0:
            if min_h_dynamic >= 0.015 and min_h_static >= 0.005:
                self._rev_hyst_ticks = 0
            else:
                hyst_active = True

        if has_nom_viol or hyst_active:
            v_lo_eff = v_min_step
            v_hi_eff = self.v_max
            w_lo_eff = -self.w_max
            w_hi_eff = self.w_max

            # 1) Block backing into a close rear static wall/corner (cached in build_constraints)
            if v_lo_eff < 0.0 and self.rear_reverse_block_m > 0.0 and self._last_rear_min_m < self.rear_reverse_block_m:
                v_lo_eff = 0.0

            # 2) Tangential steering preference for nearby/approaching dynamic obstacles (cached in build_constraints)
            best_ycpa = self._last_dyn_threat_ycpa
            if (
                (not suppress_tangential_steer)
                and self.tangential_steer_gain > 0.0
                and best_ycpa is not None
                and not mq2_escape_active
            ):
                if abs(best_ycpa) < 0.06 and self._last_tan_sign != 0.0:
                    tan_sign = self._last_tan_sign
                else:
                    tan_sign = -1.0 if best_ycpa >= 0.0 else 1.0
                    self._last_tan_sign = tan_sign
                w_tan = tan_sign * min(self.w_max, self.tangential_steer_gain)
                w_eff = max(-self.w_max, min(self.w_max, 0.35 * w_eff + 0.65 * w_tan))

            # 3) Forward-reverse hysteresis: hold v <= 0 for 1 tick while barrier is still deeply active
            if hyst_active and v_hi_eff > 0.0:
                v_hi_eff = 0.0

            # 4) Analytic velocity-rate damping & lateral-singularity angular-reversal hysteresis:
            #    - Dynamic obstacles keep (rate_penalty_v, rate_penalty_w).
            #    - Static obstacles apply rate_penalty_w_static on w (leaving crisp linear wall braking).
            #    - Inside a 2-Circle lateral singularity (sing_max > 0), add stronger angular/linear rate
            #      damping and smooth per-tick slew bounds to prevent +/-w_max limit-cycle reversals.
            lv = 0.0
            lw = 0.0
            if prev_hist_valid and self._prev_v is not None and self._prev_w is not None:
                if self._last_has_dyn:
                    lv = max(lv, self.rate_penalty_v)
                    lw = max(lw, self.rate_penalty_w)
                if has_nom_viol:
                    lw = max(lw, self.rate_penalty_w_static)
                if sing_max > 0.0:
                    lw = max(lw, self.rate_penalty_w_static + self.singularity_rate_w * sing_max)
                if (sing_max > 0.15) or (has_nom_viol and min_h_static < 0.0 and not self._last_has_dyn):
                    if sing_max > 0.15:
                        lv = max(lv, self.singularity_rate_v * sing_max)
                    dw_cap = max(0.18, 0.28 - 0.10 * sing_max)
                    w_lo_eff = max(w_lo_eff, self._prev_w - dw_cap)
                    w_hi_eff = min(w_hi_eff, self._prev_w + dw_cap)
                    if w_lo_eff > w_hi_eff:
                        w_mid = min(self.w_max, max(-self.w_max, self._prev_w))
                        w_lo_eff = w_mid
                        w_hi_eff = w_mid
                    if sing_max > 0.15:
                        # The v slew box is a hard limit while the CBF rows are soft, so it must keep
                        # v = 0 reachable; otherwise it forces forward motion into a breached barrier.
                        dv_cap = 0.06
                        v_lo_cand = max(v_lo_eff, min(self._prev_v - dv_cap, 0.0))
                        v_hi_cand = min(v_hi_eff, max(self._prev_v + dv_cap, 0.0))
                        if v_lo_cand <= v_hi_cand:
                            v_lo_eff = v_lo_cand
                            v_hi_eff = v_hi_cand
                if lv > 0.0:
                    wv_use = self.w_v + lv
                    u_nom_buf[0] = (self.w_v * v_eff + lv * self._prev_v) / wv_use
                else:
                    u_nom_buf[0] = v_eff
                if lw > 0.0:
                    ww_use = self.w_w + lw
                    u_nom_buf[1] = (self.w_w * w_eff + lw * self._prev_w) / ww_use
                else:
                    u_nom_buf[1] = w_eff
            elif sing_max > 0.0 and has_nom_viol:
                ww_use = self.w_w + 0.60 * sing_max
                u_nom_buf[0] = v_eff
                u_nom_buf[1] = (self.w_w * w_eff) / ww_use
            else:
                u_nom_buf[0] = v_eff
                u_nom_buf[1] = w_eff

            u_lo_use = self._u_lo_buf
            u_lo_use[0] = v_lo_eff
            u_lo_use[1] = w_lo_eff
            u_hi_use = self._u_hi_buf
            u_hi_use[0] = v_hi_eff
            u_hi_use[1] = w_hi_eff

            u_opt, iters, kkt_res, max_slack, sum_slack_sq, n_act = solve_soft_cbf_qp_pdas(
                u_nom=u_nom_buf,
                A=A,
                b=b_vec,
                p_delta=p_vec,
                w_v=wv_use,
                w_w=ww_use,
                u_lo=u_lo_use,
                u_hi=u_hi_use,
                max_iters=self.max_pdas_iters,
                kkt_tol=self.kkt_tol,
            )
        else:
            u_lo_use = u_lo_step
            u_hi_use = self._u_hi
            u_opt, iters, kkt_res, max_slack, sum_slack_sq, n_act = solve_soft_cbf_qp_pdas(
                u_nom=u_nom_buf,
                A=A,
                b=b_vec,
                p_delta=p_vec,
                w_v=self.w_v,
                w_w=self.w_w,
                u_lo=u_lo_use,
                u_hi=u_hi_use,
                max_iters=self.max_pdas_iters,
                kkt_tol=self.kkt_tol,
            )
        return u_lo_use, u_hi_use, has_nom_viol, w_eff, u_opt, iters, kkt_res, max_slack, sum_slack_sq, n_act

    def _advance_tick_clock(self, now_sec: Optional[float], dt: Optional[float]) -> bool:
        """
        Per-tick memories are only valid across consecutive control ticks. When the caller supplies
        its clock and the previous call is more than 2.5 control periods old (the controller ran other
        states in between, or time jumped back), drop them so the shield behaves like a fresh one.
        Returns whether the previous-command memory (_prev_v, _prev_w) may be used this tick.
        """
        if now_sec is None:
            return True
        t_now = float(now_sec)
        t_last = self._last_filter_sec
        self._last_filter_sec = t_now
        max_age = 2.5 * float(self.dt_default if dt is None else dt)
        if t_last is None or not (0.0 <= t_now - t_last <= max_age):
            self._rev_hyst_ticks = 0
            self._last_tan_sign = 0.0
            return False
        return True

    def _fail_safe_stop(
        self,
        t0: float,
        v_nom: float,
        w_nom: float,
        dt: Optional[float],
        update_stats: bool,
        now_sec: Optional[float],
    ) -> CBFResult:
        """
        R5 fail-safe for a tick whose barriers cannot be evaluated (non-finite command, pose, or
        obstacle position/radius): command a stop. The recheck box of enforce_post_deadzone_safety()
        is pinned to zero so a deadzone pass cannot clamp the stop back into motion.
        """
        if update_stats:
            self._near_pose = None
            self._last_A = np.empty((0, 2), dtype=np.float64)
            self._last_b = np.empty((0,), dtype=np.float64)
            self._last_u_lo = np.zeros(2, dtype=np.float64)
            self._last_u_hi = np.zeros(2, dtype=np.float64)
        res = CBFResult(
            v=0.0,
            w=0.0,
            v_nom=v_nom,
            w_nom=w_nom,
            intervened=True,
            intervention_norm=math.hypot(v_nom, w_nom),
            num_constraints=0,
            num_active_constraints=0,
            max_slack=0.0,
            sum_slack_sq=0.0,
            min_h_static=math.nan,
            min_h_dynamic=math.nan,
            min_h_gas=math.nan,
            pdas_iters=0,
            kkt_residual=math.inf,
            mq2_escape_active=False,
            mq2_escape_target=None,
            solve_time_ms=(time.perf_counter() - t0) * 1000.0,
            nonfinite_input=True,
        )
        if update_stats:
            # A fail-safe tick is a control tick: advance the clock, drop directional/hysteresis
            # memories (consecutive stops must not keep pre-stop memories alive), and record stop.
            self._advance_tick_clock(now_sec, dt)
            self._rev_hyst_ticks = 0
            self._last_tan_sign = 0.0
            self._update_chatter_stats(res)
        return res

    def enforce_post_deadzone_safety(
        self,
        v_dz: float,
        w_dz: float,
        v_cbf: float,
        w_cbf: float,
    ) -> Tuple[float, float]:
        """
        Re-verify a motor-deadzone-compensated command (v_dz, w_dz) against the most recent
        CBF linear inequalities (A u <= b) and step box limits [u_lo, u_hi].
        Guarantees apply_motor_deadzone() never violates active CBF barriers or dynamic v_min/v_max bounds.
        """
        v_c = float(v_cbf)
        w_c = float(w_cbf)
        v_out = float(v_dz)
        w_out = float(w_dz)
        if not (math.isfinite(v_out) and math.isfinite(w_out) and math.isfinite(v_c) and math.isfinite(w_c)):
            return 0.0, 0.0

        u_lo = self._last_u_lo if self._last_u_lo is not None else self._u_lo
        u_hi = self._last_u_hi if self._last_u_hi is not None else self._u_hi
        lo0, lo1 = float(u_lo[0]), float(u_lo[1])
        hi0, hi1 = float(u_hi[0]), float(u_hi[1])

        v_out = min(hi0, max(lo0, v_out))
        w_out = min(hi1, max(lo1, w_out))

        A = self._last_A
        b = self._last_b
        if A is None or b is None or A.shape[0] == 0:
            return v_out, w_out

        # Row-wise tolerance: a candidate may not worsen ANY row beyond what the CBF output already had.
        # (Comparing only the single largest violation let slack on one row hide a new violation on another.)
        row_tol = A[:, 0] * v_c + A[:, 1] * w_c - b
        np.maximum(row_tol, 0.0, out=row_tol)
        row_tol += 1e-6

        def _no_worse(vv: float, ww: float) -> bool:
            return bool(np.all(A[:, 0] * vv + A[:, 1] * ww - b <= row_tol))

        if _no_worse(v_out, w_out):
            return v_out, w_out

        # Deadzone boost/zeroing increased CBF constraint violation: evaluate safe bounded fallbacks
        candidates = (
            (min(hi0, max(lo0, 0.0)), w_out),
            (v_out, min(hi1, max(lo1, 0.0))),
            (min(hi0, max(lo0, 0.0)), min(hi1, max(lo1, 0.0))),
            (min(hi0, max(lo0, v_c)), min(hi1, max(lo1, w_c))),
        )
        best_cand: Optional[Tuple[float, float]] = None
        best_dist = math.inf
        for cand_v, cand_w in candidates[:2]:
            if _no_worse(cand_v, cand_w):
                d = math.hypot(cand_v - v_c, cand_w - w_c)
                if d < best_dist:
                    best_dist = d
                    best_cand = (cand_v, cand_w)
        if best_cand is not None:
            return best_cand
        for cand_v, cand_w in candidates[2:]:
            if _no_worse(cand_v, cand_w):
                return cand_v, cand_w
        return min(hi0, max(lo0, v_c)), min(hi1, max(lo1, w_c))
