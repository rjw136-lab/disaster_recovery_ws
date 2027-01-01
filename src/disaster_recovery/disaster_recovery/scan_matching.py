"""2-D ICP scan matching and the consecutive-scan velocity estimate built on it."""
import math
from typing import Optional, Tuple

import numpy as np

from disaster_recovery import recovery_math


def icp_match_2d(
    src_pts,
    dst_pts,
    initial_guess=(0.0, 0.0, 0.0),
    max_iters=10,
    inlier_thresh=0.35,
    min_inliers=15,
    max_points=120,
    return_stats=False,
    eval_inlier_thresh=None,
):
    """
    Fast 2D Iterative Closest Point algorithm.
    Finds rigid transformation (dx, dy, dtheta) that aligns src_pts onto dst_pts.
    Both point clouds are uniformly stride-subsampled to at most `max_points`
    points so the N x M correspondence search stays bounded in the control loop.
    When `return_stats=True`, returns a 5-tuple `(dx, dy, theta, success, stats)`
    containing `num_inliers`, `num_points`, `inlier_ratio`, and `mean_err`.
    """
    if src_pts is None or dst_pts is None:
        empty_stats = {"num_inliers": 0, "num_points": 0, "inlier_ratio": 0.0, "mean_err": 99.0}
        return (0.0, 0.0, 0.0, False, empty_stats) if return_stats else (0.0, 0.0, 0.0, False)
    if len(src_pts) < min_inliers or len(dst_pts) < min_inliers:
        empty_stats = {"num_inliers": 0, "num_points": int(len(src_pts)), "inlier_ratio": 0.0, "mean_err": 99.0}
        return (0.0, 0.0, 0.0, False, empty_stats) if return_stats else (0.0, 0.0, 0.0, False)
    if max_points > 0 and len(src_pts) > max_points:
        src_pts = src_pts[:: max(1, len(src_pts) // max_points)][: max_points]
    if max_points > 0 and len(dst_pts) > max_points:
        dst_pts = dst_pts[:: max(1, len(dst_pts) // max_points)][: max_points]

    dx0, dy0, dth0 = initial_guess
    c0, s0 = math.cos(dth0), math.sin(dth0)
    R = np.array([[c0, -s0], [s0, c0]], dtype=np.float32)
    t = np.array([dx0, dy0], dtype=np.float32)
    cur_pts = (src_pts @ R.T) + t

    for _ in range(max_iters):
        # dx*dx + dy*dy gives the same bits as summing the squared (N, M, 2) difference over its last axis, about
        # 9x faster for 120 x 120 points: that reduction over a length-2 axis took most of the ICP time.
        dx = cur_pts[:, 0, np.newaxis] - dst_pts[np.newaxis, :, 0]
        dy = cur_pts[:, 1, np.newaxis] - dst_pts[np.newaxis, :, 1]
        dist_sq = dx * dx + dy * dy
        indices = np.argmin(dist_sq, axis=1)
        min_dists = np.sqrt(dist_sq[np.arange(len(cur_pts)), indices])

        inliers = min_dists < inlier_thresh
        num_inliers = int(np.sum(inliers))
        if num_inliers < min_inliers:
            break

        p_src = cur_pts[inliers]
        p_dst = dst_pts[indices[inliers]]

        c_src = np.mean(p_src, axis=0)
        c_dst = np.mean(p_dst, axis=0)

        H = (p_src - c_src).T @ (p_dst - c_dst)
        U, S, Vt = np.linalg.svd(H)
        R_step = Vt.T @ U.T
        if np.linalg.det(R_step) < 0:
            Vt[-1, :] *= -1
            R_step = Vt.T @ U.T
        t_step = c_dst - (c_src @ R_step.T)

        cur_pts = (cur_pts @ R_step.T) + t_step
        R = R_step @ R
        t = (t @ R_step.T) + t_step

        if np.linalg.norm(t_step) < 1e-4 and abs(np.arctan2(R_step[1, 0], R_step[0, 0])) < 1e-4:
            break

    theta = float(np.arctan2(R[1, 0], R[0, 0]))
    dx = cur_pts[:, 0, np.newaxis] - dst_pts[np.newaxis, :, 0]
    dy = cur_pts[:, 1, np.newaxis] - dst_pts[np.newaxis, :, 1]
    dist_sq = dx * dx + dy * dy
    min_dists = np.sqrt(np.min(dist_sq, axis=1))
    eval_thresh = float(inlier_thresh if eval_inlier_thresh is None else eval_inlier_thresh)
    inliers = min_dists < eval_thresh
    num_inliers = int(np.sum(inliers))
    num_points = int(len(cur_pts))
    inlier_ratio = float(num_inliers) / float(max(1, num_points))
    mean_err = float(np.mean(min_dists[inliers])) if num_inliers >= min_inliers else 99.0

    success = (num_inliers >= min_inliers) and (mean_err < 0.15)
    if return_stats:
        stats = {
            "num_inliers": num_inliers,
            "num_points": num_points,
            "inlier_ratio": inlier_ratio,
            "mean_err": mean_err,
        }
        return float(t[0]), float(t[1]), theta, success, stats
    return float(t[0]), float(t[1]), theta, success


def estimate_scan_velocity_icp(
    prev_pts: Optional[np.ndarray],
    cur_pts: Optional[np.ndarray],
    dt: float,
    prev_vw: Tuple[float, float] = (0.0, 0.0),
    eig_ratio_thresh: float = 0.04,
) -> Tuple[float, float, bool]:
    """
    Stage 0.3 consecutive-scan 2D ICP velocity estimator with geometric degeneracy detection.
    Returns (v_scan_mps, w_scan_rps, icp_degenerate).
    Falls back to prev_vw with icp_degenerate=True in featureless corridors (lam_min / lam_max < thresh).
    """
    v_fb, w_fb = float(prev_vw[0]), float(prev_vw[1])
    if prev_pts is None or cur_pts is None or dt < 0.03 or dt > 0.60:
        return v_fb, w_fb, True
    if len(prev_pts) < 20 or len(cur_pts) < 20:
        return v_fb, w_fb, True

    # Geometric conditioning check via 2D point-cloud covariance eigenvalue ratio
    centered = cur_pts - np.mean(cur_pts, axis=0, keepdims=True)
    cov = (centered.T @ centered) / float(max(1, len(cur_pts)))
    tr = float(cov[0, 0] + cov[1, 1])
    det = float(cov[0, 0] * cov[1, 1] - cov[0, 1] * cov[1, 0])
    disc = math.sqrt(max(0.0, 0.25 * tr * tr - det))
    lam_max = 0.5 * tr + disc
    lam_min = max(0.0, 0.5 * tr - disc)
    if lam_max < 1e-4 or (lam_min / lam_max) < float(eig_ratio_thresh):
        return v_fb, w_fb, True

    # Align cur_pts (t_k) onto prev_pts (t_{k-1}): transform gives robot motion (dx, dy, dth) in prev body frame
    dx_g = v_fb * dt
    dth_g = w_fb * dt
    dx, dy, dth, ok = icp_match_2d(
        cur_pts,
        prev_pts,
        initial_guess=(dx_g, 0.0, dth_g),
        max_iters=8,
        inlier_thresh=0.25,
        min_inliers=15,
    )
    if not ok or math.hypot(dx, dy) > 0.45 * max(1.0, dt * 5.0) or abs(dth) > 0.8:
        return v_fb, w_fb, True
    v_est = float(np.clip(dx / dt, -0.35, 0.35))
    w_est = float(np.clip(dth / dt, -1.50, 1.50))
    return v_est, w_est, False


_PL_ICP_MAX_POINTS = 180        # points per scan used by the matcher
_PL_ICP_MIN_POINTS = 25         # inliers (and reference normals) needed to trust a match
_PL_ICP_MISFIT_CAP_M = 0.05     # distance to the reference beyond which a point counts as something else, 3 sigma
_MAX_KEYFRAME_TRAVEL_M = 0.65   # wheel travel after which an unmatched keyframe is given up


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _estimate_scan_normals(
    pts: np.ndarray,
    min_chord_m: float = 0.02,
    max_chord_m: float = 0.35,
) -> Tuple[np.ndarray, np.ndarray]:
    """Sort 2D scan points by bearing and estimate unit surface normals via adjacent chords."""
    bearings = np.arctan2(pts[:, 1], pts[:, 0])
    order = np.argsort(bearings)
    ordered = pts[order].astype(np.float64, copy=False)
    n = len(ordered)
    if n < 3:
        return ordered, np.zeros((0, 2), dtype=np.float64)

    prev_pts = np.roll(ordered, 1, axis=0)
    next_pts = np.roll(ordered, -1, axis=0)
    chord = next_pts - prev_pts
    chord_len = np.hypot(chord[:, 0], chord[:, 1])
    d_prev = np.hypot(ordered[:, 0] - prev_pts[:, 0], ordered[:, 1] - prev_pts[:, 1])
    d_next = np.hypot(next_pts[:, 0] - ordered[:, 0], next_pts[:, 1] - ordered[:, 1])

    valid = (
        np.isfinite(chord_len)
        & (chord_len >= float(min_chord_m))
        & (chord_len <= float(max_chord_m))
        & (d_prev <= float(max_chord_m) * 0.75)
        & (d_next <= float(max_chord_m) * 0.75)
    )
    # On a surface nearer than about 0.6 m the two adjacent beams are less than min_chord_m apart: go further out along
    # the same surface, up to five beams. A neighbour more than three such chords away is on something else (#139).
    reach = 3.0 * float(min_chord_m)
    for k in range(2, 6):
        near = np.flatnonzero(chord_len < float(min_chord_m))
        if len(near) == 0:
            break
        here, back, ahead = ordered[near], ordered[(near - k) % n], ordered[(near + k) % n]
        chord[near] = ahead - back
        chord_len[near] = np.hypot(chord[near, 0], chord[near, 1])
        valid[near] = (
            (chord_len[near] >= float(min_chord_m))
            & (np.hypot(here[:, 0] - back[:, 0], here[:, 1] - back[:, 1]) <= reach)
            & (np.hypot(here[:, 0] - ahead[:, 0], here[:, 1] - ahead[:, 1]) <= reach)
        )
    if not np.any(valid):
        return np.zeros((0, 2), dtype=np.float64), np.zeros((0, 2), dtype=np.float64)

    pts_v = ordered[valid]
    c_v = chord[valid]
    len_v = chord_len[valid]
    normals = np.column_stack((-c_v[:, 1] / len_v, c_v[:, 0] / len_v))
    return pts_v, normals


def _uniform_subsample(pts: np.ndarray, max_points: int) -> np.ndarray:
    """Keep at most max_points points, spread evenly over the whole scan (no bearing sector is cut off)."""
    if max_points <= 0 or len(pts) <= max_points:
        return pts
    return pts[np.linspace(0, len(pts) - 1, max_points).round().astype(int)]


def _compact_object_weights(pts: np.ndarray, gap_m: float = 0.18, max_size_m: float = 0.70) -> np.ndarray:
    """Weight each point so that a small isolated object counts as one point in total.

    One scan cannot tell a passing leg or box from robot slip: both look like relative motion. Long
    surfaces (walls) keep full weight, so a small mover can no longer outvote them. `pts` must be in beam
    order; objects are runs of neighbouring points no more than gap_m apart, also across the scan seam.
    """
    step = pts - np.roll(pts, 1, axis=0)
    starts = np.flatnonzero(np.hypot(step[:, 0], step[:, 1]) > gap_m)
    if len(starts) == 0:
        return np.ones(len(pts), dtype=np.float64)
    first = int(starts[0])
    rolled = np.roll(pts, -first, axis=0)
    starts = starts - first
    counts = np.diff(np.append(starts, len(pts)))
    span = np.maximum.reduceat(rolled, starts, axis=0) - np.minimum.reduceat(rolled, starts, axis=0)
    weights = np.where(np.hypot(span[:, 0], span[:, 1]) <= max_size_m, 1.0 / counts, 1.0)
    return np.roll(np.repeat(weights, counts), first)


def _nearest_points(
    qx: np.ndarray, qy: np.ndarray, ref_x: np.ndarray, ref_y: np.ndarray, work_x: np.ndarray, work_y: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Index of the nearest reference point of each query point, and its distance (m).

    work_x and work_y (queries, references) are overwritten; one pair serves a whole match. At 180 x 180 points each
    array takes 259 kB, and new ones for every step of every iteration made 670 page faults, a third of the time of a
    match on a Pi 4.
    """
    if recovery_math.FAST_PATHS is not None:
        return recovery_math.fast_nearest(recovery_math.FAST_PATHS, qx, qy, ref_x, ref_y)
    np.subtract(qx[:, np.newaxis], ref_x, out=work_x)
    np.subtract(qy[:, np.newaxis], ref_y, out=work_y)
    np.multiply(work_x, work_x, out=work_x)
    np.multiply(work_y, work_y, out=work_y)
    d2 = np.add(work_x, work_y, out=work_x)
    idx = np.argmin(d2, axis=1)
    return idx, np.sqrt(d2[np.arange(len(qx)), idx])


def pl_icp_se2_map(
    src_pts: Optional[np.ndarray],
    dst_pts: Optional[np.ndarray],
    odom_prior: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    initial_guess: Optional[Tuple[float, float, float]] = None,
    max_iters: int = 10,
    corr_thresh_m: float = 0.30,
    eval_thresh_m: float = 0.16,
    huber_delta_m: float = 0.03,
    prior_trans_weight: float = 1.5,
    prior_yaw_weight: float = 0.05,
    min_inliers: int = _PL_ICP_MIN_POINTS,
    min_inlier_ratio: float = 0.45,
    max_final_err_m: float = 0.06,
    max_trans_innovation_m: float = 0.45,
    max_yaw_innovation_rad: float = 0.85,
    max_points: int = _PL_ICP_MAX_POINTS,
    yaw_seeds: Tuple[float, ...] = (-0.36, -0.18, 0.18, 0.36),
) -> Tuple[float, float, float, bool, dict]:
    """Iterative 2D SE(2) Point-to-Line ICP with MAP prior toward wheel odometry.

    Aligns `src_pts` (current body frame) onto `dst_pts` (keyframe body frame). Both must be in beam order.
    - `odom_prior`: wheel-odometry displacement in keyframe frame (regularizes
      unobservable 1D corridor axes against longitudinal sliding).
    - `initial_guess`: warm-start SE(2) pose in keyframe frame (defaults to `odom_prior`).
      When initial alignment is poor, tries coarse yaw offsets (`yaw_seeds`) around `initial_guess`
      to recover from abrupt wheel slip / rotational spin.
    - Small isolated objects are down-weighted (`_compact_object_weights`) because they may be moving.
    """
    dx_pr, dy_pr, dth_pr = float(odom_prior[0]), float(odom_prior[1]), _wrap_angle(float(odom_prior[2]))
    if initial_guess is None:
        dx_init, dy_init, dth_init = dx_pr, dy_pr, dth_pr
    else:
        dx_init, dy_init, dth_init = (
            float(initial_guess[0]),
            float(initial_guess[1]),
            _wrap_angle(float(initial_guess[2])),
        )
    empty_stats = {
        "num_inliers": 0,
        "inlier_ratio": 0.0,
        "initial_err": 99.0,
        "final_err": 99.0,
        "iters": 0,
    }
    if src_pts is None or dst_pts is None:
        return dx_init, dy_init, dth_init, False, empty_stats
    src = np.asarray(src_pts, dtype=np.float64)
    dst = np.asarray(dst_pts, dtype=np.float64)
    if (
        src.ndim != 2 or dst.ndim != 2 or src.shape[1] != 2 or dst.shape[1] != 2
        or len(src) < min_inliers or len(dst) < min_inliers
        or not (np.all(np.isfinite(src)) and np.all(np.isfinite(dst)))
    ):
        return dx_init, dy_init, dth_init, False, empty_stats

    src = _uniform_subsample(src, max_points)
    dst = _uniform_subsample(dst, max_points)
    object_weights = _compact_object_weights(src)

    ref_pts, ref_normals = _estimate_scan_normals(dst)
    if len(ref_pts) < min_inliers:
        return dx_init, dy_init, dth_init, False, empty_stats

    src_x, src_y = src[:, 0].copy(), src[:, 1].copy()
    ref_x, ref_y = ref_pts[:, 0].copy(), ref_pts[:, 1].copy()
    work_x, work_y = np.empty((len(src), len(ref_pts))), np.empty((len(src), len(ref_pts)))

    # Of the last evaluation: the points with a partner, and the squared distances to the reference, capped, of all
    matched, misfit = np.zeros(len(src), dtype=bool), [0.0]

    def _eval_point_to_line(cur_dx: float, cur_dy: float, cur_dth: float, thresh: float) -> Tuple[int, float, float]:
        c_a, s_a = math.cos(cur_dth), math.sin(cur_dth)
        qx = c_a * src_x - s_a * src_y + cur_dx
        qy = s_a * src_x + c_a * src_y + cur_dy
        nn_idx, nn_dist = _nearest_points(qx, qy, ref_x, ref_y, work_x, work_y)
        mask = nn_dist < thresh
        matched[:] = mask
        off_line = (qx - ref_x[nn_idx]) * ref_normals[nn_idx, 0] + (qy - ref_y[nn_idx]) * ref_normals[nn_idx, 1]
        near2 = np.where(mask, np.minimum(off_line * off_line, _PL_ICP_MISFIT_CAP_M ** 2), _PL_ICP_MISFIT_CAP_M ** 2)
        misfit[0] = float(np.sum(object_weights * near2))
        n_inl = int(np.count_nonzero(mask))
        ratio = float(n_inl) / float(len(src))
        if n_inl < min_inliers:
            return n_inl, ratio, 99.0
        n_m = ref_normals[nn_idx[mask]]
        diff_m = np.column_stack((qx[mask], qy[mask])) - ref_pts[nn_idx[mask]]
        pl_err = np.abs(diff_m[:, 0] * n_m[:, 0] + diff_m[:, 1] * n_m[:, 1])
        return n_inl, ratio, float(np.mean(pl_err))

    _, init_ratio, init_err = _eval_point_to_line(dx_init, dy_init, dth_init, float(eval_thresh_m))
    init_misfit = misfit[0]
    # Coarse yaw rescue when warm start falls outside ICP local basin (e.g. sudden wheel spin)
    best_seed_dth = dth_init
    if init_err > 0.05 or init_ratio < 0.65:
        best_score = (init_ratio, -init_err)
        for offset in yaw_seeds:
            cand_dth = _wrap_angle(dth_init + offset)
            _, c_ratio, c_err = _eval_point_to_line(dx_init, dy_init, cand_dth, float(corr_thresh_m))
            score = (c_ratio, -c_err)
            if score > best_score:
                best_score = score
                best_seed_dth = cand_dth

    dx, dy, dth = dx_init, dy_init, best_seed_dth
    lam_diag = np.array([prior_trans_weight, prior_trans_weight, prior_yaw_weight], dtype=np.float64)
    iters_done = 0

    for it in range(int(max_iters)):
        iters_done = it + 1
        c_a, s_a = math.cos(dth), math.sin(dth)
        vx = c_a * src_x - s_a * src_y
        vy = s_a * src_x + c_a * src_y
        qx = vx + dx
        qy = vy + dy
        nn_idx, nn_dist = _nearest_points(qx, qy, ref_x, ref_y, work_x, work_y)

        iter_thresh = float(corr_thresh_m) if it < 4 else float(eval_thresh_m)
        mask = nn_dist < iter_thresh
        if int(np.count_nonzero(mask)) < min_inliers:
            break

        n_m = ref_normals[nn_idx[mask]]
        ex = qx[mask] - ref_pts[nn_idx[mask], 0]
        ey = qy[mask] - ref_pts[nn_idx[mask], 1]
        res = ex * n_m[:, 0] + ey * n_m[:, 1]

        # Jacobian of r = n^T (R(dth) p + t - m) wrt [dx, dy, dth]
        j_th = -vy[mask] * n_m[:, 0] + vx[mask] * n_m[:, 1]
        J = np.column_stack((n_m[:, 0], n_m[:, 1], j_th))

        w = np.minimum(1.0, float(huber_delta_m) / np.maximum(np.abs(res), 1e-12)) * object_weights[mask]
        Jw = J * w[:, np.newaxis]
        H = Jw.T @ J + np.diag(lam_diag)
        prior_diff = np.array([dx_pr - dx, dy_pr - dy, _wrap_angle(dth_pr - dth)], dtype=np.float64)
        rhs = -(Jw.T @ res) + lam_diag * prior_diff

        try:
            step = np.linalg.solve(H, rhs)
        except np.linalg.LinAlgError:
            break
        if not np.all(np.isfinite(step)):
            break

        step_xy = math.hypot(float(step[0]), float(step[1]))
        if step_xy > 0.15:
            scale = 0.15 / step_xy
            step[0] *= scale
            step[1] *= scale
        step[2] = float(np.clip(step[2], -0.25, 0.25))

        dx += float(step[0])
        dy += float(step[1])
        dth = _wrap_angle(dth + float(step[2]))
        if step_xy < 1e-4 and abs(float(step[2])) < 1e-4:
            break

    n_inl, inl_ratio, final_err = _eval_point_to_line(dx, dy, dth, float(eval_thresh_m))
    # Shape of the part that matched: 0 for one straight piece, 1 for the same extent in every direction
    spread = np.linalg.eigvalsh(np.cov(src[matched].T)) if n_inl >= min_inliers else np.zeros(2)
    inlier_shape = float(spread[0] / spread[1]) if spread[1] > 1e-9 else 0.0
    # Bound innovation relative to warm-start prediction (not stale multi-step odometry)
    trans_innov = math.hypot(dx - dx_init, dy - dy_init)
    yaw_innov = abs(_wrap_angle(dth - dth_init))
    improved_or_clean = (final_err <= init_err + 1e-4) or (final_err <= 0.03 and inl_ratio >= 0.70)
    ok = bool(
        n_inl >= min_inliers
        and inl_ratio >= float(min_inlier_ratio)
        and final_err <= float(max_final_err_m)
        and improved_or_clean
        and trans_innov <= float(max_trans_innovation_m)
        and yaw_innov <= float(max_yaw_innovation_rad)
    )
    stats = {
        "num_inliers": n_inl,
        "inlier_ratio": inl_ratio,
        "inlier_shape": inlier_shape,
        "misfit_change": misfit[0] - init_misfit,
        "initial_err": init_err,
        "final_err": final_err,
        "iters": iters_done,
        "trans_innovation_m": trans_innov,
        "yaw_innovation_rad": yaw_innov,
    }
    if not ok:
        return dx_init, dy_init, dth_init, False, stats
    return float(dx), float(dy), float(dth), True, stats


class KeyframeScanOdometryCorrector:
    """Pre-disconnect SE(2) fixed-keyframe scan-matching odometry corrector.

    Tracks every incoming scan against a fixed keyframe via MAP Point-to-Line ICP
    (zero frame-to-frame random-walk drift), warm-started from the previous corrected
    pose plus incremental wheel motion, and promotes a new keyframe once estimated
    motion exceeds keyframe thresholds (immune to wheel-slip stall blindness).

    Only a matched scan becomes a keyframe. While matching fails the last verified keyframe stays, so
    wheel slip during the outage is corrected by the next match instead of being frozen into the reference.
    The one exception is travel beyond `_MAX_KEYFRAME_TRAVEL_M`, where the old keyframe is out of reach.
    """

    def __init__(
        self,
        keyframe_dist_m: float = 0.25,
        keyframe_angle_rad: float = 0.20,
        max_scans_between_kf: int = 20,
        max_spike_ratio: float = 0.03,
        prior_trans_weight: float = 1.5,
        prior_yaw_weight: float = 0.05,
    ):
        self.keyframe_dist_m = float(keyframe_dist_m)
        self.keyframe_angle_rad = float(keyframe_angle_rad)
        self.max_scans_between_kf = int(max_scans_between_kf)
        self.max_spike_ratio = float(max_spike_ratio)
        self.prior_trans_weight = float(prior_trans_weight)
        self.prior_yaw_weight = float(prior_yaw_weight)
        self.reset()

    def reset(self) -> None:
        self.corr_x: float = 0.0
        self.corr_y: float = 0.0
        self.corr_th: float = 0.0
        self._kf_raw: Optional[Tuple[float, float, float]] = None
        self._kf_est: Optional[Tuple[float, float, float]] = None
        self._kf_scan: Optional[np.ndarray] = None
        self._scans_since_kf: int = 0
        self.update_count: int = 0
        self.reject_count: int = 0
        self.keyframe_count: int = 0
        self.last_stats: Optional[dict] = None

    def apply_correction(self, raw_x: float, raw_y: float, raw_th: float) -> Tuple[float, float, float]:
        c_c = math.cos(self.corr_th)
        s_c = math.sin(self.corr_th)
        ex = self.corr_x + raw_x * c_c - raw_y * s_c
        ey = self.corr_y + raw_x * s_c + raw_y * c_c
        eth = _wrap_angle(raw_th + self.corr_th)
        return ex, ey, eth

    def sync_external_correction(self, corr_x: float, corr_y: float, corr_th: float) -> None:
        """Take over a correction set outside, e.g. by the waypoint ICP, and move the active keyframe with it.

        The keyframe moves by the change of the correction (new * old^-1, a rigid motion in the world frame), as the
        current pose does, so what the scans measured between the two stays. The keyframe pose must not be rebuilt
        from its raw odometry: the correction has absorbed wheel slip since the keyframe was taken, and applying it
        to the older raw pose puts that slip back into the estimate (#112).
        """
        new_th = _wrap_angle(float(corr_th))
        if self._kf_est is not None:
            kex, key, keth = self._kf_est
            d_th = _wrap_angle(new_th - self.corr_th)
            c_d, s_d = math.cos(d_th), math.sin(d_th)
            rel_x, rel_y = kex - self.corr_x, key - self.corr_y
            self._kf_est = (
                float(corr_x) + c_d * rel_x - s_d * rel_y,
                float(corr_y) + s_d * rel_x + c_d * rel_y,
                _wrap_angle(keth + d_th),
            )
        self.corr_x = float(corr_x)
        self.corr_y = float(corr_y)
        self.corr_th = new_th

    def _promote_keyframe(
        self, raw_pose: Tuple[float, float, float], est_pose: Tuple[float, float, float], pts: np.ndarray
    ) -> None:
        normals = _estimate_scan_normals(_uniform_subsample(pts, _PL_ICP_MAX_POINTS))[1]
        if len(normals) < _PL_ICP_MIN_POINTS:
            return      # nothing could be matched against this scan: keep the current reference
        self._kf_raw = raw_pose
        self._kf_est = est_pose
        self._kf_scan = pts.copy()
        self._scans_since_kf = 0
        self.keyframe_count += 1

    def update(
        self,
        raw_x: float,
        raw_y: float,
        raw_th: float,
        scan_pts: Optional[np.ndarray],
        spike_ratio: float = 0.0,
    ) -> Tuple[float, float, float, bool]:
        """Process one scan + raw odometry pose. Returns (est_x, est_y, est_th, updated)."""
        if not (math.isfinite(raw_x) and math.isfinite(raw_y) and math.isfinite(raw_th)):
            return self.corr_x, self.corr_y, self.corr_th, False

        raw_pose = (float(raw_x), float(raw_y), _wrap_angle(float(raw_th)))
        est_x, est_y, est_th = self.apply_correction(*raw_pose)
        if scan_pts is None or float(spike_ratio) >= self.max_spike_ratio:
            return est_x, est_y, est_th, False
        pts = np.asarray(scan_pts, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 25 or not np.all(np.isfinite(pts)):
            return est_x, est_y, est_th, False

        if self._kf_raw is None or self._kf_est is None or self._kf_scan is None:
            self._promote_keyframe(raw_pose, (est_x, est_y, est_th), pts)
            return est_x, est_y, est_th, False

        self._scans_since_kf += 1
        krx, kry, krth = self._kf_raw
        kex, key, keth = self._kf_est

        # Warm-start guess in keyframe body frame from current corrected estimate
        c_e, s_e = math.cos(keth), math.sin(keth)
        dx_est_w = est_x - kex
        dy_est_w = est_y - key
        guess_dx = c_e * dx_est_w + s_e * dy_est_w
        guess_dy = -s_e * dx_est_w + c_e * dy_est_w
        guess_dth = _wrap_angle(est_th - keth)

        # Raw wheel increment since keyframe (in keyframe body frame) as MAP prior
        c_k, s_k = math.cos(krth), math.sin(krth)
        dx_raw_w = raw_pose[0] - krx
        dy_raw_w = raw_pose[1] - kry
        od_dx = c_k * dx_raw_w + s_k * dy_raw_w
        od_dy = -s_k * dx_raw_w + c_k * dy_raw_w

        # Anchor unobservable translation axes to local wheel increment (od_dx, od_dy)
        # rather than self-feeding guess_dx/guess_dy, preventing corridor drift runaway.
        dx, dy, dth, ok, stats = pl_icp_se2_map(
            pts,
            self._kf_scan,
            odom_prior=(od_dx, od_dy, guess_dth),
            initial_guess=(guess_dx, guess_dy, guess_dth),
            prior_trans_weight=self.prior_trans_weight,
            prior_yaw_weight=self.prior_yaw_weight,
        )
        self.last_stats = stats
        if not ok:
            self.reject_count += 1
            if math.hypot(od_dx, od_dy) > _MAX_KEYFRAME_TRAVEL_M:
                self._promote_keyframe(raw_pose, (est_x, est_y, est_th), pts)
            return est_x, est_y, est_th, False

        new_x = kex + c_e * dx - s_e * dy
        new_y = key + s_e * dx + c_e * dy
        new_th = _wrap_angle(keth + dth)

        # Invert T_corr = T_est * T_raw^-1
        new_corr_th = _wrap_angle(new_th - raw_pose[2])
        c_c, s_c = math.cos(new_corr_th), math.sin(new_corr_th)
        self.corr_x = new_x - (raw_pose[0] * c_c - raw_pose[1] * s_c)
        self.corr_y = new_y - (raw_pose[0] * s_c + raw_pose[1] * c_c)
        self.corr_th = new_corr_th
        self.update_count += 1

        # Promote new keyframe based on LiDAR-estimated motion (not slipping wheel odometry)
        if (
            math.hypot(dx, dy) >= self.keyframe_dist_m
            or abs(dth) >= self.keyframe_angle_rad
            or self._scans_since_kf >= self.max_scans_between_kf
        ):
            self._promote_keyframe(raw_pose, (new_x, new_y, new_th), pts)

        return new_x, new_y, new_th, True
