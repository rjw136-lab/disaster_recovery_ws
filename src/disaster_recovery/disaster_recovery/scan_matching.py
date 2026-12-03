"""2-D ICP scan matching and the consecutive-scan velocity estimate built on it."""
import math
from typing import Optional, Tuple

import numpy as np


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
