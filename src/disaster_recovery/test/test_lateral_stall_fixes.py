#!/usr/bin/env python3
"""
Unit & regression tests for lateral near-obstacle in-place oscillation / 25.7s stall fixes:
  1. 2-Circle CBF-QP original kinematic A-matrix invariance (<= 1e-9 vs theoretical Lie derivative),
     lateral singularity sweep (x_b in [-0.05, +0.03] m, y_b in {0.115, 0.125, 0.140} m),
     and closed-loop convergence with physical body-radius (r_c = 0.098 m) collision-free guarantee.
  2. Near-ray latch recovery (0.11 m -> 0.140 m -> dropout) without forced 0.12 m (h < 0) lock-in.
  3. Planner near-field occupancy (0.09~0.125 m), CBF-consistent guard radius, early oscillation/side-pin
     unstuck (< 5 s), rear-blocked ESCAPE deadlock prevention + physical r_c=0.098 m clearance + escalation,
     post-deadzone CBF safety re-verification, and NORMAL/STUCK/ESCAPE diagnostic logging.
"""

import collections
import math
import os
from types import SimpleNamespace
from typing import Any
import numpy as np
import pytest
import yaml

from disaster_recovery.cbf_safety_shield import (
    DEFAULT_L_F,
    DEFAULT_L_R,
    DEFAULT_LIDAR_OFFSET_X,
    DEFAULT_R_CIRCLE,
    DEFAULT_W_W,
    DiscreteSoftCBFShield,
    transform_scan_to_base_footprint,
)
from disaster_recovery.dynamic_tracker import DynamicObstacleTracker
from disaster_recovery.local_grid_planner import (
    ProposedRecoveryPlanner,
    RollingLocalGrid,
)
from disaster_recovery.recovery_controller import (
    RecoveryController,
    SemanticObjectCache,
    SystemState,
    Waypoint,
    apply_motor_deadzone,
)


def _theoretical_2circle_A(xb: float, yb: float) -> np.ndarray:
    """Exact README §2.2 2-Circle differential-drive Lie derivative rows [-2*(s_k - x_b), 2*s_k*y_b]."""
    return np.array(
        [
            [-2.0 * (DEFAULT_L_F - xb), 2.0 * DEFAULT_L_F * yb],
            [-2.0 * (-DEFAULT_L_R - xb), 2.0 * (-DEFAULT_L_R) * yb],
        ],
        dtype=np.float64,
    )


def _circle_obstacle_distances(
    rx: float, ry: float, rth: float, world_obs: np.ndarray
) -> tuple[float, float]:
    """Compute Euclidean distances from front (s_f=+0.020) and rear (s_r=-0.060) circle centers to obstacles."""
    c, s = math.cos(rth), math.sin(rth)
    pf = np.array([rx + DEFAULT_L_F * c, ry + DEFAULT_L_F * s], dtype=np.float64)
    pr = np.array([rx - DEFAULT_L_R * c, ry - DEFAULT_L_R * s], dtype=np.float64)
    d_f = float(np.min(np.linalg.norm(world_obs - pf[None, :], axis=1)))
    d_r = float(np.min(np.linalg.norm(world_obs - pr[None, :], axis=1)))
    return d_f, d_r


def test_cbf_lateral_singularity_sweep_and_closed_loop_convergence():
    """
    Sweep x_b in [-0.05, +0.03] m across y_b = 0.115, 0.125, 0.140 m under real-robot CBF params:
      - Cached & internal A matrix matches theoretical Lie derivative [-2*(s_k - x_b), 2*s_k*y_b]
        within 1e-9 (zero direct A modulation).
      - No +/-w bang-bang sign reversals across x_b = 0 singularity (both stateless & sequential).
      - Bounded step-to-step |dw| and exact KKT convergence (<= 1e-6).
      - Closed-loop waypoint tracking beside (0.0, 0.115)/(0.0, 0.125) converges smoothly away
        from the obstacle with zero w/v sign reversals and min(min_d_f, min_d_r) > 0.098 m.
    """
    # Confirm Sim baseline cbf_w_w = 0.05 is preserved while real profile uses cbf_w_w = 0.12, w_max = 0.55
    assert math.isclose(DEFAULT_W_W, 0.05, abs_tol=1e-12)
    sim_cfg_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "recovery_params.yaml")
    )
    real_cfg_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "recovery_params_real.yaml")
    )
    with open(sim_cfg_path, "r", encoding="utf-8") as f:
        sim_rc = yaml.safe_load(f)["recovery_controller"]["ros__parameters"]
    with open(real_cfg_path, "r", encoding="utf-8") as f:
        real_rc = yaml.safe_load(f)["recovery_controller"]["ros__parameters"]
    assert math.isclose(sim_rc["cbf_w_w"], 0.05, abs_tol=1e-12)
    assert math.isclose(real_rc["angular_speed_max"], 0.55, abs_tol=1e-12)

    w_max_real = float(real_rc["angular_speed_max"])
    w_w_real = float(real_rc["cbf_w_w"])

    xs = np.linspace(-0.05, 0.03, 17)

    # 0) Strict un-clamped original A-matrix invariance across y_b = 0.115 m, x_b in [-0.05, +0.03] m
    shield_raw = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=w_max_real, w_v=1.0, w_w=w_w_real,
        slip_margin_mps=0.020, lidar_min_range_m=0.08,
    )
    max_A_err_raw = 0.0
    for xb in xs:
        pts_s = np.array([[xb - DEFAULT_LIDAR_OFFSET_X, 0.115]], dtype=np.float64)
        A_raw, _, _, _, _, _, _, _ = shield_raw.build_constraints(scan_pts_sensor=pts_s, use_near_latch=False)
        shield_raw.filter(v_nom=0.12, w_nom=0.0, scan_pts_sensor=pts_s, update_stats=True)
        A_theory_raw = _theoretical_2circle_A(float(xb), 0.115)
        max_A_err_raw = max(
            max_A_err_raw,
            float(np.max(np.abs(A_raw - A_theory_raw))),
            float(np.max(np.abs(shield_raw._last_A - A_theory_raw))),
        )
    print(f"[A-INVARIANCE DIRECT y_b=0.115 x_b in [-0.05,+0.03]] max|A - A_theory|={max_A_err_raw:.2e}")
    assert max_A_err_raw <= 1e-9, f"Unclamped A matrix deviated from theoretical Lie derivative: {max_A_err_raw}"

    for yb in (0.115, 0.125, 0.140):
        # 1) Sweep with update_stats=True (gemini stateless probe leaves _last_A unset) + A-invariance check
        shield_stateless = DiscreteSoftCBFShield(
            v_min=-0.08, v_max=0.15, w_max=w_max_real, w_v=1.0, w_w=w_w_real, slip_margin_mps=0.020
        )
        ws_sl, vs_sl = [], []
        max_kkt = 0.0
        max_sing = 0.0
        max_A_err = 0.0
        for xb in xs:
            pts_s = np.array([[xb - DEFAULT_LIDAR_OFFSET_X, yb]], dtype=np.float64)
            pts_b = transform_scan_to_base_footprint(
                scan_pts_sensor=pts_s, min_range=shield_stateless.lidar_min_range_m
            )
            A_built, _, _, _, _, _, _, _ = shield_stateless.build_constraints(
                scan_pts_sensor=pts_s, use_near_latch=False
            )
            res = shield_stateless.filter(
                v_nom=0.12, w_nom=0.0, scan_pts_sensor=pts_s, update_stats=True
            )
            A_theory = _theoretical_2circle_A(float(pts_b[0, 0]), float(pts_b[0, 1]))
            err_built = float(np.max(np.abs(A_built - A_theory)))
            err_cached = float(np.max(np.abs(shield_stateless._last_A - A_theory)))
            max_A_err = max(max_A_err, err_built, err_cached)
            assert err_built <= 1e-9, f"build_constraints A modified at ({xb},{yb}): err={err_built}"
            assert err_cached <= 1e-9, f"filter cached _last_A modified at ({xb},{yb}): err={err_cached}"

            ws_sl.append(res.w)
            vs_sl.append(res.v)
            max_kkt = max(max_kkt, res.kkt_residual)
            max_sing = max(max_sing, res.lateral_singularity)

        max_dw_sl = max(abs(ws_sl[i + 1] - ws_sl[i]) for i in range(len(ws_sl) - 1))
        w_flips_sl = sum(1 for i in range(len(ws_sl) - 1) if ws_sl[i] * ws_sl[i + 1] < -0.02)
        v_flips_sl = sum(1 for i in range(len(vs_sl) - 1) if vs_sl[i] * vs_sl[i + 1] < -1e-4)
        print(
            f"[SWEEP STATELESS y_b={yb:.3f}] w_flips={w_flips_sl} v_flips={v_flips_sl} "
            f"max|dw|={max_dw_sl:.4f} w_rng=[{min(ws_sl):+.3f},{max(ws_sl):+.3f}] "
            f"v_rng=[{min(vs_sl):+.3f},{max(vs_sl):+.3f}] max_sing={max_sing:.2f} "
            f"max_kkt={max_kkt:.2e} max_A_err={max_A_err:.2e}"
        )
        assert max_A_err <= 1e-9
        assert max_kkt <= 1e-6
        assert w_flips_sl == 0, f"Stateless sweep y_b={yb}: unexpected +/-w reversal ({ws_sl})"
        assert max_dw_sl <= 0.25, f"Stateless sweep y_b={yb}: discontinuous dw={max_dw_sl:.4f}"
        if yb >= 0.140:
            assert max_sing == 0.0
            assert max_dw_sl <= 0.05

        # 2) Sequential sweep (update_stats=True, rate damping active)
        shield_seq = DiscreteSoftCBFShield(
            v_min=-0.08, v_max=0.15, w_max=w_max_real, w_v=1.0, w_w=w_w_real, slip_margin_mps=0.020
        )
        ws_sq, vs_sq = [], []
        max_kkt_sq = 0.0
        max_A_err_sq = 0.0
        for xb in xs:
            pts_s = np.array([[xb - DEFAULT_LIDAR_OFFSET_X, yb]], dtype=np.float64)
            pts_b = transform_scan_to_base_footprint(
                scan_pts_sensor=pts_s, min_range=shield_seq.lidar_min_range_m
            )
            res = shield_seq.filter(
                v_nom=0.12, w_nom=0.0, scan_pts_sensor=pts_s, update_stats=True
            )
            A_theory = _theoretical_2circle_A(float(pts_b[0, 0]), float(pts_b[0, 1]))
            err_cached_sq = float(np.max(np.abs(shield_seq._last_A - A_theory)))
            max_A_err_sq = max(max_A_err_sq, err_cached_sq)
            assert err_cached_sq <= 1e-9
            ws_sq.append(res.w)
            vs_sq.append(res.v)
            max_kkt_sq = max(max_kkt_sq, res.kkt_residual)
            assert res.kkt_residual <= 1e-6

        max_dw_sq = max(abs(ws_sq[i + 1] - ws_sq[i]) for i in range(len(ws_sq) - 1))
        w_flips_sq = sum(1 for i in range(len(ws_sq) - 1) if ws_sq[i] * ws_sq[i + 1] < -0.02)
        v_flips_sq = sum(1 for i in range(len(vs_sq) - 1) if vs_sq[i] * vs_sq[i + 1] < -1e-4)
        print(
            f"[SWEEP SEQUENTIAL y_b={yb:.3f}] w_flips={w_flips_sq} v_flips={v_flips_sq} "
            f"max|dw|={max_dw_sq:.4f} w_rng=[{min(ws_sq):+.3f},{max(ws_sq):+.3f}] "
            f"v_rng=[{min(vs_sq):+.3f},{max(vs_sq):+.3f}] max_kkt={max_kkt_sq:.2e} "
            f"max_A_err={max_A_err_sq:.2e}"
        )
        assert w_flips_sq == 0, f"Sequential sweep y_b={yb}: unexpected +/-w reversal ({ws_sq})"
        assert max_dw_sq <= 0.22, f"Sequential sweep y_b={yb}: excessive dw={max_dw_sq:.4f}"

    # 3) Closed-loop waypoint tracking beside lateral obstacle at (0.0, 0.115) & (0.0, 0.125)
    for yb in (0.115, 0.125):
        shield_cl = DiscreteSoftCBFShield(
            v_min=-0.08, v_max=0.15, w_max=w_max_real, w_v=1.0, w_w=w_w_real, slip_margin_mps=0.020
        )
        obs = np.array([[0.0, yb]], dtype=np.float64)
        rx, ry, rth = 0.0, 0.0, 0.0
        ws_cl, vs_cl = [], []
        max_kkt_cl = 0.0
        min_d_f, min_d_r = _circle_obstacle_distances(rx, ry, rth, obs)
        for _ in range(80):
            c, s = math.cos(rth), math.sin(rth)
            dx, dy = obs[:, 0] - rx, obs[:, 1] - ry
            pts_s = np.column_stack([c * dx + s * dy - DEFAULT_LIDAR_OFFSET_X, -s * dx + c * dy])
            ang = math.atan2(0.0 - ry, 1.0 - rx) - rth
            ang = math.atan2(math.sin(ang), math.cos(ang))
            w_nom = max(-w_max_real, min(w_max_real, 1.75 * ang))
            v_nom = 0.12 * max(0.15, math.cos(ang))
            res = shield_cl.filter(
                v_nom=v_nom, w_nom=w_nom, rx=rx, ry=ry, rth=rth, dt=0.1,
                scan_pts_sensor=pts_s, update_stats=True,
            )
            ws_cl.append(res.w)
            vs_cl.append(res.v)
            max_kkt_cl = max(max_kkt_cl, res.kkt_residual)
            rx += res.v * math.cos(rth) * 0.1
            ry += res.v * math.sin(rth) * 0.1
            rth += res.w * 0.1
            d_f, d_r = _circle_obstacle_distances(rx, ry, rth, obs)
            min_d_f = min(min_d_f, d_f)
            min_d_r = min(min_d_r, d_r)

        w_flips_cl = sum(1 for i in range(len(ws_cl) - 1) if ws_cl[i] * ws_cl[i + 1] < -0.02)
        v_flips_cl = sum(1 for i in range(len(vs_cl) - 1) if vs_cl[i] * vs_cl[i + 1] < -1e-4)
        max_dw_cl = max(abs(ws_cl[i + 1] - ws_cl[i]) for i in range(len(ws_cl) - 1))
        print(
            f"[CLOSED-LOOP y_b={yb:.3f}] end=({rx:+.3f},{ry:+.3f},th={math.degrees(rth):+.1f}deg) "
            f"w_flips={w_flips_cl} v_flips={v_flips_cl} max|dw|={max_dw_cl:.4f} "
            f"max_kkt={max_kkt_cl:.2e} min_d_f={min_d_f:.4f}m min_d_r={min_d_r:.4f}m "
            f"w_rng=[{min(ws_cl):+.3f},{max(ws_cl):+.3f}]"
        )
        assert max_kkt_cl <= 1e-6
        assert w_flips_cl == 0, f"Closed-loop y_b={yb}: w oscillation flips={w_flips_cl}"
        assert v_flips_cl == 0, f"Closed-loop y_b={yb}: v oscillation flips={v_flips_cl}"
        assert min(min_d_f, min_d_r) > DEFAULT_R_CIRCLE, (
            f"Closed-loop y_b={yb}: physical collision "
            f"(min_d_f={min_d_f:.4f}, min_d_r={min_d_r:.4f} <= {DEFAULT_R_CIRCLE})"
        )
        assert rth <= 0.05, f"Closed-loop y_b={yb}: steered INTO left obstacle (th={math.degrees(rth):.1f}deg)"


def test_near_ray_latch_releases_on_011_to_014_recovery():
    """
    When a lateral ray recovers from 0.11 m -> 0.140 m (> r_safe_static = 0.133 m):
      1. h immediately returns > 0 (not pinned to 0.12 m).
      2. Latch TTL releases to 0 so a subsequent 0.0 / inf LDS-01 dropout does NOT snap back
         to 0.12 m (h < 0).
      3. An intermediate close ray (0.130 m) followed by dropout retains actual 0.130 m, not 0.12 m.
    """
    shield = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=0.55, w_v=1.0, w_w=0.12, slip_margin_mps=0.020
    )

    # Tick 1: side ray (beam 90, left) ultra-close at 0.11 m -> clamped to 0.12 m, h < 0, latch armed
    scan_11 = np.full(360, 3.5, dtype=np.float64)
    scan_11[90] = 0.110
    r1 = shield.filter(v_nom=0.12, w_nom=0.0, rx=0.0, ry=0.0, rth=0.0, scan_ranges=scan_11, update_stats=True)
    assert r1.min_h_static < 0.0
    assert shield._near_ray_ttl is not None and int(shield._near_ray_ttl[90]) == 6

    # Tick 2: robot clears slightly so beam 90 recovers to 0.140 m -> h > 0 AND latch releases (TTL == 0)
    scan_14 = np.full(360, 3.5, dtype=np.float64)
    scan_14[90] = 0.140
    r2 = shield.filter(v_nom=0.12, w_nom=0.0, rx=0.0, ry=-0.02, rth=0.0, scan_ranges=scan_14, update_stats=True)
    assert shield._near_ray_ttl is not None
    ttl_after_140 = int(shield._near_ray_ttl[90])
    assert r2.min_h_static > 0.0, f"Expected h > 0 at 0.140 m recovery, got {r2.min_h_static:.6f}"
    assert ttl_after_140 == 0, f"Expected latch released (TTL=0), got {ttl_after_140}"
    assert r2.v > 0.05, f"Expected positive forward progress after 0.140 m recovery, got v={r2.v:.4f}"

    # Tick 3: immediate LDS-01 0.0/inf dropout on beam 90 must NOT snap back to 0.12 m (h < 0)!
    for drop_val in (0.0, math.inf):
        scan_drop = np.full(360, 3.5, dtype=np.float64)
        scan_drop[90] = drop_val
        r3 = shield.filter(v_nom=0.12, w_nom=0.0, rx=0.0, ry=-0.02, rth=0.0, scan_ranges=scan_drop, update_stats=True)
        assert r3.min_h_static > 0.0, f"Dropout {drop_val} falsely re-latched h<0 ({r3.min_h_static:.6f})"
        assert r3.v > 0.10

    # Tick 4: close valid reading at 0.130 m (inside d_release=0.137 m) followed by dropout retains 0.130 m, NOT 0.12 m
    scan_130 = np.full(360, 3.5, dtype=np.float64)
    scan_130[90] = 0.130
    shield.filter(v_nom=0.12, w_nom=0.0, rx=0.0, ry=0.0, rth=0.0, scan_ranges=scan_130, update_stats=True)
    assert shield._near_ray_last_r is not None
    assert math.isclose(float(shield._near_ray_last_r[90]), 0.130, abs_tol=1e-6)
    scan_inf = np.full(360, 3.5, dtype=np.float64)
    scan_inf[90] = math.inf
    latched_out = shield._apply_near_ray_latch(scan_inf, rx=0.0, ry=0.0, rth=0.0)
    assert math.isclose(float(latched_out[90]), 0.130, abs_tol=1e-6), (
        f"Expected actual-range latch 0.130 m, got {latched_out[90]:.4f} m"
    )
    print(
        f"[NEAR-RAY LATCH] r=0.11->h={r1.min_h_static:+.5f}, r=0.140->h={r2.min_h_static:+.5f} "
        f"(ttl={ttl_after_140}), r=0.130+drop->held={latched_out[90]:.3f}m"
    )


def test_planner_near_lateral_occupancy_and_cbf_safe_guard_radius():
    """
    Verify:
      1. 0.09~0.125 m lateral scan points are written into RollingLocalGrid occupancy (no >=0.13 drop),
         while 0.0 m / 0.05 m sensor dome noise / NaN are filtered out.
      2. build_cost_maps() safeguard never unblocks cells inside CBF r_safe_static (0.133 m) of an
         observed lateral obstacle at (0.0, 0.125 m).
    """
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    pts = np.array(
        [
            [0.0, 0.0],       # LDS-01 invalid 0.0 dropout -> ignore
            [0.05, 0.0],      # LDS-01 dome self-return (< 0.08 m) -> ignore
            [float("nan"), 0.12],  # NaN -> ignore
            [0.0, 0.095],     # Valid ultra-close lateral obstacle
            [0.0, 0.115],     # Valid close lateral obstacle (0.11~0.125 m)
            [0.0, -0.125],    # Valid close right obstacle (0.11~0.125 m)
        ],
        dtype=np.float32,
    )
    grid.update_scan(0.0, 0.0, 0.0, pts)

    sx, sy = grid.world_to_grid(0.0, 0.0)
    ix_dome, iy_dome = grid.world_to_grid(0.05, 0.0)
    assert float(grid.occ[sx, sy]) < 0.45, "0.0 dropout must not occupy robot center"
    assert float(grid.occ[ix_dome, iy_dome]) < 0.45, "< 0.08 m dome noise must not occupy grid"

    for wx, wy in ((0.0, 0.095), (0.0, 0.115), (0.0, -0.125)):
        ix, iy = grid.world_to_grid(wx, wy)
        assert float(grid.occ[ix, iy]) >= 0.99, f"Near obstacle ({wx},{wy}) missing from occupancy grid!"

    # Single lateral wall point at (0.0, 0.125 m): robot at (0.0, 0.0) is outside hard inflation (0.095),
    # while (0.0, 0.08 m) is only 0.045 m from obstacle (deep inside r_safe_static=0.133 m) -> MUST stay hard_blocked!
    grid_lat = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095)
    grid_lat.update_scan(0.0, 0.0, 0.0, np.array([[0.0, 0.125]], dtype=np.float32))
    hard, _ = grid_lat.build_cost_maps(0.0, 0.0, tight=False)
    obs_ix, obs_iy = grid_lat.world_to_grid(0.0, 0.125)
    near_ix, near_iy = grid_lat.world_to_grid(0.0, 0.08)
    assert bool(hard[obs_ix, obs_iy])
    assert bool(hard[near_ix, near_iy]), "Safeguard must NOT open cell inside r_safe_static=0.133 m"
    print(
        f"[PLANNER OCC & GUARD] occ(0.095)={grid.occ[grid.world_to_grid(0.0, 0.095)]:.2f}, "
        f"occ(0.115)={grid.occ[grid.world_to_grid(0.0, 0.115)]:.2f}, "
        f"occ(-0.125)={grid.occ[grid.world_to_grid(0.0, -0.125)]:.2f}, "
        f"hard_blocked(0.0,0.08)={bool(hard[near_ix, near_iy])}"
    )


def test_oscillation_and_side_pin_unstuck_triggers_within_5s():
    """
    Reproduce the incident oscillation signature (0.18 m span, 1.5 s period v/w reversals,
    lateral distance 0.10~0.14 m) and verify planner triggers STUCK -> ESCAPE in <= 5.0 s
    under BOTH real YAML unstuck_window_sec (4.5 s) and legacy 12.0 s window.
    """
    cfg_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "recovery_params_real.yaml")
    )
    with open(cfg_path, "r", encoding="utf-8") as f:
        rc = yaml.safe_load(f)["recovery_controller"]["ros__parameters"]
    assert rc["unstuck_window_sec"] <= 5.0, (
        f"Expected shortened unstuck_window_sec <= 5.0, got {rc['unstuck_window_sec']}")
    assert rc["cbf_w_w"] >= 0.10, f"Expected raised cbf_w_w >= 0.10, got {rc['cbf_w_w']}"
    assert rc["angular_speed_max"] <= 0.60, (
        f"Expected conservative angular_speed_max <= 0.60, got {rc['angular_speed_max']}")

    for win_sec in (rc["unstuck_window_sec"], 12.0):
        planner = ProposedRecoveryPlanner(
            size_m=6.0,
            resolution_m=0.04,
            inflation_radius_m=0.095,
            unstuck_window_sec=win_sec,
            unstuck_min_disp_m=0.06,
            phase2b_mode=True,
        )
        wps = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)])
        start_pose = wps[0]

        saw_stuck_sec = None
        escape_sec = None
        escape_reason = None
        period = 1.5  # 1.5 s back-and-forth cycle
        amp_x = 0.09  # 0.18 m peak-to-peak span (> unstuck_min_disp_m = 0.06 m!)

        for tick in range(60):  # 6.0 s at 10 Hz
            t = tick * 0.1
            phase = 2.0 * math.pi * t / period
            rx = 1.0 + amp_x * math.sin(phase)
            ry = 0.0
            rth = 0.35 * math.sin(phase)
            v_app = (amp_x * 2.0 * math.pi / period) * math.cos(phase)
            v_app = max(-0.08, min(0.08, v_app))
            w_app = 0.55 * math.cos(phase)
            # Lateral obstacle on left side at 0.10~0.14 m (10..14 cm)
            y_lat = 0.12 + 0.015 * math.sin(phase)
            scan_pts = np.array(
                [
                    [0.0, y_lat],
                    [-0.02, y_lat],
                    [0.02, y_lat],
                    [1.5, 0.0],
                    [0.0, -1.2],
                    [-1.0, 0.0],
                ],
                dtype=np.float32,
            )
            tag, v_cmd, w_cmd, _ = planner.step(
                rx=rx,
                ry=ry,
                rth=rth,
                waypoint_stack=wps,
                start_pose=start_pose,
                scan_pts=scan_pts,
                v_max=0.15,
                w_max=0.55,
                now_sec=100.0 + t,
                wp_reach_radius=0.12,
                docking_dist_th=0.50,
                cbf_intervened=True,
                cbf_max_slack=0.012,
                cbf_singularity=0.75,
                applied_v=v_app,
                applied_w=w_app,
            )
            if planner.planner_mode == "STUCK" and saw_stuck_sec is None:
                saw_stuck_sec = t
            if tag == "ESCAPE":
                escape_sec = t
                escape_reason = planner.last_stuck_reason
                # Must turn RIGHT (w < 0) away from the 0.12 m left obstacle toward open -y side!
                assert w_cmd < 0.0, f"Expected open-right turn w < 0 away from left obstacle, got {w_cmd}"
                break

        print(
            f"[OSCILLATION UNSTUCK win={win_sec:.1f}s] STUCK@{saw_stuck_sec}s -> "
            f"ESCAPE@{escape_sec:.1f}s reason={escape_reason}"
        )
        assert escape_sec is not None, f"win={win_sec}: failed to trigger ESCAPE within 6.0 s"
        assert escape_sec <= 5.0, f"win={win_sec}: ESCAPE triggered too late ({escape_sec:.1f} s > 5.0 s)"


def test_escape_rear_blocked_and_lateral_cbf_no_zero_deadlock_and_escalation():
    """
    When rear_min <= 0.14 m coincides with a close left-side obstacle (0.12 m) and open right side:
      1. ESCAPE immediately commands open-side rotation (w < 0) + forward-out arc instead of
         sitting dead at (0, 0) or weak w = 0.20.
      2. Paired with DiscreteSoftCBFShield (w_max = 0.55), filtered (v, w) stays strictly non-zero
         (no deadlock) and closed-loop ESCAPE execution preserves physical body-radius clearance
         min(min_d_f, min_d_r) > 0.098 m on every tick.
      3. Sustained zero-progress during ESCAPE escalates _escape_escalation_level within 0.8 s.
    """
    planner = ProposedRecoveryPlanner(
        size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095,
        unstuck_window_sec=2.0, unstuck_min_disp_m=0.06, phase2b_mode=True,
    )
    shield = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=0.55, w_v=1.0, w_w=0.12, slip_margin_mps=0.020
    )
    wps = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(1.5, 0.0, 0.0)])

    # World obstacles around initial pose (1.0, 0.0, 0.0):
    # - Left side points at base_footprint x_b in {-0.02, 0.0, +0.02}, y_b = +0.120 m (d_f/d_r ~ 0.122..0.134 m)
    # - Rear points at base_scan x_s = -0.135 m
    #   (rear_min = 0.135 <= 0.14, base_footprint x_b = -0.167 -> d_r = 0.107 m > 0.098 m)
    # - Open front (+1.0 m) & open right (-1.2 m)
    world_obs = np.array(
        [
            [1.00, 0.120],
            [0.98, 0.120],
            [1.02, 0.120],
            [1.0 + (-0.135 + DEFAULT_LIDAR_OFFSET_X), 0.00],
            [1.0 + (-0.135 + DEFAULT_LIDAR_OFFSET_X), 0.03],
            [1.0 + (-0.135 + DEFAULT_LIDAR_OFFSET_X), -0.03],
            [2.00, 0.00],
            [1.00, -1.20],
        ],
        dtype=np.float64,
    )

    def _obs_to_sensor(rx_: float, ry_: float, rth_: float) -> np.ndarray:
        c, s = math.cos(rth_), math.sin(rth_)
        dx = world_obs[:, 0] - rx_
        dy = world_obs[:, 1] - ry_
        xb = c * dx + s * dy
        yb = -s * dx + c * dy
        return np.column_stack([xb - DEFAULT_LIDAR_OFFSET_X, yb])

    scan_pts0 = _obs_to_sensor(1.0, 0.0, 0.0).astype(np.float32)

    # Seed anchor then trigger displacement escape at t = 2.5 s (well outside docking_dist_th=0.50)
    planner.step(1.0, 0.0, 0.0, wps, wps[0], scan_pts0, 0.15, 0.55, 10.0, 0.12, 0.50)
    tag, v_esc, w_esc, _ = planner.step(
        1.0, 0.0, 0.0, wps, wps[0], scan_pts0, 0.15, 0.55, 12.5, 0.12, 0.50
    )
    assert tag == "ESCAPE"
    assert w_esc <= -0.50, f"Expected immediate open-right rotation w <= -0.50 when rear blocked, got {w_esc:.3f}"
    assert v_esc > 0.0, f"Expected forward-out creep when rear<=0.14 & front clear, got {v_esc:.3f}"

    # Verify CBF shield does NOT crush this escape command into (0, 0) deadlock
    res_cbf = shield.filter(
        v_nom=v_esc, w_nom=w_esc, rx=1.0, ry=0.0, rth=0.0,
        scan_pts_sensor=scan_pts0.astype(np.float64), update_stats=True,
    )
    assert math.hypot(res_cbf.v, res_cbf.w) >= 0.10, (
        f"ESCAPE + CBF deadlocked near (0,0): v={res_cbf.v:.4f}, w={res_cbf.w:.4f}"
    )
    assert res_cbf.w < -0.05, f"Expected CBF to preserve open-right turn, got w={res_cbf.w:.4f}"

    # Closed-loop ESCAPE + CBF rollout (15 ticks = 1.5 s): verify physical radius r_c = 0.098 m clearance on every step
    planner_cl = ProposedRecoveryPlanner(
        size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095,
        unstuck_window_sec=2.0, unstuck_min_disp_m=0.06, phase2b_mode=True,
    )
    shield_cl = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=0.55, w_v=1.0, w_w=0.12, slip_margin_mps=0.020
    )
    wps_cl = collections.deque([Waypoint(0.0, 0.0, 0.0), Waypoint(1.5, 0.0, 0.0)])
    rx, ry, rth = 1.0, 0.0, 0.0
    planner_cl.step(rx, ry, rth, wps_cl, wps_cl[0], scan_pts0, 0.15, 0.55, 10.0, 0.12, 0.50)
    min_d_f, min_d_r = _circle_obstacle_distances(rx, ry, rth, world_obs)
    ws_esc, vs_esc = [], []
    max_kkt_esc = 0.0
    for step_i in range(15):
        pts_s_now = _obs_to_sensor(rx, ry, rth)
        tag_c, v_c, w_c, _ = planner_cl.step(
            rx, ry, rth, wps_cl, wps_cl[0], pts_s_now.astype(np.float32),
            0.15, 0.55, 12.5 + step_i * 0.1, 0.12, 0.50,
        )
        res_c = shield_cl.filter(
            v_nom=v_c, w_nom=w_c, rx=rx, ry=ry, rth=rth, dt=0.1,
            scan_pts_sensor=pts_s_now, update_stats=True,
        )
        ws_esc.append(res_c.w)
        vs_esc.append(res_c.v)
        max_kkt_esc = max(max_kkt_esc, res_c.kkt_residual)
        rx += res_c.v * math.cos(rth) * 0.1
        ry += res_c.v * math.sin(rth) * 0.1
        rth += res_c.w * 0.1
        d_f, d_r = _circle_obstacle_distances(rx, ry, rth, world_obs)
        min_d_f = min(min_d_f, d_f)
        min_d_r = min(min_d_r, d_r)

    max_dw_esc = max(abs(ws_esc[i + 1] - ws_esc[i]) for i in range(len(ws_esc) - 1))
    w_flips_esc = sum(1 for i in range(len(ws_esc) - 1) if ws_esc[i] * ws_esc[i + 1] < -0.02)
    assert max_kkt_esc <= 1e-6
    assert min(min_d_f, min_d_r) > DEFAULT_R_CIRCLE, (
        f"ESCAPE closed-loop physical collision: min_d_f={min_d_f:.4f}m, min_d_r={min_d_r:.4f}m <= {DEFAULT_R_CIRCLE}"
    )

    # Simulate external physical stall (pose frozen + applied_v=0, applied_w=0) for 0.8 s -> escalation activates
    for k in range(1, 10):
        tag_e, v_e, w_e, _ = planner.step(
            1.0, 0.0, 0.0, wps, wps[0], scan_pts0, 0.15, 0.55, 12.5 + k * 0.1, 0.12, 0.50,
            applied_v=0.0, applied_w=0.0,
        )
    assert tag_e == "ESCAPE"
    assert planner._escape_escalation_level >= 1, "Expected ESCAPE stall escalation after 0.7 s freeze"
    assert planner.last_escape_escalated is True
    assert abs(w_e) >= 0.54
    print(
        f"[ESCAPE REAR-BLOCKED] raw=({v_esc:+.3f},{w_esc:+.3f}) cbf=({res_cbf.v:+.3f},{res_cbf.w:+.3f}) "
        f"CL(1.5s): end=({rx:+.3f},{ry:+.3f},th={math.degrees(rth):+.1f}deg) "
        f"min_d_f={min_d_f:.4f}m min_d_r={min_d_r:.4f}m w_flips={w_flips_esc} "
        f"max|dw|={max_dw_esc:.4f} max_kkt={max_kkt_esc:.2e} "
        f"escalated_lvl={planner._escape_escalation_level} esc_cmd=({v_e:+.3f},{w_e:+.3f})"
    )


def test_post_deadzone_cbf_safety_enforcement_and_planner_diag_logging():
    """
    Verify:
      1. enforce_post_deadzone_safety() prevents apply_motor_deadzone() from violating active CBF
         inequalities or dynamic box limits (e.g., v_lo_eff=0.0 / cbf_v_min=-0.08).
      2. RecoveryController emits [PLANNER_DIAG] logs on NORMAL -> STUCK -> ESCAPE transitions
         with CBF active/slack/singularity and min_lidar_distance telemetry.
    """
    # 1) Post-deadzone CBF safety verification
    shield = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=0.55, w_v=1.0, w_w=0.12, slip_margin_mps=0.020
    )
    # Front obstacle right at boundary where v_nom = 0.015 barely passes (intervened=False) or CBF yields small v
    pts_front = np.array([[0.190, 0.0]], dtype=np.float64)  # x_b = 0.158, d_f = 0.138 -> small positive b_f
    res = shield.filter(v_nom=0.015, w_nom=0.0, scan_pts_sensor=pts_front, update_stats=True)
    # Apply deadzone boost (0.015 -> 0.025) without suppress_v_boost (since CBF did not decelerate)
    v_dz, w_dz = apply_motor_deadzone(
        res.v, res.w, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55, min_v_reverse=-0.08,
        suppress_v_boost=False, suppress_w_boost=False,
    )
    # Re-verify through enforce_post_deadzone_safety
    v_safe, w_safe = shield.enforce_post_deadzone_safety(v_dz, w_dz, res.v, res.w)
    viol_cbf = max(0.0, float(np.max(shield._last_A @ np.array([res.v, res.w]) - shield._last_b)))
    viol_safe = max(0.0, float(np.max(shield._last_A @ np.array([v_safe, w_safe]) - shield._last_b)))
    assert viol_safe <= viol_cbf + 1e-6, f"Post-deadzone violated CBF: {viol_safe} > {viol_cbf}"
    assert v_safe >= -0.08 - 1e-9

    # Also test dynamic rear-block box (prefer_no_reverse=True -> v_lo_eff=0.0): deadzone reverse must be clamped >= 0.0
    res_nr = shield.filter(
        v_nom=-0.012, w_nom=0.0, scan_pts_sensor=np.array([[1.0, 0.0]]),
        update_stats=True, prefer_no_reverse=True,
    )
    v_dz_nr, w_dz_nr = apply_motor_deadzone(
        -0.012, 0.0, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55, min_v_reverse=-0.08,
    )
    v_safe_nr, _ = shield.enforce_post_deadzone_safety(v_dz_nr, w_dz_nr, res_nr.v, res_nr.w)
    assert v_safe_nr >= 0.0 - 1e-9, f"Expected dynamic no-reverse clamp >= 0, got {v_safe_nr}"

    # 2) RecoveryController [PLANNER_DIAG] state-transition log verification
    class _FakeTime:
        def __init__(self, sec: float):
            self.nanoseconds = int(round(sec * 1e9))

        def __sub__(self, other):
            return _FakeTime((self.nanoseconds - other.nanoseconds) / 1e9)

    logs = []
    ctrl = RecoveryController.__new__(RecoveryController)
    t_holder = [100.0]
    ctrl.get_clock = lambda: SimpleNamespace(now=lambda: _FakeTime(t_holder[0]))
    ctrl.get_logger = lambda: SimpleNamespace(
        info=lambda m, **k: logs.append(("INFO", m)),
        warn=lambda m, **k: logs.append(("WARN", m)),
        error=lambda m, **k: logs.append(("ERROR", m)),
    )
    ctrl.pub_cmd_vel = SimpleNamespace(publish=lambda m: None)
    ctrl.pub_system_status = SimpleNamespace(publish=lambda m: None)
    ctrl.pub_dock_trigger = SimpleNamespace(publish=lambda m: None)
    ctrl.state = SystemState.BACKTRACKING_HYBRID
    ctrl.fault_reason = "HEARTBEAT_TIMEOUT"
    ctrl.last_heartbeat_time = _FakeTime(90.0)
    ctrl.current_gas_level = 0.0
    ctrl.gas_threshold = 0.40
    ctrl.recovery_strategy = "proposed"
    ctrl.enable_phase2b_envelope = True
    ctrl.is_phase2b = False
    ctrl.enable_cbf_safety_shield = True
    ctrl.cbf_inner_loop_hz = 10.0
    ctrl.enable_dynamic_tracker = False
    ctrl.enable_spatiotemporal_dynamic_control = False
    ctrl.enable_semantic_astar_cost = False
    ctrl.enable_dynamic_headon_hold = False
    ctrl.enable_lidar_slip_residual = False
    ctrl.enable_scan_matching = False
    ctrl.use_semantic_rl_policy = False
    ctrl.use_aruco_docking = True
    ctrl.v_max = 0.15
    ctrl.w_max = 0.55
    ctrl.cbf_v_min = -0.08
    ctrl.min_effective_linear_vel = 0.025
    ctrl.min_effective_angular_vel = 0.08
    ctrl.wp_reach_radius = 0.12
    ctrl.docking_dist_th = 0.50
    ctrl.odom_initialized = True
    ctrl.current_x = 1.0
    ctrl.current_y = 0.0
    ctrl.current_theta = 0.0
    ctrl.actual_v = 0.0
    ctrl.actual_w = 0.0
    ctrl.last_cmd_v = 0.0
    ctrl.last_cmd_w = 0.0
    ctrl.recovery_step_count = 0
    ctrl._icp_section_ms_total = 0.0
    ctrl._icp_section_ms_max = 0.0
    ctrl._icp_section_count = 0
    ctrl._icp_section_last_log = 0.0
    ctrl._icp_run_count = 0
    ctrl._icp_skip_count = 0
    ctrl._last_planner_mode = "NORMAL"
    ctrl._last_planner_diag_log_sec = 0.0
    ctrl.latest_scan_pts = np.array([[0.0, 0.12], [1.0, 0.0], [0.0, -1.2]], dtype=np.float32)
    ctrl.latest_raw_ranges = []
    ctrl.latest_scan_spike_ratio = 0.0
    ctrl.latest_scan_pose = (1.0, 0.0, 0.0)
    ctrl.latest_scan_angle_min = 0.0
    ctrl.latest_scan_angle_increment = 2.0 * math.pi / 360.0
    ctrl.latest_dynamic_tracks = []
    ctrl.latest_dynamic_ch3 = None
    ctrl.dynamic_tracker = None
    ctrl.crossing_scheduler = None
    ctrl.context_rl_policy = None
    ctrl.cbf_shield = DiscreteSoftCBFShield(
        v_min=-0.08, v_max=0.15, w_max=0.55, w_v=1.0, w_w=0.12, slip_margin_mps=0.020
    )
    ctrl.latest_cbf_result = None
    ctrl.semantic_cache = SemanticObjectCache()
    ctrl.start_pose = Waypoint(0.0, 0.0, 0.0)
    ctrl.waypoint_stack = collections.deque([ctrl.start_pose, Waypoint(2.0, 0.0, 0.0)])
    ctrl.active_target_wp = ctrl.waypoint_stack[-1]
    ctrl.local_planner = ProposedRecoveryPlanner(
        size_m=6.0, resolution_m=0.04, inflation_radius_m=0.095,
        unstuck_window_sec=4.5, unstuck_min_disp_m=0.06, phase2b_mode=True,
    )

    for step_i in range(32):  # 3.2 s stalled beside 0.12 m left obstacle
        t_holder[0] = 100.0 + step_i * 0.1
        ctrl.latest_scan_stamp_sec = t_holder[0]
        ctrl.control_loop()

    diag_logs = [m for _, m in logs if "[PLANNER_DIAG]" in m]
    assert any("mode=NORMAL->STUCK" in m for m in diag_logs), f"Missing NORMAL->STUCK log: {diag_logs}"
    assert any("->ESCAPE" in m for m in diag_logs), f"Missing ->ESCAPE log: {diag_logs}"
    assert any("slack=" in m and "min_lidar=0.120m" in m for m in diag_logs)
    print(f"[POST-DEADZONE & DIAG LOG] viol_cbf={viol_cbf:.6f} viol_safe={viol_safe:.6f} n_diag_logs={len(diag_logs)}")
    for dl in diag_logs[:4]:
        print("  ", dl)


# ---------------------------------------------------------------------------
# Regression tests for cbf_safety_shield code review (2026-12-02, #47):
#   #1 per-tick slew bounds must never forbid stopping (v = 0 / w = 0)
#   #2 post-deadzone re-check must be row-wise, not max-violation only
#   #3 rate/slew/hysteresis/tangential memory must expire after a control gap
# Scenario geometry (sensor frame, default shield parameters):
#   _OPEN       : nothing within 3 m
#   _PINCH      : side post (0.0, +0.12) + front wall (0.155, 0.0); front barrier already breached
#   _LEFT_FRONT : single point (0.13, +0.10); barrier breached on the left-front
#   _FRONT_WALL : single point (0.13, 0.0); fresh shield backs away (v < 0)
#   _SIDE_NEAR  : single point (0.0, +0.14); 0 < min_h_static < 0.005, forward motion allowed
# ---------------------------------------------------------------------------
_OPEN = np.array([[3.0, 0.0]], dtype=np.float64)
_PINCH = np.array([[0.0, 0.12], [0.155, 0.0]], dtype=np.float64)
_LEFT_FRONT = np.array([[0.13, 0.10]], dtype=np.float64)
_FRONT_WALL = np.array([[0.13, 0.0]], dtype=np.float64)
_SIDE_NEAR = np.array([[0.0, 0.14]], dtype=np.float64)
_DYN_PASSED_RIGHT = [(0.6, -0.15, -0.8, 0.0, 0.18)]
_DYN_HEAD_ON = [(0.6, 0.0, -0.8, 0.0, 0.18)]


def _filter_once(shield, v_nom, w_nom, pts, now_sec=None, dyn=None):
    kwargs = {"dt": 0.1, "scan_pts_sensor": pts, "dynamic_obstacles": dyn}
    if now_sec is not None:
        kwargs["now_sec"] = now_sec
    return shield.filter(v_nom, w_nom, **kwargs)


def test_slew_bounds_never_force_motion_into_breached_barrier():
    """#1: right after driving at 0.2 m/s, a breached front barrier must still be able to stop the robot;
    the per-tick v slew box (a hard limit, while CBF rows are soft) must not keep it driving forward."""
    fresh = _filter_once(DiscreteSoftCBFShield(), 0.2, 0.0, _PINCH)
    assert fresh.min_h_static < 0.0 and fresh.v < 0.0  # precondition: breached, fresh shield backs away

    shield = DiscreteSoftCBFShield()
    _filter_once(shield, 0.2, 0.0, _OPEN, now_sec=100.0)
    res = _filter_once(shield, 0.2, 0.0, _PINCH, now_sec=100.1)
    assert res.lateral_singularity > 0.15  # slew box branch is active
    assert res.v <= 1e-6, f"slew box forced forward motion into breached front wall: v={res.v:.4f}"


def test_post_deadzone_recheck_rejects_new_violation_on_satisfied_row():
    """#2: a deadzone boost may not break a row the CBF output satisfied, even if another row has slack."""
    shield = DiscreteSoftCBFShield()
    # Row 0: w <= -0.05 (CBF output w = 0 violates it by 0.05, i.e. slack in use).
    # Row 1: v <= 0.02  (CBF output v = 0 satisfies it).
    shield._last_A = np.array([[0.0, 1.0], [1.0, 0.0]], dtype=np.float64)
    shield._last_b = np.array([-0.05, 0.02], dtype=np.float64)

    v_safe, w_safe = shield.enforce_post_deadzone_safety(0.06, 0.0, 0.0, 0.0)

    assert v_safe <= 0.02 + 1e-6, f"deadzone boost broke satisfied row v <= 0.02: v={v_safe:.4f}"
    assert w_safe <= 0.0 + 1e-6, f"row w <= -0.05 got worse than the CBF output: w={w_safe:.4f}"


@pytest.mark.parametrize(
    "hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn",
    [
        # stale slew/rate anchor on v (drove at 0.2 m/s in the open)
        ((0.2, 0.0), _OPEN, None, (0.2, 0.0), _PINCH, None),
        # stale slew/rate anchor on w (turned left at +0.55 rad/s in the open)
        ((0.0, 0.55), _OPEN, None, (0.0, 0.0), _LEFT_FRONT, None),
        # stale reverse hysteresis (backed away from a front wall)
        ((0.0, 0.0), _FRONT_WALL, None, (0.15, 0.0), _SIDE_NEAR, None),
        # stale tangential-steer sign (dodged an obstacle passing on the right)
        ((0.15, 0.0), _OPEN, _DYN_PASSED_RIGHT, (0.15, 0.0), _OPEN, _DYN_HEAD_ON),
    ],
    ids=["slew_v", "slew_w", "reverse_hysteresis", "tangential_sign"],
)
def test_stale_shield_history_is_ignored_after_control_gap(
    hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn
):
    """#3: after a 5 s gap (controller ran other states), the shield must behave exactly like a fresh one."""
    fresh = _filter_once(DiscreteSoftCBFShield(), probe_cmd[0], probe_cmd[1], probe_pts, dyn=probe_dyn)

    shield = DiscreteSoftCBFShield()
    _filter_once(shield, hist_cmd[0], hist_cmd[1], hist_pts, now_sec=100.0, dyn=hist_dyn)
    stale = _filter_once(shield, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.0, dyn=probe_dyn)

    assert abs(stale.v - fresh.v) < 1e-9 and abs(stale.w - fresh.w) < 1e-9, (
        f"stale history leaked: stale=({stale.v:.4f}, {stale.w:.4f}) fresh=({fresh.v:.4f}, {fresh.w:.4f})"
    )


def test_recent_shield_history_still_applies_within_one_control_period():
    """#3 guard: the intended 1-tick memories (reverse hysteresis, tangential sign) must survive a normal tick."""
    hyst = DiscreteSoftCBFShield()
    first = _filter_once(hyst, 0.0, 0.0, _FRONT_WALL, now_sec=100.0)
    assert first.v < 0.0  # precondition: backed away
    nxt = _filter_once(hyst, 0.15, 0.0, _SIDE_NEAR, now_sec=100.1)
    assert abs(nxt.v) <= 1e-6, f"reverse hysteresis should hold v = 0 for one tick, got v={nxt.v:.4f}"

    tan = DiscreteSoftCBFShield()
    _filter_once(tan, 0.15, 0.0, _OPEN, now_sec=100.0, dyn=_DYN_PASSED_RIGHT)
    nxt_tan = _filter_once(tan, 0.15, 0.0, _OPEN, now_sec=100.1, dyn=_DYN_HEAD_ON)
    assert nxt_tan.w > 0.0, f"tangential sign memory (+1, left) should persist for one tick, got w={nxt_tan.w:.4f}"


@pytest.mark.parametrize(
    "hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn",
    [
        ((0.0, 0.0), _FRONT_WALL, None, (0.15, 0.0), _SIDE_NEAR, None),
        ((0.15, 0.0), _OPEN, _DYN_PASSED_RIGHT, (0.15, 0.0), _OPEN, _DYN_HEAD_ON),
    ],
    ids=["reverse_hysteresis", "tangential_sign"],
)
def test_fail_safe_tick_after_control_gap_does_not_revive_stale_memories(
    hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn
):
    """#3 x R5 (#48): a NaN-command fail-safe tick is a control tick too. After a 5 s gap it must expire
    the pre-gap memories, not just refresh the clock and make them look one tick old."""
    nan = float("nan")
    ref = DiscreteSoftCBFShield()  # same fail-safe tick, no pre-gap history
    fs_ref = _filter_once(ref, nan, 0.0, probe_pts, now_sec=105.0, dyn=probe_dyn)
    assert (fs_ref.v, fs_ref.w) == (0.0, 0.0) and fs_ref.nonfinite_input
    want = _filter_once(ref, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    shield = DiscreteSoftCBFShield()
    _filter_once(shield, hist_cmd[0], hist_cmd[1], hist_pts, now_sec=100.0, dyn=hist_dyn)
    fs = _filter_once(shield, nan, 0.0, probe_pts, now_sec=105.0, dyn=probe_dyn)
    assert (fs.v, fs.w) == (0.0, 0.0) and fs.nonfinite_input
    got = _filter_once(shield, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    assert abs(got.v - want.v) < 1e-9 and abs(got.w - want.w) < 1e-9, (
        f"pre-gap memory revived by the fail-safe tick: got=({got.v:.4f}, {got.w:.4f}) "
        f"want=({want.v:.4f}, {want.w:.4f})"
    )


@pytest.mark.parametrize(
    "hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn",
    [
        ((0.0, 0.0), _FRONT_WALL, None, (0.15, 0.0), _SIDE_NEAR, None),
        ((0.15, 0.0), _OPEN, _DYN_PASSED_RIGHT, (0.15, 0.0), _OPEN, _DYN_HEAD_ON),
    ],
    ids=["reverse_hysteresis", "tangential_sign"],
)
def test_consecutive_fail_safe_ticks_clear_hysteresis_and_tangential_sign(
    hist_cmd, hist_pts, hist_dyn, probe_cmd, probe_pts, probe_dyn
):
    """#50: consecutive fail-safe stops kept refreshing _last_filter_sec without clearing
    _rev_hyst_ticks or _last_tan_sign, reviving seconds-old memories once finite input resumed."""
    nan = float("nan")
    ref = DiscreteSoftCBFShield()
    _filter_once(ref, nan, 0.0, _OPEN, now_sec=105.0)
    want = _filter_once(ref, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    shield = DiscreteSoftCBFShield()
    _filter_once(shield, hist_cmd[0], hist_cmd[1], hist_pts, now_sec=100.0, dyn=hist_dyn)
    for k in range(1, 51):
        fs = _filter_once(shield, nan, 0.0, _OPEN, now_sec=100.0 + 0.1 * k)
        assert (fs.v, fs.w) == (0.0, 0.0) and fs.nonfinite_input
    got = _filter_once(shield, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    assert abs(got.v - want.v) < 1e-9 and abs(got.w - want.w) < 1e-9, (
        f"consecutive fail-safe ticks froze stale memory: got=({got.v:.4f}, {got.w:.4f}) "
        f"want=({want.v:.4f}, {want.w:.4f})"
    )


def test_tick_history_expiry_boundary_and_backward_clock_jump():
    """#50: verify 2.5*dt boundary (0.24 s kept vs 0.26 s expired) and backward clock jump."""
    fresh = _filter_once(DiscreteSoftCBFShield(), 0.15, 0.0, _SIDE_NEAR)
    assert fresh.v > 0.10  # precondition: fresh shield drives forward

    kept = DiscreteSoftCBFShield()
    _filter_once(kept, 0.0, 0.0, _FRONT_WALL, now_sec=100.0)
    res_kept = _filter_once(kept, 0.15, 0.0, _SIDE_NEAR, now_sec=100.24)
    assert abs(res_kept.v) <= 1e-6, f"0.24 s <= 0.25 s should keep hysteresis, got v={res_kept.v:.4f}"

    expired = DiscreteSoftCBFShield()
    _filter_once(expired, 0.0, 0.0, _FRONT_WALL, now_sec=100.0)
    res_exp = _filter_once(expired, 0.15, 0.0, _SIDE_NEAR, now_sec=100.26)
    assert abs(res_exp.v - fresh.v) < 1e-9, f"0.26 s > 0.25 s should expire hysteresis, got v={res_exp.v:.4f}"

    back = DiscreteSoftCBFShield()
    _filter_once(back, 0.0, 0.0, _FRONT_WALL, now_sec=100.0)
    res_back = _filter_once(back, 0.15, 0.0, _SIDE_NEAR, now_sec=99.9)
    assert abs(res_back.v - fresh.v) < 1e-9, f"backward clock jump should expire hysteresis, got v={res_back.v:.4f}"


class _FakeRosTime:
    """rclpy Time stand-in: control_loop() only subtracts times and reads nanoseconds."""

    def __init__(self, ns):
        self.nanoseconds = int(ns)

    def __sub__(self, other):
        return _FakeRosTime(self.nanoseconds - other.nanoseconds)


_SCAN_INC = 2.0 * math.pi / 360.0


def _make_proposed_backtracking_ctrl():
    """RecoveryController backtracking on the proposed_rl path with the Phase 4 DynamicObstacleTracker enabled,
    as robot_onboard_real.launch.py wires it (enable_dynamic_tracker follows enable_phase4, default true)."""
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.BACKTRACKING_HYBRID
    c.fault_reason = "HEARTBEAT_TIMEOUT"
    c.recovery_strategy = "proposed_rl"
    c.odom_initialized = True
    c.heartbeat_received_once = True
    c.last_heartbeat_time = _FakeRosTime(0)
    c.get_clock = lambda: SimpleNamespace(now=lambda: _FakeRosTime(100.0 * 1e9))
    c.get_logger = lambda: SimpleNamespace(
        info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None
    )
    c.pub_system_status = SimpleNamespace(publish=lambda m: None)
    c.cmds = []
    c.pub_cmd_vel = SimpleNamespace(publish=lambda m: c.cmds.append((m.linear.x, m.angular.z)))
    c.current_x, c.current_y, c.current_theta = 2.0, 0.0, math.pi
    c.raw_odom_x, c.raw_odom_y, c.raw_odom_theta = 2.0, 0.0, math.pi
    c.corr_x, c.corr_y, c.corr_th = 0.0, 0.0, 0.0
    c.actual_v, c.actual_w = 0.0, 0.0
    c.last_cmd_v, c.last_cmd_w = 0.1, 0.0
    c.v_max, c.w_max = 0.20, 0.65
    c.cbf_v_min = -0.10
    c.enable_cbf_safety_shield = True
    c.min_effective_linear_vel = 0.025
    c.min_effective_angular_vel = 0.08
    c.wp_reach_radius = 0.20
    c.docking_dist_th = 0.50
    c.use_aruco_docking = False
    c.kp_lin, c.kp_ang = 0.5, 1.2
    c.current_gas_level = 0.0
    c.gas_threshold = 0.8
    c.clear_stack_on_link_restore = False
    c.reset_corr_on_episode = False
    c.enable_semantic_astar_cost = False
    c.enable_spatiotemporal_dynamic_control = False
    c.crossing_scheduler = None
    c.dynamic_tracker = DynamicObstacleTracker()  # real Phase 4 wiring, not None (#50 review)
    c.local_grid_res_m = 0.05
    c.context_rl_policy = None
    c.cbf_inner_loop_hz = 10.0
    c.cbf_shield = DiscreteSoftCBFShield()
    c.latest_cbf_result = None
    c.semantic_cache = SemanticObjectCache()
    c.start_pose = Waypoint(0.0, 0.0, 0.0)
    c.waypoint_stack = collections.deque([c.start_pose, Waypoint(1.0, 0.0, 0.0)])
    c.active_target_wp = c.waypoint_stack[-1]
    c.latest_raw_ranges = [2.0] * 360
    c.latest_scan_angle_min = 0.0
    c.latest_scan_angle_increment = 2.0 * math.pi / 360.0
    c.latest_scan_pts = np.array(
        [[2.0 * math.cos(a), 2.0 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 180, endpoint=False)],
        dtype=np.float32,
    )
    c.latest_scan_pose = (2.0, 0.0, math.pi)
    c.latest_scan_stamp_sec = 100.0
    c.latest_scan_spike_ratio = 0.0
    c.latest_dynamic_tracks = []
    c.latest_dynamic_ch3 = None
    c.local_planner = ProposedRecoveryPlanner()
    c._icp_section_ms_total = 0.0
    c._icp_section_ms_max = 0.0
    c._icp_section_count = 0
    c._icp_section_last_log = 0.0
    c._icp_run_count = 0
    c._icp_skip_count = 0
    setattr(c, 'perform_scan_matching_correction', lambda: None)
    setattr(c, 'stop_robot', lambda: c.cmds.append((0.0, 0.0)))
    c.smoke_lidar_noise_prob = 0.0
    c.enable_lidar_despike = False
    c._scan_tick_seq = 0
    c.lidar_min_dist = 0.12
    c.lidar_fov = 0.6
    c.lidar_danger_dist = 0.25
    c.td3_clearance_dist = 0.40
    c.enable_lidar_slip_residual = False
    c.start_scan_pts = None
    return c


def _corrupt_angle_scan(angle_min=math.nan, angle_increment=_SCAN_INC, sec=101):
    """A /scan with a wall 0.17 m ahead whose angle metadata may be non-finite."""
    return SimpleNamespace(
        ranges=[0.17] + [2.0] * 359,
        angle_min=angle_min,
        angle_increment=angle_increment,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)),
    )


def test_controller_control_loop_fails_safe_on_nonfinite_pose():
    """#50: in RecoveryController.control_loop(), a NaN/inf pose used to crash local_planner.step()
    before publishing (0, 0)."""
    # 1. NaN x pose from /odom must publish (0, 0) without crashing local_planner.step()
    c_nan = _make_proposed_backtracking_ctrl()
    c_nan.current_x = float("nan")
    c_nan.control_loop()
    assert c_nan.cmds == [(0.0, 0.0)], f"NaN pose did not publish stop: {c_nan.cmds}"
    assert c_nan.latest_cbf_result is not None and c_nan.latest_cbf_result.nonfinite_input

    # 2. inf heading must publish (0, 0) without crashing local_planner.step()
    c_inf = _make_proposed_backtracking_ctrl()
    c_inf.current_theta = float("inf")
    c_inf.control_loop()
    assert c_inf.cmds == [(0.0, 0.0)], f"inf heading did not publish stop: {c_inf.cmds}"
    assert c_inf.latest_cbf_result is not None and c_inf.latest_cbf_result.nonfinite_input


@pytest.mark.parametrize(
    "angle_min, angle_increment",
    [(math.nan, _SCAN_INC), (math.inf, _SCAN_INC), (0.0, math.nan), (0.0, -math.inf)],
    ids=["angle_min_nan", "angle_min_inf", "increment_nan", "increment_-inf"],
)
def test_controller_control_loop_fails_safe_on_nonfinite_scan_angle(angle_min, angle_increment):
    """#50: a /scan whose angle metadata is NaN/inf, with a wall 0.17 m ahead, must end in (0, 0).
    #50 review: with the real Phase 4 tracker (the first version of this test used dynamic_tracker=None) the corrupt
    scan raised IndexError in DynamicObstacleTracker.update() before the shield ran, killing the node.
    #50 review 2: the tick still ran local_planner.step() on the scan's raw ranges, whose rolling grid assumed bearings
    from 0 rad and carved open rays through walls it had already mapped.
    Since review 2 this branch stops before _update_dynamic_tracker(), so this test no longer reaches the tracker
    (#50 review 3). NORMAL_TELEOP still hands the tracker such a scan, but only test_dynamic_tracker.py
    (test_scan_with_nonfinite_angle_metadata_is_skipped_without_crashing, test_unplaceable_scan_coasts_tracks_like_a_
    missed_scan) checks what it does with it: once warm, its trig cache compares NaN as unchanged and reuses the last
    bearings, so dropping the tracker's own check fails no controller-level test."""
    c = _make_proposed_backtracking_ctrl()
    step_calls = []
    real_step = c.local_planner.step

    def spy_step(**kw):
        step_calls.append(kw)
        return real_step(**kw)

    c.local_planner.step = spy_step
    c.cb_scan(_corrupt_angle_scan(angle_min, angle_increment))
    assert c.latest_scan_pts is None and c.obstacle_detected  # no Cartesian points from a scan with no bearings
    c.control_loop()
    assert c.cmds == [(0.0, 0.0)], f"non-finite scan angle did not publish stop: {c.cmds}"
    assert c.latest_cbf_result is not None and c.latest_cbf_result.nonfinite_input
    assert step_calls == [], "local_planner.step() ingested a scan with non-finite angle metadata"


@pytest.mark.parametrize("bad_x", [math.nan, 1.0e9], ids=["nan", "1e9"])
def test_controller_survives_scan_taken_while_odometry_was_unusable(bad_x):
    """#50 review 2: cb_scan() stores the pose at which each scan arrived. A scan that came while /odom was NaN kept a
    NaN latest_scan_pose; on the next tick after /odom recovered the pose guards passed, _update_dynamic_tracker()
    handed that pose to DynamicObstacleTracker.update(), and _recenter_grid() raised ValueError, killing the node.
    #50 review 3: a finite /odom x of 1e9 m did the same through the tracker's grid indices (IndexError)."""
    c = _make_proposed_backtracking_ctrl()
    c.current_x = bad_x
    c.cb_scan(
        SimpleNamespace(
            ranges=[2.0] * 360,
            angle_min=0.0,
            angle_increment=_SCAN_INC,
            header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
        )
    )
    sx = c.latest_scan_pose[0]
    assert sx == bad_x or (math.isnan(sx) and math.isnan(bad_x))  # precondition: the scan kept the bad pose
    c.current_x = 2.0  # /odom recovers before the next scan
    c.control_loop()
    assert len(c.cmds) == 1 and all(math.isfinite(u) for u in c.cmds[0]), f"no finite command: {c.cmds}"
    assert c.dynamic_tracker.last_did_update  # consumed once, as a missed scan


def _make_teleop_ctrl():
    """NORMAL_TELEOP controller with the RL warm-up on and a recording stand-in for ContextRLStudentPolicy."""
    c = _make_proposed_backtracking_ctrl()
    c.state = SystemState.NORMAL_TELEOP
    c.last_heartbeat_time = _FakeRosTime(100.0 * 1e9)
    c.heartbeat_timeout = 1.0e9
    c.last_gas_time = None
    c.gas_stale_timeout = 1.0e9
    c.enable_teleop_rl_warmup = True
    c.rl_observe_calls = []
    c.context_rl_policy = SimpleNamespace(observe=lambda **kw: c.rl_observe_calls.append(kw))
    c._get_active_semantic_channels = lambda: (None, None)
    c._get_rl_actual_velocity = lambda: (0.0, 0.0)
    return c


def test_teleop_rl_warmup_skips_a_scan_with_nonfinite_angle_metadata():
    """#50 review 2: in NORMAL_TELEOP the RL warm-up fed a scan with NaN/inf angle metadata to
    ContextRLStudentPolicy.observe(). With angle_min NaN every ray fell into one bin, and on a cold start that collapsed
    frame filled all 16 history frames the policy reads once recovery starts."""
    c = _make_teleop_ctrl()
    c.control_loop()
    assert len(c.rl_observe_calls) == 1  # precondition: a valid scan is observed
    c.cb_scan(_corrupt_angle_scan())
    c.control_loop()
    assert len(c.rl_observe_calls) == 1, "a scan with non-finite angle metadata was fed to the RL warm-up"


def test_teleop_tick_with_nonfinite_pose_skips_tracker_planner_and_rl():
    """#50: in NORMAL_TELEOP a NaN/inf pose reached the tracker, the rolling-grid observe and the RL warm-up
    (#50 review 2 found that reverting the guard failed no test)."""
    c = _make_teleop_ctrl()
    tracker_calls, grid_calls = [], []
    c._update_dynamic_tracker = lambda now_sec: tracker_calls.append(now_sec)
    c.local_planner.observe = lambda *a, **k: grid_calls.append(a)
    c.current_theta = math.nan
    c.control_loop()
    assert tracker_calls == [] and grid_calls == [] and c.rl_observe_calls == []
    assert c.state == SystemState.NORMAL_TELEOP and c.cmds == []


def test_nonfinite_odometry_twist_reads_as_zero():
    """#50 review 3: cb_odometry() stored a NaN/inf twist as actual_v/actual_w. The pose was finite, so every guard
    passed and the RL warm-up fed act_v = NaN to ContextRLStudentPolicy.observe(); one such frame made the ONNX policy
    output (nan, nan) until it left the 16-frame history. The ICP velocity prior read the same two values.
    #50 review 4: the review-3 fix held the last finite value instead. The other readers (the tracker's turn-rate
    gate, the dynamic-hold and legacy alpha gates, the head-on closing speed) had treated NaN like 0, so a held turn
    rate of 0.35 rad/s or more kept them switched for as long as the twist stayed NaN. A NaN/inf component reads 0.0."""
    c = _make_teleop_ctrl()
    del c._get_rl_actual_velocity  # the controller's own: wheel odometry while the ICP slip residual is off
    c.log_dist_th, c.log_angle_th = 0.3, 0.5
    c.last_logged_x, c.last_logged_y, c.last_logged_theta = 2.0, 0.0, math.pi
    for v, w in ((0.12, -0.3), (math.nan, math.inf), (-math.inf, math.nan)):
        c.cb_odometry(_odom_msg(2.0, yaw=math.pi, v=v, w=w))
        c.control_loop()
    acts = [(kw["act_v"], kw["act_w"]) for kw in c.rl_observe_calls]
    assert acts == [(0.12, -0.3), (0.0, 0.0), (0.0, 0.0)], f"RL warm-up observed {acts}"


@pytest.mark.parametrize("bad_x", [1.0e9, 1.0e308], ids=["1e9", "1e308"])
@pytest.mark.parametrize("path", ["teleop", "proposed", "method_a"])
def test_controller_stops_on_a_finite_but_out_of_range_pose(path, bad_x):
    """#50 review 3: a finite but absurd /odom pose passed every guard. In NORMAL_TELEOP, on the proposed path and in
    Method A the tick reached DynamicObstacleTracker.update(), whose float32/int32 cell indices went out of range
    (IndexError from 1e9 m, OverflowError in _recenter_grid past 1e307 m), killing the node; the rolling planner
    failed the same way from 1e18 m. Such a pose must be handled like a NaN one."""
    if path == "teleop":
        c = _make_teleop_ctrl()
    elif path == "proposed":
        c = _make_proposed_backtracking_ctrl()
    else:
        c = _make_method_a_ctrl(SystemState.BACKTRACKING_HYBRID, td3=False)
    state0 = c.state
    c.current_x = bad_x
    c.latest_scan_pose = (bad_x, 0.0, math.pi)  # the scan arrived at that pose too
    c.control_loop()
    assert c.state == state0, f"{path}: moved {state0} to {c.state}"
    if path == "teleop":
        assert c.rl_observe_calls == [] and c.cmds == []
    else:
        assert c.cmds == [(0.0, 0.0)], f"{path}: published {c.cmds}"


class _FakeTD3:
    """TD3LocalAvoidancePolicy stand-in: always steers forward-left, as the trained policy does near a wall."""

    def predict(self, state_vec):
        return 0.15, 0.2


def _make_method_a_ctrl(state, td3):
    """RecoveryController on the Method A (baseline) backtracking path, optionally with TD3 local avoidance."""
    c = _make_proposed_backtracking_ctrl()
    c._route_localizer = None         # as __init__ leaves it when enable_route_localizer is off
    c.recovery_strategy = "method_a"
    c.state = state
    # OBSTACLE_HOLD is entered from ROTATE/TRANSLATE and resumes into it once the obstacle clears.
    c.previous_state = SystemState.BACKTRACKING_ROTATE if state == SystemState.OBSTACLE_HOLD else state
    c.enable_td3_avoidance = td3
    c.td3_policy = _FakeTD3() if td3 else None
    c.td3_avoid_step = 0
    c.td3_max_avoid_steps = 60
    c.heading_tol = 0.15
    c.enable_hybrid = True
    c.lookahead_dist = 0.5
    c.obstacle_detected = False
    c.td3_obstacle_detected = False
    c.wp_advances = []
    c.check_proximity_or_next_waypoint = lambda: c.wp_advances.append(c.state)
    c.select_next_waypoint = lambda: c.wp_advances.append(c.state)
    return c


@pytest.mark.parametrize("fault", ["nan_pose", "corrupt_scan_angle"])
@pytest.mark.parametrize(
    "state, td3",
    [
        (SystemState.BACKTRACKING_ROTATE, False),
        (SystemState.BACKTRACKING_ROTATE, True),
        (SystemState.BACKTRACKING_TRANSLATE, False),
        (SystemState.BACKTRACKING_TRANSLATE, True),
        (SystemState.BACKTRACKING_HYBRID, False),
        (SystemState.BACKTRACKING_HYBRID, True),
        (SystemState.LOCAL_TD3_AVOIDANCE, True),
        (SystemState.OBSTACLE_HOLD, False),
    ],
    ids=["rotate", "rotate_td3", "translate", "translate_td3", "hybrid", "hybrid_td3", "td3_avoidance",
         "obstacle_hold"],
)
def test_method_a_backtracking_stops_on_nonfinite_pose_or_scan_angle(state, td3, fault):
    """#50 review 2: Method A had no finite-input guard. With a NaN pose every comparison is false: ROTATE took the
    heading as aligned and handed over to HYBRID, which published (v_max, w_max) = (0.2, 0.65) through min/max clamps
    of NaN, and TRANSLATE took the waypoint as reached. A scan with NaN/inf angle metadata set td3_obstacle_detected,
    which sent ROTATE/TRANSLATE into TD3 avoidance at v >= 0.03 m/s, while HYBRID kept driving at 0.2 m/s. Every tick
    must publish (0, 0) and leave the state machine and the waypoint stack alone until the inputs are finite.
    #50 review 3: OBSTACLE_HOLD sat in the guard untested (dropping it failed nothing); with a NaN pose and the
    obstacle gone it resumed ROTATE."""
    c = _make_method_a_ctrl(state, td3)
    if fault == "nan_pose":
        c.current_x = math.nan
        c.latest_scan_pose = (math.nan, 0.0, math.pi)
    else:
        c.cb_scan(_corrupt_angle_scan())
    n_wp = len(c.waypoint_stack)
    for _ in range(3):
        c.control_loop()
    assert c.cmds == [(0.0, 0.0)] * 3, f"{fault} in {state}: published {c.cmds}"
    assert c.state == state, f"{fault} moved {state} to {c.state}"
    assert c.wp_advances == [] and len(c.waypoint_stack) == n_wp, f"{fault} advanced the waypoint stack"


@pytest.mark.parametrize("enable_hybrid", [True, False], ids=["hybrid", "rotate_translate"])
def test_emergency_stop_waits_for_a_usable_pose_before_choosing_how_to_backtrack(enable_hybrid):
    """#50 review 3: EMERGENCY_STOP starts with BACKTRACKING_ROTATE when the robot faces away from the first waypoint.
    With a NaN pose heading_diff was NaN, the test false, and it went straight to HYBRID or TRANSLATE whatever the
    heading. It must stay stopped in EMERGENCY_STOP until the pose is usable, then choose."""
    c = _make_method_a_ctrl(SystemState.EMERGENCY_STOP, td3=False)
    c.enable_hybrid = enable_hybrid
    c.current_theta = 0.0  # at (2, 0) facing +x, away from the waypoint at (1, 0)
    c.current_x = math.nan
    for _ in range(2):
        c.control_loop()
    assert c.state == SystemState.EMERGENCY_STOP and c.cmds == [(0.0, 0.0)] * 2, f"{c.state}: {c.cmds}"
    c.current_x = 2.0  # /odom recovers
    c.control_loop()
    assert c.state == SystemState.BACKTRACKING_ROTATE


def test_emergency_stop_with_an_empty_stack_hands_over_to_aruco_whatever_the_pose():
    """#50 review 4: the review-3 wait applies only when a waypoint must be aimed at. With an empty stack the handover
    to ArUco docking uses no pose and must not wait for /odom (no test held the guard below the empty-stack check)."""
    c = _make_method_a_ctrl(SystemState.EMERGENCY_STOP, td3=False)
    c.waypoint_stack.clear()
    c.current_x = math.nan
    c.control_loop()
    assert c.state == SystemState.HANDOVER_TO_ARUCO, c.state


@pytest.mark.parametrize("bad_x", [math.nan, 1.0e9], ids=["nan", "1e9"])
def test_link_restore_never_anchors_the_return_on_an_unusable_pose(bad_x):
    """#50 review 4: a link restored at MISSION_COMPLETE clears the stack and re-anchors start_pose at the current
    pose. With /odom NaN at that moment the anchor was (nan, 0) and last_logged_x NaN, so no breadcrumb was ever
    logged again, and on the next emergency Method A HYBRID published (0.2, 0.65) every tick toward the NaN target
    while proposed_rl raised ValueError in local_planner.step(). Every #50 guard checks the pose, not the target.
    The anchor must wait for the next usable /odom."""
    c = _make_method_a_ctrl(SystemState.MISSION_COMPLETE, td3=False)
    c.heartbeat_timeout, c.last_gas_time, c.gas_stale_timeout = 1.0e9, None, 1.0e9
    c.enable_teleop_rl_warmup = False
    c.log_dist_th, c.log_angle_th = 0.3, 0.5
    c.last_heartbeat_time = _FakeRosTime(100.0 * 1e9)  # link back ...
    c._link_restored_timer = _FakeRosTime(98.0 * 1e9)  # ... for 2 s (> 1.2 s)
    c.current_x = bad_x
    c.control_loop()
    assert c.state == SystemState.NORMAL_TELEOP  # precondition: restored, stack cleared
    assert c.start_pose is None and len(c.waypoint_stack) == 0, f"anchored at {c.start_pose.x}"
    c.cb_odometry(_odom_msg(2.0, yaw=math.pi))  # /odom recovers: the anchor is set there
    anchor: Any = c.start_pose
    assert (anchor.x, anchor.y) == (2.0, 0.0) and len(c.waypoint_stack) == 1
    c.cb_odometry(_odom_msg(1.5, yaw=math.pi))  # 0.5 m on: an ordinary breadcrumb
    assert len(c.waypoint_stack) == 2


def _odom_msg(x, y=0.0, yaw=0.0, v=0.0, w=0.0):
    return SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.5 * yaw), w=math.cos(0.5 * yaw)),
            )
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w))),
    )


def test_odometry_never_records_a_nonfinite_start_anchor_or_breadcrumb():
    """#50: a NaN first /odom message became start_pose, the return target (#50 review 2 found no test for the guard).
    #50 review 2: after start-up an inf /odom x in NORMAL_TELEOP passed the breadcrumb distance test (hypot = inf) and
    pushed (inf, nan) onto the LIFO stack for good."""
    c = _make_proposed_backtracking_ctrl()
    c.state = SystemState.INIT
    c.odom_initialized = False
    c.start_pose = None
    c.waypoint_stack = collections.deque()
    c.latest_scan_pts = None
    c.log_dist_th, c.log_angle_th = 0.3, 0.5
    c.cb_odometry(_odom_msg(math.nan))
    assert not c.odom_initialized and c.start_pose is None and len(c.waypoint_stack) == 0
    c.cb_odometry(_odom_msg(1.0))
    assert c.odom_initialized and (c.start_pose.x, c.start_pose.y) == (1.0, 0.0)

    c.state = SystemState.NORMAL_TELEOP
    n0 = len(c.waypoint_stack)
    for bad_x in (math.inf, math.nan):
        c.cb_odometry(_odom_msg(bad_x))
    assert len(c.waypoint_stack) == n0, f"non-finite breadcrumb logged: {[(w.x, w.y) for w in c.waypoint_stack]}"
    c.cb_odometry(_odom_msg(1.5))  # /odom recovers 0.5 m on: an ordinary breadcrumb
    assert len(c.waypoint_stack) == n0 + 1 and c.waypoint_stack[-1].x == pytest.approx(1.5)


def test_controller_forwards_ros_time_so_stale_shield_history_expires():
    """#3 integration: RecoveryController._apply_cbf_safety_shield must pass now_sec to the shield."""
    ctrl = RecoveryController.__new__(RecoveryController)
    ctrl.odom_initialized = True
    ctrl.cbf_inner_loop_hz = 10.0
    ctrl.semantic_cache = SemanticObjectCache()
    ctrl.current_x, ctrl.current_y, ctrl.current_theta = 0.0, 0.0, 0.0
    ctrl.latest_raw_ranges = []
    ctrl.latest_scan_angle_min = 0.0
    ctrl.latest_scan_angle_increment = 2.0 * math.pi / 360.0
    ctrl.latest_scan_pose = None
    ctrl.latest_dynamic_tracks = []
    ctrl.waypoint_stack = collections.deque([Waypoint(0.0, 0.0, 0.0)])
    ctrl.latest_cbf_result = None
    ctrl.cbf_shield = DiscreteSoftCBFShield()

    ctrl.latest_scan_pts = _OPEN
    ctrl._apply_cbf_safety_shield(0.2, 0.0, now_sec=100.0)
    ctrl.latest_scan_pts = _PINCH
    v_out, w_out = ctrl._apply_cbf_safety_shield(0.2, 0.0, now_sec=105.0)

    fresh = _filter_once(DiscreteSoftCBFShield(), 0.2, 0.0, _PINCH)
    assert abs(v_out - fresh.v) < 1e-9 and abs(w_out - fresh.w) < 1e-9, (
        f"controller did not expire stale shield history: got ({v_out:.4f}, {w_out:.4f}) "
        f"fresh ({fresh.v:.4f}, {fresh.w:.4f})"
    )
