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
import numpy as np
import pytest
import yaml

from disaster_recovery.cbf_safety_shield import (
    DEFAULT_L_F,
    DEFAULT_L_R,
    DEFAULT_LIDAR_OFFSET_X,
    DEFAULT_R_CIRCLE,
    DEFAULT_R_SAFE_STATIC,
    DEFAULT_W_W,
    DiscreteSoftCBFShield,
    transform_scan_to_base_footprint,
)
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
        # 1) Stateless sweep (update_stats=False) + strict original A-matrix invariance check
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
                v_nom=0.12, w_nom=0.0, scan_pts_sensor=pts_s, update_stats=False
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
            f"Closed-loop y_b={yb}: physical collision (min_d_f={min_d_f:.4f}, min_d_r={min_d_r:.4f} <= {DEFAULT_R_CIRCLE})"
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
    assert int(shield._near_ray_ttl[90]) == 6

    # Tick 2: robot clears slightly so beam 90 recovers to 0.140 m -> h > 0 AND latch releases (TTL == 0)
    scan_14 = np.full(360, 3.5, dtype=np.float64)
    scan_14[90] = 0.140
    r2 = shield.filter(v_nom=0.12, w_nom=0.0, rx=0.0, ry=-0.02, rth=0.0, scan_ranges=scan_14, update_stats=True)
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
        f"[PLANNER OCC & GUARD] occ(0.095)={grid.occ[grid.world_to_grid(0.0,0.095)]:.2f}, "
        f"occ(0.115)={grid.occ[grid.world_to_grid(0.0,0.115)]:.2f}, "
        f"occ(-0.125)={grid.occ[grid.world_to_grid(0.0,-0.125)]:.2f}, "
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
    assert rc["unstuck_window_sec"] <= 5.0, f"Expected shortened unstuck_window_sec <= 5.0, got {rc['unstuck_window_sec']}"
    assert rc["cbf_w_w"] >= 0.10, f"Expected raised cbf_w_w >= 0.10, got {rc['cbf_w_w']}"
    assert rc["angular_speed_max"] <= 0.60, f"Expected conservative angular_speed_max <= 0.60, got {rc['angular_speed_max']}"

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
    # - Rear points at base_scan x_s = -0.135 m (rear_min = 0.135 <= 0.14, base_footprint x_b = -0.167 -> d_r = 0.107 m > 0.098 m)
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
    _filter_once(ref, nan, 0.0, probe_pts, now_sec=105.0, dyn=probe_dyn)
    want = _filter_once(ref, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    shield = DiscreteSoftCBFShield()
    _filter_once(shield, hist_cmd[0], hist_cmd[1], hist_pts, now_sec=100.0, dyn=hist_dyn)
    _filter_once(shield, nan, 0.0, probe_pts, now_sec=105.0, dyn=probe_dyn)
    got = _filter_once(shield, probe_cmd[0], probe_cmd[1], probe_pts, now_sec=105.1, dyn=probe_dyn)

    assert abs(got.v - want.v) < 1e-9 and abs(got.w - want.w) < 1e-9, (
        f"pre-gap memory revived by the fail-safe tick: got=({got.v:.4f}, {got.w:.4f}) "
        f"want=({want.v:.4f}, {want.w:.4f})"
    )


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
