#!/usr/bin/env python3
"""The Step B hot path (#106): the shortcuts of the prediction, the cost map layer and the crossing scheduler give the
same bits as the plain computation they replace, written out here one cell, sample or step at a time."""
import math
from typing import Any, Dict, List, Tuple

import numpy as np
import pytest

import disaster_recovery.crossing_lane_scheduler as cls_mod
import disaster_recovery.local_grid_planner as lgp
from disaster_recovery.crossing_lane_scheduler import CrossingLaneScheduler
from disaster_recovery.dynamic_tracker import (
    DynamicObstacleTracker,
    TrackedObstacle,
    predict_track_centers,
    predict_track_sweep,
    predict_track_trajectory,
)
from disaster_recovery.local_grid_planner import RollingLocalGrid
from disaster_recovery.recovery_types import Waypoint


def _track(r: np.random.Generator, near: Tuple[float, float] = (0.0, 0.0), mu_harm: float = 0.99) -> TrackedObstacle:
    x, y = near[0] + r.normal() * 0.3, near[1] + r.normal() * 0.3
    heading, a = r.uniform(-math.pi, math.pi), r.normal(size=(4, 4)) * 0.05
    trail = tuple((11.0 + 0.1 * i, x + r.normal() * 0.2, y + r.normal() * 0.2) for i in range(int(r.integers(0, 12))))
    return TrackedObstacle(
        track_id=1, x=x, y=y, vx=0.3 * math.cos(heading), vy=0.3 * math.sin(heading), radius=0.21, P_4x4=a @ a.T,
        last_update_stamp=12.0, age=9, hits=9, is_confirmed=True, imm_valid=mu_harm > 0.0,
        pos_history=trail,
        imm_u_hat=(math.cos(heading), math.sin(heading)), imm_p_c=near, imm_amp=r.uniform(0.1, 0.9),
        imm_omega=r.uniform(0.3, 1.8), imm_phi=r.uniform(-3.0, 3.0), imm_t_ref=12.0 - r.uniform(0.0, 1.0),
        imm_mu_harm=mu_harm, imm_mu_cv=1.0 - mu_harm)


@pytest.mark.parametrize("mu_harm", [0.0, 5e-5, 0.3, 0.5, 0.99])
def test_sweep_and_centers_are_the_bits_of_the_full_prediction(mu_harm: float) -> None:
    r = np.random.default_rng(106)
    # u = 0.35 tau: both sides of the switch to the series at u = 1e-4, and the horizons of the cost map
    taus = (-0.2, 0.0, 2.8e-4, 2.9e-4, 0.5, 1.0, 4.5)
    for _ in range(40):
        trk = _track(r, mu_harm=mu_harm)
        for harmonic in (True, False):
            full = predict_track_trajectory(trk, taus, enable_harmonic=harmonic)
            sweep = predict_track_sweep(trk, enable_harmonic=harmonic)
            assert np.array(predict_track_centers(trk, sweep, taus)).tobytes() == full.centers.tobytes()
            for name in ("u_hat", "p_c", "amplitude", "omega", "phi", "sweep_start", "sweep_end", "mu_cv", "mu_harm",
                         "is_harmonic"):
                assert getattr(sweep, name) == getattr(full, name), name


def test_occupied_samples_inside_and_across_the_grid_edge() -> None:
    r = np.random.default_rng(106)
    grid = RollingLocalGrid(size_m=3.0, resolution_m=0.04, inflation_radius_m=0.085)
    grid._recenter(-4.0, 7.0)
    grid.occ[:] = r.random((grid.n, grid.n))
    crossed = 0
    for _ in range(60):
        a = r.uniform(-math.pi, math.pi)
        cx, cy = -4.0 + r.uniform(-1.6, 1.6), 7.0 + r.uniform(-1.6, 1.6)
        rows, cols = np.arange(7) * 0.05, np.arange(-6, 7) * 0.05
        wx = ((cx + rows * math.cos(a))[:, None] - cols * math.sin(a)).ravel()
        wy = ((cy + rows * math.sin(a))[:, None] + cols * math.cos(a)).ravel()
        cells = [grid.world_to_grid(x, y) for x, y in zip(wx.tolist(), wy.tolist())]
        want = [k for k, (i, j) in enumerate(cells) if grid.in_bounds(i, j) and grid.occ[i, j] >= 0.45]
        got = CrossingLaneScheduler._occupied_samples(wx, wy, len(cols), grid, grid.occ, 0.45)
        assert got.tolist() == want
        crossed += len({grid.in_bounds(i, j) for i, j in cells}) == 2
    assert crossed >= 5  # rectangles that lie partly outside the grid


def _dynamic_layer_cell_by_cell(grid: RollingLocalGrid, trk: TrackedObstacle, clear_bypass: bool) -> np.ndarray:
    """Halos and axial band of one track over an empty map: a cell takes a penalty only inside the disc or band."""
    f32 = np.float32
    soft = np.zeros((grid.n, grid.n), dtype=f32)
    pred = predict_track_trajectory(trk, (0.5, 1.0))
    outer, band = f32(trk.radius + 0.25), f32(trk.radius + 0.34)
    (ax, ay), (bx, by) = pred.sweep_start, pred.sweep_end
    length = math.hypot(bx - ax, by - ay)
    ux, uy = f32((bx - ax) / length), f32((by - ay) / length)
    for i in range(grid.n):
        gx = (f32(grid.origin_ix + i) + f32(0.5)) * f32(grid.res)
        for j in range(grid.n):
            gy = (f32(grid.origin_iy + j) + f32(0.5)) * f32(grid.res)
            pens = [f32(0.0)]
            for (px, py), w in zip(pred.centers.tolist(), (3.0, 2.0)):
                d2 = (gx - f32(px)) * (gx - f32(px)) + (gy - f32(py)) * (gy - f32(py))
                if d2 <= outer * outer:
                    pens.append(f32(w) * (f32(1.0) - np.sqrt(d2) / outer))
            dx, dy = gx - f32(ax), gy - f32(ay)
            along = dx * ux + dy * uy
            d_long = np.maximum(f32(0.0), np.maximum(-along, along - f32(length)))
            d_perp = abs(-dx * uy + dy * ux)
            d2 = d_long * d_long + d_perp * d_perp
            if d2 <= band * band:
                ramp = f32(1.0) - np.sqrt(d2) / band
                if not clear_bypass:
                    pens.append(f32(1.8) * ramp)
                elif d_long <= f32(0.04):
                    pens.append(f32(3.8) * (f32(1.0) - (d_perp / band) * (d_perp / band)))
                else:
                    pens.append(f32(1.5) * ramp)
            soft[i, j] = np.max(pens)
    return soft


@pytest.mark.parametrize("clear_bypass", [True, False])
def test_unmasked_halo_and_band_are_the_bits_of_the_masked_ones(clear_bypass: bool) -> None:
    r = np.random.default_rng(106)
    for _ in range(4):
        grid = RollingLocalGrid(size_m=4.0, resolution_m=0.05, inflation_radius_m=0.085)
        grid._recenter(2.0, -3.0)
        trk = _track(r, near=(2.0, -3.0))
        ux, uy = trk.imm_u_hat
        wps = [Waypoint(2.0 + s * ux, -3.0 + s * uy, 0.0) for s in (1.0, -1.0)]
        hard = np.zeros((grid.n, grid.n), dtype=bool)
        if not clear_bypass:
            hard[:] = True  # no free lane beside the band
        soft = np.zeros((grid.n, grid.n), dtype=np.float32)
        core, applied = grid._cm_dynamic_obstacles(1.0, -3.0, [trk], None, wps, hard, soft, False, None)
        assert applied is clear_bypass and (core is not None) is clear_bypass
        assert soft.tobytes() == _dynamic_layer_cell_by_cell(grid, trk, clear_bypass).tobytes()


def _lane_by_lane(
    s: CrossingLaneScheduler, trk: TrackedObstacle, y_l: float, x_r: float, y_r: float, geo: Dict[str, Any], v: float,
    t_base: float
) -> Tuple[List[float], List[float], float, float]:
    """(margin and distance per launch step, margin and distance of leaving now), one rollout step at a time."""
    approaching = x_r < geo["x_hold"] - 0.08
    x0 = geo["x_hold"] if approaching else min(x_r, geo["x_hold"] + 0.12)
    n = s.rollout_steps + 1
    now = predict_track_trajectory(trk, s._s_grid)
    later = predict_track_trajectory(trk, t_base + s._taus_full)

    def local(c: List[float]) -> Tuple[float, float]:
        dx, dy = c[0] - geo["pc"][0], c[1] - geo["pc"][1]
        return dx * geo["e_fwd"][0] + dy * geo["e_fwd"][1], dx * geo["e_lat"][0] + dy * geo["e_lat"][1]

    req = [(geo["r_obs"] + s.clearance_extra_m) + float(sig) for sig in now.sigmas]
    tau = s._s_grid.tolist()

    def worst(obstacle: List[List[float]], speed: float, lateral: Any) -> Tuple[float, float]:
        margin, raw = math.inf, math.inf
        for k in range(n):
            x_rob = x0 + speed * tau[k]
            if k > 0 and not x_rob <= geo["x_exit"] + 0.15:
                continue
            ox, oy = local(obstacle[k])
            d = math.sqrt((x_rob - ox) * (x_rob - ox) + (lateral(k) - oy) * (lateral(k) - oy))
            margin, raw = min(margin, d - req[k]), min(raw, d)
        return margin, raw

    pairs = [worst(later.centers[j:j + n].tolist(), v, lambda k: y_l) for j in range(s.launch_search_steps + 1)]
    rem = y_l - y_r
    if approaching or abs(rem) <= 0.08:
        m_now, d_now = worst(now.centers.tolist(), v, lambda k: y_l)
    else:
        slow = v * max(0.70, math.cos(math.atan2(min(abs(rem), 0.30), 0.45)))
        m_now, d_now = worst(now.centers.tolist(), slow,
                             lambda k: y_r + math.copysign(1.0, rem) * min(abs(rem), (0.45 * v) * tau[k]))
    return [p[0] for p in pairs], [p[1] for p in pairs], m_now, d_now


@pytest.mark.parametrize("x_r", [-1.6, -0.55, -0.2, 0.3])  # approaching, at the hold point, inside, about to leave
def test_lane_evaluation_is_the_bits_of_the_step_by_step_one(x_r: float) -> None:
    r = np.random.default_rng(106)
    s = CrossingLaneScheduler()
    for _ in range(3):
        trk, a = _track(r), r.uniform(-math.pi, math.pi)
        geo: Dict[str, Any] = {
            "pc": (0.1, -0.2), "e_fwd": (math.cos(a), math.sin(a)), "e_lat": (-math.sin(a), math.cos(a)),
            "x_hold": -0.59, "x_exit": 0.43, "r_obs": 0.21}
        lanes, y_r, v = (-0.3, 0.33), 0.05, 0.2
        evals, _ = s._evaluate_lanes_2d(lanes, trk, None, x_r=x_r, y_r=y_r, v_dash=v, **geo)
        t_base = min(math.hypot(-0.59 - x_r, y - y_r) for y in lanes) / v if x_r < -0.67 else 0.0
        for y_l, got in zip(lanes, evals):
            margins, raws, m_now, d_now = _lane_by_lane(s, trk, y_l, x_r, y_r, geo, v, t_base)
            first = max(0, math.ceil((math.hypot(-0.59 - x_r, y_l - y_r) / v - t_base) / 0.15)) if x_r < -0.67 else 0
            safe = [j for j in range(first, len(margins)) if margins[j] >= 0.0]
            assert (got["margin_now"], got["raw_now"], got["best_raw"]) == (m_now, d_now, max(raws))
            assert got["best_margin"] == (margins[safe[0]] if safe else max(margins[first:]))
            assert got["t_launch"] == (t_base + safe[0] * 0.15 if safe else math.inf)


def test_one_rollout_per_scheduler_tick_and_none_per_cost_map(monkeypatch: pytest.MonkeyPatch) -> None:
    """The latency fix is that the sweep and the halo centres need no covariance rollout. Counted, not timed."""
    calls: List[int] = []

    def counting(track: TrackedObstacle, taus: Any, **kw: Any) -> Any:
        calls.append(len(taus))
        return predict_track_trajectory(track, taus, **kw)

    monkeypatch.setattr("disaster_recovery.dynamic_tracker.predict_track_trajectory", counting)
    monkeypatch.setattr(cls_mod, "predict_track_trajectory", counting)
    assert not hasattr(lgp, "predict_track_trajectory")
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085)
    grid._recenter(0.5, 0.0)
    for k in range(20):
        for side in (-1, 1):
            grid.occ[grid.world_to_grid(1.5, side * (0.56 + 0.04 * k))] = 1.0
    trk = TrackedObstacle(
        track_id=7, x=1.5, y=0.0, vx=0.0, vy=0.36, radius=0.21, P_4x4=np.eye(4) * 0.002, last_update_stamp=5.0, age=30,
        hits=30, is_confirmed=True, imm_valid=True, imm_u_hat=(0.0, 1.0), imm_p_c=(1.5, 0.0), imm_amp=0.38,
        imm_omega=0.95, imm_t_ref=5.0, imm_mu_cv=0.01, imm_mu_harm=0.99)
    path = [(0.2, 0.0), (1.0, 0.0), (1.5, 0.0), (2.2, 0.0)]
    for tracker in (DynamicObstacleTracker(), None):
        decision = CrossingLaneScheduler().step(0.2, 0.0, 0.0, 0.2, 0.65, 5.0, [trk], path_world=path, local_grid=grid,
                                                dynamic_tracker=tracker)
        assert decision.mode == "APPROACH_ALIGN"
        assert len(calls) == 1, calls
        calls.clear()
    wps = [Waypoint(2.4, 0.0, 0.0), Waypoint(1.2, 0.0, 0.0)]
    grid.build_cost_maps(0.2, 0.0, dynamic_obstacles=[trk], waypoint_list=wps)
    assert not calls
