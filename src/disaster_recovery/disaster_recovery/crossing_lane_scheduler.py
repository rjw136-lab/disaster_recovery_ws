"""Spatio-temporal (lane, launch time) scheduler for crossing the sweep of a confirmed dynamic track."""
import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple, cast

import numpy as np

from disaster_recovery.dynamic_tracker import predict_track_sweep, predict_track_trajectory
from disaster_recovery.recovery_math import normalize_angle


@dataclass
class CrossingDecision:
    """Output of CrossingLaneScheduler for a single control tick."""

    active: bool
    mode: str  # "INACTIVE", "APPROACH_ALIGN", "HOLD", "DASH", "DASH_FALLBACK"
    v_ref: float = 0.0
    w_ref: float = 0.0
    target_xy: Optional[Tuple[float, float]] = None
    track_id: Optional[int] = None
    lane_offset_m: float = 0.0
    lane_candidates: Tuple[float, ...] = ()
    t_launch_sec: float = float("inf")
    min_clearance_m: float = 0.0
    refresh_watchdog: bool = False


class CrossingLaneScheduler:
    """
    Lightweight 2D (y_lane, t_launch) spatio-temporal crossing scheduler.

    Activates ONLY when the local planned path crosses a confirmed dynamic track's
    predicted sweep segment (`|d_path . u_hat| <= 0.55`). Purely sensor/grid/tracker
    driven (zero hardcoded world coordinates, gate dimensions, or scenario names):
      1. Measures static left/right wall clearances from local occupancy grids/LiDAR
         to derive two lateral lane candidates satisfying wall clearance >= 0.17 m.
      2. Rolls out IMM predictions over 30 steps at 0.15 s (4.5 s horizon) for both
         lateral lanes simultaneously to pick the earliest safe (y_lane, t_launch)
         satisfying center distance >= r_obs + 0.16 + sigma(tau).
      3. Executes Approach Pre-Alignment -> Hold (v_ref=0, aligned heading, no reverse
         rotation) -> uninterrupted Dash (v_ref=v_max), with a >= 1-period deadlock
         timeout fallback launching at the widest-clearance phase under CBF-QP.
    """

    def __init__(
        self,
        cross_align_max: float = 0.55,
        cross_align_hold_max: float = 0.80,
        cross_macro_align_max: float = 0.60,
        max_pinch_opening_width_m: float = 1.85,
        rollout_dt: float = 0.15,
        rollout_steps: int = 30,
        min_wall_clearance_m: float = 0.17,
        lane_wall_margin_m: float = 0.18,
        clearance_extra_m: float = 0.16,
        hold_standoff_m: float = 0.38,
        exit_clearance_m: float = 0.22,
        max_init_sigma_m: float = 0.22,
        max_approach_dist_m: float = 2.00,
        lane_switch_hysteresis_s: float = 0.60,
        dash_max_duration_s: float = 8.0,
        dash_coast_grace_s: float = 1.0,
        hold_coast_grace_s: float = 1.0,
        lateral_align_tol_m: float = 0.16,
        lateral_shift_max_s: float = 5.0,
        zone_hold_radius_m: float = 0.85,
        zone_hold_decay_gap_s: float = 6.0,
        max_zone_hold_s: float = 14.0,
        zone_cooldown_s: float = 4.0,
    ) -> None:
        self.cross_align_max = float(cross_align_max)
        self.cross_align_hold_max = max(float(cross_align_hold_max), self.cross_align_max)
        self.cross_macro_align_max = float(cross_macro_align_max)
        self.max_pinch_opening_width_m = float(max_pinch_opening_width_m)
        self.rollout_dt = float(rollout_dt)
        self.rollout_steps = int(rollout_steps)
        self.launch_search_steps = max(self.rollout_steps, int(round(6.75 / max(1e-3, self.rollout_dt))))
        self.min_wall_clearance_m = float(min_wall_clearance_m)
        self.lane_wall_margin_m = max(float(lane_wall_margin_m), self.min_wall_clearance_m)
        self.clearance_extra_m = float(clearance_extra_m)
        self.hold_standoff_m = float(hold_standoff_m)
        self.exit_clearance_m = float(exit_clearance_m)
        self.max_init_sigma_m = float(max_init_sigma_m)
        self.max_approach_dist_m = float(max_approach_dist_m)
        self.lane_switch_hysteresis_s = float(lane_switch_hysteresis_s)
        self.dash_max_duration_s = float(dash_max_duration_s)
        self.dash_coast_grace_s = float(dash_coast_grace_s)
        self.hold_coast_grace_s = float(hold_coast_grace_s)
        self.lateral_align_tol_m = float(lateral_align_tol_m)
        self.lateral_shift_max_s = float(lateral_shift_max_s)
        self.zone_hold_radius_m = float(zone_hold_radius_m)
        self.zone_hold_decay_gap_s = float(zone_hold_decay_gap_s)
        self.max_zone_hold_s = float(max_zone_hold_s)
        self.zone_cooldown_s = float(zone_cooldown_s)

        k_cross = self.rollout_steps + 1
        k_launch = self.launch_search_steps + 1
        self._taus_full = (
            np.arange(0, self.launch_search_steps + self.rollout_steps + 1, dtype=np.float64) * self.rollout_dt
        )
        self._s_grid = self._taus_full[:k_cross]
        # (rollout step, launch step) -> prediction index
        self._win_idx = (
            np.arange(k_cross, dtype=np.int64)[:, None]
            + np.arange(k_launch, dtype=np.int64)[None, :]
        )

        self._mode: str = "INACTIVE"
        self._track_id: Optional[int] = None
        self._latched_lane_y: Optional[float] = None
        self._hold_start_time: Optional[float] = None
        self._dash_start_time: Optional[float] = None
        self._align_shift_start: Optional[float] = None
        self._latched_frame: Optional[
            Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], float, float, float, float]
        ] = None
        self._latched_is_pinch: bool = False
        self._zone_hold_anchor: Optional[Tuple[float, float]] = None
        self._zone_hold_accum_s: float = 0.0
        self._zone_hold_last_t: Optional[float] = None
        self._zone_cooldown_until: float = -1e9
        self.last_decision: CrossingDecision = CrossingDecision(active=False, mode="INACTIVE")

    @property
    def active(self) -> bool:
        return self._mode != "INACTIVE"

    @property
    def is_dashing(self) -> bool:
        return self._mode in ("DASH", "DASH_FALLBACK")

    def _clear_latch(self) -> None:
        """Clear active track latch without wiping cumulative spatial-zone HOLD budget."""
        self._mode = "INACTIVE"
        self._track_id = None
        self._latched_lane_y = None
        self._hold_start_time = None
        self._dash_start_time = None
        self._align_shift_start = None
        self._latched_frame = None
        self._latched_is_pinch = False
        self.last_decision = CrossingDecision(active=False, mode="INACTIVE")

    def reset(self, clear_zone_budget: bool = True) -> None:
        self._clear_latch()
        if clear_zone_budget:
            self._zone_hold_anchor = None
            self._zone_hold_accum_s = 0.0
            self._zone_hold_last_t = None
            self._zone_cooldown_until = -1e9

    def _sync_zone_hold_budget(
        self, rx: float, ry: float, now_sec: float, accumulate: bool
    ) -> float:
        """
        Track cumulative HOLD time spent within `zone_hold_radius_m` of an anchor spot
        across track ID flicker, coast resets, or `pc` jumps so HOLD/refresh_watchdog
        cannot starve indefinitely.
        """
        if self._zone_hold_anchor is not None:
            dist_z = math.hypot(rx - self._zone_hold_anchor[0], ry - self._zone_hold_anchor[1])
            gap_z = (
                (float(now_sec) - float(self._zone_hold_last_t))
                if self._zone_hold_last_t is not None
                else 0.0
            )
            if dist_z >= self.zone_hold_radius_m or gap_z > self.zone_hold_decay_gap_s:
                self._zone_hold_anchor = None
                self._zone_hold_accum_s = 0.0
                self._zone_hold_last_t = None

        if accumulate:
            if self._zone_hold_anchor is None:
                self._zone_hold_anchor = (float(rx), float(ry))
                self._zone_hold_accum_s = 0.0
                self._zone_hold_last_t = float(now_sec)
            else:
                dt_z = (
                    max(0.0, min(0.5, float(now_sec) - float(self._zone_hold_last_t)))
                    if self._zone_hold_last_t is not None
                    else 0.0
                )
                self._zone_hold_accum_s += dt_z
                self._zone_hold_last_t = float(now_sec)
        return self._zone_hold_accum_s

    def sync_icp_correction(
        self,
        old_corr: Tuple[float, float, float],
        new_corr: Tuple[float, float, float],
    ) -> None:
        """Transform latched dash frame under SE(2) ICP correction delta_T = T_new * T_old^-1."""
        if self._latched_frame is None:
            return
        ox, oy, oth = float(old_corr[0]), float(old_corr[1]), float(old_corr[2])
        nx, ny, nth = float(new_corr[0]), float(new_corr[1]), float(new_corr[2])
        d_th = normalize_angle(nth - oth)
        c_d = math.cos(d_th)
        s_d = math.sin(d_th)
        d_tx = nx - (c_d * ox - s_d * oy)
        d_ty = ny - (s_d * ox + c_d * oy)
        pc, ef, el, r_obs, x_exit, y_star, t_seen = self._latched_frame
        new_pc = (d_tx + c_d * pc[0] - s_d * pc[1], d_ty + s_d * pc[0] + c_d * pc[1])
        new_ef = (c_d * ef[0] - s_d * ef[1], s_d * ef[0] + c_d * ef[1])
        new_el = (c_d * el[0] - s_d * el[1], s_d * el[0] + c_d * el[1])
        self._latched_frame = (new_pc, new_ef, new_el, r_obs, x_exit, y_star, t_seen)

    @staticmethod
    def _build_path_polyline(
        rx: float,
        ry: float,
        path_world: Optional[Sequence[Tuple[float, float]]],
        waypoint_stack: Optional[Sequence[Any]],
        subgoal_xy: Optional[Tuple[float, float]],
    ) -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        if path_world and len(path_world) >= 2:
            n_p = len(path_world)
            step = max(1, n_p // 36)
            pts = [(float(path_world[i][0]), float(path_world[i][1])) for i in range(0, n_p, step)]
            last_pt = (float(path_world[-1][0]), float(path_world[-1][1]))
            if pts[-1] != last_pt:
                pts.append(last_pt)
            return pts
        pts.append((float(rx), float(ry)))
        if subgoal_xy is not None:
            pts.append((float(subgoal_xy[0]), float(subgoal_xy[1])))
        if waypoint_stack:
            wp_list = list(waypoint_stack)
            for wp in reversed(wp_list[-8:]):
                pts.append((float(wp.x), float(wp.y)))
        return pts

    def _detect_path_crossing(
        self,
        pts_path: Sequence[Tuple[float, float]],
        rx: float,
        ry: float,
        rth: float,
        pc: Tuple[float, float],
        u_hat: Tuple[float, float],
        amp: float,
        r_obs: float,
        align_max: Optional[float] = None,
        macro_align_max: Optional[float] = None,
        waypoint_stack: Optional[Sequence[Any]] = None,
    ) -> Optional[Tuple[Tuple[float, float], Tuple[float, float], float, float]]:
        """
        Return (e_fwd, e_lat, x_r, y_r) if `pts_path` transversely crosses the obstacle sweep
        segment (`|d_path . u_hat| <= align_max` and macro/downstream route is not parallel
        to `u_hat`), else None.
        """
        if len(pts_path) < 2:
            return None
        pcx, pcy = pc
        ux, uy = u_hat
        # Normal to sweep axis
        nx0, ny0 = -uy, ux

        arr = np.asarray(pts_path, dtype=np.float64)
        dx = arr[:, 0] - pcx
        dy = arr[:, 1] - pcy
        d_line = dx * nx0 + dy * ny0
        s_line = dx * ux + dy * uy
        sweep_reach = max(amp, 0.15) + r_obs + 0.30

        cross_idx: Optional[int] = None
        for i in range(len(pts_path) - 1):
            d0, d1 = float(d_line[i]), float(d_line[i + 1])
            if (d0 <= 0.0 <= d1) or (d1 <= 0.0 <= d0):
                denom = abs(d0 - d1)
                frac = abs(d0) / denom if denom > 1e-9 else 0.5
                s_c = float(s_line[i] + frac * (s_line[i + 1] - s_line[i]))
                if abs(s_c) <= sweep_reach:
                    cross_idx = i
                    break

        if cross_idx is None:
            # Check if path passes very close to sweep segment (e.g. inside crossing zone or clipped at grid edge)
            abs_d = np.abs(d_line)
            min_i = int(np.argmin(abs_d))
            if float(abs_d[min_i]) <= (r_obs + 0.35) and abs(float(s_line[min_i])) <= sweep_reach:
                cross_idx = min_i
            else:
                return None

        # Compute local path direction averaged over +/-0.35 m around crossing index
        i_lo = max(0, cross_idx - 2)
        i_hi = min(len(pts_path) - 1, cross_idx + 2)
        if i_lo == i_hi:
            i_lo = max(0, cross_idx - 1)
            i_hi = min(len(pts_path) - 1, cross_idx + 1)
        dpx = float(arr[i_hi, 0] - arr[i_lo, 0])
        dpy = float(arr[i_hi, 1] - arr[i_lo, 1])
        dn = math.hypot(dpx, dpy)
        if dn < 1e-4:
            dpx = float(arr[-1, 0] - arr[0, 0])
            dpy = float(arr[-1, 1] - arr[0, 1])
            dn = math.hypot(dpx, dpy)
        if dn < 1e-4:
            dpx, dpy = math.cos(rth), math.sin(rth)
        else:
            dpx /= dn
            dpy /= dn

        align_lim = self.cross_align_max if align_max is None else float(align_max)
        if abs(dpx * ux + dpy * uy) > align_lim:
            return None

        # Check macro path start->end direction against obstacle principal axis u_hat
        # to block axial corridors where local A* detour jogs briefly bend perpendicular to u_hat.
        mpx = float(arr[-1, 0] - arr[0, 0])
        mpy = float(arr[-1, 1] - arr[0, 1])
        mn = math.hypot(mpx, mpy)
        macro_lim = self.cross_macro_align_max if macro_align_max is None else float(macro_align_max)
        if mn >= 0.45:
            if abs((mpx / mn) * ux + (mpy / mn) * uy) > macro_lim:
                return None

        # Build right-handed crossing frame: e_fwd perpendicular to u_hat aligned with travel
        if (nx0 * dpx + ny0 * dpy) >= 0.0:
            efx, efy = nx0, ny0
        else:
            efx, efy = -nx0, -ny0
        elx, ely = -efy, efx  # 90 deg left of e_fwd (collinear with +/- u_hat)

        x_r = (rx - pcx) * efx + (ry - pcy) * efy
        y_r = (rx - pcx) * elx + (ry - pcy) * ely
        x_exit = r_obs + self.exit_clearance_m
        if x_r < -self.max_approach_dist_m or x_r > x_exit:
            return None
        if abs(y_r) > max(amp, 0.25) + r_obs + 0.90:
            return None

        # Downstream backtrack route check: reject L-corner turns where upcoming waypoints
        # run parallel to u_hat instead of genuinely crossing past pc along e_fwd.
        if waypoint_stack:
            cx_p = float(arr[cross_idx, 0])
            cy_p = float(arr[cross_idx, 1])
            p_down = None
            best_far = None
            best_far_d = 0.0
            for wp in reversed(waypoint_stack):
                wx_i = float(wp.x)
                wy_i = float(wp.y)
                x_wp_f = (wx_i - pcx) * efx + (wy_i - pcy) * efy
                if x_wp_f < -0.15:
                    continue
                d_from_c = math.hypot(wx_i - cx_p, wy_i - cy_p)
                if d_from_c > best_far_d:
                    best_far_d = d_from_c
                    best_far = (wx_i, wy_i)
                if d_from_c >= 1.50:
                    p_down = (wx_i, wy_i)
                    break
            if p_down is None and best_far is not None and best_far_d >= 0.80:
                p_down = best_far
            if p_down is not None:
                ddx = p_down[0] - cx_p
                ddy = p_down[1] - cy_p
                ddn = math.hypot(ddx, ddy)
                if ddn >= 0.60:
                    down_align = abs((ddx / ddn) * ux + (ddy / ddn) * uy)
                    x_down_f = (p_down[0] - pcx) * efx + (p_down[1] - pcy) * efy
                    if down_align > 0.65 and x_down_f < (x_exit + 0.45):
                        return None

        return (efx, efy), (elx, ely), float(x_r), float(y_r)

    @staticmethod
    def _occupied_samples(
        wx: np.ndarray, wy: np.ndarray, row_len: int, grid: Any, occ: np.ndarray, level: float
    ) -> np.ndarray:
        """Indices of the samples of a (rotated) rectangle lying in a cell of `grid` with `occ` at or above `level`.

        wx and wy hold the rectangle row by row, `row_len` samples each.
        """
        n = int(grid.n)
        ix = np.floor(wx / float(grid.res)) - int(grid.origin_ix)
        iy = np.floor(wy / float(grid.res)) - int(grid.origin_iy)
        # Coordinates change monotonically along rows and columns, so the corners bound them all
        corners = [(ix.item(k), iy.item(k)) for k in (0, row_len - 1, -row_len, -1)]
        if all(0 <= cx < n and 0 <= cy < n for cx, cy in corners):
            return cast(np.ndarray, (occ.take((ix * n + iy).astype(np.intp)) >= level).nonzero()[0])
        inside = ((ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)).nonzero()[0]
        cells = (ix[inside] * n + iy[inside]).astype(np.intp)
        return cast(np.ndarray, inside[occ.take(cells) >= level])

    @staticmethod
    def _on_dynamic_trail(px: np.ndarray, py: np.ndarray, confirmed_tracks: Sequence[Any]) -> np.ndarray:
        """Which points lie on the footprint of a track or on the discs sampled along its observed trail."""
        on_trail = np.zeros(px.shape, dtype=bool)
        for trk in confirmed_tracks:
            r_base = max(0.10, float(getattr(trk, "radius", 0.15)))
            discs = [(float(getattr(trk, "x", 0.0)), float(getattr(trk, "y", 0.0)), (r_base + 0.04) * (r_base + 0.04))]
            hist = getattr(trk, "pos_history", ())
            for hi in range(0, len(hist), max(1, len(hist) // 8)):
                discs.append((float(hist[hi][1]), float(hist[hi][2]), (r_base + 0.025) ** 2))
            for cx, cy, r2 in discs:
                dx, dy = px - cx, py - cy
                on_trail |= (dx * dx + dy * dy) <= r2
        return on_trail

    def _measure_lateral_lanes(
        self,
        pc: Tuple[float, float],
        e_fwd: Tuple[float, float],
        e_lat: Tuple[float, float],
        x_hold: float,
        amp: float,
        r_obs: float,
        confirmed_tracks: Sequence[Any],
        local_grid: Optional[Any],
        dynamic_tracker: Optional[Any],
        scan_pts: Optional[np.ndarray],
        rx: float,
        ry: float,
        rth: float,
        return_opening: bool = False,
    ) -> Any:
        """
        Directly measure static left/right gate pillar clearances from local occupancy
        grids / LiDAR (excluding dynamic obstacle disks) to produce up to 2 lateral
        lane offsets satisfying wall clearance >= min_wall_clearance_m (0.17 m).
        When `return_opening=True`, returns `(lane_candidates, (y_wall_lo, y_wall_hi, hit_wall_lo, hit_wall_hi))`.
        """
        pcx, pcy = pc
        efx, efy = e_fwd
        elx, ely = e_lat

        y_search = max(1.50, amp + r_obs + 0.65)
        dy_step = 0.04
        n_half = int(round(y_search / dy_step))
        y_vals = np.arange(-n_half, n_half + 1, dtype=np.float64) * dy_step
        x_lo_tube = min(x_hold - 0.12, -0.32)
        x_hi_tube = max(0.24, r_obs + 0.06)
        x_vals = np.arange(x_lo_tube, x_hi_tube + 1e-6, 0.04, dtype=np.float64)

        # Tube samples in world coordinates, one row of len(y_vals) samples per x: only the column of a blocked
        # sample matters below
        wx = ((pcx + x_vals * efx)[:, None] + y_vals * elx).ravel()
        wy = ((pcy + x_vals * efy)[:, None] + y_vals * ely).ravel()
        blocked_y = np.zeros(len(y_vals), dtype=bool)

        # Source 1: DynamicObstacleTracker static_occ (already dynamic-masked)
        if dynamic_tracker is not None and getattr(dynamic_tracker, "grid_initialized", False):
            hits = self._occupied_samples(wx, wy, len(y_vals), dynamic_tracker, dynamic_tracker.static_occ, 0.50)
            blocked_y[hits % len(y_vals)] = True

        # Source 2: Local occupancy grid, except samples on a confirmed dynamic obstacle's footprint or observed trail
        # (moving cylinders decay slowly in local_grid.occ; masking observed physical obstacle footprints prevents
        # moving trails from posing as fake static gate walls while never erasing real static pillars)
        if local_grid is not None and getattr(local_grid, "initialized", False):
            hits = self._occupied_samples(wx, wy, len(y_vals), local_grid, local_grid.occ, 0.45)
            if hits.size:
                hits = hits[~self._on_dynamic_trail(wx[hits], wy[hits], confirmed_tracks)]
                blocked_y[hits % len(y_vals)] = True

        # Source 3: Current LiDAR scan points in crossing tube (excluding instantaneous dynamic disks)
        if scan_pts is not None and len(scan_pts) > 0:
            pts = np.asarray(scan_pts, dtype=np.float64)
            c_r, s_r = math.cos(rth), math.sin(rth)
            swx = rx + pts[:, 0] * c_r - pts[:, 1] * s_r
            swy = ry + pts[:, 0] * s_r + pts[:, 1] * c_r
            s_dyn = np.zeros(len(swx), dtype=bool)
            for trk in confirmed_tracks:
                tx = float(getattr(trk, "x", 0.0))
                ty = float(getattr(trk, "y", 0.0))
                trad = max(0.10, float(getattr(trk, "radius", 0.15))) + 0.06
                s_dyn |= ((swx - tx) ** 2 + (swy - ty) ** 2) <= (trad * trad)
            keep = ~s_dyn
            if np.any(keep):
                dx_s = swx[keep] - pcx
                dy_s = swy[keep] - pcy
                gx_s = dx_s * efx + dy_s * efy
                gy_s = dx_s * elx + dy_s * ely
                in_tube = (gx_s >= x_lo_tube) & (gx_s <= x_hi_tube) & (np.abs(gy_s) <= y_search)
                if np.any(in_tube):
                    y_bins = np.rint((gy_s[in_tube] + n_half * dy_step) / dy_step).astype(np.int32)
                    y_bins = np.clip(y_bins, 0, len(y_vals) - 1)
                    blocked_y[y_bins] = True

        blocked = blocked_y.tolist()
        seed_idx = n_half  # y == 0.0
        if blocked[seed_idx]:
            free_idxs = np.flatnonzero(~blocked_y)
            if len(free_idxs) == 0:
                return ((0.0,), (0.0, 0.0, False, False)) if return_opening else (0.0,)
            near_i = int(free_idxs[np.argmin(np.abs(free_idxs - seed_idx))])
            if abs(float(y_vals[near_i])) > max(amp, 0.25) + 0.40:
                return ((0.0,), (0.0, 0.0, False, False)) if return_opening else (0.0,)
            seed_idx = near_i

        i_lo = seed_idx
        while i_lo > 0 and not blocked[i_lo - 1]:
            i_lo -= 1
        i_hi = seed_idx
        while i_hi < (len(y_vals) - 1) and not blocked[i_hi + 1]:
            i_hi += 1

        # Wall face sits between the outermost free sample and first blocked sample
        hit_wall_lo = bool(i_lo > 0)
        hit_wall_hi = bool(i_hi < (len(y_vals) - 1))
        y_wall_lo = float(y_vals[i_lo - 1] + 0.5 * dy_step) if hit_wall_lo else float(y_vals[0])
        y_wall_hi = float(y_vals[i_hi + 1] - 0.5 * dy_step) if hit_wall_hi else float(y_vals[-1])
        opening_info = (y_wall_lo, y_wall_hi, hit_wall_lo, hit_wall_hi)

        y_min_safe = y_wall_lo + self.lane_wall_margin_m
        y_max_safe = y_wall_hi - self.lane_wall_margin_m
        if y_min_safe > y_max_safe:
            y_min_safe = y_wall_lo + self.min_wall_clearance_m
            y_max_safe = y_wall_hi - self.min_wall_clearance_m
            if y_min_safe > y_max_safe:
                cands: Tuple[float, ...] = (0.5 * (y_wall_lo + y_wall_hi),)
                return (cands, opening_info) if return_opening else cands

        y_des_span = max(0.32, amp + r_obs + 0.22)
        y_right = max(y_min_safe, -y_des_span)
        y_left = min(y_max_safe, y_des_span)
        if y_right > y_left:
            cands = (0.5 * (y_min_safe + y_max_safe),)
            return (cands, opening_info) if return_opening else cands
        if (y_left - y_right) < 0.08:
            cands = (0.5 * (y_right + y_left),)
            return (cands, opening_info) if return_opening else cands
        cands = (float(y_right), float(y_left))
        return (cands, opening_info) if return_opening else cands

    def _evaluate_lanes_2d(
        self,
        lane_candidates: Sequence[float],
        trk: Any,
        dynamic_tracker: Optional[Any],
        pc: Tuple[float, float],
        e_fwd: Tuple[float, float],
        e_lat: Tuple[float, float],
        x_r: float,
        y_r: float,
        x_hold: float,
        x_exit: float,
        r_obs: float,
        v_dash: float,
    ) -> Tuple[List[Dict[str, float]], np.ndarray]:
        """
        Evaluate 2D (y_lane, t_launch) over 30 steps at 0.15 s (4.5 s crossing rollout)
        for each lateral lane candidate simultaneously, accounting for 2D approach time.
        Returns (lane_eval_dicts, sigmas_cross_31).
        """
        pcx, pcy = pc
        efx, efy = e_fwd
        elx, ely = e_lat

        k_steps = self.rollout_steps + 1
        v_use = max(0.08, float(v_dash))
        approaching = x_r < (x_hold - 0.08)
        x_launch_start = x_hold if approaching else min(x_r, x_hold + 0.12)

        # Compute base arrival offset so the 4.5 s launch-search window starts at arrival
        if approaching:
            min_dist_hold = min(
                math.hypot(x_hold - x_r, float(yl) - y_r) for yl in lane_candidates
            )
            t_base = min(6.0, max(0.0, min_dist_hold / v_use))
        else:
            t_base = 0.0

        # Single vectorized IMM rollout covering both immediate [0..4.5] and arrival search window
        if t_base <= 1e-6:
            pred_comb = (
                dynamic_tracker.predict_trajectory(trk, self._taus_full)
                if dynamic_tracker is not None and hasattr(dynamic_tracker, "predict_trajectory")
                else predict_track_trajectory(trk, cast(Sequence[float], self._taus_full))
            )
            sig_cross = pred_comb.sigmas[:k_steps]
            centers_now = pred_comb.centers[:k_steps]
            centers_search = pred_comb.centers
        else:
            taus_comb = np.empty(k_steps + len(self._taus_full), dtype=np.float64)
            taus_comb[:k_steps] = self._s_grid
            taus_comb[k_steps:] = t_base + self._taus_full
            pred_comb = (
                dynamic_tracker.predict_trajectory(trk, taus_comb)
                if dynamic_tracker is not None and hasattr(dynamic_tracker, "predict_trajectory")
                else predict_track_trajectory(trk, cast(Sequence[float], taus_comb))
            )
            sig_cross = pred_comb.sigmas[:k_steps]
            centers_now = pred_comb.centers[:k_steps]
            centers_search = pred_comb.centers[k_steps:]

        req_dist = (r_obs + self.clearance_extra_m) + sig_cross
        dx_s = centers_search[:, 0] - pcx
        dy_s = centers_search[:, 1] - pcy
        ox_g = dx_s * efx + dy_s * efy
        oy_g = dx_s * elx + dy_s * ely

        dx_n = centers_now[:, 0] - pcx
        dy_n = centers_now[:, 1] - pcy
        ox_now = dx_n * efx + dy_n * efy
        oy_now = dx_n * elx + dy_n * ely

        # The robot never moves back during a launch, so the steps before x_exit are the first n_act ones
        x_rob_s = x_launch_start + v_use * self._s_grid
        n_act = max(1, int(np.count_nonzero(x_rob_s <= (x_exit + 0.15))))
        x_act = x_rob_s[:n_act]
        req_act = req_dist[:n_act]
        ox_now_act, oy_now_act = ox_now[:n_act], oy_now[:n_act]

        # Realistic differential-drive lateral convergence speed during an unaligned launch
        max_lat_shift = (0.45 * v_use) * self._s_grid
        win = self._win_idx[:n_act]
        dx2_win = x_act[:, None] - ox_g.take(win)
        dx2_win *= dx2_win
        oy_win = oy_g.take(win)
        dx2_now_std = (x_act - ox_now_act) ** 2

        results: List[Dict[str, float]] = []
        for y_lane in lane_candidates:
            y_l = float(y_lane)
            if approaching:
                t_arr_lane = math.hypot(x_hold - x_r, y_l - y_r) / v_use
                j_min = min(
                    self.launch_search_steps,
                    max(0, int(math.ceil((t_arr_lane - t_base) / self.rollout_dt))),
                )
            else:
                j_min = 0

            # Future launches (aligned to y_l)
            dy_win = y_l - oy_win
            dists_all = np.sqrt(dx2_win + dy_win * dy_win)
            min_raw_j = dists_all.min(axis=0)
            min_margin_j = (dists_all - req_act[:, None]).min(axis=0)

            # Immediate launch (j=0) respects differential-drive lateral rate limit
            dy_rem = y_l - y_r
            if (not approaching) and abs(dy_rem) > 0.08:
                y_rob_now = y_r + np.sign(dy_rem) * np.minimum(abs(dy_rem), max_lat_shift)
                # Penalize forward progress slightly during steep diagonal transition
                diag_scale = max(0.70, math.cos(math.atan2(min(abs(dy_rem), 0.30), 0.45)))
                x_rob_now = x_launch_start + (v_use * diag_scale) * self._s_grid
                n_now = max(1, int(np.count_nonzero(x_rob_now <= (x_exit + 0.15))))
                dx_n_c = (x_rob_now - ox_now)[:n_now]
                dy_n_c = (y_rob_now - oy_now)[:n_now]
                d_now = np.sqrt(dx_n_c * dx_n_c + dy_n_c * dy_n_c)
                margin_now = float((d_now - req_dist[:n_now]).min())
            else:
                dy_n_s = y_l - oy_now_act
                d_now = np.sqrt(dx2_now_std + dy_n_s * dy_n_s)
                margin_now = float((d_now - req_act).min())
            raw_now = float(d_now.min())

            safe_js = (min_margin_j[j_min:] >= 0.0).nonzero()[0]
            if len(safe_js) > 0:
                j_best = int(safe_js[0]) + j_min
                t_launch = float(t_base + j_best * self.rollout_dt)
                best_margin = float(min_margin_j[j_best])
            else:
                t_launch = float("inf")
                best_margin = float(min_margin_j[j_min:].max())

            results.append(
                {
                    "y_lane": y_l,
                    "t_launch": t_launch,
                    "best_margin": best_margin,
                    "margin_now": margin_now,
                    "raw_now": raw_now,
                    "best_raw": float(min_raw_j.max()),
                }
            )
        return results, sig_cross

    def _coast_latched_frame(
        self,
        rx: float,
        ry: float,
        rth: float,
        v_max: float,
        w_max: float,
        now_sec: float,
    ) -> Optional[CrossingDecision]:
        """Gracefully coast on `_latched_frame` across brief occlusion/flicker without wiping timers."""
        if self._latched_frame is None:
            return None
        pc, ef, el, r_obs, x_exit, y_star, t_seen = self._latched_frame
        x_r = (rx - pc[0]) * ef[0] + (ry - pc[1]) * ef[1]
        if self.is_dashing:
            dash_elapsed = (
                (now_sec - self._dash_start_time) if self._dash_start_time is not None else 0.0
            )
            if (
                x_r <= x_exit
                and (now_sec - t_seen) <= self.dash_coast_grace_s
                and dash_elapsed <= self.dash_max_duration_s
            ):
                x_aim = min(x_exit + 0.45, max(x_r + 0.45, 0.15))
                aim_x = pc[0] + x_aim * ef[0] + y_star * el[0]
                aim_y = pc[1] + x_aim * ef[1] + y_star * el[1]
                ang_d = normalize_angle(math.atan2(aim_y - ry, aim_x - rx) - rth)
                v_ref = v_max if abs(ang_d) <= 0.25 else v_max * max(0.70, math.cos(ang_d))
                w_ref = max(-w_max, min(w_max, 1.8 * ang_d))
                self.last_decision = CrossingDecision(
                    active=True,
                    mode=self._mode,
                    v_ref=float(v_ref),
                    w_ref=float(w_ref),
                    target_xy=(aim_x, aim_y),
                    track_id=self._track_id,
                    lane_offset_m=float(y_star),
                    t_launch_sec=0.0,
                    refresh_watchdog=(dash_elapsed < max(1.0, self.dash_max_duration_s - 1.0)),
                )
                return self.last_decision
            return None

        if (
            self._mode in ("HOLD", "APPROACH_ALIGN")
            and (now_sec - t_seen) <= self.hold_coast_grace_s
            and (-self.max_approach_dist_m <= x_r <= x_exit)
        ):
            zone_accum = self._sync_zone_hold_budget(rx, ry, now_sec, accumulate=True)
            hold_el = (
                max(0.0, float(now_sec) - float(self._hold_start_time))
                if self._hold_start_time is not None
                else 0.0
            )
            eff_hold = max(hold_el, zone_accum)
            if zone_accum >= self.max_zone_hold_s:
                self._zone_cooldown_until = float(now_sec) + self.zone_cooldown_s
                return None
            theta_fwd = math.atan2(ef[1], ef[0])
            e_th_fwd = normalize_angle(theta_fwd - rth)
            w_cap = min(float(w_max), 0.45)
            w_hold = max(-w_cap, min(w_cap, 1.2 * e_th_fwd)) if abs(e_th_fwd) > 0.06 else 0.0
            x_hold = -(r_obs + self.hold_standoff_m)
            hold_x = pc[0] + x_hold * ef[0] + y_star * el[0]
            hold_y = pc[1] + x_hold * ef[1] + y_star * el[1]
            self.last_decision = CrossingDecision(
                active=True,
                mode="HOLD",
                v_ref=0.0,
                w_ref=float(w_hold),
                target_xy=(hold_x, hold_y),
                track_id=self._track_id,
                lane_offset_m=float(y_star),
                refresh_watchdog=(eff_hold < 10.0),
            )
            return self.last_decision
        return None

    def step(
        self,
        rx: float,
        ry: float,
        rth: float,
        v_max: float,
        w_max: float,
        now_sec: float,
        confirmed_tracks: Sequence[Any],
        path_world: Optional[Sequence[Tuple[float, float]]] = None,
        waypoint_stack: Optional[Sequence[Any]] = None,
        subgoal_xy: Optional[Tuple[float, float]] = None,
        local_grid: Optional[Any] = None,
        dynamic_tracker: Optional[Any] = None,
        scan_pts: Optional[np.ndarray] = None,
        scan_corrupted: bool = False,
    ) -> CrossingDecision:
        """Evaluate 2D lateral lane + IMM phase launch schedule for one control tick."""
        if scan_corrupted:
            self._clear_latch()
            return self.last_decision

        # Anti-starvation cooldown after exceeding max_zone_hold_s in the same spatial zone
        if (
            (not self.is_dashing)
            and self._zone_hold_anchor is not None
            and float(now_sec) < self._zone_cooldown_until
        ):
            if math.hypot(rx - self._zone_hold_anchor[0], ry - self._zone_hold_anchor[1]) < self.zone_hold_radius_m:
                self._clear_latch()
                return self.last_decision
            self._zone_hold_anchor = None
            self._zone_hold_accum_s = 0.0
            self._zone_hold_last_t = None
            self._zone_cooldown_until = -1e9

        # Handle brief track coasting during active HOLD/APPROACH_ALIGN/DASH without wiping timers
        if not confirmed_tracks:
            coast = self._coast_latched_frame(rx, ry, rth, v_max, w_max, now_sec)
            if coast is not None:
                return coast
            self._clear_latch()
            return self.last_decision

        pts_path = self._build_path_polyline(rx, ry, path_world, waypoint_stack, subgoal_xy)
        latched_pc = self._latched_frame[0] if self._latched_frame is not None else None
        has_static_sources = bool(
            (local_grid is not None and getattr(local_grid, "initialized", False))
            or (dynamic_tracker is not None and getattr(dynamic_tracker, "grid_initialized", False))
            or (scan_pts is not None and len(scan_pts) > 0)
        )

        # Find nearest transversely crossing confirmed dynamic track inside a bounded pinch opening
        # (hysteresis align 0.55->0.80 is only permitted when already latched to a verified pinch).
        chosen = None
        for trk in confirmed_tracks:
            if not getattr(trk, "is_confirmed", False):
                continue
            pred = (
                dynamic_tracker.predict_sweep(trk)
                if dynamic_tracker is not None and hasattr(dynamic_tracker, "predict_sweep")
                else predict_track_sweep(trk)
            )
            r_obs = max(0.10, float(getattr(trk, "radius", 0.15)))
            tid = getattr(trk, "track_id", None)
            is_latched_id = (self._track_id is not None and tid == self._track_id)
            near_latched_pc = bool(
                self.active
                and latched_pc is not None
                and math.hypot(pred.p_c[0] - latched_pc[0], pred.p_c[1] - latched_pc[1]) <= 0.35
            )
            latched_pinch = bool(
                self.active and self._latched_is_pinch and (is_latched_id or near_latched_pc)
            )
            align_lim = self.cross_align_hold_max if latched_pinch else self.cross_align_max
            macro_lim = self.cross_align_hold_max if latched_pinch else self.cross_macro_align_max
            geom = self._detect_path_crossing(
                pts_path,
                rx,
                ry,
                rth,
                pred.p_c,
                pred.u_hat,
                pred.amplitude,
                r_obs,
                align_max=align_lim,
                macro_align_max=macro_lim,
                waypoint_stack=waypoint_stack,
            )
            if geom is None:
                continue
            ef, el, x_r, y_r = geom
            lane_cands = None
            if not (self.is_dashing and latched_pinch):
                x_hold_cand = -(r_obs + self.hold_standoff_m)
                lane_cands, open_info = self._measure_lateral_lanes(
                    pc=pred.p_c,
                    e_fwd=ef,
                    e_lat=el,
                    x_hold=x_hold_cand,
                    amp=pred.amplitude,
                    r_obs=r_obs,
                    confirmed_tracks=confirmed_tracks,
                    local_grid=local_grid,
                    dynamic_tracker=dynamic_tracker,
                    scan_pts=scan_pts,
                    rx=rx,
                    ry=ry,
                    rth=rth,
                    return_opening=True,
                )
                y_w_lo, y_w_hi, hit_w_lo, hit_w_hi = open_info
                opening_width = y_w_hi - y_w_lo
                is_pinch_opening = (
                    (not has_static_sources)
                    or (
                        hit_w_lo
                        and hit_w_hi
                        and (opening_width < self.max_pinch_opening_width_m)
                        and ((y_w_lo - 0.85) <= y_r <= (y_w_hi + 0.85))
                    )
                )
                if not is_pinch_opening:
                    continue
            prio = 0 if is_latched_id else (1 if near_latched_pc else 2)
            score = (prio, abs(x_r))
            if chosen is None or score < chosen[0]:
                chosen = (score, trk, pred, r_obs, ef, el, x_r, y_r, lane_cands)

        if chosen is None:
            if self._latched_is_pinch:
                coast = self._coast_latched_frame(rx, ry, rth, v_max, w_max, now_sec)
                if coast is not None:
                    return coast
            self._clear_latch()
            return self.last_decision

        _, trk, pred, r_obs, ef, el, x_r, y_r, lane_candidates = chosen
        tid = getattr(trk, "track_id", None)
        pc = pred.p_c
        x_hold = -(r_obs + self.hold_standoff_m)
        x_exit = r_obs + self.exit_clearance_m

        if self._track_id != tid:
            # Preserve state/timers if a re-ID'd track matches the same physical oscillating obstacle
            same_physical = bool(
                self.active
                and latched_pc is not None
                and math.hypot(pc[0] - latched_pc[0], pc[1] - latched_pc[1]) <= 0.35
            )
            if same_physical:
                self._track_id = tid
            elif (
                self.active
                and self._latched_is_pinch
                and self._latched_frame is not None
                and (now_sec - self._latched_frame[6]) <= self.hold_coast_grace_s
            ):
                # Do not let an unrelated transient track steal lock while latched track coasts briefly
                coast = self._coast_latched_frame(rx, ry, rth, v_max, w_max, now_sec)
                if coast is not None:
                    return coast
                self._track_id = tid
                self._mode = "INACTIVE"
                self._latched_lane_y = None
                self._hold_start_time = None
                self._dash_start_time = None
                self._align_shift_start = None
                self._latched_is_pinch = False
            else:
                self._track_id = tid
                self._mode = "INACTIVE"
                self._latched_lane_y = None
                self._hold_start_time = None
                self._dash_start_time = None
                self._align_shift_start = None
                self._latched_is_pinch = False
        self._latched_is_pinch = True

        # Continue committed DASH without interruption until exit boundary cleared
        if self.is_dashing:
            dash_elapsed = (
                (now_sec - self._dash_start_time) if self._dash_start_time is not None else 0.0
            )
            if x_r > x_exit or dash_elapsed > self.dash_max_duration_s:
                self.reset()
                return self.last_decision
            y_star = float(self._latched_lane_y) if self._latched_lane_y is not None else float(y_r)
            self._latched_frame = (pc, ef, el, r_obs, x_exit, y_star, now_sec)
            x_aim = min(x_exit + 0.45, max(x_r + 0.45, 0.15))
            aim_x = pc[0] + x_aim * ef[0] + y_star * el[0]
            aim_y = pc[1] + x_aim * ef[1] + y_star * el[1]
            ang_d = normalize_angle(math.atan2(aim_y - ry, aim_x - rx) - rth)
            v_ref = v_max if abs(ang_d) <= 0.25 else v_max * max(0.70, math.cos(ang_d))
            w_ref = max(-w_max, min(w_max, 1.8 * ang_d))
            self.last_decision = CrossingDecision(
                active=True,
                mode=self._mode,
                v_ref=float(v_ref),
                w_ref=float(w_ref),
                target_xy=(aim_x, aim_y),
                track_id=tid,
                lane_offset_m=y_star,
                t_launch_sec=0.0,
                refresh_watchdog=(dash_elapsed < max(1.0, self.dash_max_duration_s - 1.0)),
            )
            return self.last_decision

        # Reuse lateral lanes already measured during pinch verification
        if lane_candidates is None:
            lane_candidates = self._measure_lateral_lanes(
                pc=pc,
                e_fwd=ef,
                e_lat=el,
                x_hold=x_hold,
                amp=pred.amplitude,
                r_obs=r_obs,
                confirmed_tracks=confirmed_tracks,
                local_grid=local_grid,
                dynamic_tracker=dynamic_tracker,
                scan_pts=scan_pts,
                rx=rx,
                ry=ry,
                rth=rth,
            )

        # Simultaneous 2D (y_lane, t_launch) evaluation across 0.15 s x 30 steps (4.5 s)
        evals, sig_cross = self._evaluate_lanes_2d(
            lane_candidates=lane_candidates,
            trk=trk,
            dynamic_tracker=dynamic_tracker,
            pc=pc,
            e_fwd=ef,
            e_lat=el,
            x_r=x_r,
            y_r=y_r,
            x_hold=x_hold,
            x_exit=x_exit,
            r_obs=r_obs,
            v_dash=v_max,
        )
        best_eval = min(
            evals,
            key=lambda d: (
                d["t_launch"],
                -d["best_margin"],
                abs(d["y_lane"] - y_r),
            ),
        )

        # Lane commitment & hysteresis:
        # 1) Never lock onto an infeasible lane (t_launch == inf) when another candidate lane
        #    has a feasible safe crossing window (or >= 0.12 m better clearance margin).
        # 2) Once committed to a feasible lane at/near Hold, stick to it to prevent flip-flop.
        # 3) Farther upstream, require >= 0.60 s earlier launch time to switch between feasible lanes.
        at_or_near_hold = x_r >= (x_hold - 0.45)
        if at_or_near_hold and len(evals) >= 2:
            if self._latched_lane_y is not None:
                pref_eval = min(evals, key=lambda d: abs(d["y_lane"] - cast(float, self._latched_lane_y)))
            else:
                pref_eval = min(evals, key=lambda d: abs(d["y_lane"] - y_r))
            pref_feasible = math.isfinite(pref_eval["t_launch"])
            best_feasible = math.isfinite(best_eval["t_launch"])
            margin_gain = best_eval["best_margin"] - pref_eval["best_margin"]
            should_override_infeasible = (
                (not pref_feasible) and best_feasible and (margin_gain > 0.08)
            ) or (margin_gain > 0.15)
            if not should_override_infeasible:
                best_eval = pref_eval
        elif self._latched_lane_y is not None and len(evals) >= 2:
            prev_eval = min(evals, key=lambda d: abs(d["y_lane"] - cast(float, self._latched_lane_y)))
            if prev_eval is not best_eval:
                prev_t = prev_eval["t_launch"]
                best_t = best_eval["t_launch"]
                margin_gain = best_eval["best_margin"] - prev_eval["best_margin"]
                if math.isfinite(prev_t):
                    if not (best_t + self.lane_switch_hysteresis_s < prev_t):
                        best_eval = prev_eval
                elif math.isfinite(best_t):
                    # Avoid 2 mm discretization flip-flop on symmetric lanes when approaching;
                    # switch only when the other lane has a genuine clearance advantage.
                    if margin_gain <= 0.08:
                        best_eval = prev_eval
                else:
                    if (
                        margin_gain <= 0.12
                        and abs(prev_eval["y_lane"] - y_r) <= abs(best_eval["y_lane"] - y_r) + 0.10
                    ):
                        best_eval = prev_eval

        y_star = float(best_eval["y_lane"])
        self._latched_lane_y = y_star
        self._latched_frame = (pc, ef, el, r_obs, x_exit, y_star, now_sec)

        k_sig_chk = min(10, len(sig_cross) - 1)  # tau = 1.5 s
        imm_uncertain = float(sig_cross[k_sig_chk]) > self.max_init_sigma_m
        theta_fwd = math.atan2(ef[1], ef[0])
        e_th_fwd = normalize_angle(theta_fwd - rth)
        lat_err = abs(y_r - y_star)

        # Phase 1: Approach Pre-Alignment (upstream of Hold Point)
        if x_r < (x_hold - 0.08):
            self._mode = "APPROACH_ALIGN"
            # Hysteresis: only clear hold timer if robot backed well upstream of Hold Point
            if x_r < (x_hold - 0.25):
                self._hold_start_time = None
                self._align_shift_start = None
            dist_to_hold = max(0.0, x_hold - x_r)
            # Converge laterally onto y_star BEFORE reaching x_hold so the robot arrives
            # already straightened along e_fwd for an immediate straight-line Dash.
            if lat_err > 0.06 and dist_to_hold > 0.18:
                x_aim = min(x_hold - 0.12, x_r + 0.35)
            else:
                x_aim = min(x_hold + 0.25, x_r + 0.50)
            aim_x = pc[0] + x_aim * ef[0] + y_star * el[0]
            aim_y = pc[1] + x_aim * ef[1] + y_star * el[1]
            ang_err = normalize_angle(math.atan2(aim_y - ry, aim_x - rx) - rth)
            if abs(ang_err) > 1.15:
                v_ref = 0.0
                w_ref = max(-w_max, min(w_max, 1.5 * ang_err))
            else:
                v_ref = v_max * max(0.25, math.cos(ang_err))
                window_ready_ahead = (
                    (not imm_uncertain)
                    and best_eval["margin_now"] >= 0.0
                    and lat_err <= 0.12
                )
                if dist_to_hold < 0.26 and not window_ready_ahead:
                    v_ref = min(v_ref, max(0.06, 0.55 * dist_to_hold))
                w_ref = max(-w_max, min(w_max, 1.75 * ang_err))
            self.last_decision = CrossingDecision(
                active=True,
                mode="APPROACH_ALIGN",
                v_ref=float(v_ref),
                w_ref=float(w_ref),
                target_xy=(aim_x, aim_y),
                track_id=tid,
                lane_offset_m=y_star,
                lane_candidates=tuple(lane_candidates),
                t_launch_sec=float(best_eval["t_launch"]),
                min_clearance_m=float(best_eval["raw_now"]),
                refresh_watchdog=(lat_err > self.lateral_align_tol_m),
            )
            return self.last_decision

        # Phase 1b: Lateral Re-Alignment at Entry Boundary
        # If robot reached Hold Point laterally misaligned from the feasible side lane y_star
        # (and still safely upstream of obstacle sweep), shift laterally upstream of the gate
        # before locking HOLD (v_ref=0), capped at lateral_shift_max_s for deadlock safety.
        need_lateral_shift = (
            lat_err > self.lateral_align_tol_m
            and x_r < -(r_obs + 0.16)
            and (best_eval["margin_now"] < 0.0 or imm_uncertain)
            and math.isfinite(best_eval["t_launch"])
        )
        if need_lateral_shift:
            if self._align_shift_start is None:
                self._align_shift_start = now_sec
            shift_elapsed = max(0.0, now_sec - self._align_shift_start)
            if shift_elapsed < self.lateral_shift_max_s:
                self._mode = "APPROACH_ALIGN"
                x_shift = min(x_hold - 0.08, x_r - 0.02)
                aim_x = pc[0] + x_shift * ef[0] + y_star * el[0]
                aim_y = pc[1] + x_shift * ef[1] + y_star * el[1]
                dist_aim = math.hypot(aim_x - rx, aim_y - ry)
                ang_err = normalize_angle(math.atan2(aim_y - ry, aim_x - rx) - rth)
                if abs(ang_err) > 1.05:
                    v_ref = 0.0
                    w_ref = max(-w_max, min(w_max, 1.5 * ang_err))
                else:
                    v_ref = v_max * max(0.35, math.cos(ang_err))
                    v_ref = min(v_ref, max(0.07, 0.70 * dist_aim))
                    w_ref = max(-w_max, min(w_max, 1.75 * ang_err))
                self.last_decision = CrossingDecision(
                    active=True,
                    mode="APPROACH_ALIGN",
                    v_ref=float(v_ref),
                    w_ref=float(w_ref),
                    target_xy=(aim_x, aim_y),
                    track_id=tid,
                    lane_offset_m=y_star,
                    lane_candidates=tuple(lane_candidates),
                    t_launch_sec=float(best_eval["t_launch"]),
                    min_clearance_m=float(best_eval["raw_now"]),
                    refresh_watchdog=True,
                )
                return self.last_decision
        else:
            self._align_shift_start = None

        # Phase 2 / 3: At Entry Boundary -> HOLD or LAUNCH DASH (+ deadlock timeout fallback)
        if self._hold_start_time is None:
            self._hold_start_time = now_sec
        hold_elapsed = max(0.0, now_sec - self._hold_start_time)
        zone_accum_pre = self._sync_zone_hold_budget(rx, ry, now_sec, accumulate=False)
        eff_hold_elapsed = max(hold_elapsed, zone_accum_pre)

        t_period = (
            (2.0 * math.pi / pred.omega)
            if (pred.is_harmonic and pred.omega > 0.20)
            else 6.0
        )
        t_period = max(4.0, min(10.0, t_period))
        hold_timeout = max(5.5, min(10.0, 1.15 * t_period))

        window_open_now = (
            (not imm_uncertain)
            and (best_eval["margin_now"] >= 0.0)
            and (abs(e_th_fwd) <= 0.30)
        )
        timeout_launch = (
            (eff_hold_elapsed >= hold_timeout)
            and (abs(e_th_fwd) <= 0.35)
            and (
                best_eval["raw_now"] >= 0.85 * best_eval["best_raw"]
                or eff_hold_elapsed >= (hold_timeout + 0.5 * t_period)
            )
        )

        if window_open_now or timeout_launch:
            self._mode = "DASH" if window_open_now else "DASH_FALLBACK"
            self._dash_start_time = now_sec
            self._latched_frame = (pc, ef, el, r_obs, x_exit, y_star, now_sec)
            x_aim = min(x_exit + 0.45, max(x_r + 0.45, 0.15))
            aim_x = pc[0] + x_aim * ef[0] + y_star * el[0]
            aim_y = pc[1] + x_aim * ef[1] + y_star * el[1]
            ang_d = normalize_angle(math.atan2(aim_y - ry, aim_x - rx) - rth)
            v_ref = v_max if abs(ang_d) <= 0.25 else v_max * max(0.70, math.cos(ang_d))
            w_ref = max(-w_max, min(w_max, 1.8 * ang_d))
            self.last_decision = CrossingDecision(
                active=True,
                mode=self._mode,
                v_ref=float(v_ref),
                w_ref=float(w_ref),
                target_xy=(aim_x, aim_y),
                track_id=tid,
                lane_offset_m=y_star,
                lane_candidates=tuple(lane_candidates),
                t_launch_sec=0.0,
                min_clearance_m=float(best_eval["raw_now"]),
                refresh_watchdog=True,
            )
            return self.last_decision

        # HOLD: v_ref = 0, maintain lateral-lane forward heading alignment without reverse rotation
        zone_accum = self._sync_zone_hold_budget(rx, ry, now_sec, accumulate=True)
        eff_hold_elapsed = max(hold_elapsed, zone_accum)
        if zone_accum >= self.max_zone_hold_s:
            self._zone_cooldown_until = float(now_sec) + self.zone_cooldown_s
            self._clear_latch()
            return self.last_decision
        self._mode = "HOLD"
        w_cap_hold = min(float(w_max), 0.45)
        if abs(e_th_fwd) > 0.06:
            w_hold = max(-w_cap_hold, min(w_cap_hold, 1.2 * e_th_fwd))
        else:
            w_hold = 0.0
        hold_x = pc[0] + x_hold * ef[0] + y_star * el[0]
        hold_y = pc[1] + x_hold * ef[1] + y_star * el[1]
        self.last_decision = CrossingDecision(
            active=True,
            mode="HOLD",
            v_ref=0.0,
            w_ref=float(w_hold),
            target_xy=(hold_x, hold_y),
            track_id=tid,
            lane_offset_m=y_star,
            lane_candidates=tuple(lane_candidates),
            t_launch_sec=float(best_eval["t_launch"]),
            min_clearance_m=float(best_eval["raw_now"]),
            refresh_watchdog=(eff_hold_elapsed < hold_timeout + 2.0),
        )
        return self.last_decision
