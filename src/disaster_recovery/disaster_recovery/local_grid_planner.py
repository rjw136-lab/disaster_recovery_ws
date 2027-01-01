#!/usr/bin/env python3
"""
Rolling Local Occupancy Grid + 2D A* Subgoal Planner + Topological Breadcrumb
Shortcut + Progress Watchdog Unstuck Escape for Disaster Autonomous Recovery.

Designed as an upgraded Layer-2 planner for TurtleBot3 Burger:
- Replaces blind reactive backtracking + deadlocked hybrid clamping with
  short-horizon metric pathfinding (A* on an 8.0m x 8.0m rolling 2D grid).
- Dynamically clears transient/moving obstacles via LiDAR ray-carving + decay.
- Jumps ahead along the breadcrumb LIFO stack whenever an earlier (closer-to-home)
  waypoint is demonstrably reachable in observed free space.
"""

import collections
import heapq
import math
import time
from array import array
from functools import lru_cache
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple, cast
import numpy as np

from disaster_recovery import recovery_math
from disaster_recovery.dynamic_tracker import predict_track_centers, predict_track_sweep, take_cells_or_zero
# Normalize angle to [-pi, pi] in O(1); NaN for non-finite input.
from disaster_recovery.recovery_math import normalize_angle as _normalize_angle

_AstarResult = Tuple[Optional[List[Tuple[int, int]]], Optional[int]]
_CostMaps = Tuple[np.ndarray, np.ndarray]
_StepResult = Tuple[str, float, float, Optional[Tuple[float, float]]]


def _build_disk_offsets(radius_cells: int) -> List[Tuple[int, int, float]]:
    """Precompute relative (di, dj, dist_cells) inside Euclidean radius."""
    offsets: List[Tuple[int, int, float]] = []
    r2 = radius_cells * radius_cells
    for di in range(-radius_cells, radius_cells + 1):
        for dj in range(-radius_cells, radius_cells + 1):
            d2 = di * di + dj * dj
            if d2 <= r2:
                offsets.append((di, dj, math.sqrt(d2)))
    return offsets


STANDS_ON_M = 0.10      # a point this near is under the robot, which is 0.178 m wide


class RollingLocalGrid:
    """World-aligned rolling 2D occupancy grid centered near the robot."""

    def __init__(
        self,
        size_m: float = 8.0,
        resolution_m: float = 0.10,
        inflation_radius_m: float = 0.16,
        soft_radius_m: float = 0.28,
        phase2b_mode: bool = False,
        enable_spatiotemporal_dynamic_control: bool = True,
    ):
        self.size_m = float(size_m)
        self.res = float(resolution_m)
        self.n = int(round(self.size_m / self.res))
        self.inflation_radius_m = float(inflation_radius_m)
        self.soft_radius_m = float(soft_radius_m)
        self.phase2b_mode = bool(phase2b_mode)
        self.enable_spatiotemporal_dynamic_control = bool(enable_spatiotemporal_dynamic_control)

        self.occ: np.ndarray = np.zeros((self.n, self.n), dtype=np.float32)
        self.observed_free: np.ndarray = np.zeros((self.n, self.n), dtype=np.float32)
        self.initialized = False
        self.origin_ix = 0
        self.origin_iy = 0
        self._last_axial_band_active = False
        self._last_axial_core_mask: Optional[np.ndarray] = None

        hard_cells = max(1, int(math.ceil(self.inflation_radius_m / self.res)))
        soft_cells = max(hard_cells + 1, int(math.ceil(self.soft_radius_m / self.res)))
        self._hard_offsets = [
            (di, dj, d_cell)
            for (di, dj, d_cell) in _build_disk_offsets(hard_cells)
            if (d_cell * self.res) <= self.inflation_radius_m + 1e-6
        ] or [(0, 0, 0.0)]
        self.hard_footprint = np.array([(di, dj) for di, dj, _ in self._hard_offsets], dtype=np.int64)
        tight_radius_m = min(self.inflation_radius_m, 0.058)
        tight_cells = max(1, int(math.ceil(tight_radius_m / self.res)))
        self._tight_offsets = [
            (di, dj, d_cell)
            for (di, dj, d_cell) in _build_disk_offsets(tight_cells)
            if (d_cell * self.res) <= tight_radius_m + 1e-6
        ] or [(0, 0, 0.0)]
        self._soft_offsets = [
            (di, dj, d_cell)
            for (di, dj, d_cell) in _build_disk_offsets(soft_cells)
            if (d_cell * self.res) <= self.soft_radius_m + 1e-6
        ]
        self._soft_cells = max(1.0, self.soft_radius_m / self.res)

    def reset(self) -> None:
        self.occ.fill(0.0)
        self.observed_free.fill(0.0)
        self.initialized = False
        self.origin_ix = 0
        self.origin_iy = 0
        self._last_axial_band_active = False
        self._last_axial_core_mask = None

    def sync_icp_correction(
        self,
        old_corr: Tuple[float, float, float],
        new_corr: Tuple[float, float, float],
    ) -> None:
        """Inverse-warp occupancy & observed_free grids across a waypoint-ICP correction jump
        delta_T = T_new * T_old^-1."""
        if not self.initialized:
            return
        ox, oy, oth = float(old_corr[0]), float(old_corr[1]), float(old_corr[2])
        nx, ny, nth = float(new_corr[0]), float(new_corr[1]), float(new_corr[2])
        d_th = math.atan2(math.sin(nth - oth), math.cos(nth - oth))
        c_d = math.cos(d_th)
        s_d = math.sin(d_th)
        d_tx = nx - (c_d * ox - s_d * oy)
        d_ty = ny - (s_d * ox + c_d * oy)
        if abs(d_tx) <= 1e-4 and abs(d_ty) <= 1e-4 and abs(d_th) <= 1e-4:
            return

        grid_i = np.arange(self.n, dtype=np.float32) + np.float32(self.origin_ix + 0.5)
        grid_j = np.arange(self.n, dtype=np.float32) + np.float32(self.origin_iy + 0.5)
        wx_new = grid_i[:, None] * np.float32(self.res)
        wy_new = grid_j[None, :] * np.float32(self.res)
        dx = wx_new - np.float32(d_tx)
        dy = wy_new - np.float32(d_ty)
        wx_old = np.float32(c_d) * dx + np.float32(s_d) * dy
        wy_old = -np.float32(s_d) * dx + np.float32(c_d) * dy
        old_ix = np.floor(wx_old / np.float32(self.res)).astype(np.int32) - self.origin_ix
        old_iy = np.floor(wy_old / np.float32(self.res)).astype(np.int32) - self.origin_iy
        self.occ, self.observed_free = take_cells_or_zero(old_ix, old_iy, self.occ, self.observed_free)

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        ix = int(math.floor(wx / self.res)) - self.origin_ix
        iy = int(math.floor(wy / self.res)) - self.origin_iy
        return ix, iy

    def grid_to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        wx = (self.origin_ix + ix + 0.5) * self.res
        wy = (self.origin_iy + iy + 0.5) * self.res
        return wx, wy

    def in_bounds(self, ix: int, iy: int, margin: int = 0) -> bool:
        return margin <= ix < (self.n - margin) and margin <= iy < (self.n - margin)

    def _recenter(self, rx: float, ry: float) -> None:
        desired_ox = int(math.floor(rx / self.res)) - self.n // 2
        desired_oy = int(math.floor(ry / self.res)) - self.n // 2
        if not self.initialized:
            self.origin_ix = desired_ox
            self.origin_iy = desired_oy
            self.initialized = True
            return

        dx = desired_ox - self.origin_ix
        dy = desired_oy - self.origin_iy
        if abs(dx) < 2 and abs(dy) < 2:
            return

        if abs(dx) >= self.n or abs(dy) >= self.n:
            self.occ.fill(0.0)
            self.observed_free.fill(0.0)
        else:
            new_occ = np.zeros_like(self.occ)
            new_free = np.zeros_like(self.observed_free)

            src_x0 = max(0, dx)
            src_x1 = min(self.n, self.n + dx)
            src_y0 = max(0, dy)
            src_y1 = min(self.n, self.n + dy)

            dst_x0 = src_x0 - dx
            dst_x1 = src_x1 - dx
            dst_y0 = src_y0 - dy
            dst_y1 = src_y1 - dy

            new_occ[dst_x0:dst_x1, dst_y0:dst_y1] = self.occ[src_x0:src_x1, src_y0:src_y1]
            new_free[dst_x0:dst_x1, dst_y0:dst_y1] = self.observed_free[src_x0:src_x1, src_y0:src_y1]
            self.occ = new_occ
            self.observed_free = new_free

        self.origin_ix = desired_ox
        self.origin_iy = desired_oy

    def update_scan(
        self,
        rx: float,
        ry: float,
        rth: float,
        scan_pts_robot: Optional[np.ndarray],
        raw_ranges: Optional[Sequence[float]] = None,
        ray_angles: Optional[np.ndarray] = None,
        lidar: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        """Update occupancy & observed free-space from robot-frame 2D scan points.

        ray_angles: direction of every beam of raw_ranges in the robot frame; without it they start at the heading and
        are spread evenly over the turn. lidar: where the beams start in the robot frame. Distances count from there: a
        return 0.12 m from the LiDAR can lie 0.07 m from the middle of the robot and is still an obstacle (#141).
        """
        self._recenter(rx, ry)

        # Phase 2-B uses fast dynamic trail decay & single-tick free-space ray-carving,
        # whereas static-grid A* (Phase 1 / 2-A) uses static occupancy persistence.
        if self.phase2b_mode:
            self.occ *= 0.955
            self.observed_free *= 0.990
            carve_decay = 0.25
        else:
            self.occ *= 0.965
            self.observed_free *= 0.985
            carve_decay = 0.40

        c = math.cos(rth)
        s = math.sin(rth)
        lx, ly = rx + c * lidar[0] - s * lidar[1], ry + s * lidar[0] + c * lidar[1]

        # In Phase 2-B, also ray-carve occupancy along open max-range rays (without marking unscanned space as
        # observed_free)
        if self.phase2b_mode and raw_ranges is not None and len(raw_ranges) >= 36:
            rr = np.asarray(raw_ranges[::2], dtype=np.float32)
            n_sub = len(rr)
            ang_sub = np.linspace(0.0, 2.0 * math.pi, n_sub, endpoint=False, dtype=np.float32)
            open_idx = (~np.isfinite(rr)) | (rr > 3.45)
            if ray_angles is not None and len(ray_angles) == len(raw_ranges):
                ang_sub = np.asarray(ray_angles[::2], dtype=np.float32)
            if np.any(open_idx):
                ang_open = ang_sub[open_idx] + rth
                wx_open = lx + 3.40 * np.cos(ang_open)
                wy_open = ly + 3.40 * np.sin(ang_open)
                fracs_o = np.linspace(0.05, 0.92, 96, dtype=np.float32)[:, None]
                rx_o = lx + fracs_o * (wx_open[None, :] - lx)
                ry_o = ly + fracs_o * (wy_open[None, :] - ly)
                ix_o = np.floor(rx_o / self.res).astype(np.int32) - self.origin_ix
                iy_o = np.floor(ry_o / self.res).astype(np.int32) - self.origin_iy
                m_o = (ix_o >= 0) & (ix_o < self.n) & (iy_o >= 0) & (iy_o < self.n)
                self.occ[ix_o[m_o], iy_o[m_o]] *= carve_decay

        if scan_pts_robot is None or len(scan_pts_robot) == 0:
            return

        # Transform robot-frame scan hits to world frame
        pts = np.asarray(scan_pts_robot, dtype=np.float32)
        wx = rx + pts[:, 0] * c - pts[:, 1] * s
        wy = ry + pts[:, 0] * s + pts[:, 1] * c

        # Ray-carve free space between the LiDAR and each hit (~88% of range)
        dists = np.hypot(pts[:, 0] - np.float32(lidar[0]), pts[:, 1] - np.float32(lidar[1]))
        valid_ray = dists > 0.16
        if np.any(valid_ray):
            wx_r = wx[valid_ray]
            wy_r = wy[valid_ray]
            d_r = dists[valid_ray]
            max_steps = int(math.ceil(min(3.5, float(np.max(d_r))) / (self.res * 0.9)))
            step_cap = 110 if self.phase2b_mode else 40
            max_steps = max(2, min(max_steps, step_cap))
            fracs = np.linspace(0.06, 0.90 if self.phase2b_mode else 0.88, max_steps,
                                dtype=np.float32)[:, None]  # (K, 1)

            ray_x = lx + fracs * (wx_r[None, :] - lx)
            ray_y = ly + fracs * (wy_r[None, :] - ly)
            ix_f = np.floor(ray_x / self.res).astype(np.int32) - self.origin_ix
            iy_f = np.floor(ray_y / self.res).astype(np.int32) - self.origin_iy

            mask = (ix_f >= 0) & (ix_f < self.n) & (iy_f >= 0) & (iy_f < self.n)
            # One flat index serves both writes; numpy would derive it from the (ix, iy) pairs once per write.
            # reshape(-1) is a view only of a C-contiguous grid, which every grid made here is; one set from outside
            # is made so.
            if not (self.occ.flags.c_contiguous and self.observed_free.flags.c_contiguous):
                self.occ = np.ascontiguousarray(self.occ)
                self.observed_free = np.ascontiguousarray(self.observed_free)
            cells = ix_f[mask] * self.n + iy_f[mask]
            self.observed_free.reshape(-1)[cells] = 1.0
            self.occ.reshape(-1)[cells] *= carve_decay

        # Mark robot center cell as observed free
        sx, sy = self.world_to_grid(rx, ry)
        if self.in_bounds(sx, sy):
            self.observed_free[sx, sy] = 1.0
            self.occ[sx, sy] *= 0.25

        # Mark hit endpoints as occupied (never mark solid walls/obstacles as free).
        # Lower bound 0.08 m filters LDS-01 0.0/NaN dropouts and dome self-returns (r=0.0508 m)
        # while capturing 0.09~0.13 m near-field obstacles (and cb_scan 0.12 m clamped hits).
        hit_mask = np.isfinite(dists) & (dists >= 0.08) & (dists <= 3.5)
        if np.any(hit_mask):
            ix_h = np.floor(wx[hit_mask] / self.res).astype(np.int32) - self.origin_ix
            iy_h = np.floor(wy[hit_mask] / self.res).astype(np.int32) - self.origin_iy
            inb = (ix_h >= 0) & (ix_h < self.n) & (iy_h >= 0) & (iy_h < self.n)
            self.occ[ix_h[inb], iy_h[inb]] = 1.0
            self.observed_free[ix_h[inb], iy_h[inb]] = 0.0

    def build_cost_maps(
        self,
        rx: float,
        ry: float,
        extra_world_pts: Optional[List[Tuple[float, float]]] = None,
        tight: bool = False,
        semantic_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        semantic_hazards: Optional[Sequence[Tuple[float, float, float]]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        reuse_soft_cost: Optional[np.ndarray] = None,
        path_dir: Optional[Tuple[float, float]] = None,
        waypoint_list: Optional[Sequence[Any]] = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (hard_blocked bool[N,N], soft_cost float32[N,N]) with optional Ch1/Ch2/dynamic A* costs."""
        raw_occ = self.occ >= 0.45
        if extra_world_pts:
            raw_occ = raw_occ.copy()
            for vx, vy in extra_world_pts:
                vix, viy = self.world_to_grid(vx, vy)
                if self.in_bounds(vix, viy):
                    raw_occ[vix, viy] = True
        hard_blocked = np.zeros((self.n, self.n), dtype=bool)
        compute_soft = reuse_soft_cost is None
        soft_cost = cast(np.ndarray, np.zeros((self.n, self.n), dtype=np.float32) if compute_soft else reuse_soft_cost)

        out_d2: Optional[np.ndarray] = None
        cbf_clear_m = 0.133  # Matches 2-Circle CBF r_safe_static (0.133 m)
        if np.any(raw_occ):
            out_d2, hard_blocked = self._cm_static_occupancy(
                tight, raw_occ, hard_blocked, compute_soft, soft_cost, cbf_clear_m
            )

        # Stage 0.1 optional semantic Ch1 (low obstacles), Ch2 (gas/survivor), and dynamic track A* costs
        if semantic_obstacles:
            self._cm_semantic_obstacles(tight, semantic_obstacles, hard_blocked, compute_soft, soft_cost)

        if compute_soft and semantic_hazards:
            self._cm_semantic_hazards(semantic_hazards, soft_cost)

        axial_band_applied = False
        axial_core_mask: Optional[np.ndarray] = None
        if compute_soft and dynamic_obstacles:
            axial_core_mask, axial_band_applied = self._cm_dynamic_obstacles(
                rx, ry, dynamic_obstacles, path_dir, waypoint_list, hard_blocked, soft_cost, axial_band_applied,
                axial_core_mask
            )

        if compute_soft:
            self._last_axial_band_active = bool(axial_band_applied)
            self._last_axial_core_mask = axial_core_mask

        # Safeguard: if the robot itself brushes an inflated boundary, allow A* to step strictly
        # outward without ever clearing raw_occ cells or opening cells inside CBF r_safe_static
        # (0.133 m) around observed obstacles when the robot is not trapped inside hard_blocked.
        sx, sy = self.world_to_grid(rx, ry)
        if self.in_bounds(sx, sy):
            self._cm_robot_cell(tight, raw_occ, hard_blocked, compute_soft, soft_cost, out_d2, cbf_clear_m, sx, sy)

        return hard_blocked, soft_cost

    def _cm_static_occupancy(
        self,
        tight: bool,
        raw_occ: np.ndarray,
        hard_blocked: np.ndarray,
        compute_soft: bool,
        soft_cost: np.ndarray,
        cbf_clear_m: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Inflate observed occupancy: exact squared-distance transform, hard cells within the radius, soft halo."""
        hard_rad_m = min(self.inflation_radius_m, 0.058) if tight else self.inflation_radius_m
        hard_lim_sq = np.float32(((hard_rad_m + 1e-6) / self.res) ** 2)
        soft_lim_sq = np.float32(((self.soft_radius_m + 1e-6) / self.res) ** 2)
        search_r = (
            max(1, int(math.ceil(max(self.soft_radius_m, cbf_clear_m) / self.res)))
            if compute_soft
            else max(1, int(math.ceil(max(hard_rad_m, cbf_clear_m) / self.res)))
        )
        # Separable exact 2D squared Euclidean distance transform (axis 1 then axis 0):
        # bit-exact match to disk offset loops while running ~5x faster on RPi 4 CPU.
        inf_f = np.float32(1e9)
        d2_init = np.where(raw_occ, np.float32(0.0), inf_f)
        d2_y = d2_init.copy()
        # Each pass adds k^2 once over the whole grid; both shifts read slices of that one sum.
        for dy in range(1, search_r + 1):
            d2_plus = d2_init + np.float32(dy * dy)
            np.minimum(d2_y[:, dy:], d2_plus[:, :-dy], out=d2_y[:, dy:])
            np.minimum(d2_y[:, :-dy], d2_plus[:, dy:], out=d2_y[:, :-dy])
        out_d2 = d2_y.copy()
        for dx in range(1, search_r + 1):
            d2_plus = d2_y + np.float32(dx * dx)
            np.minimum(out_d2[dx:, :], d2_plus[:-dx, :], out=out_d2[dx:, :])
            np.minimum(out_d2[:-dx, :], d2_plus[dx:, :], out=out_d2[:-dx, :])

        hard_blocked |= out_d2 <= hard_lim_sq
        if compute_soft:
            in_soft = out_d2 <= soft_lim_sq
            if np.any(in_soft):
                d_cell = np.sqrt(out_d2[in_soft])
                inv_soft_cells = np.float32(1.0 / max(1.0, float(self._soft_cells)))
                pen = np.maximum(
                    np.float32(0.3),
                    np.float32(5.5) * (np.float32(1.0) - d_cell * inv_soft_cells),
                )
                soft_cost[in_soft] = np.maximum(soft_cost[in_soft], pen)
        return out_d2, hard_blocked

    def _cm_semantic_obstacles(
        self,
        tight: bool,
        semantic_obstacles: Sequence[Tuple[float, float, float]],
        hard_blocked: np.ndarray,
        compute_soft: bool,
        soft_cost: np.ndarray,
    ) -> None:
        """Ch1 low obstacles: hard disc of max(0.05 m, radius) + inflation; soft halo 0.16 m wider."""
        infl_m = 0.055 if tight else self.inflation_radius_m
        for lx, ly, lrad in semantic_obstacles:
            cix, ciy = self.world_to_grid(float(lx), float(ly))
            hard_r_m = max(0.05, float(lrad)) + infl_m
            soft_r_m = hard_r_m + 0.16 if compute_soft else hard_r_m
            r_cells = int(math.ceil(soft_r_m / self.res))
            x0 = max(0, cix - r_cells)
            x1 = min(self.n, cix + r_cells + 1)
            y0 = max(0, ciy - r_cells)
            y1 = min(self.n, ciy + r_cells + 1)
            if x0 >= x1 or y0 >= y1:
                continue
            gx = (self.origin_ix + np.arange(x0, x1, dtype=np.float32) + 0.5) * self.res
            gy = (self.origin_iy + np.arange(y0, y1, dtype=np.float32) + 0.5) * self.res
            d_grid = np.hypot(gx[:, None] - float(lx), gy[None, :] - float(ly))
            hard_blocked[x0:x1, y0:y1] |= (d_grid <= hard_r_m)
            if compute_soft:
                in_soft = d_grid <= soft_r_m
                if np.any(in_soft):
                    pen = np.clip(10.0 * (1.0 - np.maximum(d_grid - hard_r_m, 0.0) / 0.16), 0.0,
                                  10.0).astype(np.float32)
                    soft_cost[x0:x1, y0:y1] = np.maximum(soft_cost[x0:x1, y0:y1], np.where(in_soft, pen, 0.0))

    def _cm_semantic_hazards(
        self,
        semantic_hazards: Sequence[Tuple[float, float, float]],
        soft_cost: np.ndarray,
    ) -> None:
        """Ch2 gas/survivor hazards, soft cost only: 18 at the centre to 0 at max(0.15 m, radius) + 0.22 m."""
        for hx, hy, hrad in semantic_hazards:
            cix, ciy = self.world_to_grid(float(hx), float(hy))
            outer_m = max(0.15, float(hrad)) + 0.22
            r_cells = int(math.ceil(outer_m / self.res))
            x0 = max(0, cix - r_cells)
            x1 = min(self.n, cix + r_cells + 1)
            y0 = max(0, ciy - r_cells)
            y1 = min(self.n, ciy + r_cells + 1)
            if x0 >= x1 or y0 >= y1:
                continue
            gx = (self.origin_ix + np.arange(x0, x1, dtype=np.float32) + 0.5) * self.res
            gy = (self.origin_iy + np.arange(y0, y1, dtype=np.float32) + 0.5) * self.res
            d_grid = np.hypot(gx[:, None] - float(hx), gy[None, :] - float(hy))
            in_haz = d_grid <= outer_m
            if np.any(in_haz):
                pen = np.clip(18.0 * (1.0 - d_grid / max(outer_m, 1e-4)), 0.0, 18.0).astype(np.float32)
                soft_cost[x0:x1, y0:y1] = np.maximum(soft_cost[x0:x1, y0:y1], np.where(in_haz, pen, 0.0))

    def _cm_dynamic_obstacles(
        self,
        rx: float,
        ry: float,
        dynamic_obstacles: Sequence[Any],
        path_dir: Optional[Tuple[float, float]],
        waypoint_list: Optional[Sequence[Any]],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        axial_band_applied: bool,
        axial_core_mask: Optional[np.ndarray],
    ) -> Tuple[Optional[np.ndarray], bool]:
        """Confirmed tracks: soft halos at the 0.5 s / 1.0 s predictions and the axial sweep band; hard cells kept."""
        # Resolve optional externally supplied path direction unit vector
        ext_dir: Optional[Tuple[float, float]] = None
        if path_dir is not None:
            dn = math.hypot(float(path_dir[0]), float(path_dir[1]))
            if dn > 1e-6:
                ext_dir = (float(path_dir[0]) / dn, float(path_dir[1]) / dn)

        # World coordinates of the cell centres along each axis; every window below is a slice of them
        gx_all = (self.origin_ix + np.arange(self.n, dtype=np.float32) + 0.5) * self.res
        gy_all = (self.origin_iy + np.arange(self.n, dtype=np.float32) + 0.5) * self.res
        for trk in dynamic_obstacles:
            if not getattr(trk, "is_confirmed", True):
                continue
            trad = max(0.10, float(getattr(trk, "radius", 0.15)))
            pred = predict_track_sweep(trk, enable_harmonic=self.enable_spatiotemporal_dynamic_control)
            centers = predict_track_centers(trk, pred, (0.5, 1.0))

            # 1) IMM-predicted future occupancy soft halos (soft cost only)
            for (px_t, py_t), w_t in zip(centers, (3.0, 2.0)):
                cix, ciy = self.world_to_grid(px_t, py_t)
                outer_m = trad + 0.25
                r_cells = int(math.ceil(outer_m / self.res))
                x0 = max(0, cix - r_cells)
                x1 = min(self.n, cix + r_cells + 1)
                y0 = max(0, ciy - r_cells)
                y1 = min(self.n, ciy + r_cells + 1)
                if x0 >= x1 or y0 >= y1:
                    continue
                dx_h = gx_all[x0:x1, None] - np.float32(px_t)
                dy_h = gy_all[y0:y1] - np.float32(py_t)
                d_h = np.sqrt(dx_h * dx_h + dy_h * dy_h)
                # No mask: beyond outer_m the penalty is <= 0 and soft_cost is >= 0, so the maximum keeps soft_cost
                pen = np.float32(w_t) * (np.float32(1.0) - d_h / np.float32(outer_m))
                sub_s = soft_cost[x0:x1, y0:y1]
                np.maximum(sub_s, pen, out=sub_s)

            # 2) Axial reciprocating sweep-band soft cost (|d_path . u_hat| >= 0.65):
            # Guides A* proactively into the clear side lane in wide corridors while
            # NEVER modifying hard_blocked so narrow gates remain passable.
            ux, uy = pred.u_hat
            pcx, pcy = pred.p_c
            if ext_dir is not None:
                dpx, dpy = ext_dir
            elif waypoint_list and len(waypoint_list) >= 2:
                m_wp = len(waypoint_list)
                nearest_i = min(
                    range(m_wp),
                    key=lambda i: math.hypot(
                        float(waypoint_list[i].x) - pcx,
                        float(waypoint_list[i].y) - pcy,
                    ),
                )
                i_lo = max(0, nearest_i - 1)
                i_hi = min(m_wp - 1, nearest_i + 1)
                tx_d = float(waypoint_list[i_lo].x) - float(waypoint_list[i_hi].x)
                ty_d = float(waypoint_list[i_lo].y) - float(waypoint_list[i_hi].y)
                tn = math.hypot(tx_d, ty_d)
                if tn > 1e-4:
                    dpx, dpy = tx_d / tn, ty_d / tn
                else:
                    tx_d = float(waypoint_list[0].x) - float(rx)
                    ty_d = float(waypoint_list[0].y) - float(ry)
                    tn = math.hypot(tx_d, ty_d)
                    dpx, dpy = (tx_d / tn, ty_d / tn) if tn > 1e-4 else (1.0, 0.0)
            elif waypoint_list and len(waypoint_list) == 1:
                tx_d = float(waypoint_list[0].x) - float(rx)
                ty_d = float(waypoint_list[0].y) - float(ry)
                tn = math.hypot(tx_d, ty_d)
                dpx, dpy = (tx_d / tn, ty_d / tn) if tn > 1e-4 else (1.0, 0.0)
            else:
                tx_d = pcx - float(rx)
                ty_d = pcy - float(ry)
                tn = math.hypot(tx_d, ty_d)
                dpx, dpy = (tx_d / tn, ty_d / tn) if tn > 1e-4 else (ux, uy)

            if (
                self.enable_spatiotemporal_dynamic_control
                and abs(dpx * ux + dpy * uy) >= 0.65
                and pred.amplitude >= 0.06
            ):
                ax, ay = pred.sweep_start
                bx, by = pred.sweep_end
                band_half_w = trad + 0.34
                min_x_w = min(ax, bx) - band_half_w
                max_x_w = max(ax, bx) + band_half_w
                min_y_w = min(ay, by) - band_half_w
                max_y_w = max(ay, by) + band_half_w
                x0_i, y0_i = self.world_to_grid(min_x_w, min_y_w)
                x1_i, y1_i = self.world_to_grid(max_x_w, max_y_w)
                x0 = max(0, x0_i)
                x1 = min(self.n, x1_i + 1)
                y0 = max(0, y0_i)
                y1 = min(self.n, y1_i + 1)
                if x0 < x1 and y0 < y1:
                    # Check whether at least one lateral bypass lane outside band_half_w
                    # is free of static hard_blocked walls so narrow corridors never blow
                    # A* expansion budgets while wide corridors enforce w_band=3.8 (>3.6).
                    nx_u, ny_u = -uy, ux
                    d0_p = max(0.24, trad + 0.06)
                    d1_p = band_half_w + self.res
                    step_p = (d1_p - d0_p) / 5.0
                    probe_dists = (
                        d0_p,
                        d0_p + step_p,
                        d0_p + 2.0 * step_p,
                        d0_p + 3.0 * step_p,
                        d0_p + 4.0 * step_p,
                        d1_p,
                    )
                    mids = [(ax + frac * (bx - ax), ay + frac * (by - ay)) for frac in (0.15, 0.50, 0.85)]
                    mids = [mid for mid in mids if self.in_bounds(*self.world_to_grid(*mid))]
                    has_clear_bypass = False
                    for side_s in (1.0, -1.0):
                        offsets = [(side_s * d_p * nx_u, side_s * d_p * ny_u) for d_p in probe_dists]
                        clear_fracs = sum(self._probes_clear(hard_blocked, mid, offsets) for mid in mids)
                        if mids and clear_fracs >= max(1, len(mids) - 1):
                            has_clear_bypass = True
                            break

                    abx = float(bx - ax)
                    aby = float(by - ay)
                    ab_len = max(math.hypot(abx, aby), 1e-6)
                    ux_s = np.float32(abx / ab_len)
                    uy_s = np.float32(aby / ab_len)
                    dx_g = gx_all[x0:x1, None] - np.float32(ax)
                    dy_g = gy_all[y0:y1] - np.float32(ay)
                    s_along = dx_g * ux_s + dy_g * uy_s
                    d_long = np.maximum(
                        np.float32(0.0),
                        np.maximum(-s_along, s_along - np.float32(ab_len)),
                    )
                    d_perp = np.abs(-dx_g * uy_s + dy_g * ux_s)
                    d2_seg = d_long * d_long + d_perp * d_perp
                    band_w_f = np.float32(band_half_w)
                    in_band = d2_seg <= (band_w_f * band_w_f)
                    if in_band.any():
                        # Linear ramp, <= 0 outside the band, where the maximum below keeps soft_cost (>= 0)
                        ramp = np.float32(1.0) - np.sqrt(d2_seg) / band_w_f
                        if has_clear_bypass:
                            on_rail = d_long <= np.float32(0.04)
                            u_p = d_perp / band_w_f
                            # Gentle linear funnel on semicircular endcaps avoids 90-deg
                            # ROTATE_ALIGN spin-in-place when approaching head-on while the
                            # rail body strictly blocks diagonal chords via axial_core_mask.
                            pen = np.where(
                                on_rail & in_band,
                                np.float32(3.8) * (np.float32(1.0) - u_p * u_p),
                                np.float32(1.5) * ramp,
                            )
                            if axial_core_mask is None:
                                axial_core_mask = np.zeros((self.n, self.n), dtype=bool)
                            core_w = np.float32(max(0.05, band_half_w - 0.02))
                            axial_core_mask[x0:x1, y0:y1] |= on_rail & (d_perp <= core_w)
                            axial_band_applied = True
                        else:
                            pen = np.float32(1.8) * ramp
                        sub_soft = soft_cost[x0:x1, y0:y1]
                        np.maximum(sub_soft, pen, out=sub_soft)
        return axial_core_mask, axial_band_applied

    def _probes_clear(
        self, hard_blocked: np.ndarray, mid: Tuple[float, float], offsets: Sequence[Tuple[float, float]]
    ) -> bool:
        """True if every probe point mid + offset lies on the grid and in no hard cell."""
        res, n, origin_ix, origin_iy = self.res, self.n, self.origin_ix, self.origin_iy
        for off_x, off_y in offsets:
            ix = math.floor((mid[0] + off_x) / res) - origin_ix
            iy = math.floor((mid[1] + off_y) / res) - origin_iy
            if not (0 <= ix < n and 0 <= iy < n) or hard_blocked[ix, iy]:
                return False
        return True

    def _cm_robot_cell(
        self,
        tight: bool,
        raw_occ: np.ndarray,
        hard_blocked: np.ndarray,
        compute_soft: bool,
        soft_cost: np.ndarray,
        out_d2: Optional[np.ndarray],
        cbf_clear_m: float,
        sx: int,
        sy: int,
    ) -> None:
        """Clear inflated cells around the robot cell that may be opened safely (raw_occ never cleared)."""
        robot_in_hard = bool(hard_blocked[sx, sy])
        guard_rad_m = (
            min(0.08, self.inflation_radius_m)
            if tight
            else min(0.10, self.inflation_radius_m)
        )
        guard_r = max(1, int(math.floor(guard_rad_m / self.res + 1e-6)))
        cbf_clear_sq = (cbf_clear_m / self.res) ** 2
        min_phys_d2 = (0.08 / self.res) ** 2
        d2_robot = float(out_d2[sx, sy]) if out_d2 is not None else float("inf")
        for di in range(-guard_r, guard_r + 1):
            for dj in range(-guard_r, guard_r + 1):
                if di == 0 and dj == 0:
                    continue
                gx_i, gy_i = sx + di, sy + dj
                if self.in_bounds(gx_i, gy_i) and not raw_occ[gx_i, gy_i] and hard_blocked[gx_i, gy_i]:
                    if di * di + dj * dj <= guard_r * guard_r:
                        cell_d2 = float(out_d2[gx_i, gy_i]) if out_d2 is not None else float("inf")
                        # Allow clearing only if:
                        #   (a) strictly outside CBF r_safe_static (0.133 m) of observed raw_occ
                        #       (e.g., semantic Ch1 halo brushing), OR
                        #   (b) robot itself is trapped inside hard_blocked AND cell moves strictly
                        #       outward from the nearest raw_occ outside the 0.08 m physical core.
                        can_clear = (cell_d2 >= cbf_clear_sq) or (
                            robot_in_hard
                            and cell_d2 > d2_robot
                            and cell_d2 >= min_phys_d2
                        )
                        if can_clear:
                            hard_blocked[gx_i, gy_i] = False
                            if compute_soft:
                                soft_cost[gx_i, gy_i] = max(float(soft_cost[gx_i, gy_i]), 5.0)
        hard_blocked[sx, sy] = False


@lru_cache(maxsize=8)
def _octile_heuristic_table(n_x: int, n_y: int, w_h: float) -> List[List[float]]:
    """table[dx][dy] = w_h * octile distance for |dx| < n_x, |dy| < n_y. Negative offsets work as list indices from the
    end, so the search needs neither abs() nor the formula for each cell it touches."""
    ax = np.abs(np.arange(2 * n_x) - 2 * n_x * (np.arange(2 * n_x) >= n_x))[:, None]
    ay = np.abs(np.arange(2 * n_y) - 2 * n_y * (np.arange(2 * n_y) >= n_y))[None, :]
    return cast(List[List[float]], (w_h * (np.maximum(ax, ay) + 0.41421356 * np.minimum(ax, ay))).tolist())


def _flat_costs(soft_cost: np.ndarray) -> Sequence[float]:
    """The cost map as a flat sequence of Python floats made when read; making all of them takes 3 ms on a Pi 4."""
    return array("d", soft_cost.astype(np.float64).tobytes())


def _astar_2d_counted(
    hard_blocked: np.ndarray,
    soft_cost: np.ndarray,
    start_ij: Tuple[int, int],
    goal_ij: Tuple[int, int],
    max_expansions: int = 3500,
    deadline: Optional[float] = None,
    heuristic_weight: float = 1.0,
    hard_flat: Optional[Sequence[int]] = None,
    soft_flat: Optional[Sequence[float]] = None,
    expansion_counter: Optional[List[int]] = None,
) -> Tuple[Optional[List[Tuple[int, int]]], float]:
    """8-connected 2D A* planner avoiding corners and soft obstacle halos."""
    n_x, n_y = hard_blocked.shape
    sx, sy = start_ij
    gx, gy = goal_ij

    if not (0 <= sx < n_x and 0 <= sy < n_y and 0 <= gx < n_x and 0 <= gy < n_y):
        return None, float("inf")
    if hard_blocked[gx, gy]:
        return None, float("inf")
    if sx == gx and sy == gy:
        return [(sx, sy)], 0.0

    if hard_flat is None:
        hard_flat = np.asarray(hard_blocked, dtype=bool).tobytes()
    if soft_flat is None:
        soft_flat = _flat_costs(soft_cost)
    if recovery_math.FAST_PATHS is not None:
        found, cost, n_expanded = recovery_math.fast_astar(
            recovery_math.FAST_PATHS, hard_flat, soft_flat, (n_x, n_y), start_ij, goal_ij, max_expansions, deadline,
            float(heuristic_weight) * 1.0001,
        )
        if expansion_counter is not None:
            expansion_counter[0] += n_expanded
        return found, cost

    inf_val = float("inf")
    g_score: Dict[int, float] = {}      # touched cells only: a tick makes a dozen searches, most of them short
    g_known = g_score.get
    closed = bytearray(hard_flat)       # a hard cell is never entered, just like one that is done
    parent: Dict[int, int] = {}

    s_idx = sx * n_y + sy
    g_idx = gx * n_y + gy
    closed[s_idx] = 0                   # the robot's own cell is expanded whatever is on it
    g_score[s_idx] = 0.0
    heuristic = _octile_heuristic_table(n_x, n_y, float(heuristic_weight) * 1.0001)
    # Break f-ties in favor of larger g (closer to goal) to prevent O(d^2) open-grid BFS flooding
    # Compact 3-tuple heap (f, -g, cell_idx) minimizes tuple allocation/comparison overhead on RPi 4
    heap: List[Tuple[float, float, int]] = [(heuristic[sx - gx][sy - gy], 0.0, s_idx)]
    heappop = heapq.heappop
    heappush = heapq.heappush
    perf_counter = time.perf_counter
    expansions = 0
    pop_count = 0
    n_x_m1 = n_x - 1
    n_y_m1 = n_y - 1
    # (index offset, dx, dy) of each neighbour, diagonals with the two edge cells they pass. Ties go to the lower index.
    straight = ((n_y, 1, 0), (-n_y, -1, 0), (1, 0, 1), (-1, 0, -1))
    diagonal = (
        (n_y + 1, 1, 1, n_y, 1), (n_y - 1, 1, -1, n_y, -1), (1 - n_y, -1, 1, -n_y, 1), (-n_y - 1, -1, -1, -n_y, -1)
    )

    while heap and expansions < max_expansions:
        if deadline is not None and (pop_count & 31) == 0 and perf_counter() > deadline:
            break
        pop_count += 1
        _, neg_g, c_idx = heappop(heap)
        if closed[c_idx]:
            continue
        cur_g = -neg_g
        if c_idx == g_idx:
            path: List[Tuple[int, int]] = []
            cur = g_idx
            while cur != -1:
                path.append((cur // n_y, cur % n_y))
                cur = parent.get(cur, -1)
            path.reverse()
            if expansion_counter is not None:
                expansion_counter[0] += expansions
            return path, cur_g

        closed[c_idx] = 1
        expansions += 1
        cx = c_idx // n_y
        cy = c_idx - cx * n_y
        inside = 0 < cx < n_x_m1 and 0 < cy < n_y_m1
        gdx = cx - gx
        gdy = cy - gy

        base_g = cur_g + 1.0
        for off, di, dj in straight:
            if not (inside or (0 <= cx + di <= n_x_m1 and 0 <= cy + dj <= n_y_m1)):
                continue
            n_idx = c_idx + off
            if closed[n_idx]:
                continue
            tentative_g = base_g + soft_flat[n_idx]
            if tentative_g < g_known(n_idx, inf_val):
                g_score[n_idx] = tentative_g
                parent[n_idx] = c_idx
                heappush(heap, (tentative_g + heuristic[gdx + di][gdy + dj], -tentative_g, n_idx))

        base_g = cur_g + 1.41421356
        for off, di, dj, edge_x, edge_y in diagonal:
            if not (inside or (0 <= cx + di <= n_x_m1 and 0 <= cy + dj <= n_y_m1)):
                continue
            n_idx = c_idx + off
            # Prevent diagonal corner clipping across blocked edges
            if closed[n_idx] or hard_flat[c_idx + edge_x] or hard_flat[c_idx + edge_y]:
                continue
            tentative_g = base_g + soft_flat[n_idx]
            if tentative_g < g_known(n_idx, inf_val):
                g_score[n_idx] = tentative_g
                parent[n_idx] = c_idx
                heappush(heap, (tentative_g + heuristic[gdx + di][gdy + dj], -tentative_g, n_idx))

    if expansion_counter is not None:
        expansion_counter[0] += expansions
    return None, inf_val


def astar_2d(
    hard_blocked: np.ndarray,
    soft_cost: np.ndarray,
    start_ij: Tuple[int, int],
    goal_ij: Tuple[int, int],
    max_expansions: int = 3500,
    deadline: Optional[float] = None,
    heuristic_weight: float = 1.0,
    hard_flat: Optional[Sequence[int]] = None,
    soft_flat: Optional[Sequence[float]] = None,
) -> Tuple[Optional[List[Tuple[int, int]]], float]:
    """8-connected 2D A* planner avoiding corners and soft obstacle halos."""
    return _astar_2d_counted(
        hard_blocked,
        soft_cost,
        start_ij,
        goal_ij,
        max_expansions=max_expansions,
        deadline=deadline,
        heuristic_weight=heuristic_weight,
        hard_flat=hard_flat,
        soft_flat=soft_flat,
        expansion_counter=None,
    )


class ProposedRecoveryPlanner:
    """
    Integrated Layer-2 planner:
      1. Rolling Local Occupancy Grid + 2D A* detour planning
      2. Topological Breadcrumb Shortcut selection
      3. Progress-watchdog unstuck backup + widest-gap pivot escape
      4. Clearance-aware subgoal velocity regulation
    """

    def __init__(
        self,
        size_m: float = 6.0,
        resolution_m: float = 0.04,
        inflation_radius_m: float = 0.085,
        lookahead_m: float = 0.50,
        shortcut_rejoin_dist_m: float = 3.2,
        unstuck_window_sec: float = 2.8,
        unstuck_min_disp_m: float = 0.06,
        phase2b_mode: bool = False,
        enable_spatiotemporal_dynamic_control: bool = True,
    ):
        self.phase2b_mode = bool(phase2b_mode)
        self.enable_spatiotemporal_dynamic_control = bool(enable_spatiotemporal_dynamic_control)
        self.deterministic_astar_budget: bool = False
        self.deterministic_max_expansions_total: int = 24000
        self.deterministic_max_expansions_per_candidate: int = 10000
        self.deterministic_shortcut_fraction: float = 0.55
        self.deterministic_pass1_fraction: float = 0.60
        self.deterministic_fallback_expansions: int = 4000
        self.last_astar_expansions: int = 0
        self.grid = RollingLocalGrid(
            size_m=size_m,
            resolution_m=resolution_m,
            inflation_radius_m=inflation_radius_m,
            phase2b_mode=self.phase2b_mode,
            enable_spatiotemporal_dynamic_control=self.enable_spatiotemporal_dynamic_control,
        )
        self._visibility_scan: Optional[np.ndarray] = None
        self._visibility_heading = 0.0
        self.lookahead_m = float(lookahead_m)
        self.shortcut_rejoin_dist_m = float(shortcut_rejoin_dist_m)
        self.unstuck_window_sec = float(unstuck_window_sec)
        self.unstuck_min_disp_m = float(unstuck_min_disp_m)

        # A* replan gate: full A* only on period/displacement/waypoint change
        self.replan_period_sec: float = 0.25
        self.replan_displacement_m: float = 0.12
        self._astar_cache: Optional[_AstarResult] = None
        self._astar_cache_maps: Optional[_CostMaps] = None
        self._astar_cache_tight: bool = False
        self._astar_cache_axial_band: bool = False
        self._astar_cache_axial_core: Optional[np.ndarray] = None
        self._astar_plan_time: float = -1.0
        self._astar_plan_x: float = 0.0
        self._astar_plan_y: float = 0.0
        self._astar_plan_wp_len: int = -1
        self._astar_plan_shortcuts: bool = True
        self._astar_plan_has_dyn: bool = False
        self.last_path_ij: Optional[List[Tuple[int, int]]] = None

        # Unstuck & shortcut cooldown state
        self._anchor_time: Optional[float] = None
        self._anchor_x: float = 0.0
        self._anchor_y: float = 0.0
        self._anchor_th: float = 0.0
        self._escape_until: float = 0.0
        self._escape_start: float = 0.0
        self._escape_reverse_dur: float = 0.90
        self._escape_turn_dir: float = 1.0
        self._front_block_since: Optional[float] = None
        self._side_pin_since: Optional[float] = None
        self._side_pin_x: float = 0.0
        self._side_pin_y: float = 0.0
        self._side_pin_far: float = 0.0
        self._osc_hist: Deque[Tuple[float, float, float, float, float, float]] = collections.deque(maxlen=80)
        self._escape_stall_since: Optional[float] = None
        self._escape_stall_xy: Optional[Tuple[float, float]] = None
        self._escape_stall_th: float = 0.0
        self._escape_escalation_level: int = 0
        self._escape_ext_used: float = 0.0
        self._last_chosen_idx: Optional[int] = None
        self._no_shortcut_until: float = 0.0
        self._virtual_obstacles: List[Tuple[float, float, float]] = []
        self._last_fwd_pose_dir: Optional[float] = None
        self._last_escape_xy: Optional[Tuple[float, float]] = None
        self._repeat_escape_count: int = 0
        self._in_rotate_align: bool = False
        self._rotate_align_dir: Optional[float] = None
        self._fallback_turn_dir: Optional[float] = None
        self._consec_astar_fail: int = 0
        self.escape_count: int = 0
        self.shortcut_count: int = 0
        self.last_subgoal: Optional[Tuple[float, float]] = None
        self.last_clearances: Tuple[float, float, float, float] = (3.5, 3.5, 3.5, 3.5)
        self.last_used_tight_pass: bool = False
        self.last_used_camera_leg: bool = False
        self.planner_mode: str = "NORMAL"
        self.last_stuck_reason: str = "NONE"
        self.last_min_lidar_dist: float = 3.5
        self.last_escape_escalated: bool = False

    def configure_deterministic_astar_budget(
        self,
        enabled: bool = True,
        max_expansions_total: int = 24000,
        max_expansions_per_candidate: int = 10000,
        shortcut_fraction: float = 0.55,
        pass1_fraction: float = 0.60,
        fallback_expansions: int = 4000,
        max_expansions_per_tick: Optional[int] = None,
    ) -> None:
        """Enable or configure wall-clock-free deterministic expansion-budget A* mode.

        A tick expands at most max_expansions_total cells plus the tight pass's half of fallback_expansions.
        max_expansions_per_tick caps that sum: if it is larger, all budgets shrink by the same factor (#107).
        """
        if max_expansions_total <= 0 or max_expansions_per_candidate <= 0:
            raise ValueError("deterministic A* expansion budgets must be positive")
        if fallback_expansions < 0:
            raise ValueError("fallback_expansions must be non-negative")
        if not (0.0 < shortcut_fraction <= 1.0) or not (0.0 < pass1_fraction <= 1.0):
            raise ValueError("deterministic budget fractions must lie in (0, 1]")
        if max_expansions_per_tick is not None:
            if max_expansions_per_tick <= 0:
                raise ValueError("max_expansions_per_tick must be positive")
            worst_tick = max_expansions_total + (fallback_expansions + 1) // 2
            if worst_tick > max_expansions_per_tick:
                max_expansions_per_candidate = max(
                    1, max_expansions_per_candidate * max_expansions_per_tick // worst_tick)
                fallback_expansions = fallback_expansions * max_expansions_per_tick // worst_tick
                max_expansions_total = max_expansions_per_tick - (fallback_expansions + 1) // 2
        self.deterministic_astar_budget = bool(enabled)
        self.deterministic_max_expansions_total = int(max_expansions_total)
        self.deterministic_max_expansions_per_candidate = int(max_expansions_per_candidate)
        self.deterministic_shortcut_fraction = float(shortcut_fraction)
        self.deterministic_pass1_fraction = float(pass1_fraction)
        self.deterministic_fallback_expansions = int(fallback_expansions)

    def observe(
        self,
        rx: float,
        ry: float,
        rth: float,
        scan_pts: Optional[np.ndarray],
        lidar: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        """Continuously map nearby walls/free-space during outbound exploration."""
        self.grid.update_scan(rx, ry, rth, scan_pts, lidar=lidar)

    def restart_stuck_timers(self) -> None:
        """The controller holds the robot, for want of a scan or of odometry: that is not time without progress. Counted
        as such, the robot backed off as if stuck as soon as it could go on (#145)."""
        self._anchor_time = None
        self._front_block_since = None
        self._side_pin_since = None
        self._osc_hist.clear()

    def reset(self) -> None:
        self.grid.reset()
        self.last_astar_expansions = 0
        self._visibility_scan = None
        self._anchor_time = None
        self._anchor_x = 0.0
        self._anchor_y = 0.0
        self._anchor_th = 0.0
        self._escape_until = 0.0
        self._escape_start = 0.0
        self._escape_reverse_dur = 0.90
        self._escape_turn_dir = 1.0
        self._front_block_since = None
        self._side_pin_since = None
        self._side_pin_x = 0.0
        self._side_pin_y = 0.0
        self._side_pin_far = 0.0
        self._osc_hist.clear()
        self._escape_stall_since = None
        self._escape_stall_xy = None
        self._escape_stall_th = 0.0
        self._escape_escalation_level = 0
        self._escape_ext_used = 0.0
        self._last_chosen_idx = None
        self.last_used_camera_leg = False
        self._no_shortcut_until = 0.0
        self._virtual_obstacles.clear()
        self._last_fwd_pose_dir = None
        self._last_escape_xy = None
        self._repeat_escape_count = 0
        self._in_rotate_align = False
        self._rotate_align_dir = None
        self._fallback_turn_dir = None
        self._consec_astar_fail = 0
        self.escape_count = 0
        self.shortcut_count = 0
        self.last_subgoal = None
        self.last_clearances = (3.5, 3.5, 3.5, 3.5)
        self.last_used_tight_pass = False
        self.planner_mode = "NORMAL"
        self.last_stuck_reason = "NONE"
        self.last_min_lidar_dist = 3.5
        self.last_escape_escalated = False

        # A* replan cache
        self._astar_cache = None
        self._astar_cache_maps = None
        self._astar_cache_tight = False
        self._astar_plan_time = -1.0
        self._astar_plan_wp_len = -1
        self._astar_plan_has_dyn = False
        self.last_path_ij = None

    def get_last_path_world(self) -> List[Tuple[float, float]]:
        """Convert the most recent A* grid path to world (x, y) coordinates."""
        if not self.last_path_ij:
            return []
        return [self.grid.grid_to_world(ix, iy) for ix, iy in self.last_path_ij]

    def sync_icp_correction(
        self,
        old_corr: Tuple[float, float, float],
        new_corr: Tuple[float, float, float],
    ) -> None:
        """Transform local occupancy grid and world-frame planner anchors by delta_T = T_new * T_old^-1."""
        self.grid.sync_icp_correction(old_corr, new_corr)
        self._astar_cache = None
        self._astar_cache_maps = None
        self.last_path_ij = None
        ox, oy, oth = float(old_corr[0]), float(old_corr[1]), float(old_corr[2])
        nx, ny, nth = float(new_corr[0]), float(new_corr[1]), float(new_corr[2])
        d_th = math.atan2(math.sin(nth - oth), math.cos(nth - oth))
        c_d = math.cos(d_th)
        s_d = math.sin(d_th)
        d_tx = nx - (c_d * ox - s_d * oy)
        d_ty = ny - (s_d * ox + c_d * oy)
        if abs(d_tx) <= 1e-4 and abs(d_ty) <= 1e-4 and abs(d_th) <= 1e-4:
            return

        if self._anchor_time is not None:
            ax, ay = self._anchor_x, self._anchor_y
            self._anchor_x = d_tx + c_d * ax - s_d * ay
            self._anchor_y = d_ty + s_d * ax + c_d * ay
            self._anchor_th = _normalize_angle(self._anchor_th + d_th)
        if self._virtual_obstacles:
            self._virtual_obstacles = [
                (d_tx + c_d * vx - s_d * vy, d_ty + s_d * vx + c_d * vy, exp_t)
                for (vx, vy, exp_t) in self._virtual_obstacles
            ]
        if self._last_escape_xy is not None:
            ex, ey = self._last_escape_xy
            self._last_escape_xy = (d_tx + c_d * ex - s_d * ey, d_ty + s_d * ex + c_d * ey)
        if self.last_subgoal is not None:
            sx, sy = self.last_subgoal
            self.last_subgoal = (d_tx + c_d * sx - s_d * sy, d_ty + s_d * sx + c_d * sy)
        if self._last_fwd_pose_dir is not None:
            self._last_fwd_pose_dir = math.atan2(
                math.sin(self._last_fwd_pose_dir + d_th), math.cos(self._last_fwd_pose_dir + d_th)
            )
        if self._side_pin_since is not None:
            px, py = self._side_pin_x, self._side_pin_y
            self._side_pin_x = d_tx + c_d * px - s_d * py
            self._side_pin_y = d_ty + s_d * px + c_d * py
        if self._escape_stall_xy is not None:
            ex, ey = self._escape_stall_xy
            self._escape_stall_xy = (d_tx + c_d * ex - s_d * ey, d_ty + s_d * ex + c_d * ey)
            self._escape_stall_th = _normalize_angle(self._escape_stall_th + d_th)
        if self._osc_hist:
            self._osc_hist = collections.deque(
                (
                    (
                        t_i,
                        d_tx + c_d * x_i - s_d * y_i,
                        d_ty + s_d * x_i + c_d * y_i,
                        _normalize_angle(th_i + d_th),
                        v_i,
                        w_i,
                    )
                    for (t_i, x_i, y_i, th_i, v_i, w_i) in self._osc_hist
                ),
                maxlen=self._osc_hist.maxlen,
            )

    @staticmethod
    def _scan_sector_clearances(scan_pts: Optional[np.ndarray]) -> Tuple[float, float, float, float]:
        """Return (front_corridor_min, left_min, right_min, rear_min) in meters."""
        if scan_pts is None or len(scan_pts) == 0:
            return 3.5, 3.5, 3.5, 3.5

        pts = np.asarray(scan_pts, dtype=np.float32)
        x = pts[:, 0]
        y = pts[:, 1]
        r = np.hypot(x, y)
        valid = np.isfinite(r) & (r >= 0.08) & (r <= 3.5)
        if not np.any(valid):
            return 3.5, 3.5, 3.5, 3.5

        xv, yv, rv = x[valid], y[valid], r[valid]
        ang = np.arctan2(yv, xv)

        # Front corridor closely matching TB3 half-width (0.089m + 1.6cm margin) + immediate front cone
        corridor = (xv > 0.0) & (xv < 0.85) & (np.abs(yv) <= 0.105)
        front_cone = np.abs(ang) <= math.radians(18.0)
        left = (ang > math.radians(24.0)) & (ang <= math.radians(95.0))
        right = (ang < -math.radians(24.0)) & (ang >= -math.radians(95.0))
        rear = np.abs(ang) >= math.radians(145.0)

        f_corr = float(np.min(xv[corridor])) if np.any(corridor) else 3.5
        f_cone = float(np.min(rv[front_cone])) if np.any(front_cone) else 3.5
        front_min = min(f_corr, f_cone)
        left_min = float(np.min(rv[left])) if np.any(left) else 3.5
        right_min = float(np.min(rv[right])) if np.any(right) else 3.5
        rear_min = float(np.min(rv[rear])) if np.any(rear) else 3.5
        return front_min, left_min, right_min, rear_min

    @staticmethod
    def _scan_lateral_and_min_clearances(
        scan_pts: Optional[np.ndarray],
        raw_ranges: Optional[Sequence[float]] = None,
    ) -> Tuple[float, float, float]:
        """Return (side_left_min, side_right_min, overall_min_lidar) including +/-95..135 deg axle flanks."""
        side_left = 3.5
        side_right = 3.5
        min_all = 3.5

        if scan_pts is not None and len(scan_pts) > 0:
            pts = np.asarray(scan_pts, dtype=np.float32)
            x = pts[:, 0]
            y = pts[:, 1]
            r = np.hypot(x, y)
            valid = np.isfinite(r) & (r >= 0.08) & (r <= 3.5)
            if np.any(valid):
                xv, yv, rv = x[valid], y[valid], r[valid]
                ang = np.arctan2(yv, xv)
                left_flank = (ang > math.radians(24.0)) & (ang <= math.radians(135.0))
                right_flank = (ang < -math.radians(24.0)) & (ang >= -math.radians(135.0))
                if np.any(left_flank):
                    side_left = float(np.min(rv[left_flank]))
                if np.any(right_flank):
                    side_right = float(np.min(rv[right_flank]))
                min_all = float(np.min(rv))

        if raw_ranges is not None and len(raw_ranges) > 0:
            rr = np.asarray(raw_ranges, dtype=np.float32)
            r_ok = np.isfinite(rr) & (rr >= 0.05) & (rr <= 3.5)
            if np.any(r_ok):
                min_all = min(min_all, float(np.min(rr[r_ok])))

        return side_left, side_right, min_all

    def _nearest_free_cell(
        self, hard_blocked: np.ndarray, target_ij: Tuple[int, int], max_radius_cells: int = 8
    ) -> Optional[Tuple[int, int]]:
        """Find nearest non-blocked cell to target_ij inside the grid."""
        gx = max(1, min(self.grid.n - 2, target_ij[0]))
        gy = max(1, min(self.grid.n - 2, target_ij[1]))
        if not hard_blocked[gx, gy]:
            return (gx, gy)

        best_ij = None
        best_d2 = 1e9
        for r in range(1, max_radius_cells + 1):
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    nx, ny = gx + di, gy + dj
                    if self.grid.in_bounds(nx, ny, margin=1) and not hard_blocked[nx, ny]:
                        d2 = di * di + dj * dj
                        if d2 < best_d2:
                            best_d2 = d2
                            best_ij = (nx, ny)
            if best_ij is not None:
                return best_ij
        return None

    def _nearest_outside_axial_core(
        self,
        hard_blocked: np.ndarray,
        axial_core_mask: np.ndarray,
        target_ij: Tuple[int, int],
        start_ij: Tuple[int, int],
        max_radius_cells: int = 16,
    ) -> Optional[Tuple[int, int]]:
        """Project an intermediate breadcrumb buried inside an axial sweep core onto the nearest clear side lane."""
        tx, ty = target_ij
        sx, sy = start_ij
        if (
            self.grid.in_bounds(tx, ty, margin=1)
            and (not hard_blocked[tx, ty])
            and (not bool(axial_core_mask[tx, ty]))
        ):
            return (tx, ty)
        x0 = max(1, tx - max_radius_cells)
        x1 = min(self.grid.n - 1, tx + max_radius_cells + 1)
        y0 = max(1, ty - max_radius_cells)
        y1 = min(self.grid.n - 1, ty + max_radius_cells + 1)
        if x0 >= x1 or y0 >= y1:
            return None
        free_sub = (~hard_blocked[x0:x1, y0:y1]) & (~axial_core_mask[x0:x1, y0:y1])
        if not np.any(free_sub):
            return None
        fx_i, fy_i = np.nonzero(free_sub)
        nx = fx_i + x0
        ny = fy_i + y0
        d2_goal = (nx - tx) ** 2 + (ny - ty) ** 2
        min_d2 = int(np.min(d2_goal))
        ties = np.nonzero(d2_goal == min_d2)[0]
        if len(ties) == 1:
            best_t = int(ties[0])
        else:
            d2_start = (nx[ties] - sx) ** 2 + (ny[ties] - sy) ** 2
            best_t = int(ties[int(np.argmin(d2_start))])
        return int(nx[best_t]), int(ny[best_t])

    def _project_into_grid(self, rx: float, ry: float, wx: float, wy: float) -> Tuple[int, int]:
        """Clip a distant waypoint onto the interior boundary of the rolling grid."""
        half = 0.5 * self.grid.size_m - 0.35
        dx = wx - rx
        dy = wy - ry
        scale = 1.0
        if abs(dx) > half:
            scale = min(scale, half / abs(dx))
        if abs(dy) > half:
            scale = min(scale, half / abs(dy))
        px = rx + dx * scale
        py = ry + dy * scale
        ix, iy = self.grid.world_to_grid(px, py)
        ix = max(1, min(self.grid.n - 2, ix))
        iy = max(1, min(self.grid.n - 2, iy))
        return ix, iy

    def _plan_topological_astar_deterministic(
        self,
        rx: float,
        ry: float,
        waypoint_list: list,
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        allow_shortcuts: bool,
        expansion_budget: int,
        fallback_expansion_budget: int,
        expansion_counter: List[int],
        camera_detour: bool = False,
    ) -> Tuple[Optional[List[Tuple[int, int]]], Optional[int]]:
        """Wall-clock-free deterministic topological A* using fixed expansion budgets."""
        if not waypoint_list:
            return None, None
        start_ij = self.grid.world_to_grid(rx, ry)
        m = len(waypoint_list)
        hard_flat = np.asarray(hard_blocked, dtype=bool).tobytes()
        soft_flat = _flat_costs(soft_cost)
        candidates = self._astar_candidates(rx, ry, waypoint_list, allow_shortcuts, m)

        astar_budget = self.deterministic_max_expansions_per_candidate
        axial_band_active = bool(
            self.enable_spatiotemporal_dynamic_control
            and getattr(self.grid, "_last_axial_band_active", False)
        )
        axial_core_mask = (
            getattr(self.grid, "_last_axial_core_mask", None) if axial_band_active else None
        )
        astar_hw = 1.25 if axial_band_active else 1.75
        free_search_r = max(10, int(round(0.80 / self.grid.res)))
        start_exp = expansion_counter[0]

        if allow_shortcuts:
            shortcut_cands = [idx for idx in candidates if idx < m - 2]
            trailing_cands = [idx for idx in candidates if idx >= m - 2]
            shortcut_exp = (
                max(1, int(round(expansion_budget * self.deterministic_shortcut_fraction)))
                if trailing_cands
                else expansion_budget
            )
            pass_a_det_groups = [
                (shortcut_cands, shortcut_exp),
                (trailing_cands, expansion_budget),
            ]
        else:
            pass_a_det_groups = [(candidates, expansion_budget)]

        blocked_top_candidates: List[int] = []
        path, idx = self._astar_pass_a_deterministic(
            rx, ry, waypoint_list, hard_blocked, soft_cost, start_ij, m, hard_flat, soft_flat,
            astar_budget, axial_core_mask, astar_hw, pass_a_det_groups, blocked_top_candidates,
            start_exp, expansion_counter, camera_detour,
        )
        if path is not None:
            return path, idx

        pass_b_limit = start_exp + expansion_budget + fallback_expansion_budget
        path, idx = self._astar_pass_b_deterministic(
            waypoint_list, hard_blocked, soft_cost, start_ij, hard_flat, soft_flat,
            astar_budget, astar_hw, blocked_top_candidates, pass_b_limit, expansion_counter,
        )
        if path is not None:
            return path, idx

        return self._astar_fallback_deterministic(
            rx, ry, waypoint_list, hard_blocked, soft_cost, start_ij, m, hard_flat, soft_flat,
            astar_budget, astar_hw, free_search_r, pass_b_limit, expansion_counter,
        )

    def _plan_topological_astar(
        self,
        rx: float,
        ry: float,
        waypoint_list: list,
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        allow_shortcuts: bool = True,
        deadline: Optional[float] = None,
        fallback_budget_sec: float = 0.004,
    ) -> Tuple[Optional[List[Tuple[int, int]]], Optional[int]]:
        """
        Evaluate breadcrumbs from earliest (closest to base camp, idx 0) up to latest,
        selecting the earliest safe reachable breadcrumb inside the local grid.
        Returns (grid_path, selected_stack_index) or (None, None).
        """
        if self.deterministic_astar_budget:
            counter = [0]
            res = self._plan_topological_astar_deterministic(
                rx, ry, waypoint_list, hard_blocked, soft_cost, allow_shortcuts,
                self.deterministic_max_expansions_total,
                self.deterministic_fallback_expansions,
                counter,
            )
            self.last_astar_expansions = counter[0]
            return res

        if not waypoint_list:
            return None, None

        start_ij = self.grid.world_to_grid(rx, ry)
        m = len(waypoint_list)
        hard_flat = np.asarray(hard_blocked, dtype=bool).tobytes()
        soft_flat = _flat_costs(soft_cost)

        candidates = self._astar_candidates(rx, ry, waypoint_list, allow_shortcuts, m)

        astar_budget = 10000
        axial_band_active = bool(
            self.enable_spatiotemporal_dynamic_control
            and getattr(self.grid, "_last_axial_band_active", False)
        )
        axial_core_mask = (
            getattr(self.grid, "_last_axial_core_mask", None) if axial_band_active else None
        )
        astar_hw = 1.25 if axial_band_active else 1.75
        free_search_r = max(10, int(round(0.80 / self.grid.res)))

        t_start = time.perf_counter()
        plan_deadline = deadline if deadline is not None else (t_start + 0.035)
        # Always grant fallback_budget_sec AFTER plan_deadline (previously max(plan_deadline, t_start+fb) ==
        # plan_deadline!)
        hard_deadline = plan_deadline + float(fallback_budget_sec)

        # Split Pass A into bounded-budget greedy shortcuts vs guaranteed-budget trailing breadcrumbs
        # so distant behind-wall shortcuts on RPi 4 CPU can never starve the nearest reachable waypoint.
        if allow_shortcuts:
            shortcut_cands = [idx for idx in candidates if idx < m - 2]
            trailing_cands = [idx for idx in candidates if idx >= m - 2]
            total_span = max(0.008, plan_deadline - t_start)
            shortcut_deadline = (
                t_start + 0.55 * total_span if trailing_cands else plan_deadline
            )
            pass_a_groups = [
                (shortcut_cands, shortcut_deadline),
                (trailing_cands, plan_deadline),
            ]
        else:
            pass_a_groups = [(candidates, plan_deadline)]

        # Pass A: Check candidates WITHOUT relaxing blocked goal cells first so a rock-buried
        # stack-top breadcrumb (m-1) does not lure the robot against the front face of debris
        # when an earlier trailing breadcrumb (m-2, m-3, ...) is clearly reachable.
        blocked_top_candidates: List[int] = []
        path, idx = self._astar_pass_a(
            rx, ry, waypoint_list, hard_blocked, soft_cost, start_ij, m, hard_flat, soft_flat, astar_budget,
            axial_core_mask, astar_hw, pass_a_groups, blocked_top_candidates
        )
        if path is not None:
            return path, idx

        # Pass B: Only if no unobstructed candidate succeeded, project nearest-free around stack-top
        path, idx = self._astar_pass_b(
            waypoint_list, hard_blocked, soft_cost, start_ij, hard_flat, soft_flat, astar_budget, astar_hw,
            plan_deadline, hard_deadline, blocked_top_candidates
        )
        if path is not None:
            return path, idx

        # Fallback: project strictly along recent trailing breadcrumbs (never blindly jump to idx 0 across walls)
        return self._astar_fallback(
            rx, ry, waypoint_list, hard_blocked, soft_cost, fallback_budget_sec, start_ij, m, hard_flat, soft_flat,
            astar_budget, astar_hw, free_search_r, hard_deadline
        )

    def _observed_chord(
        self, rx: float, ry: float, target: Tuple[int, int], hard: np.ndarray
    ) -> bool:
        """Visit every cell crossed from the actual axle to the cell centre, including corner neighbours."""
        grid = self.grid
        ix, iy = grid.world_to_grid(rx, ry)
        gx, gy = target
        x, y = rx / grid.res - grid.origin_ix, ry / grid.res - grid.origin_iy
        dx, dy = gx + .5 - x, gy + .5 - y
        sx, sy = (1 if dx >= 0 else -1), (1 if dy >= 0 else -1)

        def known(i: int, j: int) -> bool:
            return (grid.in_bounds(i, j) and not hard[i, j]
                    and .25 < float(grid.observed_free[i, j]) <= 1.)

        # The closed segment includes cells touched just at the starting edge or corner.
        xs = (round(x) - 1, round(x)) if abs(x - round(x)) < 1e-10 else (ix,)
        ys = (round(y) - 1, round(y)) if abs(y - round(y)) < 1e-10 else (iy,)
        if not all(known(i, j) for i in xs for j in ys):
            return False
        while known(ix, iy):
            if (ix, iy) == target:
                return True
            # Distance along the chord to the next vertical and horizontal grid lines.
            tx = (ix + (sx > 0) - x) / dx if ix != gx else math.inf
            ty = (iy + (sy > 0) - y) / dy if iy != gy else math.inf
            if abs(tx - ty) < 1e-10:
                if not known(ix + sx, iy) or not known(ix, iy + sy):
                    return False
                ix, iy = ix + sx, iy + sy
            elif tx < ty:
                ix += sx
            else:
                iy += sy
        return False

    def _observed_box_leg(
        self, rx: float, ry: float, path: List[Tuple[int, int]], hard: np.ndarray, soft: np.ndarray
    ) -> Optional[List[Tuple[int, int]]]:
        """Keep only a verified local detour, never the unobserved destination."""
        steps = max(2, int(round(self.lookahead_m / self.grid.res)))
        if len(path) <= steps + 1:
            return None
        leg = path[:steps + 1]
        seen = self.grid.observed_free
        if any(hard[pt] or not .25 < float(seen[pt]) <= 1. for pt in leg):
            return None
        target = self.grid.world_to_grid(*self._extract_safe_subgoal(leg, hard, soft))
        return leg if self._observed_chord(rx, ry, target, hard) else None

    def _astar_pass_a_deterministic(
        self,
        rx: float,
        ry: float,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        start_ij: Tuple[int, int],
        m: int,
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        axial_core_mask: Optional[Any],
        astar_hw: float,
        pass_a_det_groups: List[Tuple[List[int], int]],
        blocked_top_candidates: List[int],
        start_exp: int,
        counter: List[int],
        camera_detour: bool = False,
    ) -> _AstarResult:
        """Wall-clock-free deterministic Pass A using fixed expansion budgets."""
        observed_leg = None
        for grp_cands, grp_cum_budget in pass_a_det_groups:
            n_cands = len(grp_cands)
            grp_limit = start_exp + grp_cum_budget
            for c_i, idx in enumerate(grp_cands):
                rem_grp = grp_limit - counter[0]
                if rem_grp <= 0:
                    break
                wp = waypoint_list[idx]
                goal_ij = self.grid.world_to_grid(wp.x, wp.y)
                if not self.grid.in_bounds(goal_ij[0], goal_ij[1], margin=2):
                    continue
                if hard_blocked[goal_ij[0], goal_ij[1]]:
                    if idx == m - 1:
                        blocked_top_candidates.append(idx)
                    continue
                if (
                    axial_core_mask is not None
                    and idx > 0
                    and bool(axial_core_mask[goal_ij[0], goal_ij[1]])
                ):
                    side_goal = self._nearest_outside_axial_core(
                        hard_blocked, axial_core_mask, goal_ij, start_ij, max_radius_cells=16
                    )
                    if side_goal is not None:
                        goal_ij = side_goal

                rem_cands = max(1, n_cands - c_i)
                cand_budget = min(astar_budget, max(1, rem_grp // rem_cands))
                path, _cost = _astar_2d_counted(
                    hard_blocked, soft_cost, start_ij, goal_ij,
                    max_expansions=cand_budget, deadline=None,
                    heuristic_weight=astar_hw,
                    hard_flat=hard_flat, soft_flat=soft_flat,
                    expansion_counter=counter,
                )
                if path is None or len(path) == 0:
                    continue

                dist_euclid = wp.distance_to(rx, ry)
                if idx < m - 2 and dist_euclid > 0.70:
                    observed_hits = sum(1 for (px, py) in path if self.grid.observed_free[px, py] > 0.25)
                    obs_ratio = observed_hits / float(len(path))
                    path_len_m = len(path) * self.grid.res
                    is_deep_jump = (m - 1 - idx) > 5
                    min_obs = 0.80 if is_deep_jump else 0.65
                    max_stretch = (1.40 * dist_euclid + 0.45) if is_deep_jump else (1.75 * dist_euclid + 0.6)
                    if obs_ratio < min_obs or path_len_m > max_stretch:
                        if camera_detour and path_len_m <= max_stretch:
                            leg = self._observed_box_leg(rx, ry, path, hard_blocked, soft_cost)
                            if leg is not None:
                                observed_leg = leg
                        continue

                return path, idx
        # Do not send the robot back to a projection of a buried breadcrumb
        # when a verified short leg is available. None forbids pruning the stack.
        if blocked_top_candidates and observed_leg is not None:
            self.last_used_camera_leg = True
            return observed_leg, None
        return None, None

    def _astar_pass_b_deterministic(
        self,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        start_ij: Tuple[int, int],
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        astar_hw: float,
        blocked_top_candidates: List[int],
        pass_limit: int,
        counter: List[int],
    ) -> _AstarResult:
        """Wall-clock-free deterministic Pass B using remaining expansion budget."""
        for idx in blocked_top_candidates:
            rem = pass_limit - counter[0]
            if rem <= 0:
                break
            wp = waypoint_list[idx]
            goal_ij = self.grid.world_to_grid(wp.x, wp.y)
            free_goal = self._nearest_free_cell(
                hard_blocked, goal_ij, max_radius_cells=max(6, int(round(0.60 / self.grid.res)))
            )
            if free_goal is None:
                continue
            path, _cost = _astar_2d_counted(
                hard_blocked, soft_cost, start_ij, free_goal,
                max_expansions=min(astar_budget, rem), deadline=None,
                heuristic_weight=astar_hw,
                hard_flat=hard_flat, soft_flat=soft_flat,
                expansion_counter=counter,
            )
            if path is not None and len(path) > 0:
                return path, idx
        return None, None

    def _astar_fallback_deterministic(
        self,
        rx: float,
        ry: float,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        start_ij: Tuple[int, int],
        m: int,
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        astar_hw: float,
        free_search_r: int,
        pass_limit: int,
        counter: List[int],
    ) -> _AstarResult:
        """Wall-clock-free deterministic fallback using remaining expansion budget."""
        fallback_order = []
        for fi in (m - 2, m - 3, m - 5, m - 1):
            fi_clamped = max(0, fi)
            if fi_clamped not in fallback_order:
                fallback_order.append(fi_clamped)
        n_fb = len(fallback_order)
        for fb_i, fallback_idx in enumerate(fallback_order):
            rem = pass_limit - counter[0]
            if rem <= 0:
                break
            wp = waypoint_list[fallback_idx]
            proj_ij = self._project_into_grid(rx, ry, wp.x, wp.y)
            free_goal = self._nearest_free_cell(hard_blocked, proj_ij, max_radius_cells=free_search_r)
            if free_goal is None:
                continue
            rem_cands = max(1, n_fb - fb_i)
            cand_budget = min(astar_budget, max(1, rem // rem_cands))
            path, _ = _astar_2d_counted(
                hard_blocked, soft_cost, start_ij, free_goal,
                max_expansions=cand_budget, deadline=None,
                heuristic_weight=astar_hw,
                hard_flat=hard_flat, soft_flat=soft_flat,
                expansion_counter=counter,
            )
            if path is not None and len(path) > 0:
                return path, fallback_idx
        return None, None

    def _astar_candidates(
        self,
        rx: float,
        ry: float,
        waypoint_list: List[Any],
        allow_shortcuts: bool,
        m: int,
    ) -> List[int]:
        """Breadcrumb indices to try: the last four, newest first, without shortcuts; else nearby ones, oldest first."""
        if not allow_shortcuts:
            # Stay within the trailing four during cooldown.
            candidates = sorted({max(0, m - 1 - k) for k in range(min(4, m))}, reverse=True)
            tail = waypoint_list[-1]
            if tail.distance_to(rx, ry) < 0.75 and not self._breadcrumb_visible(rx, ry, tail):
                for idx in reversed(candidates[1:]):
                    wp = waypoint_list[idx]
                    if (wp.distance_to(tail.x, tail.y) < 0.35
                            and wp.distance_to(rx, ry) < 0.75 and self._breadcrumb_visible(rx, ry, wp)):
                        candidates.remove(idx)
                        candidates.insert(0, idx)
                        break
        else:
            # Sample candidate indices preferring earliest breadcrumbs in local box
            in_box_indices: List[int] = []
            for idx, wp in enumerate(waypoint_list):
                if wp.distance_to(rx, ry) <= self.shortcut_rejoin_dist_m:
                    ix, iy = self.grid.world_to_grid(wp.x, wp.y)
                    if self.grid.in_bounds(ix, iy, margin=2):
                        in_box_indices.append(idx)

            # Ensure immediate trailing breadcrumbs (m-2, m-1) inside the grid are always eligible
            # even when shortcut_rejoin_dist_m is conservatively small on physical robots.
            for t_idx in (m - 2, m - 1):
                if 0 <= t_idx < m and t_idx not in in_box_indices:
                    tix, tiy = self.grid.world_to_grid(waypoint_list[t_idx].x, waypoint_list[t_idx].y)
                    if self.grid.in_bounds(tix, tiy, margin=2):
                        in_box_indices.append(t_idx)
            in_box_indices = sorted(set(in_box_indices))

            # Evaluate at most ~8 spread candidates starting from earliest index
            if len(in_box_indices) > 8:
                sampled = [in_box_indices[0]]
                step = max(1, len(in_box_indices) // 6)
                sampled.extend(in_box_indices[1:-1:step])
                if m - 2 in in_box_indices:
                    sampled.append(m - 2)
                sampled.append(in_box_indices[-1])
                candidates = sorted(set(sampled))
            else:
                candidates = in_box_indices
        # After a local shortcut only home and the selected breadcrumb may remain.
        # Finish that short leg before reversing direction toward a distant home.
        if allow_shortcuts and candidates == [0, 1] and m == 2 and not self.grid._last_axial_band_active:
            home, tail = waypoint_list
            opposing = (home.x - rx) * (tail.x - rx) + (home.y - ry) * (tail.y - ry) < 0.0
            if (opposing and tail.distance_to(rx, ry) < min(1.35, home.distance_to(rx, ry))
                    and self._breadcrumb_visible(rx, ry, tail)):
                candidates.reverse()
        return candidates

    def _astar_pass_a(
        self,
        rx: float,
        ry: float,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        start_ij: Tuple[int, int],
        m: int,
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        axial_core_mask: Optional[Any],
        astar_hw: float,
        pass_a_groups: List[Tuple[List[int], float]],
        blocked_top_candidates: List[int],
    ) -> _AstarResult:
        """Pass A: first A* path to a free-goal candidate past the room-cut guard; blocked stack top kept for pass B."""
        for grp_cands, grp_deadline in pass_a_groups:
            n_cands = len(grp_cands)
            for c_i, idx in enumerate(grp_cands):
                t_now = time.perf_counter()
                if t_now > grp_deadline:
                    break
                wp = waypoint_list[idx]
                goal_ij = self.grid.world_to_grid(wp.x, wp.y)
                if not self.grid.in_bounds(goal_ij[0], goal_ij[1], margin=2):
                    continue
                if hard_blocked[goal_ij[0], goal_ij[1]]:
                    if idx == m - 1:
                        blocked_top_candidates.append(idx)
                    continue
                # If an intermediate breadcrumb (idx > 0) sits directly inside an active axial
                # sweep core, project it laterally to the nearest clear side-lane cell so A*
                # stays fast (<3 ms) and guides smoothly parallel to the rail without diving in.
                if (
                    axial_core_mask is not None
                    and idx > 0
                    and bool(axial_core_mask[goal_ij[0], goal_ij[1]])
                ):
                    side_goal = self._nearest_outside_axial_core(
                        hard_blocked, axial_core_mask, goal_ij, start_ij, max_radius_cells=16
                    )
                    if side_goal is not None:
                        goal_ij = side_goal

                rem_cands = max(1, n_cands - c_i)
                cand_slice = max(0.004, (grp_deadline - t_now) / float(rem_cands))
                cand_deadline = min(grp_deadline, t_now + cand_slice)
                path, _cost = astar_2d(
                    hard_blocked, soft_cost, start_ij, goal_ij,
                    max_expansions=astar_budget, deadline=cand_deadline,
                    heuristic_weight=astar_hw,
                    hard_flat=hard_flat, soft_flat=soft_flat,
                )
                if path is None or len(path) == 0:
                    continue

                # Guard against cutting across unscanned or walled indoor rooms
                dist_euclid = wp.distance_to(rx, ry)
                if idx < m - 2 and dist_euclid > 0.70:
                    observed_hits = sum(1 for (px, py) in path if self.grid.observed_free[px, py] > 0.25)
                    obs_ratio = observed_hits / float(len(path))
                    path_len_m = len(path) * self.grid.res
                    is_deep_jump = (m - 1 - idx) > 5
                    min_obs = 0.80 if is_deep_jump else 0.65
                    max_stretch = (1.40 * dist_euclid + 0.45) if is_deep_jump else (1.75 * dist_euclid + 0.6)
                    if obs_ratio < min_obs or path_len_m > max_stretch:
                        continue

                return path, idx
        return None, None

    def _astar_pass_b(
        self,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        start_ij: Tuple[int, int],
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        astar_hw: float,
        plan_deadline: float,
        hard_deadline: float,
        blocked_top_candidates: List[int],
    ) -> _AstarResult:
        """Pass B: A* to the free cell nearest each blocked stack-top candidate; the first non-empty path."""
        pass_b_deadline = max(plan_deadline, hard_deadline)
        for idx in blocked_top_candidates:
            if time.perf_counter() > pass_b_deadline:
                break
            wp = waypoint_list[idx]
            goal_ij = self.grid.world_to_grid(wp.x, wp.y)
            free_goal = self._nearest_free_cell(
                hard_blocked, goal_ij, max_radius_cells=max(6, int(round(0.60 / self.grid.res)))
            )
            if free_goal is None:
                continue
            path, _cost = astar_2d(
                hard_blocked, soft_cost, start_ij, free_goal,
                max_expansions=astar_budget, deadline=pass_b_deadline,
                heuristic_weight=astar_hw,
                hard_flat=hard_flat, soft_flat=soft_flat,
            )
            if path is not None and len(path) > 0:
                return path, idx
        return None, None

    def _astar_fallback(
        self,
        rx: float,
        ry: float,
        waypoint_list: List[Any],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
        fallback_budget_sec: float,
        start_ij: Tuple[int, int],
        m: int,
        hard_flat: Sequence[int],
        soft_flat: Sequence[float],
        astar_budget: int,
        astar_hw: float,
        free_search_r: int,
        hard_deadline: float,
    ) -> _AstarResult:
        """Fallback: A* toward breadcrumbs m-2, m-3, m-5, m-1 projected into the grid; else (None, None)."""
        fallback_order = []
        for fi in (m - 2, m - 3, m - 5, m - 1):
            fi_clamped = max(0, fi)
            if fi_clamped not in fallback_order:
                fallback_order.append(fi_clamped)
        fb_deadline = max(hard_deadline, time.perf_counter() + float(fallback_budget_sec))
        for fallback_idx in fallback_order:
            if time.perf_counter() > fb_deadline:
                break
            wp = waypoint_list[fallback_idx]
            proj_ij = self._project_into_grid(rx, ry, wp.x, wp.y)
            free_goal = self._nearest_free_cell(hard_blocked, proj_ij, max_radius_cells=free_search_r)
            if free_goal is None:
                continue
            path, _ = astar_2d(
                hard_blocked, soft_cost, start_ij, free_goal,
                max_expansions=astar_budget, deadline=fb_deadline,
                heuristic_weight=astar_hw,
                hard_flat=hard_flat, soft_flat=soft_flat,
            )
            if path is not None and len(path) > 0:
                return path, fallback_idx

        return None, None

    def _segment_is_clear(
        self,
        p0: Tuple[int, int],
        p1: Tuple[int, int],
        hard_blocked: np.ndarray,
        soft_cost: Optional[np.ndarray] = None,
        max_soft: float = 1e9,
        allow_soft_descent: bool = False,
        axial_core_mask: Optional[np.ndarray] = None,
    ) -> bool:
        """Check whether straight line between two grid cells avoids hard_blocked (and soft halos)."""
        x0, y0 = p0
        x1, y1 = p1
        steps = max(2, int(math.ceil(2.0 * max(abs(x1 - x0), abs(y1 - y0)))))
        in_high_soft = False
        prev_soft = max_soft
        if allow_soft_descent and soft_cost is not None and self.grid.in_bounds(x0, y0):
            s0 = float(soft_cost[x0, y0])
            if s0 > max_soft:
                in_high_soft = True
                prev_soft = s0
        for s in range(1, steps + 1):
            t = s / float(steps)
            ix = int(round(x0 + t * (x1 - x0)))
            iy = int(round(y0 + t * (y1 - y0)))
            if not self.grid.in_bounds(ix, iy):
                return False
            if hard_blocked[ix, iy]:
                return False
            if s >= 2:
                if axial_core_mask is not None and bool(axial_core_mask[ix, iy]):
                    return False
                if soft_cost is not None:
                    sv = float(soft_cost[ix, iy])
                    if in_high_soft:
                        if sv > max(max_soft, prev_soft + 1e-3):
                            return False
                        prev_soft = min(prev_soft, sv)
                        if sv <= max_soft:
                            in_high_soft = False
                    elif sv > max_soft:
                        return False
        return True

    def _extract_safe_subgoal(
        self,
        path_ij: List[Tuple[int, int]],
        hard_blocked: np.ndarray,
        soft_cost: np.ndarray,
    ) -> Tuple[float, float]:
        """Pick farthest line-of-sight lookahead cell on A* path so chords never clip obstacle bends."""
        look_cells = max(2, int(round(self.lookahead_m / self.grid.res)))
        max_k = min(look_cells, len(path_ij) - 1)
        start_ij = path_ij[0]
        use_soft_descent = bool(getattr(self.grid, "_last_axial_band_active", False))
        axial_core_mask = (
            getattr(self.grid, "_last_axial_core_mask", None) if use_soft_descent else None
        )

        # Inside axial sweep band (or when the immediate next A* step grazes the core edge):
        # aim directly at the earliest clear cell outside the sweep core so the robot
        # exits laterally instead of falling through to Loop 2 (hard_blocked only) and
        # cutting a long diagonal chord across the sweep rail.
        if (
            axial_core_mask is not None
            and self.grid.in_bounds(start_ij[0], start_ij[1])
            and (
                bool(axial_core_mask[start_ij[0], start_ij[1]])
                or (
                    len(path_ij) > 1
                    and self.grid.in_bounds(path_ij[1][0], path_ij[1][1])
                    and bool(axial_core_mask[path_ij[1][0], path_ij[1][1]])
                )
            )
        ):
            for k in range(2, max_k + 1):
                px_k, py_k = path_ij[k]
                if (
                    (not bool(axial_core_mask[px_k, py_k]))
                    and self._segment_is_clear(start_ij, path_ij[k], hard_blocked)
                ):
                    return self.grid.grid_to_world(px_k, py_k)

        # Prefer farthest chord that stays clear of both hard_blocked and close soft shoulders
        for k in range(max_k, 1, -1):
            if self._segment_is_clear(
                start_ij,
                path_ij[k],
                hard_blocked,
                soft_cost=soft_cost,
                max_soft=3.6,
                allow_soft_descent=use_soft_descent,
                axial_core_mask=axial_core_mask,
            ):
                return self.grid.grid_to_world(path_ij[k][0], path_ij[k][1])

        # Tight pinch: accept farthest straight segment free of hard_blocked
        for k in range(max_k, 0, -1):
            if self._segment_is_clear(start_ij, path_ij[k], hard_blocked):
                return self.grid.grid_to_world(path_ij[k][0], path_ij[k][1])

        sub_ij = path_ij[min(2, len(path_ij) - 1)]
        return self.grid.grid_to_world(sub_ij[0], sub_ij[1])

    def step(
        self,
        rx: float,
        ry: float,
        rth: float,
        waypoint_stack,
        start_pose,
        scan_pts: Optional[np.ndarray],
        v_max: float,
        w_max: float,
        now_sec: float,
        wp_reach_radius: float,
        docking_dist_th: float,
        raw_ranges: Optional[Sequence[float]] = None,
        semantic_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        semantic_hazards: Optional[Sequence[Tuple[float, float, float]]] = None,
        dynamic_obstacles: Optional[Sequence[object]] = None,
        cbf_intervened: bool = False,
        cbf_max_slack: float = 0.0,
        cbf_singularity: float = 0.0,
        applied_v: Optional[float] = None,
        applied_w: Optional[float] = None,
        map_scan: Optional[Tuple[Optional[np.ndarray], Optional[np.ndarray], Tuple[float, float]]] = None,
    ) -> Tuple[str, float, float, Optional[Tuple[float, float]]]:
        """Run an ordinary tick with the original scan and waypoint interface."""
        return self.step_with_camera_detour(
            rx, ry, rth, waypoint_stack, start_pose, scan_pts, v_max, w_max, now_sec,
            wp_reach_radius, docking_dist_th, raw_ranges, semantic_obstacles, semantic_hazards,
            dynamic_obstacles, cbf_intervened, cbf_max_slack, cbf_singularity, applied_v, applied_w,
            map_scan, camera_detour_goal=None,
        )

    def step_with_camera_detour(
        self,
        rx: float,
        ry: float,
        rth: float,
        waypoint_stack,
        start_pose,
        scan_pts: Optional[np.ndarray],
        v_max: float,
        w_max: float,
        now_sec: float,
        wp_reach_radius: float,
        docking_dist_th: float,
        raw_ranges: Optional[Sequence[float]] = None,
        semantic_obstacles: Optional[Sequence[Tuple[float, float, float]]] = None,
        semantic_hazards: Optional[Sequence[Tuple[float, float, float]]] = None,
        dynamic_obstacles: Optional[Sequence[object]] = None,
        cbf_intervened: bool = False,
        cbf_max_slack: float = 0.0,
        cbf_singularity: float = 0.0,
        applied_v: Optional[float] = None,
        applied_w: Optional[float] = None,
        map_scan: Optional[Tuple[Optional[np.ndarray], Optional[np.ndarray], Tuple[float, float]]] = None,
        *,
        camera_detour_goal: Optional[Tuple[float, float]],
    ) -> Tuple[str, float, float, Optional[Tuple[float, float]]]:
        """
        Run one control tick for Proposed Layer-2 backtracking.

        map_scan: points, beam directions and LiDAR of the scan for the grid map, in the robot frame of this tick. The
        clearances that slow down and stop the robot keep using scan_pts, for which their limits were set (#141).

        Returns (status_tag, v_cmd, w_cmd, subgoal_xy):
          - status_tag == "ARRIVED": ready for handover/mission complete logic.
          - status_tag == "ESCAPE": executing reverse/pivot unstuck escape.
          - status_tag == "ASTAR_TRACK": tracking A* subgoal smoothly.
          - status_tag == "ROTATE_ALIGN": large heading alignment turn in place.
        """
        self.last_used_camera_leg = False
        map_pts, ray_angles, lidar = map_scan if map_scan is not None else (scan_pts, None, (0.0, 0.0))
        self._visibility_scan = map_pts
        self._visibility_heading = rth
        self.grid.update_scan(rx, ry, rth, map_pts, raw_ranges=raw_ranges, ray_angles=ray_angles, lidar=lidar)
        front_min, left_min, right_min, rear_min = self._scan_sector_clearances(scan_pts)
        side_left_min, side_right_min, min_lidar_dist = self._scan_lateral_and_min_clearances(
            scan_pts, raw_ranges=raw_ranges
        )
        eff_left = min(left_min, side_left_min)
        eff_right = min(right_min, side_right_min)
        side_min = min(eff_left, eff_right)
        self.last_clearances = (front_min, left_min, right_min, rear_min)
        self.last_min_lidar_dist = float(min_lidar_dist)
        self.last_used_tight_pass = False
        self.last_escape_escalated = False

        # Pop already reached breadcrumbs or earlier loop-closure breadcrumbs within 0.55m
        # (non-destructive for distant shortcuts: only prune once physically reached)
        res = self._step_prune_reached(rx, ry, waypoint_stack, start_pose, wp_reach_radius, docking_dist_th)
        if res is not None:
            return res

        # 1. Watchdog, Lateral-Pin / CBF-Lock & Oscillation Unstuck Detector
        stuck_by_disp, stuck_by_contact, side_pin_dur, stuck_by_side_pin = self._step_stuck_detectors(
            rx, ry, now_sec, cbf_max_slack, cbf_singularity, front_min, side_min, rth=rth
        )

        # Rolling oscillation detector (catches 0.18 m / 1-2 s back-and-forth or +/-w limit cycles within 3-4 s)
        stuck_by_oscillation, osc_elapsed, bbox_span, v_reversals, w_reversals = self._step_oscillation(
            rx, ry, rth, now_sec, cbf_intervened, applied_v, applied_w, side_min
        )

        any_stuck = stuck_by_disp or stuck_by_contact or stuck_by_side_pin or stuck_by_oscillation

        if now_sec >= self._escape_until and any_stuck:
            self._step_trigger_escape(
                rx, ry, rth, waypoint_stack, now_sec, front_min, eff_left, eff_right, side_min, stuck_by_disp,
                stuck_by_contact, stuck_by_side_pin, stuck_by_oscillation, rear_min=rear_min
            )

        if now_sec < self._escape_until:
            return self._step_escape(
                rx, ry, rth, waypoint_stack, v_max, w_max, now_sec, applied_v, applied_w, front_min, rear_min, eff_left,
                eff_right, side_min
            )

        self._step_update_mode(now_sec, side_pin_dur, osc_elapsed, bbox_span, v_reversals, w_reversals)

        # 2. Rolling 2D A* + Topological Breadcrumb Shortcut (2-pass adaptive inflation)
        wp_list, allow_shortcuts, path_ij, chosen_idx, hard_blocked, soft_cost = self._step_plan_path(
            rx, ry, waypoint_stack, now_sec, semantic_obstacles, semantic_hazards, dynamic_obstacles,
            camera_detour_goal=camera_detour_goal,
        )

        # Prune immediate rock-buried breadcrumbs when a downstream WP is already safely targeted
        self._step_prune_buried(rx, ry, waypoint_stack, chosen_idx, hard_blocked)

        # Extract line-of-sight safe lookahead subgoal (prevents corner-cutting into rock shoulders)
        if path_ij is not None and len(path_ij) > 0:
            self._consec_astar_fail = 0
            self._fallback_turn_dir = None
            sub_x, sub_y = self._extract_safe_subgoal(path_ij, hard_blocked, soft_cost)
        else:
            return self._step_astar_failed(
                rx, ry, rth, v_max, w_max, now_sec, front_min, left_min, right_min, rear_min, eff_left, eff_right,
                wp_list, allow_shortcuts
            )

        self.last_subgoal = (sub_x, sub_y)

        # 3. Safe Subgoal Tracking Control (Never forces v >= 0.08 into obstacles)
        return self._step_track_subgoal(
            rx, ry, rth, v_max, w_max, front_min, left_min, right_min, rear_min, sub_x, sub_y,
            eff_left=eff_left, eff_right=eff_right
        )

    def _breadcrumb_visible(self, rx: float, ry: float, wp: Any) -> bool:
        """Require observed free space along the chord and an obstacle-free footprint.

        Where the robot already stands on wp the free space need not have been seen, only nothing in the way: its body
        fills the way there. Where fewer than 20 LiDAR points come back, in a hall or in front of a tunnel, no free
        space is ever drawn, and the robot circled on the spot it had to reach until the time was up (#143).
        """
        grid = self.grid
        dx, dy = wp.x - rx, wp.y - ry
        standing = math.hypot(dx, dy) <= STANDS_ON_M
        if not grid.initialized:
            return standing
        steps = max(1, math.ceil(math.hypot(dx, dy) / (0.5 * grid.res)))
        k = np.arange(steps + 1)
        ix = np.floor((rx + dx * k / steps) / grid.res).astype(np.int64) - grid.origin_ix
        iy = np.floor((ry + dy * k / steps) / grid.res).astype(np.int64) - grid.origin_iy
        foot = grid.hard_footprint          # (cells, 2), the robot's own cell included
        lo_x, lo_y = foot.min(axis=0)
        hi_x, hi_y = foot.max(axis=0)
        if ix.min() + lo_x < 0 or ix.max() + hi_x >= grid.n or iy.min() + lo_y < 0 or iy.max() + hi_y >= grid.n:
            return False
        line = np.unique(ix * grid.n + iy)
        # occ >= 0.35, exact: float32(0.35) lies just below 0.35, and numpy 1 would round the limit to it in an array.
        if (grid.occ.reshape(-1)[line[:, None] + (foot[:, 0] * grid.n + foot[:, 1])] > np.float32(0.35)).any():
            return False
        if standing or (grid.observed_free.reshape(-1)[line] > 0.25).all():
            return True
        # Ray carving starts at 6% of range and uses discrete samples. A current
        # scan ray through the target cell can confirm the gaps between samples.
        pts = self._visibility_scan
        if pts is None or not len(pts):
            return False
        bearing = math.atan2(dy, dx) - self._visibility_heading
        c, s = math.cos(bearing), math.sin(bearing)
        along = pts[:, 0] * c + pts[:, 1] * s
        across = np.abs(pts[:, 1] * c - pts[:, 0] * s)
        distance = math.hypot(dx, dy)
        rays = (along > 0) & (across * distance <= 0.5 * grid.res * along)
        return bool(np.any(rays) and np.min(along[rays]) >= distance)

    def _step_prune_reached(
        self,
        rx: float,
        ry: float,
        waypoint_stack: Any,
        start_pose: Any,
        wp_reach_radius: float,
        docking_dist_th: float,
    ) -> Optional[_StepResult]:
        """Pop reached breadcrumbs (an empty stack gets the start pose); the ARRIVED result once home, else None."""
        reach_prune = max(0.35, wp_reach_radius)
        if len(waypoint_stack) > 1:
            # Check if we physically arrived within 0.55m of any earlier waypoint
            best_reached_idx = None
            for idx in range(len(waypoint_stack) - 1):
                wp = waypoint_stack[idx]
                if wp.distance_to(rx, ry) < 0.55 and self._breadcrumb_visible(rx, ry, wp):
                    best_reached_idx = idx
                    break
            if best_reached_idx is not None:
                while len(waypoint_stack) - 1 > best_reached_idx:
                    waypoint_stack.pop()
                self.shortcut_count += 1
        while (len(waypoint_stack) > 1 and waypoint_stack[-1].distance_to(rx, ry) < reach_prune
               and self._breadcrumb_visible(rx, ry, waypoint_stack[-1])):
            waypoint_stack.pop()

        if start_pose is not None:
            dist_home = start_pose.distance_to(rx, ry)
            near_home = (len(waypoint_stack) <= 2 and dist_home <= max(docking_dist_th, wp_reach_radius))
            if (near_home or dist_home <= 0.28) and self._breadcrumb_visible(rx, ry, start_pose):
                self.planner_mode = "NORMAL"
                self.last_stuck_reason = "NONE"
                self._osc_hist.clear()
                self._side_pin_since = None
                return "ARRIVED", 0.0, 0.0, (start_pose.x, start_pose.y)

        if len(waypoint_stack) == 0:
            if start_pose is not None:
                waypoint_stack.append(start_pose)
            else:
                self.planner_mode = "NORMAL"
                self.last_stuck_reason = "NONE"
                return "ARRIVED", 0.0, 0.0, None
        return None

    def _step_stuck_detectors(
        self,
        rx: float,
        ry: float,
        now_sec: float,
        cbf_max_slack: float,
        cbf_singularity: float,
        front_min: float,
        side_min: float,
        rth: Optional[float] = None,
    ) -> Tuple[bool, bool, float, bool]:
        """Watchdog, front-contact and side-pin / CBF-lock timers; the displacement, contact and side-pin verdicts."""
        if self._anchor_time is None:
            self._anchor_time = now_sec
            self._anchor_x = rx
            self._anchor_y = ry
            self._anchor_th = float(rth) if rth is not None else 0.0

        if front_min < 0.165:
            if self._front_block_since is None:
                self._front_block_since = now_sec
        else:
            self._front_block_since = None

        stuck_by_disp = False
        if (now_sec - self._anchor_time) >= self.unstuck_window_sec:
            disp_m = math.hypot(rx - self._anchor_x, ry - self._anchor_y)
            yaw_progress = (
                abs(_normalize_angle(float(rth) - self._anchor_th))
                if rth is not None
                else 0.0
            )
            rotating_cleanly = self._in_rotate_align and yaw_progress >= 0.45
            if disp_m < self.unstuck_min_disp_m and not rotating_cleanly:
                stuck_by_disp = True
            self._anchor_time = now_sec
            self._anchor_x = rx
            self._anchor_y = ry
            if rth is not None:
                self._anchor_th = float(rth)

        stuck_by_contact = (
            self._front_block_since is not None
            and (now_sec - self._front_block_since) >= 0.45
        )

        # Lateral proximity / CBF-lock sustained pin detector (resets on >= 0.24 m real progress)
        cbf_locked = (float(cbf_max_slack) > 0.003) or (float(cbf_singularity) > 0.25)
        if now_sec >= self._escape_until:
            if (side_min < 0.145) or cbf_locked:
                if self._side_pin_since is None:
                    self._side_pin_since = now_sec
                    self._side_pin_x = rx
                    self._side_pin_y = ry
                    self._side_pin_far = 0.0
                else:
                    pin_disp = math.hypot(rx - self._side_pin_x, ry - self._side_pin_y)
                    if pin_disp >= 0.24:
                        self._side_pin_since = now_sec
                        self._side_pin_x = rx
                        self._side_pin_y = ry
                        self._side_pin_far = 0.0
                    elif pin_disp >= self._side_pin_far + 0.03:
                        # #53: 3 cm of new ground restarts the pin time: a steady creep down to 1 cm/s (1.2 cm/s under
                        # a CBF lock, below the 4.5 s watchdog's 1.3 cm/s) is progress; rocking inside its first swing
                        # gains none and still pins
                        self._side_pin_since = now_sec
                        self._side_pin_far = pin_disp
            else:
                self._side_pin_since = None

        side_pin_dur = (now_sec - self._side_pin_since) if self._side_pin_since is not None else 0.0
        side_pin_thresh = 2.5 if cbf_locked else 3.0
        stuck_by_side_pin = (
            self._side_pin_since is not None
            and side_pin_dur >= side_pin_thresh
            and math.hypot(rx - self._side_pin_x, ry - self._side_pin_y) < 0.22
        )
        return stuck_by_disp, stuck_by_contact, side_pin_dur, stuck_by_side_pin

    def _step_oscillation(
        self,
        rx: float,
        ry: float,
        rth: float,
        now_sec: float,
        cbf_intervened: bool,
        applied_v: Optional[float],
        applied_w: Optional[float],
        side_min: float,
    ) -> Tuple[bool, float, float, int, int]:
        """Rolling 2.5-4 s window of pose, v and w; the back-and-forth or yaw limit-cycle verdict and its statistics."""
        stuck_by_oscillation = False
        osc_elapsed = 0.0
        bbox_span = 0.0
        v_reversals = 0
        w_reversals = 0
        if now_sec >= self._escape_until:
            osc_win = min(4.0, max(2.5, self.unstuck_window_sec))
            if self._osc_hist and now_sec < self._osc_hist[-1][0]:
                self._osc_hist.clear()
            if applied_v is not None:
                v_sig = float(applied_v)
            elif self._osc_hist:
                dt_o = now_sec - self._osc_hist[-1][0]
                if dt_o > 1e-3:
                    dx_o = rx - self._osc_hist[-1][1]
                    dy_o = ry - self._osc_hist[-1][2]
                    v_sig = (dx_o * math.cos(rth) + dy_o * math.sin(rth)) / dt_o
                else:
                    v_sig = 0.0
            else:
                v_sig = 0.0
            if applied_w is not None:
                w_sig = float(applied_w)
            elif self._osc_hist:
                dt_o = now_sec - self._osc_hist[-1][0]
                w_sig = (_normalize_angle(rth - self._osc_hist[-1][3]) / dt_o) if dt_o > 1e-3 else 0.0
            else:
                w_sig = 0.0
            self._osc_hist.append((now_sec, rx, ry, rth, v_sig, w_sig))
            while len(self._osc_hist) > 2 and (now_sec - self._osc_hist[0][0]) > osc_win:
                self._osc_hist.popleft()

            if len(self._osc_hist) >= 8:
                osc_elapsed = now_sec - self._osc_hist[0][0]
                if osc_elapsed >= 1.5:
                    xs_h = [item[1] for item in self._osc_hist]
                    ys_h = [item[2] for item in self._osc_hist]
                    net_disp = math.hypot(xs_h[-1] - xs_h[0], ys_h[-1] - ys_h[0])
                    bbox_span = math.hypot(max(xs_h) - min(xs_h), max(ys_h) - min(ys_h))
                    cum_path = 0.0
                    cum_yaw = 0.0
                    prev_v_s = 0
                    prev_w_s = 0
                    for idx_h in range(len(self._osc_hist)):
                        _, hx, hy, hth, hv, hw = self._osc_hist[idx_h]
                        if idx_h > 0:
                            _, px, py, pth, _, _ = self._osc_hist[idx_h - 1]
                            cum_path += math.hypot(hx - px, hy - py)
                            cum_yaw += abs(_normalize_angle(hth - pth))
                        vs = 1 if hv > 0.015 else (-1 if hv < -0.015 else 0)
                        if vs != 0:
                            if prev_v_s != 0 and vs != prev_v_s:
                                v_reversals += 1
                            prev_v_s = vs
                        ws = 1 if hw > 0.12 else (-1 if hw < -0.12 else 0)
                        if ws != 0:
                            if prev_w_s != 0 and ws != prev_w_s:
                                w_reversals += 1
                            prev_w_s = ws

                    if osc_elapsed >= 2.5:
                        osc_recip = (
                            cum_path >= 0.22
                            and bbox_span <= 0.26
                            and (net_disp < 0.35 * cum_path or v_reversals >= 2)
                        )
                        osc_yaw = (
                            bbox_span <= 0.24
                            and (
                                w_reversals >= 3
                                or (
                                    w_reversals >= 2
                                    and (side_min < 0.16 or bool(cbf_intervened) or v_reversals >= 2)
                                )
                            )
                            and (cum_yaw >= 0.50 or v_reversals >= 2)
                        )
                        stuck_by_oscillation = osc_recip or osc_yaw
        return stuck_by_oscillation, osc_elapsed, bbox_span, v_reversals, w_reversals

    def _step_trigger_escape(
        self,
        rx: float,
        ry: float,
        rth: float,
        waypoint_stack: Any,
        now_sec: float,
        front_min: float,
        eff_left: float,
        eff_right: float,
        side_min: float,
        stuck_by_disp: bool,
        stuck_by_contact: bool,
        stuck_by_side_pin: bool,
        stuck_by_oscillation: bool,
        rear_min: float = 3.5,
    ) -> None:
        """Start an escape: stuck reason, virtual barrier if open ahead, turn side, reverse and escape timing."""
        if stuck_by_oscillation:
            self.last_stuck_reason = "OSCILLATION"
        elif stuck_by_side_pin:
            self.last_stuck_reason = "SIDE_PIN"
        elif stuck_by_contact:
            self.last_stuck_reason = "FRONT_CONTACT"
        else:
            self.last_stuck_reason = "DISP"

        self._virtual_obstacles = [vo for vo in self._virtual_obstacles if vo[2] > now_sec]
        if (self._last_escape_xy is not None
                and math.hypot(rx - self._last_escape_xy[0], ry - self._last_escape_xy[1]) < 0.35):
            self._repeat_escape_count += 1
        else:
            self._repeat_escape_count = 0
        self._last_escape_xy = (rx, ry)

        # Infer a temporary virtual barrier ahead only when 2D LiDAR is genuinely open
        # (e.g. sub-LiDAR plinth), never inside a narrow visible rock/wall gap (<0.50m total width).
        is_narrow_pinch = (eff_left + eff_right) < 0.50 or side_min < 0.20
        if stuck_by_disp and front_min >= 0.26 and not is_narrow_pinch:
            block_dir = self._last_fwd_pose_dir if self._last_fwd_pose_dir is not None else rth
            cos_d = math.cos(block_dir)
            sin_d = math.sin(block_dir)
            ttl = now_sec + 9.0
            self._virtual_obstacles.append(
                (rx + 0.19 * cos_d, ry + 0.19 * sin_d, ttl)
            )
            if len(self._virtual_obstacles) > 8:
                self._virtual_obstacles = self._virtual_obstacles[-8:]

        # Turn away from the closer lateral obstacle toward the open side;
        # only flip sign on odd repeats when both sides are roughly balanced.
        base_turn = 1.0 if eff_left >= eff_right else -1.0
        sides_balanced = (abs(eff_left - eff_right) < 0.12) and (side_min >= 0.18)
        if self._repeat_escape_count > 0 and (self._repeat_escape_count % 2 == 1) and sides_balanced:
            base_turn = -base_turn

        self._escape_start = now_sec
        in_narrow_deadend = (eff_left + eff_right) < 0.44 and max(eff_left, eff_right) < 0.30
        if in_narrow_deadend and rear_min > 0.18:
            self._escape_reverse_dur = 1.80
            self._escape_until = now_sec + 2.40
        elif is_narrow_pinch and self._repeat_escape_count == 0:
            self._escape_reverse_dur = 0.65
            self._escape_until = now_sec + 1.15
        elif self._repeat_escape_count >= 1:
            self._escape_reverse_dur = 1.05
            self._escape_until = now_sec + 2.25
        else:
            self._escape_reverse_dur = 0.90
            self._escape_until = now_sec + 1.85
        self._escape_turn_dir = base_turn
        self._front_block_since = None
        self._side_pin_since = None
        self._osc_hist.clear()
        self._escape_stall_since = now_sec
        self._escape_stall_xy = (rx, ry)
        self._escape_stall_th = rth
        self._escape_escalation_level = 0
        self._escape_ext_used = 0.0
        self._in_rotate_align = False
        self._rotate_align_dir = None
        self._fallback_turn_dir = None
        if (
            self._last_chosen_idx is None
            or self._last_chosen_idx < max(0, len(waypoint_stack) - 3)
        ):
            # Ban greedy shortcuts briefly if one led into a dead-end wall or A* timed out
            self._no_shortcut_until = max(self._no_shortcut_until, now_sec + 6.0, self._escape_until + 4.0)
        self.escape_count += 1

    def _step_escape(
        self,
        rx: float,
        ry: float,
        rth: float,
        waypoint_stack: Any,
        v_max: float,
        w_max: float,
        now_sec: float,
        applied_v: Optional[float],
        applied_w: Optional[float],
        front_min: float,
        rear_min: float,
        eff_left: float,
        eff_right: float,
        side_min: float,
    ) -> _StepResult:
        """One ESCAPE tick: escalate on a stall, then reverse with a slight turn or rotate away; the ESCAPE result."""
        self.planner_mode = "ESCAPE"
        elapsed = now_sec - self._escape_start
        in_narrow_deadend = ((eff_left + eff_right) < 0.44 and max(eff_left, eff_right) < 0.30)
        rev_thresh = 0.18 if in_narrow_deadend else 0.22
        if self.phase2b_mode and self._repeat_escape_count >= 2:
            rev_thresh = 0.14
        rear_blocked = rear_min <= rev_thresh

        # Detect zero-motion / CBF-clamped deadlock during ESCAPE and escalate cleanly
        if self._escape_stall_since is None or self._escape_stall_xy is None:
            self._escape_stall_since = now_sec
            self._escape_stall_xy = (rx, ry)
            self._escape_stall_th = rth
        else:
            moved_esc = (
                math.hypot(rx - self._escape_stall_xy[0], ry - self._escape_stall_xy[1]) >= 0.015
                or abs(_normalize_angle(rth - self._escape_stall_th)) >= 0.05
            )
            cmd_crushed = (
                applied_v is not None
                and applied_w is not None
                and abs(float(applied_v)) < 0.01
                and abs(float(applied_w)) < 0.05
            )
            if moved_esc and not cmd_crushed:
                self._escape_stall_since = now_sec
                self._escape_stall_xy = (rx, ry)
                self._escape_stall_th = rth
            elif (now_sec - self._escape_stall_since) >= 0.70:
                self._escape_escalation_level += 1
                self._escape_stall_since = now_sec
                self._escape_stall_xy = (rx, ry)
                self._escape_stall_th = rth
                if self._escape_ext_used < 1.50:
                    ext = min(0.75, 1.50 - self._escape_ext_used)
                    self._escape_until += ext
                    self._escape_ext_used += ext
                if side_min < 0.18 and abs(eff_left - eff_right) >= 0.06:
                    self._escape_turn_dir = 1.0 if eff_left >= eff_right else -1.0
                elif self._escape_escalation_level >= 2 and abs(eff_left - eff_right) < 0.06:
                    self._escape_turn_dir = -self._escape_turn_dir
                if (
                    self._escape_escalation_level >= 2
                    and len(waypoint_stack) > 1
                    and waypoint_stack[-1].distance_to(rx, ry) < 0.85
                    and self._breadcrumb_visible(rx, ry, waypoint_stack[-1])
                ):
                    # #53: one breadcrumb per escalation, not one on every tick after escalation 2
                    waypoint_stack.pop()
                    self._no_shortcut_until = max(self._no_shortcut_until, now_sec + 8.0)

        self.last_escape_escalated = self._escape_escalation_level >= 1

        if elapsed < self._escape_reverse_dur and (not rear_blocked) and self._escape_escalation_level == 0:
            if self.phase2b_mode and self._repeat_escape_count >= 2:
                v_esc = -0.09
            else:
                v_esc = -0.14
            if in_narrow_deadend:
                # Straight-ish centering reverse (v < 0): steer rear (-0.060*w) away from closer side wall
                w_lim = min(0.12, max(0.0, w_max))
                w_esc = max(-w_lim, min(w_lim, 0.40 * (eff_right - eff_left)))
            else:
                w_esc = 0.20 * self._escape_turn_dir
        else:
            # Rotation-priority away from closer obstacle when rear_min <= rev_thresh or in turn/escalated phase
            if self._escape_escalation_level >= 1 or (self.phase2b_mode and self._repeat_escape_count >= 2):
                turn_rate = w_max
            elif rear_blocked:
                turn_rate = min(w_max, max(0.65, 0.85 * w_max))
            else:
                turn_rate = 0.92 if self._repeat_escape_count >= 1 else 0.78
            w_esc = max(-w_max, min(w_max, turn_rate * self._escape_turn_dir))
            if (rear_blocked or (self._escape_escalation_level >= 1 and not in_narrow_deadend)) and front_min >= 0.24:
                v_esc = min(0.06, 0.40 * v_max)
            else:
                v_esc = 0.0
        return "ESCAPE", float(v_esc), float(w_esc), None

    def _step_update_mode(
        self,
        now_sec: float,
        side_pin_dur: float,
        osc_elapsed: float,
        bbox_span: float,
        v_reversals: int,
        w_reversals: int,
    ) -> None:
        """STUCK or NORMAL planner mode and the stuck reason from early front-block, side-pin and oscillation signs."""
        pre_front = self._front_block_since is not None and (now_sec - self._front_block_since) >= 0.20
        pre_side = side_pin_dur >= 1.0
        pre_osc = (
            len(self._osc_hist) >= 6
            and osc_elapsed >= 1.5
            and bbox_span <= 0.26
            and (v_reversals >= 2 or w_reversals >= 2)
        )
        pre_stuck = pre_front or pre_side or pre_osc
        self.planner_mode = "STUCK" if pre_stuck else "NORMAL"
        if pre_osc:
            self.last_stuck_reason = "OSCILLATION"
        elif pre_side:
            self.last_stuck_reason = "SIDE_PIN"
        elif pre_front:
            self.last_stuck_reason = "FRONT_CONTACT"
        else:
            self.last_stuck_reason = "NONE"

    def _step_plan_path(
        self,
        rx: float,
        ry: float,
        waypoint_stack: Any,
        now_sec: float,
        semantic_obstacles: Optional[Sequence[Tuple[float, float, float]]],
        semantic_hazards: Optional[Sequence[Tuple[float, float, float]]],
        dynamic_obstacles: Optional[Sequence[object]],
        camera_detour_goal: Optional[Tuple[float, float]] = None,
    ) -> Tuple[List[Any], bool, Optional[List[Tuple[int, int]]], Optional[int], np.ndarray, np.ndarray]:
        """A*: cached path and maps inside the replan window, else a normal pass, a tight one if it fails; cached."""
        self.last_used_camera_leg = False
        self._virtual_obstacles = [vo for vo in self._virtual_obstacles if vo[2] > now_sec]
        extra_pts = [(vo[0], vo[1]) for vo in self._virtual_obstacles] if self._virtual_obstacles else None
        wp_list = list(waypoint_stack)
        allow_shortcuts = now_sec >= self._no_shortcut_until
        cur_origin = (self.grid.origin_ix, self.grid.origin_iy)

        has_confirmed_dyn = bool(
            dynamic_obstacles
            and any(getattr(t, "is_confirmed", True) for t in dynamic_obstacles)
        )

        # Replan gate: reuse cached A* path & cost maps within period/displacement/stack/origin window
        # so [ICP/TRK/A*] cannot stall the 10 Hz control loop with 200-500 ms spikes.
        # Camera footprints do not enter the laser grid. Replan on appearance,
        # removal or appreciable motion, even if the axle has hardly moved.
        obstacles_key = tuple((round(x, 3), round(y, 3), round(r, 3)) for x, y, r in (semantic_obstacles or ()))
        reuse_astar = (
            self._astar_cache is not None
            and self._astar_cache[0] is not None
            and self._astar_cache_maps is not None
            and getattr(self, "_astar_plan_origin", None) == cur_origin
            and 0.0 <= now_sec - self._astar_plan_time < self.replan_period_sec
            and camera_detour_goal is None
            and math.hypot(rx - self._astar_plan_x, ry - self._astar_plan_y) < self.replan_displacement_m
            and len(waypoint_stack) == self._astar_plan_wp_len
            and allow_shortcuts == self._astar_plan_shortcuts
            and has_confirmed_dyn == self._astar_plan_has_dyn
            and obstacles_key == getattr(self, '_astar_obstacles_key', ())
        )
        if reuse_astar:
            path_ij, chosen_idx = cast(_AstarResult, self._astar_cache)
            hard_blocked, soft_cost = cast(_CostMaps, self._astar_cache_maps)
            self.last_used_tight_pass = self._astar_cache_tight
            self.grid._last_axial_band_active = self._astar_cache_axial_band
            self.grid._last_axial_core_mask = self._astar_cache_axial_core
            self.last_astar_expansions = 0
        else:
            self.last_used_tight_pass = False
            # The 65 ms budget includes the first cost map. Deterministic mode must never read the clock.
            total_deadline = math.inf if self.deterministic_astar_budget else time.perf_counter() + 0.065
            hard_blocked, soft_cost = self.grid.build_cost_maps(
                rx,
                ry,
                extra_world_pts=extra_pts,
                tight=False,
                semantic_obstacles=semantic_obstacles,
                semantic_hazards=semantic_hazards,
                dynamic_obstacles=dynamic_obstacles,
                waypoint_list=(wp_list if has_confirmed_dyn else None),
            )
            if self.deterministic_astar_budget:
                exp_counter = [0]
                total_exp_budget = self.deterministic_max_expansions_total
                pass1_exp_budget = max(1, int(round(total_exp_budget * self.deterministic_pass1_fraction)))
                fb_pass1 = self.deterministic_fallback_expansions // 2
                fb_pass2 = self.deterministic_fallback_expansions - fb_pass1
                path_ij, chosen_idx = self._plan_topological_astar_deterministic(
                    rx,
                    ry,
                    wp_list,
                    hard_blocked,
                    soft_cost,
                    allow_shortcuts=allow_shortcuts,
                    expansion_budget=pass1_exp_budget,
                    fallback_expansion_budget=fb_pass1,
                    expansion_counter=exp_counter,
                    camera_detour=bool(
                        camera_detour_goal is not None and wp_list and not has_confirmed_dyn and not semantic_hazards
                        and (wp_list[-1].x, wp_list[-1].y) == camera_detour_goal
                        and any(wp_list[-1].distance_to(x, y) <= r + self.grid.inflation_radius_m
                                for x, y, r in (semantic_obstacles or ()))
                    ),
                )
                if (path_ij is None or len(path_ij) == 0) and exp_counter[0] < total_exp_budget:
                    hard_tight, soft_tight = self.grid.build_cost_maps(
                        rx,
                        ry,
                        extra_world_pts=extra_pts,
                        tight=True,
                        semantic_obstacles=semantic_obstacles,
                        semantic_hazards=semantic_hazards,
                        dynamic_obstacles=dynamic_obstacles,
                        reuse_soft_cost=soft_cost,
                        waypoint_list=(wp_list if has_confirmed_dyn else None),
                    )
                    pass2_exp_budget = max(1, total_exp_budget - exp_counter[0])
                    path_t, chosen_t = self._plan_topological_astar_deterministic(
                        rx,
                        ry,
                        wp_list,
                        hard_tight,
                        soft_tight,
                        allow_shortcuts=allow_shortcuts,
                        expansion_budget=pass2_exp_budget,
                        fallback_expansion_budget=fb_pass2,
                        expansion_counter=exp_counter,
                    )
                    if path_t is not None and len(path_t) > 0:
                        path_ij, chosen_idx = path_t, chosen_t
                        hard_blocked, soft_cost = hard_tight, soft_tight
                        self.last_used_tight_pass = True
                self.last_astar_expansions = int(exp_counter[0])
            else:
                pass1_deadline = min(total_deadline, time.perf_counter() + 0.035)
                path_ij, chosen_idx = self._plan_topological_astar(
                    rx,
                    ry,
                    wp_list,
                    hard_blocked,
                    soft_cost,
                    allow_shortcuts=allow_shortcuts,
                    deadline=pass1_deadline,
                    fallback_budget_sec=0.005,
                )
                if (path_ij is None or len(path_ij) == 0) and time.perf_counter() < total_deadline:
                    # Pass 2: narrow indoor corridor rock-bypass (~0.28-0.31m gap) with tight C-space margin
                    hard_tight, soft_tight = self.grid.build_cost_maps(
                        rx,
                        ry,
                        extra_world_pts=extra_pts,
                        tight=True,
                        semantic_obstacles=semantic_obstacles,
                        semantic_hazards=semantic_hazards,
                        dynamic_obstacles=dynamic_obstacles,
                        reuse_soft_cost=soft_cost,
                        waypoint_list=(wp_list if has_confirmed_dyn else None),
                    )
                    pass2_deadline = min(total_deadline, time.perf_counter() + 0.025)
                    path_t, chosen_t = self._plan_topological_astar(
                        rx,
                        ry,
                        wp_list,
                        hard_tight,
                        soft_tight,
                        allow_shortcuts=allow_shortcuts,
                        deadline=pass2_deadline,
                        fallback_budget_sec=0.005,
                    )
                    if path_t is not None and len(path_t) > 0:
                        path_ij, chosen_idx = path_t, chosen_t
                        hard_blocked, soft_cost = hard_tight, soft_tight
                        self.last_used_tight_pass = True
                self.last_astar_expansions = 0
            self._astar_obstacles_key = obstacles_key
            # A partial leg must be checked again against fresh observations on the next tick.
            self._astar_cache = None if camera_detour_goal is not None else (path_ij, chosen_idx)
            self._astar_cache_maps = (hard_blocked, soft_cost)
            self._astar_cache_tight = self.last_used_tight_pass
            self._astar_cache_axial_band = bool(getattr(self.grid, "_last_axial_band_active", False))
            self._astar_cache_axial_core = getattr(self.grid, "_last_axial_core_mask", None)
            self._astar_plan_time = now_sec
            self._astar_plan_x = rx
            self._astar_plan_y = ry
            self._astar_plan_wp_len = len(waypoint_stack)
            self._astar_plan_shortcuts = allow_shortcuts
            self._astar_plan_has_dyn = has_confirmed_dyn
            self._astar_plan_origin = cur_origin
        self._last_chosen_idx = chosen_idx
        self.last_path_ij = path_ij
        return wp_list, allow_shortcuts, path_ij, chosen_idx, hard_blocked, soft_cost

    def _step_prune_buried(
        self,
        rx: float,
        ry: float,
        waypoint_stack: Any,
        chosen_idx: Optional[int],
        hard_blocked: np.ndarray,
    ) -> None:
        """Drop skipped breadcrumbs above chosen_idx (<=3 within 1.35m, or >3 within 0.75m), else a blocked top."""
        if chosen_idx is not None and chosen_idx < len(waypoint_stack) - 1:
            skipped = (len(waypoint_stack) - 1) - chosen_idx
            dist_chosen = waypoint_stack[chosen_idx].distance_to(rx, ry)
            near = (skipped <= 3 and dist_chosen < 1.35) or dist_chosen < 0.75
            if near and self._breadcrumb_visible(rx, ry, waypoint_stack[chosen_idx]):
                for _ in range(skipped):
                    if len(waypoint_stack) > 1:
                        waypoint_stack.pop()
                self.shortcut_count += 1
                return
        if (chosen_idx is not None and chosen_idx < len(waypoint_stack) - 1
                and waypoint_stack[-1].distance_to(rx, ry) < 0.70
                and self._breadcrumb_visible(rx, ry, waypoint_stack[-2])):
            tix, tiy = self.grid.world_to_grid(waypoint_stack[-1].x, waypoint_stack[-1].y)
            if self.grid.in_bounds(tix, tiy) and hard_blocked[tix, tiy]:
                waypoint_stack.pop()

    def _step_astar_failed(
        self,
        rx: float,
        ry: float,
        rth: float,
        v_max: float,
        w_max: float,
        now_sec: float,
        front_min: float,
        left_min: float,
        right_min: float,
        rear_min: float,
        eff_left: float,
        eff_right: float,
        wp_list: List[Any],
        allow_shortcuts: bool,
    ) -> _StepResult:
        """No A* path: steer to the stack top in open space, else back up or pivot with a latched turn side."""
        self._consec_astar_fail += 1
        if allow_shortcuts:
            # Immediately drop back to trailing breadcrumbs on subsequent ticks
            self._no_shortcut_until = max(self._no_shortcut_until, now_sec + 3.0)
        wp_fb = wp_list[-1]
        alpha_wp = _normalize_angle(math.atan2(wp_fb.y - ry, wp_fb.x - rx) - rth)

        # Open-space fallback: never freeze at v=0 or bang-bang oscillate on left_min >= right_min
        # when no physical obstacle is blocking the robot.
        if front_min >= 0.35 and min(left_min, right_min) >= 0.22:
            self._fallback_turn_dir = None
            self.last_subgoal = (wp_fb.x, wp_fb.y)
            rot_th_fb = 0.85 if self._in_rotate_align else 1.15
            if abs(alpha_wp) > rot_th_fb:
                self._in_rotate_align = True
                w_fb = max(-w_max, min(w_max, 1.55 * alpha_wp))
                return "ROTATE_ALIGN", 0.0, float(w_fb), (wp_fb.x, wp_fb.y)
            self._in_rotate_align = False
            self._rotate_align_dir = None
            v_fb = min(v_max * 0.65, v_max * max(0.20, math.cos(alpha_wp)))
            w_fb = max(-w_max, min(w_max, 1.75 * alpha_wp))
            if v_fb > 0.02:
                self._last_fwd_pose_dir = rth
            return "ASTAR_TRACK", float(v_fb), float(w_fb), (wp_fb.x, wp_fb.y)

        # Genuinely blocked ahead & no A* path even under tight-gap relaxation:
        # backup/pivot safely with latched turn direction hysteresis (no +/-0.55 limit-cycle chatter).
        self._in_rotate_align = False
        self._rotate_align_dir = None
        if self._fallback_turn_dir is None:
            if abs(eff_left - eff_right) >= 0.10:
                self._fallback_turn_dir = 1.0 if eff_left > eff_right else -1.0
            else:
                self._fallback_turn_dir = 1.0 if alpha_wp >= 0.0 else -1.0
        elif self._fallback_turn_dir > 0.0 and eff_right > eff_left + 0.16:
            self._fallback_turn_dir = -1.0
        elif self._fallback_turn_dir < 0.0 and eff_left > eff_right + 0.16:
            self._fallback_turn_dir = 1.0
        in_narrow_deadend = (eff_left + eff_right) < 0.44 and max(eff_left, eff_right) < 0.30
        if in_narrow_deadend and rear_min > 0.18:
            v_fb = -min(0.10, max(0.0, v_max))
            w_lim = min(0.12, max(0.0, w_max))
            w_fb = max(-w_lim, min(w_lim, 0.40 * (eff_right - eff_left)))
        else:
            if front_min < 0.25 and rear_min > 0.22:
                v_fb = -0.09
            elif rear_min <= 0.14 and front_min >= 0.24:
                v_fb = min(0.055, 0.35 * v_max)
            else:
                v_fb = 0.0
            w_fb = max(-w_max, min(w_max, (0.65 if rear_min <= 0.14 else 0.55) * self._fallback_turn_dir))
        self.planner_mode = "ESCAPE"
        self.last_stuck_reason = "ASTAR_BLOCKED"
        return "ESCAPE", float(v_fb), float(w_fb), None

    def _step_track_subgoal(
        self,
        rx: float,
        ry: float,
        rth: float,
        v_max: float,
        w_max: float,
        front_min: float,
        left_min: float,
        right_min: float,
        rear_min: float,
        sub_x: float,
        sub_y: float,
        eff_left: Optional[float] = None,
        eff_right: Optional[float] = None,
    ) -> _StepResult:
        """Track the subgoal: back out of narrow dead-ends, rotate with +/-pi latch, else clearance-scaled drive."""
        alpha = _normalize_angle(math.atan2(sub_y - ry, sub_x - rx) - rth)
        l_clr = left_min if eff_left is None else eff_left
        r_clr = right_min if eff_right is None else eff_right
        narrow_for_2circle = (l_clr + r_clr) < 0.44 and max(l_clr, r_clr) < 0.30
        # 3-sided dead-end: subgoal behind + both sides narrow for 2-Circle swing + rear clear
        if abs(alpha) > 2.0 and narrow_for_2circle and rear_min > 0.18:
            self._in_rotate_align = False
            self._rotate_align_dir = None
            self.planner_mode = "ESCAPE"
            self.last_stuck_reason = "DEADEND_REVERSE"
            v_rev = -min(0.10, max(0.0, v_max))
            w_lim = min(0.12, max(0.0, w_max))
            w_rev = max(-w_lim, min(w_lim, 0.40 * (r_clr - l_clr)))
            return "ESCAPE", float(v_rev), float(w_rev), (sub_x, sub_y)

        rot_thresh = 0.85 if self._in_rotate_align else 1.15
        if abs(alpha) > rot_thresh:
            self._in_rotate_align = True
            if self._rotate_align_dir is None:
                if abs(alpha) > 2.6:
                    if abs(l_clr - r_clr) >= 0.05:
                        self._rotate_align_dir = 1.0 if l_clr >= r_clr else -1.0
                    else:
                        self._rotate_align_dir = 1.0 if alpha >= 0.0 else -1.0
                else:
                    self._rotate_align_dir = 1.0 if alpha >= 0.0 else -1.0
            elif abs(alpha) < 2.2:
                self._rotate_align_dir = 1.0 if alpha >= 0.0 else -1.0
            v_rot = -0.06 if (front_min < 0.14 and rear_min > 0.24) else 0.0
            w_mag = min(w_max, max(0.35 * w_max, 1.55 * abs(alpha)))
            w_cmd = w_mag * self._rotate_align_dir
            return "ROTATE_ALIGN", float(v_rot), float(w_cmd), (sub_x, sub_y)
        self._in_rotate_align = False
        self._rotate_align_dir = None

        # Clearance-scaled forward velocity
        ang_scale = max(0.15, math.cos(alpha))
        if front_min < 0.165:
            # Pivot toward A* subgoal when clearly offset, else toward wider side gap (no +/-0.15 chatter)
            if abs(alpha) >= 0.25:
                w_dir = 1.0 if alpha >= 0.0 else -1.0
            else:
                w_dir = 1.0 if left_min >= right_min else -1.0
            v_unpin = -0.06 if (front_min < 0.14 and rear_min > 0.24) else 0.0
            return "ROTATE_ALIGN", float(v_unpin), float(max(-w_max, min(w_max, 0.55 * w_dir))), (sub_x, sub_y)

        if front_min < 0.32:
            prox_v = 0.075 + (v_max - 0.075) * max(0.0, (front_min - 0.165) / (0.32 - 0.165))
            v_cmd = min(v_max, prox_v * ang_scale)
        else:
            v_cmd = min(v_max, v_max * ang_scale)

        if v_cmd > 0.02:
            self._last_fwd_pose_dir = rth
        w_cmd = max(-w_max, min(w_max, 1.75 * alpha))
        return "ASTAR_TRACK", float(v_cmd), float(w_cmd), (sub_x, sub_y)
