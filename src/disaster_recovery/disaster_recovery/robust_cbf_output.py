"""Release of drive commands through the variable-command robust CBF (#111). NumPy only, no ROS and no clock.

The gate in variable_robust_cbf.py assumes that a command accepted in one 100 ms tick takes effect at the start of the
next tick, and that the robot brakes unless the tick after that has accepted another one. RobustCbfOutput keeps to this
timing between the recovery controller and /cmd_vel:

    begin_tick()  at the start of every control tick: the command accepted in the last tick, to be published now
    request()     what the controller wants: accepted for the next tick (perhaps slower), or refused: stop now
    stop()        the controller stops the robot itself

After a stop the next command has to wait until the model is sure that the wheels are locked and the odometry agrees.

Assumptions beyond those of the gate: a beam without a return is free space, as everywhere in the controller; obstacles
that the tracker has confirmed keep their velocity until the robot could stand still, all others do not move. The gate
cannot help when the controller itself dies: cmd_vel_watchdog.py then stops the base, but later than the model assumes.
"""

from __future__ import annotations

from collections import deque
from math import ceil, cos, floor, hypot, inf, isfinite, sin
from typing import Deque, Optional, Sequence, Tuple

import numpy as np

from disaster_recovery.variable_robust_cbf import (
    DISK_CENTERS_MM,
    MAX_OBS_AGE_MS,
    MAX_OBSTACLES,
    MODE_LIMITS_UM,
    SURFACE_PAD_MM,
    ObstacleView,
    VariableRobustCBFGate,
    compute_surface_gap_um,
    directional_command_safe,
    drift_bound_um,
    travel_bound_pm,
)

MODE = "auto"
PERIOD_MS = 100
# From a stop to locked wheels: hold 200 + wait 20 + ramp 250 + settle 30, and the stop may come late in its tick
LOCK_MS = 600
# A tick that starts late holds the previous command. The model covers holds of 200 ms in any 600 ms; half of that is
# left for the transport and the base.
LATE_BUDGET_MS = 100
# Rest of this tick, the tick in which the command is in effect, and the stop after it
OBSTACLE_HORIZON_S = 0.7
# Range error of the LDS-01: 15 mm below 0.5 m, 5 % beyond (data sheet)
RANGE_ERROR_M = 0.015
RANGE_ERROR_RATIO = 0.05
FREE_RADIUS_MM = 3_400      # its range of 3.5 m, seen from base_link
# Codes (0.01 m/s, 0.01 rad/s) that one tick may surely change; the gate's limit is 8 and 32 less rounding
STEP_CODES = (7, 31)
# Room kept for the next tick. Between two scans of a robot at rest the measured room shrinks by 5 mm (p5) to 14 mm (p1)
RESERVE_UM = 10_000
SLOWEST_START = (1, 0)
STOP_S = 0.445      # travel of the bound over speed, at steady speed
SECTORS = 8         # directions kept for isotropic _keeps_a_way_out()
SECTORS_DIR = 48    # 7.5 deg sectors for directional per-obstacle safety
# Places of the view that movers may take: the nearest return of each sector and of each robot disk always fits (#113)
MOVER_PLACES = MAX_OBSTACLES - SECTORS_DIR - len(DISK_CENTERS_MM)

Code = Tuple[int, int]
Mover = Tuple[float, float, float, float, float]    # x, y, vx, vy, radius in m and m/s, in the robot's frame


def obstacle_view(
    t_ms: int,
    ranges: Sequence[float],
    angle_min: float,
    increment: float,
    offset_x_m: float,
    movers: Sequence[Mover] = (),
    *,
    directional: bool = False,
) -> ObstacleView:
    """A scan taken at (offset_x_m, 0) of base_link, reduced to certified outer obstacles for the gate.

    In scalar mode (directional=False), keeps the nearest return to each disk, SECTORS directions for
    _keeps_a_way_out(), and the nearest mover per disk. In directional mode (directional=True), covers every
    mover's entire [0, OBSTACLE_HORIZON_S] swept segment with enclosing disks and retains up to MAX_OBSTACLES
    high-resolution static returns (48 sectors + closest points per disk + near-field points < 0.45 m). Disks of movers
    beyond MOVER_PLACES are not listed; the free radius ends in front of them instead.
    """
    r = np.asarray(ranges, dtype=np.float64)
    beam = np.flatnonzero(np.isfinite(r) & (r > 0.0))
    r = r[beam]
    angle = angle_min + increment * beam
    x, y = offset_x_m + r * np.cos(angle), r * np.sin(angle)
    size = np.maximum(RANGE_ERROR_M, RANGE_ERROR_RATIO * r) + 0.5 * abs(increment) * r
    middle = sum(DISK_CENTERS_MM) / 2000

    if directional:
        mover_disks: list[Tuple[float, float, float]] = []
        # Sort movers nearest-first so closest movers always win if capped by MOVER_PLACES
        sorted_movers = sorted(movers, key=lambda m: hypot(m[0] - middle, m[1]) - m[4])
        for mx, my, vx, vy, radius in sorted_movers:
            dx, dy = vx * OBSTACLE_HORIZON_S, vy * OBSTACLE_HORIZON_S
            disp = hypot(dx, dy)
            if disp <= 1e-6:
                mover_disks.append((mx, my, radius))
            else:
                n_seg = 4 if disp > 1.0 else 2
                half_step = 0.5 * disp / n_seg
                for s_idx in range(n_seg):
                    frac = (s_idx + 0.5) / n_seg
                    mover_disks.append((mx + frac * dx, my + frac * dy, radius + half_step))
        unlisted_m = min((hypot(ox, oy) - radius for ox, oy, radius in mover_disks[MOVER_PLACES:]), default=inf)
        free_radius_mm = max(0, floor(min(float(FREE_RADIUS_MM), 1000 * unlisted_m - 1)))     # -1: rounding
        mover_disks = mover_disks[:MOVER_PLACES]
        static_budget = MAX_OBSTACLES - len(mover_disks)
        keep: set[int] = set()
        if len(r):
            gap = np.hypot(x - middle, y) - size
            order = np.argsort(gap, kind="stable")
            sector = np.floor((np.arctan2(y, x - middle) / (2 * np.pi) + 0.5) * SECTORS_DIR).astype(int)[order]
            keep = set(order[np.unique(sector, return_index=True)[1]].tolist())
            for centre_mm in DISK_CENTERS_MM:
                centre = centre_mm / 1000
                keep.add(int(np.argmin(np.hypot(x - centre, y) - size)))
            if len(keep) < static_budget:
                for idx in order.tolist():
                    if gap[idx] >= 0.45:
                        break
                    if idx not in keep:
                        keep.add(idx)
                        if len(keep) >= static_budget:
                            break
        combined = mover_disks + [(float(x[k]), float(y[k]), float(size[k])) for k in sorted(keep)]
        return ObstacleView(t_ms=t_ms, free_radius_mm=free_radius_mm, obstacles=tuple(
            (round(1000 * ox), round(1000 * oy), ceil(1000 * radius) + 1, 0) for ox, oy, radius in combined))

    keep = set()
    if len(r):
        gap = np.hypot(x - middle, y) - size
        order = np.argsort(gap, kind="stable")
        sector = np.floor((np.arctan2(y, x - middle) / (2 * np.pi) + 0.5) * SECTORS).astype(int)[order]
        keep = set(order[np.unique(sector, return_index=True)[1]].tolist())
    nearest = []
    for centre_mm in DISK_CENTERS_MM:
        centre = centre_mm / 1000
        found = []
        if len(r):
            keep.add(int(np.argmin(np.hypot(x - centre, y) - size)))
        for mx, my, vx, vy, radius in movers:
            dx, dy = vx * OBSTACLE_HORIZON_S, vy * OBSTACLE_HORIZON_S
            way = dx * dx + dy * dy
            part = min(1.0, max(0.0, ((centre - mx) * dx - my * dy) / way)) if way > 0.0 else 0.0
            found.append((mx + part * dx, my + part * dy, radius))
        if found:
            nearest.append(min(found, key=lambda o: hypot(o[0] - centre, o[1]) - o[2]))
    nearest += [(float(x[k]), float(y[k]), float(size[k])) for k in sorted(keep)]
    return ObstacleView(t_ms=t_ms, free_radius_mm=FREE_RADIUS_MM, obstacles=tuple(
        (round(1000 * ox), round(1000 * oy), ceil(1000 * radius) + 1, 0) for ox, oy, radius in nearest))  # +1: whole mm


class RobustCbfOutput:
    """The commands on their way from the controller to the base. All times in ms."""

    def __init__(self, *, directional: bool = False) -> None:
        self.directional = bool(directional)
        self.gate = VariableRobustCBFGate(directional=self.directional)
        self.active: Tuple[float, float] = (0.0, 0.0)   # in effect since the start of this tick, m/s and rad/s
        # Outcome of the last request. STOP: nothing in reach leads on without a full stop, see _steady_code()
        self.reason = ""
        self.slot_ms = -1       # time of the gate: grows by exactly 100 with every tick
        self.late_ms = 0        # how late this tick started, compared with the ticks of the last 600 ms
        self._offsets: Deque[int] = deque(maxlen=LOCK_MS // PERIOD_MS + 1)
        self._accepted: Optional[Code] = None
        self._locked_from_ms = 0

    def begin_tick(self, now_ms: int) -> Optional[Tuple[float, float]]:
        """The command to publish now, or None when there is none. (0, 0): the running command has no successor."""
        self.slot_ms = now_ms if self.slot_ms < 0 else self.slot_ms + PERIOD_MS
        self._offsets.append(now_ms - self.slot_ms)
        on_time = min(self._offsets)
        self.late_ms = self._offsets[-1] - on_time
        code, self._accepted = self._accepted, None
        if code is None and self.active == (0.0, 0.0):
            return None
        if code is None or sum(offset - on_time for offset in self._offsets) > LATE_BUDGET_MS:
            self.reason = "NO_REQUEST" if code is None else "LATE"
            self.stop()
        else:
            self.active = (code[0] / 100, code[1] / 100)
        return self.active

    def request(
        self, v_mps: float, w_rps: float, view: Optional[ObstacleView], elapsed_ns: int, at_rest: bool
    ) -> bool:
        """Ask for the command of the next tick. False: refused, the robot has to be stopped now.

        view: obstacles, its time on the clock of slot_ms. elapsed_ns: since the start of this tick. at_rest: the
        odometry shows a robot that does not move.
        """
        gate = self.gate
        if gate.state not in ("READY", "RUN") and not (
            at_rest and self.slot_ms >= self._locked_from_ms
            and gate.arm(self.slot_ms, gate.epoch + 1, MODE, True, still_since_ms=self._locked_from_ms)
        ):
            self.reason = "LOCKED"
            return False
        if isfinite(v_mps) and isfinite(w_rps):
            code = self._steady_code(v_mps, w_rps, view)
            v_mps, w_rps = code[0] / 100, code[1] / 100
        gate.push(MODE, gate.epoch, self.slot_ms, v_mps, w_rps)
        decision = gate.tick(self.slot_ms, view, elapsed_ns)
        self.reason = decision.reason
        if decision.kind != "ACCEPT":
            return False
        self._accepted = decision.code
        return True

    def stop(self, other_driver: bool = False) -> None:
        """The robot gets a zero command now. other_driver: it may be driving on commands from somewhere else."""
        if other_driver or self.active != (0.0, 0.0) or self._accepted is not None:
            self._locked_from_ms = self.slot_ms + LOCK_MS
        self.gate.stop()
        self.active, self._accepted = (0.0, 0.0), None

    def _steady_code(self, v_mps: float, w_rps: float, view: Optional[ObstacleView]) -> Code:
        """The wish, slowed down along its path so that the robot neither has to stop fully in the next tick nor ends
        where it cannot start again. (0, 0): there is no such command.

        The gate takes the fastest command that fits now. One tick later nothing that is in reach may fit any more, and
        the robot stands for 0.7 s: in the first closed-loop runs that happened every second. And the gate does not ask
        for the direction: with less than 16 mm of room it refuses even to drive away, so the robot stays there for
        good. This choice only decides what the gate is asked for; whether it is safe is up to the gate.
        """
        back, ahead, turn = MODE_LIMITS_UM[MODE]
        share = min(1.0, (ahead if v_mps > 0.0 else back) / max(1.0, abs(1e6 * v_mps)),
                    turn / max(1.0, abs(1e6 * w_rps)))
        old = self.gate.previous[0] if self.gate.previous else (0, 0)
        if self.directional:
            full_code = (
                _in_reach(int(100.0 * share * v_mps + (1e-6 if v_mps > 0.0 else -1e-6)), old[0], STEP_CODES[0]),
                _in_reach(int(100.0 * share * w_rps + (1e-6 if w_rps > 0.0 else -1e-6)), old[1], STEP_CODES[1]),
            )
            if view is None or full_code == (0, 0):
                return full_code
            if self.slot_ms + 2 * PERIOD_MS - view.t_ms > MAX_OBS_AGE_MS:
                return full_code
            best_tight: Optional[Code] = None
            seen: set[Code] = set()
            # 1. Try scaled ray along wish (v, w), then decoupled pure-turn (0, w) and pure-straight (v, 0)
            cands: list[Code] = []
            for tenth in range(10, 0, -1):
                cands.append((
                    _in_reach(
                        int(10.0 * tenth * share * v_mps + (1e-6 if v_mps > 0.0 else -1e-6)), old[0], STEP_CODES[0]
                    ),
                    _in_reach(
                        int(10.0 * tenth * share * w_rps + (1e-6 if w_rps > 0.0 else -1e-6)), old[1], STEP_CODES[1]
                    ),
                ))
            if v_mps != 0.0 and w_rps != 0.0:
                v0 = _in_reach(0, old[0], STEP_CODES[0])
                w0 = _in_reach(0, old[1], STEP_CODES[1])
                for tenth in (10, 5, 2):
                    cands.append((
                        v0,
                        _in_reach(
                            int(10.0 * tenth * share * w_rps + (1e-6 if w_rps > 0.0 else -1e-6)),
                            old[1],
                            STEP_CODES[1],
                        ),
                    ))
                    cands.append((
                        _in_reach(
                            int(10.0 * tenth * share * v_mps + (1e-6 if v_mps > 0.0 else -1e-6)),
                            old[0],
                            STEP_CODES[0],
                        ),
                        w0,
                    ))
            for cand in cands:
                if cand == (0, 0) or cand in seen:
                    continue
                seen.add(cand)
                surplus = self._can_go_on_directional(cand, view)
                if surplus is not None:
                    if surplus >= RESERVE_UM:
                        return cand
                    if best_tight is None:
                        best_tight = cand
            return best_tight if best_tight is not None else (0, 0)
        room_um = None if view is None else compute_surface_gap_um(view, view.t_ms)     # when the scan was taken
        slowest = (0, 0)
        for tenth in range(10, 0, -1):
            v, w = (_in_reach(int(10.0 * tenth * share * wish + (1e-6 if wish > 0.0 else -1e-6)), before, step)
                    for wish, before, step in zip((v_mps, w_rps), old, STEP_CODES))
            if (v, w) == (0, 0):
                break
            if view is None or room_um is None:
                return v, w
            age_ms = self.slot_ms + 2 * PERIOD_MS - view.t_ms       # of this scan, if the next tick has no newer one
            if _keeps_a_way_out((v, w), view, room_um, age_ms):
                slowest = (v, w)
                if self._can_go_on(slowest, room_um, age_ms):
                    break
        return slowest

    def _can_go_on_directional(self, code: Code, view: ObstacleView) -> Optional[int]:
        """Return worst next-tick directional surplus (um) assuming this same scan ages +100 ms, or None.

        Checks both next-tick backup (0, 0) and the slowest reachable continuation command so the robot
        smoothly decelerates near obstacles instead of triggering NO_MARGIN -> 0.6 s LOCKED on 5 Hz scan gaps.
        Next to an obstacle that the error speed can reach, slowing down is refused and only the retreat goes on (#113).
        """
        handover_next = self.slot_ms + 2 * PERIOD_MS
        after = (code, *(self.gate.previous or ((0, 0),)))
        s_stop = directional_command_safe(view, handover_next, after, (0, 0))
        if s_stop is None:
            return None
        v, w = (_in_reach(0, c, step) for c, step in zip(code, STEP_CODES))
        if (v, w) == (0, 0):
            v, w = _sign(code[0]), _sign(code[1]) if code[0] == 0 else 0
        s_next = directional_command_safe(view, handover_next, after, (v, w))
        if s_next is None and s_stop < 0:
            s_next = directional_command_safe(view, handover_next, after, code)
        if s_next is None:
            return None
        return min(s_stop, s_next)

    def _can_go_on(self, code: Code, room_um: int, age_ms: int) -> bool:
        """Would the slowest command that is in reach after `code` fit, even with this scan and RESERVE_UM less room?"""
        after = (code, *(self.gate.previous or ((0, 0),)))
        v, w = (_in_reach(0, c, step) for c, step in zip(code, STEP_CODES))
        if (v, w) == (0, 0):    # the gate has no zero command, only the full stop
            v, w = _sign(code[0]), _sign(code[1]) if code[0] == 0 else 0
        need_um = drift_bound_um(after, age_ms) + travel_bound_pm(after, (v, w)) // 1_000_000 + 1
        return age_ms <= MAX_OBS_AGE_MS and need_um + RESERVE_UM <= room_um


def _keeps_a_way_out(code: Code, view: ObstacleView, room_um: int, age_ms: int) -> bool:
    """After `code` and a stop, is there still room to start again, or at least not less room than now?"""
    start_um = travel_bound_pm(((0, 0),), SLOWEST_START) // 1_000_000 + drift_bound_um(((0, 0),), age_ms) + RESERVE_UM
    way, turn = 10.0 * code[0] * STOP_S, code[1] / 100 * STOP_S     # mm, rad
    left = min((hypot(ox - way * cos(turn / 2) - z * cos(turn), oy - way * sin(turn / 2) - z * sin(turn)) - radius
                for ox, oy, radius, _ in view.obstacles for z in DISK_CENTERS_MM), default=float(FREE_RADIUS_MM))
    return 1_000 * (left - SURFACE_PAD_MM - view.error_mm) >= min(start_um, room_um) - 1_000    # 1 mm: rounding


def _sign(x: int) -> int:
    return (x > 0) - (x < 0)


def _in_reach(wish: int, old: int, step: int) -> int:
    """The code closest to the wish that one tick can reach: at most one step away and, without a full stop, not on the
    other side of zero. The gate refuses anything else, and so every sharp braking would end in a full stop."""
    low = max(0, old - step) if old > 0 else old - step
    high = min(0, old + step) if old < 0 else old + step
    return min(high, max(low, wish))
