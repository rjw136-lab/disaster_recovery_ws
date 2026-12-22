"""Deterministic Variable-Command Robust CBF Predictive Safety Filter.

Pure-memory integer-arithmetic implementation (no ROS, hardware I/O, or wall-clock reads).
A command u1 is accepted only if the worst-case travel from its switch to standstill fits into the gap g:

    sum over both axes of max(0.04 a + 0.185 b + 0.22 max(a, b), 0.365 a + 0.023 b) + older + 0.60 * E <= g,

    a = |target of the previous ticket|, b = |target of u1|, turning weighted by r = 60 mm,
    older = 0.285 (p2 - a) + 0.164 (p3 - p2) + 0.050 (p4 - p3) + 0.012 (p5 - p4) + 0.003 (p6 - p5) + ...,
    pj = largest |target| of the last j tickets before u1.

Why the previous target is not enough (#110): a hold of 80 ms keeps a ramp from starting before the next ticket
takes over or the backup brakes. The robot then still has the speed of an older ticket. The former bound
B'(u0, u1) = 0.04 s(u0) + 0.185 s(u1) + 0.22 M(u0, u1) + 0.60 E assumed that u0 had been reached and allowed
12.3 mm where 35.0 mm can be needed. At steady or rising speed both bounds are equal.
Checked with Wolfram (exact), a MATLAB actuator simulation and the tests of this module. Model:
    - Enclosing disk centers on TurtleBot3 Burger: z in {-60 mm, +20 mm} => r = 60 mm,
      disk radius R_c = 98 mm, protection margin d_prot = 40 mm (R_c + d_prot = 138 mm).
    - s(v, w) = |v| + r * |w|, M(u0, u1) = max(|v0|, |v1|) + r * max(|w0|, |w1|).
    - Per-axis reference ramps of 80 ms with independent delays in [0, 20] ms over
      100 ms sample period; shared freezes <= 200 ms in the 600 ms after every switch, at any time and
      whether or not the sample clock runs on; backup waits <= 20 ms, ramps linearly to 0 in [200, 250] ms,
      settles <= 30 ms into permanent lock.
    - The bound covers the backup, so braking at the end of any sample stays within the gap that was checked.

All units are exact integers:
    - Distance inputs: mm; surface gap outputs: um (micrometres); travel bounds: pm (picometres).
    - Timestamps: ms (integer); command codes: integer 1/100 SI units (0.01 m/s, 0.01 rad/s).
"""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
from functools import lru_cache
from math import ceil, isfinite, isqrt
from struct import pack, unpack
from typing import Dict, Optional, Sequence, Tuple

_MICRO = 1_000_000
MAX_OFFSET_MM = 60  # max(|-60 mm|, |+20 mm|)
DISK_CENTERS_MM = (-60, 20)
DISK_RADIUS_MM = 98
PROTECTION_MM = 40
SURFACE_PAD_MM = DISK_RADIUS_MM + PROTECTION_MM  # 138 mm
FREE_BOUNDARY_PAD_MM = DISK_RADIUS_MM + MAX_OFFSET_MM + PROTECTION_MM  # 198 mm

# Worst-case error speed E = 0.02 m/s = 20_000 um/s = 20_000_000 nm/s
E_ERROR_UM_S = 20_000
_E_NM_S = E_ERROR_UM_S * 1_000

# Wheel linear-speed cap: (252 - 18) mm/s = 234 mm/s = 234_000_000 nm/s (half-track = 80 mm)
WHEEL_LIMIT_NM_S = (252 - 18) * _MICRO
HALF_TRACK_MM = 80

# Mode limits in micro-SI: (max_reverse_v, max_forward_v, max_abs_w)
MODE_LIMITS_UM: Dict[str, Tuple[int, int, int]] = {
    "web": (220_000, 220_000, 1_600_000),
    "auto": (80_000, 150_000, 550_000),
}
MAX_STEP_DELTA_UM = (80_000, 320_000)  # (0.08 m/s, 0.32 rad/s) per 100 ms sample
# Speed that only a target j = 2, 3, ... tickets back had, compared with every newer one: longest time (ms) it can add
# to the travel after a switch, and the part (per mille) of it that can be left at the switch. The last value also
# holds for all older tickets.
OLDER_TRAVEL_MS = (285, 164, 50, 12, 3, 3)
OLDER_LEFT_PER_MILLE = (1000, 1000, 579, 153, 32, 6)
HISTORY_TICKETS = len(OLDER_TRAVEL_MS) + 1
# One turn of the LDS-01 (200 ms), the wait for its next scan (200) and for the switch (100), with some slack (#111)
MAX_OBS_AGE_MS = 600
MAX_OBSTACLES = 64
MAX_COORD_MM = 100_000_000
FASTEST_CODE = (22, 160)  # stands for an unknown history


def _is_natural(x: object) -> bool:
    return type(x) is int and 0 <= x <= (1 << 55)


def _to_f32(x: float) -> float:
    return float(unpack("<f", pack("<f", x))[0])


def _packet_um(code: int) -> int:
    a = abs(code) * 10_000
    if int(float(a / _MICRO) * 100) != abs(code):
        a += 1
    if int(float(a / _MICRO) * 100) != abs(code):
        raise ValueError(f"Unrepresentable command code: {code}")
    return a if code >= 0 else -a


def _code_representations(code: int) -> Tuple[Fraction, Fraction, Fraction, Fraction]:
    q = _packet_um(code)
    return (
        Fraction(code, 100),
        Fraction(q, _MICRO),
        Fraction(q / _MICRO),
        Fraction(_to_f32(_to_f32(0.01) * code)),
    )


_REP: Dict[int, Tuple[Fraction, Fraction, Fraction, Fraction]] = {
    k: _code_representations(k) for k in range(-160, 161)
}
# Upper bound (micro-SI) on |value| across exact, packet, binary64, and float32 encodings
_AMP_UM: Dict[int, int] = {k: ceil(_MICRO * max(abs(x) for x in reps)) for k, reps in _REP.items()}


@lru_cache(maxsize=None)
def _max_rep_change_um(a: int, b: int) -> int:
    return ceil(_MICRO * max(abs(x - y) for x, y in zip(_REP[a], _REP[b])))


def _speed_norm_nm_s(code: Tuple[int, int]) -> int:
    v_um = _AMP_UM[code[0]]
    w_um = _AMP_UM[code[1]]
    return 1_000 * v_um + MAX_OFFSET_MM * w_um


def _axis_max_norm_nm_s(u0: Tuple[int, int], u1: Tuple[int, int]) -> int:
    v_peak = max(_AMP_UM[u0[0]], _AMP_UM[u1[0]])
    w_peak = max(_AMP_UM[u0[1]], _AMP_UM[u1[1]])
    return 1_000 * v_peak + MAX_OFFSET_MM * w_peak


def _older_excess(previous: Sequence[Tuple[int, int]], axis: int, weights: Tuple[int, ...]) -> int:
    """Sum of weight times the micro-SI speed by which each older target tops all newer ones (newest first)."""
    peak = _AMP_UM[previous[0][axis]]
    total = 0
    for j, code in enumerate(previous[1:]):
        amp = _AMP_UM[code[axis]]
        if amp > peak:
            total += weights[min(j, len(weights) - 1)] * (amp - peak)
            peak = amp
    return total


def _axis_ticket_um_ms(a: int, b: int) -> int:
    """One axis, one ticket: travel (um) from the switch a -> b to standstill for micro-SI speeds a and b."""
    return max(40 * a + 185 * b + 220 * max(a, b), 365 * a + 23 * b)


def travel_bound_pm(previous: Sequence[Tuple[int, int]], u1: Tuple[int, int]) -> int:
    """Worst-case travel (pm) from the switch to u1 until standstill after the tickets `previous`, newest first."""
    total = 600 * _E_NM_S
    for axis, nm in enumerate((1_000, MAX_OFFSET_MM)):
        one = _axis_ticket_um_ms(_AMP_UM[previous[0][axis]], _AMP_UM[u1[axis]])
        total += nm * (one + _older_excess(previous, axis, OLDER_TRAVEL_MS))
    return total


def drift_bound_um(previous: Sequence[Tuple[int, int]], age_ms: int) -> int:
    """Largest travel (um) of a disk centre in the last age_ms before a switch, after the tickets `previous` (newest
    first). In every sample the speed stays between the target of that sample and what older targets have left at its
    start, so the larger of the two counts for the whole sample (#111)."""
    total = E_ERROR_UM_S * 1_000 * age_ms
    for i in range(-(-age_ms // 100)):
        ms = min(100, age_ms - 100 * i)
        target = previous[min(i, len(previous) - 1)]
        older = previous[i + 1:] or previous[-1:]
        for axis, nm in enumerate((1_000, MAX_OFFSET_MM)):
            left = _AMP_UM[older[0][axis]] - (-_older_excess(older, axis, OLDER_LEFT_PER_MILLE) // 1_000)
            total += ms * nm * max(_AMP_UM[target[axis]], left)
    return -(-total // _MICRO)


def tightened_b_prime_pm(u0: Tuple[int, int], u1: Tuple[int, int]) -> int:
    """Former bound B'(u0, u1) in picometres, valid only if u0 has been reached (for comparison/audits).

    B'(u0, u1) = 0.04*s(u0) + 0.185*s(u1) + 0.22*M(u0, u1) + 0.60*E.
    """
    s0 = _speed_norm_nm_s(u0)
    s1 = _speed_norm_nm_s(u1)
    peak = _axis_max_norm_nm_s(u0, u1)
    return 40 * s0 + 185 * s1 + 220 * peak + 600 * _E_NM_S


def candidate_b_pm(u0: Tuple[int, int], u1: Tuple[int, int]) -> int:
    """Original candidate upper bound B(u0, u1) in picometres (for comparison/audits).

    B(u0, u1) = 0.06*s(u0) + 0.205*s(u1) + 0.20*M(u0, u1) + 0.60*E.
    """
    s0 = _speed_norm_nm_s(u0)
    s1 = _speed_norm_nm_s(u1)
    peak = _axis_max_norm_nm_s(u0, u1)
    return 60 * s0 + 205 * s1 + 200 * peak + 600 * _E_NM_S


def backup_stop_pm(u: Tuple[int, int]) -> int:
    """Worst-case braking backup distance from a reached u (including full 200 ms freeze) in picometres.

    D_bk(u) = 0.345*s(u) + 0.50*E for u != (0, 0), else 0 (already permanently locked).
    """
    if u == (0, 0):
        return 0
    return 345 * _speed_norm_nm_s(u) + 500 * _E_NM_S


@lru_cache(maxsize=None)
def _axis_candidates(prev_code: int, axis: int, sign: int, cap_um: int) -> Tuple[int, ...]:
    delta_cap = MAX_STEP_DELTA_UM[axis]
    hi_code = min(160, cap_um // 10_000)
    return tuple(
        i * sign
        for i in range(hi_code + 1)
        if _AMP_UM[i] <= cap_um and _max_rep_change_um(prev_code, i * sign) <= delta_cap
    )


def _bounded_axis_choices(target_um: int, prev_code: int, axis: int, cap_um: int) -> Tuple[int, ...]:
    sign = 1 if target_um >= 0 else -1
    max_code = min(cap_um // 10_000, abs(target_um) // 10_000)
    return tuple(c for c in _axis_candidates(prev_code, axis, sign, cap_um) if abs(c) <= max_code)


def _tracking_loss(request_um: Tuple[int, int], code: Tuple[int, int]) -> int:
    v_req, w_req = request_um
    return 25 * (10_000 * code[0] - v_req) ** 2 + 3 * (10_000 * code[1] - w_req) ** 2


def project_safe_command(
    mode: str,
    old_code: Tuple[int, int],
    request_um: Tuple[int, int],
    gap_um: int,
    older: Sequence[Tuple[int, int]] = (),
) -> Optional[Tuple[int, int]]:
    """Exact grid minimization subject to wheel cap and travel_bound_pm((old, *older), u) <= gap_pm."""
    if mode not in MODE_LIMITS_UM:
        raise ValueError(f"Unknown mode: {mode!r}")
    neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
    v_req, w_req = request_um
    gap_pm = int(gap_um) * _MICRO
    if gap_pm < backup_stop_pm(old_code):
        return None

    vs = _bounded_axis_choices(v_req, old_code[0], 0, pos_cap if v_req >= 0 else neg_cap)
    ws = _bounded_axis_choices(w_req, old_code[1], 1, turn_cap)
    if not vs or not ws:
        return None

    best_score: Optional[Tuple[int, int, int]] = None
    best_code: Optional[Tuple[int, int]] = None
    hi_w = len(ws) - 1
    old_v_amp = _AMP_UM[old_code[0]]
    old_w_amp = _AMP_UM[old_code[1]]
    previous = (old_code, *older)
    left_v, left_w = (-(-_older_excess(previous, axis, OLDER_LEFT_PER_MILLE) // 1_000) for axis in (0, 1))

    for iv in vs:
        v_peak = max(_AMP_UM[iv], old_v_amp) + left_v
        while hi_w >= 0:
            iw = ws[hi_w]
            w_peak = max(_AMP_UM[iw], old_w_amp) + left_w
            if (
                1_000 * v_peak + HALF_TRACK_MM * w_peak <= WHEEL_LIMIT_NM_S
                and travel_bound_pm(previous, (iv, iw)) <= gap_pm
            ):
                break
            hi_w -= 1
        if hi_w < 0:
            break
        for k_w in range(hi_w + 1):
            iw = ws[k_w]
            if iv == 0 and iw == 0:
                continue
            score = (_tracking_loss(request_um, (iv, iw)), abs(iv), abs(iw))
            if best_score is None or score < best_score:
                best_score = score
                best_code = (iv, iw)
    return best_code


@dataclass(frozen=True)
class ObstacleView:
    """Certified static outer union of all future obstacle occupancy (mm, ms)."""

    t_ms: int
    free_radius_mm: int
    obstacles: Tuple[Tuple[int, int, int, int], ...]
    error_mm: int = 2
    complete: bool = True
    certified: bool = True


def compute_surface_gap_um(
    obs: object, handover_ms: int, previous: Sequence[Tuple[int, int]] = (FASTEST_CODE,)
) -> Optional[int]:
    """Lower bound on the surface gap (um) at handover_ms after the tickets `previous`; None if uncertified or stale."""
    if (
        type(obs) is not ObstacleView
        or not _is_natural(handover_ms)
        or not _is_natural(obs.t_ms)
        or not (0 <= handover_ms - obs.t_ms <= MAX_OBS_AGE_MS)
        or obs.complete is not True
        or obs.certified is not True
        or not _is_natural(obs.free_radius_mm)
        or not _is_natural(obs.error_mm)
        or type(obs.obstacles) is not tuple
        or len(obs.obstacles) > MAX_OBSTACLES
    ):
        return None

    g_um = (obs.free_radius_mm - FREE_BOUNDARY_PAD_MM) * 1_000
    for item in obs.obstacles:
        if type(item) is not tuple or len(item) != 4:
            return None
        ox, oy, rad_mm, future_disp_mm = item
        if not (
            type(ox) is int
            and type(oy) is int
            and abs(ox) <= MAX_COORD_MM
            and abs(oy) <= MAX_COORD_MM
            and _is_natural(rad_mm)
            and _is_natural(future_disp_mm)
        ):
            return None
        for z_mm in DISK_CENTERS_MM:
            dist_um = isqrt(((ox - z_mm) ** 2 + oy * oy) * _MICRO)
            g_um = min(g_um, dist_um - (SURFACE_PAD_MM + rad_mm + future_disp_mm) * 1_000)
    age_ms = handover_ms - obs.t_ms
    return g_um - 1_000 * obs.error_mm - drift_bound_um(previous, age_ms)


@dataclass(frozen=True)
class Decision:
    kind: str  # ACCEPT | WAIT | BACKUP | FAULT
    reason: str
    code: Optional[Tuple[int, int]] = None
    surplus_um: Optional[int] = None
    authority: bool = False


@dataclass(frozen=True)
class CommandTicket:
    epoch: int
    code: Tuple[int, int]
    switch_ms: int
    brake_ms: int
    lock_by_ms: int
    margin_pm: int


class VariableRobustCBFGate:
    """Single-writer 100 ms predictive safety gate enforcing travel_bound_pm(previous tickets, u1) <= g.

    Re-arming boundary invariant:
      A ticket issued at tick t activates at switch_ms = t + 100 and is guaranteed
      to be permanently locked by lock_by_ms = switch_ms + 600 = t + 700
      (100 ms sample + 200 ms shared freeze + 20 ms wait + 250 ms ramp + 30 ms settle).
      Re-arming is permitted iff t >= lock_by_ms, epoch strictly increases, and
      external lock confirmation `locked is True` holds.
    """

    def __init__(self) -> None:
        self.mode: Optional[str] = None
        self.epoch: int = 0
        self.last_ms: int = -1
        self.rx_ms: int = -1
        self.release_ms: int = -1
        self.still_since_ms: int = 0
        self.pending_um: Optional[Tuple[int, int]] = None
        self.ticket: Optional[CommandTicket] = None
        self.previous: Tuple[Tuple[int, int], ...] = ()  # accepted since arming, newest first
        self.state: str = "LOCKED"
        self.lock_until_ms: int = 0
        self.block_reason: str = ""

    def arm(self, t_ms: int, epoch: int, mode: str, locked: bool, still_since_ms: Optional[int] = None) -> bool:
        """locked: the robot is confirmed to stand still, and has done so since still_since_ms (default: t_ms). Older
        views are not used, because the way that the robot has driven after them is unknown."""
        if (
            type(mode) is not str
            or mode not in MODE_LIMITS_UM
            or locked is not True
            or not _is_natural(t_ms)
            or not (still_since_ms is None or (_is_natural(still_since_ms) and still_since_ms <= t_ms))
            or not _is_natural(epoch)
            or epoch <= self.epoch
            or t_ms < max(self.last_ms, self.lock_until_ms)
            or self.state not in ("LOCKED", "BRAKE", "FAULT")
        ):
            return False
        self.mode = mode
        self.epoch = epoch
        self.last_ms = t_ms
        self.still_since_ms = t_ms if still_since_ms is None else still_since_ms
        self.release_ms = -1
        self.rx_ms = -1
        self.pending_um = None
        self.ticket = None
        self.previous = ()
        self.state = "READY"
        self.block_reason = ""
        return True

    def push(self, mode: str, epoch: int, t_ms: int, v_mps: float, w_rps: float) -> bool:
        if (
            self.state not in ("READY", "RUN")
            or type(mode) is not str
            or mode != self.mode
            or not _is_natural(epoch)
            or epoch != self.epoch
        ):
            return False
        if not _is_natural(t_ms) or t_ms <= self.rx_ms or t_ms < self.last_ms:
            self.block_reason = "ORDER"
            return False
        self.rx_ms = t_ms
        if not all(type(x) in (float, int) and -10.0 <= x <= 10.0 and isfinite(x) for x in (v_mps, w_rps)):
            self.block_reason = "INVALID"
            return False
        neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
        aim = (
            max(-neg_cap, min(pos_cap, round(v_mps * _MICRO))),
            max(-turn_cap, min(turn_cap, round(w_rps * _MICRO))),
        )
        if aim == (0, 0):
            self.block_reason = "STOP"
        self.pending_um = aim
        return True

    def _refuse(self, reason: str, fault: bool = False) -> Decision:
        self.pending_um = None
        self.block_reason = ""
        if self.ticket is not None:
            self.lock_until_ms = max(self.lock_until_ms, self.ticket.lock_by_ms)
            self.state = "BRAKE"
        if fault:
            self.state = "FAULT"
        kind = "FAULT" if fault else ("BACKUP" if self.ticket is not None else "WAIT")
        return Decision(kind=kind, reason=reason)

    def stop(self) -> None:
        """The caller stops the robot itself: whatever was accepted is void, and only a new arm() allows motion."""
        self._refuse("STOP")
        self.state = "BRAKE"

    def tick(
        self,
        t_ms: int,
        view: object,
        elapsed_ns: int,
        *,
        integrity: bool = True,
        receipt: bool = True,
    ) -> Decision:
        if not _is_natural(t_ms) or t_ms < self.last_ms or t_ms <= self.release_ms:
            return self._refuse("CLOCK", fault=True)
        self.last_ms = t_ms
        if self.state not in ("READY", "RUN"):
            return self._refuse("NOT_ARMED", fault=(self.state == "FAULT"))
        if integrity is not True:
            return self._refuse("UNTRUSTED_SUFFIX", fault=True)
        prev_release = self.release_ms
        self.release_ms = t_ms
        if prev_release >= 0 and (t_ms - prev_release) != 100:
            return self._refuse("MISSED", fault=(t_ms - prev_release) < 100)
        if not _is_natural(elapsed_ns) or elapsed_ns >= 100 * _MICRO:
            return self._refuse("DEADLINE")
        if self.block_reason:
            return self._refuse(self.block_reason)
        if self.pending_um is None or not (0 <= t_ms - self.rx_ms < 100):
            return self._refuse("STALE")
        target_um = self.pending_um
        self.pending_um = None

        if (type(view) is not ObstacleView or not _is_natural(view.t_ms)
                or not self.still_since_ms <= view.t_ms <= t_ms):
            return self._refuse("UNKNOWN")
        previous = self.previous or ((0, 0),)
        g_um = compute_surface_gap_um(view, t_ms + 100, previous)
        if g_um is None:
            return self._refuse("UNKNOWN")

        old_code = previous[0]
        if any(a * b < 0 for a, b in zip(old_code, target_um)):
            return self._refuse("REVERSAL")
        if g_um * _MICRO < backup_stop_pm(old_code):
            return self._refuse("NO_MARGIN")

        assert self.mode is not None
        code = project_safe_command(self.mode, old_code, target_um, g_um, previous[1:])
        if code is None:
            return self._refuse("NO_GRID")
        if receipt is not True:
            return self._refuse("NO_RECEIPT")

        need_pm = travel_bound_pm(previous, code)
        assert need_pm <= g_um * _MICRO, f"travel bound violated: {need_pm} > {g_um * _MICRO}"
        assert backup_stop_pm(code) <= need_pm, "Recursive backup feasibility violated"

        self.ticket = CommandTicket(
            epoch=self.epoch,
            code=code,
            switch_ms=t_ms + 100,
            brake_ms=t_ms + 200,
            lock_by_ms=t_ms + 700,
            margin_pm=g_um * _MICRO - need_pm,
        )
        kept = (code, *previous)
        oldest = kept[HISTORY_TICKETS - 1:]
        if oldest:  # everything beyond the last weight counts as one ticket with the largest speed on each axis
            kept = (*kept[:HISTORY_TICKETS - 1], (max(abs(c[0]) for c in oldest), max(abs(c[1]) for c in oldest)))
        self.previous = kept
        self.state = "RUN"
        return Decision(kind="ACCEPT", reason="EXACT", code=code, surplus_um=g_um)
