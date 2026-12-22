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
from math import ceil, cos, floor, isfinite, isqrt, sin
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
_HALF_PI_URAD = 1_570_796  # floor((pi / 2) * 1e6)
# From a switch at steady speed to standstill (#113): sample 100 + hold 200 + wait 20 + half of the 250 ms ramp
STEADY_TRAVEL_MS = 445
# Slowest retreat that gains on the error speed. In the ramps from and to standstill the mean speed is half the target,
# so any slower command can end closer to the obstacle than it started (#113).
RETREAT_UM_S = 2 * E_ERROR_UM_S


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


def _axis_travel_bound_um_ms(previous: Sequence[Tuple[int, int]], u1: Tuple[int, int], axis: int) -> int:
    """Single-axis worst-case travel from switch to standstill in (um/s)*ms = nm (axis 0) or nrad (axis 1)."""
    one = _axis_ticket_um_ms(_AMP_UM[previous[0][axis]], _AMP_UM[u1[axis]])
    return one + _older_excess(previous, axis, OLDER_TRAVEL_MS)


def _axis_drift_bound_um(previous: Sequence[Tuple[int, int]], age_ms: int, axis: int) -> int:
    """Single-axis worst-case travel in the last age_ms before a switch, in um (axis 0) or urad (axis 1)."""
    total_nm = 0
    for i in range(-(-age_ms // 100)):
        ms = min(100, age_ms - 100 * i)
        target = previous[min(i, len(previous) - 1)]
        older = previous[i + 1:] or previous[-1:]
        left = _AMP_UM[older[0][axis]] - (-_older_excess(older, axis, OLDER_LEFT_PER_MILLE) // 1_000)
        total_nm += ms * max(_AMP_UM[target[axis]], left)
    return -(-total_nm // 1_000)


def _validate_obstacle_view(obs: object, handover_ms: int) -> Optional[int]:
    """Validate ObstacleView and return age_ms in [0, MAX_OBS_AGE_MS], or None if invalid/stale."""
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
    return handover_ms - obs.t_ms


def _axis_sign(previous: Sequence[Tuple[int, int]], u1: Tuple[int, int], axis: int) -> Optional[int]:
    """Return constant sign {-1, 0, +1} across previous + u1 on one axis, or None if mixed signs exist."""
    has_pos = u1[axis] > 0 or any(c[axis] > 0 for c in previous)
    has_neg = u1[axis] < 0 or any(c[axis] < 0 for c in previous)
    if has_pos and has_neg:
        return None
    return 1 if has_pos else (-1 if has_neg else 0)


def _yaw_error_um(z_mm: int, sv: Optional[int], v_tot_um: int, v_peak_um: int, age_ms: int, cos_lo_u: int) -> int:
    """What the error speed can add to its own travel E * (age + 600 ms) for the disk centre at z_mm (#113).

    E bounds |dv| + r |dw| with r = 60 mm. A yaw-rate error dw turns the rest of the way as well as the disk around the
    base, so the disk moves by dw times its lever arm, the distance between the base now and the disk at standstill.
    With at most D mm still to drive, that arm is at most |z| + (D - k)+, k = 2 |z| cos(turn) if the disk trails behind
    the base and 0 otherwise. Whatever exceeds r adds E / r * (|z| + (D - k)+ - r)+ to the error speed. D is at most
    v_tot, falls no faster than v_peak and ends STEADY_TRAVEL_MS after the switch, apart from the tail of the brake ramp
    (v_peak / 384 s^2). The integral over the time is then exact at steady speed. cos_lo_u: lower bound of cos(turn).
    """
    slack_um = 1_000 * (MAX_OFFSET_MM - abs(z_mm))
    if sv is not None and sv * z_mm < 0:
        slack_um += 2 * abs(z_mm) * cos_lo_u // 1_000
    over_um = v_tot_um - slack_um
    if over_um <= 0:
        return 0
    # over * (age + STEADY_TRAVEL_MS - (v_tot + slack) / (2 v_peak)) + v_peak / 384 s^2, times E / r
    left = max(1_000 * over_um, 2 * v_peak_um * (age_ms + STEADY_TRAVEL_MS) - 1_000 * (v_tot_um + slack_um))
    area_um_ms = -(-over_um * left // (2 * v_peak_um)) + -(-v_peak_um * 1_000 // 384)
    return -(-area_um_ms * E_ERROR_UM_S // (MAX_OFFSET_MM * _MICRO))


def _half_interval_upper_u(a_num_um: int, b_num_um: int, dist_um: int, c_t_u: int, s_t_u: int) -> int:
    """Exact conservative upper bound (in _MICRO scale) on max_{al in [0, T]} (a*cos(al) + b*sin(al))_+.

    Here a = a_num_um / dist_exact, b = b_num_um / dist_exact, with dist_um <= dist_exact < dist_um + 1,
    and c_t_u / _MICRO <= cos(T), s_t_u / _MICRO >= sin(T) for T in [0, pi/2]. Proved in Wolfram.
    """
    if b_num_um <= 0:
        if a_num_um <= 0:
            return 0
        return min(_MICRO, -(-(a_num_um * _MICRO) // dist_um))
    b_u = min(_MICRO, -(-(b_num_um * _MICRO) // dist_um))
    b_s_u = -(-(b_u * s_t_u) // _MICRO)
    if a_num_um <= 0:
        a_c_u = -(((-a_num_um) * c_t_u) // (dist_um + 1))
        return max(0, min(_MICRO, a_c_u + b_s_u))
    a_u = min(_MICRO, -(-(a_num_um * _MICRO) // dist_um))
    return min(_MICRO, a_u + b_s_u)


def _check_directional_pair(
    z_mm: int,
    dx: int,
    dy: int,
    dist_um: int,
    pad_um: int,
    g_ki_um: int,
    sv: Optional[int],
    sw: Optional[int],
    v_tot_um: int,
    w_tot_urad: int,
    err_um: int,
    iso_tot_um: int,
    retreat_u: int,
    full_turn: bool,
    c_t_u: int,
    s_t_u: int,
) -> Optional[int]:
    """Evaluate max(Bound 1, Bound 2, omnidirectional bound) for one (obstacle, disk) pair. Returns surplus_um or None
    if unsafe. err_um: travel of the error speed for this disk. retreat_u: part (1e-6) of the commanded speed that has
    to point away from an obstacle which the error speed could reach."""
    # Bound 1: Supporting hyperplane + half-interval heading envelope (alpha in [0, Theta_tot])
    if dist_um == 0 or full_turn:
        cv_u = _MICRO if sv != 0 else 0
        cw_u = _MICRO if sw != 0 else 0
    else:
        if sv == 0:
            cv_u = 0
        elif sv is None:
            cv_u = _MICRO
        elif sw is None:
            # Mixed turning sign: theta can span [-Theta, +Theta], so use |ny| conservatively
            cv_u = _half_interval_upper_u(sv * dx * 1_000, abs(dy) * 1_000, dist_um, c_t_u, s_t_u)
        else:
            cv_u = _half_interval_upper_u(sv * dx * 1_000, sv * sw * dy * 1_000, dist_um, c_t_u, s_t_u)

        if sw == 0:
            cw_u = 0
        elif sw is None:
            cw_u = _MICRO
        else:
            sz = 1 if z_mm > 0 else -1
            cw_u = _half_interval_upper_u(sz * sw * dy * 1_000, -sz * dx * 1_000, dist_um, c_t_u, s_t_u)

    app_v_um = -(-(cv_u * v_tot_um) // _MICRO)
    app_w_um = -(-(cw_u * abs(z_mm) * w_tot_urad) // (1_000 * _MICRO))
    dir_ctrl_um = app_v_um + app_w_um
    surplus_um = g_ki_um - min(dir_ctrl_um + err_um, iso_tot_um)

    # Bound 2: Exact straight-segment distance minus rotation deviation (eliminates tangent-plane pessimism)
    if sv is not None:
        dx_um = dx * 1_000
        dy_um = dy * 1_000
        l_star_um = min(v_tot_um, max(0, sv * dx_um)) if sv != 0 else 0
        rem_x_um = dx_um - sv * l_star_um
        d_seg_um = isqrt(rem_x_um * rem_x_um + dy_um * dy_um)
        arc_u = min(2 * _MICRO, w_tot_urad)
        rot_dev_um = -(-(arc_u * v_tot_um) // _MICRO) + -(-(abs(z_mm) * arc_u) // 1_000)
        surplus_um = max(surplus_um, d_seg_um - pad_um - rot_dev_um - err_um)
    if surplus_um >= 0:
        return surplus_um

    # Not enough room for the error speed outside the protection margin: only nominal motion that never approaches, and
    # only while the body itself stays out of its reach, or while the robot drives away faster than it (#113).
    if dir_ctrl_um != 0:
        return None
    if g_ki_um + 1_000 * PROTECTION_MM >= err_um or retreat_u == 0:
        return g_ki_um
    if sv is None or sv * dx >= 0 or full_turn:
        return None
    side_mm = 0 if sw == 0 else abs(dy) if sw is None else max(0, sv * sw * dy)
    away_u = (abs(dx) * c_t_u - side_mm * s_t_u) * 1_000 // (dist_um + 1)
    return g_ki_um if away_u >= retreat_u else None


def _retreat_part_u(code_v: int) -> int:
    """Part (1e-6) of the speed that has to point away: RETREAT_UM_S over the speed. 0 for the brake, which is what a
    refusal leads to anyway."""
    return -(-RETREAT_UM_S * _MICRO // (10_000 * abs(code_v))) if code_v else _MICRO + 1


def _heading_trig_bounds(w_tot_urad: int) -> Tuple[bool, int, int]:
    """Conservative integer (full_turn, cos_lower_u, sin_upper_u) for |theta| <= w_tot_urad / 1e6."""
    if w_tot_urad >= _HALF_PI_URAD:
        return True, 0, _MICRO
    t_rad = w_tot_urad / _MICRO
    s_t_u = min(_MICRO, ceil(sin(t_rad) * _MICRO) + (1 if w_tot_urad > 0 else 0))
    c_t_u = max(0, floor(cos(t_rad) * _MICRO) - (1 if w_tot_urad > 0 else 0))
    return False, c_t_u, s_t_u


def _yaw_error_urad(age_ms: int) -> int:
    """Largest heading error (urad) at standstill when the whole error speed is yaw rate, E / r."""
    return -(-1_000 * E_ERROR_UM_S * (age_ms + 600) // (1_000 * MAX_OFFSET_MM))


def directional_command_safe(
    obs: object,
    handover_ms: int,
    previous: Sequence[Tuple[int, int]],
    u1: Tuple[int, int],
) -> Optional[int]:
    """Check Wolfram/MATLAB-verified directional safety, max(Bound 1, Bound 2, omnidirectional), per obstacle and disk.

    Bound 1 uses the supporting hyperplane lemma with half-interval heading envelope alpha in [0, Theta_tot].
    Bound 2 uses exact straight-segment distance minus rotation deviation min(2, Theta_tot)*(V_tot + |z_k|).
    When an axis has mixed signs across recent tickets (e.g. steering left->0->right without stopping), that
    axis falls back to its omnidirectional worst-case contribution rather than forcing an unnecessary stop.
    For obstacles already inside the protection/error margin (g_ki < err), permits ONLY strictly non-approaching
    nominal motion, enabling safe parallel corridor travel and escape away from rear/side walls. The error speed may
    use up the protection margin then, but not reach the body: closer than that, only a faster retreat passes (#113).

    Returns minimum directional surplus (um) if safe, else None.
    """
    age_ms = _validate_obstacle_view(obs, handover_ms)
    if age_ms is None:
        return None
    assert isinstance(obs, ObstacleView)
    sv = _axis_sign(previous, u1, 0)
    sw = _axis_sign(previous, u1, 1)

    bv_um = -(-_axis_travel_bound_um_ms(previous, u1, 0) // 1_000)
    bw_urad = -(-_axis_travel_bound_um_ms(previous, u1, 1) // 1_000)
    dv_um = _axis_drift_bound_um(previous, age_ms, 0)
    dw_urad = _axis_drift_bound_um(previous, age_ms, 1)
    v_tot_um = dv_um + bv_um
    w_tot_urad = dw_urad + bw_urad
    err_tot_um = -(-((age_ms + 600) * E_ERROR_UM_S) // 1_000)

    # 1. Outer observed free-space boundary remains omnidirectional
    g_free_um = (obs.free_radius_mm - FREE_BOUNDARY_PAD_MM - obs.error_mm) * 1_000
    iso_tot_um = v_tot_um + -(-(MAX_OFFSET_MM * w_tot_urad) // 1_000) + err_tot_um
    if iso_tot_um > g_free_um:
        return None
    min_surplus_um = g_free_um - iso_tot_um

    # 2. Conservative integer trigonometric envelope on |theta| <= w_tot_urad / 1e6, and the error speed per disk
    full_turn, c_t_u, s_t_u = _heading_trig_bounds(w_tot_urad)
    cos_lo_u = _heading_trig_bounds(w_tot_urad + _yaw_error_urad(age_ms))[1]
    v_peak_um = max(_AMP_UM[c[0]] for c in (u1, *previous))
    err_um = [err_tot_um + _yaw_error_um(z, sv, v_tot_um, v_peak_um, age_ms, cos_lo_u) for z in DISK_CENTERS_MM]
    retreat_u = 0 if u1 == (0, 0) else _retreat_part_u(u1[0])

    # 3. Per-obstacle, per-disk directional approach check
    for ox, oy, rad_mm, future_disp_mm in obs.obstacles:
        pad_um = (SURFACE_PAD_MM + rad_mm + future_disp_mm + obs.error_mm) * 1_000
        for z_mm, err_z_um in zip(DISK_CENTERS_MM, err_um):
            dx = ox - z_mm
            dy = oy
            dist_um = isqrt((dx * dx + dy * dy) * _MICRO)
            g_ki_um = dist_um - pad_um
            surplus_ki = _check_directional_pair(
                z_mm, dx, dy, dist_um, pad_um, g_ki_um,
                sv, sw, v_tot_um, w_tot_urad, err_z_um, iso_tot_um, retreat_u, full_turn, c_t_u, s_t_u,
            )
            if surplus_ki is None:
                return None
            min_surplus_um = min(min_surplus_um, surplus_ki)
    return min_surplus_um


def project_safe_command_directional(
    mode: str,
    old_code: Tuple[int, int],
    request_um: Tuple[int, int],
    obs: ObstacleView,
    handover_ms: int,
    older: Sequence[Tuple[int, int]] = (),
) -> Optional[Tuple[Tuple[int, int], int]]:
    """Exact grid minimization under wheel cap and per-obstacle directional_command_safe().

    Precomputes axis tables, prunes provably inactive (obstacle, disk) pairs, sorts active pairs tightest-first
    for fail-fast rejection, and evaluates candidates sorted by (_tracking_loss, |v|, |w|) so the first safe
    candidate is guaranteed to match exhaustive search exactly.
    """
    if mode not in MODE_LIMITS_UM:
        raise ValueError(f"Unknown mode: {mode!r}")
    age_ms = _validate_obstacle_view(obs, handover_ms)
    if age_ms is None:
        return None
    neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
    v_req, w_req = request_um
    vs = _bounded_axis_choices(v_req, old_code[0], 0, pos_cap if v_req >= 0 else neg_cap)
    ws = _bounded_axis_choices(w_req, old_code[1], 1, turn_cap)
    if not vs or not ws:
        return None

    old_v_amp = _AMP_UM[old_code[0]]
    old_w_amp = _AMP_UM[old_code[1]]
    previous = (old_code, *older)
    left_v, left_w = (-(-_older_excess(previous, axis, OLDER_LEFT_PER_MILLE) // 1_000) for axis in (0, 1))
    dv_um = _axis_drift_bound_um(previous, age_ms, 0)
    dw_urad = _axis_drift_bound_um(previous, age_ms, 1)
    err_tot_um = -(-((age_ms + 600) * E_ERROR_UM_S) // 1_000)
    g_free_um = (obs.free_radius_mm - FREE_BOUNDARY_PAD_MM - obs.error_mm) * 1_000

    v_info: Dict[int, Tuple[Optional[int], int]] = {}
    max_v_tot = 0
    for iv in vs:
        v_tot = dv_um + -(-_axis_travel_bound_um_ms(previous, (iv, 0), 0) // 1_000)
        v_info[iv] = (_axis_sign(previous, (iv, 0), 0), v_tot)
        if v_tot > max_v_tot:
            max_v_tot = v_tot

    v_older = max(_AMP_UM[c[0]] for c in previous)
    yaw_error_urad = _yaw_error_urad(age_ms)

    w_info: Dict[int, Tuple[Optional[int], int, bool, int, int, int]] = {}
    max_w_tot = 0
    for iw in ws:
        w_tot = dw_urad + -(-_axis_travel_bound_um_ms(previous, (0, iw), 1) // 1_000)
        ft, ct, st = _heading_trig_bounds(w_tot)
        cos_lo = _heading_trig_bounds(w_tot + yaw_error_urad)[1]
        w_info[iw] = (_axis_sign(previous, (0, iw), 1), w_tot, ft, ct, st, cos_lo)
        if w_tot > max_w_tot:
            max_w_tot = w_tot

    iso_max_um = max_v_tot + -(-(MAX_OFFSET_MM * max_w_tot) // 1_000) + err_tot_um
    active_pairs: list[Tuple[int, int, int, int, int, int]] = []
    for ox, oy, rad_mm, future_disp_mm in obs.obstacles:
        pad_um = (SURFACE_PAD_MM + rad_mm + future_disp_mm + obs.error_mm) * 1_000
        for z_mm in DISK_CENTERS_MM:
            dx = ox - z_mm
            dy = oy
            dist_um = isqrt((dx * dx + dy * dy) * _MICRO)
            g_ki_um = dist_um - pad_um
            if g_ki_um < iso_max_um:
                active_pairs.append((g_ki_um, z_mm, dx, dy, dist_um, pad_um))
    active_pairs.sort(key=lambda item: item[0])

    feasible_wheel: list[Tuple[Tuple[int, int, int], Tuple[int, int]]] = []
    for iv in vs:
        v_peak = max(_AMP_UM[iv], old_v_amp) + left_v
        _, v_tot = v_info[iv]
        for iw in ws:
            if iv == 0 and iw == 0:
                continue
            w_peak = max(_AMP_UM[iw], old_w_amp) + left_w
            if 1_000 * v_peak + HALF_TRACK_MM * w_peak > WHEEL_LIMIT_NM_S:
                continue
            w_tot = w_info[iw][1]
            if v_tot + -(-(MAX_OFFSET_MM * w_tot) // 1_000) + err_tot_um > g_free_um:
                continue
            feasible_wheel.append(((_tracking_loss(request_um, (iv, iw)), abs(iv), abs(iw)), (iv, iw)))
    feasible_wheel.sort(key=lambda item: item[0])

    for _, cand in feasible_wheel:
        sv, v_tot = v_info[cand[0]]
        sw, w_tot, ft, ct, st, cos_lo = w_info[cand[1]]
        v_peak = max(v_older, _AMP_UM[cand[0]])
        err_z = {z: err_tot_um + _yaw_error_um(z, sv, v_tot, v_peak, age_ms, cos_lo) for z in DISK_CENTERS_MM}
        iso_tot = v_tot + -(-(MAX_OFFSET_MM * w_tot) // 1_000) + err_tot_um
        retreat = _retreat_part_u(cand[0])
        ok = True
        for g_ki_um, z_mm, dx, dy, dist_um, pad_um in active_pairs:
            if _check_directional_pair(
                z_mm, dx, dy, dist_um, pad_um, g_ki_um,
                sv, sw, v_tot, w_tot, err_z[z_mm], iso_tot, retreat, ft, ct, st,
            ) is None:
                ok = False
                break
        if ok:
            exact_surplus = directional_command_safe(obs, handover_ms, previous, cand)
            assert exact_surplus is not None
            return cand, exact_surplus
    return None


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

    def __init__(self, *, directional: bool = False) -> None:
        self.directional: bool = bool(directional)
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
        old_code = previous[0]
        if any(a * b < 0 for a, b in zip(old_code, target_um)):
            return self._refuse("REVERSAL")

        assert self.mode is not None
        if self.directional:
            if _validate_obstacle_view(view, t_ms + 100) is None:
                return self._refuse("UNKNOWN")
            # Backup from old_code must remain non-approaching on already-tight obstacles and safe on open ones
            if old_code != (0, 0) and directional_command_safe(view, t_ms + 100, previous, (0, 0)) is None:
                return self._refuse("NO_MARGIN")
            proj = project_safe_command_directional(self.mode, old_code, target_um, view, t_ms + 100, previous[1:])
            if proj is None:
                return self._refuse("NO_GRID")
            code, surplus_um = proj
            if receipt is not True:
                return self._refuse("NO_RECEIPT")
            margin_pm = surplus_um * _MICRO
            g_out_um = surplus_um
        else:
            g_um = compute_surface_gap_um(view, t_ms + 100, previous)
            if g_um is None:
                return self._refuse("UNKNOWN")
            if g_um * _MICRO < backup_stop_pm(old_code):
                return self._refuse("NO_MARGIN")
            code_opt = project_safe_command(self.mode, old_code, target_um, g_um, previous[1:])
            if code_opt is None:
                return self._refuse("NO_GRID")
            code = code_opt
            if receipt is not True:
                return self._refuse("NO_RECEIPT")
            need_pm = travel_bound_pm(previous, code)
            assert need_pm <= g_um * _MICRO, f"travel bound violated: {need_pm} > {g_um * _MICRO}"
            assert backup_stop_pm(code) <= need_pm, "Recursive backup feasibility violated"
            margin_pm = g_um * _MICRO - need_pm
            g_out_um = g_um

        self.ticket = CommandTicket(
            epoch=self.epoch,
            code=code,
            switch_ms=t_ms + 100,
            brake_ms=t_ms + 200,
            lock_by_ms=t_ms + 700,
            margin_pm=margin_pm,
        )
        kept = (code, *previous)
        oldest = kept[HISTORY_TICKETS - 1:]
        if oldest:  # everything beyond the last weight counts as one ticket with the largest speed on each axis
            ends = [sorted((max(0, *(c[axis] for c in oldest)), min(0, *(c[axis] for c in oldest))), key=abs)
                    for axis in (0, 1)]
            other, largest = ((v, w) for v, w in zip(*ends))
            kept = (*kept[:HISTORY_TICKETS - 1], largest)
            if other != (0, 0):     # largest speed the other way: no more travel, but the sign has to be known (#113)
                kept = (*kept, other)
        self.previous = kept
        self.state = "RUN"
        return Decision(kind="ACCEPT", reason="EXACT", code=code, surplus_um=g_out_um)
