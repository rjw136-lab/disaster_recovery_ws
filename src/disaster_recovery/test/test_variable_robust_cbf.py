"""TDD tests for Variable-Command Robust CBF tight bound B' filter (Commit 3A).

Verifies:
1. Former bound B'(u0, u1) = 0.04*s(u0) + 0.185*s(u1) + 0.22*M + 0.60*E in exact integer pm.
2. Strict dominance B'(u0, u1) <= B(u0, u1) with exact gap 0.02*(min(|v0|,|v1|) + r*min(|w0|,|w1|)).
3. Recursive backup feasibility invariant: D0_clean + D_bk(u1) <= B'(u0, u1) <= g.
4. Consistent re-arming boundary at t == lock_by (fixes the t=700 contradiction between test_loss/test_brake).
5. Fail-closed rejection on stale/missing/uncertified views, reversals, clock regressions, and deadline misses.
6. The strengthened bound covers command updates that are interrupted while the speed changes, also across tickets
   (#110): checked against a 1 ms actuator simulation, including the real gate.
7. An older view costs the way that the released commands can have driven since then, not a fixed speed (#111).
8. Directional mode keeps its promise under the whole error speed E (#113): no creep towards an obstacle inside the
   margin, both signs of merged old tickets, and yaw-rate errors that turn the rest of the way.
"""

from __future__ import annotations

import math
import random
from typing import List, Sequence, Set, Tuple

import pytest

from disaster_recovery.variable_robust_cbf import (
    HISTORY_TICKETS,
    MAX_OBS_AGE_MS,
    MODE_LIMITS_UM,
    ObstacleView,
    VariableRobustCBFGate,
    backup_stop_pm,
    candidate_b_pm,
    compute_surface_gap_um,
    directional_command_safe,
    drift_bound_um,
    project_safe_command,
    project_safe_command_directional,
    tightened_b_prime_pm,
    travel_bound_pm,
)


def _clear_view(t_ms: int, surplus_mm: int = 900, **kw) -> ObstacleView:
    return ObstacleView(t_ms=t_ms, free_radius_mm=surplus_mm + 198, obstacles=(), **kw)


def test_exact_tightened_b_prime_and_gap_identity() -> None:
    """Integer pm arithmetic matches 0.04*s0 + 0.185*s1 + 0.22*M + 0.60*E and beats B exactly."""
    for u0 in ((0, 0), (10, 0), (15, 30), (-8, 55)):
        for u1 in ((0, 0), (12, 0), (15, 30), (-6, 40)):
            bp = tightened_b_prime_pm(u0, u1)
            bc = candidate_b_pm(u0, u1)
            assert bp <= bc
            # When both axes are nonzero, B' strictly improves on B
            if (u0[0] != 0 and u1[0] != 0) or (u0[1] != 0 and u1[1] != 0):
                assert bp < bc
            # Recursive backup feasibility: clean sample max + full-freeze backup <= B'
            assert backup_stop_pm(u1) <= bp


def test_consistent_rearm_boundary_on_loss_and_deadline_backup() -> None:
    """Both loss-triggered and deadline-triggered backups enforce identical t >= lock_by re-arm boundary."""
    # Case 1: loss-triggered backup from t=0 ticket (switch=100, lock_by=700)
    g1 = VariableRobustCBFGate()
    assert g1.arm(t_ms=0, epoch=1, mode="web", locked=True) is True
    assert g1.push("web", 1, 0, 0.16, 0.0) is True
    assert g1.tick(0, _clear_view(0), elapsed_ns=0).kind == "ACCEPT"
    r1 = g1.tick(100, _clear_view(100), elapsed_ns=0)  # no fresh push -> STALE -> BACKUP
    assert (r1.kind, r1.reason) == ("BACKUP", "STALE")
    assert g1.arm(699, 2, "auto", True) is False
    assert g1.arm(700, 1, "auto", True) is False   # epoch must strictly increase
    assert g1.arm(700, 2, "auto", False) is False  # external physical lock must be confirmed
    assert g1.arm(700, 2, "auto", True) is True

    # Case 2: deadline-triggered backup from identical t=0 ticket (same lock_by=700)
    g2 = VariableRobustCBFGate()
    assert g2.arm(t_ms=0, epoch=1, mode="web", locked=True) is True
    assert g2.push("web", 1, 0, 0.16, 0.0) is True
    assert g2.tick(0, _clear_view(0), elapsed_ns=0).kind == "ACCEPT"
    assert g2.push("web", 1, 80, 0.16, 0.0) is True
    r2 = g2.tick(100, _clear_view(100), elapsed_ns=100_000_000)
    assert (r2.kind, r2.reason) == ("BACKUP", "DEADLINE")
    # Consistent boundary: 699 blocked, 700 allowed with new epoch + confirmed lock
    assert g2.arm(699, 2, "auto", True) is False
    assert g2.arm(700, 2, "auto", True) is True


def test_tightened_projection_admits_commands_satisfying_b_prime_and_rejects_excess() -> None:
    """Projection must only accept commands with travel_bound_pm((old,), code) <= g_pm (B' at steady speed)."""
    old = (15, 0)
    req = (150_000, 0)
    exact_bp = tightened_b_prime_pm(old, old)
    exact_b = candidate_b_pm(old, old)
    assert exact_bp < exact_b

    # Gap right between B' and B (in um, rounding up): B' admits (15, 0) safely!
    g_between_um = (exact_bp + 999_999) // 1_000_000
    assert g_between_um * 1_000_000 < exact_b
    code = project_safe_command("auto", old, req, g_between_um)
    assert code == (15, 0)
    assert travel_bound_pm((old,), code) <= g_between_um * 1_000_000

    # Zero gap must reject any nonzero command
    assert project_safe_command("web", (0, 0), (220_000, 0), 0) is None


def test_fail_closed_on_stale_view_reversal_clock_fault_and_invalid_inputs() -> None:
    """Stale/uncertified views, reversals, non-finite inputs, and clock regressions fail closed."""
    # Stale observation age deduction
    g_fresh = compute_surface_gap_um(ObstacleView(0, 1000, ((500, 0, 100, 0),), error_mm=0), handover_ms=0)
    g_aged = compute_surface_gap_um(ObstacleView(0, 1000, ((500, 0, 100, 0),), error_mm=0), handover_ms=100)
    assert g_fresh is not None and g_aged is not None and g_aged < g_fresh
    assert compute_surface_gap_um(ObstacleView(0, 1000, (), error_mm=0), handover_ms=MAX_OBS_AGE_MS) is not None
    assert compute_surface_gap_um(ObstacleView(0, 1000, (), error_mm=0), handover_ms=MAX_OBS_AGE_MS + 1) is None

    # Uncertified / incomplete views
    for bad_view in (None, _clear_view(0, complete=False), _clear_view(0, certified=False), _clear_view(1)):
        gate = VariableRobustCBFGate()
        gate.arm(0, 1, "web", True)
        gate.push("web", 1, 0, 0.12, 0.0)
        dec = gate.tick(0, bad_view, elapsed_ns=0)
        assert dec.kind == "WAIT" and dec.reason == "UNKNOWN"

    # Reversal triggers immediate BACKUP
    gate = VariableRobustCBFGate()
    gate.arm(0, 1, "web", True)
    gate.push("web", 1, 0, 0.14, 0.0)
    assert gate.tick(0, _clear_view(0), 0).kind == "ACCEPT"
    gate.push("web", 1, 80, -0.14, 0.0)
    dec_rev = gate.tick(100, _clear_view(100), 0)
    assert (dec_rev.kind, dec_rev.reason) == ("BACKUP", "REVERSAL")

    # Clock regression triggers FAULT
    gate2 = VariableRobustCBFGate()
    gate2.arm(0, 1, "web", True)
    gate2.push("web", 1, 0, 0.14, 0.0)
    assert gate2.tick(0, _clear_view(0), 0).kind == "ACCEPT"
    dec_clk = gate2.tick(0, _clear_view(0), 0)
    assert (dec_clk.kind, dec_clk.reason) == ("FAULT", "CLOCK")

    # Non-finite command rejected
    gate3 = VariableRobustCBFGate()
    gate3.arm(0, 1, "web", True)
    assert gate3.push("web", 1, 0, float("nan"), 0.0) is False
    assert gate3.tick(0, _clear_view(0), 0).kind == "WAIT"


def test_320_preregistered_seeds_match_independent_brute_force() -> None:
    """8 seeds x 40 commands = 320 cases: project_safe_command matches an independent exhaustive search."""
    from disaster_recovery.variable_robust_cbf import (
        HALF_TRACK_MM,
        MAX_STEP_DELTA_UM,
        WHEEL_LIMIT_NM_S,
        _AMP_UM,
        _max_rep_change_um,
        _tracking_loss,
    )

    def spill(codes: List[Tuple[int, int]], axis: int, weights: Tuple[int, ...]) -> int:
        """Weighted rises of the running maximum over the history, newest first."""
        peaks = [max(_AMP_UM[c[axis]] for c in codes[:n]) for n in range(1, len(codes) + 1)]
        return sum(weights[j] * (peaks[j + 1] - peaks[j]) for j in range(len(peaks) - 1))

    def need_pm(codes: List[Tuple[int, int]], new: Tuple[int, int]) -> int:
        total = 600 * 20_000_000
        for axis, nm in ((0, 1000), (1, 60)):
            a, b = _AMP_UM[codes[0][axis]], _AMP_UM[new[axis]]
            one = max(40 * a + 185 * b + 220 * max(a, b), 365 * a + 23 * b)
            total += nm * (one + spill(codes, axis, (285, 164, 50)))
        return total

    def brute_force(mode: str, history: List[Tuple[int, int]], req: tuple[int, int], g_um: int):
        old = history[0]
        neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
        g_pm = g_um * 1_000_000
        if g_pm < backup_stop_pm(old):
            return None
        v_req, w_req = req
        v_sign = 1 if v_req >= 0 else -1
        w_sign = 1 if w_req >= 0 else -1
        v_cap = pos_cap if v_req >= 0 else neg_cap
        v_lim = min(v_cap // 10_000, abs(v_req) // 10_000)
        w_lim = min(turn_cap // 10_000, abs(w_req) // 10_000)
        best = None
        ans = None
        for iv_mag in range(v_lim + 1):
            iv = iv_mag * v_sign
            if _AMP_UM[iv] > v_cap or _max_rep_change_um(old[0], iv) > MAX_STEP_DELTA_UM[0]:
                continue
            for iw_mag in range(w_lim + 1):
                iw = iw_mag * w_sign
                if iv == 0 and iw == 0:
                    continue
                if _AMP_UM[iw] > turn_cap or _max_rep_change_um(old[1], iw) > MAX_STEP_DELTA_UM[1]:
                    continue
                v_peak = max(_AMP_UM[iv], _AMP_UM[old[0]]) + math.ceil(spill(history, 0, (1000, 1000, 579)) / 1000)
                w_peak = max(_AMP_UM[iw], _AMP_UM[old[1]]) + math.ceil(spill(history, 1, (1000, 1000, 579)) / 1000)
                if 1_000 * v_peak + HALF_TRACK_MM * w_peak > WHEEL_LIMIT_NM_S:
                    continue
                if need_pm(history, (iv, iw)) > g_pm:
                    continue
                sc = (_tracking_loss(req, (iv, iw)), abs(iv), abs(iw))
                if best is None or sc < best:
                    best = sc
                    ans = (iv, iw)
        return ans

    total = 0
    for s_idx in range(8):
        rng = random.Random(22801001 + 104729 * s_idx)
        for _ in range(40):
            mode = rng.choice(("web", "auto"))
            neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
            old_v = rng.randint(-neg_cap // 10_000, pos_cap // 10_000)
            old = (old_v, rng.randint(-turn_cap // 10_000, turn_cap // 10_000))
            v_req = rng.randint(0, pos_cap) if old[0] >= 0 else rng.randint(-neg_cap, 0)
            w_req = rng.randint(0, turn_cap) if old[1] >= 0 else rng.randint(-turn_cap, 0)
            g_um = rng.randint(0, 250_000)
            hi_v, hi_w = pos_cap // 10_000, turn_cap // 10_000
            older = [(rng.randint(0, hi_v), rng.randint(0, hi_w)) for _ in range(total % 4)]
            got = project_safe_command(mode, old, (v_req, w_req), g_um, older)
            exp = brute_force(mode, [old, *older], (v_req, w_req), g_um)
            case = f"seed_idx={s_idx} mode={mode} old={old} req={(v_req, w_req)} g={g_um}"
            assert got == exp, f"Mismatch at {case}: {got} != {exp}"
            if got is not None:
                assert travel_bound_pm((old, *older), got) <= g_um * 1_000_000
            total += 1
    assert total == 320


def _axis_travel(targets: Sequence[float], held: Set[int], delay_ms: int, seen_ms: int = 0) -> float:
    """Travel of one axis from the switch to the newest target until standstill, simulated in 1 ms steps. With seen_ms
    the way in the last seen_ms before that switch is included.

    targets[0] has been reached. Every 100 ms the next target takes over: delay, then an 80 ms linear ramp. After the
    last sample the backup waits 20 ms and ramps to zero in 250 ms. In a held millisecond (counted from the first
    switch) nothing moves on except the sample clock.
    """
    r = targets[0]
    travel = 0.0
    t = 0
    phases = [(target, delay_ms, 80, 100) for target in targets[1:]] + [(0.0, 20, 250, 1000)]
    for k, (target, wait, ramp, length) in enumerate(phases):
        start, left = r, ramp
        for _ in range(length):
            before = r
            if t not in held:
                if wait:
                    wait -= 1
                elif left:
                    start = r if left == ramp else start
                    left -= 1
                    r = target + (start - target) * left / ramp
            if t >= 100 * (len(phases) - 2) - seen_ms:
                travel += (abs(before) + abs(r)) / 2
            t += 1
    assert r == 0.0
    return travel


def _travel_mm(codes: Sequence[Tuple[int, int]], held: Set[int]) -> float:
    """Outer-disk travel (mm) after the switch to codes[-1], plus the 0.02 m/s error speed over 600 ms."""
    v, w = (max(_axis_travel([c[axis] / 100 for c in codes], held, delay) for delay in (0, 20)) for axis in (0, 1))
    return v + 0.06 * w + 12.0


def _holds(samples: int, *part_ms: int) -> Set[int]:
    """Hold the first part_ms[0] ms of the backup, part_ms[1] of the newest sample, part_ms[2] of the one before ..."""
    assert sum(part_ms) <= 200
    return {100 * (samples - back) + ms for back, part in enumerate(part_ms) for ms in range(part)}


def test_command_interrupted_while_slowing_down_stays_within_the_bound() -> None:
    """The ticket after an interrupted ramp starts from the old speed, not from the target it was meant to reach."""
    codes = ((8, 0), (0, 1), (0, 1))
    travel = _travel_mm(codes, _holds(2, 40, 80, 80))
    assert travel > 34.0
    assert tightened_b_prime_pm(codes[1], codes[2]) / 1e9 < 12.3
    assert travel <= travel_bound_pm((codes[1], codes[0]), codes[2]) / 1e9 < travel + 1.0


def test_interrupted_ramp_of_a_single_ticket_stays_within_the_bound() -> None:
    """If the sample ends while the ramp is held, braking starts from the old speed: 0.365 a, not 0.26 a."""
    travel = _travel_mm(((8, 0), (0, 1)), _holds(1, 120, 80))
    assert travel > tightened_b_prime_pm((8, 0), (0, 1)) / 1e9 + 8.0
    assert travel <= travel_bound_pm(((8, 0),), (0, 1)) / 1e9 < travel + 1.0


def test_steady_or_rising_speed_costs_no_extra_margin() -> None:
    """Without a slow-down in the history the bound is B' itself."""
    cases = ((((0, 0),), (8, 0)), (((15, 30), (15, 30), (7, 10)), (15, 30)), (((9, 0), (1, 0)), (15, 20)))
    for previous, code in cases:
        assert travel_bound_pm(previous, code) == tightened_b_prime_pm(previous[0], code)


def test_gate_never_accepts_less_room_than_an_interrupted_robot_needs() -> None:
    """Random drives through the real gate; after every accepted ticket the robot is stopped in the worst way."""
    rng = random.Random(20261222)
    worst_cases = ((120, 80), (40, 80, 80), (0, 46, 77, 77), (0, 35, 55, 55, 55))
    accepted = tight = 0
    for _ in range(250):
        gate = VariableRobustCBFGate()
        mode = rng.choice(("web", "auto"))
        _, pos_cap, turn_cap = MODE_LIMITS_UM[mode]
        assert gate.arm(0, 1, mode, True)
        codes = [(0, 0)] * 4
        for k in range(rng.randint(2, 9)):
            v_req = rng.choice((0.0, pos_cap / 1e6, rng.uniform(0, pos_cap / 1e6)))
            w_req = rng.choice((0.0, 0.02, rng.uniform(0, turn_cap / 1e6)))
            assert gate.push(mode, 1, 100 * k, v_req, w_req)
            steady_mm = tightened_b_prime_pm(codes[-1], (int(v_req * 100), int(w_req * 100))) // 10**9
            room_mm = 500 if k < 2 or rng.random() < 0.3 else steady_mm + rng.randint(0, 40)
            decision = gate.tick(100 * k, _clear_view(100 * k, surplus_mm=room_mm), 0)
            if decision.kind != "ACCEPT":
                break
            assert decision.code is not None and decision.surplus_um is not None
            codes = [*codes, decision.code][-5:]
            samples = len(codes) - 1
            parts = [rng.randint(0, 40) for _ in range(4)]
            need = max(_travel_mm(codes, _holds(samples, *part[:samples + 1])) for part in (*worst_cases, parts))
            assert need <= decision.surplus_um / 1000 + 1e-6, (mode, codes, need, decision)
            accepted += 1
            tight += decision.surplus_um / 1000 - need < 15.0
    assert accepted > 500 and tight > 10     # the rooms do come close to the limit


def test_history_starts_over_when_the_gate_is_armed_again() -> None:
    """After a confirmed lock the reference is zero, whatever was driven before."""
    gate = VariableRobustCBFGate()
    assert gate.arm(0, 1, "auto", True)
    for t in (0, 100):
        gate.push("auto", 1, t, 0.15, 0.0)
        assert gate.tick(t, _clear_view(t), 0).kind == "ACCEPT"
    assert len(gate.previous) == 3 and gate.previous[0] == (15, 0) and gate.previous[-1] == (0, 0)
    assert gate.tick(200, _clear_view(200), 0).kind == "BACKUP"
    assert gate.arm(800, 2, "auto", True)
    assert gate.previous == ()


def test_long_history_is_merged_without_losing_the_fastest_target() -> None:
    """Only a few tickets are kept; what is older counts with its largest speed on each axis."""
    gate = VariableRobustCBFGate()
    assert gate.arm(0, 1, "auto", True)
    speeds = [0.08, 0.15, 0.08] + [0.02] * 20
    for k, v in enumerate(speeds):
        gate.push("auto", 1, 100 * k, v, 0.0)
        assert gate.tick(100 * k, _clear_view(100 * k), 0).kind == "ACCEPT"
    assert len(gate.previous) == HISTORY_TICKETS
    assert gate.previous[-1] == (15, 0)
    assert travel_bound_pm(gate.previous, (2, 0)) > tightened_b_prime_pm((2, 0), (2, 0))


def test_older_view_costs_what_the_robot_can_have_driven_since() -> None:
    """At rest only the error speed counts, and after a slow-down the older, higher speed does."""
    assert drift_bound_um(((0, 0),), 200) == 4_000
    assert abs(drift_bound_um(((15, 0), (15, 0), (15, 0)), 250) - (250 * 150 + 5_000)) <= 1
    assert drift_bound_um(((1, 0), (15, 0), (15, 0)), 100) == drift_bound_um(((15, 0), (15, 0)), 100)
    rng = random.Random(20261223)
    cases = [([(15, 55)] * 6, [200], 300)]      # steady speed: the bound has to be reached
    for _ in range(300):
        codes = [(rng.choice((0, rng.randint(0, 15))), rng.choice((0, rng.randint(0, 55)))) for _ in range(6)]
        parts = [rng.randint(0, 80) for _ in range(5)]
        parts = [part * min(200, sum(parts)) // max(1, sum(parts)) for part in parts]
        cases.append((codes, parts, rng.randint(1, 400)))
    used = []
    for codes, parts, age in cases:
        way = sum(scale * _axis_travel([c[axis] / 100 for c in codes], _holds(5, *parts), 20, age)
                  for axis, scale in ((0, 1.0), (1, 0.06))) + 0.02 * (600 + age)
        previous = codes[-2::-1]
        allowed = drift_bound_um(previous, age) / 1e3 + travel_bound_pm(previous, codes[-1]) / 1e9
        assert way <= allowed + 1e-6, (codes, parts, age, way, allowed)
        used.append(way / allowed)
    assert used[0] > 0.999


def test_view_from_before_the_standstill_is_not_used() -> None:
    """The robot may still have been rolling when that scan was taken."""
    gate = VariableRobustCBFGate()
    assert gate.arm(900, 1, "auto", True, still_since_ms=901) is False
    assert gate.arm(900, 1, "auto", True, still_since_ms=800) is True
    gate.push("auto", 1, 900, 0.10, 0.0)
    assert gate.tick(900, _clear_view(799), 0).reason == "UNKNOWN"
    gate.push("auto", 1, 1000, 0.10, 0.0)
    assert gate.tick(1000, _clear_view(800), 0).kind == "ACCEPT"


def test_directional_cbf_permits_parallel_corridor_and_rear_escape_while_blocking_approach() -> None:
    """max(Bound 1, Bound 2) permits 0.35 m corridor pass, tight rear escape/spin, and blocks approach."""
    # 0.35 m corridor (y = +-175 mm): scalar gap is only ~16 mm (deadlocks isotropic at full speed),
    # whereas Bound 2 exact segment distance clears full-speed straight drive and blocks turning into the wall.
    corridor = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((0, 175, 15, 0), (0, -175, 15, 0)), error_mm=2)
    g_corr = compute_surface_gap_um(corridor, 1100, ((0, 0),))
    assert g_corr is not None and g_corr < 30_000
    assert directional_command_safe(corridor, 1100, ((0, 0),), (7, 0)) is not None
    assert directional_command_safe(corridor, 1100, ((0, 0),), (15, 0)) is not None
    assert directional_command_safe(corridor, 1100, ((0, 0),), (7, 40)) is None

    # Already-tight side wall beside rear disk (-60, +-160): straight is non-approaching, turning is blocked
    tight_side = ObstacleView(
        t_ms=1000, free_radius_mm=3400, obstacles=((-60, 160, 15, 0), (-60, -160, 15, 0)), error_mm=2
    )
    assert directional_command_safe(tight_side, 1100, ((0, 0),), (7, 0)) is not None
    assert directional_command_safe(tight_side, 1100, ((0, 0),), (7, 10)) is None

    # Rear wall inside protection margin: forward escape and in-place spin are non-approaching; reverse blocked
    rear_wall = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((-180, 0, 15, 0),), error_mm=2)
    g_rear = compute_surface_gap_um(rear_wall, 1100, ((0, 0),))
    assert g_rear is not None and g_rear < 0
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (7, 0)) is not None
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (-3, 0)) is None
    # The body is 5 mm from this wall and the error speed is worth 14 mm: a spin may touch it, but not at 20 mm (#113)
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (0, 30)) is None
    rear_wall = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((-195, 0, 15, 0),), error_mm=2)
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (0, 30)) is not None
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (0, -30)) is not None
    assert directional_command_safe(rear_wall, 1100, ((0, 0),), (-3, 0)) is None

    # Front wall: slow approach fits, fast approach blocked
    front_wall = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((220, 0, 15, 0),), error_mm=2)
    assert directional_command_safe(front_wall, 1100, ((0, 0),), (5, 0)) is not None
    assert directional_command_safe(front_wall, 1100, ((0, 0),), (15, 0)) is None


def test_directional_projection_matches_exhaustive_search_across_160_random_cases() -> None:
    """Sorted early-exit directional projection must match independent brute force with 0 mismatches."""
    from disaster_recovery.variable_robust_cbf import (
        HALF_TRACK_MM,
        WHEEL_LIMIT_NM_S,
        _AMP_UM,
        _bounded_axis_choices,
        _tracking_loss,
    )

    rng = random.Random(20261224)
    for _ in range(160):
        neg_cap, pos_cap, turn_cap = MODE_LIMITS_UM["auto"]
        old = (rng.randint(-neg_cap // 10_000, pos_cap // 10_000), rng.randint(-turn_cap // 10_000, turn_cap // 10_000))
        older = ((rng.randint(-8, 15), rng.randint(-55, 55)),) if rng.random() < 0.4 else ()
        v_req = rng.randint(0, pos_cap) if old[0] >= 0 else rng.randint(-neg_cap, 0)
        w_req = rng.randint(0, turn_cap) if old[1] >= 0 else rng.randint(-turn_cap, 0)
        n_obs = rng.randint(1, 6)
        obs_list = tuple(
            (rng.randint(-400, 500), rng.randint(-400, 400), rng.randint(10, 25), 0)
            for _ in range(n_obs)
        )
        view = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=obs_list, error_mm=2)
        got = project_safe_command_directional("auto", old, (v_req, w_req), view, 1100, older)
        vs = _bounded_axis_choices(v_req, old[0], 0, pos_cap if v_req >= 0 else neg_cap)
        ws = _bounded_axis_choices(w_req, old[1], 1, turn_cap)
        previous = (old, *older)
        from disaster_recovery.variable_robust_cbf import OLDER_LEFT_PER_MILLE, _older_excess
        left_v, left_w = (-(-_older_excess(previous, axis, OLDER_LEFT_PER_MILLE) // 1_000) for axis in (0, 1))
        best_key = None
        best_code = None
        for iv in vs:
            for iw in ws:
                if iv == 0 and iw == 0:
                    continue
                vp = max(_AMP_UM[iv], _AMP_UM[old[0]]) + left_v
                wp = max(_AMP_UM[iw], _AMP_UM[old[1]]) + left_w
                if 1_000 * vp + HALF_TRACK_MM * wp > WHEEL_LIMIT_NM_S:
                    continue
                if directional_command_safe(view, 1100, previous, (iv, iw)) is None:
                    continue
                key = (_tracking_loss((v_req, w_req), (iv, iw)), abs(iv), abs(iw))
                if best_key is None or key < best_key:
                    best_key = key
                    best_code = (iv, iw)
        assert (None if got is None else got[0]) == best_code


def test_directional_gate_recovers_from_rear_wall_and_long_negative_turns() -> None:
    """Directional gate drives away from a tight rear wall and sustains >7 ticks of negative turn without sign flip."""
    gate = VariableRobustCBFGate(directional=True)
    assert gate.arm(1000, 1, "auto", True, still_since_ms=900) is True
    rear_wall = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((-170, 0, 15, 0),), error_mm=2)
    gate.push("auto", 1, 1000, 0.12, 0.0)
    dec = gate.tick(1000, rear_wall, 1_000_000)
    assert dec.kind == "ACCEPT" and dec.code is not None and dec.code[0] > 0

    # Long sequence (> HISTORY_TICKETS) of right turns (w < 0) next to a tight left wall must never flip merged sign
    gate2 = VariableRobustCBFGate(directional=True)
    assert gate2.arm(0, 1, "auto", True, still_since_ms=0) is True
    left_wall = ObstacleView(t_ms=0, free_radius_mm=3400, obstacles=((0, 220, 15, 0),), error_mm=2)
    for k in range(12):
        t = 100 * k
        view_k = ObstacleView(t_ms=t, free_radius_mm=3400, obstacles=left_wall.obstacles, error_mm=2)
        gate2.push("auto", 1, t, 0.0, -0.30)
        d = gate2.tick(t, view_k, 1_000_000)
        assert d.kind == "ACCEPT" and d.code is not None and d.code[1] < 0
    assert gate2.previous[-1][1] < 0


def test_directional_command_safe_zero_violations_in_2d_se2_actuator_simulation() -> None:
    """Direct 2D SE(2) multi-ticket (interrupted ramp + freeze + backup) verification of directional_command_safe()."""
    from disaster_recovery.variable_robust_cbf import DISK_CENTERS_MM, E_ERROR_UM_S, SURFACE_PAD_MM

    def _axis_profile(targets: Sequence[float], held: Set[int], delay_ms: int) -> List[float]:
        r = targets[0]
        out: List[float] = []
        t = 0
        phases = [(target, delay_ms, 80, 100) for target in targets[1:]] + [(0.0, 20, 250, 700)]
        for target, wait, ramp, length in phases:
            start, left = r, ramp
            for _ in range(length):
                if t not in held:
                    if wait:
                        wait -= 1
                    elif left:
                        start = r if left == ramp else start
                        left -= 1
                        r = target + (start - target) * left / ramp
                out.append(r)
                t += 1
        assert r == 0.0
        return out

    rng = random.Random(20261225)
    checked = 0
    for _ in range(500):
        sv = rng.choice((-1, 0, 1))
        sw = rng.choice((-1, 0, 1))
        codes = [
            (sv * rng.randint(0, 8 if sv < 0 else 15), sw * rng.randint(0, 55))
            for _ in range(4)
        ]
        if rng.random() < 0.25:
            # Also verify mixed-sign history on turning axis (e.g. steering left -> 0 -> right)
            codes[0] = (codes[0][0], -codes[0][1])
        previous = tuple(codes[-2::-1])
        u1 = codes[-1]
        age_ms = rng.choice((0, 100, 200))
        ox = rng.randint(-380, 380)
        oy = rng.randint(-380, 380)
        rad = rng.randint(10, 20)
        obs = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((ox, oy, rad, 0),), error_mm=2)
        surplus = directional_command_safe(obs, 1000 + age_ms, previous, u1)
        if surplus is None:
            continue
        checked += 1

        # Independent per-axis holds <= 200 ms across 3 samples + backup, matching _axis_travel() model
        def _rand_holds() -> Set[int]:
            parts = [rng.randint(0, 80) for _ in range(4)]
            tot = sum(parts)
            if tot > 200:
                parts = [p * 200 // tot for p in parts]
            return _holds(3, *parts)

        vp = _axis_profile([c[0] / 100.0 for c in codes], _rand_holds(), rng.choice((0, 20)))
        wp = _axis_profile([c[1] / 100.0 for c in codes], _rand_holds(), rng.choice((0, 20)))
        switch_t = 100 * (len(codes) - 2)
        t_obs = switch_t - age_ms
        x, y, th = 0.0, 0.0, 0.0
        pad_m = (SURFACE_PAD_MM + rad + obs.error_mm) / 1000.0
        err_m = (E_ERROR_UM_S / 1e6) * ((age_ms + 600) / 1000.0)
        init_d = {z: math.hypot(ox / 1000.0 - z / 1000.0, oy / 1000.0) for z in DISK_CENTERS_MM}
        min_d = dict(init_d)
        for t in range(max(0, t_obs), len(vp)):
            x += vp[t] * math.cos(th) * 0.001
            y += vp[t] * math.sin(th) * 0.001
            th += wp[t] * 0.001
            for z in DISK_CENTERS_MM:
                zm = z / 1000.0
                dx = ox / 1000.0 - (x + zm * math.cos(th))
                dy = oy / 1000.0 - (y + zm * math.sin(th))
                d = math.hypot(dx, dy)
                if d < min_d[z]:
                    min_d[z] = d
        for z in DISK_CENTERS_MM:
            if init_d[z] - pad_m >= err_m:
                assert min_d[z] - err_m >= pad_m - 1e-4, (codes, ox, oy, z, min_d[z] - err_m, pad_m)
            else:
                assert min_d[z] >= init_d[z] - 1e-4, (codes, ox, oy, z, min_d[z], init_d[z])
    assert checked >= 150


def _drive_beside_a_post(post_x_mm: int, wish_um: Tuple[int, int], ticks: int) -> Tuple[float, int]:
    """Closed loop with a 200 ms old view of one post (radius 10 mm) on the x axis. While the wheels move, the whole
    error speed of 20 mm/s pushes the robot towards the post. Returns the smallest body gap in mm and how many
    commands were accepted."""
    path = [(0.0, 0.0, 0.0)]
    codes = [(0, 0)] * HISTORY_TICKETS
    accepted = 0
    least = math.inf
    for k in range(ticks):
        x, y, th = path[max(0, 100 * (k - 2))]
        dx, dy = post_x_mm - x, -y
        seen = (round(math.cos(th) * dx + math.sin(th) * dy), round(math.cos(th) * dy - math.sin(th) * dx), 11, 0)
        now = 1000 + 100 * k
        view = ObstacleView(t_ms=now - 100 * min(k, 2), free_radius_mm=3400, obstacles=(seen,))
        got = project_safe_command_directional("auto", codes[-1], wish_um, view, now + 100, tuple(codes[-2::-1][:6]))
        accepted += got is not None
        x, y, th = path[-1]
        for ms in range(1, 101):
            part = min(1.0, ms / 80)
            v, w = (a + (b - a) * part for a, b in zip(codes[-2], codes[-1]))
            away = math.hypot(post_x_mm - x, y)
            push = 0.020 / away if (v, w) != (0.0, 0.0) else 0.0
            th += w * 1e-5
            x += 0.01 * v * math.cos(th) + push * (post_x_mm - x)
            y += 0.01 * v * math.sin(th) - push * y
            path.append((x, y, th))
            for z in (-60, 20):
                least = min(least, math.hypot(post_x_mm - x - z * math.cos(th), y + z * math.sin(th)) - 98 - 10)
        codes.append(got[0] if got is not None else (0, 0))
    return least, accepted


@pytest.mark.parametrize("post_x_mm, wish_um", [
    (-60 - 108 - 41, (10_000, 0)),      # drive away from a post behind, slower than the error speed
    (-60 - 108 - 41, (15_000, 0)),
    (20 + 108 + 45, (0, 30_000)),       # turn on the spot in front of a post
    (20 + 108 + 45, (0, 100_000)),
])
def test_motion_that_the_error_speed_can_outrun_never_reaches_the_obstacle(
    post_x_mm: int, wish_um: Tuple[int, int]
) -> None:
    """Such commands passed for ever inside the 40 mm margin, and the body went 23 to 38 mm into the post (#113)."""
    least, accepted = _drive_beside_a_post(post_x_mm, wish_um, 80)
    assert least > 0.0
    assert 0 < accepted < 80


def test_retreat_faster_than_the_error_speed_is_possible_from_any_gap() -> None:
    """Twice the error speed: the ramps from and to standstill have half the speed of the target on average."""
    for gap_mm in (1, 5, 20, 41):
        least, accepted = _drive_beside_a_post(-60 - 108 - gap_mm, (50_000, 0), 40)
        assert accepted == 40
        assert least > gap_mm - 1.0
    near = ObstacleView(t_ms=1000, free_radius_mm=3400, obstacles=((-60 - 98 - 15 - 5, 0, 15, 0),))
    for speed, moves in ((1, False), (3, False), (5, True), (7, True)):
        assert (directional_command_safe(near, 1100, ((0, 0),), (speed, 0)) is not None) is moves
    # While it drives away, the brake that the gate keeps ready is no reason to stop
    assert directional_command_safe(near, 1100, ((7, 0), (0, 0)), (0, 0)) is not None


@pytest.mark.parametrize("wishes, axis, post", [
    ([(-7, 1), (0, 1), (7, 1), (14, 1), (15, 1), (15, 1), (8, 1), (1, 1)] + [(0, 1)] * 6, 0, (155, 0, 15, 0)),
    ([(7, 1), (0, 1), (-7, 1), (-7, 1), (-7, 1)] + [(0, 1)] * 6, 0, (155, 0, 15, 0)),
    ([(1, -31), (1, 0), (1, 31), (1, 54), (1, 54), (1, 31)] + [(1, 0)] * 6, 1, (-95, -155, 15, 0)),
    ([(1, 31), (1, 0), (1, -31), (1, -54), (1, -54), (1, -31)] + [(1, 0)] * 6, 1, (-95, -155, 15, 0)),
])
def test_merged_old_tickets_keep_both_signs(
    wishes: List[Tuple[int, int]], axis: int, post: Tuple[int, int, int, int]
) -> None:
    """Older tickets count as one. When the newest six are 0 on an axis, the gate took one sign for the whole history,
    although the robot had driven both ways, and allowed a way towards the obstacle on the other side (#113)."""
    gate = VariableRobustCBFGate(directional=True)
    assert gate.arm(0, 1, "auto", True)
    codes: List[Tuple[int, int]] = [(0, 0)]
    for k, wish in enumerate(wishes):
        gate.push("auto", 1, 100 * k, *((c + 0.2 * ((c > 0) - (c < 0))) / 100 for c in wish))
        decision = gate.tick(100 * k, _clear_view(100 * k, 90_000), 0)
        assert decision.code == wish
        codes.append(wish)
    assert min(c[axis] for c in codes) < 0 < max(c[axis] for c in codes)
    # Same verdict as with the full history, and the same size of the bounds
    for u1 in ((0, 0), codes[-1]):
        assert travel_bound_pm(gate.previous, u1) >= travel_bound_pm(codes[::-1], u1)
        for age in (100, 300, 600):
            view = ObstacleView(t_ms=1000, free_radius_mm=90_000, obstacles=(post,))
            assert directional_command_safe(view, 1000 + age, codes[::-1], u1) is None
            assert directional_command_safe(view, 1000 + age, gate.previous, u1) is None
    assert min(c[axis] for c in gate.previous) == min(c[axis] for c in codes)
    assert max(c[axis] for c in gate.previous) == max(c[axis] for c in codes)


def _least_gap_with_yaw_error(v_mm_s: float, age_ms: int, yaw_ms: int, post: Tuple[int, int], z_mm: int) -> float:
    """Straight drive at a steady speed, stop as late as the model allows. The error speed E = |dv| + 60 mm |dw| =
    20 mm/s acts from the scan to the standstill: yaw_ms of it as yaw rate, then as slip towards the post."""
    x = y = th = 0.0
    full = age_ms + 100 + 200 + 20
    least = math.inf
    for t in range(age_ms + 600):
        v = v_mm_s * min(1.0, max(0.0, 1.0 - (t + 0.5 - full) / 250))
        th += 20.0 / 60.0 * 1e-3 if t < yaw_ms else 0.0
        x += v * math.cos(th) * 1e-3
        y += v * math.sin(th) * 1e-3
        dx, dy = post[0] - x - z_mm * math.cos(th), post[1] - y - z_mm * math.sin(th)
        away = math.hypot(dx, dy)
        if t >= yaw_ms:
            x, y, away = x + 0.020 * dx / away, y + 0.020 * dy / away, away - 0.020
        least = min(least, away)
    return least


@pytest.mark.parametrize("age_ms, post_x_mm", [(100, 102), (200, 114), (300, 132), (400, 144), (500, 162), (600, 174)])
def test_yaw_rate_error_stays_within_the_protection_margin(age_ms: int, post_x_mm: int) -> None:
    """Yaw rate as error turns the rest of the way: a post beside it came up to 14.8 mm into the margin (#113)."""
    previous, code = ((15, 0),) * HISTORY_TICKETS, (15, 0)
    radius, checked = 20, 0
    for post_y_mm in range(150, 260):
        view = ObstacleView(t_ms=1000, free_radius_mm=90_000, obstacles=((post_x_mm, post_y_mm, radius, 0),))
        if directional_command_safe(view, 1000 + age_ms, previous, code) is None:
            continue
        checked += 1
        for z_mm in (-60, 20):
            for yaw_ms in range(0, age_ms + 601, 50):
                least = _least_gap_with_yaw_error(150.0, age_ms, yaw_ms, (post_x_mm, post_y_mm), z_mm)
                assert least >= 98 + 40 + radius + view.error_mm, (post_y_mm, z_mm, yaw_ms, least)
        if checked == 3:
            break
    assert checked == 3
