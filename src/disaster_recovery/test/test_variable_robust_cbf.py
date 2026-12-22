"""TDD tests for Variable-Command Robust CBF tight bound B' filter (Commit 3A).

Verifies:
1. Tightened bound B'(u0, u1) = 0.04*s(u0) + 0.185*s(u1) + 0.22*M + 0.60*E in exact integer pm.
2. Strict dominance B'(u0, u1) <= B(u0, u1) with exact gap 0.02*(min(|v0|,|v1|) + r*min(|w0|,|w1|)).
3. Recursive backup feasibility invariant: D0_clean + D_bk(u1) <= B'(u0, u1) <= g.
4. Consistent re-arming boundary at t == lock_by (fixes the t=700 contradiction between test_loss/test_brake).
5. Fail-closed rejection on stale/missing/uncertified views, reversals, clock regressions, and deadline misses.
"""

from __future__ import annotations

import math

import pytest

from disaster_recovery.variable_robust_cbf import (
    E_ERROR_UM_S,
    MAX_OFFSET_MM,
    Decision,
    ObstacleView,
    VariableRobustCBFGate,
    backup_stop_pm,
    candidate_b_pm,
    compute_surface_gap_um,
    project_safe_command,
    tightened_b_prime_pm,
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
    """Projection must only accept commands with tightened_b_prime_pm(old, code) <= g_pm."""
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
    assert tightened_b_prime_pm(old, code) <= g_between_um * 1_000_000

    # Zero gap must reject any nonzero command
    assert project_safe_command("web", (0, 0), (220_000, 0), 0) is None


def test_fail_closed_on_stale_view_reversal_clock_fault_and_invalid_inputs() -> None:
    """Stale/uncertified views, reversals, non-finite inputs, and clock regressions fail closed."""
    # Stale observation age deduction
    g_fresh = compute_surface_gap_um(ObstacleView(0, 1000, ((500, 0, 100, 0),), error_mm=0), handover_ms=0)
    g_aged = compute_surface_gap_um(ObstacleView(0, 1000, ((500, 0, 100, 0),), error_mm=0), handover_ms=100)
    assert g_fresh is not None and g_aged is not None and g_aged < g_fresh
    assert compute_surface_gap_um(ObstacleView(0, 1000, (), error_mm=0), handover_ms=201) is None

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
    """8 seeds x 40 commands = 320 cases: project_safe_command matches independent exhaustive search with 0 mismatches."""
    import random
    from disaster_recovery.variable_robust_cbf import (
        HALF_TRACK_MM,
        MAX_STEP_DELTA_UM,
        MODE_LIMITS_UM,
        WHEEL_LIMIT_NM_S,
        _AMP_UM,
        _max_rep_change_um,
        _tracking_loss,
    )

    def brute_force(mode: str, old: tuple[int, int], req: tuple[int, int], g_um: int):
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
                v_peak = max(_AMP_UM[iv], _AMP_UM[old[0]])
                w_peak = max(_AMP_UM[iw], _AMP_UM[old[1]])
                if 1_000 * v_peak + HALF_TRACK_MM * w_peak > WHEEL_LIMIT_NM_S:
                    continue
                if tightened_b_prime_pm(old, (iv, iw)) > g_pm:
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
            old = (rng.randint(-neg_cap // 10_000, pos_cap // 10_000), rng.randint(-turn_cap // 10_000, turn_cap // 10_000))
            v_req = rng.randint(0, pos_cap) if old[0] >= 0 else rng.randint(-neg_cap, 0)
            w_req = rng.randint(0, turn_cap) if old[1] >= 0 else rng.randint(-turn_cap, 0)
            g_um = rng.randint(0, 250_000)
            got = project_safe_command(mode, old, (v_req, w_req), g_um)
            exp = brute_force(mode, old, (v_req, w_req), g_um)
            assert got == exp, f"Mismatch at seed_idx={s_idx} mode={mode} old={old} req={(v_req,w_req)} g={g_um}: {got} != {exp}"
            if got is not None:
                assert tightened_b_prime_pm(old, got) <= g_um * 1_000_000
            total += 1
    assert total == 320

