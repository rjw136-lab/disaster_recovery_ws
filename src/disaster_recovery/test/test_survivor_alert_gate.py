"""Survivor alert re-trigger cooldown: consecutive-frame confirmation plus rate-limited
re-announcement while a person stays visible, with immediate re-arm on exit (#66 follow-up)."""
import os
import sys

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from disaster_recovery.survivor_alert_gate import SurvivorAlertGate  # noqa: E402


def test_first_confirmation_publishes_after_min_consecutive():
    """A lone frame never alerts; the second consecutive frame confirms and alerts once."""
    gate = SurvivorAlertGate(min_consecutive=2, cooldown_sec=5.0)
    assert gate.update(True, 0.0) is False
    assert gate.update(True, 0.07) is True
    assert gate.update(True, 0.14) is False


def test_cooldown_throttles_reannouncement_while_visible():
    """While the person stays visible, re-alerts happen at most once per cooldown_sec."""
    gate = SurvivorAlertGate(min_consecutive=1, cooldown_sec=5.0)
    assert gate.update(True, 0.0) is True
    assert gate.update(True, 1.0) is False
    assert gate.update(True, 4.99) is False
    assert gate.update(True, 5.0) is True


def test_person_exit_rearms_immediately():
    """A missed frame re-arms the gate so the next confirmation alerts without waiting."""
    gate = SurvivorAlertGate(min_consecutive=1, cooldown_sec=5.0)
    assert gate.update(True, 0.0) is True
    assert gate.update(False, 1.0) is False
    assert gate.update(True, 1.5) is True


def test_zero_cooldown_publishes_every_confirmed_frame():
    """cooldown_sec=0 preserves the legacy publish-every-confirmed-frame behavior."""
    gate = SurvivorAlertGate(min_consecutive=2, cooldown_sec=0.0)
    gate.update(True, 0.0)
    assert gate.update(True, 0.07) is True
    assert gate.update(True, 0.14) is True


def test_flicker_resets_consecutive_and_rearms():
    """Single-frame flicker resets the streak so min_consecutive debouncing still applies."""
    gate = SurvivorAlertGate(min_consecutive=2, cooldown_sec=5.0)
    assert gate.update(True, 0.0) is False
    assert gate.update(False, 0.07) is False
    assert gate.update(True, 0.14) is False
    assert gate.update(True, 0.21) is True


def test_consecutive_count_and_confirmed_exposed_for_overlay():
    """The status overlay reads the live streak; confirmed flips with the streak."""
    gate = SurvivorAlertGate(min_consecutive=2, cooldown_sec=5.0)
    assert gate.consecutive == 0
    assert gate.confirmed is False
    gate.update(True, 0.0)
    assert gate.consecutive == 1
    assert gate.confirmed is False
    gate.update(True, 0.07)
    assert gate.consecutive == 2
    assert gate.confirmed is True
    gate.update(False, 0.14)
    assert gate.consecutive == 0
    assert gate.confirmed is False


def test_nonpositive_inputs_clamp_to_sane_defaults():
    """min_consecutive clamps to 1 and cooldown_sec clamps to 0 so no frame is skipped."""
    gate = SurvivorAlertGate(min_consecutive=0, cooldown_sec=-1.0)
    assert gate.min_consecutive == 1
    assert gate.cooldown_sec == 0.0
    assert gate.update(True, 0.0) is True
