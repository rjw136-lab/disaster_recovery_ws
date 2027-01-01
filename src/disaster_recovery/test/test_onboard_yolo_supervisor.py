"""Onboard YOLO26n stage 3, task 4: heartbeat failover with failback hysteresis, and the thermal backoff (#56)."""
import os
import sys

import pytest

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from disaster_recovery.onboard_yolo_supervisor import (  # noqa: E402
    FailoverSupervisor,
    ThermalGovernor,
    read_temp_c,
    read_throttled,
)


def _beats(sup, start, stop, step=0.1):
    """Heartbeats at start, start + step, ... up to stop (inclusive), each followed by an update at the same time."""
    t = start
    states = []
    while t <= stop + 1e-9:
        sup.on_heartbeat(t)
        states.append(sup.update(t))
        t = round(t + step, 6)
    return states


def test_never_active_before_first_heartbeat():
    """Before the link has ever been seen the node waits; without that requirement it times out from start_s."""
    assert FailoverSupervisor().update(100.0) is False
    sup = FailoverSupervisor(require_first_heartbeat=False, start_s=0.0)
    assert sup.update(2.99) is False
    assert sup.update(3.01) is True


def test_failover_after_timeout():
    sup = FailoverSupervisor()
    assert not any(_beats(sup, 0.0, 5.0))
    assert sup.update(7.9) is False
    assert sup.seconds_since_heartbeat(7.9) == pytest.approx(2.9)
    assert sup.update(8.01) is True and sup.active is True


def test_failback_after_stable_run():
    sup = FailoverSupervisor()
    _beats(sup, 0.0, 5.0)
    assert sup.update(10.0) is True
    assert all(_beats(sup, 12.0, 13.9))  # 1.9 s of unbroken heartbeats: still active
    assert sup.update(13.95) is True
    sup.on_heartbeat(14.0)
    assert sup.update(14.05) is False and sup.active is False


def test_failback_does_not_count_silence_after_last_heartbeat():
    """1.5 s of heartbeats followed by silence must stay ACTIVE at +2.0 s, not fail back into a blind window."""
    sup = FailoverSupervisor()
    sup.on_heartbeat(0.0)
    assert sup.update(3.5) is True
    assert all(_beats(sup, 10.0, 11.5))
    assert sup.update(12.0) is True and sup.active is True


def test_should_publish_suppressed_during_fresh_failback_window():
    sup = FailoverSupervisor()
    assert sup.should_publish(0.0) is False
    sup.on_heartbeat(0.0)
    assert sup.update(3.5) is True
    assert sup.should_publish(3.5) is True
    sup.on_heartbeat(10.0)
    assert sup.update(10.0) is True
    assert sup.should_publish(10.2) is False
    assert sup.should_publish(10.6) is True
    forced = FailoverSupervisor(force_active=True)
    forced.on_heartbeat(0.0)
    assert forced.should_publish(0.1) is True


def test_failback_needs_unbroken_run():
    """Heartbeats with gaps alternating 0.4 s and 0.6 s never make 2 s without a gap over 0.5 s: stay active."""
    sup = FailoverSupervisor()
    sup.on_heartbeat(0.0)
    assert sup.update(3.5) is True
    t, gaps, i = 4.0, (0.4, 0.6), 0
    while t < 14.0:
        sup.on_heartbeat(t)
        assert sup.update(t) is True, t
        assert sup.update(t + 0.3) is True, t
        t = round(t + gaps[i % 2], 6)
        i += 1


def test_force_active():
    sup = FailoverSupervisor(force_active=True)
    assert all(_beats(sup, 0.0, 5.0))


def test_thermal_hysteresis():
    gov = ThermalGovernor()
    assert [gov.update(c) for c in (60.0, 76.0, 72.0, 70.0)] == [2.5, 1.5, 1.5, 2.5]
    assert gov.update(None) == 2.5 and gov.backoff is False
    gov.update(80.0)
    assert gov.update(None) == 1.5 and gov.backoff is True


def test_temp_reader_tolerates_bad_input(tmp_path):
    good, bad, nan = tmp_path / 'good', tmp_path / 'bad', tmp_path / 'nan'
    good.write_text('54321\n')
    bad.write_text('abc')
    nan.write_text('nan')
    assert read_temp_c(str(good)) == pytest.approx(54.321)
    assert read_temp_c(str(bad)) is None
    assert read_temp_c(str(nan)) is None
    assert read_temp_c(str(tmp_path / 'missing')) is None
    good.write_text('throttled=0x0\n')
    assert read_throttled(str(good)) == 'throttled=0x0'
    assert read_throttled(str(tmp_path / 'missing')) is None
