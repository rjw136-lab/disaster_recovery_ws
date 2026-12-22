"""TDD tests for P0 command-inhibit race fix and double-signal shutdown protection (Commit 3B).

Reproduces and verifies fixes for the two P0 static-audit hazards flagged in dev105:
1. Non-zero command slipping out while an emergency/watchdog stop waits for _cmd_lock.
2. A second SIGINT/SIGTERM arriving mid-shutdown interrupting cleanup before stop_robot/destroy_node/shutdown finish.
"""

from __future__ import annotations

import signal
import threading
import time
from types import SimpleNamespace

from disaster_recovery.recovery_controller import (
    RecoveryController,
    shutdown_controller_safely,
)


def _twist(v: float, w: float) -> SimpleNamespace:
    return SimpleNamespace(
        linear=SimpleNamespace(x=float(v), y=0.0, z=0.0),
        angular=SimpleNamespace(x=0.0, y=0.0, z=float(w)),
    )


def test_inhibit_blocks_nonzero_cmd_even_when_triggered_during_lock_contention() -> None:
    """Setting inhibit while another thread holds _cmd_lock must force zero output (no non-zero leak)."""
    c = RecoveryController.__new__(RecoveryController)
    c._cmd_lock = threading.Lock()
    c._cmd_inhibit_event = threading.Event()
    c.last_cmd_v = 0.0
    c.last_cmd_w = 0.0
    published = []
    c.pub_cmd_vel = SimpleNamespace(publish=lambda m: published.append((float(m.linear.x), float(m.angular.z))))
    c.get_logger = lambda: SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)

    lock_acquired = threading.Event()
    release_holder = threading.Event()
    inhibit_done = threading.Event()

    def _holder() -> None:
        with c._cmd_lock:
            lock_acquired.set()
            release_holder.wait(timeout=2.0)

    def _watchdog_inhibit() -> None:
        assert lock_acquired.wait(timeout=2.0)
        # Must set atomic inhibit flag IMMEDIATELY before blocking on _cmd_lock
        c.inhibit_command_output("WATCHDOG_FAULT")
        inhibit_done.set()

    t_hold = threading.Thread(target=_holder)
    t_inh = threading.Thread(target=_watchdog_inhibit)
    t_hold.start()
    t_inh.start()

    # Wait until watchdog thread has called inhibit (inhibit event flips immediately without waiting for lock!)
    deadline = time.monotonic() + 2.0
    while not c._cmd_inhibit_event.is_set() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert c._cmd_inhibit_event.is_set()

    # Now release the holder and attempt a racing non-zero publish
    release_holder.set()
    t_hold.join(timeout=2.0)
    t_inh.join(timeout=2.0)
    assert inhibit_done.is_set()

    ok = c.publish_cmd_vel_safe(_twist(0.18, 0.45))
    assert ok is False
    # Every single published command after inhibit must be (0.0, 0.0) — zero non-zero leaks!
    assert len(published) >= 1
    assert all(v == 0.0 and w == 0.0 for v, w in published)
    assert c.last_cmd_v == 0.0 and c.last_cmd_w == 0.0


def test_shutdown_controller_safely_completes_all_steps_despite_second_signal() -> None:
    """A second SIGINT/SIGTERM injected during step 1 must NOT abort remaining cleanup steps."""
    executed = []

    class _FakeNode:
        def get_logger(self):
            return SimpleNamespace(error=lambda *a, **k: None)

        def inhibit_command_output(self, reason: str = "") -> None:
            executed.append(("inhibit", reason))
            # Simulate a second SIGINT arriving mid-shutdown!
            signal.raise_signal(signal.SIGINT)

        def stop_robot(self) -> None:
            executed.append(("stop_robot",))

        def destroy_node(self) -> None:
            executed.append(("destroy_node",))

    def _fake_rclpy_shutdown() -> None:
        executed.append(("rclpy_shutdown",))

    prev_int = signal.getsignal(signal.SIGINT)
    prev_term = signal.getsignal(signal.SIGTERM)
    try:
        shutdown_controller_safely(_FakeNode(), rclpy_shutdown_fn=_fake_rclpy_shutdown)
    finally:
        # Signal handlers must be restored cleanly after protected shutdown
        assert signal.getsignal(signal.SIGINT) == prev_int
        assert signal.getsignal(signal.SIGTERM) == prev_term

    assert [e[0] for e in executed] == ["inhibit", "stop_robot", "destroy_node", "rclpy_shutdown"]
