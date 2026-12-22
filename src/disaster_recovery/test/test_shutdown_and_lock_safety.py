"""TDD tests for P0 command-inhibit race fix and double-signal shutdown protection (Commit 3B).

Reproduces and verifies fixes for the two P0 static-audit hazards flagged in dev105:
1. Non-zero command slipping out while an emergency/watchdog stop waits for _cmd_lock.
2. A second SIGINT/SIGTERM arriving mid-shutdown interrupting cleanup before stop_robot/destroy_node/shutdown finish.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import List, Tuple

import pytest

from disaster_recovery import recovery_controller
from disaster_recovery.recovery_controller import (
    RecoveryController,
    shutdown_controller_safely,
)


def _silent_logger() -> SimpleNamespace:
    return SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)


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
    c.get_logger = _silent_logger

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
    executed: List[str] = []

    class _FakeNode:
        def get_logger(self):
            return SimpleNamespace(error=lambda *a, **k: None)

        def inhibit_command_output(self, reason: str = "") -> None:
            executed.append("inhibit")
            # Simulate a second SIGINT arriving mid-shutdown!
            signal.raise_signal(signal.SIGINT)

        def stop_robot(self) -> None:
            executed.append("stop_robot")

        def destroy_node(self) -> None:
            executed.append("destroy_node")

    def _fake_rclpy_shutdown() -> None:
        executed.append("rclpy_shutdown")

    prev_int = signal.getsignal(signal.SIGINT)
    prev_term = signal.getsignal(signal.SIGTERM)
    try:
        shutdown_controller_safely(_FakeNode(), rclpy_shutdown_fn=_fake_rclpy_shutdown)
    finally:
        # Signal handlers must be restored cleanly after protected shutdown
        assert signal.getsignal(signal.SIGINT) == prev_int
        assert signal.getsignal(signal.SIGTERM) == prev_term

    assert executed == ["inhibit", "stop_robot", "destroy_node", "rclpy_shutdown"]


def test_shutdown_never_leaves_signals_ignored_when_the_old_handler_is_unknown(monkeypatch) -> None:
    """getsignal() is None for handlers installed from C; restoring must not raise or leave SIGINT ignored."""
    node = SimpleNamespace(
        inhibit_command_output=lambda _reason: None, stop_robot=lambda: True, destroy_node=lambda: None)
    before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        with monkeypatch.context() as patched:
            patched.setattr(signal, "getsignal", lambda _sig: None)
            shutdown_controller_safely(node, rclpy_shutdown_fn=lambda: None)
        assert signal.getsignal(signal.SIGINT) == signal.SIG_DFL
        assert signal.getsignal(signal.SIGTERM) == signal.SIG_DFL
    finally:
        for sig, handler in before.items():
            signal.signal(sig, handler)


def test_shutdown_reports_a_stop_command_that_was_not_sent() -> None:
    """If the zero command cannot go out, cleanup still finishes but the failure must be loud."""
    executed: List[str] = []
    errors: List[str] = []
    node = SimpleNamespace(
        inhibit_command_output=lambda _reason: executed.append("inhibit"),
        stop_robot=lambda: False,
        destroy_node=lambda: executed.append("destroy_node"),
        get_logger=lambda: SimpleNamespace(error=errors.append),
    )
    with pytest.raises(RuntimeError, match="cmd_vel"):
        shutdown_controller_safely(node, rclpy_shutdown_fn=lambda: executed.append("rclpy_shutdown"))
    assert executed == ["inhibit", "destroy_node", "rclpy_shutdown"]
    assert len(errors) == 1


@pytest.mark.parametrize("context_open, publish_fails, sent", [
    (True, False, True),
    (True, True, False),
    (False, False, False),
])
def test_stop_robot_tells_whether_the_zero_command_was_sent(
    monkeypatch, context_open: bool, publish_fails: bool, sent: bool
) -> None:
    """stop_robot must not hide a closed context or a failed publish."""
    published: List[Tuple[float, float]] = []
    errors: List[str] = []

    def publish(msg) -> None:
        if publish_fails:
            raise RuntimeError("publisher is gone")
        published.append((msg.linear.x, msg.angular.z))

    c = RecoveryController.__new__(RecoveryController)
    c.last_cmd_v, c.last_cmd_w = 0.1, 0.1
    c.pub_cmd_vel = SimpleNamespace(publish=publish)
    c.get_logger = lambda: SimpleNamespace(error=errors.append)
    monkeypatch.setattr(recovery_controller, "rclpy", SimpleNamespace(ok=lambda: context_open))

    assert c.stop_robot() is sent
    assert published == ([(0.0, 0.0)] if sent else [])
    assert len(errors) == int(publish_fails)
    assert (c.last_cmd_v, c.last_cmd_w) == (0.0, 0.0)


def _commands_seen_when_signalled(signals: List[signal.Signals], tmp_path: Path, monkeypatch) -> tuple:
    """Drive a real controller process, signal it, and return (every cmd_vel it sent, exit code).

    Everything runs on localhost, on a test-only ROS domain and under topic names unique to this process,
    so it can neither reach a robot nor meet a parallel test run.
    """
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Header

    domain, prefix = 101, f"/shutdown_test_{os.getpid()}"
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    package_root = str(Path(recovery_controller.__file__).resolve().parents[1])
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join([package_root, os.environ.get("PYTHONPATH", "")]))
    command = [sys.executable, "-c", "from disaster_recovery.recovery_controller import main; main()", "--ros-args"]
    for topic in ("cmd_vel", "cmd_vel_remote", "odom", "heartbeat", "scan"):
        command += ["-r", f"/{topic}:={prefix}/{topic}"]

    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=domain)
    probe = rclpy.create_node("shutdown_test_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    seen: List[Tuple[float, float]] = []
    probe.create_subscription(Twist, f"{prefix}/cmd_vel", lambda m: seen.append((m.linear.x, m.angular.z)), 50)
    teleop = probe.create_publisher(Twist, f"{prefix}/cmd_vel_remote", 10)
    heartbeat = probe.create_publisher(Header, f"{prefix}/heartbeat", 10)
    odom = probe.create_publisher(Odometry, f"{prefix}/odom", qos_profile_sensor_data)
    drive = Twist()
    drive.linear.x, drive.angular.z = 0.12, 0.10

    def operator_keeps_driving() -> None:
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.0
        pose.header.stamp = probe.get_clock().now().to_msg()
        odom.publish(pose)
        heartbeat.publish(Header())
        teleop.publish(drive)

    probe.create_timer(0.02, operator_keeps_driving)

    def spin_until(done, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while not done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        return bool(done())

    process = subprocess.Popen(command, cwd=tmp_path)
    try:
        assert spin_until(lambda: sum(v > 0.0 for v, _ in seen) >= 10, 40.0), "controller never relayed teleop"
        for sig in signals:
            process.send_signal(sig)
            spin_until(lambda: False, 0.005)
        assert spin_until(lambda: process.poll() is not None, 10.0), "controller did not exit"
        spin_until(lambda: False, 0.3)      # late deliveries
        return seen, process.returncode
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize("signals", [
    [signal.SIGINT],
    [signal.SIGTERM],
    [signal.SIGINT, signal.SIGINT, signal.SIGTERM],
], ids=["SIGINT", "SIGTERM", "repeated"])
def test_real_controller_process_leaves_the_robot_stopped(signals, tmp_path, monkeypatch) -> None:
    """The base may keep executing its last command, so the last cmd_vel before exit must be zero."""
    seen, exit_code = _commands_seen_when_signalled(signals, tmp_path, monkeypatch)
    assert seen[-1] == (0.0, 0.0)
    if len(signals) == 1:   # a further signal may still end the interpreter after main() has cleaned up
        assert exit_code == 0
