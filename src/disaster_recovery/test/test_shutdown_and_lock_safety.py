"""TDD tests for P0 command-inhibit race fix and double-signal shutdown protection (Commit 3B).

Reproduces and verifies fixes for the two P0 static-audit hazards flagged in dev105:
1. Non-zero command slipping out while an emergency/watchdog stop waits for _cmd_lock.
2. A second SIGINT/SIGTERM arriving mid-shutdown interrupting cleanup before stop_robot/destroy_node/shutdown finish.

The last part starts the real nodes that publish /cmd_vel and checks the last command they leave behind.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Iterator, List, Tuple

import pytest

from disaster_recovery import recovery_controller
from disaster_recovery.recovery_controller import (
    RecoveryController,
    shutdown_controller_safely,
)


STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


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


@pytest.mark.parametrize("second_signal", STOP_SIGNALS)
def test_shutdown_controller_safely_completes_all_steps_despite_second_signal(second_signal) -> None:
    """A second stop signal injected during step 1 must NOT abort remaining cleanup steps."""
    executed: List[str] = []

    def interrupt(_signum: int, _frame: Any) -> None:
        raise RuntimeError("cleanup was interrupted")

    class _FakeNode:
        def get_logger(self):
            return SimpleNamespace(error=lambda *a, **k: None)

        def inhibit_command_output(self, reason: str = "") -> None:
            executed.append("inhibit")
            signal.raise_signal(second_signal)

        def stop_robot(self) -> None:
            executed.append("stop_robot")

        def destroy_node(self) -> None:
            executed.append("destroy_node")

    def _fake_rclpy_shutdown() -> None:
        executed.append("rclpy_shutdown")

    before = {sig: signal.signal(sig, interrupt) for sig in STOP_SIGNALS}
    try:
        shutdown_controller_safely(_FakeNode(), rclpy_shutdown_fn=_fake_rclpy_shutdown)
        # Signal handlers must be restored cleanly after protected shutdown
        assert [signal.getsignal(sig) for sig in STOP_SIGNALS] == [interrupt] * len(STOP_SIGNALS)
    finally:
        for sig, handler in before.items():
            signal.signal(sig, handler)

    assert executed == ["inhibit", "stop_robot", "destroy_node", "rclpy_shutdown"]


def test_shutdown_never_leaves_signals_ignored_when_the_old_handler_is_unknown(monkeypatch) -> None:
    """getsignal() is None for handlers installed from C; restoring must not raise or leave SIGINT ignored."""
    node = SimpleNamespace(
        inhibit_command_output=lambda _reason: None, stop_robot=lambda: True, destroy_node=lambda: None)
    before = {sig: signal.getsignal(sig) for sig in STOP_SIGNALS}
    try:
        with monkeypatch.context() as patched:
            patched.setattr(signal, "getsignal", lambda _sig: None)
            shutdown_controller_safely(node, rclpy_shutdown_fn=lambda: None)
        assert [signal.getsignal(sig) for sig in STOP_SIGNALS] == [signal.SIG_DFL] * len(STOP_SIGNALS)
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


def _operator_teleop(probe: Any, prefix: str) -> Callable[[], None]:
    """Drive recovery_controller: it relays the operator's command to /cmd_vel."""
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Header

    teleop = probe.create_publisher(Twist, f"{prefix}/cmd_vel_remote", 10)
    heartbeat = probe.create_publisher(Header, f"{prefix}/heartbeat", 10)
    odom = probe.create_publisher(Odometry, f"{prefix}/odom", qos_profile_sensor_data)
    command = Twist()
    command.linear.x, command.angular.z = 0.12, 0.10

    def tick() -> None:
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.0
        pose.header.stamp = probe.get_clock().now().to_msg()
        odom.publish(pose)
        heartbeat.publish(Header())
        teleop.publish(command)
    return tick


def _docking_request(probe: Any, prefix: str) -> Callable[[], None]:
    """Drive aruco_docking: with no marker in the picture it turns on the spot to search for one."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool

    trigger = probe.create_publisher(Bool, f"{prefix}/aruco/dock_trigger", 10)
    camera = probe.create_publisher(Image, f"{prefix}/camera/image_raw", qos_profile_sensor_data)
    blank = Image(height=48, width=64, encoding="bgr8", step=192, data=bytes(48 * 192))

    def tick() -> None:
        trigger.publish(Bool(data=True))
        camera.publish(blank)
    return tick


DRIVERS = {"recovery_controller": _operator_teleop, "aruco_docking": _docking_request}


@contextmanager
def _running_node(name: str, tmp_path: Path, monkeypatch, nohup: bool = False, moving: bool = True) -> Iterator[Any]:
    """Start a real node process and yield it once it commands motion (or once it is up, if not moving).

    Everything runs on localhost, on a test-only ROS domain and under topic names unique to this process,
    so it can neither reach a robot nor meet a parallel test run.
    """
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from rclpy.executors import SingleThreadedExecutor

    domain, prefix = 101, f"/shutdown_test_{os.getpid()}"
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    package_root = str(Path(recovery_controller.__file__).resolve().parents[1])
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join([package_root, os.environ.get("PYTHONPATH", "")]))
    command = ["nohup"] if nohup else []
    command += [sys.executable, "-c", f"from disaster_recovery.{name} import main; main()", "--ros-args"]
    for topic in ("cmd_vel", "cmd_vel_remote", "odom", "heartbeat", "scan", "camera/image_raw", "camera/camera_info",
                  "aruco/dock_trigger", "aruco/dock_complete", "aruco/debug_image"):
        command += ["-r", f"/{topic}:={prefix}/{topic}"]

    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=domain)
    probe = rclpy.create_node("shutdown_test_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    seen: List[Tuple[float, float]] = []
    probe.create_subscription(Twist, f"{prefix}/cmd_vel", lambda m: seen.append((m.linear.x, m.angular.z)), 50)
    if moving:
        probe.create_timer(0.02, DRIVERS[name](probe, prefix))

    def spin_until(done: Callable[[], bool], timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while not done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        return bool(done())

    def publishers() -> int:
        return probe.count_publishers(f"{prefix}/cmd_vel")

    def is_ready() -> bool:
        if moving:
            return sum(command != (0.0, 0.0) for command in seen) >= 10
        return publishers() > 0

    process = subprocess.Popen(command, cwd=tmp_path)
    try:
        assert spin_until(is_ready, 40.0), f"{name} never got ready"
        yield SimpleNamespace(process=process, seen=seen, spin_until=spin_until, publishers=publishers)
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=context)


def _signal_and_wait_for_exit(node: Any, signals: List[signal.Signals]) -> int:
    for sig in signals:
        node.process.send_signal(sig)
        node.spin_until(lambda: False, 0.005)
    assert node.spin_until(lambda: node.process.poll() is not None, 10.0), "the node did not exit"
    node.spin_until(lambda: False, 0.3)     # late deliveries
    return node.process.returncode


@pytest.mark.parametrize("name", sorted(DRIVERS))
@pytest.mark.parametrize("signals", [
    [signal.SIGINT],
    [signal.SIGTERM],
    [signal.SIGHUP],
    [signal.SIGINT, signal.SIGHUP, signal.SIGTERM],
], ids=["SIGINT", "SIGTERM", "SIGHUP", "repeated"])
def test_real_node_process_leaves_the_robot_stopped(name, signals, tmp_path, monkeypatch) -> None:
    """The base may keep executing its last command, so the last cmd_vel before exit must be zero."""
    with _running_node(name, tmp_path, monkeypatch) as node:
        exit_code = _signal_and_wait_for_exit(node, signals)
        assert node.seen[-1] == (0.0, 0.0)
        if len(signals) == 1:   # a further signal may still end the interpreter after main() has cleaned up
            assert exit_code == 0


@pytest.mark.parametrize("name", sorted(DRIVERS))
def test_node_started_with_nohup_outlives_its_terminal(name, tmp_path, monkeypatch) -> None:
    """nohup asks to ignore SIGHUP: losing the SSH session must not end an autonomous return."""
    with _running_node(name, tmp_path, monkeypatch, nohup=True) as node:
        node.process.send_signal(signal.SIGHUP)
        node.spin_until(lambda: False, 0.5)
        count = len(node.seen)
        assert node.spin_until(lambda: len(node.seen) >= count + 10, 5.0), "the node stopped sending commands"
        assert node.seen[-1] != (0.0, 0.0)
        assert _signal_and_wait_for_exit(node, [signal.SIGTERM]) == 0
        assert node.seen[-1] == (0.0, 0.0)


@pytest.mark.parametrize("name", sorted(DRIVERS))
def test_publisher_stays_open_after_the_stop_command(name, tmp_path, monkeypatch) -> None:
    """Closing the publisher at once lost 6-11 % of the stop commands on a busy CPU."""
    with _running_node(name, tmp_path, monkeypatch) as node:
        node.process.send_signal(signal.SIGTERM)
        assert node.spin_until(lambda: node.seen[-1] == (0.0, 0.0), 5.0), "the stop command never arrived"
        stopped = time.monotonic()
        assert node.spin_until(lambda: node.publishers() == 0, 10.0)
        assert time.monotonic() - stopped > 0.1


def test_idle_docking_node_exits_on_a_signal(tmp_path, monkeypatch) -> None:
    """Without a docking request no callback runs, so only the loop's own timeout can notice the signal."""
    with _running_node("aruco_docking", tmp_path, monkeypatch, moving=False) as node:
        node.spin_until(lambda: False, 1.0)     # past its start-up, now waiting
        assert _signal_and_wait_for_exit(node, [signal.SIGTERM]) == 0
