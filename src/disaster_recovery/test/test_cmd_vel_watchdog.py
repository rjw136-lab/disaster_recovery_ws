"""The base keeps its last command, so somebody else has to stop it when the node that drives it is killed."""

from __future__ import annotations

import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable, List, Tuple

import pytest

from disaster_recovery import cmd_vel_watchdog
from disaster_recovery.cmd_vel_watchdog import CHECK_PERIOD_S, DEFAULT_TIMEOUT_S, CommandWatch
from disaster_recovery.recovery_controller import TELEOP_DEADMAN_TIMEOUT_S

PACKAGE = Path(cmd_vel_watchdog.__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]

SENDER = """
import rclpy
from geometry_msgs.msg import Twist
rclpy.init()
node = rclpy.create_node('sender')
pub = node.create_publisher(Twist, '/cmd_vel', 10)
msg = Twist()
msg.linear.x = 0.05
node.create_timer(0.1, lambda: pub.publish(msg))
rclpy.spin(node)
"""


def test_running_command_stream_is_left_alone() -> None:
    watch = CommandWatch(1.2, now_s=0.0)
    for k in range(100):
        watch.command(0.1 * k, 0.15, 0.0)
        assert not watch.stop_due(0.1 * k + 0.09)


@pytest.mark.parametrize("v, w", [(0.05, 0.0), (0.0, -0.2), (-0.06, 0.1), (math.nan, 0.0)])
def test_silence_after_a_motion_command_calls_for_a_stop(v: float, w: float) -> None:
    watch = CommandWatch(1.2, now_s=0.0)
    watch.command(10.0, v, w)
    assert not watch.stop_due(11.2)
    assert watch.stop_due(11.21)
    assert watch.stop_due(20.0)     # still due until a command gets through
    watch.command(20.1, 0.0, 0.0)
    assert not watch.stop_due(100.0)


def test_silence_while_standing_still_needs_nothing() -> None:
    watch = CommandWatch(1.2, now_s=0.0)
    watch.command(0.5, 0.05, 0.0)
    watch.command(0.6, 0.0, 0.0)
    assert not watch.stop_due(1000.0)


def test_unknown_last_command_after_a_restart_is_taken_as_motion() -> None:
    watch = CommandWatch(1.2, now_s=50.0)
    assert not watch.stop_due(51.1)
    assert watch.stop_due(51.3)


@pytest.mark.parametrize("timeout_s", [0.0, -1.0, math.nan])
def test_useless_timeout_is_refused(timeout_s: float) -> None:
    with pytest.raises(ValueError):
        CommandWatch(timeout_s, now_s=0.0)


def test_controller_gets_the_first_chance_to_stop() -> None:
    """The controller's own dead-man acts first; single key presses of a teleop must not be cut short."""
    assert DEFAULT_TIMEOUT_S >= TELEOP_DEADMAN_TIMEOUT_S + 0.2


def test_killed_sender_does_not_leave_the_robot_running(tmp_path, monkeypatch) -> None:
    """Real processes: a live sender is left alone; after its SIGKILL the watchdog sends the stop command."""
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from rclpy.executors import SingleThreadedExecutor

    domain, topic = 101, f"/watchdog_test_{os.getpid()}/cmd_vel"
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join([str(PACKAGE), os.environ.get("PYTHONPATH", "")]))

    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=domain)
    base = rclpy.create_node("watchdog_test_base", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(base)
    seen: List[Tuple[float, float]] = []    # what the motor driver gets: time, forward speed
    base.create_subscription(Twist, topic, lambda m: seen.append((time.monotonic(), m.linear.x)), 10)

    def spin_until(done: Callable[[], bool], timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while not done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        return bool(done())

    def start(code: str) -> subprocess.Popen:
        return subprocess.Popen([sys.executable, "-c", code, "--ros-args", "-r", f"/cmd_vel:={topic}"], cwd=tmp_path)

    processes = [start("from disaster_recovery.cmd_vel_watchdog import main; main()")]
    try:
        # after its start the watchdog does not know what was commanded before: it stops the base once
        assert spin_until(lambda: [v for _, v in seen] == [0.0], 20.0)
        assert not spin_until(lambda: len(seen) > 1, 1.0), "the stop was repeated although it had arrived"
        seen.clear()
        processes.append(start(SENDER.replace("rclpy.init()", "import sys; rclpy.init(args=sys.argv)")))
        assert spin_until(lambda: len(seen) >= 25, 20.0)
        processes[1].kill()
        assert spin_until(lambda: seen[-1][1] == 0.0, 5.0), "the base was never stopped"
        assert {v for _, v in seen[:-1]} == {0.05}, "the watchdog interfered with a live sender"
        delay = seen[-1][0] - seen[-2][0]
        assert DEFAULT_TIMEOUT_S - 0.05 < delay < DEFAULT_TIMEOUT_S + CHECK_PERIOD_S + 0.3
    finally:
        for process in processes:
            process.kill()
            process.wait()
        executor.shutdown()
        base.destroy_node()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize("name", ["robot_onboard.launch.py", "robot_onboard_real.launch.py"])
def test_robot_starts_the_watchdog_and_brings_it_back(name: str) -> None:
    text = (PACKAGE / "launch" / name).read_text(encoding="utf-8")
    node = re.search(r"cmd_vel_watchdog_node = Node\((.*?)\n    \)", text, re.S)
    assert node and "executable='cmd_vel_watchdog'" in node[1] and "respawn=True" in node[1]
    assert "cmd_vel_watchdog_node" in text[text.index("return LaunchDescription"):]
    assert "cmd_vel_watchdog = disaster_recovery.cmd_vel_watchdog:main" in (PACKAGE / "setup.py").read_text()


@pytest.mark.parametrize("script", ["start_all.sh", "stop_all.sh", "stop.py"])
def test_stop_scripts_end_the_watchdog_and_the_launch_that_restarts_it(script: str) -> None:
    """Without the launch process in the list, a stopped robot would keep restarting the watchdog."""
    text = (REPO / "scripts" / "rpi" / script).read_text(encoding="utf-8")
    parts = re.split(r"pkill|pattern = |NODES=", text)[1:]
    kills = [part for part in parts if "recovery_controller" in part.split(")")[0]]
    assert kills
    for part in kills:
        names = part.split(")")[0]
        assert "cmd_vel_watchdog" in names and "robot_onboard" in names, names


def test_host_stops_the_robot_through_its_own_script() -> None:
    text = (REPO / "scripts" / "host" / "start.py").read_text(encoding="utf-8")
    body = text[text.index("def stop_robot_onboard"):text.index("def close(self)")]
    assert "scripts/rpi/stop_all.sh" in body
