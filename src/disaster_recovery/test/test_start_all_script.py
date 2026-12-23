"""scripts/rpi/start_all.sh has to survive the loss of its SSH session and still end on Ctrl+C.

The script runs in a pseudo terminal with stand-ins for ros2, pkill and sleep, so no robot process is touched.
"""

from __future__ import annotations

import os
import pty
import signal
import time
from pathlib import Path
from typing import Callable, Iterator, Tuple

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "rpi" / "start_all.sh"

ROS2 = """#!/bin/bash
# stands for `ros2 launch`: prints all the time and ends when it cannot print any more
while echo "output of $2"; do echo >> "$MARKS/$2"; sleep 0.05; done
"""
STAND_INS = """
ros2() { "$MARKS/ros2" "$@"; }
pkill() { echo "$*" >> "$MARKS/pkill"; }
sleep() { command sleep 0.01; }
export -f ros2 pkill sleep
exec bash "$MARKS/scripts/rpi/start_all.sh"
"""


def _wait(done: Callable[[], bool], timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while not done() and time.monotonic() < deadline:
        time.sleep(0.02)
    return done()


def _lines(path: Path) -> int:
    return path.read_text().count("\n") if path.exists() else 0


@pytest.fixture
def session(tmp_path: Path) -> Iterator[Tuple[int, int, Path]]:
    """The script on a terminal of its own, up to the point where the robot nodes run: (pid, terminal, folder)."""
    copy = tmp_path / "scripts" / "rpi" / "start_all.sh"
    copy.parent.mkdir(parents=True)
    copy.write_text(SCRIPT.read_text(encoding="utf-8").replace("/tmp/", f"{tmp_path}/"), encoding="utf-8")
    (tmp_path / "install").mkdir()
    (tmp_path / "install" / "setup.bash").touch()
    (tmp_path / "ros2").write_text(ROS2)
    (tmp_path / "ros2").chmod(0o755)
    env = {**os.environ, "HOME": str(tmp_path), "MARKS": str(tmp_path)}
    pid, terminal = pty.fork()
    if pid == 0:
        os.execvpe("bash", ["bash", "-c", STAND_INS], env)
    try:
        assert _wait(lambda: _lines(tmp_path / "disaster_recovery") >= 3, 20.0), "the robot nodes were never started"
        yield pid, terminal, tmp_path
    finally:
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def _read(terminal: int) -> str:
    os.set_blocking(terminal, False)
    try:
        return os.read(terminal, 1 << 20).decode(errors="replace")
    except (BlockingIOError, OSError):
        return ""


def test_robot_nodes_outlive_the_ssh_session(session: Tuple[int, int, Path]) -> None:
    pid, terminal, folder = session
    os.close(terminal)      # what a lost SSH connection does: SIGHUP, and every further output fails
    time.sleep(0.5)
    before = {name: _lines(folder / name) for name in ("disaster_recovery", "turtlebot3_bringup")}
    time.sleep(1.0)
    for name, count in before.items():
        assert _lines(folder / name) >= count + 5, f"{name} died with the terminal"
    assert os.waitpid(pid, os.WNOHANG) == (0, 0), "start_all.sh itself is gone"
    assert "output of disaster_recovery" in (folder / "start_all.log").read_text(encoding="utf-8")
    assert _lines(folder / "pkill") == 1, "the clean-up ran although nobody asked for it"


def test_ctrl_c_still_ends_everything(session: Tuple[int, int, Path]) -> None:
    pid, terminal, folder = session
    shown = ""

    def visible() -> bool:
        nonlocal shown
        shown += _read(terminal)
        return "output of disaster_recovery" in shown

    assert _wait(visible, 5.0), "the output of the robot nodes is not shown on the terminal"
    os.write(terminal, b"\x03")
    ended = [(0, 0)]

    def is_over() -> bool:
        nonlocal shown
        shown += _read(terminal)
        ended[0] = os.waitpid(pid, os.WNOHANG) if ended[0] == (0, 0) else ended[0]
        return ended[0] != (0, 0)

    assert _wait(is_over, 10.0), "Ctrl+C did not end the script"
    assert os.WIFEXITED(ended[0][1]) and os.WEXITSTATUS(ended[0][1]) == 0
    assert _lines(folder / "pkill") == 2, "the clean-up did not run"


@pytest.mark.parametrize("name", ["start_all.sh", "start_camera.sh", "start.py"])
def test_camera_stamps_with_the_node_clock(name: str) -> None:
    """The driver's own stamp falls 33 ms further behind every hour, until the onboard YOLO drops all frames (#120)."""
    script = (SCRIPT.parent / name).read_text(encoding="utf-8")
    command = script[script.index("jpeg_quality:=") - 700:script.index("jpeg_quality:=") + 200]
    assert "camera_node" in command and "use_node_time:=true" in command
