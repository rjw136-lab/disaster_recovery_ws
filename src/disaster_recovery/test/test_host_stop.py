"""`start.py --stop` and Ctrl+C may say that the robot is off only when the robot has checked it (#124).

A robot that stays on loses the heartbeat of the PC and drives to its starting point by itself after 3 s. SSH, pkill
and pgrep are stand-ins: no process of this computer and no robot is touched.
"""

from __future__ import annotations

import importlib.util
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any, Iterator, List, Optional, Tuple

import pytest

REPO = Path(__file__).resolve().parents[3]
STOP_ALL = REPO / "scripts" / "rpi" / "stop_all.sh"
OLD_ANSWER = "🛑 실행 중인 노드를 모두 종료합니다...\n✅ 완전히 종료되었습니다.\n"      # stop_all.sh before #124: did not look
WARNING = "로봇이 아직 켜져 있을 수 있습니다"
ALL_OFF = "✅"


def _stop_all(tmp_path: Path, looks_until_gone: int, pgrep_error: int = 0) -> Tuple[int, str, List[str]]:
    """Run stop_all.sh while its nodes are still there for the first looks: (exit code, output, calls)."""
    stand_ins = """
pkill() { echo "pkill $*" >> "$MARKS/calls"; }
sleep() { :; }
pgrep() {
    echo "pgrep $*" >> "$MARKS/calls"
    [ "$PGREP_ERROR" = 0 ] || return "$PGREP_ERROR"
    [ "$(grep -c ^pgrep "$MARKS/calls")" -le "$LOOKS" ] && echo "4242 recovery_controller --ros-args"
}
export -f pkill sleep pgrep
"""
    env = {**os.environ, "MARKS": str(tmp_path), "LOOKS": str(looks_until_gone), "PGREP_ERROR": str(pgrep_error)}
    done = subprocess.run(["bash", "-c", stand_ins + f"bash {STOP_ALL}"], env=env, capture_output=True, timeout=30)
    return done.returncode, done.stdout.decode(), (tmp_path / "calls").read_text().splitlines()


class _Robot:
    """The far end of the SSH connection."""

    def __init__(self, events: List[str], answer: Optional[str]) -> None:
        self.events, self.answer = events, answer

    def exec_command(self, command: str, **_: Any) -> Tuple[None, Any, None]:
        assert "scripts/rpi/stop_all.sh" in command
        self.events.append("robot")

        def read() -> bytes:
            if self.answer is None:
                raise TimeoutError("timed out")
            return self.answer.encode()
        return None, SimpleNamespace(read=read), None

    def close(self) -> None:
        self.events.append("ssh closed")


class _Pc:
    """start.py with a robot that gives `answer` (None: no answer in time) or, not `reachable`, no connection."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        spec = importlib.util.spec_from_file_location("host_start", REPO / "scripts" / "host" / "start.py")
        assert spec is not None and spec.loader is not None
        self.start: ModuleType = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.start)
        self.events: List[str] = []
        self.answer: Optional[str] = OLD_ANSWER
        self.reachable = True
        self.node_left = False
        self.patch = monkeypatch

        def run(command: Any, **_: Any) -> SimpleNamespace:
            text = command if isinstance(command, str) else " ".join(command)
            if "pkill" in text:
                self.events.append("pc")
            return SimpleNamespace(returncode=0 if "pgrep" in text and self.node_left else 1)

        def connect(manager: Any, *_: Any, **__: Any) -> bool:
            if self.reachable:
                manager.ssh_client = _Robot(self.events, self.answer)
            return self.reachable

        monkeypatch.setattr(self.start, "subprocess", SimpleNamespace(      # only here: the tests run bash themselves
            run=run, call=lambda command, **_: run(command).returncode, DEVNULL=subprocess.DEVNULL))
        monkeypatch.setattr(self.start, "time", SimpleNamespace(time=time.time, sleep=lambda _: None))
        monkeypatch.setattr(self.start.RobotManager, "detect_active_ip", lambda _: "192.0.2.1")
        monkeypatch.setattr(self.start.RobotManager, "connect_ssh", connect)
        monkeypatch.setattr(self.start.RobotManager, "start_robot_onboard", lambda _: True)
        monkeypatch.setattr(self.start.PreFlightChecker, "check_all", lambda: True)

    def main(self, *arguments: str) -> int:
        self.patch.setattr(sys, "argv", ["start.py", *arguments])
        try:
            self.start.main()
        except SystemExit as end:
            return int(end.code or 0)
        return 0

    def drive_until(self, end_of_session: Any, reply: Any) -> None:
        """A normal session that ends with `end_of_session`; `reply` answers whether the robot ends too."""
        def session(_robot: Any, pc_nodes: Any, _args: Any) -> None:
            pc_nodes.processes["Host_AI_Pipeline"] = {
                "proc": SimpleNamespace(pid=0, poll=lambda: 0), "cmd": "", "log": ""}
            end_of_session()

        def answer() -> str:
            self.events.append("question")
            if isinstance(reply, BaseException):
                raise reply
            return str(reply)
        self.patch.setattr(self.start, "run_default_mode", session)
        self.patch.setattr("builtins.input", answer)
        self.main()


@pytest.fixture
def pc(monkeypatch: pytest.MonkeyPatch) -> Iterator[_Pc]:
    before = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)}
    yield _Pc(monkeypatch)
    for number, handler in before.items():
        signal.signal(number, handler)


def _confirmed(tmp_path: Path) -> str:
    """What the robot's script of today answers when everything has ended."""
    return _stop_all(tmp_path, looks_until_gone=0)[1]


# ---- scripts/rpi/stop_all.sh -----------------------------------------------------------------------------------------
@pytest.mark.parametrize("looks", [0, 3])
def test_robot_script_confirms_only_after_the_last_node_is_gone(tmp_path: Path, looks: int) -> None:
    code, output, calls = _stop_all(tmp_path, looks)
    assert code == 0 and ALL_OFF in output
    assert len([call for call in calls if call.startswith("pgrep")]) == looks + 1


@pytest.mark.parametrize("case", [{"looks_until_gone": 10_000}, {"looks_until_gone": 0, "pgrep_error": 127}])
def test_robot_script_does_not_confirm_what_it_did_not_see(tmp_path: Path, case: Any) -> None:
    code, output, _ = _stop_all(tmp_path, **case)
    assert code == 1 and ALL_OFF not in output
    assert "pgrep_error" in case or "recovery_controller" in output, "it does not name what is left"


def test_robot_script_also_ends_a_start_that_is_still_under_way(tmp_path: Path) -> None:
    """start_all.sh waits up to a minute for the LiDAR and would start the robot after the stop."""
    pattern = _stop_all(tmp_path, 0)[2][0].split("-f ", 1)[1]
    assert re.search(pattern, "bash /home/lab/disaster_recovery_ws/scripts/rpi/start_all.sh")
    assert not re.search(pattern, "bash /home/lab/disaster_recovery_ws/scripts/rpi/stop_all.sh"), "it ends itself"


# ---- start.py --stop -------------------------------------------------------------------------------------------------
def test_stop_says_so_when_the_robot_confirms(pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    pc.answer = _confirmed(tmp_path)
    assert pc.main("--stop") == 0
    shown = capsys.readouterr().out
    assert ALL_OFF in shown and WARNING not in shown


@pytest.mark.parametrize("answer", [OLD_ANSWER, "", None])
def test_stop_warns_when_the_robot_does_not_confirm(
        pc: _Pc, capsys: pytest.CaptureFixture[str], answer: Optional[str]) -> None:
    pc.answer = answer
    assert pc.main("--stop") == 1
    shown = capsys.readouterr().out
    assert WARNING in shown and "stop_all.sh" in shown
    assert ALL_OFF not in shown.replace(OLD_ANSWER.strip(), "") and "안전하게 종료되었습니다" not in shown


def test_stop_warns_when_the_robot_cannot_be_reached(pc: _Pc, capsys: pytest.CaptureFixture[str]) -> None:
    pc.reachable = False
    assert pc.main("--stop") == 1
    shown = capsys.readouterr().out
    assert WARNING in shown and ALL_OFF not in shown
    assert "pc" in pc.events, "the PC has to end all the same: the robot may just be switched off"


def test_stop_ends_the_robot_before_the_heartbeat(pc: _Pc, tmp_path: Path) -> None:
    pc.answer = _confirmed(tmp_path)
    pc.main("--stop")
    assert pc.events.index("robot") < pc.events.index("pc")


def test_stop_does_not_hide_a_node_left_on_the_pc(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    pc.answer, pc.node_left = _confirmed(tmp_path), True
    assert pc.main("--stop") == 1
    assert ALL_OFF not in capsys.readouterr().out


def test_stop_ends_every_node_of_the_pc_launch(pc: _Pc) -> None:
    launch = (REPO / "src" / "disaster_recovery" / "launch" / "host_station.launch.py").read_text(encoding="utf-8")
    nodes = re.findall(r"executable='(\w+)'", launch)
    assert "semantic_map_node" in nodes
    commands = nodes + ["ros2 launch disaster_recovery host_station.launch.py",
                        "ros2 launch turtlebot3_cartographer cartographer.launch.py use_rviz:=false",
                        "/opt/ros/humble/lib/cartographer_ros/cartographer_occupancy_grid_node"]
    missed = [command for command in commands if not re.search(pc.start.HOST_NODES, command)]
    assert not missed


def test_ssh_login_has_a_time_limit() -> None:
    """Tailscale can ask for one more login in the browser. The connection then waited for more than 45 s."""
    text = (REPO / "scripts" / "host" / "start.py").read_text(encoding="utf-8")
    logins = re.findall(r"client\.connect\((.*?)\n +\)", text, re.S)
    assert len(logins) == 2 and all("auth_timeout=" in login for login in logins)


# ---- Ctrl+C in a session ---------------------------------------------------------------------------------------------
def _ctrl_c() -> None:
    signal.raise_signal(signal.SIGINT)


@pytest.mark.parametrize("end_of_session", [_ctrl_c, lambda: None])
def test_ctrl_c_asks_once_and_ends_the_robot_first(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str], end_of_session: Any) -> None:
    pc.answer = _confirmed(tmp_path)
    pc.drive_until(end_of_session, "y")
    assert pc.events == ["question", "robot", "ssh closed", "pc"]
    assert ALL_OFF in capsys.readouterr().out


@pytest.mark.parametrize("reply", ["n", "", EOFError(), OSError(5, "terminal gone"), KeyboardInterrupt()])
def test_ctrl_c_warns_about_a_robot_that_stays_on(
        pc: _Pc, capsys: pytest.CaptureFixture[str], reply: Any) -> None:
    pc.drive_until(_ctrl_c, reply)
    shown = capsys.readouterr().out
    assert pc.events == ["question", "ssh closed", "pc"]
    assert WARNING in shown and ALL_OFF not in shown
