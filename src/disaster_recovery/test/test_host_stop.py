"""`start.py --stop` and Ctrl+C may say that the robot is off only when the robot has checked it (#124).

A robot that stays on loses the heartbeat of the PC and drives to its starting point by itself after 3 s. SSH, pkill,
pgrep and sleep are stand-ins: no process of this computer and no robot is touched.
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


STAND_IN = """#!/bin/bash
echo "${0##*/} $*" >> "$MARKS/calls"
[ "${0##*/}" = pgrep ] || exit 0
look=$(grep -c ^pgrep "$MARKS/calls")
case "${LOOKS:look-1:1}${LOOKS: -1}" in
    1*) echo "$LEFT" ;;
    0*) exit 1 ;;
    *) exit 127 ;;
esac
"""


def _on_robot(tmp_path: Path, command: List[str], looks: str, left: str = "4242 recovery_controller --ros-args"
              ) -> Tuple[int, str, List[str]]:
    """Run one of the robot's programs: (exit code, output, calls).

    looks: what each pgrep finds, the last one again and again. 1: `left` still runs, 0: nothing, x: pgrep fails.
    """
    tools = tmp_path / "bin"
    tools.mkdir(exist_ok=True)
    for name in ("pkill", "pgrep", "sleep"):
        (tools / name).write_text(STAND_IN)
        (tools / name).chmod(0o755)
    (tmp_path / "calls").write_text("")
    env = {**os.environ, "PATH": f"{tools}:{os.environ['PATH']}", "MARKS": str(tmp_path),
           "LOOKS": looks + looks[-1] * 60, "LEFT": left}
    done = subprocess.run(command, env=env, capture_output=True, timeout=30)
    return done.returncode, done.stdout.decode(), (tmp_path / "calls").read_text().splitlines()


def _stop_all(tmp_path: Path, looks: str, left: str = "4242 recovery_controller --ros-args") -> Tuple[
        int, str, List[str]]:
    return _on_robot(tmp_path, ["bash", str(STOP_ALL)], looks, left)


def _patterns(calls: List[str], tool: str) -> List[str]:
    """What pkill and pgrep were told to look for in the whole command lines."""
    return [call.split(" -f ", 1)[-1].split(" -af ", 1)[-1] for call in calls
            if call.startswith(tool) and " -x " not in call]


class _Robot:
    """The far end of the SSH connection."""

    def __init__(self, events: List[str], answer: Optional[str]) -> None:
        self.events, self.answer = events, answer

    def exec_command(self, command: str, **_: Any) -> Tuple[None, Any, None]:
        self.events.append("robot" if command.endswith("scripts/rpi/stop_all.sh") else "status")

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
        self.commands: List[str] = []
        self.answer: Optional[str] = OLD_ANSWER
        self.address: Optional[str] = "192.0.2.1"      # None: no ping
        self.reachable = True
        self.node_left = False
        self.launchers = ""
        self.users: List[Tuple[str, Optional[str]]] = []
        self.patch = monkeypatch

        def run(command: Any, **_: Any) -> SimpleNamespace:
            text = command if isinstance(command, str) else " ".join(command)
            if ("pkill" in text or "tmux kill-session" in text) and self.events[-1:] != ["pc"]:
                self.events.append("pc")
            self.commands.append(text)
            if "pgrep" in text and "start" in text:
                return SimpleNamespace(returncode=0, stdout=self.launchers)
            return SimpleNamespace(returncode=0 if "pgrep" in text and self.node_left else 1)

        def connect(manager: Any, password: Optional[str] = None, **_: Any) -> bool:
            self.users.append((manager.user, password))
            if self.reachable:
                manager.ssh_client = _Robot(self.events, self.answer)
            return self.reachable

        monkeypatch.setattr(self.start, "subprocess", SimpleNamespace(      # only here: the tests run bash themselves
            run=run, call=lambda command, **_: run(command).returncode, DEVNULL=subprocess.DEVNULL,
            PIPE=subprocess.PIPE))
        monkeypatch.setattr(self.start, "time", SimpleNamespace(time=time.time, sleep=lambda _: None))
        monkeypatch.setattr(self.start.RobotManager, "detect_active_ip", lambda _: self.address)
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

    def drive_until(self, end_of_session: Any, *replies: Any) -> int:
        """A normal session that ends with `end_of_session`; the first reply says whether the robot ends too."""
        left = list(replies)

        def session(_robot: Any, pc_nodes: Any, _args: Any) -> None:
            pc_nodes.processes["Host_AI_Pipeline"] = {
                "proc": SimpleNamespace(pid=0, poll=lambda: 0), "cmd": "", "log": ""}
            end_of_session()

        def answer() -> str:
            self.events.append("question")
            reply = left.pop(0)
            if isinstance(reply, BaseException):
                raise reply
            return str(reply)
        self.patch.setattr(self.start, "run_default_mode", session)
        self.patch.setattr("builtins.input", answer)
        return self.main()


@pytest.fixture
def pc(monkeypatch: pytest.MonkeyPatch) -> Iterator[_Pc]:
    before = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)}
    yield _Pc(monkeypatch)
    for number, handler in before.items():
        signal.signal(number, handler)


def _confirmed(tmp_path: Path) -> str:
    """What the robot's script of today answers when everything has ended."""
    return _stop_all(tmp_path, "0")[1]


# ---- scripts/rpi/stop_all.sh -----------------------------------------------------------------------------------------
@pytest.mark.parametrize("looks, needed", [("0", 2), ("1110", 5), ("10100", 5)])
def test_robot_script_confirms_only_after_two_empty_looks(tmp_path: Path, looks: str, needed: int) -> None:
    """The wheels may turn for 0.64 s after the base node has gone, and the watchdog comes back after 1 s."""
    code, output, calls = _stop_all(tmp_path, looks)
    assert code == 0 and ALL_OFF in output
    assert len(_patterns(calls, "pgrep")) == needed
    assert calls[-3:] == [calls[-1], "sleep 1", calls[-1]], "the two looks are not 1 s apart"


@pytest.mark.parametrize("looks", ["1", "x", "0x"])
def test_robot_script_does_not_confirm_what_it_did_not_see(tmp_path: Path, looks: str) -> None:
    code, output, _ = _stop_all(tmp_path, looks)
    assert code == 1 and ALL_OFF not in output
    assert looks != "1" or "recovery_controller" in output, "it does not name what is left"


@pytest.mark.parametrize("command", [
    "bash /home/lab/disaster_recovery_ws/scripts/rpi/start_all.sh", "bash ./start_camera.sh", "bash start_audio.sh",
    "bash /home/lab/start_aruco.sh", "python3 /home/lab/start.py -d", "python3 start.py",
    "python3 -u /home/lab/disaster_recovery_ws/scripts/rpi/aruco_detector.py --rotate 270",
])
def test_robot_script_also_ends_a_start_that_is_still_under_way(tmp_path: Path, command: str) -> None:
    """They wait for the LiDAR or the hardware check and would turn the robot on after the stop."""
    calls = _stop_all(tmp_path, "0")[2]
    assert re.search(_patterns(calls, "pkill")[0], command), "not ended"
    assert re.search(_patterns(calls, "pgrep")[0], command), "not looked for"


def test_robot_script_does_not_count_a_stop_as_a_node(tmp_path: Path) -> None:
    """Two stops at the same time would each see the pgrep of the other until both give up."""
    calls = _stop_all(tmp_path, "0")[2]
    for pattern in _patterns(calls, "p"):
        stops = ["bash /home/lab/disaster_recovery_ws/scripts/rpi/stop_all.sh", "python3 stop.py"]
        for command in stops + [call for call in calls if " -x " not in call]:
            assert not re.search(pattern, command), command


def test_robot_script_ends_the_base_last(tmp_path: Path) -> None:
    """The stop command that recovery_controller sends at its end came after the end of the base node in 3 of 3 runs."""
    calls = _stop_all(tmp_path, "0")[2]
    first, last = _patterns(calls, "pkill")
    for command in ("recovery_controller", "cmd_vel_watchdog", "ros2 launch disaster_recovery robot_onboard.launch.py"):
        assert re.search(first, command)
    for command in ("ros2 launch turtlebot3_bringup robot.launch.py", "turtlebot3_ros -i /dev/ttyACM0"):
        assert not re.search(first, command) and re.search(last, command)
    assert calls[1] == "sleep 1"


@pytest.mark.parametrize("program", [["stop.py"], ["start.py", "--stop"]])
@pytest.mark.parametrize("looks, code", [("0", 0), ("1", 1)])
def test_other_stops_on_the_robot_look_too(tmp_path: Path, program: List[str], looks: str, code: int) -> None:
    command = [sys.executable, str(STOP_ALL.with_name(program[0])), *program[1:]]
    ended, output, _ = _on_robot(tmp_path, command, looks)
    assert ended == code and (ALL_OFF in output) == (code == 0)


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


def test_stop_does_not_take_a_program_name_for_the_confirmation(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    pc.answer = _stop_all(tmp_path, "1", "4242 grep 로봇에 남은 프로그램이 없습니다. /tmp/start_all.log")[1]
    assert pc.main("--stop") == 1
    assert WARNING in capsys.readouterr().out


@pytest.mark.parametrize("reachable", [True, False])
def test_stop_keeps_the_heartbeat_of_a_robot_that_may_be_on(
        pc: _Pc, capsys: pytest.CaptureFixture[str], reachable: bool) -> None:
    """Without the heartbeat it would start to drive while somebody walks up to it to turn it off."""
    pc.reachable, pc.node_left = reachable, True
    assert pc.main("--stop") == 1
    shown = capsys.readouterr().out
    assert "pc" not in pc.events
    assert WARNING in shown and "PC 프로그램은 일부러 켜 두었습니다" in shown


def test_ctrl_c_during_the_stop_still_warns(pc: _Pc, capsys: pytest.CaptureFixture[str]) -> None:
    pc.node_left = True

    def interrupted(*_: Any, **__: Any) -> bool:
        raise KeyboardInterrupt
    pc.patch.setattr(pc.start.RobotManager, "connect_ssh", interrupted)
    assert pc.main("--stop") == 1
    assert WARNING in capsys.readouterr().out and "pc" not in pc.events


def test_stop_uses_the_login_it_was_given(pc: _Pc) -> None:
    pc.main("--stop", "--robot-user", "ubuntu", "--robot-pass", "x")
    pc.main("--status", "--robot-user", "ubuntu", "--robot-pass", "x")
    assert pc.users == [("ubuntu", "x")] * 2


def test_stop_ends_a_launcher_that_is_still_starting(pc: _Pc, tmp_path: Path) -> None:
    """It waits for the SSH login in another window and would turn the robot on after this stop."""
    pc.answer, pc.launchers = _confirmed(tmp_path), f"4242\n{os.getpid()}\n"
    ended: List[Tuple[int, int]] = []
    pc.patch.setattr(pc.start.os, "kill", lambda pid, number: ended.append((pid, number)))
    assert pc.main("--stop") == 0
    assert ended == [(4242, signal.SIGTERM)]
    for command, expected in (("python3 /home/lab/start.py", True), ("/usr/bin/python3 ./start.py --tmux", True),
                              ("bash -c python3 /home/lab/start.py", False), ("vim start.py", False)):
        assert bool(re.search(pc.start.LAUNCHER, command)) == expected, command


def test_stop_warns_when_the_robot_cannot_be_reached(pc: _Pc, capsys: pytest.CaptureFixture[str]) -> None:
    pc.address = None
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


@pytest.mark.parametrize("answer, shown", [
    ("pgrep 0", "[RUNNING]"), ("pgrep 1", "[STOPPED]"), ("pgrep 2", "확인하지 못"), ("", "확인하지 못"),
    (None, "확인하지 못")])
def test_status_says_stopped_only_when_it_has_looked(
        pc: _Pc, capsys: pytest.CaptureFixture[str], answer: Optional[str], shown: str) -> None:
    pc.answer = answer
    pc.main("--status")
    output = capsys.readouterr().out
    assert [word for word in ("[RUNNING]", "[STOPPED]", "확인하지 못") if word in output] == [shown]


@pytest.mark.parametrize("looks, expected", [("1", "pgrep 0"), ("0", "pgrep 1"), ("x", "pgrep 127")])
def test_status_looks_for_everything_that_the_stop_ends(
        pc: _Pc, tmp_path: Path, looks: str, expected: str) -> None:
    home = tmp_path / "disaster_recovery_ws" / "scripts" / "rpi"
    home.mkdir(parents=True)
    (home / "stop_all.sh").write_text(STOP_ALL.read_text(encoding="utf-8"), encoding="utf-8")
    pc.patch.setenv("HOME", str(tmp_path))
    _, output, calls = _on_robot(tmp_path, ["bash", "-c", pc.start.ROBOT_LOOK_COMMAND], looks)
    assert output.strip() == expected
    pattern = _patterns(calls, "pgrep")[0]
    for command in ("turtlebot3_ros", "recovery_controller", "start_all.sh", "python3 /home/lab/start.py"):
        assert re.search(pattern, command)
    assert not re.search(pattern, "bash -c " + pc.start.ROBOT_LOOK_COMMAND), "it finds itself"


# ---- Ctrl+C in a session ---------------------------------------------------------------------------------------------
def _ctrl_c() -> None:
    signal.raise_signal(signal.SIGINT)


@pytest.mark.parametrize("end_of_session", [_ctrl_c, lambda: None])
def test_ctrl_c_asks_once_and_ends_the_robot_first(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str], end_of_session: Any) -> None:
    pc.answer = _confirmed(tmp_path)
    assert pc.drive_until(end_of_session, "y") == 0
    assert pc.events == ["question", "robot", "ssh closed", "pc"]
    assert ALL_OFF in capsys.readouterr().out


@pytest.mark.parametrize("reply, code", [
    ("n", 0), ("", 0), (EOFError(), 1), (OSError(5, "terminal gone"), 1), (KeyboardInterrupt(), 1)])
def test_ctrl_c_warns_about_a_robot_that_stays_on(
        pc: _Pc, capsys: pytest.CaptureFixture[str], reply: Any, code: int) -> None:
    assert pc.drive_until(_ctrl_c, reply) == code
    shown = capsys.readouterr().out
    assert pc.events == ["question", "ssh closed", "pc"]
    assert WARNING in shown and ALL_OFF not in shown


@pytest.mark.parametrize("second", ["", EOFError(), KeyboardInterrupt()])
def test_ctrl_c_keeps_the_heartbeat_until_somebody_has_read_that_the_stop_failed(
        pc: _Pc, capsys: pytest.CaptureFixture[str], second: Any) -> None:
    assert pc.drive_until(_ctrl_c, "y", second) == 1
    assert pc.events == ["question", "robot", "question", "ssh closed", "pc"]
    shown = capsys.readouterr().out.replace(OLD_ANSWER.strip(), "")
    assert WARNING in shown and ALL_OFF not in shown


def test_ctrl_c_during_the_start_asks_about_the_robot(pc: _Pc, tmp_path: Path) -> None:
    """The start command has already been sent: the robot goes on starting."""
    pc.answer = _confirmed(tmp_path)
    pc.patch.setattr(pc.start.RobotManager, "start_robot_onboard", lambda _: _ctrl_c())
    assert pc.drive_until(lambda: pytest.fail("the session began after Ctrl+C"), "y") == 0
    assert pc.events[:2] == ["question", "robot"]


def test_robot_only_leaves_the_robot_on(pc: _Pc) -> None:
    assert pc.main("--robot-only") == 0
    assert pc.events == ["ssh closed"]


def test_end_of_tmux_ends_the_nodes_of_the_pc(pc: _Pc) -> None:
    pc.patch.setattr(pc.start, "run_tmux_mode", lambda *_: None)
    pc.patch.setattr("builtins.input", lambda: "n")
    assert pc.main("--tmux") == 0
    assert pc.events == ["ssh closed", "pc"]
    assert [command for command in pc.commands if "tmux kill-session" in command]
    assert [command for command in pc.commands if command.startswith("pkill -f")]
