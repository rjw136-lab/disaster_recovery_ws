"""`start.py --stop` and Ctrl+C may say that the robot is off only when the robot has checked it (#124).

A robot that stays on loses the heartbeat of the PC and drives to its starting point by itself after 3 s. SSH, pkill,
pgrep and sleep are stand-ins: no process of this computer and no robot is touched.
"""

from __future__ import annotations

import importlib.util
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any, Iterator, List, Optional, Tuple

import pytest

REPO = Path(__file__).resolve().parents[3]
STOP_ALL = REPO / "scripts" / "rpi" / "stop_all.sh"
OLD_ANSWER = "🛑 실행 중인 노드를 모두 종료합니다...\n✅ 완전히 종료되었습니다.\n"      # stop_all.sh before #124: did not look
WARNING = "로봇이 아직 켜져 있을 수 있습니다"
ALL_OFF = "✅"


STAND_IN = """
echo "${0##*/} $*" >> "$MARKS/calls"
[ "${0##*/}" = pgrep ] || exit 0
look=$(grep -c ^pgrep "$MARKS/calls")
[ ! -e "$MARKS/at_look_$look" ] || . "$MARKS/at_look_$look"
case "${LOOKS:look-1:1}${LOOKS: -1}" in
    1*) echo "$LEFT" ;;
    0*) exit 1 ;;
    *) exit 127 ;;
esac
"""


@pytest.fixture(autouse=True)
def _folders_of_its_own(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """The scripts move and delete logs: never those of the user who runs the tests."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    monkeypatch.delenv("ROS_LOG_DIR", raising=False)


def _stand_in(tmp_path: Path, name: str, body: str) -> None:
    tool = tmp_path / "bin" / name
    tool.parent.mkdir(exist_ok=True)
    tool.write_text("#!/bin/bash\n" + body)
    tool.chmod(0o755)


def _robot_env(tmp_path: Path, looks: str = "0", left: str = "") -> dict[str, str]:
    """Each look finds a node (1), nothing (0) or an error (x). The last result repeats."""
    for name in ("pkill", "pgrep", "sleep"):
        _stand_in(tmp_path, name, STAND_IN)
    (tmp_path / "calls").write_text("")
    return {**os.environ, "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}", "MARKS": str(tmp_path),
            "LOOKS": looks + looks[-1] * 60, "LEFT": left, "HOME": str(tmp_path), "XDG_RUNTIME_DIR": str(tmp_path)}


def _on_robot(tmp_path: Path, command: List[str], looks: str, left: str = "4242 recovery_controller --ros-args"
              ) -> Tuple[int, str, List[str]]:
    """Return the exit code, output and calls of a robot program."""
    done = subprocess.run(command, env=_robot_env(tmp_path, looks, left), capture_output=True, timeout=30)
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
        monkeypatch.setenv("TB3_LAN_IP", "192.0.2.1")
        monkeypatch.delenv("TB3_TAILSCALE_IP", raising=False)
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
@pytest.mark.parametrize("looks, needed", [("0", 3), ("1110", 6), ("10100", 6), ("00x00", 6)])
def test_robot_script_confirms_only_after_two_empty_looks(tmp_path: Path, looks: str, needed: int) -> None:
    """The wheels may turn for 0.64 s after the base node has gone, and the watchdog comes back after 1 s.

    Between the last two looks the logs are moved, which takes up to 10 s.
    """
    code, output, calls = _stop_all(tmp_path, looks)
    assert code == 0 and ALL_OFF in output
    assert len(_patterns(calls, "pgrep")) == needed
    assert calls[-4:] == [calls[-1], "sleep 1", calls[-1], calls[-1]], "the two looks are not 1 s apart"


@pytest.mark.parametrize("looks", ["1", "x", "0x", "00x"])
def test_robot_script_does_not_confirm_what_it_did_not_see(tmp_path: Path, looks: str) -> None:
    _, card = _keep_logs(tmp_path)
    code, output, calls = _stop_all(tmp_path, looks)
    assert code == 1 and ALL_OFF not in output
    assert calls[-1].startswith("pgrep "), "a wait after the last check only delays the warning"
    assert _is_there(card) and NOT_SAVED not in output
    assert looks != "1" or "recovery_controller" in output, "it does not name what is left"


@pytest.mark.parametrize("command", [
    "bash /home/example/disaster_recovery_ws/scripts/rpi/start_all.sh", "bash ./start_camera.sh", "bash start_audio.sh",
    "bash /home/example/start_aruco.sh", "python3 /home/example/start.py -d", "python3 start.py",
    "python3 -u /home/example/disaster_recovery_ws/scripts/rpi/aruco_detector.py --rotate 270",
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
        stops = ["bash /home/example/disaster_recovery_ws/scripts/rpi/stop_all.sh", "python3 stop.py"]
        for command in stops + calls:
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


@pytest.mark.parametrize("name", ["grep 로봇에 남은 프로그램이 없습니다. /tmp/start_all.log", "node\r{}", "node\u2028{}"])
def test_stop_does_not_take_a_program_name_for_the_confirmation(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str], name: str) -> None:
    pc.answer = _stop_all(tmp_path, "1", "4242 " + name.format(pc.start.ROBOT_STOP_CONFIRMED))[1]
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
    for command, expected in (("python3 /home/example/start.py", True), ("/usr/bin/python3 ./start.py --tmux", True),
                              ("bash -c python3 /home/example/start.py", False), ("vim start.py", False)):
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
    for command in ("turtlebot3_ros", "recovery_controller", "start_all.sh", "python3 /home/example/start.py"):
        assert re.search(pattern, command)
    assert not re.search(pattern, "bash -c " + pc.start.ROBOT_LOOK_COMMAND), "it finds itself"


# ---- the logs that start_all.sh keeps in memory (#161) ---------------------------------------------------------------
NOT_SAVED = "⚠ 로그"


def _keep_logs(tmp_path: Path, run: str = "20261228_003000_a1b2") -> Tuple[Path, Path]:
    """Logs of a run in memory: (the folder of all runs in memory, that on the card)."""
    memory, card = tmp_path / "ros_log", tmp_path / ".ros" / "log"
    (memory / run / "2026-12-28-launch").mkdir(parents=True)
    (memory / run / "started").touch()
    (memory / run / "2026-12-28-launch" / "launch.log").write_text("launch")
    (memory / run / "camera_node_42.log").write_text("camera")
    return memory, card


def _is_there(folder: Path, run: str = "20261228_003000_a1b2") -> bool:
    logs = (folder / run / "camera_node_42.log", folder / run / "2026-12-28-launch" / "launch.log")
    return all(log.exists() for log in logs) and [log.read_text() for log in logs] == ["camera", "launch"]


def test_logs_are_on_the_card_before_the_robot_says_that_it_is_off(tmp_path: Path) -> None:
    """The user may cut the power as soon as the last line is there."""
    memory, card = _keep_logs(tmp_path)
    card.mkdir(parents=True)
    (card / "older.log").write_text("older")
    card.chmod(0o750)
    _keep_logs(tmp_path, "20261228_010000_c3d4")
    _stand_in(tmp_path, "sync", 'echo "sync $*" >> "$MARKS/calls"; ls "$HOME"/.ros/log/* >> "$MARKS/at_sync"\n')
    code, output, calls = _stop_all(tmp_path, "0")
    assert code == 0 and output.splitlines()[-1].startswith(ALL_OFF) and NOT_SAVED not in output
    assert _is_there(card) and _is_there(card, "20261228_010000_c3d4") and list(memory.iterdir()) == []
    assert (card / "older.log").read_text() == "older"
    assert calls[-2].startswith("sync ") and (tmp_path / "at_sync").read_text().count("camera_node_42.log") == 2
    assert card.stat().st_mode & 0o777 == 0o750, "the folder on the card got the rights of the one in memory"


def test_only_started_runs_are_moved(tmp_path: Path) -> None:
    """A custom log directory and a link to another run belong to the user."""
    memory, card = _keep_logs(tmp_path)
    manual = memory / "manual"
    manual.mkdir()
    (manual / "notes").write_text("mine")
    (memory / "linked").mkdir()
    (memory / "linked" / "started").symlink_to(manual / "notes")
    (memory / "other").symlink_to(tmp_path / "outside")
    (tmp_path / "outside").mkdir()
    (tmp_path / "outside" / "started").write_text("outside")
    _keep_logs(tmp_path, "changed")
    (tmp_path / "at_look_2").write_text('mv "$HOME/ros_log/changed/started" "$HOME/ros_log/changed/notes"\n')
    code, output, _ = _stop_all(tmp_path, "0")
    assert code == 0 and NOT_SAVED not in output and _is_there(card)
    assert manual.is_dir() and (manual / "notes").read_text() == "mine" and (memory / "other").is_symlink()
    assert (memory / "linked" / "started").is_symlink()
    assert (tmp_path / "outside" / "started").read_text() == "outside"
    assert _is_there(memory, "changed") and len(list(card.iterdir())) == 1


@pytest.mark.parametrize("fault", ["", "cp", "sync"])
def test_logs_of_a_node_that_still_runs_are_copied_only(tmp_path: Path, fault: str) -> None:
    memory, card = _keep_logs(tmp_path)
    if fault:
        _stand_in(tmp_path, fault, "exit 1\n")
    code, output, _ = _stop_all(tmp_path, "1")
    assert code == 1 and ALL_OFF not in output
    assert _is_there(card) == (fault != "cp") and _is_there(memory)
    assert output.count(NOT_SAVED) == bool(fault)
    assert output.index("❌") < output.index("💾"), "the robot may move: that comes before the wait for the card"


@pytest.mark.parametrize("moment", ["at_look_2", "sync"])
@pytest.mark.parametrize("looks", ["000", "001", "00100"])
def test_a_robot_that_is_turned_on_meanwhile_keeps_its_logs(tmp_path: Path, moment: str, looks: str) -> None:
    """Moving the logs takes up to 10 s. Before, the logs of the new nodes were deleted and the robot counted as off."""
    memory, card = _keep_logs(tmp_path)
    start = 'cd "$HOME/ros_log"; mkdir new; touch new/started; echo new > new/camera_node_7.log\n'
    if moment == "sync":
        _stand_in(tmp_path, "sync", f'[ -e "$HOME/ros_log/new" ] || {{ {start.strip()}; }}\n')
    else:
        (tmp_path / moment).write_text(start)
    (tmp_path / "at_look_3").write_text('ls "$HOME/ros_log" > "$MARKS/after_the_move"\n')
    code, output, _ = _stop_all(tmp_path, looks)
    assert (tmp_path / "after_the_move").read_text().split() == ["new"] and _is_there(card)
    if looks == "000":
        assert code == 0 and output.count(NOT_SAVED) == 1 and output.splitlines()[-1].startswith(ALL_OFF)
        assert (memory / "new" / "camera_node_7.log").read_text() == "new\n"
        return
    assert (card / "new" / "camera_node_7.log").read_text() == "new\n" and NOT_SAVED not in output
    if looks == "001":
        assert code == 1 and ALL_OFF not in output and (memory / "new" / "camera_node_7.log").exists()
    else:
        assert code == 0 and output.count(ALL_OFF) == 1 and list(memory.iterdir()) == []


def test_a_half_written_log_on_the_card_is_replaced(tmp_path: Path) -> None:
    """The time limit can end a copy half way. What is left on the card is newer than the log in memory."""
    memory, card = _keep_logs(tmp_path)
    run = next(memory.iterdir()).name
    (card / run).mkdir(parents=True)
    (card / run / "camera_node_42.log").write_text("cam")
    os.utime(memory / run / "camera_node_42.log", (1, 1))
    assert _stop_all(tmp_path, "0")[0] == 0
    assert _is_there(card) and (card / run / "camera_node_42.log").stat().st_mtime == 1


def _stop_all_in_background(env: dict[str, str]) -> subprocess.Popen[bytes]:
    """Give each stop its own process group for terminal signals."""
    def reset_signals() -> None:
        # 상위 셸이 무시한 신호를 물려받으면 종료 스크립트에서 trap을 빼도 시험이 통과한다.
        signal.signal(signal.SIGHUP, signal.SIG_DFL)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    return subprocess.Popen(["bash", str(STOP_ALL)], env=env, stdout=subprocess.PIPE,
                            start_new_session=True, preexec_fn=reset_signals)


@pytest.mark.parametrize("lost", ["output", "terminal", "ctrl_c"])
def test_a_direct_stop_survives_interruptions(tmp_path: Path, lost: str) -> None:
    """The first one-second wait comes before the base and the camera get their stop signals."""
    memory, card = _keep_logs(tmp_path)
    env = _robot_env(tmp_path)
    _stand_in(tmp_path, "sleep", 'if [ ! -e "$MARKS/wait" ]; then touch "$MARKS/wait"; echo wait; /bin/sleep 1; fi\n')
    stop = _stop_all_in_background(env)
    assert stop.stdout is not None
    stop.stdout.readline()
    assert stop.stdout.readline() == b"wait\n"
    if lost == "output":
        stop.stdout.close()
        stop.wait(timeout=10)
    else:
        os.killpg(stop.pid, signal.SIGINT if lost == "ctrl_c" else signal.SIGHUP)
        output = stop.communicate(timeout=10)[0].decode()
        assert stop.returncode == 0 and output.splitlines()[-1].startswith(ALL_OFF)
    calls = (tmp_path / "calls").read_text().splitlines()
    assert len([call for call in calls if call.startswith("pkill ")]) == 3 and len(_patterns(calls, "pgrep")) == 3
    assert _is_there(card) and list(memory.iterdir()) == []


def test_both_scripts_mean_the_same_folder_in_memory() -> None:
    """The other tests set XDG_RUNTIME_DIR and cannot see a difference in what stands in for it."""
    for name in ("start_all.sh", "stop_all.sh"):
        assert '"${XDG_RUNTIME_DIR:-/run/user/$UID}/ros_log"' in STOP_ALL.with_name(name).read_text(encoding="utf-8")


@pytest.mark.parametrize("fault", ["cp", "sync", "slow", "stuck"])
def test_logs_that_did_not_reach_the_card_stay_in_memory(tmp_path: Path, fault: str) -> None:
    """The robot is off all the same, and the PC looks for that in the last line."""
    memory, _ = _keep_logs(tmp_path)
    if fault in ("slow", "stuck"):      # a card that does not answer: the PC waits for 40 s at most
        # stuck: a program that waits in the kernel does not end on SIGTERM. The PC reads until nobody holds the output
        _stand_in(tmp_path, "cp", ("trap '' TERM; " if fault == "stuck" else "") + "exec /bin/sleep 20\n")
        _stand_in(tmp_path, "timeout", 'echo "timeout $1" >> "$MARKS/calls"; shift; exec /usr/bin/timeout 0.3 "$@"\n')
    else:
        _stand_in(tmp_path, fault, "exit 1\n")
    began = time.monotonic()
    # after Ctrl+C start_all.sh ignores SIGINT and SIGTERM and goes on as stop_all.sh
    code, output, calls = _on_robot(tmp_path, ["bash", "-c", f"trap '' INT TERM; exec bash {STOP_ALL}"], "0")
    assert code == 0 and output.count(NOT_SAVED) == 1 and output.splitlines()[-1].startswith(ALL_OFF)
    assert _is_there(memory)
    if fault in ("slow", "stuck"):
        assert time.monotonic() - began < 5.0
        assert [float(line.split()[1]) for line in calls if line.startswith("timeout ")] == [10]


@pytest.mark.parametrize("failed", ["a", "b", "c"])
def test_a_failed_copy_keeps_every_run(tmp_path: Path, failed: str) -> None:
    """A later successful copy must not hide an earlier failure."""
    for run in "abc":
        _keep_logs(tmp_path, run)
    _stand_in(tmp_path, "cp", f'run=${{@: -2:1}}; [[ "${{run%/}}" != */{failed} ]] && exec /bin/cp "$@"\n')
    code, output, _ = _stop_all(tmp_path, "0")
    assert code == 0 and output.count(NOT_SAVED) == 1 and output.splitlines()[-1].startswith(ALL_OFF)
    assert all(_is_there(tmp_path / "ros_log", run) for run in "abc")


@pytest.mark.parametrize("looks", ["00100", "001", "00x001"])
def test_retries_and_keep_share_ten_seconds(tmp_path: Path, looks: str) -> None:
    """Charge the lock wait as well. Once the second wait times out there is no time left for keep."""
    memory, card = _keep_logs(tmp_path)
    _stand_in(tmp_path, "timeout", 'echo "$1" >> "$MARKS/limits"; exec /usr/bin/timeout "$@"\n')
    _stand_in(tmp_path, "flock", """
case $(wc -l < "$MARKS/limits") in
    1) /bin/sleep 1.2; exit 1 ;;
    2) [[ "$LOOKS" = 00x* ]] && exec /bin/sleep 12; exec /usr/bin/flock "$@" ;;
    *) exit 1 ;;
esac
""")
    began = time.monotonic()
    code, output, _ = _stop_all(tmp_path, looks)
    elapsed = time.monotonic() - began
    limits = [float(limit) for limit in (tmp_path / "limits").read_text().split()]
    assert len(limits) == 2 and limits[0] == 10 and 0 < limits[1] <= 8.81
    exhausted = looks == "00x001"
    assert code == (looks != "00100") and output.count(NOT_SAVED) == exhausted
    assert _is_there(memory) == bool(code) and _is_there(card) != exhausted
    if exhausted:
        assert 9.5 <= elapsed < 12.0 and output.index("❌") < output.index(NOT_SAVED)


def test_a_late_error_with_nothing_in_memory_needs_no_warning(tmp_path: Path) -> None:
    """The other stop can finish saving before this stop finds out it ran out of time."""
    memory, card = _keep_logs(tmp_path)
    _stand_in(tmp_path, "timeout", '/usr/bin/timeout "$@"; exit 124\n')
    code, output, _ = _stop_all(tmp_path, "0")
    assert code == 0 and NOT_SAVED not in output and _is_there(card) and not list(memory.iterdir())


def test_slow_looks_leave_time_for_the_last_copy(tmp_path: Path) -> None:
    """Simulate 24 seconds already spent on shutdown. Another wait would eat into the last ten seconds."""
    memory, card = _keep_logs(tmp_path)
    command = ["bash", "-c", 'SECONDS=24; source "$0"', str(STOP_ALL)]
    code, output, calls = _on_robot(tmp_path, command, "1")
    assert len(_patterns(calls, "pgrep")) == 1 and code == 1 and ALL_OFF not in output
    assert _is_there(memory) and _is_there(card) and NOT_SAVED not in output


def test_saving_the_logs_does_not_look_like_a_node(tmp_path: Path) -> None:
    """The files have the names of the nodes. Another stop that sees one in a command line ends that command."""
    _keep_logs(tmp_path)
    for name in ("cp", "sync", "mkdir", "rm", "flock"):
        _stand_in(tmp_path, name, f'echo "{name} $*" | tr "\\n" " " >> "$MARKS/said"; echo >> "$MARKS/said"\n'
                                  f'PATH=/usr/bin:/bin exec env PATH="$PATH" {shutil.which(name)} "$@"\n')
    code, _, calls = _stop_all(tmp_path, "0")
    said = (tmp_path / "said").read_text().splitlines()
    assert code == 0 and {"cp", "sync", "rm", "flock"} <= {line.split()[0] for line in said}
    assert _is_there(tmp_path / ".ros" / "log")
    for pattern in _patterns(calls, "p"):
        assert [line for line in said if re.search(pattern, line)] == []


@pytest.mark.parametrize("new_run", [False, True])
def test_two_stops_at_the_same_time_save_the_logs_once(tmp_path: Path, new_run: bool) -> None:
    """Hold each copy until the other stop's answer or lock wait can be checked."""
    memory, card = _keep_logs(tmp_path)
    env = _robot_env(tmp_path)
    for name in ("flock", "mkdir", "sync"):
        _stand_in(tmp_path, name, f'echo call >> "$MARKS/{name}"; exec {shutil.which(name)} "$@"\n')
    _stand_in(tmp_path, "cp", """
echo cp >> "$MARKS/copies"
number=$(wc -l < "$MARKS/copies")
until [ -e "$MARKS/go$number" ]; do /bin/sleep 0.02; done
exec /bin/cp "$@"
""")

    def wait_for(name: str, count: int) -> None:
        path = tmp_path / name
        deadline = time.monotonic() + 3
        while not path.exists() or len(path.read_text().split()) < count:
            assert time.monotonic() < deadline, name
            time.sleep(0.01)

    with ExitStack() as stops:
        first = stops.enter_context(_stop_all_in_background(env))
        try:
            wait_for("copies", 1)
            if new_run:
                _keep_logs(tmp_path, "new")
            second = stops.enter_context(_stop_all_in_background(env))
            wait_for("flock", 2)
            with pytest.raises(subprocess.TimeoutExpired):
                second.wait(timeout=0.2)
            (tmp_path / "go1").touch()
            answer = first.communicate(timeout=5)[0].decode()
            assert first.returncode == 0 and answer.splitlines()[-1].startswith(ALL_OFF) and _is_there(card)
            assert answer.count(NOT_SAVED) == new_run and _is_there(memory, "new") == new_run
        finally:
            (tmp_path / "go1").touch()
            (tmp_path / "go2").touch()
        answer = second.communicate(timeout=5)[0].decode()
    assert second.returncode == 0 and NOT_SAVED not in answer and answer.splitlines()[-1].startswith(ALL_OFF)
    assert not list(memory.iterdir()) and _is_there(card, "new") == new_run
    for name in ("copies", "sync", "mkdir"):
        assert len((tmp_path / name).read_text().split()) == 1 + new_run


def test_the_pc_passes_on_that_logs_are_only_in_memory(
        pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    _keep_logs(tmp_path)
    _stand_in(tmp_path, "cp", "exit 1\n")
    pc.answer = _confirmed(tmp_path)
    assert pc.main("--stop") == 0
    shown = capsys.readouterr().out
    assert 0 <= shown.find("로그를 SD 카드로 다 옮기지 못했습니다") < shown.find("로봇에 남은 프로그램이 없는 것을 확인했습니다")
    assert ALL_OFF in shown and "35초" in shown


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
