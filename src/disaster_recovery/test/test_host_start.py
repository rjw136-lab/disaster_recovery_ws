"""One command for the robot and the web screen: start.py asks how the PC reaches the robot and sets both ends alike.

The robot and the PC only see each other when both use the same DDS settings: ~/ros_tailscale.sh on both, or on neither.
"""
import importlib.util
import os
import runpy
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any, Dict, List, Optional

import pytest

REPO = Path(__file__).resolve().parents[3]
LAN, TAILSCALE = "192.0.2.2", "100.64.0.2"
TAILSCALE_ENV = {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "CYCLONEDDS_URI": "file:///x/cyclonedds.xml"}


class _Pc:
    """start.py on a PC at which the addresses `up` answer and the user types `replies`."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch, home: Path) -> None:
        monkeypatch.setenv("TB3_LAN_IP", LAN)
        monkeypatch.setenv("TB3_TAILSCALE_IP", TAILSCALE)
        spec = importlib.util.spec_from_file_location("host_start", REPO / "scripts" / "host" / "start.py")
        assert spec is not None and spec.loader is not None
        self.start: ModuleType = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.start)
        self.patch = monkeypatch
        self.up: List[str] = [LAN, TAILSCALE]
        self.replies: List[str] = []
        self.connected: List[Optional[str]] = []
        self.robot_commands: List[str] = []
        self.launched: Dict[str, str] = {}
        self.running = False
        self.robot_on_tailscale = False
        (home / "ros_tailscale.sh").write_text(
            "export ROS_DOMAIN_ID=0\nexport RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n"
            "export CYCLONEDDS_URI=file:///x/cyclonedds.xml\nunset ROS_LOCALHOST_ONLY\necho noise\n", encoding="utf-8")
        monkeypatch.setenv("HOME", str(home))
        monkeypatch.chdir(home)
        (home / "ws").mkdir()
        monkeypatch.setattr(self.start, "WORKSPACE_DIR", str(home / "ws"))
        for name in TAILSCALE_ENV:
            # start.py writes os.environ directly. Track even initially absent
            # keys so teardown removes the simulated profile in that case too.
            monkeypatch.setenv(name, "")
            monkeypatch.delenv(name)

        def connect(manager: Any, **_: Any) -> bool:
            self.connected.append(manager.ip)
            manager.ssh_client = SimpleNamespace(exec_command=on_robot, close=lambda: None)
            return True

        def on_robot(command: str, **_: Any) -> Any:
            if "/environ" in command:
                return None, SimpleNamespace(read=lambda: b"1\n" if self.robot_on_tailscale else b"0\n"), None
            self.robot_commands.append(command)
            return None, None, None

        def run_robot(_: Any) -> bool:
            return self.running or bool(self.robot_commands)

        def launch(_: Any, name: str, command: str, *_args: Any, **_kwargs: Any) -> Any:
            self.launched[name] = command
            return SimpleNamespace(poll=lambda: 0, pid=0)

        monkeypatch.setattr(self.start, "answers", lambda address: address in self.up)
        monkeypatch.setattr(self.start.RobotManager, "connect_ssh", connect)
        monkeypatch.setattr(self.start.RobotManager, "is_robot_running", run_robot)
        monkeypatch.setattr(self.start.HostProcessManager, "launch", launch)
        monkeypatch.setattr(self.start.PreFlightChecker, "check_all", lambda: True)
        monkeypatch.setattr(self.start, "end_session", lambda *_: True)
        monkeypatch.setattr(self.start, "signal", SimpleNamespace(SIGINT=2, SIGTERM=15, signal=lambda *_: None))
        monkeypatch.setattr(self.start, "time", SimpleNamespace(sleep=lambda _: None))
        monkeypatch.setattr("builtins.input", lambda *_: self.replies.pop(0))
        self.terminal(True)

    def terminal(self, present: bool) -> None:
        self.patch.setattr(self.start.sys, "stdin", SimpleNamespace(isatty=lambda: present))

    def main(self, *arguments: str) -> int:
        self.patch.setattr(sys, "argv", ["start.py", *arguments])
        try:
            self.start.main()
        except SystemExit as end:
            return int(end.code or 0)
        return 0

    def settings(self) -> Dict[str, Optional[str]]:
        return {name: self.start.os.environ.get(name) for name in TAILSCALE_ENV}


@pytest.fixture
def pc(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> _Pc:
    return _Pc(monkeypatch, tmp_path)


@pytest.mark.parametrize("inherited", [False, True])
def test_mock_dds_profile_is_restored_after_start(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                                 inherited: bool) -> None:
    for name in TAILSCALE_ENV:
        monkeypatch.setenv(name, "original")
        if not inherited:
            monkeypatch.delenv(name)
    before = {name: os.environ.get(name) for name in TAILSCALE_ENV}
    with monkeypatch.context() as isolated:
        host = _Pc(isolated, tmp_path)
        assert host.main("--web", "--net", "tailscale") == 0
        assert host.settings() == TAILSCALE_ENV
    assert host.settings() == before


@pytest.mark.parametrize("reply, address, both_ends_on_tailscale", [("1", LAN, False), ("2", TAILSCALE, True)])
def test_the_answer_sets_the_address_and_both_ends(pc: _Pc, reply: str, address: str,
                                                   both_ends_on_tailscale: bool) -> None:
    pc.replies = [reply]
    assert pc.main("--web") == 0
    assert pc.connected == [address]
    assert ("ROS_TAILSCALE=1" in pc.robot_commands[0]) is both_ends_on_tailscale
    assert pc.settings() == (TAILSCALE_ENV if both_ends_on_tailscale else dict.fromkeys(TAILSCALE_ENV))


@pytest.mark.parametrize("up, address", [([LAN, TAILSCALE], LAN), ([TAILSCALE], TAILSCALE), ([LAN], LAN)])
def test_enter_takes_the_way_that_answers(pc: _Pc, capsys: pytest.CaptureFixture[str], up: List[str],
                                          address: str) -> None:
    pc.up, pc.replies = up, [""]
    pc.main("--web")
    assert pc.connected == [address]
    shown = capsys.readouterr().out
    assert shown.count("응답 없음") == 2 - len(up), "the question does not show which way answers"


def test_a_wrong_key_asks_again(pc: _Pc) -> None:
    pc.replies = ["x", "3", "2"]
    pc.main("--web")
    assert pc.connected == [TAILSCALE] and not pc.replies


@pytest.mark.parametrize("arguments, address", [
    (["--net", "tailscale"], TAILSCALE), (["--net", "lan"], LAN), (["--robot-ip", TAILSCALE], TAILSCALE)])
def test_no_question_when_the_way_is_given(pc: _Pc, arguments: List[str], address: str) -> None:
    pc.main("--web", *arguments)      # a question would fail: there is no reply
    assert pc.connected == [address]
    assert pc.settings() == (TAILSCALE_ENV if address == TAILSCALE else dict.fromkeys(TAILSCALE_ENV))


def test_no_question_without_a_terminal(pc: _Pc) -> None:
    pc.terminal(False)
    pc.up = [TAILSCALE]
    pc.main("--web")
    assert pc.connected == [TAILSCALE] and "ROS_TAILSCALE=1" in pc.robot_commands[0]


def test_ordinary_way_drops_tailscale_settings_of_the_shell(pc: _Pc) -> None:
    for name, value in TAILSCALE_ENV.items():
        pc.patch.setenv(name, value)
    pc.replies = ["1"]
    pc.main("--web")
    assert pc.settings() == dict.fromkeys(TAILSCALE_ENV)


def test_tailscale_without_its_settings_does_not_start(pc: _Pc, tmp_path: Path,
                                                       capsys: pytest.CaptureFixture[str]) -> None:
    (tmp_path / "ros_tailscale.sh").unlink()
    pc.replies = ["2"]
    assert pc.main("--web") == 1
    assert not pc.robot_commands and not pc.launched, "started although the PC would not see the robot"
    assert "ros_tailscale.sh" in capsys.readouterr().out


@pytest.mark.parametrize("reply, robot_on_tailscale", [("1", True), ("2", False), ("2", True), ("1", False)])
def test_a_robot_that_is_already_on_sets_the_pc(pc: _Pc, reply: str, robot_on_tailscale: bool) -> None:
    """Started by hand with the other settings, the robot would not get the heartbeat and the drive commands."""
    pc.running, pc.robot_on_tailscale, pc.replies = True, robot_on_tailscale, [reply]
    pc.main("--web")
    assert not pc.robot_commands, "started twice"
    assert pc.settings() == (TAILSCALE_ENV if robot_on_tailscale else dict.fromkeys(TAILSCALE_ENV))


@pytest.mark.parametrize("arguments", [["--stop"], ["--status"]])
def test_stop_and_status_ask_nothing(pc: _Pc, arguments: List[str]) -> None:
    pc.patch.setattr(pc.start, "stop_all_system", lambda *_: True)
    pc.patch.setattr(pc.start, "check_status", lambda *_: None)
    assert pc.main(*arguments) == 0


@pytest.mark.parametrize("python, again", [("/home/x/miniconda3/bin/python3", True), ("/usr/bin/python3", False)])
def test_conda_does_not_keep_the_robot_off(monkeypatch: pytest.MonkeyPatch, python: str, again: bool) -> None:
    """The python of conda has no paramiko; a new terminal on the control PC starts with conda on."""
    calls: List[List[str]] = []

    def execv(_: str, arguments: List[str]) -> None:
        calls.append(arguments)
        raise SystemExit(0)
    monkeypatch.setitem(sys.modules, "paramiko", None)
    monkeypatch.setattr(sys, "executable", python)
    monkeypatch.setattr(sys, "argv", ["start.py", "--help"])
    monkeypatch.setattr(os, "execv", execv)
    with pytest.raises(SystemExit):
        runpy.run_path(str(REPO / "scripts" / "host" / "start.py"), run_name="__main__")
    assert calls == ([["/usr/bin/python3", str(REPO / "scripts" / "host" / "start.py"), "--help"]] if again else [])


def test_web_starts_the_web_screen_only(pc: _Pc, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """web_telemetry_node starts the AI, the heartbeat and the map by itself."""
    pc.replies = ["1"]
    pc.main("--web")
    assert list(pc.launched.values()) == ["ros2 run disaster_recovery web_telemetry_node"]
    assert "http://localhost:8080" in capsys.readouterr().out
    assert Path.cwd() == tmp_path / "ws", "the map would be saved in the folder in which the user happens to be"


def test_no_implicit_lab_destination(monkeypatch: pytest.MonkeyPatch) -> None:
    for name in ("TB3_LAN_IP", "TB3_TAILSCALE_IP"):
        monkeypatch.delenv(name, raising=False)
    spec = importlib.util.spec_from_file_location("host_start", REPO / "scripts" / "host" / "start.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.DEFAULT_ROBOT_CANDIDATE_IPS == []
    assert module.choose_address(SimpleNamespace(robot_ip=None, net=None)) is None
    with pytest.raises(SystemExit):
        module.choose_address(SimpleNamespace(robot_ip=None, net="tailscale"))
    assert module.choose_address(SimpleNamespace(robot_ip=LAN, net=None)) == LAN
