"""scripts/rpi/start_all.sh has to survive the loss of its SSH session, end on Ctrl+C and wake up a silent LiDAR.

While the robot is on, the log files of ROS are kept in memory, not on the SD card (#161).
The script runs in a pseudo terminal with stand-ins for ros2, pkill, pgrep, sudo, timeout, loginctl and sleep: no robot
process and no USB port is touched.
"""

from __future__ import annotations

import importlib.util
import os
import pty
import signal
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Callable, Iterator, List, Tuple

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "rpi" / "start_all.sh"
KILL_CAMERA = "-9 -x camera_node"
KILL_CAMERA_AT_STOP = "-9 -x [c]amera_node"      # another stop at the same time does not see it as a node
ON_CARD, IN_MEMORY = ".ros/log", "run/ros_log"
ROS_LOGS = [f"camera_node_{part}.log" for part in ("camera_ros", "disaster_recovery", "turtlebot3_bringup")]

ROS2 = """#!/bin/bash
# stands for `ros2 launch`: prints all the time and ends when it cannot print any more
# and for `ros2 topic echo --once /scan`: succeeds when there is a scan
if [ "$1" = topic ]; then      # like the real one it looks only after the bringup before it has started
    echo >> "$MARKS/checks"
    until [ "$(grep -c turtlebot3_bringup "$MARKS/started")" -ge "$(wc -l < "$MARKS/checks")" ]; do sleep 0.01; done
    [ -e "$MARKS/scan" ]; exit
fi
trap 'exit 130' INT      # without it bash forgets a Ctrl+C that comes just when the `sleep` below ends
mkdir -p "${ROS_LOG_DIR:=$HOME/.ros/log}"      # like the log library of ROS
echo "log of $2" > "$ROS_LOG_DIR/camera_node_$2.log"
echo "$2" >> "$MARKS/started"
if [ "$2" = disaster_recovery ]; then printf '%s\n' "$@" > "$MARKS/disaster.args"; fi
trap 'exit 130' INT      # as the real one: without this, bash goes on when a sleep has just ended by itself
while echo "output of $2"; do echo >> "$MARKS/$2"; sleep 0.05; done
"""
STAND_INS = """
ros2() { "$MARKS/ros2" "$@"; }
pkill() { echo "$*" >> "$MARKS/pkill"; }
pgrep() { [ -e "$MARKS/left" ] && echo "4242 recovery_controller"; }
timeout() { echo "$*" >> "$MARKS/limits"; while [[ "$1" == -* ]]; do shift; done; shift; "$@"; }
loginctl() { [ "$#" = 4 ] && [ "$*" = "show-user $UID --property=Linger --value" ] && echo "$LINGER"; }
sudo() {
    [ "$LIDAR" != no_sudo ] || return 1
    echo "${*: -4}" >> "$MARKS/usb"
    if [ "$LIDAR" = silent ] && [ "${*: -4}" = "-l 1-1 -a on" ]; then touch "$MARKS/scan"; fi
}
sleep() {
    [ "$1" = 10 ] || { command sleep 0.01; return; }
    touch "$MARKS/power_is_off"
    command sleep "$POWER_OFF_S"
}
[ -z "$FAILS" ] || eval "$FAILS() { return 1; }; export -f $FAILS"
taskset() {
    if [ "$1" = -pc ]; then echo "pid $2's current affinity list: 0-3"; return; fi
    echo "$*" >> "$MARKS/cpu-pins"
    shift 2
    "$@"
}
export -f taskset ros2 pkill pgrep timeout loginctl sudo sleep
read -ra ARGS <<< "$TEST_LAUNCH_ARGS"
exec bash "$MARKS/scripts/rpi/start_all.sh" "${ARGS[@]}"
"""


@pytest.fixture(autouse=True)
def _folders_of_its_own(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """The scripts move and delete logs: never those of the user who runs the tests."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    monkeypatch.delenv("ROS_LOG_DIR", raising=False)


def _wait(done: Callable[[], bool], timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while not done() and time.monotonic() < deadline:
        time.sleep(0.02)
    return done()


def _lines(path: Path) -> int:
    return path.read_text().count("\n") if path.exists() else 0


@contextmanager
def _running(tmp_path: Path, lidar: str = "ok", power_off_s: str = "0.01", linger: str = "yes",
             **settings: str) -> Iterator[Tuple[int, int, Path]]:
    """The script on a terminal of its own: (pid, terminal, folder)."""
    copy = tmp_path / "scripts" / "rpi" / "start_all.sh"
    copy.parent.mkdir(parents=True)
    copy.write_text(SCRIPT.read_text(encoding="utf-8").replace("/tmp/", f"{tmp_path}/"), encoding="utf-8")
    # exec resolves external executables, so point this test copy at the stand-in explicitly.
    wrapper = SCRIPT.with_name("bringup_base.sh").read_text(encoding="utf-8")
    assert wrapper.count("exec ros2 launch") == 1
    copy.with_name("bringup_base.sh").write_text(wrapper.replace("exec ros2 launch", 'exec "$MARKS/ros2" launch'))
    copy.with_name("stop_all.sh").write_text(
        SCRIPT.with_name("stop_all.sh").read_text(encoding="utf-8"), encoding="utf-8")
    for folder in ("install", "run"):
        (tmp_path / folder).mkdir(exist_ok=True)
    (tmp_path / "install" / "setup.bash").touch()
    (tmp_path / "ros2").write_text(ROS2)
    (tmp_path / "ros2").chmod(0o755)
    if lidar == "ok":
        (tmp_path / "scan").touch()
    env = {**os.environ, "HOME": str(tmp_path), "MARKS": str(tmp_path), "LIDAR": lidar, "POWER_OFF_S": power_off_s,
           "XDG_RUNTIME_DIR": str(tmp_path / "run"), "LINGER": linger, **settings}
    pid, terminal = pty.fork()
    if pid == 0:
        signal.signal(signal.SIGHUP, signal.SIG_DFL)
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        os.execvpe("bash", ["bash", "-c", STAND_INS], env)
    try:
        yield pid, terminal, tmp_path
    finally:
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def _nodes_run(folder: Path) -> bool:
    return _wait(lambda: _lines(folder / "disaster_recovery") >= 3, 20.0)


@pytest.fixture
def session(tmp_path: Path) -> Iterator[Tuple[int, int, Path]]:
    """The script up to the point where the robot nodes run."""
    with _running(tmp_path) as run:
        assert _nodes_run(tmp_path), "the robot nodes were never started"
        yield run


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
    assert _lines(folder / "pkill") == 2, "the clean-up ran although nobody asked for it"


@pytest.mark.parametrize("left", [False, True])
def test_ctrl_c_ends_everything_and_looks(session: Tuple[int, int, Path], left: bool) -> None:
    pid, terminal, folder = session
    if left:      # a node that ignores the signal
        (folder / "left").touch()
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
    assert os.WIFEXITED(ended[0][1]) and os.WEXITSTATUS(ended[0][1]) == left
    said = (folder / "start_all.log").read_text(encoding="utf-8")
    assert ("✅ 확인 완료" in said) != left and ("❌" in said) == left and "깔끔하게" not in said
    calls = (folder / "pkill").read_text().splitlines()
    assert len(calls) == 5, "the clean-up did not run"
    # camera_ros often hangs on SIGTERM and keeps the camera from the next start (#123)
    assert [call for call in calls if "-9" in call] == [calls[1], calls[4]] == [KILL_CAMERA, KILL_CAMERA_AT_STOP]


def test_stop_all_ends_a_hung_camera(tmp_path: Path) -> None:
    """First everybody may end by themselves, a second later a camera that is still there is killed (#123)."""
    stand_ins = ('pkill() { echo "$*" >> "$MARKS/calls"; }; sleep() { echo "sleep $1" >> "$MARKS/calls"; }; '
                 'pgrep() { return 1; }; export -f pkill sleep pgrep; ')
    subprocess.run(["bash", "-c", stand_ins + f"bash {SCRIPT.with_name('stop_all.sh')}"], check=True,
                   env={**os.environ, "MARKS": str(tmp_path)}, stdout=subprocess.DEVNULL)
    calls = (tmp_path / "calls").read_text().splitlines()
    assert "amera_node" in calls[0] and calls[1] == "sleep 1" and KILL_CAMERA_AT_STOP in calls[2:4]


def test_start_py_ends_a_hung_camera(monkeypatch: pytest.MonkeyPatch) -> None:
    spec = importlib.util.spec_from_file_location("rpi_start", SCRIPT.with_name("start.py"))
    assert spec is not None and spec.loader is not None
    start = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(start)
    calls: List[str] = []
    monkeypatch.setattr(start.subprocess, "run", lambda cmd, **_: calls.append(" ".join(cmd[1:])))
    monkeypatch.setattr(start.time, "sleep", lambda s: calls.append(f"sleep {s:.0f}"))
    start.kill_existing_processes()
    assert "camera_node" in calls[0] and calls[1:] == ["sleep 1", KILL_CAMERA]


@pytest.mark.parametrize("name", ["start_all.sh", "start_camera.sh", "start.py"])
def test_camera_stamps_with_the_node_clock(name: str) -> None:
    """The driver's own stamp falls 33 ms further behind every hour, until the onboard YOLO drops all frames (#120)."""
    script = (SCRIPT.parent / name).read_text(encoding="utf-8")
    command = script[script.index("jpeg_quality:=") - 700:script.index("jpeg_quality:=") + 200]
    assert "camera_node" in command and "use_node_time:=true" in command


OFF_ON = ["-l 2 -a off", "-l 1-1 -a off", "-l 1-1 -a on", "-l 2 -a on"]


@pytest.mark.parametrize("lidar, usb, bringups, warning", [
    ("ok", [], 1, ""),
    ("silent", OFF_ON, 2, ""),
    ("dead", OFF_ON * 2, 3, "자율 복귀를 하지 않습니다"),
    ("no_sudo", [], 2, "sudoers"),
])
def test_silent_lidar_gets_a_usb_power_cycle(
        tmp_path: Path, lidar: str, usb: List[str], bringups: int, warning: str) -> None:
    """No scan: USB power off and on, at most twice. The robot nodes start in every case (#121)."""
    with _running(tmp_path, lidar):
        assert _nodes_run(tmp_path), "the robot nodes were never started"
        assert _wait(lambda: (tmp_path / "started").read_text().count("turtlebot3_bringup") == bringups, 5.0)
        done = (tmp_path / "usb").read_text().splitlines() if (tmp_path / "usb").exists() else []
        started = (tmp_path / "started").read_text().split()
        log = (tmp_path / "start_all.log").read_text(encoding="utf-8")
    assert done == usb
    assert started.index("disaster_recovery") >= _lines(tmp_path / "checks"), "a node started before the last check"
    assert warning in log and ("⚠ LiDAR" in log) == bool(warning)


def test_ctrl_c_during_the_power_cycle_leaves_the_usb_power_on(tmp_path: Path) -> None:
    with _running(tmp_path, "dead", power_off_s="1") as (pid, terminal, folder):
        assert _wait((folder / "power_is_off").exists, 10.0)
        os.write(terminal, b"\x03")
        look = os.WEXITED | os.WNOHANG | os.WNOWAIT
        assert _wait(lambda: os.waitid(os.P_PID, pid, look) is not None, 10.0), "Ctrl+C did not end the script"
        assert (folder / "usb").read_text().splitlines() == OFF_ON
        assert not (folder / "disaster_recovery").exists()


# ---- the log files of ROS (#161) -------------------------------------------------------------------------------------
def _logs(folder: Path) -> List[str]:
    return sorted(path.name for path in folder.rglob("*.log"))


@pytest.mark.parametrize("left", [False, True])
def test_ros_logs_reach_the_card_when_the_robot_ends(tmp_path: Path, left: bool) -> None:
    """A node that writes its log to a busy SD card can stop the control for 0.5 s."""
    earlier = tmp_path / IN_MEMORY / "earlier"      # a run whose logs could not be moved
    earlier.mkdir(parents=True)
    (earlier / "started").touch()
    (earlier / ROS_LOGS[1]).write_text("earlier")
    with _running(tmp_path) as (pid, terminal, folder):
        assert _nodes_run(folder)
        new = [path for path in (folder / IN_MEMORY).iterdir() if path != earlier]
        assert len(new) == 1 and new[0].is_dir()
        run = new[0]
        assert (run / "started").is_file()
        assert _logs(run) == ROS_LOGS and not (folder / ON_CARD).exists(), "not a folder of its own"
        assert "5 loginctl show-user" in (folder / "limits").read_text(), "a slow answer would hold up a stop"
        if left:      # it may still write, so its log stays where it is as well
            (folder / "left").touch()
        os.write(terminal, b"\x03")
        look = os.WEXITED | os.WNOHANG | os.WNOWAIT
        assert _wait(lambda: os.waitid(os.P_PID, pid, look) is not None, 10.0), "Ctrl+C did not end the script"
        assert _logs(folder / ON_CARD / run.name) == ROS_LOGS
        assert (folder / ON_CARD / run.name / ROS_LOGS[1]).read_text() == "log of disaster_recovery\n"
        assert (folder / ON_CARD / "earlier" / ROS_LOGS[1]).read_text() == "earlier"
        assert _logs(run) == (ROS_LOGS if left else [])


@pytest.mark.parametrize("linger, runtime_folder", [("no", True), ("", True), ("yes", False)])
def test_ros_logs_go_to_the_card_when_memory_does_not_last(tmp_path: Path, linger: str, runtime_folder: bool) -> None:
    """Without lingering the system deletes the folder in memory at the end of the last SSH session."""
    elsewhere = {} if runtime_folder else {"XDG_RUNTIME_DIR": str(tmp_path / "ros2")}      # a file, not a folder
    with _running(tmp_path, linger=linger, **elsewhere) as (_, _, folder):
        assert _nodes_run(folder), "the robot nodes were never started"
        assert _logs(folder / ON_CARD) == ROS_LOGS
        assert "⚠ 로그" in (folder / "start_all.log").read_text(encoding="utf-8")


@pytest.mark.parametrize("tool", ["mktemp", "date"])
def test_ros_logs_go_to_the_card_when_memory_cannot_be_written(tmp_path: Path, tool: str) -> None:
    """ROS does not start a node that cannot write its log. mktemp: no new folder. date: it writes the first file."""
    with _running(tmp_path, FAILS=tool) as (_, _, folder):
        assert _nodes_run(folder), "the robot nodes were never started"
        assert _logs(folder / ON_CARD) == ROS_LOGS
        assert "⚠ 로그" in (folder / "start_all.log").read_text(encoding="utf-8")


def test_a_log_folder_that_the_user_has_set_is_kept(tmp_path: Path) -> None:
    with _running(tmp_path, ROS_LOG_DIR=str(tmp_path / "mine")) as (_, _, folder):
        assert _nodes_run(folder)
        assert _logs(folder / "mine") == ROS_LOGS


@pytest.mark.parametrize('flags,expected', [
    ('--onboard-yolo --onboard-yolo-native', True),
    ('--onboard-yolo', False),
    ('--no-onboard-yolo --onboard-yolo-native', False),
    ('--baseline --onboard-yolo-native', False),
])
def test_native_yolo_requires_opt_in_and_enabled_detector(tmp_path, flags, expected):
    with _running(tmp_path, TEST_LAUNCH_ARGS=flags, ONBOARD_YOLO_MODEL_DIR='') as (_, _, folder):
        assert _nodes_run(folder)
        args = (folder / 'disaster.args').read_text().splitlines()
        assert ('onboard_yolo_native:=true' in args) == expected


def test_camera_front_is_opt_in_and_cannot_fall_back_to_unmodified_driver(tmp_path):
    import shutil
    launcher = SCRIPT.with_name("bringup_base.sh")
    root = tmp_path / "scripts" / "rpi"
    root.mkdir(parents=True)
    copy = root / launcher.name
    shutil.copyfile(launcher, copy)
    fake = tmp_path / "ros2"
    fake.write_text('#!/bin/bash\nprintf "%s\\n" "$AMENT_PREFIX_PATH" "$@"\n')
    fake.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path) + ":" + os.environ["PATH"], AMENT_PREFIX_PATH="/opt/ros/humble",
               TURTLEBOT3_MODEL="burger")
    def run():
        return subprocess.run(["bash", str(copy)], env=env, capture_output=True, text=True)
    stock = run()
    assert stock.returncode == 0 and stock.stdout.splitlines() == [
        "/opt/ros/humble", "launch", "turtlebot3_bringup", "robot.launch.py"]
    front = tmp_path / ".tb3-front"
    front.mkdir()
    assert run().returncode != 0
    binary = front / "lib/turtlebot3_node/turtlebot3_ros"
    binary.parent.mkdir(parents=True)
    binary.write_text("wheels.reverse_front")
    binary.chmod(0o755)
    marker = front / "share/ament_index/resource_index/packages/turtlebot3_node"
    marker.parent.mkdir(parents=True)
    marker.touch()
    assert run().returncode != 0
    params = front / "burger.yaml"
    params.write_text("      wheels:\n        reverse_front: true\n")
    ready = run()
    assert ready.returncode == 0 and ready.stdout.splitlines() == [
        f"{front}:/opt/ros/humble", "launch", "turtlebot3_bringup", "robot.launch.py", f"tb3_param_dir:={params}"]
    env["TURTLEBOT3_MODEL"] = "waffle"
    assert run().returncode != 0
    env["TURTLEBOT3_MODEL"] = "burger"
    binary.write_text("stock")
    assert run().returncode != 0
    for name in ("start_all.sh", "start.py"):
        assert launcher.name in SCRIPT.with_name(name).read_text()


def test_lds01_only_enrolled_device(tmp_path):
    import shutil
    launcher = SCRIPT.with_name("bringup_base.sh")
    root = tmp_path / "scripts" / "rpi"
    root.mkdir(parents=True)
    copy = root / launcher.name
    shutil.copyfile(launcher, copy)
    fake = tmp_path / "ros2"
    fake.write_text('#!/bin/bash\necho "$AMENT_PREFIX_PATH $TB3_LDS01_DEVICE"\n')
    fake.chmod(0o755)
    env = dict(PATH=str(tmp_path) + ":" + os.environ["PATH"], AMENT_PREFIX_PATH="/opt/ros/humble")

    def run(model="LDS-01"):
        return subprocess.run(["bash", str(copy)], env=dict(env, LDS_MODEL=model),
                              capture_output=True, text=True)
    assert run().stdout.strip() == "/opt/ros/humble"
    overlay = tmp_path / ".tb3-lds01"
    overlay.mkdir()
    assert run().returncode != 0
    marker = overlay / "share/ament_index/resource_index/packages/hls_lfcd_lds_driver"
    marker.parent.mkdir(parents=True)
    marker.touch()
    binary = overlay / "lib/hls_lfcd_lds_driver/hlds_laser_publisher"
    binary.parent.mkdir(parents=True)
    binary.touch(mode=0o755)
    device = overlay / "device"
    device.write_text("/dev/ttyACM0\n")
    assert run().returncode != 0
    path = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_example-if00-port0"
    device.write_text(path + "\n")
    assert run().stdout.strip() == f"{overlay}:/opt/ros/humble {path}"
    assert run("LDS-02").stdout.strip() == "/opt/ros/humble"


@pytest.mark.parametrize('tunnel,forward,off_interval', [('1', '10.0', '100000us'), ('0', '15.0', '66666us')])
@pytest.mark.parametrize('args,enabled', [('', True), ('--no-onboard-yolo', False), ('--baseline', False)])
def test_local_box_inference_has_own_camera_rate_and_opt_out(tmp_path, args, enabled, tunnel, forward, off_interval):
    model = tmp_path / 'local.onnx'
    model.write_bytes(b'only a path for the stand-in')
    with _running(tmp_path, TEST_LAUNCH_ARGS=args, ROS_TAILSCALE=tunnel, TB3_LOW_BOX_MODEL=str(model)) as (_, _, folder):
        assert _nodes_run(folder)
        launch = (folder / 'disaster.args').read_text().splitlines()
        assert (f'low_box_model:={model}' in launch) == enabled
        assert (f'camera_forward_hz:={forward}' in launch) == enabled
        log = (folder / 'start_all.log').read_text(encoding='utf-8')
        assert ('50000us' if enabled else off_interval) in log
        pin = folder / 'cpu-pins'
        assert pin.exists() == enabled
        if enabled:
            assert pin.read_text().startswith('-c 0 ros2 run camera_ros camera_node ')
