"""The blackbox keeps the camera's own JPEG images (#122) and every LiDAR scan with all its beams (#128)."""

import csv
import importlib.util
import math
from pathlib import Path
from typing import Any, Iterator, List

import cv2
import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Bool

from disaster_recovery import blackbox_recorder
from disaster_recovery.blackbox_recorder import BlackboxRecorderNode
from disaster_recovery.blackbox_scans import read_scans

TOOLS = Path(__file__).resolve().parents[3] / "scripts" / "host"


@pytest.fixture
def node(tmp_path: Path) -> Iterator[BlackboxRecorderNode]:
    rclpy.init(args=["test", "--ros-args", "-p", f"log_base_dir:={tmp_path}"])
    recorder = BlackboxRecorderNode()
    yield recorder
    recorder.destroy_node()
    rclpy.shutdown()


def _images(count: int) -> List[CompressedImage]:
    """Grey images, each 20 levels brighter than the one before."""
    out = []
    for i in range(count):
        ok, jpeg = cv2.imencode(".jpg", np.full((480, 640, 3), 20 * (i + 1), np.uint8))
        assert ok
        out.append(CompressedImage(format="jpeg", data=jpeg.tobytes()))
    return out


def _session(folder: Path) -> Path:
    sessions = list(folder.glob("session_*"))
    assert len(sessions) == 1
    return sessions[0]


def _rows(session: Path) -> List[Any]:
    with open(session / "incident_telemetry.csv", newline="") as f:
        return list(csv.DictReader(f))


def _tool(name: str) -> Any:
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    assert spec is not None and spec.loader is not None
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    return tool


def _odom(t: float, x: float, y: float, yaw: float) -> Odometry:
    m = Odometry()
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t % 1) * 1e9))
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def _scan(t: float, ranges: List[float]) -> LaserScan:
    m = LaserScan()
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t % 1) * 1e9))
    m.angle_min, m.angle_increment, m.range_min, m.range_max = 0.0, 2 * math.pi / len(ranges), 0.12, 3.5
    m.ranges = ranges
    return m


def test_every_beam_is_on_disk_even_without_a_clean_stop(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    ranges = [0.5 + 0.007 * k for k in range(360)]
    ranges[3:8] = [0.0, math.inf, math.nan, 7.25, -1.0]     # none, none in Gazebo, broken, beyond 3.5 m, broken
    node.cb_scan(_scan(9.0, ranges))                        # before the trigger: not recorded
    node.cb_trigger(Bool(data=True))
    node.cb_odom(_odom(10.05, 1.0, -2.0, 0.5))
    node.cb_scan(_scan(10.0, ranges))
    node.cb_scan(_scan(10.2, ranges[:200]))                 # some LiDARs do not always send the same number of beams
    path = _session(tmp_path) / "incident_scans.bin"        # nothing was closed: a sudden power loss
    first, second = read_scans(path)
    assert (first.stamp, second.stamp) == (10.0, pytest.approx(10.2))
    assert first.odom_stamp == pytest.approx(10.05) and first.odom == pytest.approx((1.0, -2.0, 0.5), abs=1e-6)
    want = np.array(ranges)
    want[[3, 5, 7]] = 0.0
    assert first.ranges == pytest.approx(want, abs=0.0006) and len(second.ranges) == 200
    assert first.angles[90] == pytest.approx(math.pi / 2)
    assert (first.range_min, first.range_max) == pytest.approx((0.12, 3.5))
    assert path.stat().st_size < 2 * 1000                   # 14 MB in one hour at 5 scans per second


def test_a_scan_cut_off_by_the_power_loss_costs_only_itself(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    node.cb_trigger(Bool(data=True))
    for k in range(3):
        node.cb_scan(_scan(10.0 + k, [1.0] * 360))
    path = _session(tmp_path) / "incident_scans.bin"
    whole = path.read_bytes()
    for tail in (whole[:-100], whole[:-700], whole[:len(whole) // 3 * 2] + bytes(5000)):    # zeros: what ext4 may leave
        path.write_bytes(tail)
        assert [s.stamp for s in read_scans(path)] == [10.0, 11.0]


def test_the_scans_go_on_without_a_camera_and_when_the_card_is_nearly_full(
        node: BlackboxRecorderNode, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(blackbox_recorder, "free_bytes", lambda _path: blackbox_recorder.MIN_FREE_BYTES - 1)
    node.cb_trigger(Bool(data=True))
    node.cb_scan(_scan(10.0, [1.0] * 360))
    node.cb_image(_images(1)[0])
    node.cb_scan(_scan(10.2, [1.0] * 360))
    node.cb_trigger(Bool(data=False))
    node.cb_scan(_scan(10.4, [1.0] * 360))
    session = _session(tmp_path)
    assert len(list(read_scans(session / "incident_scans.bin"))) == 2


def test_the_pc_tool_draws_the_room_the_robot_drove_through(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    """A room of 4 m x 3 m; the robot drives 1 m along x and turns. Its odometry is 40 ms newer than the scan."""
    def ranges(x: float, y: float, yaw: float) -> List[float]:
        a = yaw + np.arange(360) * 2 * math.pi / 360
        with np.errstate(divide="ignore"):
            to_x = np.where(np.cos(a) > 0, (2 - x) / np.cos(a), (-2 - x) / np.cos(a))
            to_y = np.where(np.sin(a) > 0, (1.5 - y) / np.sin(a), (-1.5 - y) / np.sin(a))
        r = np.minimum(np.abs(to_x), np.abs(to_y))
        return np.where(r < 3.5, r, 0.0).tolist()

    def pose(t: float) -> Any:
        return 0.2 * t - 0.5, 0.0, 0.6 * t

    tool = _tool("blackbox_scans_to_map")
    ahead, left, turned = tool.LIDAR_X_M, tool.LIDAR_Y_M, tool.LIDAR_YAW     # where the LiDAR sits on the robot
    node.cb_trigger(Bool(data=True))
    for k in range(26):
        t = 0.2 * k
        x, y, yaw = pose(t + 0.04)
        node.cb_odom(_odom(100 + t + 0.04, x, y, yaw))
        x, y, yaw = pose(t)
        c, s = math.cos(yaw), math.sin(yaw)
        node.cb_scan(_scan(100 + t, ranges(x + ahead * c - left * s, y + ahead * s + left * c, yaw + turned)))
    scans = list(read_scans(_session(tmp_path) / "incident_scans.bin"))
    points = tool.points_in_odom(scans)[len(scans[0].ranges):]      # nothing tells where the robot was before the first
    off = np.minimum(np.abs(np.abs(points[:, 0]) - 2), np.abs(np.abs(points[:, 1]) - 1.5))
    assert len(points) > 8000 and np.percentile(off, 99) < 0.01
    picture = cv2.imread(str(tool.convert(_session(tmp_path))))
    assert picture is not None and picture.shape[1] > picture.shape[0] > 300


def test_images_are_on_disk_unchanged_even_without_a_clean_stop(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    images = _images(4)
    node.cb_image(images[0])                        # before the trigger: not recorded
    node.cb_trigger(Bool(data=True))
    for image in images[1:]:
        node.cb_image(image)
    session = _session(tmp_path)                    # nothing was closed: what a sudden power loss leaves behind
    assert (session / "incident_video.mjpeg").read_bytes() == b"".join(bytes(m.data) for m in images[1:])
    assert len(_rows(session)) == 3
    video = cv2.VideoCapture(str(session / "incident_video.mjpeg"))
    seen = [round(float(video.read()[1].mean()) / 20) for _ in range(3)]
    assert seen == [2, 3, 4] and not video.read()[0]


def test_stop_and_a_second_trigger_are_clean(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    node.cb_trigger(Bool(data=True))
    node.cb_image(_images(1)[0])
    node.cb_trigger(Bool(data=False))
    node.cb_image(_images(1)[0])
    assert len(_rows(_session(tmp_path))) == 1
    node.cb_trigger(Bool(data=True))
    assert node.is_recording


def test_a_nearly_full_card_ends_the_video_but_not_the_telemetry(
        node: BlackboxRecorderNode, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(blackbox_recorder, "free_bytes", lambda _path: blackbox_recorder.MIN_FREE_BYTES - 1)
    node.cb_trigger(Bool(data=True))
    for image in _images(3):
        node.cb_image(image)
    session = _session(tmp_path)
    assert (session / "incident_video.mjpeg").stat().st_size == 0
    assert len(_rows(session)) == 3


def test_the_pc_tool_makes_an_mp4_that_plays_at_the_real_speed(node: BlackboxRecorderNode, tmp_path: Path) -> None:
    node.cb_trigger(Bool(data=True))
    for image in _images(5):
        node.cb_image(image)
    session = _session(tmp_path)
    rows = _rows(session)
    with open(session / "incident_telemetry.csv", "w", newline="") as f:      # as if taken at 10 images per second
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows({**row, "epoch_sec": f"{1.8e9 + 0.1 * i:.4f}"} for i, row in enumerate(rows))
    video = cv2.VideoCapture(str(_tool("blackbox_to_mp4").convert(session)))
    assert video.get(cv2.CAP_PROP_FPS) == pytest.approx(10.0, abs=0.01)
    frames = []
    while True:
        ok, frame = video.read()
        if not ok:
            break
        frames.append(frame)
    assert len(frames) == 5
    assert frames[0][10:40, 20:300].max() > 150, "the time is not written into the picture"
