"""The blackbox keeps the camera's own JPEG images instead of compressing the raw ones again (#122)."""

import csv
import importlib.util
from pathlib import Path
from typing import Any, Iterator, List

import cv2
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

from disaster_recovery import blackbox_recorder
from disaster_recovery.blackbox_recorder import BlackboxRecorderNode

TO_MP4 = Path(__file__).resolve().parents[3] / "scripts" / "host" / "blackbox_to_mp4.py"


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
    spec = importlib.util.spec_from_file_location("blackbox_to_mp4", TO_MP4)
    assert spec is not None and spec.loader is not None
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    video = cv2.VideoCapture(str(tool.convert(session)))
    assert video.get(cv2.CAP_PROP_FPS) == pytest.approx(10.0, abs=0.01)
    frames = []
    while True:
        ok, frame = video.read()
        if not ok:
            break
        frames.append(frame)
    assert len(frames) == 5
    assert frames[0][10:40, 20:300].max() > 150, "the time is not written into the picture"
