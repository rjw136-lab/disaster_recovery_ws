"""Onboard YOLO26n stage 3, task 5: the ROS node end to end with a fake detector (#56).

A harness node publishes heartbeats (20 Hz) and blank JPEG frames (15 Hz) on test topics and records the node's
output and status. The fake detector always returns one low obstacle whose bottom edge is at row 277.1: with the
lens 0.14 m high, level and 0.04 m ahead of the base, that is 2.04 m ahead. Timings are shortened (timeout 0.5 s,
failback after 0.4 s with gaps under 0.3 s, 10 Hz processing).
"""
import array
import json
import os
import sys
import time
from typing import Any, Dict, List

import cv2
import numpy as np
import pytest
import yaml

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

rclpy = pytest.importorskip('rclpy')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import Header, String  # noqa: E402

from disaster_recovery.onboard_yolo_ncnn_node import PARAM_DEFAULTS, OnboardYoloNode  # noqa: E402

_BASE = {
    'image_topic': '/img_test', 'heartbeat_topic': '/hb_test', 'output_topic': '/out_test',
    'status_topic': '/status_test', 'heartbeat_timeout_s': 0.5, 'failback_stable_s': 0.4,
    'failback_max_gap_s': 0.3, 'rate_hz': 10.0, 'camera_height_m': 0.14, 'rotation_angle': 0,
}
_RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)


class FakeDetector:
    names = {0: 'low_obstacle', 1: 'person'}
    imgsz = 416

    def warmup(self):
        return None

    def detect(self, bgr, conf_thres, iou_thres, max_det):
        return np.array([[300.0, 250.0, 340.0, 277.1, 0.9, 0.0]], np.float32)


class Harness(Node):
    def __init__(self):
        super().__init__('onboard_yolo_test_harness')
        self.hb_on = True
        self.out: List[str] = []
        self.status: List[Dict[str, Any]] = []
        self._hb = self.create_publisher(Header, '/hb_test', _RELIABLE)
        self._img = self.create_publisher(CompressedImage, '/img_test', 10)
        self.create_subscription(String, '/out_test', lambda m: self.out.append(m.data), _RELIABLE)
        self.create_subscription(String, '/status_test', lambda m: self.status.append(json.loads(m.data)), 10)
        ok, jpg = cv2.imencode('.jpg', np.zeros((480, 640, 3), np.uint8))
        assert ok
        self._jpg = array.array('B', jpg.tobytes())
        self.create_timer(0.05, self._beat)
        self.create_timer(1.0 / 15.0, self._frame)

    def _beat(self):
        if self.hb_on:
            self._hb.publish(Header())

    def _frame(self):
        msg = CompressedImage()
        msg.format = 'jpeg'
        msg.data = self._jpg
        self._img.publish(msg)


@pytest.fixture
def ros(tmp_path):
    rclpy.init()
    temp = tmp_path / 'temp'
    temp.write_text('50000')
    made = []

    def make(factory=lambda model_dir, threads: FakeDetector(), **over):
        params = dict(_BASE, thermal_zone_path=str(temp))
        params.update(over)
        node = OnboardYoloNode(detector_factory=factory, pose_provider=lambda: (0.0, 0.0, 0.0),
                               parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
        harness = Harness()
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(harness)
        made.append((ex, node, harness))

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.01)

        return node, harness, spin

    yield make
    for ex, node, harness in made:
        ex.shutdown()
        node.destroy_node()
        harness.destroy_node()
    rclpy.shutdown()


def test_params_yaml_matches_node_defaults():
    """The shipped YAML lists every parameter the node declares, with the same default (design §6.10)."""
    path = os.path.join(_PKG, 'config', 'onboard_yolo_params.yaml')
    with open(path, encoding='utf-8') as f:
        params = yaml.safe_load(f)['onboard_yolo_ncnn_node']['ros__parameters']
    assert params == PARAM_DEFAULTS
    assert params['camera_height_m'] == 0.0 and params['model_dir'] == ''


def test_disabled_without_calibration(ros):
    node, harness, spin = ros(camera_height_m=0.0)
    assert node.state == 'DISABLED' and 'calibrat' in node.disabled_reason
    spin(1.3)
    assert harness.status and harness.status[-1]['state'] == 'DISABLED'
    assert 'calibrat' in harness.status[-1]['reason']
    assert harness.out == []


def test_disabled_when_model_missing(ros, tmp_path):
    node, _, _ = ros(factory=None, model_dir='')
    assert node.state == 'DISABLED' and 'model_dir' in node.disabled_reason
    node, _, _ = ros(factory=None, model_dir=str(tmp_path / 'missing'))
    assert node.state == 'DISABLED' and 'manifest' in node.disabled_reason


def test_node_publishes_only_when_active(ros):
    node, harness, spin = ros()
    spin(1.0)
    assert node.state == 'IDLE' and harness.out == []
    harness.hb_on = False
    spin(1.5)
    assert node.state == 'ACTIVE' and len(harness.out) >= 1
    harness.hb_on = True
    spin(1.5)
    assert node.state == 'IDLE'
    n = len(harness.out)
    spin(1.0)
    assert len(harness.out) == n
    states = [s['state'] for s in harness.status]
    assert 'ACTIVE' in states and states[-1] == 'IDLE'
    last = harness.status[-1]
    for key in ('reason', 'rate_hz', 'temp_c', 'throttled', 'frames', 'latency_ms', 'tracks', 'published', 'drops',
                'heartbeat_age_s'):
        assert key in last, key
    assert last['temp_c'] == pytest.approx(50.0) and last['rate_hz'] == pytest.approx(10.0)
    assert last['frames'] >= 3 and last['published'] == n
    assert set(last['drops']) == {'stale_frame', 'tf', 'decode', 'horizon', 'range', 'error'}


def test_first_message_after_three_hits_matches_controller_cache(ros):
    """The first message carries one 3-hit low obstacle at 2.04 m, and the controller's cache reads it as ch1."""
    node, harness, spin = ros()
    spin(0.6)
    harness.hb_on = False
    end = time.monotonic() + 3.0
    while not harness.out and time.monotonic() < end:
        spin(0.05)
    assert harness.out, 'no output within 3 s of the heartbeat stopping'
    doc = json.loads(harness.out[0])
    assert doc['frame_id'] == 'odom'
    (obj,) = doc['objects']
    assert obj['marker_id'] >= 90000 and obj['channel'] == 1 and obj['hits'] >= 3
    assert obj['x'] == pytest.approx(2.04, abs=0.02) and obj['y'] == pytest.approx(0.0, abs=0.02)

    from disaster_recovery.recovery_controller import SemanticObjectCache
    cache = SemanticObjectCache()
    cache.update_from_json(harness.out[0], corr_se2=(0.0, 0.0, 0.0))
    ch1, ch2 = cache.get_channel_tuples()
    assert len(ch1) == 1 and ch2 == []
    x, y, r = ch1[0]
    assert x == pytest.approx(2.04, abs=0.02) and y == pytest.approx(0.0, abs=0.02) and r == pytest.approx(0.22)


def test_frames_are_turned_upright_before_detection(ros):
    """The camera is mounted sideways (#18): with the default rotation_angle 270 the detector gets the Host's view."""
    assert PARAM_DEFAULTS['rotation_angle'] == 270

    class Recording(FakeDetector):
        shapes: List[Any] = []

        def detect(self, bgr, conf_thres, iou_thres, max_det):
            self.shapes.append(bgr.shape)
            return super().detect(bgr, conf_thres, iou_thres, max_det)

    det = Recording()
    node, harness, spin = ros(factory=lambda model_dir, threads: det, rotation_angle=270)
    spin(0.6)
    harness.hb_on = False
    spin(1.2)
    assert node.state == 'ACTIVE' and det.shapes and set(det.shapes) == {(640, 480, 3)}


def test_bad_rotation_disables(ros):
    node, _, _ = ros(rotation_angle=45)
    assert node.state == 'DISABLED' and 'rotation_angle' in node.disabled_reason
