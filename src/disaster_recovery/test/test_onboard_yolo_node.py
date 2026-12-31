"""Onboard YOLO26n stage 3, task 5: the ROS node end to end with a fake detector (#56).

A harness node publishes heartbeats (20 Hz) and blank JPEG frames (15 Hz) on test topics and records the node's
output and status. The fake detector always returns one low obstacle whose bottom edge is at row 277.1: with the
lens 0.14 m high, level and 0.04 m ahead of the base, that is 2.04 m ahead. Timings are shortened (timeout 0.5 s,
failback after 0.4 s with gaps under 0.3 s, 10 Hz processing).
"""
import array
import json
import math
import os
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional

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
    def __init__(self, image: Optional[np.ndarray] = None):
        super().__init__('onboard_yolo_test_harness')
        self.hb_on = True
        self.img_on = True
        self.stamp_offset_s: Optional[float] = None
        self.out: List[str] = []
        self.status: List[Dict[str, Any]] = []
        self._hb = self.create_publisher(Header, '/hb_test', _RELIABLE)
        self._img = self.create_publisher(CompressedImage, '/img_test', 10)
        self.create_subscription(String, '/out_test', lambda m: self.out.append(m.data), _RELIABLE)
        self.create_subscription(String, '/status_test', lambda m: self.status.append(json.loads(m.data)), 10)
        img = np.zeros((480, 640, 3), np.uint8) if image is None else image
        ok, jpg = cv2.imencode('.jpg', img)
        assert ok
        self._jpg = array.array('B', jpg.tobytes())
        self.create_timer(0.05, self._beat)
        self.create_timer(1.0 / 15.0, self._frame)

    def _beat(self):
        if self.hb_on:
            self._hb.publish(Header())

    def _frame(self):
        if not self.img_on:
            return
        msg = CompressedImage()
        msg.format = 'jpeg'
        if self.stamp_offset_s is not None:
            now_ns = self.get_clock().now().nanoseconds + int(self.stamp_offset_s * 1e9)
            msg.header.stamp.sec = int(max(0, now_ns) // 1_000_000_000)
            msg.header.stamp.nanosec = int(max(0, now_ns) % 1_000_000_000)
        msg.data = self._jpg
        self._img.publish(msg)


@pytest.fixture
def ros(tmp_path):
    rclpy.init()
    temp = tmp_path / 'temp'
    temp.write_text('50000')
    made = []

    def make(factory=lambda model_dir, threads: FakeDetector(), pose_provider=None, image=None, **over):
        params = dict(_BASE, thermal_zone_path=str(temp))
        params.update(over)
        pose_fn = (lambda: (0.0, 0.0, 0.0)) if pose_provider is None else pose_provider
        node = OnboardYoloNode(detector_factory=factory, pose_provider=pose_fn,
                               parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
        harness = Harness(image=image)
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


def test_params_yaml_matches_node_defaults(tmp_path):
    """Shipped YAML declares every node parameter with the current camera calibration; code default stays 0.0."""
    path = os.path.join(_PKG, 'config', 'onboard_yolo_params.yaml')
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f)
    params = doc['onboard_yolo_ncnn_node']['ros__parameters']
    assert set(params) == set(PARAM_DEFAULTS)
    calibrated = {
        'camera_height_m', 'camera_pitch_deg', 'camera_yaw_deg', 'camera_roll_deg',
        'camera_offset_x_m', 'camera_offset_y_m', 'conf_thres', 'fx', 'fy',
    }
    assert (params['fx'], params['fy']) == (507.0, 507.0)
    for key in set(PARAM_DEFAULTS) - calibrated:
        assert params[key] == PARAM_DEFAULTS[key], key
    assert params['camera_height_m'] > 0.0 and params['model_dir'] == ''
    assert PARAM_DEFAULTS['camera_height_m'] == 0.0 and PARAM_DEFAULTS['model_dir'] == ''

    # An explicit uncalibrated YAML (camera_height_m=0.0) must keep the node DISABLED.
    doc['onboard_yolo_ncnn_node']['ros__parameters']['camera_height_m'] = 0.0
    uncal_yaml = tmp_path / 'uncalibrated.yaml'
    uncal_yaml.write_text(yaml.safe_dump(doc))
    rclpy.init(args=['--ros-args', '--params-file', str(uncal_yaml)])
    node = None
    try:
        node = OnboardYoloNode(detector_factory=lambda model_dir, threads: FakeDetector(),
                               pose_provider=lambda: (0.0, 0.0, 0.0))
        assert node.state == 'DISABLED' and 'calibrat' in node.disabled_reason
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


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
    """The camera is mounted sideways (#18): 270 deg CCW turns top-left into bottom-left and projects to 2.04 m."""
    assert PARAM_DEFAULTS['rotation_angle'] == 270
    raw = np.zeros((480, 640, 3), np.uint8)
    raw[5:25, 10:30] = 255  # raw (u=20, v=15) -> 270 CCW (ur=15, vr=619); 90 CW would land at (464, 20)

    class UprightCheck(FakeDetector):
        def __init__(self):
            self.shapes: List[Any] = []
            self.ccw_hits = 0

        def detect(self, bgr, conf_thres, iou_thres, max_det):
            self.shapes.append(bgr.shape)
            if bgr.shape == (640, 480, 3) and int(bgr[619, 15, 0]) > 200 and int(bgr[20, 464, 0]) < 50:
                self.ccw_hits += 1
            # In upright 480x640 (cx=240, cy=319, fy=530): y2 = 319 + 530*0.07 = 356.1 -> x = 2.04 m, y = 0.
            return np.array([[220.0, 330.0, 260.0, 356.1, 0.9, 0.0]], np.float32)

    det = UprightCheck()
    node, harness, spin = ros(factory=lambda model_dir, threads: det, image=raw, rotation_angle=270)
    spin(0.6)
    harness.hb_on = False
    end = time.monotonic() + 3.0
    while not harness.out and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'ACTIVE' and det.shapes and set(det.shapes) == {(640, 480, 3)}
    assert det.ccw_hits == len(det.shapes)
    assert harness.out, '270 deg upright box did not publish'
    (obj,) = json.loads(harness.out[0])['objects']
    assert obj['x'] == pytest.approx(2.04, abs=0.02) and obj['y'] == pytest.approx(0.0, abs=0.02)


def test_bad_rotation_disables(ros):
    node, _, _ = ros(rotation_angle=45)
    assert node.state == 'DISABLED' and 'rotation_angle' in node.disabled_reason


def test_blas_thread_env_set_before_numpy_and_cv2_import():
    """Importing the node module sets OPENBLAS_NUM_THREADS and MKL_NUM_THREADS before numpy/cv2 initialise BLAS."""
    pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    env = {k: v for k, v in os.environ.items() if k not in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS')}
    code = (
        f"import os, sys; sys.path.insert(0, {pkg_dir!r})\n"
        "seen = {}\n"
        "class Hook:\n"
        "    def find_spec(self, name, path, target=None):\n"
        "        if name in ('numpy', 'cv2') and name not in seen:\n"
        "            seen[name] = (os.environ.get('OPENBLAS_NUM_THREADS'), os.environ.get('MKL_NUM_THREADS'))\n"
        "        return None\n"
        "sys.meta_path.insert(0, Hook())\n"
        "import disaster_recovery.onboard_yolo_ncnn_node\n"
        "assert seen.get('numpy') == ('1', '1'), seen\n"
        "assert seen.get('cv2') == ('1', '1'), seen\n"
    )
    res = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr


def test_slow_inference_does_not_block_heartbeat_failback(ros):
    """Blocked inference in the worker must not starve /heartbeat callbacks or publish after returning to IDLE."""
    in_detect = threading.Event()
    release_detect = threading.Event()

    class BlockedDetector(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            in_detect.set()
            release_detect.wait(timeout=5.0)
            return super().detect(bgr, conf_thres, iou_thres, max_det)

    node, harness, spin = ros(factory=lambda model_dir, threads: BlockedDetector(), min_publish_hits=1)
    try:
        spin(0.5)
        harness.hb_on = False
        end = time.monotonic() + 3.0
        while not in_detect.is_set() and time.monotonic() < end:
            spin(0.05)
        assert in_detect.is_set(), 'worker never entered detect()'
        harness.hb_on = True
        end = time.monotonic() + 2.5
        while node.state != 'IDLE' and time.monotonic() < end:
            spin(0.05)
        assert node.state == 'IDLE', 'blocked inference prevented heartbeat failback'
        release_detect.set()
        spin(0.3)
        assert harness.out == [], 'in-flight inference published after returning to IDLE'
    finally:
        release_detect.set()


def test_failback_suppresses_dual_publish_while_heartbeat_fresh(ros):
    """During the failback hysteresis window, keep tracking ACTIVE but stop publishing while heartbeats are fresh."""
    node, harness, spin = ros(failback_stable_s=1.2, failback_max_gap_s=0.3)
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 3.0
    while not harness.out and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'ACTIVE' and harness.out
    harness.hb_on = True
    spin(0.25)
    assert node.state == 'ACTIVE'
    n_after_hb = len(harness.out)
    spin(0.6)
    assert node.state == 'ACTIVE' and len(harness.out) == n_after_hb
    spin(0.8)
    assert node.state == 'IDLE'


def test_idle_unsubscribes_image_and_enter_active_has_no_bogus_stale_frame(ros):
    node, harness, spin = ros()
    spin(0.4)
    assert node.state == 'IDLE' and node._image_sub is None
    harness.hb_on = False
    end = time.monotonic() + 3.0
    while node._frames < 3 and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'ACTIVE' and node._image_sub is not None
    assert node._drops['stale_frame'] == 0
    harness.hb_on = True
    end = time.monotonic() + 2.0
    while node.state != 'IDLE' and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'IDLE' and node._image_sub is None


def test_ten_consecutive_errors_disables_node(ros):
    class FailingDetector(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            raise RuntimeError('inference boom')

    node, harness, spin = ros(factory=lambda model_dir, threads: FailingDetector(),
                              max_consecutive_errors=10, rate_hz=20.0)
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 4.0
    while node.state != 'DISABLED' and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'DISABLED'
    assert '10 consecutive' in node.disabled_reason
    assert node._drops['error'] == 10 and node._image_sub is None and harness.out == []


def test_drops_missing_tf(ros):
    node, harness, spin = ros(pose_provider=lambda: None)
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 2.0
    while node._drops['tf'] < 1 and time.monotonic() < end:
        spin(0.05)
    assert node._drops['tf'] >= 1 and harness.out == []


def test_drops_empty_and_corrupt_jpeg(ros):
    node, harness, spin = ros()
    harness._jpg = array.array('B', b'')
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 2.0
    while node._drops['decode'] < 1 and time.monotonic() < end:
        spin(0.05)
    harness._jpg = array.array('B', b'not-a-jpeg')
    end = time.monotonic() + 2.0
    while node._drops['decode'] < 2 and time.monotonic() < end:
        spin(0.05)
    assert node._drops['decode'] >= 2 and node._drops['error'] == 0 and node.state == 'ACTIVE'


def test_drops_stale_header_stamp(ros):
    node, harness, spin = ros(max_frame_age_s=0.5)
    harness.stamp_offset_s = -2.0
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 2.5
    while node._drops['stale_frame'] < 3 and time.monotonic() < end:
        spin(0.05)
    assert node._drops['stale_frame'] >= 3 and node._frames == 0


def test_early_drops_do_not_reset_consecutive_errors(ros):
    class FailingDetector(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            raise RuntimeError('inference boom')

    calls = 0

    def intermittent_pose():
        nonlocal calls
        calls += 1
        return None if calls % 2 == 0 else (0.0, 0.0, 0.0)

    node, harness, spin = ros(factory=lambda model_dir, threads: FailingDetector(),
                              pose_provider=intermittent_pose, max_consecutive_errors=4, rate_hz=20.0)
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 4.0
    while node.state != 'DISABLED' and time.monotonic() < end:
        spin(0.05)
    assert node.state == 'DISABLED'
    assert node._drops['tf'] >= 2 and node._drops['error'] == 4


def test_thermal_backoff_and_recovery_in_node(ros, tmp_path):
    temp = tmp_path / 'thermal_test'
    temp.write_text('78000\n')
    node, _, spin = ros(thermal_zone_path=str(temp), rate_hz=2.5, backoff_rate_hz=1.5)
    spin(0.3)
    assert node._rate_hz == pytest.approx(1.5)
    temp.write_text('68000\n')
    spin(1.2)
    assert node._rate_hz == pytest.approx(2.5)


def test_contract_ch2_person_and_nonzero_corr_se2(ros):
    class PersonDetector(FakeDetector):
        def detect(self, bgr, conf_thres, iou_thres, max_det):
            return np.array([[300.0, 200.0, 340.0, 277.1, 0.85, 1.0]], np.float32)

    node, harness, spin = ros(factory=lambda model_dir, threads: PersonDetector())
    spin(0.4)
    harness.hb_on = False
    end = time.monotonic() + 3.0
    while not harness.out and time.monotonic() < end:
        spin(0.05)
    assert harness.out
    (obj,) = json.loads(harness.out[0])['objects']
    assert obj['class_id'] == 1 and obj['class_name'] == 'person' and obj['channel'] == 2
    assert obj['radius'] == pytest.approx(0.55)

    from disaster_recovery.recovery_controller import SemanticObjectCache
    cache = SemanticObjectCache()
    cache.update_from_json(harness.out[0], corr_se2=(1.0, -0.5, math.pi / 2.0))
    ch1, ch2 = cache.get_channel_tuples()
    assert ch1 == [] and len(ch2) == 1
    x, y, r = ch2[0]
    assert x == pytest.approx(1.0, abs=0.02) and y == pytest.approx(-0.5 + 2.04, abs=0.02)
    assert r == pytest.approx(0.55)


def test_node_reads_camera_roll_deg_from_yaml(tmp_path):
    """OnboardYoloNode must read camera_roll_deg from a ROS params YAML and reflect it in GroundProjector."""
    from disaster_recovery.onboard_yolo_geometry import CameraExtrinsics, GroundGuards, GroundProjector
    from disaster_recovery.semantic_mapper_core import CameraIntrinsics

    yaml_src = os.path.join(_PKG, 'config', 'onboard_yolo_params.yaml')
    with open(yaml_src, encoding='utf-8') as f:
        doc = yaml.safe_load(f)
    p = doc['onboard_yolo_ncnn_node']['ros__parameters']
    assert 'camera_roll_deg' in p
    p['camera_height_m'] = 0.14
    p['camera_pitch_deg'] = 4.0
    p['camera_yaw_deg'] = 0.0
    p['camera_roll_deg'] = -2.0
    p['rotation_angle'] = 0
    params_path = tmp_path / 'roll_params.yaml'
    params_path.write_text(yaml.safe_dump(doc))

    rclpy.init(args=['--ros-args', '--params-file', str(params_path)])
    node = None
    try:
        node = OnboardYoloNode(detector_factory=lambda model_dir, threads: FakeDetector(),
                               pose_provider=lambda: (0.0, 0.0, 0.0))
        assert node.state == 'IDLE'
        assert node._projector.extrinsics.roll_deg == pytest.approx(-2.0)
        k = CameraIntrinsics(fx=p['fx'], fy=p['fy'], cx=320.0, cy=240.0, width=640, height=480)
        ext = CameraExtrinsics(height_m=0.14, pitch_deg=4.0, yaw_deg=0.0, roll_deg=-2.0,
                               offset_x_m=float(p['camera_offset_x_m']), offset_y_m=float(p['camera_offset_y_m']))
        expected, _ = GroundProjector(k, [0.0] * 5, ext, GroundGuards()).project_pixel(480.0, 300.0, 640, 480)
        got, reason = node._projector.project_pixel(480.0, 300.0, 640, 480)
        assert reason == '' and expected is not None and got is not None
        assert got.x == pytest.approx(expected.x, abs=1e-6)
        assert got.y == pytest.approx(expected.y, abs=1e-6)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_result_arriving_after_drain_blocks_next_dispatch(ros, monkeypatch):
    """A worker finishing between drain and dispatch still owns the result slot."""
    node, _, _ = ros(force_active=True)
    node._tick()
    node._next_due = 0
    node._worker_busy = True
    dispatched = []
    result = object()

    def finish_after_drain(now):
        with node._worker_lock:
            node._pending_result = result
            node._worker_busy = False

    monkeypatch.setattr(node, '_consume_result', finish_after_drain)
    monkeypatch.setattr(node, '_dispatch_frame', dispatched.append)
    node._tick()
    assert not dispatched
    assert node._pending_result is result


def test_deadline_dispatch_works_with_periodic_poll_cancelled(ros, monkeypatch):
    node, _, spin = ros(force_active=True, deadline_dispatch=True, rate_hz=5.0)
    periodic, = (t for t in node.timers if t.callback == node._tick)
    spin(0.6)
    assert node._frames >= 1
    periodic.cancel()
    original = node._dispatch_frame
    starts = []

    def record(now):
        original(now)
        if node._last_start is not None and (not starts or node._last_start != starts[-1]):
            starts.append(node._last_start)

    monkeypatch.setattr(node, '_dispatch_frame', record)
    spin(1.1)
    assert len(starts) >= 3
    assert all(b - a >= 0.19999 for a, b in zip(starts, starts[1:]))


def test_deadline_dispatch_respects_new_thermal_limit(ros, monkeypatch):
    node, _, _ = ros(force_active=True, deadline_dispatch=True, rate_hz=2.5, backoff_rate_hz=1.5)
    node._tick()
    node._last_tick = 10.0
    node._last_start = 10.0
    node._next_due = 10.4
    node._last_thermal = 9.0
    with open(node._p['thermal_zone_path'], 'w') as temp:
        temp.write('80000')
    monkeypatch.setattr(node, '_now', lambda: 10.41)
    dispatched = []
    monkeypatch.setattr(node, '_dispatch_frame', dispatched.append)
    node._tick()
    assert node._rate_hz == 1.5
    assert not dispatched
    assert not node._deadline_timer.is_canceled()
    node._enter_idle()
    assert node._deadline_timer.is_canceled()


def test_deadline_starts_after_pose_and_rechecks_freshness(ros, monkeypatch):
    node, _, _ = ros(force_active=True, deadline_dispatch=True, rate_hz=2.5, max_frame_age_s=0.5)
    node._tick()
    monkeypatch.setattr(node._job_event, 'set', lambda: None)
    monkeypatch.setattr(node, '_now', lambda: 10.15)
    node._latest = (CompressedImage(data=[1]), 10.0)
    node._dispatch_frame(10.0)
    assert node._pending_job.start_s == 10.15
    node._pending_job = None
    node._worker_busy = False
    node._latest = (CompressedImage(data=[1]), 9.6)
    node._dispatch_frame(10.0)
    assert node._pending_job is None
    assert node._drops['stale_frame'] == 1


def test_deadline_clock_reversal_discards_previous_epoch(ros, monkeypatch):
    node, _, _ = ros(force_active=True, deadline_dispatch=True, rate_hz=2.5)
    node._tick()
    epoch = node._active_epoch
    node._last_start, node._next_due = 10.0, 10.4
    monkeypatch.setattr(node, '_now', lambda: 5.0)
    node._tick()
    assert node._active_epoch == epoch + 1
    assert node._next_due == pytest.approx(5.4)
    assert node._last_start is None


def test_deadline_decode_retry_keeps_short_delay(ros, monkeypatch):
    from disaster_recovery.onboard_yolo_ncnn_node import _FrameResult
    node, _, _ = ros(force_active=True, deadline_dispatch=True, rate_hz=2.5)
    node._tick()
    node._last_tick = 10.0
    node._last_start = 10.0
    node._pending_result = _FrameResult(node._active_epoch, 9.99, 10.0, [], True, 0, 0, None, None)
    monkeypatch.setattr(node, '_now', lambda: 10.01)
    node._tick()
    assert node._next_due == pytest.approx(10.11)


def test_deadline_clock_reversal_before_first_job(ros, monkeypatch):
    node, _, _ = ros(force_active=True, deadline_dispatch=True, rate_hz=2.5)
    monkeypatch.setattr(node, '_now', lambda: 10.0)
    node._tick()
    epoch = node._active_epoch
    assert node._last_start is None
    monkeypatch.setattr(node, '_now', lambda: 5.0)
    node._tick()
    assert node._active_epoch == epoch + 1
    assert node._next_due == pytest.approx(5.4)
