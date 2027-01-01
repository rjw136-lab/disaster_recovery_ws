"""Local camera path with isolated ROS and a synthetic detector."""
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


@pytest.fixture
def node():
    ros = pytest.importorskip('rclpy')
    from disaster_recovery.low_box_node import LowBoxNode
    from disaster_recovery.camera_mount import load_camera_mount
    cfg = Path(__file__).resolve().parents[1] / 'config/onboard_yolo_params.yaml'
    mount = load_camera_mount(str(cfg))
    ros.init()
    class Fake:
        edges = SimpleNamespace(mount=mount)

        evidence = SimpleNamespace(uncertain=False, rechecked=False)
        near = None

        def detect_camera(self, img, stamp=None):
            assert stamp is not None
            assert img.shape == (480, 640, 3)
            return [[.4, .1, -.1, .96, False]]

    obj = LowBoxNode(detector=Fake())
    try:
        yield obj
    finally:
        obj.destroy_node()
        ros.shutdown()


def _frame(t=10., shape=(480, 640, 3), level=None):
    from sensor_msgs.msg import CompressedImage
    msg = CompressedImage()
    nanosec = round(t * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(nanosec, 10**9)
    img = np.full(shape, 95 if level is None else level, dtype=np.uint8)
    if level is None:
        img[:len(img)//2] = 60
    msg.data = cv2.imencode('.jpg', img)[1].tobytes()
    msg.format = 'jpeg'
    return msg


def test_live_without_heartbeat_and_publishes_neither_velocity_nor_heartbeat(node):
    published = []
    node.out = SimpleNamespace(publish=lambda m: published.append(json.loads(m.data)))
    node.now_sec = lambda: 10.05
    node.on_image(_frame())
    node.on_image(_frame())
    assert published == [{'stamp': 10., 'boxes': [[.4, .1, -.1, .96, False]]}]
    assert not any('cmd_vel' in p.topic_name or 'heartbeat' in p.topic_name for p in node.publishers)
    assert node.input.qos_profile.depth == 1


def test_stale_future_malformed_wrong_shape_and_slow_inference_do_not_publish(node):
    got = []
    node.out = SimpleNamespace(publish=got.append)
    node.now_sec = lambda: 10.05
    for stamp in (0., 9., 11.):
        node.on_image(_frame(stamp))
    bad = _frame(10.)
    bad.data = b'bad'
    node.on_image(bad)
    node.on_image(_frame(10.01, (640, 480, 3)))
    node.now_sec = iter([10.05, 10.40]).__next__
    node.on_image(_frame(10.02))
    assert not got


def test_blackout_and_saturation_neither_infer_nor_clear_the_path(node, monkeypatch):
    messages, reports = [], []
    node.out = SimpleNamespace(publish=lambda m: messages.append(json.loads(m.data)))
    node.status = SimpleNamespace(publish=lambda m: reports.append(json.loads(m.data)))
    node.now_sec = lambda: 10.10
    node.on_image(_frame(10., level=4))
    node.on_image(_frame(10.04, level=254))
    node.on_image(_frame(10.06, level=100))
    assert not messages
    node.on_image(_frame(10.08))
    node.report()
    assert len(messages) == 1 and reports[-1]['frames'] == 1
    assert reports[-1]['unusable'] == 3
    node.report()
    assert reports[-1]['unusable'] == 0


def test_thermal_backoff_distinct_frames_and_recovery(node, monkeypatch):
    import disaster_recovery.low_box_node as module
    monkeypatch.setattr(module, 'read_temp_c', lambda path: 78.)
    node.report()
    got = []
    node.out = SimpleNamespace(publish=got.append)
    for i in range(15):
        t = 10. + i/15.
        node.now_sec = lambda: t+.01
        node.on_image(_frame(t))
    assert 3 <= len(got) <= 6
    monkeypatch.setattr(module, 'read_temp_c', lambda path: 64.)
    node.report()
    got.clear()
    for i in range(15):
        t = 11. + i/15.
        node.on_image(_frame(t))
    assert len(got) == 15


def test_unverified_crop_never_becomes_an_empty_clear_message(node):
    node.detector.evidence.uncertain = True
    node.detector.detect_camera = lambda image, stamp: []
    published = []
    node.out = SimpleNamespace(publish=lambda m: published.append(json.loads(m.data)))
    node.now_sec = lambda: 10.05
    node.on_image(_frame())
    assert published == [{'stamp': 10., 'boxes': [], 'uncertain': True}]


def test_report_distinguishes_rechecks_and_deferred_crops_from_hits(node):
    node.detector.near = object()
    node.detector.evidence.rechecked = node.detector.evidence.uncertain = True
    node.detector.detect_camera = lambda image, stamp: []
    reports = []
    node.status = SimpleNamespace(publish=lambda m: reports.append(json.loads(m.data)))
    node.now_sec = lambda: 10.05
    node.on_image(_frame())
    node.report()
    node.report()
    assert reports[0]['near_model'] is True
    assert reports[0]['positive_frames'] == 0
    assert reports[0]['rechecked'] == reports[0]['uncertain'] == 1
    assert reports[1]['rechecked'] == reports[1]['uncertain'] == 0


def test_low_contrast_evidence_is_separate_and_never_supersedes_an_observation(node):
    hint = [.22, .1, -.1, .80, False]
    published = []
    node.out = SimpleNamespace(publish=lambda m: published.append(json.loads(m.data)))
    node.detector.floor_hint = hint
    node.now_sec = lambda: 10.02
    node.on_image(_frame(10.))
    assert 'floor_hint' not in published[0] and published[0]['boxes']
    node.detector.detect_camera = lambda *args, **kwargs: []
    node.now_sec = lambda: 10.07
    node.on_image(_frame(10.05))
    assert published[1]['boxes'] == [] and published[1]['floor_hint'] == hint
    node.detector.evidence.uncertain = True
    node.now_sec = lambda: 10.12
    node.on_image(_frame(10.10))
    assert published[2]['uncertain'] and 'floor_hint' not in published[2]
    assert node.hits == 1

def test_ambiguous_masks_cancel_the_link_without_a_brake_or_normal_box(node):
    sent = []
    node.out = SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data)))
    node.detector.detect_camera = lambda *args, **kwargs: []
    node.detector.floor_ambiguous = True
    node.now_sec = lambda: 10.03
    node.on_image(_frame(10.))
    assert sent[0]['floor_ambiguous'] is True
    assert not sent[0].get('uncertain') and not sent[0]['boxes'] and 'floor_hint' not in sent[0]
    assert node.hits == 0
