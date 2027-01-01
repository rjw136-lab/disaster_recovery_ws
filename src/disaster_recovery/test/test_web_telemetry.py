"""Unit tests for #66 Web Telemetry HUD backend, safety guards, HTML bindings, and RPi onboard YOLO launch."""
import http.client
import json
import math
import os
import re
import socket
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any, Deque, Dict, Iterator, List, Optional

import pytest

from disaster_recovery import web_telemetry_node as wtn


def held() -> Dict[str, float]:
    """A movement as the page sends it: with the time at which the key was held, and since when."""
    return {'v': 0.16, 'w': 0.0, 'at': time.monotonic(), 'since': time.monotonic()}


def _reject_nonfinite(token: str) -> None:
    raise ValueError(f'non-finite JSON constant emitted: {token}')


def test_parse_stream_gate_status_valid_and_invalid():
    raw = json.dumps({
        'state': 'BLOCKED',
        'supervisor_state': 'ACTIVE',
        'heartbeat_age_s': 4.125,
        'streams': {
            'camera': {
                'forwarded_msgs': 120,
                'forwarded_bytes': 2400000,
                'dropped_msgs': 45,
                'dropped_bytes': 900000,
            },
            'audio': {
                'forwarded_msgs': 10,
                'forwarded_bytes': 480000,
                'dropped_msgs': 4,
                'dropped_bytes': 192000,
            },
        },
    })
    parsed = wtn.parse_stream_gate_status(raw)
    assert parsed is not None
    assert parsed['state'] == 'BLOCKED'
    assert parsed['supervisor_state'] == 'ACTIVE'
    assert parsed['heartbeat_age_s'] == pytest.approx(4.125)
    assert parsed['cam_fwd_bytes'] == 2400000
    assert parsed['cam_drop_bytes'] == 900000
    assert parsed['cam_fwd_msgs'] == 120
    assert parsed['cam_drop_msgs'] == 45
    assert parsed['audio_fwd_bytes'] == 480000
    assert parsed['audio_drop_bytes'] == 192000
    assert parsed['audio_fwd_msgs'] == 10
    assert parsed['audio_drop_msgs'] == 4

    # Non-finite heartbeat_age_s and negative counts are sanitized
    noisy = '{"state":"open","supervisor_state":"idle","heartbeat_age_s":NaN,"streams":{"camera":{"dropped_bytes":-5}}}'
    parsed_noisy = wtn.parse_stream_gate_status(noisy)
    assert parsed_noisy is not None
    assert parsed_noisy['state'] == 'OPEN'
    assert parsed_noisy['supervisor_state'] == 'IDLE'
    assert parsed_noisy['heartbeat_age_s'] is None
    assert parsed_noisy['cam_drop_bytes'] == 0

    assert wtn.parse_stream_gate_status('') is None
    assert wtn.parse_stream_gate_status('not-json') is None
    assert wtn.parse_stream_gate_status('[]') is None


def test_parse_onboard_yolo_status_valid_and_invalid():
    raw = json.dumps({
        'state': 'ACTIVE',
        'reason': '',
        'rate_hz': 1.5,
        'temp_c': 76.42,
        'throttled': True,
        'frames': 18,
        'latency_ms': {
            'last': {'decode': 5.1, 'infer': 121.3, 'post': 4.2, 'total': 130.6},
            'avg': {'decode': 4.8, 'infer': 119.5, 'post': 4.0, 'total': 128.3},
        },
        'tracks': 2,
        'published': 7,
        'drops': {'horizon': 1, 'range': 0, 'decode': 0, 'error': 0, 'stale': 0},
        'heartbeat_age_s': 5.2,
    })
    parsed = wtn.parse_onboard_yolo_status(raw)
    assert parsed is not None
    assert parsed['state'] == 'ACTIVE'
    assert parsed['rate_hz'] == pytest.approx(1.5)
    assert parsed['temp_c'] == pytest.approx(76.42)
    assert parsed['throttled'] is True
    assert parsed['frames'] == 18
    assert parsed['tracks'] == 2
    assert parsed['published'] == 7
    assert parsed['total_ms_avg'] == pytest.approx(128.3)
    assert parsed['heartbeat_age_s'] == pytest.approx(5.2)

    disabled = json.dumps({
        'state': 'DISABLED',
        'reason': 'model_dir is empty',
        'rate_hz': 2.5,
        'temp_c': None,
        'throttled': False,
        'frames': 0,
        'latency_ms': {'last': {}, 'avg': {}},
        'tracks': 0,
        'published': 0,
        'heartbeat_age_s': None,
    })
    parsed_dis = wtn.parse_onboard_yolo_status(disabled)
    assert parsed_dis is not None
    assert parsed_dis['state'] == 'DISABLED'
    assert parsed_dis['reason'] == 'model_dir is empty'
    assert parsed_dis['temp_c'] is None
    assert parsed_dis['total_ms_avg'] is None

    assert wtn.parse_onboard_yolo_status('') is None
    assert wtn.parse_onboard_yolo_status('{bad') is None


def test_parse_semantic_cached_objects_and_merge_buffer():
    host_raw = json.dumps({
        'frame_id': 'odom',
        'objects': [
            {
                'marker_id': 1,
                'class_name': 'person',
                'x': 1.25,
                'y': -0.45,
                'radius': 0.55,
                'channel': 2,
                'conf': 0.88,
                'hits': 5,
                'low_confidence': False,
            },
            {
                'marker_id': 2,
                'class_name': 'low_obstacle',
                'x': float('nan'),
                'y': 0.5,
                'radius': 0.22,
                'channel': 1,
                'conf': 0.7,
            },
        ],
    })
    host_objs = wtn.parse_semantic_cached_objects(host_raw)
    assert host_objs is not None
    assert len(host_objs) == 1
    assert host_objs[0]['source'] == 'host'
    assert host_objs[0]['class_name'] == 'person'
    assert host_objs[0]['channel'] == 2

    onboard_raw = json.dumps({
        'frame_id': 'odom',
        'objects': [
            {
                'marker_id': 90001,
                'class_name': 'low_obstacle',
                'x': 2.1,
                'y': 0.3,
                'radius': 0.22,
                'channel': 1,
                'conf': 0.62,
                'hits': 3,
                'low_confidence': True,
            },
        ],
    })
    buf = wtn.SemanticTelemetryBuffer(onboard_ttl_s=6.0)
    buf.ingest(host_raw, now_s=10.0)
    buf.ingest(onboard_raw, now_s=11.0)
    merged = buf.snapshot(now_s=12.0)
    assert [o['marker_id'] for o in merged] == [1, 90001]
    assert merged[1]['source'] == 'onboard'
    assert merged[1]['low_confidence'] is True

    # Host empty update clears only Host entries while onboard tracks are still alive
    buf.ingest(json.dumps({'frame_id': 'odom', 'objects': []}), now_s=13.0)
    merged2 = buf.snapshot(now_s=13.5)
    assert [o['marker_id'] for o in merged2] == [90001]

    # Onboard entries expire cleanly after onboard_ttl_s
    assert buf.snapshot(now_s=18.0) == []


def test_parse_recovery_status_rejects_nonfinite_fields():
    parsed = wtn.parse_recovery_status(
        'STATE:BACKTRACKING_HYBRID|FAULTS:COMM_LOST|STACK:4|POSE:nan,1.0,0.0|CBF:1,3,0,0,0,0,inf,0|DYN:2|CROSS:YIELD'
    )
    assert parsed['state'] == 'BACKTRACKING_HYBRID'
    assert parsed['stack'] == 4
    assert parsed['cbf_intv'] == 3
    assert 'pose' not in parsed
    assert 'cbf_ms' not in parsed


def test_recovery_status_preserves_controller_stats_and_legacy_fields():
    raw = ('STATE:OBSTACLE_HOLD|FAULTS:HEARTBEAT_TIMEOUT (3.10s > 3.0s)|STACK:7|POSE:1.25,-0.2,0.3'
           '|CBF:128,16,2,5,9,0.0123,0.234,1.567,3|DYN:2|CROSS:YIELD')
    parsed = wtn.parse_recovery_status(raw)
    assert parsed['cbf'] == {
        'total_steps': 128, 'intervention_steps': 16, 'v_sign_reversals': 2, 'v_stall_toggles': 5,
        'reverse_steps': 9, 'max_slack_seen': 0.0123, 'mean_solve_ms': 0.234,
        'max_solve_ms': 1.567, 'mq2_escape_steps': 3,
    }
    assert (parsed['cbf_intv'], parsed['cbf_ms']) == (16, 0.234)
    assert (parsed['dyn_tracks'], parsed['cross_mode']) == (2, 'YIELD')
    old = wtn.parse_recovery_status('CBF:25,1,0,0,2,0.0000,0.120,0.200')
    assert old['cbf']['max_solve_ms'] == 0.2
    assert old['cbf'].get('mq2_escape_steps') is None
    bad = wtn.parse_recovery_status('CBF:3,-1,0,0,0,nan,inf,-2,0')
    assert bad['cbf'] == {'total_steps': 3, 'v_sign_reversals': 0, 'v_stall_toggles': 0,
                          'reverse_steps': 0, 'mq2_escape_steps': 0}
    assert 'cbf_intv' not in bad and 'cbf_ms' not in bad


def test_onboard_yolo_preserves_stage_latencies_and_distinct_drop_reasons():
    drops = {'stale_frame': 7, 'tf': 4, 'decode': 3, 'horizon': 8, 'range': 2, 'error': 0}
    latency = {'last': {'decode': 1.2, 'infer': 89.43, 'post': 1.1, 'total': 91.73},
               'avg': {'decode': 1.1, 'infer': 90.3, 'post': 1.2, 'total': 92.6}}
    parsed = wtn.parse_onboard_yolo_status(json.dumps({
        'state': 'ACTIVE', 'drops': drops, 'latency_ms': latency,
    }))
    assert parsed is not None and parsed['drops'] == drops
    assert parsed['latency_ms'] == latency
    assert parsed['total_ms_avg'] == 92.6
    noisy = wtn.parse_onboard_yolo_status(
        '{"state":"ACTIVE","frames":1e999,"drops":{"tf":-1,"error":Infinity,"unknown":1},'
        '"latency_ms":{"last":{"infer":NaN,"total":-1},"avg":null}}'
    )
    assert noisy is not None and noisy['frames'] == 0
    assert noisy['drops'].get('tf') in (0, None)
    assert 'unknown' not in noisy['drops']
    assert not noisy['latency_ms']['last'] and noisy['total_ms_avg'] is None
    json.dumps(noisy, allow_nan=False)


@pytest.fixture
def telemetry_clock(monkeypatch):
    """Use real ROS messages and a local clock without delaying the HTTP threads."""
    import rclpy

    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(wtn, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = _make_node_with_http(0)
        yield node, clock
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_status_expires_even_when_odom_continues_and_cbf_can_disappear(telemetry_clock):
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Header, String

    node, clock = telemetry_clock
    snap = json.loads(node.snapshot_json())
    assert snap['topics']['/recovery/status'] == {'age_s': None, 'online': False}
    assert snap['topics']['/heartbeat']['age_s'] is None
    assert snap['cbf'] is None
    node._cb_status(String(data='STATE:EMERGENCY_STOP|FAULTS:GAS_SENSOR_STALE (2.1s)|STACK:8'
                                '|POSE:2.3,0,0|CBF:21,2,1,2,3,0.1,0.23,0.4,0|DYN:2|CROSS:YIELD'))
    node._cb_heartbeat(Header())
    clock.now += 2.99
    snap = json.loads(node.snapshot_json())
    assert snap['topics']['/recovery/status']['online']
    assert snap['topics']['/heartbeat'] == {'age_s': 2.99, 'online': True}
    assert snap['cbf']['max_solve_ms'] == 0.4 and snap['cbf_ms'] == 0.23
    assert snap['robot']['x'] == 2.3
    clock.now = 103.0
    node._cb_odom(Odometry())
    node._cb_status(String(data='STATE:|STACK:0'))
    snap = json.loads(node.snapshot_json())
    assert snap['robot_online'] and snap['topics']['/odom']['online']
    assert not snap['topics']['/recovery/status']['online']
    assert not snap['topics']['/heartbeat']['online']
    assert snap['cbf'] is None
    node._cb_status(String(data='STATE:NORMAL_TELEOP|FAULTS:NONE|STACK:0|POSE:0,0,0|DYN:0|CROSS:NONE'))
    snap = json.loads(node.snapshot_json())
    assert snap['topics']['/recovery/status']['online'] and snap['state'] == 'NORMAL_TELEOP'
    assert snap['cbf'] is None and snap['cbf_intv'] == 0 and snap['cbf_ms'] == 0.0


def test_gas_readiness_error_and_zero_do_not_reuse_old_reading(telemetry_clock):
    from std_msgs.msg import Bool, Float32

    node, clock = telemetry_clock
    node._cb_gas_sensor_ok(Bool(data=True))
    node._cb_gas_voltage(Float32(data=1.5))
    snap = json.loads(node.snapshot_json())
    assert snap['gas_sensor_ok'] is True and snap['gas_voltage'] == 1.5
    assert not snap['topics']['/gas/level']['online'] and snap['gas_rs_ro'] is None
    node._cb_gas_rs_ro(Float32(data=9.25))
    node._cb_gas(Float32(data=0.0))
    snap = json.loads(node.snapshot_json())
    assert snap['gas'] == 0.0 and snap['topics']['/gas/level']['online']
    assert snap['gas_rs_ro'] == 9.25
    node._cb_gas_sensor_ok(Bool(data=False))
    snap = json.loads(node.snapshot_json())
    assert snap['gas_sensor_ok'] is False and not snap['topics']['/gas/level']['online']
    assert snap['gas_voltage'] is None and snap['gas_rs_ro'] is None
    node._cb_gas_sensor_ok(Bool(data=True))
    assert not json.loads(node.snapshot_json())['topics']['/gas/level']['online']
    node._cb_gas(Float32(data=0.5))
    assert json.loads(node.snapshot_json())['topics']['/gas/level']['online']
    clock.now += 2.1
    node._cb_gas(Float32(data=float('nan')))
    snap = json.loads(node.snapshot_json(), parse_constant=_reject_nonfinite)
    assert snap['topics']['/gas/level'] == {'age_s': 2.1, 'online': False}
    assert snap['gas_sensor_ok'] is None


def test_camera_needs_a_recent_frame_even_with_publisher_and_gate(telemetry_clock, monkeypatch):
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    node, clock = telemetry_clock
    monkeypatch.setattr(node, 'count_publishers', lambda topic: 1)
    placeholder = node.get_latest_jpeg()
    snap = json.loads(node.snapshot_json())
    assert snap['yolo_publisher_online'] and not snap['yolo_online']
    msg = Image(width=2, height=2, step=6, encoding='bgr8', data=[255] * 12)
    node._cb_detection_image(msg)
    node._cb_detection_objects(String(data='{"detections":[{"class_name":"person"}]}'))
    assert json.loads(node.snapshot_json())['yolo_online']
    assert node.get_latest_jpeg() != placeholder
    node._cb_stream_gate_status(String(data='{"state":"BLOCKED"}'))
    assert not json.loads(node.snapshot_json())['yolo_online']
    assert node.get_latest_jpeg() == placeholder
    node._cb_stream_gate_status(String(data='{"state":"OPEN"}'))
    assert not json.loads(node.snapshot_json())['yolo_online']
    node._cb_detection_image(msg)
    assert json.loads(node.snapshot_json())['yolo_online']
    clock.now += 3.1
    node._cb_detection_objects(String(data='{"detections":"invalid"}'))
    snap = json.loads(node.snapshot_json())
    assert not snap['yolo_online'] and not snap['topics']['/detection/objects']['online']
    assert snap['yolo_fps'] == 0.0 and snap['yolo_count'] == 0
    assert node.get_latest_jpeg() == placeholder
    node._cb_detection_image(msg)
    assert json.loads(node.snapshot_json())['yolo_online']


def test_docking_and_blackbox_signals_are_events_not_controller_state(telemetry_clock):
    from std_msgs.msg import Bool, String

    node, _ = telemetry_clock
    node._cb_status(String(data='STATE:ARUCO_DOCKING|FAULTS:NONE|STACK:0'))
    cursor = node.current_event_seq()
    node._cb_dock_trigger(Bool(data=True))
    node._cb_dock_trigger(Bool(data=False))
    node._cb_dock_complete(Bool(data=True))
    node._cb_blackbox_trigger(Bool(data=True))
    node._cb_blackbox_trigger(Bool(data=False))
    events = [payload['msg'] for _, payload in node.pending_events_after(cursor)]
    assert len(events) == 5
    assert '시작' in events[0] and '취소' in events[1] and '완료 신호' in events[2]
    assert '기록 요청' in events[3] and '중지 요청' in events[4]
    assert json.loads(node.snapshot_json())['state'] == 'ARUCO_DOCKING'


def test_stale_sensor_topics_and_bad_gate_message(telemetry_clock):
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    node, clock = telemetry_clock
    node._cb_cmd_vel(Twist())
    node._cb_scan(LaserScan(angle_increment=0.2, ranges=[float('nan'), 1.1]))
    node._cb_stream_gate_status(String(data='{"state":"BLOCKED"}'))
    node._cb_onboard_yolo_status(String(data='{"state":"ACTIVE"}'))
    snap = json.loads(node.snapshot_json())
    assert snap['topics']['/cmd_vel']['online'] and snap['topics']['/scan']['online']
    assert snap['scan_has_return'] and snap['min_lidar'] == 1.1
    # A valid distance can round to the display limit, even on a downsampled-out ray.
    node._cb_scan(LaserScan(angle_increment=0.2, ranges=[float('inf'), 3.4999]))
    assert json.loads(node.snapshot_json())['scan_has_return']
    node._cb_scan(LaserScan(angle_increment=0.2, ranges=[float('inf'), float('nan')]))
    assert not json.loads(node.snapshot_json())['scan_has_return']
    cursor = node.current_event_seq()
    clock.now += 3.1
    node._cb_stream_gate_status(String(data='{}'))
    node._cb_onboard_yolo_status(String(data='{"state":"invalid"}'))
    snap = json.loads(node.snapshot_json())
    assert not snap['topics']['/cmd_vel']['online'] and not snap['topics']['/scan']['online']
    assert snap['stream_gate']['state'] == 'BLOCKED' and snap['onboard_yolo']['state'] == 'ACTIVE'
    assert node.pending_events_after(cursor) == []
    clock.now += 0.5
    snap = json.loads(node.snapshot_json())
    assert not snap['onboard_yolo_online'] and not snap['stream_gate_online']


def test_pose_limit_and_invalid_samples_do_not_create_live_readings(telemetry_clock):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float32, String

    node, _ = telemetry_clock
    odom = Odometry()
    odom.pose.pose.position.x = 1e20
    node._cb_odom(odom)
    node._cb_status(String(data='STATE:INIT|POSE:0,1e20,0|FAULTS:|STACK:0'))
    node._cb_gas(Float32(data=1.5))
    node._cb_detection_image(Image(width=2, height=2, step=2, encoding='invalid', data=[0] * 4))
    snap = json.loads(node.snapshot_json())
    assert snap['state'] == 'INIT' and not snap['pose_online'] and not snap['trail']
    assert not snap['topics']['/gas/level']['online'] and not snap['yolo_online']


def test_camera_honors_image_row_padding(telemetry_clock):
    import cv2
    import numpy as np
    from sensor_msgs.msg import Image

    node, _ = telemetry_clock
    # The last 8 bytes in each row are padding, not pixels.
    msg = Image(width=8, height=8, step=16, encoding='mono8', data=([255] * 8 + [0] * 8) * 8)
    node._cb_detection_image(msg)
    image = cv2.imdecode(np.frombuffer(node.get_latest_jpeg(), np.uint8), cv2.IMREAD_GRAYSCALE)
    assert image is not None and image.shape == (8, 8) and image.min() > 245


def test_web_telemetry_node_callbacks_strict_json(monkeypatch):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, String

    monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = wtn.WebTelemetryNode(
            parameter_overrides=[
                rclpy.parameter.Parameter('auto_launch_stack', value=False),
                rclpy.parameter.Parameter('auto_launch_cartographer', value=False),
            ]
        )
        # Feed NaN odom, cmd_vel, gas — must not poison state or JSON
        bad_odom = Odometry()
        bad_odom.pose.pose.position.x = float('nan')
        bad_odom.pose.pose.orientation.w = 1.0
        node._cb_odom(bad_odom)

        bad_twist = Twist()
        bad_twist.linear.x = float('inf')
        bad_twist.angular.z = float('nan')
        node._cb_cmd_vel(bad_twist)

        bad_gas = Float32()
        bad_gas.data = float('nan')
        node._cb_gas(bad_gas)

        scan = LaserScan()
        scan.range_min = 0.0
        scan.range_max = 0.0
        scan.angle_min = 0.0
        scan.angle_increment = 0.2
        scan.ranges = [1.2, float('nan'), 0.8]
        node._cb_scan(scan)

        # Feed stream gate OPEN -> BLOCKED transition
        sg_open = String()
        sg_open.data = json.dumps({
            'state': 'OPEN',
            'supervisor_state': 'IDLE',
            'heartbeat_age_s': 0.1,
            'streams': {'camera': {'forwarded_bytes': 1024, 'forwarded_msgs': 2,
                                   'dropped_bytes': 0, 'dropped_msgs': 0}},
        })
        node._cb_stream_gate_status(sg_open)

        sg_blocked = String()
        sg_blocked.data = json.dumps({
            'state': 'BLOCKED',
            'supervisor_state': 'ACTIVE',
            'heartbeat_age_s': 3.4,
            'streams': {
                'camera': {'forwarded_bytes': 1024, 'forwarded_msgs': 2, 'dropped_bytes': 20480, 'dropped_msgs': 10},
                'audio': {'forwarded_bytes': 512, 'forwarded_msgs': 1, 'dropped_bytes': 4096, 'dropped_msgs': 2},
            },
        })
        node._cb_stream_gate_status(sg_blocked)

        # Feed onboard YOLO status
        ob_msg = String()
        ob_msg.data = json.dumps({
            'state': 'ACTIVE',
            'reason': '',
            'rate_hz': 2.5,
            'temp_c': 61.5,
            'throttled': False,
            'frames': 9,
            'latency_ms': {'last': {}, 'avg': {'total': 132.4}},
            'tracks': 1,
            'published': 4,
            'heartbeat_age_s': 3.5,
        })
        node._cb_onboard_yolo_status(ob_msg)

        # Feed semantic cached objects
        sem_msg = String()
        sem_msg.data = json.dumps({
            'frame_id': 'odom',
            'objects': [
                {
                    'marker_id': 90001,
                    'class_name': 'person',
                    'x': 1.5,
                    'y': -0.2,
                    'radius': 0.55,
                    'channel': 2,
                    'conf': 0.81,
                    'hits': 3,
                    'low_confidence': False,
                },
            ],
        })
        node._cb_semantic_objects(sem_msg)

        raw_json = node.snapshot_json()
        snap = json.loads(raw_json, parse_constant=_reject_nonfinite)
        assert snap['robot']['x'] == 0.0
        assert snap['min_lidar'] == pytest.approx(0.8)
        assert snap['stream_gate_online'] is True
        assert snap['stream_gate']['state'] == 'BLOCKED'
        assert snap['stream_gate']['cam_drop_bytes'] == 20480
        assert snap['onboard_yolo_online'] is True
        assert snap['onboard_yolo']['state'] == 'ACTIVE'
        assert snap['onboard_yolo']['temp_c'] == pytest.approx(61.5)
        assert len(snap['semantic_objects']) == 1
        assert snap['semantic_objects'][0]['source'] == 'onboard'
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_hud_html_bindings_and_portability():
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(wtn.__file__)))
    html_path = wtn.resolve_html_path()
    with open(html_path, 'r', encoding='utf-8') as f:
        html = f.read()

    required_ids = [
        'gate-pill',
        'onboard-pill',
        'gate-blocked-overlay',
        'gate-overlay-detail',
        'gate-state-badge',
        'gate-sup-badge',
        'gate-bytes-val',
        'gate-counts-sub',
        'onboard-state-badge',
        'onboard-rate-temp',
        'onboard-counts-sub',
        'sem-cnt',
    ]
    for elem_id in required_ids:
        assert f'id="{elem_id}"' in html, f'missing HTML element id={elem_id}'
        assert f"'{elem_id}'" in html or f'"{elem_id}"' in html.split('<script>', 1)[1], (
            f'element id={elem_id} not wired in script'
        )
    assert 'data-layer="semantic"' in html

    # Portability guard: no hardcoded /home/example paths in node or launch
    launch_path = os.path.join(pkg_root, 'launch', 'robot_onboard_real.launch.py')
    for path in (os.path.abspath(wtn.__file__), launch_path):
        with open(path, 'r', encoding='utf-8') as f:
            txt = f.read()
        assert not re.search(r'/home/[a-zA-Z0-9_-]+/', txt), f'hardcoded home path found in {path}'


def test_robot_onboard_real_launch_onboard_yolo_args():
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(wtn.__file__)))
    launch_path = os.path.join(pkg_root, 'launch', 'robot_onboard_real.launch.py')
    with open(launch_path, 'r', encoding='utf-8') as f:
        src = f.read()

    assert 'enable_onboard_yolo' in src
    assert 'onboard_yolo_params_file' in src
    assert 'onboard_yolo_model_dir' in src
    assert 'onboard_yolo_ncnn_node' in src
    assert 'onboard_yolo_params.yaml' in src

    setup_path = os.path.join(pkg_root, 'setup.py')
    with open(setup_path, 'r', encoding='utf-8') as f:
        setup_src = f.read()
    assert 'onboard_yolo_ncnn_node = disaster_recovery.onboard_yolo_ncnn_node:main' in setup_src


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def _make_node_with_http(port: int, auth_token: str = ''):
    import rclpy
    return wtn.WebTelemetryNode(
        parameter_overrides=[
            rclpy.parameter.Parameter('auto_launch_stack', value=False),
            rclpy.parameter.Parameter('auto_launch_cartographer', value=False),
            rclpy.parameter.Parameter('port', value=port),
            rclpy.parameter.Parameter('auth_token', value=auth_token),
            # Keep the dead-man watchdog from firing mid-assert; timing is not under test here.
            rclpy.parameter.Parameter('teleop_timeout_sec', value=5.0),
        ]
    )


def _sse_connect(port: int) -> socket.socket:
    sock = socket.create_connection(('127.0.0.1', port), timeout=5)
    sock.sendall(
        b'GET /api/events HTTP/1.1\r\n'
        b'Host: 127.0.0.1\r\n'
        b'Accept: text/event-stream\r\n'
        b'\r\n'
    )
    sock.settimeout(5)
    return sock


class _SSEClient:
    """Per-socket SSE reader: HTTP headers are consumed once; later reads resume mid-stream."""

    def __init__(self, sock: socket.socket) -> None:
        self._sock = sock
        self._buf = b''
        self._headers_done = False

    def read_messages(self, timeout_s: float) -> Iterator[bytes]:
        self._sock.settimeout(timeout_s)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if not self._headers_done:
                idx = self._buf.find(b'\r\n\r\n')
                if idx < 0:
                    try:
                        chunk = self._sock.recv(65536)
                    except socket.timeout:
                        return
                    if not chunk:
                        return
                    self._buf += chunk
                    continue
                self._buf = self._buf[idx + 4:]
                self._headers_done = True
            while b'\n\n' in self._buf:
                message, _, self._buf = self._buf.partition(b'\n\n')
                yield message
                if time.monotonic() >= deadline:
                    return
            try:
                chunk = self._sock.recv(65536)
            except socket.timeout:
                return
            if not chunk:
                return
            self._buf += chunk


def _sse_read_events(client: _SSEClient, timeout_s: float = 4.0, want: int = 2) -> List[str]:
    events: List[str] = []
    for message in client.read_messages(timeout_s):
        for line in message.split(b'\n'):
            if not line.startswith(b'data: '):
                continue
            try:
                payload = json.loads(line[len(b'data: '):].decode('utf-8'))
            except ValueError:
                continue
            if isinstance(payload, dict) and 'new_event' in payload:
                events.append(str(payload['new_event'].get('msg', '')))
        if len(events) >= want:
            break
    return events


def _sse_find_snapshot(client: _SSEClient, needle: str, timeout_s: float = 3.0) -> bool:
    needle_bytes = needle.encode('utf-8')
    for message in client.read_messages(timeout_s):
        if needle_bytes in message:
            return True
    return False


class _LockProbe:
    """Stands in for threading.Lock and records whether snapshot code holds it."""

    def __init__(self) -> None:
        self.inside = False

    def __enter__(self) -> '_LockProbe':
        self.inside = True
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.inside = False


def test_a_driving_command_that_arrives_late_is_not_carried_out():
    """The browser uses several connections: 'forward' may arrive after the 'stop' that was sent later (#127)."""
    import rclpy

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    port = _free_port()
    node = _make_node_with_http(port)
    sent = []
    node.pub_teleop = SimpleNamespace(publish=lambda m: sent.append(m.linear.x))
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)

    def post(**body):
        now = time.monotonic()
        conn.request('POST', '/api/teleop', body=json.dumps({'at': now, 'since': now, **body}))
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 204
    try:
        for page, seq, v in (('a', 1, 0.16), ('a', 3, 0.0), ('a', 2, 0.16), ('b', 1, 0.1), ('a', 4, 0.12)):
            post(v=v, w=0.0, page=page, seq=seq)
        assert sent == [0.16, 0.0, 0.1, 0.12]
        for k, at in enumerate((0.0, None, 'x', float('nan'), time.monotonic() + 9000.0)):     # when was that held?
            conn.request('POST', '/api/teleop', body=json.dumps({**held(), 'page': 'a', 'seq': 5 + k, 'at': at}))
            late = conn.getresponse()
            assert (late.status, late.getheader('X-Why'), late.read()) == (409, 'late', b''), at
            assert abs(float(late.getheader('X-Clock') or 0) - time.monotonic()) < 1.0
        conn.request('POST', '/api/teleop', body=json.dumps({'v': 0.0, 'w': 0.0, 'at': 'x'}))
        assert conn.getresponse().status == 204 and sent[4:] == [0.0], 'a stop needs no time'
        for k in range(200):
            node.publish_teleop(0.0, 0.0, f'page {k}', 1)
        assert len(node._teleop_seq) <= 32
    finally:
        conn.close()
        node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def driven(node):
    """What reaches the robot from here on."""
    sent: List[float] = []
    node.pub_teleop = SimpleNamespace(publish=lambda m: sent.append(m.linear.x))
    node.teleop_timeout_sec = 0.2                               # as it is started; the other tests wait longer
    return sent


def test_a_movement_that_was_too_long_on_its_way_does_not_start_the_robot_again(telemetry_clock):
    """The network pauses, the watchdog stops the robot, and then all that was kept back arrives at once (#142)."""
    node, clock = telemetry_clock
    sent = driven(node)
    told = json.loads(node.snapshot_json())['clock_s']
    assert told == clock.now and node.publish_teleop(0.2, 0.0, 'a', 1, told, told) == ''
    clock.now = told + 0.21
    node._teleop_watchdog()
    assert sent == [0.2, 0.0]
    clock.now = told + 0.3
    for k in range(2, 5):                                       # held at 0.08 to 0.16 s: before the robot was stopped
        assert node.publish_teleop(0.2, 0.0, 'a', k, told + 0.04 * k, told) == 'late'
    assert sent == [0.2, 0.0] and not node._teleop_active
    assert node.publish_teleop(0.2, 0.0, 'a', 5, told + 0.28, told) == '', 'the key is still down: on it goes'
    assert node.publish_teleop(0.0, 0.0, 'a', 6, -math.inf) == '', 'a stop always counts'
    clock.now = told + 9.0
    assert node.publish_teleop(0.2, 0.0, 'a', 7, clock.now - 0.6, clock.now - 0.6) == 'late'
    assert node.publish_teleop(0.2, 0.0, 'a', 8, clock.now - 0.3, clock.now - 0.3) == '', 'a slow line can still drive'
    assert sent == [0.2, 0.0, 0.2, 0.0, 0.2]


def test_who_stops_the_robot_from_another_page_stops_it_until_a_key_is_pressed_anew(telemetry_clock):
    node, clock = telemetry_clock
    sent, start = driven(node), clock.now
    assert node.publish_teleop(0.2, 0.0, 'a', 1, clock.now, start) == ''
    clock.now += 0.05
    assert node.publish_teleop(0.0, 0.0, 'b', 1) == ''
    for k in range(2, 8):                                       # 'a' holds its key
        clock.now += 0.08
        assert node.publish_teleop(0.2, 0.0, 'a', k, clock.now, start) == 'stopped'
    assert sent == [0.2, 0.0]
    assert node.publish_teleop(0.0, 0.0, 'a', 8) == ''           # the page has let go
    clock.now += 0.5
    assert node.publish_teleop(0.2, 0.0, 'a', 9, clock.now, clock.now) == ''
    clock.now += 0.02
    assert node.publish_teleop(0.0, 0.0, 'a', 10) == '' and node.publish_teleop(0.2, 0.0, 'a', 11, clock.now - 0.01,
                                                                                clock.now - 0.01) == '', 'its own stop'
    for k in range(200):
        node.publish_teleop(0.0, 0.0, f'page {k}', 1)
    assert len(node._teleop_stops) <= 32


def test_no_driving_command_gets_through_while_the_node_is_closing():
    import rclpy

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    port = _free_port()
    node = _make_node_with_http(port)
    sent = []
    node.pub_teleop = SimpleNamespace(publish=lambda m: sent.append(m.linear.x))
    stop_scene = node.scene.stop

    def slow_stop():                                    # the photo thread may need seconds to end
        node.publish_teleop(0.16, 0.0)                  # a request that was already on its way
        with pytest.raises(OSError):
            conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
            conn.request('POST', '/api/teleop', body=json.dumps(held()))
            conn.getresponse()
        stop_scene()
    node.scene.stop = slow_stop
    node.publish_teleop(0.16, 0.0)
    try:
        node.destroy_node()
        assert sent[0] == 0.16 and len(sent) > 1 and set(sent[1:]) == {0.0}
    finally:
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_http_bind_default_loopback_and_token_auth():
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    conn = None
    try:
        node = _make_node_with_http(port, auth_token='s3cr3t')
        assert node.get_parameter('host').value == '127.0.0.1'
        assert node.bind_host == '127.0.0.1'

        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)

        conn.request('POST', '/api/teleop', body=json.dumps(held()),
                     headers={'Content-Type': 'application/json'})
        resp = conn.getresponse()
        body = resp.read()
        assert resp.status == 401
        assert json.loads(body)['error'] == 'unauthorized'
        assert node._teleop_active is False

        conn.request('POST', '/api/teleop', body=json.dumps(held()),
                     headers={'Content-Type': 'application/json', 'X-Auth-Token': 'wrong'})
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 401
        assert node._teleop_active is False

        conn.request('POST', '/api/teleop', body=json.dumps(held()),
                     headers={'Content-Type': 'application/json', 'X-Auth-Token': 's3cr3t'})
        resp = conn.getresponse()
        resp.read()
        # Existing success contract is 204 No Content; the command must take effect.
        assert resp.status == 204
        assert node._teleop_active is True

        conn.request('POST', '/api/heartbeat', body=json.dumps({'enable': False}),
                     headers={'Content-Type': 'application/json'})
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 401
        assert node._heartbeat_enabled is True

        conn.request('POST', '/api/heartbeat', body=json.dumps({'enable': False}),
                     headers={'Content-Type': 'application/json', 'X-Auth-Token': 's3cr3t'})
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 204
        assert node._heartbeat_enabled is False
    finally:
        if conn is not None:
            conn.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_snapshot_json_count_publishers_outside_lock(monkeypatch):
    import rclpy

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
        node = wtn.WebTelemetryNode(
            parameter_overrides=[
                rclpy.parameter.Parameter('auto_launch_stack', value=False),
                rclpy.parameter.Parameter('auto_launch_cartographer', value=False),
            ]
        )
        probe = _LockProbe()
        monkeypatch.setattr(node, '_lock', probe)
        seen: List[bool] = []
        real_count = node.count_publishers

        def spy(topic: str) -> int:
            seen.append(probe.inside)
            return real_count(topic)

        monkeypatch.setattr(node, 'count_publishers', spy)
        snap = json.loads(node.snapshot_json())
        assert isinstance(snap, dict)
        assert seen, 'count_publishers was never called'
        assert not any(seen), 'count_publishers ran while self._lock was held'
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_sse_event_queue_two_clients_and_tick_burst():
    import rclpy
    from std_msgs.msg import String

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    sock_a: Optional[socket.socket] = None
    sock_b: Optional[socket.socket] = None
    try:
        node = _make_node_with_http(port)
        sock_a = _sse_connect(port)
        sock_b = _sse_connect(port)
        client_a = _SSEClient(sock_a)
        client_b = _SSEClient(sock_b)
        # Let both SSE handlers latch their cursors before events are queued.
        time.sleep(0.15)
        msg_one = String()
        msg_one.data = 'event-one'
        node._cb_victim_alert(msg_one)
        msg_two = String()
        msg_two.data = 'event-two'
        node._cb_audio_alert(msg_two)

        events_a = _sse_read_events(client_a, timeout_s=4.0, want=2)
        events_b = _sse_read_events(client_b, timeout_s=4.0, want=2)
        assert events_a == ['event-one', 'event-two']
        assert events_b == ['event-one', 'event-two']
    finally:
        for sock in (sock_a, sock_b):
            if sock is not None:
                sock.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_node_shutdown_ends_active_streams_before_ros_context_shutdown(capfd):
    import rclpy

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = _make_node_with_http(0)
    try:
        port = node.bind_port
        assert port == node._http_server.server_port > 0
        with _sse_connect(port) as sse, socket.create_connection(('127.0.0.1', port), timeout=2) as video:
            assert _sse_find_snapshot(_SSEClient(sse), '"robot_online"')
            video.sendall(b'GET /video/yolo HTTP/1.0\r\nHost: localhost\r\n\r\n')
            assert b'200 OK' in video.recv(4096)
            node.destroy_node()
            node = None
            for sock in (sse, video):
                sock.settimeout(1.0)
                deadline = time.monotonic() + 1.0
                while sock.recv(65536):
                    assert time.monotonic() < deadline, 'HTTP stream survived node destruction'
            assert 'InvalidHandle' not in capfd.readouterr().err
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_the_drawn_view_passes_through_only_while_a_page_watches():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CompressedImage

    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'scripts', 'server'))
    import drive_view_server

    class Drawer:
        photos: list = []
        asked: list = []

        def offer(self, *photo):
            self.photos.append(photo)

        def picture(self, state):
            self.asked.append(state)
            return b'\xff\xd8drawn', {'photo_age_s': 0.1, 'things': []}

    drawer = Drawer()
    gpu = drive_view_server.make_server('127.0.0.1', 0, 'secret', drawer)
    threading.Thread(target=gpu.serve_forever, daemon=True).start()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = wtn.WebTelemetryNode(parameter_overrides=[
            rclpy.parameter.Parameter(name, value=value) for name, value in (
                ('auto_launch_stack', False), ('auto_launch_cartographer', False), ('port', 0),
                ('drive_view_url', f'http://127.0.0.1:{gpu.server_port}'), ('drive_view_token', 'secret'))])
        odom = Odometry()
        odom.header.stamp.sec = 100
        odom.pose.pose.position.x, odom.pose.pose.orientation.w = 1.5, 1.0
        node._cb_odom(odom)
        photo = CompressedImage(data=b'\xff\xd8photo')
        photo.header.stamp.sec = 100
        node._cb_upright(photo)
        deadline = time.monotonic() + 3.0
        while not drawer.photos:
            assert time.monotonic() < deadline
            time.sleep(0.01)
        assert drawer.photos[0][0] == b'\xff\xd8photo' and drawer.photos[0][1][0] == pytest.approx(1.5)
        while json.loads(node.snapshot_json())['drive_view']['state'] != 'ok':     # the answer to it is on its way
            assert time.monotonic() < deadline
            time.sleep(0.01)
        assert drawer.asked == []

        node.auth_token = 'page'
        for body, token, status in ((b'{"turn": 0.5}', 'page', 204), (b'{"turn": 0.1}', '', 401),
                                    (b'{"turn": "x"}', 'page', 400), (b'[1]', 'page', 400),
                                    (b'{"turn": 0.2}' + b' ' * 1024, 'page', 400)):
            page = http.client.HTTPConnection('127.0.0.1', node.bind_port, timeout=5)
            page.request('POST', '/api/drive_view', body, {'X-Auth-Token': token})
            assert page.getresponse().status == status, (body[:20], token)
            page.close()

        def ask(path='/video/drive', **changed):
            host = f'127.0.0.1:{node.bind_port}'
            headers = {'Host': host, 'Origin': f'http://{host}', 'Upgrade': 'websocket', 'Connection': 'Upgrade',
                       'Sec-WebSocket-Version': '13', 'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==', **changed}
            line = socket.create_connection(('127.0.0.1', node.bind_port), timeout=3)
            line.sendall((f'GET {path} HTTP/1.1\r\n' + ''.join(f'{k}: {v}\r\n' for k, v in headers.items() if v)
                          + '\r\n').encode())
            return line

        with ask() as video:
            got = b''
            while got.count(b'\x82\x07\xff\xd8drawn') < 2:
                got += video.recv(4096)
            assert got.startswith(b'HTTP/1.1 101 ')
            assert b's3pPLMBiTxaQ9kYGzzhZRbK+xOo=' in got, 'the example of RFC 6455'
        with ask('/video/yolo') as video:
            got = b''
            while got.count(b'\xff\xd8\xff') < 2:
                got += video.recv(65536)
            assert b'\r\n\r\n\x81\x02{}\x82' in got, 'the control PC draws its boxes into the picture itself'
        for changed, refusal in (({'Origin': 'http://elsewhere.example'}, b' 403 '), ({'Upgrade': ''}, b' 400 '),
                                 ({'Sec-WebSocket-Key': 'short'}, b' 400 '),
                                 ({'Sec-WebSocket-Version': '8'}, b' 400 ')):
            with ask(**changed) as video:
                assert refusal in video.recv(4096).split(b'\r\n')[0], changed
        assert drawer.asked[-1]['turn'] == 0.5 and drawer.asked[-1]['robot'][0] == pytest.approx(1.5)
        time.sleep(0.5)
        drawn = len(drawer.asked)
        time.sleep(0.3)
        assert len(drawer.asked) <= drawn + 1, 'nobody watches any more'

        trail = list(node._state['trail'])
        place = node._pose_at(100.0)
        run = node.drive.run
        node.scene.offer_people(100.0, True)
        assert node.scene.state(time.monotonic())['pins']
        for target, token, status in [('ai', '', 401), ('photos', '', 401), ('map', 'page', 400),
                                      ('ai', 'page', 204), ('photos', 'page', 204)]:
            page = http.client.HTTPConnection('127.0.0.1', node.bind_port, timeout=5)
            page.request('POST', '/api/reset_scene', json.dumps({'target': target}),
                         {'X-Auth-Token': token, 'Content-Type': 'application/json'})
            assert page.getresponse().status == status
            page.close()
            assert node._state['trail'] == trail and node._pose_at(100.0) == place
            if target == 'ai' and status == 204:
                assert node.drive.run != run
                run = node.drive.run
            assert node.drive.run == run
            assert bool(node.scene.state(time.monotonic())['pins']) == (target != 'photos' or status != 204)
        assert node._robot_for_view() is not None
        odom.pose.pose.position.x = 0.0                         # the wheels count from zero again
        odom.header.stamp.nanosec = 200_000_000
        node._cb_odom(odom)
        assert node.drive is not None and node.drive._name_of_run() != run
        assert node._pose_at(100.1) is None, 'no place halfway between the two'
        node._last_rx['/odom'] -= 60.0
        assert node._robot_for_view() is None, 'an old place is not drawn as the present one'
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()
        gpu.shutdown()
        gpu.server_close()


NAMES: dict = {
    'pose': [1.5, 0.0, 0.0], 'stamp': 100.0, 'age_s': 0.4, 'per_s': 4.7, 'models': ['YOLO26x', 'H2-DETR-X'],
    'boxes': [{'name': 'person', 'word': '사람', 'score': 0.88, 'box': [200.0, 100.0, 280.0, 400.0], 'distance_m': 1.8,
               'height_m': 1.2, 'low': False},
              {'name': 'low_obstacle', 'word': '낮은 장애물', 'score': 0.7, 'box': [200.0, 500.0, 280.0, 520.0],
               'distance_m': 0.6, 'height_m': 0.04, 'low': True}],
    'things': [{'id': 3, 'name': 'person', 'word': '사람', 'x': 3.3, 'y': 0.0, 'score': 0.88},
               {'id': 4, 'name': 'chair', 'word': '의자', 'x': 1.0, 'y': 0.5, 'score': 0.9}]}


def test_what_the_gpu_server_finds_takes_the_place_of_the_small_network(monkeypatch):
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = wtn.WebTelemetryNode(parameter_overrides=[
            rclpy.parameter.Parameter(name, value=value) for name, value in (
                ('auto_launch_stack', False), ('auto_launch_cartographer', False), ('port', 0),
                ('drive_view_url', 'http://127.0.0.1:9'))])
        said: Any = None
        monkeypatch.setattr(node.drive, 'names', lambda: said)
        small = String(data='SURVIVOR_DETECTED|Confidence:0.57|Time:1')
        node._cb_display_objects(String(data=json.dumps({'objects': [
            {'marker_id': 1, 'class_name': 'person', 'x': 3.0, 'y': 0.0},
            {'marker_id': 2, 'class_name': 'GAS_HAZARD', 'x': 1.0, 'y': 1.0}]})))
        node._cb_victim_alert(small)
        page = json.loads(node.snapshot_json())
        assert page['victim_alert'] == small.data and page['yolo_by'] == [] and not page['yolo_online']
        assert [o['class_name'] for o in page['semantic_objects']] == ['person', 'GAS_HAZARD']
        assert node.camera_window(0, 0.1) == (0, node._placeholder_jpeg, '{}')

        node._victim_alert_until = 0.0
        said = {**NAMES, 'boxes': [], 'things': NAMES['things'][1:]}
        node._server_looked(said)
        node._cb_victim_alert(small)                        # a jacket on a chair
        page = json.loads(node.snapshot_json())
        assert page['victim_alert'] == '' and page['yolo_by'] == NAMES['models'] and page['yolo_online']
        assert page['yolo_count'] == 0 and page['yolo_fps'] == 4.7
        assert [(o['class_name'], o.get('word'), o['source']) for o in page['semantic_objects']] == [
            ('chair', '의자', 'server'), ('GAS_HAZARD', None, 'host')]

        odom = Odometry()
        odom.header.stamp.sec = 100
        odom.pose.pose.position.x, odom.pose.pose.orientation.w = 1.5, 1.0
        node._cb_odom(odom)
        photo = CompressedImage(data=b'\xff\xd8photo')
        photo.header.stamp.sec = 100
        node._cb_upright(photo)
        rings = [[0, 0, 250, 800, 990, 10]]
        chair = dict(NAMES['boxes'][1], name='chair', word='의자', low=False, rings=rings)
        said = {**NAMES, 'boxes': NAMES['boxes'] + [chair]}
        node._server_looked(said)
        number, jpeg, text = node.camera_window(0, 0.3)
        over = json.loads(text)
        assert (number, jpeg, over['size']) == (1, b'\xff\xd8photo', [480, 640])
        assert over['boxes'][2]['rings'] == rings
        assert over['boxes'][0]['word'] == '사람'
        assert over['boxes'][0]['box'] == pytest.approx([200, 100, 280, 400], 0.02)
        assert (over['boxes'][1]['low'], over['boxes'][1]['height_m']) == (True, 0.04), 'the page draws it in yellow'
        assert node.camera_window(1, 0.05) == (1, b'', ''), 'the same photo is not sent twice'
        page = json.loads(node.snapshot_json())
        assert page['victim_alert'] == '사람 발견 1.8 m (신뢰도 88 %)' and page['yolo_count'] == 3
        assert [p['person'] for p in page['scene']['pins']] == [True] and node.scene.fetch('/api/pins/1.jpg')

        node._cb_stream_gate_status(String(data=json.dumps({'state': 'BLOCKED'})))
        page = json.loads(node.snapshot_json())
        assert page['yolo_by'] == [] and not page['yolo_online'] and node.camera_window(0, 0.1)[2] == '{}'
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_the_alarm_says_how_sure_the_server_is():
    def said(*people):
        return wtn.person_text({'models': NAMES['models'], 'boxes': [
            {'name': 'chair', 'word': '의자', 'score': 0.9, 'distance_m': 1.0}] + [
            {'name': 'person', 'word': word, 'score': score, 'distance_m': far} for word, score, far in people]})
    assert said() == ''
    assert said(('사람?', 0.31, None)) == ''
    assert said(('사람?', 0.99, 1.0)) == ''
    assert said(('사람?', 0.9, 1.0), ('사람', 0.7, 2.04)) == '사람 발견 2.0 m (신뢰도 70 %)'


def test_a_possible_person_keeps_the_box_without_an_alarm_event_or_person_pin(telemetry_clock, monkeypatch):
    from std_msgs.msg import String
    node, _ = telemetry_clock
    said = {**NAMES, 'boxes': [{**NAMES['boxes'][0], 'word': '사람?'}],
            'things': [{**NAMES['things'][0], 'word': '사람?'}]}
    monkeypatch.setattr(node, '_server_names', lambda: said)
    seen = []
    monkeypatch.setattr(node.scene, 'offer_people', lambda stamp, confirmed: seen.append((stamp, confirmed)))
    cursor = node.current_event_seq()
    node._server_looked(said)
    page = json.loads(node.snapshot_json())
    assert seen == [(said['stamp'], False)]
    assert page['yolo_count'] == 1 and page['victim_alert'] == ''
    assert page['semantic_objects'] == [] and node.pending_events_after(cursor) == []
    node._cb_audio_alert(String(data='HELP'))
    assert json.loads(node.snapshot_json())['audio_alert'] == 'HELP'
    node._server_looked(NAMES)
    assert seen[-1] == (NAMES['stamp'], True)
    assert [event['msg'] for _, event in node.pending_events_after(cursor)] == [
        'HELP', '사람 발견 1.8 m (신뢰도 88 %)']


def test_the_page_learns_how_long_ago_the_map_has_seen_a_thing():
    buf = wtn.SemanticTelemetryBuffer()
    buf.ingest_display(json.dumps({'objects': [
        {'marker_id': 50003, 'class_name': 'person', 'x': 0.3, 'y': -1.9, 'last_seen_s': 100.0},
        {'marker_id': 50004, 'class_name': 'chair', 'x': 0.0, 'y': 1.0}]}))
    old, unknown = buf.snapshot(1.0, 930.4)
    assert old['seen_s'] == 830 and 'last_seen_s' not in old and 'seen_s' not in unknown
    assert buf.snapshot(1.0, 99.0)[0]['seen_s'] == 0, 'the clocks of two computers differ a little'


def test_a_person_whom_only_the_control_pc_saw_is_told_of_when_the_server_goes(telemetry_clock, monkeypatch):
    """The server saw nobody, so the control PC's alarm was kept back. The next one would come only after 5 s (#130)."""
    from std_msgs.msg import String
    node, clock = telemetry_clock
    said: Any = {**NAMES, 'boxes': [], 'things': []}
    monkeypatch.setattr(node, '_server_names', lambda: said)
    node._cb_victim_alert(String(data='SURVIVOR'))
    assert json.loads(node.snapshot_json())['victim_alert'] == ''
    clock.now += 1.0
    said = None
    assert json.loads(node.snapshot_json())['victim_alert'] == 'SURVIVOR'
    clock.now += 30.0
    assert json.loads(node.snapshot_json())['victim_alert'] == '', 'once'


def test_a_newer_alarm_is_not_replaced_by_one_that_was_kept_back(telemetry_clock, monkeypatch):
    from std_msgs.msg import String
    node, clock = telemetry_clock
    said: Any = NAMES
    monkeypatch.setattr(node, '_server_names', lambda: said)
    node._cb_victim_alert(String(data='1.0 m'))
    clock.now += 0.5
    node._server_looked(NAMES)
    said = None                                                 # the server goes
    assert json.loads(node.snapshot_json())['victim_alert'].startswith('사람 발견 1.8 m')
    said = NAMES
    node._cb_victim_alert(String(data='SURVIVOR'))
    said = None
    node._cb_stream_gate_status(String(data=json.dumps({'state': 'BLOCKED'})))
    assert 'SURVIVOR' not in json.loads(node.snapshot_json())['victim_alert'], 'the gate is closed on purpose'


def test_a_person_of_the_last_start_does_not_get_into_the_memory_of_the_new_one(telemetry_clock):
    """The wheels count from zero again while the answer of the server is being taken in (#142)."""
    node, _ = telemetry_clock
    starts = SimpleNamespace(run='x-0', names=lambda: None, state=lambda: None, stop=lambda: None)
    node.drive = starts
    node._server_looked({**NAMES, 'run': 'x-0'})
    assert len(node._people.out_of_sight([], 200.0)) == 1
    node._people.forget()
    starts.run = 'x-1'
    node._victim_alert_until = 0.0
    node._server_looked({**NAMES, 'run': 'x-0'})
    assert node._people.out_of_sight([], 200.0) == [] and node._victim_alert_until == 0.0
    node.drive = None


def test_where_the_server_saw_a_person_stays_on_the_map(telemetry_clock, monkeypatch):
    node, clock = telemetry_clock
    said: Any = NAMES
    monkeypatch.setattr(node, '_server_names', lambda: said)

    def people():
        return [(o['x'], o.get('seen_s')) for o in json.loads(node.snapshot_json())['semantic_objects']
                if o['class_name'] == 'person']
    node._server_looked(NAMES)
    assert people() == [(3.3, None)]
    clock.now += 90.0
    said = {**NAMES, 'boxes': [], 'things': []}                # the robot looks elsewhere
    assert people() == [(3.3, 90)]
    said = None                                                 # and the server has gone
    assert people() == [(3.3, 90)]


def test_how_long_ago_is_told_by_the_clock_of_the_robot(telemetry_clock):
    """The photos carry its time. The control PC's clock may be seconds away from it."""
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    node, clock = telemetry_clock
    odom = Odometry()
    odom.header.stamp.sec, odom.pose.pose.orientation.w = 5000, 1.0
    node._cb_odom(odom)
    node._cb_display_objects(String(data=json.dumps({'objects': [
        {'marker_id': 50003, 'class_name': 'person', 'x': 0.3, 'y': -1.9, 'last_seen_s': 4990.0}]})))
    clock.now += 1.0
    assert json.loads(node.snapshot_json())['semantic_objects'][0]['seen_s'] == 11


def test_two_threads_that_ask_for_the_robot_do_not_throw_it_out_of_its_place(telemetry_clock):
    """One of them had looked at the clock and was then overtaken: the time ran backwards for it (#130)."""
    from nav_msgs.msg import Odometry
    node, clock = telemetry_clock
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    node._cb_odom(odom)
    assert node._robot_for_view() is not None
    lock, looks = node._lock, []

    class Watched:
        def __enter__(self):
            looks.append('in')
            return lock.__enter__()

        def __exit__(self, *args):
            looks.append('out')
            return lock.__exit__(*args)
    real = wtn.time.monotonic

    def look():
        looks.append('time')
        return real()
    wtn.time.monotonic = look
    node._lock = Watched()
    node._robot_for_view()
    node._lock, wtn.time.monotonic = lock, real
    assert looks == ['in', 'time', 'out']


def test_of_a_thin_thing_beside_the_robot_the_page_gets_the_nearest_point(telemetry_clock):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    node, _ = telemetry_clock
    odom = Odometry()
    odom.header.stamp.sec, odom.pose.pose.orientation.w = 100, 1.0
    node._cb_odom(odom)
    ranges = [2.0] * 360
    ranges[91] = ranges[92] = 0.15                             # only every third ray is drawn
    scan = LaserScan(angle_increment=math.radians(1.0), range_min=0.12, range_max=3.5, ranges=ranges)
    scan.header.stamp.sec = 100
    node._cb_scan(scan)
    page = json.loads(node.snapshot_json())
    assert page['min_lidar'] == 0.15 and len(page['scan_pts']) == 120
    assert min(math.hypot(p['x'] - 0.025, p['y'] + 0.006) for p in page['scan_pts']) == pytest.approx(0.15, abs=0.002)


def test_a_wrong_address_of_the_drawing_server_does_not_take_the_controls_away():
    import rclpy

    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = wtn.WebTelemetryNode(parameter_overrides=[
            rclpy.parameter.Parameter(name, value=value) for name, value in (
                ('auto_launch_stack', False), ('auto_launch_cartographer', False), ('port', 0),
                ('drive_view_url', 'https://192.0.2.1:8791'), ('depth_url', 'nonsense'))])
        assert node.drive is None and json.loads(node.snapshot_json())['drive_view'] is None
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_urdf_requires_a_robot_and_preserves_signed_scan_offset(telemetry_clock):
    from std_msgs.msg import String

    node, _ = telemetry_clock
    node._lidar = None                          # nobody has measured where it really sits
    cursor = node.current_event_seq()
    for xml in ('<robot', '<world name="test"/>'):
        node._cb_robot_description(String(data=xml))
        assert not json.loads(node.snapshot_json())['robot_model']['loaded']
        assert node.pending_events_after(cursor) == []
    node._cb_robot_description(String(data=(
        '<robot name="turtlebot3_burger"><link name="base_link"/>'
        '<joint name="scan_joint"><origin xyz="-0.045 0 0"/></joint></robot>'
    )))
    info = json.loads(node.snapshot_json())['robot_model']
    assert info['loaded'] and info['scan_x'] == -0.045
    node._cb_robot_description(String(data='invalid'))
    assert json.loads(node.snapshot_json())['robot_model'] == info
    assert len(node.pending_events_after(cursor)) == 1


def test_parse_urdf_dimensions_rejects_nonfinite():
    bad_xml = (
        '<robot name="bad">'
        '<joint name="scan_joint"><origin xyz="nan 0 0"/></joint>'
        '<joint name="wheel_left_joint"><origin xyz="1.0 -inf 0"/></joint>'
        '<link name="base_link"><collision><geometry><box size="inf -inf 0.1"/></geometry></collision></link>'
        '</robot>'
    )
    info = wtn.parse_urdf_dimensions(bad_xml)
    assert info['scan_x'] == -0.032
    assert info['wheel_sep'] == 0.160
    assert info['length'] == 0.138
    assert info['width'] == 0.178

    neg_xml = (
        '<robot name="neg">'
        '<joint name="scan_joint"><origin xyz="-inf 0 0"/></joint>'
        '<link name="base_link"><collision><geometry><box size="-inf -inf 0.1"/></geometry></collision></link>'
        '</robot>'
    )
    info_neg = wtn.parse_urdf_dimensions(neg_xml)
    assert info_neg['scan_x'] == -0.032
    assert info_neg['length'] == 0.138
    assert info_neg['width'] == 0.178

    good_xml = (
        '<robot name="good">'
        '<joint name="scan_joint"><origin xyz="0.05 0 0"/></joint>'
        '<joint name="wheel_left_joint"><origin xyz="0 0.08 0"/></joint>'
        '<link name="base_link"><collision><geometry><box size="0.2 0.15 0.09"/></geometry></collision></link>'
        '</robot>'
    )
    info_good = wtn.parse_urdf_dimensions(good_xml)
    assert info_good['scan_x'] == 0.05
    assert info_good['wheel_sep'] == 0.16
    assert info_good['length'] == 0.2
    assert info_good['width'] == 0.15


def test_sse_survives_nonfinite_snapshot_injection():
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    sock: Optional[socket.socket] = None
    try:
        node = _make_node_with_http(port)
        sock = _sse_connect(port)
        client = _SSEClient(sock)
        assert _sse_find_snapshot(client, '"min_lidar":3.5', timeout_s=3.0)

        with node._lock:
            node._state['min_lidar'] = float('nan')
        # Several ticks must fail serialization without killing the SSE thread.
        time.sleep(0.35)
        with node._lock:
            node._state['min_lidar'] = 1.25

        # Same socket, same client: headers already consumed, stream resumes mid-flight.
        assert _sse_find_snapshot(client, '"min_lidar":1.25', timeout_s=3.0)
    finally:
        if sock is not None:
            sock.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_map_png_missing_returns_204_empty_body():
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    conn = None
    try:
        node = _make_node_with_http(port)
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/api/map.png')
        resp = conn.getresponse()
        body = resp.read()
        assert resp.status == 204
        assert body == b''
    finally:
        if conn is not None:
            conn.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_trail_seq_monotonic_after_cap_shift(monkeypatch):
    import rclpy
    from nav_msgs.msg import Odometry

    monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    try:
        node = wtn.WebTelemetryNode(
            parameter_overrides=[
                rclpy.parameter.Parameter('auto_launch_stack', value=False),
                rclpy.parameter.Parameter('auto_launch_cartographer', value=False),
            ]
        )
        for i in range(350):
            odom = Odometry()
            odom.pose.pose.position.x = i * 0.1
            odom.pose.pose.position.y = 0.0
            odom.pose.pose.orientation.w = 1.0
            node._cb_odom(odom)

        with node._lock:
            trail = list(node._state['trail'])
        assert len(trail) == 300
        seqs = [int(point['seq']) for point in trail]
        assert seqs == sorted(seqs)
        assert len(set(seqs)) == 300
        assert seqs[0] == 51
        assert seqs[-1] == 350

        snap = json.loads(node.snapshot_json())
        assert int(snap['trail'][-1]['seq']) == 350
    finally:
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def _read_hud_html() -> str:
    with open(wtn.resolve_html_path(), 'r', encoding='utf-8') as f:
        return f.read()


def test_hud_sse_offline_blocks_frozen_yolo_frame():
    html = _read_hud_html()
    script = html.split('<script>', 1)[1]
    assert 'id="yolo-offline-overlay"' in html
    assert 'SIGNAL LOST' in html

    onopen_start = script.index('es.onopen = () => {')
    onopen_block = script[onopen_start:onopen_start + 900]
    assert 'openYolo()' in onopen_block and "pictureLine('/video/yolo')" in script
    assert "dom.yoloOfflineOverlay.classList.add('hidden')" in onopen_block

    onerror_start = script.index('es.onerror = () => {')
    onerror_block = script[onerror_start:onerror_start + 900]
    assert 'liveMode = false' in onerror_block
    assert "dom.yoloImg.classList.add('hidden')" in onerror_block
    assert 'closeYolo()' in onerror_block
    assert "dom.yoloOfflineOverlay.classList.remove('hidden')" in onerror_block


def test_hud_optional_token_header_and_401_badge():
    html = _read_hud_html()
    script = html.split('<script>', 1)[1]
    assert 'id="auth-token-input"' in html
    assert 'id="auth-status-badge"' in html
    assert 'AUTH_TOKEN_STORAGE_KEY' in script
    assert 'sessionStorage' in script
    assert 'X-Auth-Token' in script
    assert script.count('headers: authHeaders()') == 4
    assert 'res.status === 401' in script

    hu_start = script.index('function handleUnauthorized()')
    hu_block = script[hu_start:hu_start + 400]
    assert 'pushLog(' in hu_block
    assert 'innerHTML' not in hu_block


def test_trail_clear_seq_filter_after_cap_shift():
    from collections import deque

    trail_seq = 0
    trail: Deque[Dict[str, Any]] = deque(maxlen=300)
    for i in range(350):
        trail_seq += 1
        trail.append({'x': round(i * 0.1, 3), 'y': 0.0, 'seq': trail_seq})

    points = list(trail)
    assert len(points) == 300
    assert [p['seq'] for p in points] == list(range(51, 351))

    trail_clear_after_seq = max(int(p['seq']) for p in points)
    assert trail_clear_after_seq == 350
    assert [p for p in points if int(p['seq']) > trail_clear_after_seq] == []

    trail_seq += 1
    points.append({'x': 99.9, 'y': 0.0, 'seq': trail_seq})
    visible = [p for p in points if int(p['seq']) > trail_clear_after_seq]
    assert [p['seq'] for p in visible] == [351]

    html = _read_hud_html()
    assert 'trailSkipLen' not in html
    script = html.split('<script>', 1)[1]
    assert 'trailClearAfterSeq' in script
    assert '.filter((pt) =>' in script
    assert '> trailClearAfterSeq' in script


def test_html_path_resolution_share_and_source_fallback(monkeypatch, tmp_path):
    share_root = tmp_path / 'share'
    web_dir = share_root / 'web'
    web_dir.mkdir(parents=True)
    hud_path = web_dir / wtn.HUD_HTML_FILENAME
    hud_path.write_text('<html></html>', encoding='utf-8')

    monkeypatch.setattr(wtn, 'get_package_share_directory', lambda pkg: str(share_root))
    assert wtn.resolve_html_path() == str(hud_path)

    empty_share = tmp_path / 'empty_share'
    empty_share.mkdir()
    monkeypatch.setattr(wtn, 'get_package_share_directory', lambda pkg: str(empty_share))
    source_candidate = wtn.resolve_html_path()
    source_root = os.path.dirname(os.path.dirname(os.path.realpath(wtn.__file__)))
    assert source_candidate == os.path.join(source_root, 'web', wtn.HUD_HTML_FILENAME)
    assert os.path.isfile(source_candidate)

    def _ament_unavailable(pkg):
        raise RuntimeError('ament index unavailable')

    monkeypatch.setattr(wtn, 'get_package_share_directory', _ament_unavailable)
    assert wtn.resolve_html_path() == source_candidate


def test_hud_html_has_no_external_http_resources():
    html = _read_hud_html()
    ext = re.findall(
        r'<(?:script|link)\b[^>]*\b(?:src|href)\s*=\s*["\']https?://[^"\']+',
        html,
        flags=re.IGNORECASE,
    )
    assert ext == []
    for banned in ('tailwindcss', 'fonts.googleapis', 'fonts.gstatic'):
        assert banned not in html
    assert 'href="hud.css"' in html


def test_hud_css_served_as_text_css():
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    conn = None
    try:
        node = _make_node_with_http(port)
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/hud.css')
        resp = conn.getresponse()
        body = resp.read()
        assert resp.status == 200
        assert resp.getheader('Content-Type', '').startswith('text/css')
        assert len(body) > 0
    finally:
        if conn is not None:
            conn.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_hud_css_hidden_declaration_after_display_utilities():
    css_path = os.path.join(os.path.dirname(wtn.resolve_html_path()), 'hud.css')
    with open(css_path, 'r', encoding='utf-8') as f:
        css = f.read()
    idx_hidden = css.index('.hidden {')
    for utility in ('.block {', '.flex {', '.grid {'):
        assert css.index(utility) < idx_hidden, f'{utility} must be declared before .hidden'
    assert idx_hidden < css.index('@media')


def test_trail_seq_regression_guard_releases_threshold():
    def guard(trail, threshold):
        # Mirrors the JS es.onmessage guard: only runs on a non-empty trail.
        if not trail:
            return threshold
        max_seq = 0
        for pt in trail:
            s = int(pt.get('seq') or 0)
            if s > max_seq:
                max_seq = s
        return 0 if max_seq < threshold else threshold

    # Cleared at seq 350 and the node keeps appending: threshold must survive.
    assert guard([{'seq': 349}, {'seq': 351}], 350) == 350
    # Backend restart resets seq to 1..N: threshold must release so points render.
    assert guard([{'seq': 1}, {'seq': 2}], 350) == 0
    # Empty trail leaves the threshold untouched.
    assert guard([], 350) == 350

    html = _read_hud_html()
    script = html.split('<script>', 1)[1]
    assert 'Array.isArray(d.trail)' in script
    assert 'if (maxSeq < trailClearAfterSeq) trailClearAfterSeq = 0;' in script


def test_hud_token_query_removed_from_url():
    html = _read_hud_html()
    script = html.split('<script>', 1)[1]
    start = script.index('function readAuthToken()')
    block = script[start:start + 1200]
    assert 'sessionStorage.setItem(AUTH_TOKEN_STORAGE_KEY, urlToken)' in block
    assert "params.delete('token')" in block
    assert 'window.history.replaceState(null,' in block
    assert 'window.location.hash' in block


def test_whitespace_auth_token_treated_as_unset():
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    conn = None
    try:
        node = _make_node_with_http(port, auth_token='   ')
        assert node.auth_token == ''
        # Whitespace-only token must not enable header auth: unauthenticated POST succeeds.
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', '/api/teleop', body=json.dumps({**held(), 'v': 0.1}),
                     headers={'Content-Type': 'application/json'})
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 204
    finally:
        if conn is not None:
            conn.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_hud_css_missing_returns_404(tmp_path):
    import rclpy

    port = _free_port()
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = None
    conn = None
    try:
        node = _make_node_with_http(port)
        # Point html_path at a directory that has no sibling hud.css.
        node.html_path = str(tmp_path / 'no_web' / wtn.HUD_HTML_FILENAME)
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/hud.css')
        resp = conn.getresponse()
        resp.read()
        assert resp.status == 404
    finally:
        if conn is not None:
            conn.close()
        if node is not None:
            node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_local_camera_waits_for_new_jpeg_without_polling_old_frames(telemetry_clock):
    from sensor_msgs.msg import Image

    node, clock = telemetry_clock
    picture = Image(width=2, height=2, step=6, encoding='bgr8', data=[123] * 12)
    node._cb_detection_image(picture)
    first, img, meta = node.camera_window(0, 0.01)
    assert first < 0 and img == node.get_latest_jpeg() and meta == '{}'
    assert not node.camera_window(first, 0.01)[1]
    node._cb_detection_image(picture)
    second, img, _ = node.camera_window(first, 0.01)
    assert second < first and img == node.get_latest_jpeg()
    clock.now += 3.1
    assert node.camera_window(second, 0.01)[1] == node._placeholder_jpeg
