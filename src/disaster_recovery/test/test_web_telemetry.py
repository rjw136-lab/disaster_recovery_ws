"""Unit tests for #66 Web Telemetry HUD backend, safety guards, HTML bindings, and RPi onboard YOLO launch."""
import json
import os
import re
from types import SimpleNamespace

import pytest

from disaster_recovery import web_telemetry_node as wtn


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


def test_extract_scan_points_rep117_and_nonfinite_guards():
    # Unset range_min=range_max=0.0 must NOT discard valid rays (#57)
    unset_scan = SimpleNamespace(
        range_min=0.0,
        range_max=0.0,
        angle_min=0.0,
        angle_increment=0.5,
        ranges=[1.0, float('nan'), float('inf'), 0.5, 4.2, -0.3],
    )
    pts, min_d = wtn.extract_scan_points(unset_scan, 0.0, 0.0, 0.0, scan_downsample=1, max_range_m=3.5)
    assert min_d == pytest.approx(0.5)
    assert len(pts) == 2

    # Zero angle_increment with >1 rays is rejected (#58/#63)
    zero_inc = SimpleNamespace(
        range_min=0.12,
        range_max=3.5,
        angle_min=0.0,
        angle_increment=0.0,
        ranges=[1.0, 1.2],
    )
    pts_z, min_z = wtn.extract_scan_points(zero_inc, 0.0, 0.0, 0.0)
    assert pts_z == []
    assert min_z == pytest.approx(3.5)

    # Non-finite robot pose is rejected cleanly
    pts_nan, min_nan = wtn.extract_scan_points(unset_scan, float('nan'), 0.0, 0.0)
    assert pts_nan == []
    assert min_nan == pytest.approx(3.5)


def test_parse_recovery_status_rejects_nonfinite_fields():
    parsed = wtn.parse_recovery_status(
        'STATE:BACKTRACKING_HYBRID|FAULTS:COMM_LOST|STACK:4|POSE:nan,1.0,0.0|CBF:1,3,0,0,0,0,inf,0|DYN:2|CROSS:YIELD'
    )
    assert parsed['state'] == 'BACKTRACKING_HYBRID'
    assert parsed['stack'] == 4
    assert parsed['cbf_intv'] == 3
    assert 'pose' not in parsed
    assert 'cbf_ms' not in parsed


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
    html_path = os.path.join(pkg_root, 'web', 'phase4_telemetry_hud.html')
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

    # Portability guard: no hardcoded /home/lab paths in node or launch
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
