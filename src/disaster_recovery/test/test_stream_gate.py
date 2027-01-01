"""Unit and rclpy integration tests for the outbound Wi-Fi stream gate (#62)."""
import array
import json
import os
import sys
import time
from typing import Any, Callable, Dict, List

import pytest
import yaml

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from disaster_recovery.onboard_yolo_supervisor import FailoverSupervisor  # noqa: E402
from disaster_recovery.stream_gate_core import StreamGateCore  # noqa: E402

# ---------------------------------------------------------------------------
# Pure logic tests (fake clock, ROS-free)
# ---------------------------------------------------------------------------


def test_forwards_before_first_heartbeat():
    gate = StreamGateCore(start_s=0.0)
    assert gate.on_message('camera', 1200, 0.5) is True
    assert gate.on_message('audio', 48000, 10.0) is True
    st = gate.status_dict(10.0)
    assert st['state'] == 'OPEN'
    assert st['supervisor_state'] == 'IDLE'
    assert st['heartbeat_age_s'] is None
    assert st['streams']['camera'] == {
        'forwarded_msgs': 1, 'forwarded_bytes': 1200,
        'dropped_msgs': 0, 'dropped_bytes': 0,
    }
    assert st['streams']['audio'] == {
        'forwarded_msgs': 1, 'forwarded_bytes': 48000,
        'dropped_msgs': 0, 'dropped_bytes': 0,
    }


def test_blocks_after_3s_timeout_and_counts_drops():
    gate = StreamGateCore(start_s=0.0)
    gate.on_heartbeat(1.0)
    assert gate.on_message('camera', 500, 2.0) is True
    assert gate.on_message('camera', 500, 4.0) is True  # exactly 3.0 s -> still OPEN
    assert gate.on_message('camera', 700, 4.01) is False  # > 3.0 s -> BLOCKED
    assert gate.on_message('audio', 48000, 4.5) is False

    st = gate.status_dict(5.0)
    assert st['state'] == 'BLOCKED'
    assert st['supervisor_state'] == 'ACTIVE'
    assert st['heartbeat_age_s'] == pytest.approx(4.0)
    assert st['streams']['camera'] == {
        'forwarded_msgs': 2, 'forwarded_bytes': 1000,
        'dropped_msgs': 1, 'dropped_bytes': 700,
    }
    assert st['streams']['audio'] == {
        'forwarded_msgs': 0, 'forwarded_bytes': 0,
        'dropped_msgs': 1, 'dropped_bytes': 48000,
    }


def test_reopens_immediately_on_heartbeat_and_returns_idle_after_2s():
    """First heartbeat at t after outage reopens immediately (ACTIVE+OPEN); 2.0 s stable returns IDLE."""
    gate = StreamGateCore(start_s=0.0)
    gate.on_heartbeat(0.0)
    assert gate.on_message('camera', 100, 3.1) is False  # triggers ACTIVE + BLOCKED
    assert gate.status_dict(3.1)['state'] == 'BLOCKED'
    assert gate.status_dict(3.1)['supervisor_state'] == 'ACTIVE'

    # First heartbeat arrives at t=5.0 -> gate opens immediately at t=5.0 while supervisor stays ACTIVE
    gate.on_heartbeat(5.0)
    assert gate.is_blocked(5.0) is False
    assert gate.on_message('camera', 200, 5.0) is True
    st_mid = gate.status_dict(5.0)
    assert st_mid['state'] == 'OPEN'
    assert st_mid['supervisor_state'] == 'ACTIVE'

    # Continued 10 Hz heartbeats keep gate OPEN and supervisor ACTIVE through 6.9 s
    for step in range(1, 20):
        t = round(5.0 + step * 0.1, 3)
        gate.on_heartbeat(t)
        assert gate.is_blocked(t) is False
        assert gate.on_message('camera', 200, round(t + 0.01, 3)) is True
        st_run = gate.status_dict(t)
        assert st_run['state'] == 'OPEN'
        assert st_run['supervisor_state'] == 'ACTIVE'

    # At t=7.0, streak is 7.0 - 5.0 = 2.0 s >= failback_stable_s -> supervisor returns IDLE
    gate.on_heartbeat(7.0)
    st_end = gate.status_dict(7.0)
    assert st_end['state'] == 'OPEN'
    assert st_end['supervisor_state'] == 'IDLE'
    assert gate.on_message('audio', 48000, 7.05) is True
    assert gate.status_dict(7.05)['streams']['camera']['forwarded_msgs'] == 20
    assert gate.status_dict(7.05)['streams']['camera']['dropped_msgs'] == 1


def test_flapping_link_blocks_whenever_heartbeat_gap_exceeds_max_gap():
    """While ACTIVE, gate forwards within 0.5 s of a heartbeat and blocks again once gap > 0.5 s."""
    gate = StreamGateCore(start_s=0.0)
    gate.on_heartbeat(0.0)
    assert gate.on_message('camera', 100, 3.5) is False

    # Irregular 0.8 s heartbeats: OPEN during [t, t+0.5], BLOCKED during (t+0.5, t+0.8)
    t = 5.0
    for _ in range(5):
        gate.on_heartbeat(t)
        assert gate.is_blocked(t) is False
        assert gate.on_message('camera', 100, round(t + 0.2, 3)) is True
        st_open = gate.status_dict(round(t + 0.2, 3))
        assert st_open['state'] == 'OPEN'
        assert st_open['supervisor_state'] == 'ACTIVE'

        late_t = round(t + 0.55, 3)
        assert gate.is_blocked(late_t) is True
        assert gate.on_message('audio', 48000, late_t) is False
        st_blk = gate.status_dict(late_t)
        assert st_blk['state'] == 'BLOCKED'
        assert st_blk['supervisor_state'] == 'ACTIVE'
        t = round(t + 0.8, 3)


def test_late_heartbeat_after_timeout_enters_active_and_reopens_until_next_gap():
    """A heartbeat arriving after >3.0 s without intermediate polls still enters ACTIVE, opens for <=0.5 s."""
    gate = StreamGateCore(start_s=0.0)
    gate.on_heartbeat(0.0)
    # No polls or messages between 0.0 and 4.0; heartbeat arrives after 4.0 s gap.
    gate.on_heartbeat(4.0)
    st_now = gate.status_dict(4.0)
    assert st_now['supervisor_state'] == 'ACTIVE'
    assert st_now['state'] == 'OPEN'
    assert gate.on_message('camera', 100, 4.2) is True
    # Without another heartbeat, gap > 0.5 s blocks immediately (no second 3.0 s wait)
    assert gate.on_message('camera', 100, 4.55) is False
    st_blk = gate.status_dict(4.55)
    assert st_blk['supervisor_state'] == 'ACTIVE'
    assert st_blk['state'] == 'BLOCKED'


@pytest.mark.parametrize(
    'name,duration_s,hb_predicate',
    [
        ('before_first_hb', 5.0, lambda t: False),
        ('normal_10hz', 5.0, lambda t: round(t * 20) % 2 == 0),
        ('outage_over_3s', 5.5, lambda t: t <= 1.0 and round(t * 20) % 2 == 0),
        ('recovery_10hz', 7.5, lambda t: (t <= 0.5 or t >= 4.0) and round(t * 20) % 2 == 0),
        ('irregular_08s_recovery', 10.0, lambda t: (
            (t <= 0.5 and round(t * 20) % 2 == 0)
            or (t >= 4.0 and round((t - 4.0) * 20) % 16 == 0)
        )),
        ('drop_again_mid_recovery', 10.0, lambda t: (
            (t <= 0.5 or (4.0 <= t <= 5.0) or t >= 7.0) and round(t * 20) % 2 == 0
        )),
    ],
)
def test_complementarity_with_failover_supervisor_across_scenarios(
    name: str,
    duration_s: float,
    hb_predicate: Callable[[float], bool],
):
    """At every 0.05 s step, gate forwarding equals `not independent_supervisor.should_publish(t)`."""
    gate = StreamGateCore(start_s=0.0)
    ref = FailoverSupervisor(start_s=0.0)

    saw_active_open = False
    saw_active_blocked = False
    steps = int(round(duration_s / 0.05))
    for k in range(steps + 1):
        t = round(k * 0.05, 6)
        if hb_predicate(t):
            gate.on_heartbeat(t)
            ref.on_heartbeat(t)
        ref_active = ref.update(t)
        expected_forward = not ref.should_publish(t)

        got_forward = gate.on_message('camera', 128, t)
        assert got_forward is expected_forward, f'{name} at t={t}'

        st = gate.status_dict(t)
        assert st['supervisor_state'] == ('ACTIVE' if ref_active else 'IDLE'), f'{name} at t={t}'
        assert st['state'] == ('OPEN' if expected_forward else 'BLOCKED'), f'{name} at t={t}'
        if st['supervisor_state'] == 'ACTIVE' and st['state'] == 'OPEN':
            saw_active_open = True
        if st['supervisor_state'] == 'ACTIVE' and st['state'] == 'BLOCKED':
            saw_active_blocked = True

    if name in ('recovery_10hz', 'irregular_08s_recovery', 'drop_again_mid_recovery'):
        assert saw_active_open and saw_active_blocked


def test_force_active_and_invalid_stream():
    gate = StreamGateCore(force_active=True, start_s=0.0)
    gate.on_heartbeat(0.0)
    assert gate.on_message('camera', 100, 0.1) is False
    st = gate.status_dict(0.1)
    assert st['state'] == 'BLOCKED'
    assert st['supervisor_state'] == 'ACTIVE'
    with pytest.raises(ValueError):
        gate.on_message('lidar', 100, 0.2)


# ---------------------------------------------------------------------------
# rclpy integration tests
# ---------------------------------------------------------------------------


def _run_rclpy():
    return pytest.importorskip('rclpy')


def test_rclpy_passthrough_byte_identity_and_qos():
    rclpy = _run_rclpy()
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt8MultiArray
    from disaster_recovery.stream_gate_node import StreamGateNode

    rclpy.init()
    gate = None
    harness = None
    ex = None
    try:
        overrides = [
            Parameter('camera_in_topic', value='/t_gate/local/cam'),
            Parameter('camera_out_topic', value='/t_gate/out/cam'),
            Parameter('audio_in_topic', value='/t_gate/local/aud'),
            Parameter('audio_out_topic', value='/t_gate/out/aud'),
            Parameter('heartbeat_topic', value='/t_gate/hb'),
            Parameter('status_topic', value='/t_gate/status'),
        ]
        gate = StreamGateNode(parameter_overrides=overrides)
        harness = Node('stream_gate_byte_harness')

        cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        aud_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Verify output publisher QoS matches original producers
        assert gate._pub_camera.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
        assert gate._pub_camera.qos_profile.history == HistoryPolicy.KEEP_LAST
        assert gate._pub_camera.qos_profile.depth == 1
        assert gate._pub_audio.qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert gate._pub_audio.qos_profile.history == HistoryPolicy.KEEP_LAST
        assert gate._pub_audio.qos_profile.depth == 10

        got_cam: List[bytes] = []
        got_aud: List[bytes] = []
        pub_cam = harness.create_publisher(CompressedImage, '/t_gate/local/cam', cam_qos)
        pub_aud = harness.create_publisher(UInt8MultiArray, '/t_gate/local/aud', aud_qos)
        harness.create_subscription(CompressedImage, '/t_gate/out/cam', got_cam.append, cam_qos, raw=True)
        harness.create_subscription(UInt8MultiArray, '/t_gate/out/aud', got_aud.append, aud_qos, raw=True)

        ex = SingleThreadedExecutor()
        ex.add_node(gate)
        ex.add_node(harness)

        cam_msg = CompressedImage()
        cam_msg.header.frame_id = 'camera_optical_frame'
        cam_msg.format = 'jpeg'
        cam_msg.data = array.array('B', b'\xff\xd8\xff\xe0TEST_JPEG_PAYLOAD_1234\xff\xd9')
        cam_raw = serialize_message(cam_msg)

        aud_msg = UInt8MultiArray()
        aud_msg.data = array.array('B', bytes(range(256)) * 4)
        aud_raw = serialize_message(aud_msg)

        # Let DDS discovery settle
        settle_end = time.monotonic() + 0.5
        while time.monotonic() < settle_end:
            ex.spin_once(timeout_sec=0.02)

        end = time.monotonic() + 2.0
        while (not got_cam or not got_aud) and time.monotonic() < end:
            if not got_cam:
                pub_cam.publish(cam_raw)
            if not got_aud:
                pub_aud.publish(aud_raw)
            ex.spin_once(timeout_sec=0.02)

        assert got_cam, 'no camera bytes received on output topic'
        assert got_aud, 'no audio bytes received on output topic'
        assert got_cam[0] == cam_raw
        assert got_aud[0] == aud_raw

        cam_deser = deserialize_message(got_cam[0], CompressedImage)
        assert cam_deser.format == 'jpeg'
        assert bytes(cam_deser.data) == bytes(cam_msg.data)
        aud_deser = deserialize_message(got_aud[0], UInt8MultiArray)
        assert bytes(aud_deser.data) == bytes(aud_msg.data)
    finally:
        if ex is not None:
            ex.shutdown()
        if harness is not None:
            harness.destroy_node()
        if gate is not None:
            gate.destroy_node()
        rclpy.shutdown()


def test_rclpy_blocks_on_heartbeat_loss_and_reopens_on_heartbeat_resume():
    rclpy = _run_rclpy()
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import Header, String, UInt8MultiArray
    from disaster_recovery.stream_gate_node import StreamGateNode

    rclpy.init()
    gate = None
    harness = None
    ex = None
    try:
        overrides = [
            Parameter('camera_in_topic', value='/t_fb/local/cam'),
            Parameter('camera_out_topic', value='/t_fb/out/cam'),
            Parameter('audio_in_topic', value='/t_fb/local/aud'),
            Parameter('audio_out_topic', value='/t_fb/out/aud'),
            Parameter('heartbeat_topic', value='/t_fb/hb'),
            Parameter('status_topic', value='/t_fb/status'),
            Parameter('heartbeat_timeout_s', value=0.4),
            Parameter('failback_stable_s', value=1.0),
            Parameter('failback_max_gap_s', value=0.25),
            Parameter('status_rate_hz', value=10.0),
        ]
        gate = StreamGateNode(parameter_overrides=overrides)
        harness = Node('stream_gate_failback_harness')

        cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        pub_hb = harness.create_publisher(Header, '/t_fb/hb', reliable)
        pub_cam = harness.create_publisher(CompressedImage, '/t_fb/local/cam', cam_qos)
        pub_aud = harness.create_publisher(UInt8MultiArray, '/t_fb/local/aud', reliable)

        got_cam: List[bytes] = []
        got_aud: List[bytes] = []
        statuses: List[Dict[str, Any]] = []
        harness.create_subscription(CompressedImage, '/t_fb/out/cam', got_cam.append, cam_qos, raw=True)
        harness.create_subscription(UInt8MultiArray, '/t_fb/out/aud', got_aud.append, reliable, raw=True)
        harness.create_subscription(
            String, '/t_fb/status', lambda m: statuses.append(json.loads(m.data)), reliable
        )

        hb_enabled = {'on': True}

        def _beat() -> None:
            if hb_enabled['on']:
                pub_hb.publish(Header())

        def _send_cam(tag: bytes) -> bytes:
            msg = CompressedImage()
            msg.format = 'jpeg'
            msg.data = array.array('B', tag)
            raw = serialize_message(msg)
            pub_cam.publish(raw)
            return raw

        def _send_aud(tag: bytes) -> bytes:
            msg = UInt8MultiArray()
            msg.data = array.array('B', tag)
            raw = serialize_message(msg)
            pub_aud.publish(raw)
            return raw

        harness.create_timer(0.05, _beat)

        ex = SingleThreadedExecutor()
        ex.add_node(gate)
        ex.add_node(harness)

        def spin(duration_s: float) -> None:
            end = time.monotonic() + duration_s
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.01)

        # 1. Normal operation (OPEN + IDLE)
        spin(0.35)
        pre_cam = _send_cam(b'PRE_OUTAGE_CAM')
        pre_aud = _send_aud(b'PRE_OUTAGE_AUD')
        spin(0.2)
        assert pre_cam in got_cam
        assert pre_aud in got_aud
        assert statuses and statuses[-1]['state'] == 'OPEN'
        assert statuses[-1]['supervisor_state'] == 'IDLE'

        # 2. Stop heartbeats -> timeout (0.4 s) -> BLOCKED + ACTIVE
        hb_enabled['on'] = False
        spin(0.6)
        assert statuses[-1]['state'] == 'BLOCKED'
        assert statuses[-1]['supervisor_state'] == 'ACTIVE'
        cam_before_drop = len(got_cam)
        aud_before_drop = len(got_aud)

        dropped_cam = _send_cam(b'DROPPED_CAM')
        dropped_aud = _send_aud(b'DROPPED_AUD')
        spin(0.2)
        assert len(got_cam) == cam_before_drop
        assert len(got_aud) == aud_before_drop
        assert statuses[-1]['streams']['camera']['dropped_msgs'] >= 1
        assert statuses[-1]['streams']['audio']['dropped_msgs'] >= 1

        # 3. Resume heartbeats -> immediately OPEN while supervisor is still ACTIVE (< 1.0 s)
        hb_enabled['on'] = True
        spin(0.2)
        assert statuses[-1]['state'] == 'OPEN'
        assert statuses[-1]['supervisor_state'] == 'ACTIVE'
        early_cam = _send_cam(b'EARLY_RESUME_CAM')
        early_aud = _send_aud(b'EARLY_RESUME_AUD')
        spin(0.2)
        assert early_cam in got_cam
        assert early_aud in got_aud
        assert dropped_cam not in got_cam
        assert dropped_aud not in got_aud

        # 4. Drop again during ACTIVE (> 0.25 s) -> blocks immediately without 0.4 s timeout
        hb_enabled['on'] = False
        spin(0.35)
        assert statuses[-1]['state'] == 'BLOCKED'
        assert statuses[-1]['supervisor_state'] == 'ACTIVE'
        cam_before_drop2 = len(got_cam)
        dropped_cam2 = _send_cam(b'DROPPED_MID_RECOVERY')
        spin(0.15)
        assert len(got_cam) == cam_before_drop2
        assert dropped_cam2 not in got_cam

        # 5. Stable recovery (> 1.0 s) -> OPEN + IDLE, only new messages forwarded
        hb_enabled['on'] = True
        spin(1.25)
        assert statuses[-1]['state'] == 'OPEN'
        assert statuses[-1]['supervisor_state'] == 'IDLE'
        post_cam = _send_cam(b'POST_RECOVERY_CAM')
        post_aud = _send_aud(b'POST_RECOVERY_AUD')
        spin(0.2)

        assert post_cam in got_cam
        assert post_aud in got_aud
        assert bytes(deserialize_message(got_cam[-1], CompressedImage).data) == b'POST_RECOVERY_CAM'
        assert bytes(deserialize_message(got_aud[-1], UInt8MultiArray).data) == b'POST_RECOVERY_AUD'
    finally:
        if ex is not None:
            ex.shutdown()
        if harness is not None:
            harness.destroy_node()
        if gate is not None:
            gate.destroy_node()
        rclpy.shutdown()


def test_shipped_configs_and_defaults_align_with_stream_gate():
    from disaster_recovery.onboard_yolo_ncnn_node import PARAM_DEFAULTS as YOLO_DEFAULTS
    from disaster_recovery.stream_gate_node import PARAM_DEFAULTS as GATE_DEFAULTS

    assert YOLO_DEFAULTS['image_topic'] == '/robot_local/camera/image_raw/compressed'

    yolo_yaml = os.path.join(_PKG, 'config', 'onboard_yolo_params.yaml')
    with open(yolo_yaml, encoding='utf-8') as f:
        yolo_doc = yaml.safe_load(f)
    assert yolo_doc['onboard_yolo_ncnn_node']['ros__parameters']['image_topic'] == (
        '/robot_local/camera/image_raw/compressed'
    )

    for cfg_name in ('recovery_params.yaml', 'recovery_params_real.yaml'):
        cfg_path = os.path.join(_PKG, 'config', cfg_name)
        with open(cfg_path, encoding='utf-8') as f:
            doc = yaml.safe_load(f)
        assert doc['audio_capture_node']['ros__parameters']['audio_topic'] == '/robot_local/audio/raw', cfg_name
        gate_params = doc['stream_gate_node']['ros__parameters']
        assert set(gate_params) == set(GATE_DEFAULTS), cfg_name
        for key, val in GATE_DEFAULTS.items():
            assert gate_params[key] == val, f'{cfg_name}:{key}'


@pytest.mark.parametrize("local,network", [(15, 10), (20, 10), (20, 15)])
def test_camera_rate_does_not_raise_remote_bandwidth_or_change_heartbeat(local, network):
    gate = StreamGateCore(camera_forward_hz=float(network))
    forwarded = []
    for tick in range(local*10):
        t = tick/local
        if tick % 3 == 0:
            gate.on_heartbeat(t)
        forwarded.append(gate.on_message('camera', 20, t))
        assert gate.on_message('audio', 4, t)
        assert not gate.is_blocked(t)
    assert sum(forwarded) == 10*network
    assert gate.status_dict(t)['streams']['camera']['dropped_msgs'] == 10*(local-network)
    assert not gate.on_message('camera', 30, 15.)
    assert gate.is_blocked(15.)
    assert not gate.on_heartbeat(16.)
    assert gate.on_message('camera', 20, 16.)
