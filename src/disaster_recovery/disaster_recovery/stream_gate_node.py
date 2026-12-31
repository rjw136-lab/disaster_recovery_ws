#!/usr/bin/env python3
"""Outbound Wi-Fi stream gate node for TurtleBot3 Burger (#62).

Relays robot-local compressed camera frames (/robot_local/camera/image_raw/compressed)
and raw PCM audio chunks (/robot_local/audio/raw) to the Host-facing topics
(/camera/image_raw/compressed and /audio/raw) as raw serialized bytes without
deserialization, forwarding iff `not FailoverSupervisor.should_publish(now)` (dropping
packets without buffering whenever the onboard YOLO failover detector is publishing).
"""
import json
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header, String, UInt8MultiArray

from disaster_recovery.stream_gate_core import StreamGateCore

PARAM_DEFAULTS: Dict[str, Any] = {
    'camera_forward_hz': 0.0,
    'camera_in_topic': '/robot_local/camera/image_raw/compressed',
    'camera_out_topic': '/camera/image_raw/compressed',
    'audio_in_topic': '/robot_local/audio/raw',
    'audio_out_topic': '/audio/raw',
    'heartbeat_topic': '/heartbeat',
    'status_topic': '/stream_gate/status',
    'heartbeat_timeout_s': 3.0,
    'failback_stable_s': 2.0,
    'failback_max_gap_s': 0.5,
    'require_first_heartbeat': True,
    'force_active': False,
    'status_rate_hz': 1.0,
}


class StreamGateNode(Node):
    """Gates outbound camera JPEG and audio PCM streams based on /heartbeat liveness."""

    def __init__(self, **node_kwargs: Any) -> None:
        super().__init__('stream_gate_node', **node_kwargs)
        for name, default in PARAM_DEFAULTS.items():
            self.declare_parameter(name, default)
        p = {name: self.get_parameter(name).value for name in PARAM_DEFAULTS}

        now = self._now()
        self._core = StreamGateCore(
            heartbeat_timeout_s=float(p['heartbeat_timeout_s']),
            failback_stable_s=float(p['failback_stable_s']),
            failback_max_gap_s=float(p['failback_max_gap_s']),
            require_first_heartbeat=bool(p['require_first_heartbeat']),
            force_active=bool(p['force_active']),
            start_s=now,
            camera_forward_hz=float(p['camera_forward_hz']),
        )
        self._last_blocked: Optional[bool] = None

        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        audio_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        camera_in = str(p['camera_in_topic'])
        camera_out = str(p['camera_out_topic'])
        audio_in = str(p['audio_in_topic'])
        audio_out = str(p['audio_out_topic'])
        hb_topic = str(p['heartbeat_topic'])
        status_topic = str(p['status_topic'])
        status_rate_hz = max(0.1, float(p['status_rate_hz']))

        self._pub_camera = self.create_publisher(CompressedImage, camera_out, camera_qos)
        self._pub_audio = self.create_publisher(UInt8MultiArray, audio_out, audio_qos)
        self._pub_status = self.create_publisher(String, status_topic, reliable_qos)

        self._sub_hb = self.create_subscription(Header, hb_topic, self._cb_heartbeat, reliable_qos)
        self._sub_camera = self.create_subscription(
            CompressedImage, camera_in, self._cb_camera, camera_qos, raw=True
        )
        self._sub_audio = self.create_subscription(
            UInt8MultiArray, audio_in, self._cb_audio, audio_qos, raw=True
        )
        self._status_timer = self.create_timer(1.0 / status_rate_hz, self._publish_status)

        self.get_logger().info(
            f'StreamGateNode ready: camera {camera_in} -> {camera_out}, '
            f'audio {audio_in} -> {audio_out}, heartbeat {hb_topic}, status {status_topic}'
        )

    @staticmethod
    def _now() -> float:
        return time.monotonic()

    def _log_transition(self, blocked: bool) -> None:
        if self._last_blocked is None:
            self._last_blocked = blocked
            return
        if blocked != self._last_blocked:
            self._last_blocked = blocked
            if blocked:
                self.get_logger().warn(
                    '[StreamGate] OPEN -> BLOCKED (heartbeat lost; dropping outbound camera/audio)'
                )
            else:
                self.get_logger().info(
                    '[StreamGate] BLOCKED -> OPEN (heartbeat resumed; resuming outbound camera/audio)'
                )

    def _cb_heartbeat(self, _msg: Header) -> None:
        blocked = self._core.on_heartbeat(self._now())
        self._log_transition(blocked)

    def _cb_camera(self, raw_msg: bytes) -> None:
        now = self._now()
        forward = self._core.on_message('camera', len(raw_msg), now)
        self._log_transition(self._core.is_blocked(now))
        if forward:
            self._pub_camera.publish(raw_msg)

    def _cb_audio(self, raw_msg: bytes) -> None:
        forward = self._core.on_message('audio', len(raw_msg), self._now())
        self._log_transition(not forward)
        if forward:
            self._pub_audio.publish(raw_msg)

    def _publish_status(self) -> None:
        snap = self._core.status_dict(self._now())
        self._log_transition(snap['state'] == 'BLOCKED')
        msg = String()
        msg.data = json.dumps(snap, separators=(',', ':'))
        self._pub_status.publish(msg)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = StreamGateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
