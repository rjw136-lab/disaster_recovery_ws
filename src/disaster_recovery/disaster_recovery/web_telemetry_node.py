#!/usr/bin/env python3
"""
ROS 2 Humble Web Telemetry, MJPEG and Teleop Bridge.

Subscribes to:
  - /odom (nav_msgs/Odometry)
  - /scan (sensor_msgs/LaserScan)
  - /cmd_vel (geometry_msgs/Twist)
  - /heartbeat (std_msgs/Header)
  - /gas/level, /gas/voltage, /gas/rs_ro (std_msgs/Float32), /gas/sensor_ok (std_msgs/Bool)
  - /recovery/status (std_msgs/String)
  - /blackbox/trigger, /aruco/dock_trigger, /aruco/dock_complete (std_msgs/Bool)
  - /map (nav_msgs/OccupancyGrid), /robot_description (std_msgs/String)
  - /detection/image (sensor_msgs/Image)
  - /detection/objects (std_msgs/String)
  - /disaster/victim_alert (std_msgs/String)
  - /disaster/audio_alert (std_msgs/String)
  - /stream_gate/status (std_msgs/String)
  - /onboard_yolo/status (std_msgs/String)
  - /semantic_map/cached_objects (std_msgs/String)

Publishes:
  - /cmd_vel_remote (geometry_msgs/Twist) via POST /api/teleop with a 0.20 s default timeout.
  - /host/enable_heartbeat (std_msgs/Bool) via POST /api/heartbeat.

Serves on http://127.0.0.1:8080 by default:
  - GET  /            -> phase4_telemetry_hud.html
  - GET  /hud.css     -> offline styles
  - GET  /api/map.png -> latest occupancy grid image
  - GET  /api/events  -> 10 Hz Server-Sent Events (SSE) JSON stream
  - GET  /video/yolo  -> MJPEG stream of /detection/image (up to 15 FPS)
  - POST /api/teleop  -> {"v": float, "w": float} clamped to the web command limits
  - POST /api/heartbeat -> {"enable": bool}
"""

import hmac
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float32, Header, String

from disaster_recovery.recovery_math import (
    quaternion_to_yaw,
    scan_angles_finite_f32,
    scan_range_limits,
)
from disaster_recovery.recovery_types import _POSE_ABS_LIMIT_M

ONBOARD_MARKER_ID_MIN = 90000
_LOOPBACK_HOSTS = ('127.0.0.1', 'localhost', '::1')
HUD_HTML_FILENAME = 'phase4_telemetry_hud.html'

# Host receive-age limits for the display only. Gate and onboard status are sent at 1 Hz.
TOPIC_TIMEOUTS_S = {
    '/recovery/status': 3.0, '/odom': 3.0, '/cmd_vel': 3.0, '/scan': 3.0, '/heartbeat': 3.0,
    '/gas/level': 2.0, '/gas/sensor_ok': 2.0, '/gas/voltage': 2.0, '/gas/rs_ro': 2.0,
    '/detection/image': 3.0, '/detection/objects': 3.0,
    '/stream_gate/status': 3.5, '/onboard_yolo/status': 3.5,
}
# Wire order in RecoveryController._publish_status. Older messages omit mq2_escape_steps.
CBF_FIELDS = (
    'total_steps', 'intervention_steps', 'v_sign_reversals', 'v_stall_toggles', 'reverse_steps',
    'max_slack_seen', 'mean_solve_ms', 'max_solve_ms', 'mq2_escape_steps',
)
LATENCY_STAGES = ('decode', 'infer', 'post', 'total')
DROP_REASONS = ('stale_frame', 'tf', 'decode', 'horizon', 'range', 'error')


def resolve_html_path() -> str:
    """Install-share web/ first (pure install layout), source-tree web/ as fallback."""
    try:
        share_candidate = os.path.join(
            get_package_share_directory('disaster_recovery'), 'web', HUD_HTML_FILENAME)
        if os.path.isfile(share_candidate):
            return share_candidate
    except Exception:
        pass
    pkg_src_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    return os.path.join(pkg_src_root, 'web', HUD_HTML_FILENAME)


def _parse_positive_finite(raw: str) -> Optional[float]:
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(num) or num <= 0.0:
        return None
    return num


def _finite_float(val: Any) -> Optional[float]:
    if isinstance(val, bool) or val is None:
        return None
    try:
        num = float(val)
    except (TypeError, ValueError, OverflowError):
        return None
    return num if math.isfinite(num) else None


def _optional_count(val: Any) -> Optional[int]:
    if isinstance(val, bool) or val is None:
        return None
    try:
        num = int(val)
    except (TypeError, ValueError, OverflowError):
        return None
    if isinstance(val, float) and val != num:
        return None
    return num if 0 <= num <= 2**53 - 1 else None  # JavaScript safe integer


def _nonneg_int(val: Any) -> int:
    return _optional_count(val) or 0


def _usable_pose(x: float, y: float, yaw: float) -> bool:
    return abs(x) <= _POSE_ABS_LIMIT_M and abs(y) <= _POSE_ABS_LIMIT_M and math.isfinite(yaw)


ROUTE_REASONS = {
    'LOST_SEARCH': '복귀 위치 탐색 중',
    'LOST_HOLD': '위치 상실로 정지, 위치 확인 또는 조종 필요',
    'HOME_UNCONFIRMED': '출발점 도착 미확인',
}


def parse_recovery_status(raw: str) -> Dict[str, Any]:
    """Parse recovery_controller /recovery/status pipe-delimited diagnostic string."""
    out: Dict[str, Any] = {}
    if not raw:
        return out
    for part in raw.split('|'):
        if ':' not in part:
            continue
        key, val = part.split(':', 1)
        key = key.strip().upper()
        val = val.strip()
        if key == 'STATE' and val:
            out['state'] = val
        elif key == 'FAULTS':
            out['fault'] = val
        elif key == 'ROUTE' and val in ROUTE_REASONS:
            out['route_hold'] = val
        elif key in ('STACK', 'DYN'):
            count = _optional_count(val)
            if count is not None:
                out['stack' if key == 'STACK' else 'dyn_tracks'] = count
        elif key == 'POSE':
            try:
                coords = [float(x) for x in val.split(',')[:3]]
                if len(coords) == 3 and _usable_pose(*coords):
                    out['pose'] = (coords[0], coords[1], coords[2])
            except ValueError:
                pass
        elif key == 'CBF':
            fields = val.split(',')
            if len(fields) >= 8:
                stats = {}
                for name, field in zip(CBF_FIELDS, fields):
                    value = (_finite_float(field) if name in ('max_slack_seen', 'mean_solve_ms', 'max_solve_ms')
                             else _optional_count(field))
                    if value is not None and value >= 0:
                        stats[name] = value
                if stats:
                    out['cbf'] = stats
                if 'intervention_steps' in stats:
                    out['cbf_intv'] = stats['intervention_steps']
                if 'mean_solve_ms' in stats:
                    out['cbf_ms'] = stats['mean_solve_ms']
        elif key == 'CROSS':
            out['cross_mode'] = val
    return out


def parse_stream_gate_status(raw: str) -> Optional[Dict[str, Any]]:
    """Parse /stream_gate/status 1 Hz JSON published by stream_gate_node (#62)."""
    if not raw:
        return None
    try:
        data = json.loads(raw)
    except Exception:
        return None
    if not isinstance(data, dict):
        return None

    state_raw = str(data.get('state', 'UNKNOWN')).strip().upper()
    state = state_raw if state_raw in ('OPEN', 'BLOCKED') else 'UNKNOWN'
    sup_raw = str(data.get('supervisor_state', 'UNKNOWN')).strip().upper()
    sup = sup_raw if sup_raw in ('IDLE', 'ACTIVE') else 'UNKNOWN'
    hb_age = _finite_float(data.get('heartbeat_age_s'))

    streams = data.get('streams')
    cam = streams.get('camera') if isinstance(streams, dict) else None
    aud = streams.get('audio') if isinstance(streams, dict) else None
    cam_dict = cam if isinstance(cam, dict) else {}
    aud_dict = aud if isinstance(aud, dict) else {}

    return {
        'state': state,
        'supervisor_state': sup,
        'heartbeat_age_s': None if hb_age is None else round(hb_age, 3),
        'cam_fwd_msgs': _nonneg_int(cam_dict.get('forwarded_msgs')),
        'cam_fwd_bytes': _nonneg_int(cam_dict.get('forwarded_bytes')),
        'cam_drop_msgs': _nonneg_int(cam_dict.get('dropped_msgs')),
        'cam_drop_bytes': _nonneg_int(cam_dict.get('dropped_bytes')),
        'audio_fwd_msgs': _nonneg_int(aud_dict.get('forwarded_msgs')),
        'audio_fwd_bytes': _nonneg_int(aud_dict.get('forwarded_bytes')),
        'audio_drop_msgs': _nonneg_int(aud_dict.get('dropped_msgs')),
        'audio_drop_bytes': _nonneg_int(aud_dict.get('dropped_bytes')),
    }


def parse_onboard_yolo_status(raw: str) -> Optional[Dict[str, Any]]:
    """Parse /onboard_yolo/status 1 Hz JSON published by onboard_yolo_ncnn_node (#56)."""
    if not raw:
        return None
    try:
        data = json.loads(raw)
    except Exception:
        return None
    if not isinstance(data, dict):
        return None

    state_raw = str(data.get('state', 'UNKNOWN')).strip().upper()
    state = state_raw if state_raw in ('DISABLED', 'IDLE', 'ACTIVE') else 'UNKNOWN'
    reason = str(data.get('reason', '') or '').strip()
    rate_hz = _finite_float(data.get('rate_hz'))
    temp_c = _finite_float(data.get('temp_c'))
    hb_age = _finite_float(data.get('heartbeat_age_s'))

    lat = data.get('latency_ms')
    latency: Dict[str, Dict[str, float]] = {'last': {}, 'avg': {}}
    for kind, values in latency.items():
        group = lat.get(kind) if isinstance(lat, dict) else None
        if isinstance(group, dict):
            for stage in LATENCY_STAGES:
                ms = _finite_float(group.get(stage))
                if ms is not None and ms >= 0.0:
                    values[stage] = round(ms, 2)
    raw_drops = data.get('drops')
    drops = {}
    if isinstance(raw_drops, dict):
        for reason_key in DROP_REASONS:
            count = _optional_count(raw_drops.get(reason_key))
            if count is not None:
                drops[reason_key] = count

    return {
        'state': state,
        'reason': reason,
        'rate_hz': round(max(0.0, rate_hz), 2) if rate_hz is not None else 0.0,
        'temp_c': None if temp_c is None else round(temp_c, 2),
        'throttled': data.get('throttled') is True,
        'frames': _nonneg_int(data.get('frames')),
        'tracks': _nonneg_int(data.get('tracks')),
        'published': _nonneg_int(data.get('published')),
        'total_ms_avg': latency['avg'].get('total'),
        'latency_ms': latency,
        'drops': drops,
        'heartbeat_age_s': None if hb_age is None else round(hb_age, 3),
    }


def parse_semantic_cached_objects(
    raw: str,
    max_objects: int = 64,
    onboard_id_min: int = ONBOARD_MARKER_ID_MIN,
) -> Optional[List[Dict[str, Any]]]:
    """Parse /semantic_map/cached_objects JSON from Host semantic_map_node or RPi onboard YOLO."""
    if not raw:
        return None
    try:
        data = json.loads(raw)
    except Exception:
        return None
    if not isinstance(data, dict):
        return None
    objs = data.get('objects')
    if not isinstance(objs, list):
        return None

    out: List[Dict[str, Any]] = []
    for idx, obj in enumerate(objs):
        if len(out) >= max_objects:
            break
        if not isinstance(obj, dict):
            continue
        ox = _finite_float(obj.get('x'))
        oy = _finite_float(obj.get('y'))
        if ox is None or oy is None:
            continue
        cls_name = str(obj.get('class_name', 'obstacle') or 'obstacle').strip()
        raw_ch = obj.get('channel')
        if raw_ch in (1, 2):
            channel = int(raw_ch)
        else:
            is_ch2 = cls_name.lower() in ('person', 'gas_hazard', 'audio_distress')
            channel = 2 if is_ch2 else 1
        rad = _finite_float(obj.get('radius'))
        if rad is None or rad <= 0.0:
            rad = 0.55 if channel == 2 else 0.22
        conf = _finite_float(obj.get('conf'))
        conf_val = 1.0 if conf is None else max(0.0, min(1.0, conf))
        raw_mid = obj.get('marker_id')
        try:
            marker_id = int(raw_mid) if raw_mid is not None and not isinstance(raw_mid, bool) else (idx + 1)
        except (TypeError, ValueError, OverflowError):
            marker_id = idx + 1
        out.append({
            'marker_id': marker_id,
            'class_name': cls_name,
            'x': round(ox, 3),
            'y': round(oy, 3),
            'radius': round(rad, 3),
            'channel': channel,
            'conf': round(conf_val, 3),
            'hits': _nonneg_int(obj.get('hits', 1)),
            'low_confidence': bool(obj.get('low_confidence', False)),
            'source': 'onboard' if marker_id >= onboard_id_min else 'host',
        })
    return out


class SemanticTelemetryBuffer:
    """Separates Host persistent markers and RPi onboard failover tracks on /semantic_map/cached_objects."""

    def __init__(self, onboard_ttl_s: float = 6.5, max_objects: int = 64) -> None:
        self._onboard_ttl_s = max(0.5, float(onboard_ttl_s))
        self._max_objects = max(1, int(max_objects))
        self._host: List[Dict[str, Any]] = []
        self._onboard: List[Dict[str, Any]] = []
        self._onboard_ts: float = 0.0

    def ingest(self, raw: str, now_s: float) -> bool:
        parsed = parse_semantic_cached_objects(raw, max_objects=self._max_objects)
        if parsed is None:
            return False
        if not parsed:
            # Onboard YOLO only publishes non-empty track lists; empty list originates from Host clear/idle.
            self._host = []
            return True
        host_items = [o for o in parsed if o['source'] == 'host']
        onboard_items = [o for o in parsed if o['source'] == 'onboard']
        if host_items:
            self._host = host_items
        if onboard_items:
            self._onboard = onboard_items
            self._onboard_ts = now_s
        return True

    def snapshot(self, now_s: float) -> List[Dict[str, Any]]:
        if self._onboard and (now_s - self._onboard_ts) > self._onboard_ttl_s:
            self._onboard = []
        merged = list(self._host) + list(self._onboard)
        merged.sort(key=lambda o: int(o['marker_id']))
        return merged[: self._max_objects]


def extract_scan_points(
    msg: Any,
    rx: float,
    ry: float,
    ryaw: float,
    scan_downsample: int = 3,
    max_range_m: float = 3.5,
) -> Tuple[List[Dict[str, float]], float]:
    """Convert LaserScan ranges to world XY points with REP-117 (#57) and non-finite (#58/#63) guards."""
    if not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(ryaw)):
        return [], max_range_m
    ranges = getattr(msg, 'ranges', None)
    if ranges is None:
        return [], max_range_m
    n_rays = len(ranges)
    if n_rays == 0:
        return [], max_range_m
    angle_min = float(getattr(msg, 'angle_min', math.nan))
    angle_inc = float(getattr(msg, 'angle_increment', math.nan))
    if not scan_angles_finite_f32(n_rays, angle_min, angle_inc):
        return [], max_range_m

    limits = scan_range_limits(msg)
    if limits is None:
        r_min, r_max = 0.0, max_range_m
    else:
        r_min, r_max = limits[0], min(max_range_m, limits[1])

    downsample = max(1, int(scan_downsample))
    pts: List[Dict[str, float]] = []
    min_d = max_range_m
    for idx, raw_r in enumerate(ranges):
        r = float(raw_r)
        if math.isfinite(r) and r_min < r < r_max:
            if r < min_d:
                min_d = r
            if idx % downsample == 0:
                ang = ryaw + angle_min + idx * angle_inc
                wx = rx + r * math.cos(ang)
                wy = ry + r * math.sin(ang)
                if math.isfinite(wx) and math.isfinite(wy):
                    pts.append({'x': round(wx, 3), 'y': round(wy, 3)})
    return pts, min_d


def parse_urdf_dimensions(urdf_xml: str) -> Dict[str, object]:
    """Extract basic top-down footprint dimensions from /robot_description URDF XML."""
    info: Dict[str, object] = {
        'loaded': False,
        'name': 'turtlebot3_burger',
        'length': 0.138,
        'width': 0.178,
        'wheel_sep': 0.160,
        'scan_x': -0.032,
    }
    try:
        root = ET.fromstring(urdf_xml)
        if root.tag != 'robot':
            return info
        if root.attrib.get('name'):
            info['name'] = root.attrib['name']
        for joint in root.findall('joint'):
            jname = joint.attrib.get('name', '').lower()
            origin = joint.find('origin')
            if origin is None or 'xyz' not in origin.attrib:
                continue
            xyz_raw = origin.attrib['xyz'].split()[:3]
            if 'scan' in jname and xyz_raw:
                scan_x = _finite_float(xyz_raw[0])
                if scan_x is not None:
                    info['scan_x'] = scan_x
            elif 'wheel_left' in jname and len(xyz_raw) >= 2:
                wheel_y = _parse_positive_finite(xyz_raw[1])
                if wheel_y is not None and math.isfinite(wheel_y * 2.0):
                    info['wheel_sep'] = round(wheel_y * 2.0, 4)
        for link in root.findall('link'):
            if 'base_link' in link.attrib.get('name', '').lower():
                box = link.find('.//collision/geometry/box')
                if box is None:
                    box = link.find('.//visual/geometry/box')
                if box is not None and 'size' in box.attrib:
                    sz_raw = box.attrib['size'].split()[:3]
                    if len(sz_raw) >= 2:
                        length = _parse_positive_finite(sz_raw[0])
                        width = _parse_positive_finite(sz_raw[1])
                        if length is not None:
                            info['length'] = length
                        if width is not None:
                            info['width'] = width
        info['loaded'] = True
    except (ET.ParseError, ValueError, LookupError):
        pass
    return info


class WebTelemetryNode(Node):
    """ROS 2 Humble telemetry + YOLO26n MJPEG + Web D-Pad teleop bridge."""

    def __init__(self, **node_kwargs: Any):
        super().__init__('web_telemetry_node', **node_kwargs)

        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8080)
        self.declare_parameter('auth_token', '')
        self.declare_parameter('publish_hz', 10.0)
        self.declare_parameter('jpeg_quality', 75)
        self.declare_parameter('scan_downsample', 3)
        self.declare_parameter('alert_hold_sec', 5.0)
        self.declare_parameter('teleop_timeout_sec', 0.20)
        self.declare_parameter('html_path', '')
        self.declare_parameter('auto_launch_stack', True)
        self.declare_parameter('auto_launch_cartographer', True)
        self.declare_parameter('whisper_device', 'cuda')

        self.bind_host = str(self.get_parameter('host').value)
        self.bind_port = int(self.get_parameter('port').value)
        self.auth_token = str(self.get_parameter('auth_token').value).strip()
        if self.bind_host not in _LOOPBACK_HOSTS and not self.auth_token:
            self.get_logger().warning(
                f'Binding to non-loopback {self.bind_host} with empty auth_token: any client that can reach '
                'this host may POST /api/teleop and /api/heartbeat. Set the auth_token parameter to require '
                'the X-Auth-Token header.'
            )
        self.publish_hz = max(1.0, float(self.get_parameter('publish_hz').value))
        self.jpeg_quality = max(30, min(95, int(self.get_parameter('jpeg_quality').value)))
        self.scan_downsample = max(1, int(self.get_parameter('scan_downsample').value))
        self.alert_hold_sec = float(self.get_parameter('alert_hold_sec').value)
        self.teleop_timeout_sec = float(self.get_parameter('teleop_timeout_sec').value)

        html_override = str(self.get_parameter('html_path').value).strip()
        if html_override and os.path.isfile(html_override):
            self.html_path = html_override
        else:
            self.html_path = resolve_html_path()

        self._lock = threading.Lock()
        self._http_stop = threading.Event()
        self._start_time = time.monotonic()
        self._state: Dict[str, Any] = {
            'state': 'UNKNOWN',
            'fault': 'NONE',
            'route_hold': '',
            'stack': 0,
            'cbf_intv': 0,
            'cbf_ms': 0.0,
            'cbf': None,
            'loop_hz': self.publish_hz,
            'robot': {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'v': 0.0, 'w': 0.0},
            'trail': [],
            'scan_pts': [],
            'min_lidar': 3.5,
            'scan_has_return': False,
            'gas': 0.0,
            'gas_sensor_ok': None,
            'gas_voltage': None,
            'gas_rs_ro': None,
            'dyn_tracks': 0,
            'cross_mode': 'NONE',
            'yolo_count': 0,
            'yolo_fps': 0.0,
            'victim_alert': '',
            'audio_alert': '',
            'map_meta': {'rev': 0, 'width': 0, 'height': 0, 'resolution': 0.05, 'origin_x': 0.0, 'origin_y': 0.0},
            'robot_model': {
                'loaded': False,
                'name': 'turtlebot3_burger',
                'length': 0.138,
                'width': 0.178,
                'wheel_sep': 0.160,
                'scan_x': -0.032,
            },
            'stream_gate': {
                'state': 'UNKNOWN',
                'supervisor_state': 'UNKNOWN',
                'heartbeat_age_s': None,
                'cam_fwd_msgs': 0,
                'cam_fwd_bytes': 0,
                'cam_drop_msgs': 0,
                'cam_drop_bytes': 0,
                'audio_fwd_msgs': 0,
                'audio_fwd_bytes': 0,
                'audio_drop_msgs': 0,
                'audio_drop_bytes': 0,
            },
            'onboard_yolo': {
                'state': 'UNKNOWN',
                'reason': '',
                'rate_hz': 0.0,
                'temp_c': None,
                'throttled': False,
                'frames': 0,
                'tracks': 0,
                'published': 0,
                'total_ms_avg': None,
                'latency_ms': {'last': {}, 'avg': {}},
                'drops': {},
                'heartbeat_age_s': None,
            },
            'semantic_objects': [],
        }
        self._semantic_buf = SemanticTelemetryBuffer(onboard_ttl_s=6.5, max_objects=64)
        self._victim_alert_until = 0.0
        self._audio_alert_until = 0.0
        self._event_queue: Deque[Tuple[int, Dict[str, str]]] = deque(maxlen=64)
        self._event_seq: int = 0
        self._trail_seq: int = 0
        self._placeholder_jpeg = self._make_placeholder_jpeg()
        self._latest_jpeg = self._placeholder_jpeg
        self._latest_map_png: Optional[bytes] = None
        self._map_rev: int = 0
        self._frame_times: List[float] = []

        self._teleop_active = False
        self._teleop_last_ts = 0.0
        self._heartbeat_enabled = True
        self._heartbeat_seq = 0
        self._managed_procs: List[subprocess.Popen] = []
        self._last_rx: Dict[str, float] = {}
        self._last_pose_rx: Optional[float] = None

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub_teleop = self.create_publisher(Twist, '/cmd_vel_remote', 10)
        self.pub_enable_hb = self.create_publisher(Bool, '/host/enable_heartbeat', 10)
        self.create_timer(0.05, self._teleop_watchdog)

        self.create_subscription(Odometry, '/odom', self._cb_odom, qos_sensor)
        self.create_subscription(LaserScan, '/scan', self._cb_scan, qos_sensor)
        self.create_subscription(Twist, '/cmd_vel', self._cb_cmd_vel, 10)
        self.create_subscription(Header, '/heartbeat', self._cb_heartbeat, qos_reliable)
        self.create_subscription(Float32, '/gas/level', self._cb_gas, 10)
        self.create_subscription(Bool, '/gas/sensor_ok', self._cb_gas_sensor_ok, 10)
        self.create_subscription(Float32, '/gas/voltage', self._cb_gas_voltage, 10)
        self.create_subscription(Float32, '/gas/rs_ro', self._cb_gas_rs_ro, 10)
        self.create_subscription(String, '/recovery/status', self._cb_status, 10)
        self.create_subscription(Bool, '/blackbox/trigger', self._cb_blackbox_trigger, 10)
        self.create_subscription(Bool, '/aruco/dock_trigger', self._cb_dock_trigger, 10)
        self.create_subscription(Bool, '/aruco/dock_complete', self._cb_dock_complete, 10)
        self.create_subscription(Image, '/detection/image', self._cb_detection_image, qos_sensor)
        self.create_subscription(String, '/detection/objects', self._cb_detection_objects, 10)
        self.create_subscription(String, '/disaster/victim_alert', self._cb_victim_alert, 10)
        self.create_subscription(String, '/disaster/audio_alert', self._cb_audio_alert, 10)
        self.create_subscription(String, '/stream_gate/status', self._cb_stream_gate_status, qos_reliable)
        self.create_subscription(String, '/onboard_yolo/status', self._cb_onboard_yolo_status, qos_reliable)
        self.create_subscription(String, '/semantic_map/cached_objects', self._cb_semantic_objects, qos_reliable)

        qos_latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_map_volatile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._cb_map, qos_map_volatile)
        self.create_subscription(String, '/robot_description', self._cb_robot_description, qos_latched)

        self._http_server = self._start_http_server()
        if bool(self.get_parameter('auto_launch_stack').value):
            threading.Thread(target=self._auto_launch_companion_nodes, daemon=True).start()
        self.get_logger().info(
            f'Web Telemetry HUD running at http://localhost:{self.bind_port} '
            f'(bound {self.bind_host}:{self.bind_port}, teleop -> /cmd_vel_remote)'
        )

    @staticmethod
    def _make_placeholder_jpeg() -> bytes:
        img = np.zeros((360, 640, 3), dtype=np.uint8)
        img[:] = (18, 10, 6)
        cv2.putText(
            img,
            'WAITING FOR /detection/image (YOLO26n)...',
            (72, 185),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (248, 189, 56),
            2,
            cv2.LINE_AA,
        )
        ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return buf.tobytes() if ok else b''

    def _auto_launch_companion_nodes(self):
        """Start host_ai_pipeline, semantic_map_node, and Cartographer if not already running."""
        if self._http_stop.wait(0.8) or not rclpy.ok():  # allow ROS graph discovery to settle
            return
        try:
            active_nodes = set(self.get_node_names())
        except Exception:
            active_nodes = set()

        use_sim = 'true' if bool(self.get_parameter('use_sim_time').value) else 'false'
        whisper_dev = str(self.get_parameter('whisper_device').value)

        if 'host_ai_pipeline' not in active_nodes:
            cmd = [
                'ros2', 'launch', 'disaster_recovery', 'host_station.launch.py',
                'use_web_hud:=false',
                'show_window:=false',
                'use_rviz:=false',
                f'use_sim_time:={use_sim}',
                'whisper_model_size:=base',
                f'whisper_device:={whisper_dev}',
                'whisper_compute_type:=int8',
            ]
            try:
                p = subprocess.Popen(cmd, start_new_session=True)
                self._managed_procs.append(p)
                self.get_logger().info('Auto-launched host_station (YOLO26n + Whisper + Heartbeat + SemanticMap)')
            except Exception as exc:
                self.get_logger().warn(f'Failed to auto-launch host_station: {exc}')

        if bool(self.get_parameter('auto_launch_cartographer').value) and 'cartographer_node' not in active_nodes:
            env = os.environ.copy()
            env.setdefault('TURTLEBOT3_MODEL', 'burger')
            cmd_carto = [
                'ros2', 'launch', 'turtlebot3_cartographer', 'cartographer.launch.py',
                f'use_sim_time:={use_sim}',
                'use_rviz:=false',
            ]
            try:
                p_c = subprocess.Popen(cmd_carto, env=env, start_new_session=True,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._managed_procs.append(p_c)
                self.get_logger().info('Auto-launched turtlebot3_cartographer (/map SLAM)')
            except Exception as exc:
                self.get_logger().debug(f'Cartographer auto-launch skipped: {exc}')

    def _append_event_locked(self, payload: Dict[str, str]) -> None:
        """Queue one SSE event. Caller must hold self._lock (threading.Lock is not reentrant)."""
        self._event_seq += 1
        self._event_queue.append((self._event_seq, payload))

    def current_event_seq(self) -> int:
        with self._lock:
            return self._event_seq

    def pending_events_after(self, last_sent_seq: int) -> List[Tuple[int, Dict[str, str]]]:
        """Copy (not consume) queued events newer than last_sent_seq, in order."""
        with self._lock:
            return [(seq, ev) for seq, ev in self._event_queue if seq > last_sent_seq]

    def set_heartbeat_enabled(self, enable: bool):
        """Request host heartbeat publication. Actual Header reception is tracked separately."""
        flag = bool(enable)
        msg = Bool()
        msg.data = flag
        self.pub_enable_hb.publish(msg)
        with self._lock:
            self._heartbeat_enabled = flag
            self._heartbeat_seq += 1
            event_msg = ('하트비트 차단 요청 (/host/enable_heartbeat=False)' if not flag
                         else '하트비트 재개 요청 (/host/enable_heartbeat=True)')
            self._append_event_locked({
                'msg': event_msg,
                'tone': 'rose' if not flag else 'emerald',
            })

    def publish_teleop(self, v: float, w: float):
        """Clamp and publish web D-Pad command to /cmd_vel_remote."""
        v_num = float(v)
        w_num = float(w)
        v_safe = max(-0.22, min(0.22, v_num)) if math.isfinite(v_num) else 0.0
        w_safe = max(-1.82, min(1.82, w_num)) if math.isfinite(w_num) else 0.0
        msg = Twist()
        msg.linear.x = v_safe
        msg.angular.z = w_safe
        self.pub_teleop.publish(msg)
        with self._lock:
            self._teleop_last_ts = time.monotonic()
            self._teleop_active = (abs(v_safe) > 1e-4 or abs(w_safe) > 1e-4)

    def _teleop_watchdog(self):
        """Dead-man safety switch: stop robot if browser disconnects while holding a key."""
        should_stop = False
        with self._lock:
            if self._teleop_active and (time.monotonic() - self._teleop_last_ts) > self.teleop_timeout_sec:
                self._teleop_active = False
                should_stop = True
        if should_stop:
            self.pub_teleop.publish(Twist())

    def _cb_odom(self, msg: Odometry):
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
        if not _usable_pose(px, py, yaw):
            return
        with self._lock:
            self._last_rx['/odom'] = time.monotonic()
            self._last_pose_rx = self._last_rx['/odom']
            robot = self._state['robot']
            robot['x'] = px
            robot['y'] = py
            robot['yaw'] = yaw
            trail: List[Dict[str, Any]] = self._state['trail']
            if not trail or math.hypot(px - trail[-1]['x'], py - trail[-1]['y']) > 0.06:
                self._trail_seq += 1
                trail.append({'x': round(px, 3), 'y': round(py, 3), 'seq': self._trail_seq})
                if len(trail) > 300:
                    del trail[0]

    def _cb_cmd_vel(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        with self._lock:
            self._last_rx['/cmd_vel'] = time.monotonic()
            self._state['robot']['v'] = v
            self._state['robot']['w'] = w

    def _cb_heartbeat(self, _msg: Header):
        # The browser's last enable request is not proof that a Header has arrived.
        with self._lock:
            self._last_rx['/heartbeat'] = time.monotonic()

    def _cb_gas_sensor_ok(self, msg: Bool):
        with self._lock:
            self._last_rx['/gas/sensor_ok'] = time.monotonic()
            self._state['gas_sensor_ok'] = msg.data
            if not msg.data:
                # A later successful I2C read must not resurrect a pre-fault measurement.
                for topic in ('/gas/level', '/gas/voltage', '/gas/rs_ro'):
                    self._last_rx.pop(topic, None)

    def _store_gas_sample(self, topic: str, key: str, msg: Float32):
        val = float(msg.data)
        if not math.isfinite(val) or val < 0.0 or (topic == '/gas/level' and val > 1.0):
            return
        with self._lock:
            self._last_rx[topic] = time.monotonic()
            self._state[key] = val

    def _cb_gas(self, msg: Float32):
        self._store_gas_sample('/gas/level', 'gas', msg)

    def _cb_gas_voltage(self, msg: Float32):
        self._store_gas_sample('/gas/voltage', 'gas_voltage', msg)

    def _cb_gas_rs_ro(self, msg: Float32):
        self._store_gas_sample('/gas/rs_ro', 'gas_rs_ro', msg)

    def _cb_blackbox_trigger(self, msg: Bool):
        with self._lock:
            self._append_event_locked({
                'msg': '블랙박스 기록 요청' if msg.data else '블랙박스 중지 요청', 'tone': 'sky',
            })

    def _cb_dock_trigger(self, msg: Bool):
        with self._lock:
            self._append_event_locked({
                'msg': 'ArUco 도킹 시작 요청' if msg.data else 'ArUco 도킹 취소 요청', 'tone': 'sky',
            })

    def _cb_dock_complete(self, msg: Bool):
        # Both visual alignment and search timeout can emit true. Only the controller owns STATE.
        if msg.data:
            with self._lock:
                self._append_event_locked({'msg': 'ArUco 도킹 완료 신호 수신', 'tone': 'sky'})

    def _cb_scan(self, msg: LaserScan):
        with self._lock:
            rx = float(self._state['robot']['x'])
            ry = float(self._state['robot']['y'])
            ryaw = float(self._state['robot']['yaw'])

        pts, min_d = extract_scan_points(
            msg,
            rx,
            ry,
            ryaw,
            scan_downsample=self.scan_downsample,
            max_range_m=3.5,
        )
        with self._lock:
            self._last_rx['/scan'] = time.monotonic()
            self._state['scan_pts'] = pts
            self._state['scan_has_return'] = min_d < 3.5
            self._state['min_lidar'] = round(min_d, 3)

    def _cb_status(self, msg: String):
        parsed = parse_recovery_status(msg.data)
        if 'state' not in parsed:
            return
        with self._lock:
            self._last_rx['/recovery/status'] = time.monotonic()
            prev_state = self._state.get('state')
            prev_hold = self._state.get('route_hold', '')
            hold = parsed.get('route_hold', '')
            # Each status is a complete snapshot. In particular, CBF is optional.
            pose = parsed.pop('pose', None)
            self._state.update(fault='', stack=0, cbf=None, cbf_intv=0, cbf_ms=0.0, dyn_tracks=0, cross_mode='NONE',
                               route_hold=hold)
            self._state.update(parsed)
            if pose is not None:
                px, py, pth = pose
                self._last_pose_rx = self._last_rx['/recovery/status']
                self._state['robot']['x'] = px
                self._state['robot']['y'] = py
                self._state['robot']['yaw'] = pth
            if parsed['state'] != prev_state:
                self._append_event_locked({
                    'msg': f"상태 전환 → {parsed['state']} ({self._state['fault'] or 'NONE'})",
                    'tone': 'amber' if self._state['fault'] not in ('', 'NONE') else 'sky',
                })
            # The recovery state need not change while the robot is waiting. Use the HUD's existing event stream.
            if hold != prev_hold:
                self._append_event_locked({
                    'msg': f"{ROUTE_REASONS[hold]} ({hold})" if hold else '위치 확인 대기 해제',
                    'tone': 'amber' if hold else 'sky',
                })

    def _cb_detection_objects(self, msg: String):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict) or not isinstance(data.get('detections'), list):
            return
        with self._lock:
            now = time.monotonic()
            if not self._gate_blocked_locked(now):
                self._last_rx['/detection/objects'] = now
                self._state['yolo_count'] = len(data['detections'])

    def _cb_victim_alert(self, msg: String):
        now = time.monotonic()
        with self._lock:
            self._state['victim_alert'] = msg.data
            self._victim_alert_until = now + self.alert_hold_sec
            self._append_event_locked({'msg': msg.data, 'tone': 'rose'})

    def _cb_audio_alert(self, msg: String):
        now = time.monotonic()
        with self._lock:
            self._state['audio_alert'] = msg.data
            self._audio_alert_until = now + self.alert_hold_sec
            self._append_event_locked({'msg': msg.data, 'tone': 'rose'})

    def _cb_stream_gate_status(self, msg: String):
        parsed = parse_stream_gate_status(msg.data)
        if parsed is None or parsed['state'] == 'UNKNOWN':
            return
        now = time.monotonic()
        with self._lock:
            prev_sg = self._state.get('stream_gate')
            prev_state = prev_sg.get('state') if isinstance(prev_sg, dict) else None
            self._state['stream_gate'] = parsed
            self._last_rx['/stream_gate/status'] = now
            new_state = parsed['state']
            if new_state == 'BLOCKED':
                self._last_rx.pop('/detection/image', None)
                self._last_rx.pop('/detection/objects', None)
                self._frame_times.clear()
                self._latest_jpeg = self._placeholder_jpeg
            if prev_state in ('OPEN', 'BLOCKED') and new_state != prev_state:
                self._append_event_locked({
                    'msg': (
                        'Wi-Fi 게이트 차단 (BLOCKED · 영상/음성 송신 중단)'
                        if new_state == 'BLOCKED'
                        else 'Wi-Fi 게이트 개방 (OPEN · 영상/음성 송신 재개)'
                    ),
                    'tone': 'amber' if new_state == 'BLOCKED' else 'emerald',
                })

    def _cb_onboard_yolo_status(self, msg: String):
        parsed = parse_onboard_yolo_status(msg.data)
        if parsed is None or parsed['state'] == 'UNKNOWN':
            return
        now = time.monotonic()
        with self._lock:
            prev_ob = self._state.get('onboard_yolo')
            prev_state = prev_ob.get('state') if isinstance(prev_ob, dict) else None
            prev_throt = bool(prev_ob.get('throttled', False)) if isinstance(prev_ob, dict) else False
            self._state['onboard_yolo'] = parsed
            self._last_rx['/onboard_yolo/status'] = now
            new_state = parsed['state']
            if prev_state in ('DISABLED', 'IDLE', 'ACTIVE') and new_state != prev_state:
                tone = 'amber' if new_state == 'ACTIVE' else ('rose' if new_state == 'DISABLED' else 'sky')
                detail = f" ({parsed['reason']})" if new_state == 'DISABLED' and parsed['reason'] else ''
                self._append_event_locked({
                    'msg': f'온보드 YOLO 상태 전환 → {new_state}{detail}',
                    'tone': tone,
                })
            elif not prev_throt and parsed['throttled']:
                temp = parsed['temp_c']
                t_str = f'{temp:.1f}°C' if temp is not None else '고온'
                self._append_event_locked({
                    'msg': f'온보드 YOLO 열 스로틀 발동 ({t_str} → {parsed["rate_hz"]:.1f} Hz)',
                    'tone': 'amber',
                })

    def _cb_semantic_objects(self, msg: String):
        now = time.monotonic()
        with self._lock:
            self._semantic_buf.ingest(msg.data, now)

    def _cb_detection_image(self, msg: Image):
        try:
            if msg.encoding not in ('bgr8', 'rgb8', 'mono8') or not msg.width or not msg.height:
                return
            channels = 1 if msg.encoding == 'mono8' else 3
            row_bytes = msg.width * channels
            stride = msg.step or row_bytes
            if stride < row_bytes or len(msg.data) < msg.height * stride:
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8, count=msg.height * stride)
            frame: np.ndarray = arr.reshape(msg.height, stride)[:, :row_bytes]
            if channels == 3:
                frame = frame.reshape(msg.height, msg.width, channels)
            if msg.encoding == 'rgb8':
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if not ok:
                return
            now = time.monotonic()
            with self._lock:
                if self._gate_blocked_locked(now):
                    return
                self._last_rx['/detection/image'] = now
                self._latest_jpeg = buf.tobytes()
                self._frame_times.append(now)
                cutoff = now - 2.0
                self._frame_times = [t for t in self._frame_times if t >= cutoff]
                if len(self._frame_times) >= 2:
                    dt = self._frame_times[-1] - self._frame_times[0]
                    self._state['yolo_fps'] = round((len(self._frame_times) - 1) / max(0.05, dt), 1)
                else:
                    self._state['yolo_fps'] = 0.0
        except Exception as exc:
            self.get_logger().debug(f'Image encode error: {exc}')

    def _fresh_locked(self, topic: str, now: float) -> bool:
        stamp = self._last_rx.get(topic)
        return stamp is not None and now - stamp < TOPIC_TIMEOUTS_S[topic]

    def _gate_blocked_locked(self, now: float) -> bool:
        return self._state['stream_gate']['state'] == 'BLOCKED' and self._fresh_locked('/stream_gate/status', now)

    def snapshot_json(self) -> str:
        # Graph queries run before lock acquisition so discovery storms cannot block ROS callbacks.
        whisper_online = self.count_publishers('/disaster/audio_alert') > 0
        yolo_pub_online = self.count_publishers('/detection/image') > 0
        with self._lock:
            now = time.monotonic()
            if now > self._victim_alert_until:
                self._state['victim_alert'] = ''
            if now > self._audio_alert_until:
                self._state['audio_alert'] = ''
            topics = {
                name: {
                    'age_s': round(now - self._last_rx[name], 3) if name in self._last_rx else None,
                    'online': self._fresh_locked(name, now),
                } for name in TOPIC_TIMEOUTS_S
            }
            payload = dict(self._state)
            payload['topics'] = topics
            payload['semantic_objects'] = self._semantic_buf.snapshot(now)
            payload['uptime_s'] = round(now - self._start_time, 1)
            status_online = topics['/recovery/status']['online']
            payload['robot_online'] = status_online or topics['/odom']['online']
            last_robot_rx = max((self._last_rx[k] for k in ('/odom', '/recovery/status') if k in self._last_rx),
                                default=None)
            payload['robot_ever_seen'] = last_robot_rx is not None
            payload['last_rx_age_s'] = round(now - last_robot_rx, 1) if last_robot_rx is not None else -1.0
            payload['pose_online'] = (
                self._last_pose_rx is not None and now - self._last_pose_rx < TOPIC_TIMEOUTS_S['/odom']
            )
            if not status_online:
                payload.update(cbf=None, cbf_intv=0, cbf_ms=0.0, route_hold='')
            for name, key in (('/gas/sensor_ok', 'gas_sensor_ok'), ('/gas/voltage', 'gas_voltage'),
                              ('/gas/rs_ro', 'gas_rs_ro')):
                if not topics[name]['online']:
                    payload[key] = None
            payload['whisper_online'] = whisper_online
            payload['yolo_publisher_online'] = yolo_pub_online
            payload['yolo_online'] = topics['/detection/image']['online']
            if not payload['yolo_online']:
                payload['yolo_fps'] = 0.0
            if not topics['/detection/objects']['online']:
                payload['yolo_count'] = 0
            payload['stream_gate_online'] = topics['/stream_gate/status']['online']
            payload['onboard_yolo_online'] = topics['/onboard_yolo/status']['online']
            payload['heartbeat_enabled'] = self._heartbeat_enabled
            payload['heartbeat_seq'] = self._heartbeat_seq
            return json.dumps(payload, separators=(',', ':'), allow_nan=False)

    def _cb_map(self, msg: OccupancyGrid):
        try:
            w = int(msg.info.width)
            h = int(msg.info.height)
            if w <= 0 or h <= 0 or len(msg.data) < w * h:
                return
            grid = np.asarray(msg.data[:w * h], dtype=np.int16).reshape((h, w))
            # BGR image: unknown=#0b0b0e, free=#2d3039 (SLAM gray), occupied=#f4f4f5
            img = np.empty((h, w, 3), dtype=np.uint8)
            img[:] = (14, 11, 11)
            free_mask = (grid >= 0) & (grid < 50)
            occ_mask = grid >= 50
            img[free_mask] = (57, 48, 45)
            img[occ_mask] = (245, 244, 244)
            img_flipped = np.flipud(img)
            ok, buf = cv2.imencode('.png', img_flipped)
            if not ok:
                return
            res = float(msg.info.resolution)
            ox = float(msg.info.origin.position.x)
            oy = float(msg.info.origin.position.y)
            if not (math.isfinite(res) and res > 0.0 and math.isfinite(ox) and math.isfinite(oy)):
                return
            with self._lock:
                self._map_rev += 1
                self._latest_map_png = buf.tobytes()
                self._state['map_meta'] = {
                    'rev': self._map_rev,
                    'width': w,
                    'height': h,
                    'resolution': res,
                    'origin_x': ox,
                    'origin_y': oy,
                }
        except Exception as exc:
            self.get_logger().debug(f'Map encode error: {exc}')

    def _cb_robot_description(self, msg: String):
        if not msg.data:
            return
        parsed = parse_urdf_dimensions(msg.data)
        if not parsed['loaded']:
            return
        length_raw = parsed.get('length')
        width_raw = parsed.get('width')
        length_mm = length_raw * 1000 if isinstance(length_raw, (int, float)) else 0.0
        width_mm = width_raw * 1000 if isinstance(width_raw, (int, float)) else 0.0
        with self._lock:
            self._state['robot_model'] = parsed
            self._append_event_locked({
                'msg': f"URDF 로드 완료: {parsed.get('name')} ({length_mm:.0f}×{width_mm:.0f} mm)",
                'tone': 'emerald',
            })

    def get_latest_map_png(self) -> bytes:
        with self._lock:
            return self._latest_map_png or b''

    def get_latest_jpeg(self) -> bytes:
        with self._lock:
            if not self._fresh_locked('/detection/image', time.monotonic()):
                return self._placeholder_jpeg
            return self._latest_jpeg

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class TelemetryHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def _request_authorized(self) -> bool:
                if not node.auth_token:
                    return True
                provided = self.headers.get('X-Auth-Token', '')
                return hmac.compare_digest(node.auth_token.encode('utf-8'), provided.encode('utf-8'))

            def _send_json_error(self, status: int, message: str) -> None:
                body = json.dumps({'error': message}).encode('utf-8')
                self.send_response(status)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                if self.path == '/api/teleop':
                    if not self._request_authorized():
                        self._send_json_error(401, 'unauthorized')
                        return
                    try:
                        length = int(self.headers.get('Content-Length', '0'))
                        raw = self.rfile.read(min(length, 1024))
                        data = json.loads(raw.decode('utf-8'))
                        node.publish_teleop(float(data.get('v', 0.0)), float(data.get('w', 0.0)))
                        self.send_response(204)
                        self.end_headers()
                    except Exception:
                        self.send_error(400, 'Invalid teleop payload')
                    return
                if self.path == '/api/heartbeat':
                    if not self._request_authorized():
                        self._send_json_error(401, 'unauthorized')
                        return
                    try:
                        length = int(self.headers.get('Content-Length', '0'))
                        raw = self.rfile.read(min(length, 1024))
                        data = json.loads(raw.decode('utf-8'))
                        node.set_heartbeat_enabled(bool(data.get('enable', True)))
                        self.send_response(204)
                        self.end_headers()
                    except Exception:
                        self.send_error(400, 'Invalid heartbeat payload')
                    return
                self.send_error(404, 'Not Found')

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    try:
                        with open(node.html_path, 'rb') as f:
                            body = f.read()
                        self.send_response(200)
                        self.send_header('Content-Type', 'text/html; charset=utf-8')
                        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
                        self.send_header('Content-Length', str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                    except OSError as err:
                        self.send_error(500, f'HUD HTML not found: {err}')
                    return

                if self.path == '/hud.css':
                    css_path = os.path.join(os.path.dirname(node.html_path), 'hud.css')
                    try:
                        with open(css_path, 'rb') as f:
                            body = f.read()
                        self.send_response(200)
                        self.send_header('Content-Type', 'text/css; charset=utf-8')
                        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
                        self.send_header('Content-Length', str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                    except FileNotFoundError:
                        self.send_error(404, 'HUD CSS not found')
                    except OSError as err:
                        self.send_error(500, f'HUD CSS read failed: {err}')
                    return

                if self.path == '/api/events':
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/event-stream')
                    self.send_header('Cache-Control', 'no-cache')
                    # The response lasts for the stream's lifetime. Do not await another request on shutdown.
                    self.send_header('Connection', 'close')
                    self.end_headers()
                    period = 1.0 / node.publish_hz
                    # Cursor starts at the queue head so reconnects do not replay stale events.
                    last_event_seq = node.current_event_seq()
                    try:
                        while not node._http_stop.is_set() and rclpy.ok():
                            try:
                                data = node.snapshot_json()
                            except (ValueError, TypeError) as exc:
                                node.get_logger().warning(f'SSE snapshot serialization skipped: {exc}')
                                node._http_stop.wait(period)
                                continue
                            except RuntimeError:
                                # Context shutdown can race a ROS graph query already in progress.
                                if node._http_stop.is_set() or not rclpy.ok():
                                    break
                                raise
                            self.wfile.write(f'data: {data}\n\n'.encode('utf-8'))
                            for seq, ev in node.pending_events_after(last_event_seq):
                                ev_line = json.dumps({'new_event': ev}, separators=(',', ':'))
                                self.wfile.write(f'data: {ev_line}\n\n'.encode('utf-8'))
                                last_event_seq = seq
                            self.wfile.flush()
                            node._http_stop.wait(period)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                if self.path.startswith('/api/map.png'):
                    png = node.get_latest_map_png()
                    if not png:
                        self.send_response(204)
                        self.send_header('Content-Length', '0')
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/png')
                    self.send_header('Cache-Control', 'no-cache')
                    self.send_header('Content-Length', str(len(png)))
                    self.end_headers()
                    self.wfile.write(png)
                    return

                if self.path == '/video/yolo':
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    try:
                        while not node._http_stop.is_set() and rclpy.ok():
                            jpg = node.get_latest_jpeg()
                            if jpg:
                                header = (
                                    b'--frame\r\n'
                                    b'Content-Type: image/jpeg\r\n'
                                    + f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii')
                                )
                                self.wfile.write(header + jpg + b'\r\n')
                                self.wfile.flush()
                            node._http_stop.wait(0.067)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                self.send_error(404, 'Not Found')

        server = ThreadingHTTPServer((self.bind_host, self.bind_port), TelemetryHandler)
        self.bind_port = server.server_port  # port:=0 asks the OS for a free port
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self):
        self._http_stop.set()
        for p in getattr(self, '_managed_procs', []):
            try:
                if p.poll() is None:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except Exception:
                pass
        try:
            if rclpy.ok():
                self.pub_teleop.publish(Twist())
        finally:
            if self._http_server is not None:
                self._http_server.shutdown()
                self._http_server.server_close()
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
