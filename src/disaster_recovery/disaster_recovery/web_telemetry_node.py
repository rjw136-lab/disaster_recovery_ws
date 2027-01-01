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
  - GET  /view3d.js   -> the view from behind the robot
  - GET  /api/map.png, /api/walls.json    -> the map as a smooth picture and as wall outlines (?rev=)
  - GET  /api/floor/<i>_<j>.webp          -> 4 m x 4 m of the photographed floor
  - GET  /api/pins/<id>.jpg               -> a picture taken on the way
  - GET  /api/camera.json, /api/shape.bin, /api/shape.jpg -> the present picture and its depth (with depth_url)
  - GET  /api/events  -> 10 Hz Server-Sent Events (SSE) JSON stream
  - GET  /video/yolo  -> MJPEG stream of /detection/image at the source rate. As a WebSocket, for the page: while the GPU
                         server (drive_view_url) names what it sees, the photo itself and before it, as text, its boxes
  - GET  /video/drive -> WebSocket: JPEG pictures of the view from behind, drawn by the GPU server (drive_view_url)
  - POST /api/teleop  -> {"v": float, "w": float} clamped to the web command limits
  - POST /api/heartbeat -> {"enable": bool}
  - POST /api/reset_scene -> {"target": "ai" or "photos"}: preserve the map and trail
  - POST /api/drive_view -> {"turn": rad, "tilt": rad, "dist": m}: where the viewer of /video/drive stands
"""

import contextlib
import hmac
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from collections import OrderedDict, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import Bool, Float32, Header, String

from disaster_recovery.camera_mount import default_mount_path, load_camera_mount
from disaster_recovery.drive_view import DriveView, PeopleSeen, boxes_now, on_the_map, person_text, way_ahead
from disaster_recovery.map_alignment import (
    ROBOT_CLOCK_LUA,
    Pose2D,
    PoseHistory,
    apply_pose,
    map_was_replaced,
    map_with_true_lidar,
)
from disaster_recovery.picture_socket import send_pictures
from disaster_recovery.recovery_math import quaternion_to_yaw
from disaster_recovery.recovery_types import _POSE_ABS_LIMIT_M
from disaster_recovery.scan_points import Ghosts, nearest_of_each, points_on_the_way, read_scan
from disaster_recovery.scene_worker import DepthClient, SceneWorker

ONBOARD_MARKER_ID_MIN = 90000
_LOOPBACK_HOSTS = ('127.0.0.1', 'localhost', '::1')
HUD_HTML_FILENAME = 'phase4_telemetry_hud.html'
_PAGE_FILES = {'/hud.css': ('hud.css', 'text/css'), '/view3d.js': ('view3d.js', 'text/javascript')}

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


def resolve_config_dir() -> str:
    """The folder with the map settings, next to this file in the source tree or installed."""
    here = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config'))
    if os.path.isfile(os.path.join(here, ROBOT_CLOCK_LUA)):
        return here
    return os.path.join(get_package_share_directory('disaster_recovery'), 'config')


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
        last_seen = _finite_float(obj.get('last_seen_s'))
        out.append({
            **({} if last_seen is None else {'last_seen_s': last_seen}),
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
        self._display: Optional[List[Dict[str, Any]]] = None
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

    def ingest_display(self, raw: str) -> bool:
        """What semantic_map_node shows: all it sends to the robot, and what it only shows (#127)."""
        parsed = parse_semantic_cached_objects(raw, max_objects=self._max_objects)
        if parsed is None:
            return False
        self._display = [o for o in parsed if o['source'] == 'host']
        return True

    def snapshot(self, now_s: float, clock_s: float = 0.0) -> List[Dict[str, Any]]:
        """clock_s: the time by the clock that the pictures are stamped with. seen_s: so long ago a thing was seen."""
        if self._onboard and (now_s - self._onboard_ts) > self._onboard_ttl_s:
            self._onboard = []
        merged = list(self._host if self._display is None else self._display) + list(self._onboard)
        merged.sort(key=lambda o: int(o['marker_id']))
        out = []
        for o in merged[: self._max_objects]:
            o = dict(o)
            last_seen = o.pop('last_seen_s', None)
            out.append(o if last_seen is None else {**o, 'seen_s': round(max(clock_s - last_seen, 0.0))})
        return out


def parse_urdf_lidar(urdf_xml: str) -> Pose2D:
    """Where the robot's URDF says the LiDAR sits: x, y (m) and yaw (rad) on the robot."""
    try:
        for joint in ET.fromstring(urdf_xml).findall('joint'):
            origin = joint.find('origin')
            if 'scan' in joint.attrib.get('name', '').lower() and origin is not None:
                x, y, _ = map(float, origin.attrib.get('xyz', '0 0 0').split())
                _, _, yaw = map(float, origin.attrib.get('rpy', '0 0 0').split())
                if all(map(math.isfinite, (x, y, yaw))):
                    return x, y, yaw
    except (ET.ParseError, ValueError):
        pass
    return -0.032, 0.0, 0.0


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
    UNHEARD_S = 5.0                     # the control PC tells of a person again only after this time
    LATE_S = 0.5                        # a movement that was this long on its way counts no more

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
        # Address of scripts/server/depth_server.py; empty: no camera picture leaves this PC
        self.declare_parameter('depth_url', os.environ.get('DEPTH_URL', ''))
        self.declare_parameter('depth_token', os.environ.get('DEPTH_TOKEN', ''))
        # The view from behind, drawn by scripts/server/drive_view_server.py. Empty: the page draws its own 3D view
        self.declare_parameter('drive_view_url', os.environ.get('DRIVE_VIEW_URL', ''))
        self.declare_parameter('drive_view_token', os.environ.get('DRIVE_VIEW_TOKEN', ''))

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
        self._unheard = (-math.inf, '')                     # an alarm of the control PC that the GPU server overruled
        self._people, self._ghosts = PeopleSeen(), Ghosts()
        self._audio_alert_until = 0.0
        self._event_queue: Deque[Tuple[int, Dict[str, str]]] = deque(maxlen=64)
        self._event_seq: int = 0
        self._trail_seq: int = 0
        self._placeholder_jpeg = self._make_placeholder_jpeg()
        self._latest_jpeg = self._placeholder_jpeg
        self._detection_there = threading.Condition(self._lock)
        self._detection_seq = 0
        self._frame_times: List[float] = []
        self._photo_there = threading.Condition()           # guards the photo for the camera window
        self._photo: Tuple[int, bytes, float] = 0, b'', 0.0     # number, JPEG, stamp

        self._teleop_lock = threading.Lock()                # order of commands = order of publishing
        self._teleop_active = False
        self._teleop_last_ts = 0.0
        self._teleop_seq: 'OrderedDict[str, int]' = OrderedDict()   # page -> its newest command
        self._teleop_halted = -math.inf                     # when the watchdog stopped the robot last
        self._teleop_stops: 'OrderedDict[str, float]' = OrderedDict()   # page -> when it stopped the robot last
        self._closing = False
        self._heartbeat_enabled = True
        self._heartbeat_seq = 0
        self._managed_procs: List[subprocess.Popen] = []
        self._last_rx: Dict[str, float] = {}
        self._last_pose_rx: Optional[float] = None
        self._last_pose_known = False
        self._poses = PoseHistory()
        self._map_from_odom: Optional[Pose2D] = None
        self._map_tf_stamp: Optional[Tuple[int, int]] = None
        self._map_tf_rx = 0.0
        self._trail_odom: List[Tuple[float, float]] = []    # the points of _state['trail'] as the robot reported them
        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.create_timer(0.1, self._poll_map_tf)

        depth_url = str(self.get_parameter('depth_url').value).strip()
        mount = load_camera_mount(default_mount_path())
        self._urdf_lidar: Pose2D = (-0.032, 0.0, 0.0)
        self._lidar: Optional[Pose2D] = mount.lidar         # as it was measured; None: the URDF is right
        if mount.lidar is not None:
            self._state['robot_model']['scan_x'] = mount.lidar[0]
        depth: Optional[DepthClient] = None
        if depth_url:
            try:
                depth = DepthClient(depth_url, str(self.get_parameter('depth_token').value).strip())
            except ValueError as err:               # a typing error must not take the controls away
                self.get_logger().error(f'no depth in the 3D view: {err}')
        self.scene = SceneWorker(
            mount, self._pose_at, lambda: self._map_from_odom,
            lambda text: self.get_logger().warning(text, throttle_duration_sec=10.0), depth)
        self.scene.start()
        drive_url = str(self.get_parameter('drive_view_url').value).strip()
        self._smooth: Optional[Tuple[float, Pose2D]] = None
        self.drive: Optional[DriveView] = None
        if drive_url:
            try:
                self.drive = DriveView(
                    drive_url, str(self.get_parameter('drive_view_token').value).strip(), self.scene.camera(),
                    self._pose_at, self._robot_for_view,
                    lambda text: self.get_logger().warning(text, throttle_duration_sec=10.0), self._server_looked,
                    sweep_at=None if mount.lidar is None else self.scene.sweep_at)
            except ValueError as err:               # a typing error must not take the controls away
                self.get_logger().error(f'the drawn view stays off: {err}')
        if self.drive is not None:
            self.drive.start()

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
        self.create_subscription(CompressedImage, '/host/camera_upright/compressed', self._cb_upright, qos_sensor)
        self.create_subscription(String, '/detection/objects', self._cb_detection_objects, 10)
        self.create_subscription(String, '/disaster/victim_alert', self._cb_victim_alert, 10)
        self.create_subscription(String, '/disaster/audio_alert', self._cb_audio_alert, 10)
        self.create_subscription(String, '/stream_gate/status', self._cb_stream_gate_status, qos_reliable)
        self.create_subscription(String, '/onboard_yolo/status', self._cb_onboard_yolo_status, qos_reliable)
        self.create_subscription(String, '/semantic_map/cached_objects', self._cb_semantic_objects, qos_reliable)
        self.create_subscription(String, '/semantic_map/display_objects', self._cb_display_objects, qos_reliable)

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
                f'cartographer_config_dir:={resolve_config_dir()}',
                f'configuration_basename:={ROBOT_CLOCK_LUA}',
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

    def publish_teleop(self, v: float, w: float, page: str = '', seq: int = 0, at: float = math.inf,
                       since: float = math.inf) -> str:
        """Clamp and publish web D-Pad command to /cmd_vel_remote. Returns why a movement was refused, or ''.

        The browser sends over several connections, so a command may overtake another one. Each page numbers its
        commands (seq from 1): a movement older than what the page has already sent is dropped, a stop never is.
        at, since: when the key was held, and since when, by the clock that the page is told (clock_s). After a pause
        of the network old movements arrive all at once, and the robot, stopped meanwhile by the watchdog, would start
        again (#142): what was held before that counts no more. When another page has stopped it, the key must be
        pressed anew.
        """
        v_num = float(v)
        w_num = float(w)
        v_safe = max(-0.22, min(0.22, v_num)) if math.isfinite(v_num) else 0.0
        w_safe = max(-1.82, min(1.82, w_num)) if math.isfinite(w_num) else 0.0
        with self._teleop_lock:
            moves = abs(v_safe) > 1e-4 or abs(w_safe) > 1e-4
            if seq > 0:
                last = self._teleop_seq.pop(page, 0)
                self._teleop_seq[page] = max(last, seq)
                while len(self._teleop_seq) > 32:
                    self._teleop_seq.popitem(last=False)
                if moves and seq <= last:
                    return ''
            if moves and at <= max(self._teleop_halted, time.monotonic() - self.LATE_S):
                return 'late'
            if moves and any(since <= when for who, when in self._teleop_stops.items() if who != page):
                return 'stopped'
            if self._closing or not moves:                      # closing: nothing would stop the robot any more
                v_safe, w_safe, moves = 0.0, 0.0, False
            msg = Twist()
            msg.linear.x = v_safe
            msg.angular.z = w_safe
            self.pub_teleop.publish(msg)
            self._teleop_last_ts = time.monotonic()
            self._teleop_active = moves
            if not moves:
                self._teleop_stops.pop(page, None)
                self._teleop_stops[page] = self._teleop_last_ts
                while len(self._teleop_stops) > 32:
                    self._teleop_stops.popitem(last=False)
        return ''

    def _teleop_watchdog(self):
        """Dead-man safety switch: stop robot if browser disconnects while holding a key."""
        with self._teleop_lock:
            if self._teleop_active and (time.monotonic() - self._teleop_last_ts) > self.teleop_timeout_sec:
                self._teleop_active, self._teleop_halted = False, time.monotonic()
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
            jumped = self._last_pose_known and math.hypot(px - robot['x'], py - robot['y']) > 0.5
            self._last_pose_known = True
            robot['x'] = px
            robot['y'] = py
            robot['yaw'] = yaw
            if jumped:
                self._poses = PoseHistory()         # a photo from before must not be placed between the two places
            self._poses.add(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, (px, py, yaw))
            trail, trail_odom = self._state['trail'], self._trail_odom
            if not trail_odom or math.hypot(px - trail_odom[-1][0], py - trail_odom[-1][1]) > 0.06:
                self._trail_seq += 1
                trail_odom.append((px, py))
                trail.append({**self._in_map_locked(px, py), 'seq': self._trail_seq})
                if len(trail) > 300:
                    del trail[0], trail_odom[0]
            if jumped:
                self._people.forget()
                self._unheard = -math.inf, ''
                if self.drive is not None:              # under the lock: see _server_looked
                    self.drive.start_again()

    def _robot_for_view(self) -> Optional[Dict[str, Any]]:
        """The robot's place and way for the drawn view, in the frame of the wheels; eased like the page does it."""
        with self._lock:                            # two threads ask; the time must not run backwards between them
            now = time.monotonic()
            if not self._last_pose_known or not self._fresh_locked('/odom', now):
                return None                         # no picture at all, instead of one that shows an old place
            r = self._state['robot']
            pose, v, w = (float(r['x']), float(r['y']), float(r['yaw'])), float(r['v']), float(r['w'])
            commanded = self._fresh_locked('/cmd_vel', now)
            if self._smooth is not None and math.dist(pose[:2], self._smooth[1][:2]) < 0.5:
                then, (x, y, yaw) = self._smooth
                k = 1.0 - math.exp(-(now - then) / 0.09)
                pose = (x + k * (pose[0] - x), y + k * (pose[1] - y),
                        yaw + k * math.remainder(pose[2] - yaw, 2.0 * math.pi))
            self._smooth = now, pose
        return {'robot': [round(p, 5) for p in pose], 'ahead': way_ahead(pose, v, w) if commanded else []}

    def _in_map_locked(self, x: float, y: float) -> Dict[str, float]:
        if self._map_from_odom is not None:
            x, y = apply_pose(self._map_from_odom, x, y)
        return {'x': round(x, 3), 'y': round(y, 3)}

    def _poll_map_tf(self):
        """Where odom lies in the map. A new stamp, not its age, shows that Cartographer runs: the clocks differ."""
        try:
            tf = self._tf_buffer.lookup_transform('map', 'odom', Time())
        except tf2_ros.TransformException:
            return
        t, q = tf.transform.translation, tf.transform.rotation
        new = (float(t.x), float(t.y), quaternion_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w)))
        if not _usable_pose(*new):
            return
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        with self._lock:
            robot = self._state['robot']
            if stamp == self._map_tf_stamp:
                return                              # nothing new: the robot may have turned since, the map has not
            when, newest = stamp[0] + stamp[1] * 1e-9, self._poses.newest()
            if newest is not None and 0.0 < when - newest[0] < 0.5:
                return                              # the odometry of that moment is still on its way: next time
            self._map_tf_stamp, self._map_tf_rx = stamp, time.monotonic()
            if self._lidar is not None:             # with the robot at the moment of this transform
                then = self._poses.at(when) or (robot['x'], robot['y'], robot['yaw'])
                new = map_with_true_lidar(new, then, self._urdf_lidar, self._lidar)
            old, self._map_from_odom = self._map_from_odom, new
            replaced = old is None or map_was_replaced(old, new, (robot['x'], robot['y']))
            if replaced:
                for point, (ox, oy) in zip(self._state['trail'], self._trail_odom):
                    point.update(self._in_map_locked(ox, oy))
        if replaced:
            self.scene.map_replaced(new)

    def _pose_at(self, stamp_s: float) -> Optional[Pose2D]:
        with self._lock:
            return self._poses.at(stamp_s)

    def _cb_upright(self, msg: CompressedImage):
        jpeg, stamp_s = bytes(msg.data), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scene.offer_picture(jpeg, stamp_s)
        if self.drive is not None:
            self.drive.offer_photo(jpeg, stamp_s)
            with self._photo_there:
                self._photo = self._photo[0] + 1, jpeg, stamp_s
                self._photo_there.notify_all()

    # ---- what the GPU server sees in the photos (#130) ----
    def _server_names(self) -> Optional[Dict[str, Any]]:
        """What it has found lately. None: no answer from it, then the YOLO26n of the control PC counts."""
        names = None if self.drive is None else self.drive.names()
        with self._lock:
            return None if names is None or self._gate_blocked_locked(time.monotonic()) else names

    def _server_looked(self, names: Dict[str, Any]) -> None:
        """Runs in the thread that sends the photos."""
        alarm = person_text(names)
        self.scene.offer_people(names['stamp'], bool(alarm))
        with self._lock:
            now = time.monotonic()
            if self.drive is not None and names.get('run', self.drive.run) != self.drive.run:
                return                                      # the wheels count from another place since
            self._people.saw(names['things'], now)
            if not alarm or self._gate_blocked_locked(now):
                return
            self._unheard = -math.inf, ''                   # this is the newer word
            if now > self._victim_alert_until:
                self._append_event_locked({'msg': alarm, 'tone': 'rose'})
            self._state['victim_alert'], self._victim_alert_until = alarm, now + self.alert_hold_sec

    def camera_window(self, after: int, seconds: float) -> Tuple[int, bytes, str]:
        """The next picture for the camera window and, as text, what the page draws over it.

        The newest photo, with the boxes that the GPU server has found, moved to where the things are in it now. Without
        the server: /detection/image, into which the control PC has drawn its own."""
        names = self._server_names()
        if names is None:
            return self._local_window(after, seconds)
        with self._photo_there:
            if not self._photo_there.wait_for(lambda: self._photo[0] > after, min(seconds, 0.3)):
                return after, b'', ''
            number, jpeg, stamp_s = self._photo
        names = self._server_names() or names               # there may be newer ones by now
        with self._lock:
            newest = self._poses.newest()
            pose = self._poses.at(stamp_s) or (None if newest is None else newest[1])
        camera = self.scene.camera()
        wanted = ('name', 'word', 'box', 'distance_m', 'low', 'height_m', 'rings')
        boxes = [] if pose is None else boxes_now(names, pose, camera)
        return number, jpeg, json.dumps({'size': [camera['width'], camera['height']],
                                         'boxes': [{k: b[k] for k in wanted if k in b} for b in boxes]},
                                        separators=(',', ':'), allow_nan=False)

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
        scan, drawn, near = read_scan(msg), np.zeros((0, 2)), 3.5
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            robot, newest = self._state['robot'], self._poses.newest()
            pose = self._poses.at(stamp_s)
            if pose is None and newest is None:                 # only the status message has told where the robot is
                pose = (float(robot['x']), float(robot['y']), float(robot['yaw']))
            elif pose is None and newest is not None and abs(stamp_s - newest[0]) <= 0.25:
                pose = newest[1]                                # its odometry is still on the way
            if scan is not None:
                lidar = self._lidar or self._urdf_lidar
                points = points_on_the_way(scan.ranges, scan.angles, lidar, scan.times, self._poses.at,
                                           pose or (0.0, 0.0, 0.0))
                scan = scan._replace(ranges=np.where(self._ghosts.find(scan.ranges, points, scan.step), np.nan,
                                                     scan.ranges))
                near = float(np.nanmin(scan.ranges)) if np.isfinite(scan.ranges).any() else near
                drawn = points[nearest_of_each(scan.ranges, self.scan_downsample)]
        with self._lock:
            self._last_rx['/scan'] = time.monotonic()
            self._state['scan_pts'] = [] if pose is None else [         # better none than in the wrong place
                {'x': x, 'y': y} for x, y in np.round(drawn, 3).tolist()]
            self._state['scan_has_return'] = near < 3.5
            self._state['min_lidar'] = round(near, 3)
        if pose is not None and scan is not None:
            self.scene.offer_scan(stamp_s, scan, lidar)         # placed once more when the last odometry has come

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
            if pose is not None and not self._fresh_locked('/odom', self._last_rx['/recovery/status']):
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
        self._offer_detections(data)
        with self._lock:
            now = time.monotonic()
            if not self._gate_blocked_locked(now):
                self._last_rx['/detection/objects'] = now
                self._state['yolo_count'] = len(data['detections'])

    def _offer_detections(self, data: Dict[str, Any]) -> None:
        stamp, found = data.get('stamp'), []
        if not isinstance(stamp, dict):
            return
        for d in data['detections']:
            box = d.get('bbox_xyxy') if isinstance(d, dict) else None
            if isinstance(box, list) and len(box) >= 4 and all(_finite_float(v) is not None for v in box[:4]):
                found.append({'box': [float(v) for v in box[:4]], 'person': d.get('class_name') == 'person'})
        self.scene.offer_detections(_nonneg_int(stamp.get('sec')) + _nonneg_int(stamp.get('nanosec')) * 1e-9, found)

    def _cb_victim_alert(self, msg: String):
        overruled, now = self._server_names() is not None, time.monotonic()
        with self._lock:
            if overruled:                                   # its word counts, see _server_looked
                self._unheard = now, msg.data
            else:
                self._victim_alarm_locked(msg.data, now)

    def _victim_alarm_locked(self, text: str, now: float) -> None:
        self._state['victim_alert'], self._victim_alert_until = text, now + self.alert_hold_sec
        self._append_event_locked({'msg': text, 'tone': 'rose'})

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
                self._detection_there.notify_all()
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

    def _cb_display_objects(self, msg: String):
        with self._lock:
            self._semantic_buf.ingest_display(msg.data)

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
                self._detection_seq -= 1
                self._detection_there.notify_all()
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
        # Read before the lock too: the scene may be busy with a picture for some milliseconds
        map_meta, scene = self.scene.map_meta, self.scene.state(time.monotonic())
        drive, names = None if self.drive is None else self.drive.state(), self._server_names()
        clock_s = self.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            now = time.monotonic()
            heard, unheard = self._unheard
            blocked = self._gate_blocked_locked(now)
            if names is None and not blocked and now - heard < self.UNHEARD_S:
                self._unheard = -math.inf, ''                   # the server has just gone; the PC tells only every 5 s
                self._victim_alarm_locked(unheard, now)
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
            m = self._map_from_odom
            payload['map_from_odom'] = None if m is None else {
                'x': round(m[0], 4), 'y': round(m[1], 4), 'yaw': round(m[2], 5), 'online': now - self._map_tf_rx < 3.0}
            newest = self._poses.newest()                       # the photos carry the time of the robot's clock
            if newest is not None and '/odom' in self._last_rx:
                clock_s = newest[0] + now - self._last_rx['/odom']
            payload['semantic_objects'] = self._semantic_buf.snapshot(now, clock_s)
            payload['uptime_s'] = round(now - self._start_time, 1)
            payload['clock_s'] = round(now, 3)                  # the page dates its commands with it (publish_teleop)
            payload['map_meta'] = map_meta
            payload['scene'] = scene
            payload['drive_view'] = drive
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
            payload['yolo_by'] = []                         # the models of the GPU server; none: the control PC's
            if names is not None:
                payload.update(
                    yolo_by=names['models'] or ['GPU'], yolo_online=True, yolo_fps=names['per_s'] or 0.0,
                    yolo_count=len(names['boxes']),
                    semantic_objects=on_the_map(names, payload['semantic_objects']))
            there = [(o['x'], o['y']) for o in payload['semantic_objects'] if o['class_name'] == 'person']
            payload['semantic_objects'] = [
                *payload['semantic_objects'], *on_the_map({'things': self._people.out_of_sight(there, now)}, [])]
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
            res = float(msg.info.resolution)
            ox = float(msg.info.origin.position.x)
            oy = float(msg.info.origin.position.y)
            if not (math.isfinite(res) and res > 0.0 and math.isfinite(ox) and math.isfinite(oy)):
                return
            self.scene.offer_map(grid, res, (ox, oy))
        except Exception as exc:
            self.get_logger().warning(f'/map could not be read: {exc}', throttle_duration_sec=10.0)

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
            self._urdf_lidar = parse_urdf_lidar(msg.data)
            if self._lidar is not None:
                parsed['scan_x'] = self._lidar[0]           # the page draws the LiDAR where it is
            self._state['robot_model'] = parsed
            self._append_event_locked({
                'msg': f"URDF 로드 완료: {parsed.get('name')} ({length_mm:.0f}×{width_mm:.0f} mm)",
                'tone': 'emerald',
            })

    def get_latest_jpeg(self) -> bytes:
        with self._lock:
            if not self._fresh_locked('/detection/image', time.monotonic()):
                return self._placeholder_jpeg
            return self._latest_jpeg

    def _events(self):
        period = 1.0 / self.publish_hz
        last = self.current_event_seq()
        while not self._http_stop.is_set() and rclpy.ok():
            try:
                snapshot = self.snapshot_json()
            except (ValueError, TypeError) as exc:
                self.get_logger().warning(f'SSE snapshot serialization skipped: {exc}')
                self._http_stop.wait(period)
                continue
            except RuntimeError:
                if self._http_stop.is_set() or not rclpy.ok():
                    return
                raise
            yield f'data: {snapshot}\n\n'.encode()
            for last, event in self.pending_events_after(last):
                line = json.dumps({'new_event': event}, separators=(',', ':'))
                yield f'data: {line}\n\n'.encode()
            self._http_stop.wait(period)

    def _post(self, path, headers, body):
        def error(code, text):
            return code, {'Content-Type': 'application/json'}, json.dumps({'error': text}).encode()

        if path not in ('/api/teleop', '/api/heartbeat', '/api/reset_scene', '/api/drive_view'):
            return 404, {}, b''
        if self.auth_token and not hmac.compare_digest(self.auth_token.encode(),
                                                       headers.get('x-auth-token', '').encode()):
            return error(401, 'unauthorized')
        if not 0 < len(body) <= 1024:
            return error(400, 'invalid request')
        try:
            data = json.loads(body.decode('utf-8'))
            if not isinstance(data, dict):
                return error(400, 'invalid request')
            if path == '/api/teleop':
                at, since = _finite_float(data.get('at')), _finite_float(data.get('since'))
                if at is None or at > time.monotonic() + 0.1:
                    at = -math.inf
                why = self.publish_teleop(float(data.get('v', 0.0)), float(data.get('w', 0.0)),
                                          str(data.get('page', '')), int(data.get('seq', 0)), at,
                                          -math.inf if since is None else since)
                return 409 if why else 204, {'X-Why': why, 'X-Clock': f'{time.monotonic():.3f}'}, b''
            if path == '/api/heartbeat':
                self.set_heartbeat_enabled(bool(data.get('enable', True)))
            elif path == '/api/reset_scene':
                mime = headers.get('content-type', '').split(';', 1)[0].strip().lower()
                if len(body) > 128 or mime != 'application/json':
                    return error(400, 'invalid request')
                if data == {'target': 'ai'}:
                    if self.drive is None:
                        return error(409, 'AI view unavailable')
                    with self._lock:
                        self.drive.start_again(keep_trail=True)
                elif data == {'target': 'photos'}:
                    self.scene.reset_photos()
                else:
                    return error(400, 'invalid target')
            elif self.drive is not None:
                self.drive.look(data)
            else:
                return 404, {}, b''
        except (ValueError, TypeError, AttributeError, OverflowError, RecursionError):
            return error(400, 'invalid request')
        return 204, {}, b''

    def _resource(self, path):
        if path in ('/', '/index.html') or path in _PAGE_FILES:
            filename, kind = self.html_path, 'text/html'
            if path in _PAGE_FILES:
                name, kind = _PAGE_FILES[path]
                filename = os.path.join(os.path.dirname(self.html_path), name)
            try:
                with open(filename, 'rb') as f:
                    return 200, {'Content-Type': f'{kind}; charset=utf-8',
                                 'Cache-Control': 'no-store, no-cache, must-revalidate'}, f.read()
            except OSError:
                return (404 if path in _PAGE_FILES else 500), {}, b''
        if path == '/api/events':
            return 200, {'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache'}, self._events()
        if path.startswith('/api/'):
            found = self.scene.fetch(path)
            if found is None:
                return 204, {}, b''
            return 200, {'Content-Type': found[0], 'Cache-Control': 'no-cache'}, found[1]
        if path == '/video/yolo':
            return 200, {'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
                         'Cache-Control': 'no-cache'}, self._mjpeg()
        return 404, {}, b''

    def _local_window(self, after, seconds):
        # Negative sequence numbers keep the fallback cursor separate from GPU camera frames.
        with self._detection_there:
            self._detection_there.wait_for(lambda: self._detection_seq != after or self._http_stop.is_set(),
                                           min(seconds, 0.15))
            if self._latest_jpeg is self._placeholder_jpeg or not self._fresh_locked('/detection/image', time.monotonic()):
                return self._detection_seq, self._placeholder_jpeg, '{}'
            if after == self._detection_seq:
                return after, b'', ''
            return self._detection_seq, self._latest_jpeg, '{}'

    def _mjpeg(self):
        after = 0
        while not self._http_stop.is_set() and rclpy.ok():
            after, jpg, _ = self._local_window(after, 0.15)
            if jpg:
                yield jpg

    def _pictures(self, drive):
        from contextlib import nullcontext
        with self.drive.watched() if drive else nullcontext(True) as welcome:
            yield welcome
            fetch = self.drive.next_picture if drive else self.camera_window
            after = 0
            while welcome and not self._http_stop.is_set() and rclpy.ok():
                after, jpeg, *text = fetch(after, 0.3)
                yield (text[0] if text else None, jpeg)

    def _http_request(self, method, path, headers, body, received):
        if method == 'POST':
            return self._post(path, headers, body)
        if method != 'GET':
            return 501, {}, b''
        drive = path.partition('?')[0] == '/video/drive' and self.drive is not None
        if drive or (path == '/video/yolo' and 'upgrade' in headers):
            pictures = self._pictures(drive)
            if not next(pictures):
                pictures.close()
                return 503, {}, b''
            return 101, {}, pictures
        return self._resource(path)

    def _start_http_server(self):
        try:
            from disaster_recovery._tb3_http import Server
        except ImportError as exc:
            self.get_logger().warning(f'C++ HTTP unavailable ({exc}), using Python transport')
            server = self._python_http()
        else:
            server = Server(self.bind_host, self.bind_port, self._http_request)
            self.get_logger().info('HUD: using native HTTP server (_tb3_http)')
        self.bind_port = server.server_port
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return server

    def _python_http(self):
        """Fallback on machines without the optional extension. Same routes and ROS callbacks."""
        node = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 10

            def log_message(self, format, *args):
                pass

            def serve(self, body=b''):
                headers = {k.lower(): v for k, v in self.headers.items()}
                status, fields, data = node._http_request(self.command, self.path, headers, body, time.monotonic())
                if status == 101:
                    with contextlib.closing(data):
                        def frame(after, seconds):
                            meta, jpeg = next(data, (None, b''))
                            return (after + 1, jpeg) if meta is None else (after + 1, jpeg, meta)
                        send_pictures(self, frame, lambda: node._http_stop.is_set() or not rclpy.ok())
                    return
                try:
                    self.send_response(status)
                    for k, v in fields.items():
                        self.send_header(k, v)
                    if isinstance(data, bytes):
                        self.send_header('Content-Length', str(len(data)))
                        self.end_headers()
                        self.wfile.write(data)
                        return
                    self.send_header('Connection', 'close')
                    self.end_headers()
                    for packet in data:
                        if self.path == '/video/yolo':
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(packet)).encode() + b'\r\n\r\n' + packet + b'\r\n')
                        else:
                            self.wfile.write(packet)
                except OSError:
                    pass

            def do_POST(self):
                length = self.headers.get('Content-Length', '')
                if not length.isascii() or not length.isdigit() or len(length) > 8 or int(length) > 1024:
                    self.send_error(400)
                    return
                self.serve(self.rfile.read(int(length)))

            def do_GET(self):
                self.serve()

        server = ThreadingHTTPServer((self.bind_host, self.bind_port), Handler)
        server.daemon_threads = True
        return server


    def destroy_node(self):
        with self._teleop_lock:                 # the stop timer runs no more: from here on every command is a stop
            self._closing = True
            if rclpy.ok():
                self.pub_teleop.publish(Twist())
        self._http_stop.set()
        with self._detection_there:
            self._detection_there.notify_all()
        if self._http_server is not None:
            self._http_server.shutdown()
            self._http_server.server_close()
        self.scene.stop()
        if self.drive is not None:
            self.drive.stop()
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
