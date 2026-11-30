#!/usr/bin/env python3
"""
Lightweight Zero-Dependency Web Telemetry, YOLO26n MJPEG & Teleop Bridge Node for ROS 2 Humble.

Subscribes to:
  - /odom (nav_msgs/Odometry)
  - /scan (sensor_msgs/LaserScan)
  - /cmd_vel (geometry_msgs/Twist)
  - /gas/level (std_msgs/Float32)
  - /recovery/status (std_msgs/String)
  - /detection/image (sensor_msgs/Image)
  - /detection/objects (std_msgs/String)
  - /disaster/victim_alert (std_msgs/String)
  - /disaster/audio_alert (std_msgs/String)

Publishes:
  - /cmd_vel_remote (geometry_msgs/Twist) via POST /api/teleop with 0.5s dead-man safety stop.

Serves on http://0.0.0.0:<port> (Windows Chrome via http://localhost:8080 under WSL2):
  - GET  /            -> phase4_telemetry_hud.html
  - GET  /api/events  -> 10 Hz Server-Sent Events (SSE) JSON stream
  - GET  /video/yolo  -> MJPEG stream of /detection/image (up to 15 FPS)
  - POST /api/teleop  -> {"v": float, "w": float} clamped to TB3 Burger safe limits
"""

import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, List, Optional

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float32, String


def parse_recovery_status(raw: str) -> Dict[str, object]:
    """Parse recovery_controller /recovery/status pipe-delimited diagnostic string."""
    out: Dict[str, object] = {}
    if not raw:
        return out
    for part in raw.split('|'):
        if ':' not in part:
            continue
        key, val = part.split(':', 1)
        key = key.strip().upper()
        val = val.strip()
        if key == 'STATE':
            out['state'] = val
        elif key == 'FAULTS':
            out['fault'] = val
        elif key == 'STACK':
            try:
                out['stack'] = int(val)
            except ValueError:
                pass
        elif key == 'POSE':
            try:
                px, py, pth = [float(x) for x in val.split(',')[:3]]
                out['pose'] = (px, py, pth)
            except ValueError:
                pass
        elif key == 'CBF':
            fields = val.split(',')
            if len(fields) >= 8:
                try:
                    out['cbf_intv'] = int(fields[1])
                    out['cbf_ms'] = float(fields[6])
                except ValueError:
                    pass
        elif key == 'DYN':
            try:
                out['dyn_tracks'] = int(val)
            except ValueError:
                pass
        elif key == 'CROSS':
            out['cross_mode'] = val
    return out



def parse_urdf_dimensions(urdf_xml: str) -> Dict[str, object]:
    """Extract basic top-down footprint dimensions from /robot_description URDF XML."""
    info: Dict[str, object] = {
        'loaded': True,
        'name': 'turtlebot3_burger',
        'length': 0.138,
        'width': 0.178,
        'wheel_sep': 0.160,
        'scan_x': -0.032,
    }
    try:
        root = ET.fromstring(urdf_xml)
        if root.attrib.get('name'):
            info['name'] = root.attrib['name']
        for joint in root.findall('joint'):
            jname = joint.attrib.get('name', '').lower()
            origin = joint.find('origin')
            if origin is None or 'xyz' not in origin.attrib:
                continue
            xyz = [float(v) for v in origin.attrib['xyz'].split()[:3]]
            if 'scan' in jname and len(xyz) >= 1:
                info['scan_x'] = xyz[0]
            elif 'wheel_left' in jname and len(xyz) >= 2:
                info['wheel_sep'] = round(abs(xyz[1]) * 2.0, 4)
        for link in root.findall('link'):
            if 'base_link' in link.attrib.get('name', '').lower():
                box = link.find('.//collision/geometry/box')
                if box is None:
                    box = link.find('.//visual/geometry/box')
                if box is not None and 'size' in box.attrib:
                    sz = [float(v) for v in box.attrib['size'].split()[:3]]
                    if len(sz) >= 2:
                        info['length'] = sz[0]
                        info['width'] = sz[1]
    except Exception:
        pass
    return info


class WebTelemetryNode(Node):
    """ROS 2 Humble telemetry + YOLO26n MJPEG + Web D-Pad teleop bridge."""

    def __init__(self):
        super().__init__('web_telemetry_node')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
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
        self.publish_hz = max(1.0, float(self.get_parameter('publish_hz').value))
        self.jpeg_quality = max(30, min(95, int(self.get_parameter('jpeg_quality').value)))
        self.scan_downsample = max(1, int(self.get_parameter('scan_downsample').value))
        self.alert_hold_sec = float(self.get_parameter('alert_hold_sec').value)
        self.teleop_timeout_sec = float(self.get_parameter('teleop_timeout_sec').value)

        html_override = str(self.get_parameter('html_path').value).strip()
        if html_override and os.path.isfile(html_override):
            self.html_path = html_override
        else:
            pkg_share = get_package_share_directory('disaster_recovery')
            self.html_path = os.path.join(pkg_share, 'web', 'phase4_telemetry_hud.html')

        self._lock = threading.Lock()
        self._start_time = time.monotonic()
        self._state: Dict[str, object] = {
            'state': 'TELEOP',
            'fault': 'NONE',
            'stack': 0,
            'cbf_intv': 0,
            'cbf_ms': 0.0,
            'loop_hz': self.publish_hz,
            'robot': {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'v': 0.0, 'w': 0.0},
            'trail': [],
            'scan_pts': [],
            'min_lidar': 3.5,
            'gas': 0.0,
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
        }
        self._victim_alert_until = 0.0
        self._audio_alert_until = 0.0
        self._pending_event: Optional[Dict[str, str]] = None
        self._latest_jpeg: Optional[bytes] = self._make_placeholder_jpeg()
        self._latest_map_png: Optional[bytes] = None
        self._map_rev: int = 0
        self._frame_times: List[float] = []

        self._teleop_active = False
        self._teleop_last_ts = 0.0
        self._heartbeat_enabled = True
        self._heartbeat_seq = 0
        self._managed_procs: List[subprocess.Popen] = []
        self._last_robot_rx = 0.0
        self._last_yolo_rx = 0.0

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_teleop = self.create_publisher(Twist, '/cmd_vel_remote', 10)
        self.pub_enable_hb = self.create_publisher(Bool, '/host/enable_heartbeat', 10)
        self.create_timer(0.05, self._teleop_watchdog)

        self.create_subscription(Odometry, '/odom', self._cb_odom, qos_sensor)
        self.create_subscription(LaserScan, '/scan', self._cb_scan, qos_sensor)
        self.create_subscription(Twist, '/cmd_vel', self._cb_cmd_vel, 10)
        self.create_subscription(Float32, '/gas/level', self._cb_gas, 10)
        self.create_subscription(String, '/recovery/status', self._cb_status, 10)
        self.create_subscription(Image, '/detection/image', self._cb_detection_image, qos_sensor)
        self.create_subscription(String, '/detection/objects', self._cb_detection_objects, 10)
        self.create_subscription(String, '/disaster/victim_alert', self._cb_victim_alert, 10)
        self.create_subscription(String, '/disaster/audio_alert', self._cb_audio_alert, 10)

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
        """Start host_ai_pipeline (YOLO26n+Whisper+Heartbeat), semantic_map_node, and Cartographer if not already running."""
        time.sleep(0.8)  # allow ROS graph discovery to settle
        if not rclpy.ok():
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
                self.get_logger().info('Auto-launched host_station (YOLO26n + Faster-Whisper + Heartbeat + SemanticMap)')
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

    def set_heartbeat_enabled(self, enable: bool):
        """Toggle /host/enable_heartbeat (False triggers COMM_LOST blackout on robot)."""
        flag = bool(enable)
        msg = Bool()
        msg.data = flag
        self.pub_enable_hb.publish(msg)
        with self._lock:
            self._heartbeat_enabled = flag
            self._heartbeat_seq += 1
            self._pending_event = {
                'msg': '통신 단절 발동 (/host/enable_heartbeat=False)' if not flag else '하트비트 복구 (/host/enable_heartbeat=True)',
                'tone': 'rose' if not flag else 'emerald',
            }

    def publish_teleop(self, v: float, w: float):
        """Clamp and publish web D-Pad command to /cmd_vel_remote."""
        v_safe = max(-0.22, min(0.22, float(v)))
        w_safe = max(-1.82, min(1.82, float(w)))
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
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._last_robot_rx = time.monotonic()
            robot = self._state['robot']
            robot['x'] = px
            robot['y'] = py
            robot['yaw'] = yaw
            trail: List[Dict[str, float]] = self._state['trail']
            if not trail or math.hypot(px - trail[-1]['x'], py - trail[-1]['y']) > 0.06:
                trail.append({'x': round(px, 3), 'y': round(py, 3)})
                if len(trail) > 300:
                    del trail[0]

    def _cb_cmd_vel(self, msg: Twist):
        with self._lock:
            self._state['robot']['v'] = float(msg.linear.x)
            self._state['robot']['w'] = float(msg.angular.z)

    def _cb_gas(self, msg: Float32):
        with self._lock:
            self._state['gas'] = max(0.0, float(msg.data))

    def _cb_scan(self, msg: LaserScan):
        with self._lock:
            rx = float(self._state['robot']['x'])
            ry = float(self._state['robot']['y'])
            ryaw = float(self._state['robot']['yaw'])

        pts = []
        min_d = 3.5
        angle = msg.angle_min
        step = msg.angle_increment
        for idx, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min < r < min(3.5, msg.range_max):
                if r < min_d:
                    min_d = r
                if idx % self.scan_downsample == 0:
                    wx = rx + r * math.cos(ryaw + angle)
                    wy = ry + r * math.sin(ryaw + angle)
                    pts.append({'x': round(wx, 3), 'y': round(wy, 3)})
            angle += step

        with self._lock:
            self._state['scan_pts'] = pts
            self._state['min_lidar'] = round(min_d, 3)

    def _cb_status(self, msg: String):
        parsed = parse_recovery_status(msg.data)
        if not parsed:
            return
        with self._lock:
            self._last_robot_rx = time.monotonic()
            prev_state = self._state.get('state')
            for k in ('state', 'fault', 'stack', 'cbf_intv', 'cbf_ms', 'dyn_tracks', 'cross_mode'):
                if k in parsed:
                    self._state[k] = parsed[k]
            if 'pose' in parsed:
                px, py, pth = parsed['pose']
                self._state['robot']['x'] = px
                self._state['robot']['y'] = py
                self._state['robot']['yaw'] = pth
            if 'state' in parsed and parsed['state'] != prev_state:
                self._pending_event = {
                    'msg': f"상태 전환 → {parsed['state']} ({self._state.get('fault', 'NONE')})",
                    'tone': 'amber' if 'GAS' in str(parsed['state']) else 'sky',
                }

    def _cb_detection_objects(self, msg: String):
        try:
            data = json.loads(msg.data)
            dets = data.get('detections', [])
            with self._lock:
                self._state['yolo_count'] = len(dets)
        except Exception:
            pass

    def _cb_victim_alert(self, msg: String):
        now = time.monotonic()
        with self._lock:
            self._state['victim_alert'] = msg.data
            self._victim_alert_until = now + self.alert_hold_sec
            self._pending_event = {'msg': msg.data, 'tone': 'rose'}

    def _cb_audio_alert(self, msg: String):
        now = time.monotonic()
        with self._lock:
            self._state['audio_alert'] = msg.data
            self._audio_alert_until = now + self.alert_hold_sec
            self._pending_event = {'msg': msg.data, 'tone': 'rose'}

    def _cb_detection_image(self, msg: Image):
        try:
            channels = 3 if msg.encoding in ('bgr8', 'rgb8') else 1
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            expected = msg.height * msg.width * channels
            if arr.size < expected:
                return
            frame = arr[:expected].reshape((msg.height, msg.width, channels)) if channels == 3 else arr[:expected].reshape((msg.height, msg.width))
            if msg.encoding == 'rgb8':
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if not ok:
                return
            now = time.monotonic()
            with self._lock:
                self._last_yolo_rx = now
                self._latest_jpeg = buf.tobytes()
                self._frame_times.append(now)
                cutoff = now - 2.0
                self._frame_times = [t for t in self._frame_times if t >= cutoff]
                if len(self._frame_times) >= 2:
                    dt = self._frame_times[-1] - self._frame_times[0]
                    self._state['yolo_fps'] = round((len(self._frame_times) - 1) / max(0.05, dt), 1)
        except Exception as exc:
            self.get_logger().debug(f'Image encode error: {exc}')

    def snapshot_json(self) -> str:
        now = time.monotonic()
        with self._lock:
            if now > self._victim_alert_until:
                self._state['victim_alert'] = ''
            if now > self._audio_alert_until:
                self._state['audio_alert'] = ''
            robot_ever_seen = self._last_robot_rx > 0.0
            rx_age = round(now - self._last_robot_rx, 1) if robot_ever_seen else -1.0
            robot_online = robot_ever_seen and (rx_age < 3.0)
            whisper_online = self.count_publishers('/disaster/audio_alert') > 0
            yolo_online = (self.count_publishers('/detection/image') > 0) or (
                self._last_yolo_rx > 0.0 and (now - self._last_yolo_rx) < 3.0
            )
            payload = dict(self._state)
            payload['uptime_s'] = round(now - self._start_time, 1)
            payload['robot_online'] = robot_online
            payload['robot_ever_seen'] = robot_ever_seen
            payload['last_rx_age_s'] = rx_age
            payload['whisper_online'] = whisper_online
            payload['yolo_online'] = yolo_online
            payload['heartbeat_enabled'] = self._heartbeat_enabled
            payload['heartbeat_seq'] = self._heartbeat_seq
            if self._pending_event is not None:
                payload['new_event'] = self._pending_event
                self._pending_event = None
            return json.dumps(payload, separators=(',', ':'))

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
            img = np.flipud(img)
            ok, buf = cv2.imencode('.png', img)
            if not ok:
                return
            with self._lock:
                self._map_rev += 1
                self._latest_map_png = buf.tobytes()
                self._state['map_meta'] = {
                    'rev': self._map_rev,
                    'width': w,
                    'height': h,
                    'resolution': float(msg.info.resolution),
                    'origin_x': float(msg.info.origin.position.x),
                    'origin_y': float(msg.info.origin.position.y),
                }
        except Exception as exc:
            self.get_logger().debug(f'Map encode error: {exc}')

    def _cb_robot_description(self, msg: String):
        if not msg.data:
            return
        parsed = parse_urdf_dimensions(msg.data)
        with self._lock:
            self._state['robot_model'] = parsed
            self._pending_event = {
                'msg': f"URDF 로드 완료: {parsed['name']} ({parsed['length']*1000:.0f}×{parsed['width']*1000:.0f} mm)",
                'tone': 'emerald',
            }

    def get_latest_map_png(self) -> bytes:
        with self._lock:
            return self._latest_map_png or b''

    def get_latest_jpeg(self) -> bytes:
        with self._lock:
            return self._latest_jpeg or b''

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class TelemetryHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def do_POST(self):
                if self.path == '/api/teleop':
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

                if self.path == '/api/events':
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/event-stream')
                    self.send_header('Cache-Control', 'no-cache')
                    self.send_header('Connection', 'keep-alive')
                    self.end_headers()
                    period = 1.0 / node.publish_hz
                    try:
                        while rclpy.ok():
                            data = node.snapshot_json()
                            self.wfile.write(f'data: {data}\n\n'.encode('utf-8'))
                            self.wfile.flush()
                            time.sleep(period)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                if self.path.startswith('/api/map.png'):
                    png = node.get_latest_map_png()
                    if not png:
                        self.send_error(204, 'No map yet')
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
                        while rclpy.ok():
                            jpg = node.get_latest_jpeg()
                            if jpg:
                                header = (
                                    b'--frame\r\n'
                                    b'Content-Type: image/jpeg\r\n'
                                    + f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii')
                                )
                                self.wfile.write(header + jpg + b'\r\n')
                                self.wfile.flush()
                            time.sleep(0.067)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                self.send_error(404, 'Not Found')

        server = ThreadingHTTPServer((self.bind_host, self.bind_port), TelemetryHandler)
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self):
        for p in getattr(self, '_managed_procs', []):
            try:
                if p.poll() is None:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except Exception:
                pass
        try:
            self.pub_teleop.publish(Twist())
            self._http_server.shutdown()
            self._http_server.server_close()
        except Exception:
            pass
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
