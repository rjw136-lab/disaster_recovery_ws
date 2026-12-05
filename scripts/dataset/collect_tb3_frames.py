#!/usr/bin/env python3
"""Collect TurtleBot3 camera frames for the onboard YOLO26n (416, NCNN) dataset.

Runs on the Host PC (WSL2, ROS 2 Humble) and subscribes to the robot's
``/camera/image_raw/compressed`` (camera_ros, 640x480, JPEG q=70). Each kept
frame is written as the *exact JPEG bytes* the robot sent -- no decode and
re-encode -- so the training images carry the same compression artefacts the
onboard node will see.

Output (one directory per capture session, never overwritten)::

    <out_root>/session_<YYYYMMDD>_<place>[_N]/
        000000.jpg, 000001.jpg, ...
        meta.csv        one row per kept frame (stamp, size, diff score, odom pose)
        session.json    capture parameters, camera_info snapshot, counters

Duplicate suppression, applied in this order to every incoming frame:
  1. ``--min-interval``: at most one kept frame per interval (seconds, by receive time).
  2. ``--diff-threshold``: mean absolute difference of an 1/8-scale grayscale
     thumbnail against the last *kept* frame (0-255 scale). A parked robot
     therefore stops producing frames until the scene changes.

Train/val/test are split later by session (place), so give every location a
distinct ``--place`` and start a new session when you move to a new place.

Example::

    python3 scripts/dataset/collect_tb3_frames.py \
        --out-root <HDD>/datasets/disaster_416/raw_tb3 --place corridor3F
"""
from __future__ import annotations

import argparse
import csv
import datetime as _dt
import json
import math
import os
import re
import sys
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np

try:
    import cv2
    HAVE_CV2 = True
except ImportError:  # pragma: no cover - cv2 is required at runtime
    HAVE_CV2 = False

META_FIELDS = [
    'file', 'seq', 'stamp_sec', 'recv_time', 'width', 'height', 'bytes',
    'diff_score', 'odom_x', 'odom_y', 'odom_yaw', 'odom_stamp_sec',
]

_SOF_MARKERS = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def sanitize_place(place: str) -> str:
    """Restrict a place label to [A-Za-z0-9-] so it is safe in a directory name."""
    cleaned = re.sub(r'[^A-Za-z0-9-]+', '-', str(place or '').strip()).strip('-')
    if not cleaned:
        raise ValueError('place label must contain at least one letter or digit')
    return cleaned


def make_session_dir(out_root: str, date_str: str, place: str) -> str:
    """Create ``session_<date>_<place>`` under out_root, adding ``_2``, ``_3`` ... if it exists."""
    base = f'session_{date_str}_{sanitize_place(place)}'
    os.makedirs(out_root, exist_ok=True)
    candidate = os.path.join(out_root, base)
    n = 2
    while True:
        try:
            os.makedirs(candidate)
            return candidate
        except FileExistsError:
            candidate = os.path.join(out_root, f'{base}_{n}')
            n += 1


def jpeg_size(data: bytes) -> Optional[Tuple[int, int]]:
    """Return (width, height) from a JPEG's SOF header, or None if it is not a parsable JPEG."""
    if len(data) < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return None
    i = 2
    n = len(data)
    while i + 4 <= n:
        if data[i] != 0xFF:
            return None
        marker = data[i + 1]
        if marker == 0xFF:  # fill byte
            i += 1
            continue
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        seg_len = (data[i + 2] << 8) | data[i + 3]
        if marker in _SOF_MARKERS:
            if i + 9 > n:
                return None
            height = (data[i + 5] << 8) | data[i + 6]
            width = (data[i + 7] << 8) | data[i + 8]
            return width, height
        if marker == 0xDA:  # start of scan before any SOF
            return None
        i += 2 + seg_len
    return None


def jpeg_thumbnail(data: bytes) -> Optional[np.ndarray]:
    """Decode a JPEG at 1/8 scale in grayscale (cheap: libjpeg skips most of the IDCT)."""
    if not HAVE_CV2:
        raise RuntimeError('opencv-python (cv2) is required')
    buf = np.frombuffer(data, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_REDUCED_GRAYSCALE_8)
    return img


class FrameDeduper:
    """Decide whether a frame is kept, by minimum interval and thumbnail difference."""

    def __init__(self, min_interval_s: float = 0.5, diff_threshold: float = 6.0):
        self.min_interval_s = max(0.0, float(min_interval_s))
        self.diff_threshold = max(0.0, float(diff_threshold))
        self._last_time: Optional[float] = None
        self._last_thumb: Optional[np.ndarray] = None
        self.n_seen = 0
        self.n_skipped_interval = 0
        self.n_skipped_similar = 0
        self.n_kept = 0

    def consider(self, t: float, thumb: np.ndarray) -> Tuple[bool, float]:
        """Return (keep, diff_score). diff_score is NaN for the first frame or an interval skip."""
        self.n_seen += 1
        if self._last_time is not None and (t - self._last_time) < self.min_interval_s:
            self.n_skipped_interval += 1
            return False, float('nan')
        if self._last_thumb is None or self._last_thumb.shape != thumb.shape:
            score = float('nan')
        else:
            score = float(np.mean(np.abs(thumb.astype(np.int16) - self._last_thumb.astype(np.int16))))
            if score < self.diff_threshold:
                self.n_skipped_similar += 1
                return False, score
        self._last_time = t
        self._last_thumb = thumb
        self.n_kept += 1
        return True, score


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _fmt(v: Optional[float], nd: int = 4) -> str:
    if v is None or not math.isfinite(v):
        return ''
    return f'{v:.{nd}f}'


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out-root', required=True, help='directory that holds session_* folders (put it on the HDD)')
    p.add_argument('--place', required=True, help='location label, e.g. corridor3F, lobby-glossy')
    p.add_argument('--date', default=None, help='session date YYYYMMDD (default: today)')
    p.add_argument('--topic', default='/camera/image_raw/compressed')
    p.add_argument('--camera-info-topic', default='/camera/camera_info', help="'' disables the snapshot")
    p.add_argument('--odom-topic', default='/odom', help="'' disables odom logging")
    p.add_argument('--min-interval', type=float, default=0.5, help='seconds between kept frames (default 0.5)')
    p.add_argument('--diff-threshold', type=float, default=6.0,
                   help='min mean abs diff (0-255) of 1/8-scale gray thumbnail vs last kept frame (default 6.0)')
    p.add_argument('--max-frames', type=int, default=0, help='stop after this many kept frames (0 = unlimited)')
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if not HAVE_CV2:
        print('opencv-python (cv2) is required', file=sys.stderr)
        return 2

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage

    date_str = args.date or _dt.date.today().strftime('%Y%m%d')
    if not re.fullmatch(r'\d{8}', date_str):
        print(f'--date must be YYYYMMDD, got {date_str!r}', file=sys.stderr)
        return 2
    session_dir = make_session_dir(os.path.abspath(args.out_root), date_str, args.place)
    session_name = os.path.basename(session_dir)

    class FrameCollector(Node):
        def __init__(self):
            super().__init__('tb3_frame_collector')
            self.dedup = FrameDeduper(args.min_interval, args.diff_threshold)
            self.n_non_jpeg = 0
            self.n_decode_fail = 0
            self.camera_info: Optional[Dict[str, Any]] = None
            self.odom: Optional[Tuple[float, float, float, float]] = None
            self.done = False
            self.started = time.time()
            self.meta_fh = open(os.path.join(session_dir, 'meta.csv'), 'w', newline='')
            self.meta = csv.DictWriter(self.meta_fh, fieldnames=META_FIELDS)
            self.meta.writeheader()
            self.meta_fh.flush()

            self.create_subscription(CompressedImage, args.topic, self.cb_image, qos_profile_sensor_data)
            if args.camera_info_topic:
                self._info_sub = self.create_subscription(
                    CameraInfo, args.camera_info_topic, self.cb_info, qos_profile_sensor_data)
            if args.odom_topic:
                from nav_msgs.msg import Odometry
                self.create_subscription(Odometry, args.odom_topic, self.cb_odom, 10)
            self.write_session_json()
            self.get_logger().info(f'Recording {args.topic} -> {session_dir}')

        def cb_info(self, msg):
            if self.camera_info is None:
                self.camera_info = {
                    'width': int(msg.width), 'height': int(msg.height),
                    'k': [float(v) for v in msg.k], 'd': [float(v) for v in msg.d],
                    'distortion_model': str(msg.distortion_model), 'frame_id': str(msg.header.frame_id),
                }
                self.write_session_json()
                self.get_logger().info(f"camera_info: fx={msg.k[0]:.2f} fy={msg.k[4]:.2f}")

        def cb_odom(self, msg):
            q = msg.pose.pose.orientation
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.odom = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                         yaw_from_quaternion(q.x, q.y, q.z, q.w), stamp)

        def cb_image(self, msg):
            if self.done:
                return
            data = bytes(msg.data)
            size = jpeg_size(data)
            if size is None:
                self.n_non_jpeg += 1
                if self.n_non_jpeg == 1:
                    self.get_logger().warn(f"Frame is not JPEG (format={msg.format!r}); such frames are skipped.")
                return
            thumb = jpeg_thumbnail(data)
            if thumb is None:
                self.n_decode_fail += 1
                return
            recv = time.time()
            keep, score = self.dedup.consider(recv, thumb)
            if not keep:
                return
            seq = self.dedup.n_kept - 1
            fname = f'{seq:06d}.jpg'
            with open(os.path.join(session_dir, fname), 'wb') as fh:
                fh.write(data)
            odom = self.odom
            self.meta.writerow({
                'file': fname, 'seq': seq,
                'stamp_sec': f'{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9:.6f}',
                'recv_time': f'{recv:.6f}', 'width': size[0], 'height': size[1], 'bytes': len(data),
                'diff_score': _fmt(score, 3),
                'odom_x': _fmt(odom[0]) if odom else '', 'odom_y': _fmt(odom[1]) if odom else '',
                'odom_yaw': _fmt(odom[2]) if odom else '', 'odom_stamp_sec': _fmt(odom[3], 6) if odom else '',
            })
            self.meta_fh.flush()
            if self.dedup.n_kept % 25 == 0:
                self.get_logger().info(
                    f'kept {self.dedup.n_kept} / seen {self.dedup.n_seen} '
                    f'(similar-skip {self.dedup.n_skipped_similar})')
            if args.max_frames > 0 and self.dedup.n_kept >= args.max_frames:
                self.done = True

        def write_session_json(self):
            d = self.dedup
            info = {
                'session': session_name, 'place': sanitize_place(args.place), 'date': date_str,
                'topic': args.topic, 'odom_topic': args.odom_topic,
                'min_interval_s': d.min_interval_s, 'diff_threshold': d.diff_threshold,
                'started_unix': self.started, 'ended_unix': time.time(),
                'n_seen': d.n_seen, 'n_kept': d.n_kept,
                'n_skipped_interval': d.n_skipped_interval, 'n_skipped_similar': d.n_skipped_similar,
                'n_non_jpeg': self.n_non_jpeg, 'n_decode_fail': self.n_decode_fail,
                'camera_info': self.camera_info,
            }
            tmp = os.path.join(session_dir, 'session.json.tmp')
            with open(tmp, 'w') as fh:
                json.dump(info, fh, indent=2)
            os.replace(tmp, os.path.join(session_dir, 'session.json'))

        def close(self):
            self.write_session_json()
            self.meta_fh.close()

    rclpy.init()
    node = FrameCollector()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        d = node.dedup
        print(f'\n[{session_name}] kept {d.n_kept} / seen {d.n_seen} '
              f'(interval-skip {d.n_skipped_interval}, similar-skip {d.n_skipped_similar}, '
              f'non-jpeg {node.n_non_jpeg}) -> {session_dir}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
