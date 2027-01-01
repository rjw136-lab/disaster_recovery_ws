"""Read only the latest local camera frame. Publish floor observations even before link loss."""
import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from disaster_recovery.camera_mount import default_mount_path
from disaster_recovery.low_box_detector import BoxDetector
from disaster_recovery.onboard_yolo_supervisor import ThermalGovernor, read_temp_c


def usable_exposure(bgr):
    """Reject blackouts, saturation and featureless sensor data before inference."""
    luma = cv2.cvtColor(bgr[::8, ::8], cv2.COLOR_BGR2GRAY)
    return (np.count_nonzero(luma >= 16) >= .01*luma.size
            and np.count_nonzero(luma <= 239) >= .01*luma.size
            and cv2.meanStdDev(luma)[1][0, 0] >= 3.)


class LowBoxNode(Node):
    """Independent process so detection cannot block the recovery executor or heartbeat."""

    def __init__(self, detector=None, **kwargs):
        super().__init__('low_box_node', **kwargs)
        cv2.setNumThreads(1)
        model = self.declare_parameter('model_path', '').value
        params = self.declare_parameter('camera_params', default_mount_path()).value
        self.detector = detector if detector is not None else BoxDetector(model, params)
        self.get_logger().info("Box input conversion: " + (
            "C++" if getattr(self.detector, 'pack', None) is not None else "OpenCV"))
        self.thermal = ThermalGovernor(rate_hz=20., backoff_rate_hz=5.)
        self.unusable = self.uncertain = self.rechecked = 0
        self.last = self.last_start = -float('inf')
        self.frames = self.hits = self.errors = self.drops = 0
        self.elapsed_ms = self.max_age_ms = 0.
        self.since = time.monotonic()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.out = self.create_publisher(String, '/robot_local/low_boxes', qos)
        self.status = self.create_publisher(String, '/low_box/status', 1)
        self.input = self.create_subscription(CompressedImage, '/robot_local/camera/image_raw/compressed',
                                              self.on_image, qos)
        self.create_timer(1., self.report)

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        now = self.now_sec()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now < self.last_start:
            self.last = self.last_start = -float('inf')
        if (not stamp or stamp <= self.last or not -.01 <= now-stamp <= .15
                or (self.thermal.backoff and now-self.last_start < .199)):
            self.drops += 1
            return
        self.last, self.last_start = stamp, now
        start = time.perf_counter()
        try:
            bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (480, 640, 3):
                self.drops += 1
                return
            # In an unlit room the mask can follow JPEG noise. Neither a false
            # box nor an empty message (a clearance observation) is appropriate.
            if not usable_exposure(bgr):
                self.unusable += 1
                return
            boxes = self.detector.detect_camera(bgr, stamp=stamp)
            observation = {'stamp': stamp, 'boxes': boxes}
            if self.detector.evidence.uncertain:
                observation['uncertain'] = True
            elif not boxes and getattr(self.detector, 'floor_ambiguous', False):
                observation['floor_ambiguous'] = True
            elif not boxes and getattr(self.detector, 'floor_hint', None) is not None:
                observation['floor_hint'] = self.detector.floor_hint
            payload = json.dumps(observation, allow_nan=False, separators=(',', ':'))
        except Exception as exc:
            self.errors += 1
            self.get_logger().warn(f'Low box image rejected: {exc}', throttle_duration_sec=5.)
            return
        age = self.now_sec() - stamp
        if not -.01 <= age <= .25:
            self.drops += 1
            return
        self.out.publish(String(data=payload))
        self.frames += 1
        self.hits += int(bool(boxes))
        self.uncertain += int(self.detector.evidence.uncertain)
        self.rechecked += int(self.detector.evidence.rechecked)
        self.elapsed_ms += (time.perf_counter()-start) * 1000.
        self.max_age_ms = max(self.max_age_ms, age*1000.)

    def report(self):
        now = time.monotonic()
        temp = read_temp_c('/sys/class/thermal/thermal_zone0/temp')
        self.thermal.update(temp)
        status = dict(fps=round(self.frames/max(1.e-6, now-self.since), 2),
                      frames=self.frames, positive_frames=self.hits, unusable=self.unusable,
                      dropped=self.drops, errors=self.errors, uncertain=self.uncertain,
                      near_model=self.detector.near is not None, rechecked=self.rechecked,
                      temp_c=temp, thermal_backoff=self.thermal.backoff,
                      mean_ms=round(self.elapsed_ms/self.frames, 2) if self.frames else None,
                      max_age_ms=round(self.max_age_ms, 2) if self.frames else None)
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))
        self.since = now
        self.unusable = self.uncertain = self.rechecked = 0
        self.frames = self.hits = self.errors = self.drops = 0
        self.elapsed_ms = self.max_age_ms = 0.


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LowBoxNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
