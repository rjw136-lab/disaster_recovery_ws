"""Onboard YOLO26n emergency detector, stage 3 (#56; docs/2026-12-06_온보드_YOLO26n_3단계_노드_설계.md).

Runs on the robot and works only while the Host is unreachable: when /heartbeat stops for heartbeat_timeout_s it
subscribes to the compressed camera image, runs the NCNN FP32 model at 2.5 Hz (1.5 Hz when the SoC is hot), puts
each box's bottom centre on the floor, tracks the points in odom and publishes /semantic_map/cached_objects in the
Host's format, so the controller's SemanticObjectCache keeps low obstacles (ch1) and people (ch2) during the outage.
When the link is back and steady it unsubscribes again. A status JSON goes out at 1 Hz in every state.

It stays DISABLED (status only) when the camera extrinsics are not calibrated (camera_height_m <= 0), or when the
model folder, its manifest, ncnn or the warm-up inference is not what the node expects. It never publishes /cmd_vel
and never changes a controller parameter.
"""
import json
import math
import time
from typing import Any, Callable, Dict, List, Optional, Protocol, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from disaster_recovery.onboard_yolo_geometry import (
    CameraExtrinsics,
    GroundGuards,
    GroundProjector,
    ROTATIONS,
    base_to_odom,
    rotate_camera,
    rotate_frame,
)
from disaster_recovery.onboard_yolo_runtime import (
    EXPECTED_NAMES,
    NcnnDetector,
    check_manifest,
    load_manifest,
    set_thread_env,
)
from disaster_recovery.onboard_yolo_supervisor import (
    FailoverSupervisor,
    ThermalGovernor,
    read_temp_c,
    read_throttled,
)
from disaster_recovery.onboard_yolo_tracker import (
    Detection,
    OnboardTracker,
    TrackerConfig,
    build_payload,
    run_index_from_time,
)
from disaster_recovery.semantic_mapper_core import CameraIntrinsics

MODEL_IMGSZ = 416
THROTTLED_PATH = '/sys/devices/platform/soc/soc:firmware/get_throttled'
DROP_REASONS = ('stale_frame', 'tf', 'decode', 'horizon', 'range', 'error')
LATENCY_STAGES = ('decode', 'infer', 'post', 'total')
LATENCY_EMA_ALPHA = 0.2

# Every parameter and its default (design §6.10); config/onboard_yolo_params.yaml carries the same values.
PARAM_DEFAULTS: Dict[str, Any] = {
    'model_dir': '',
    'image_topic': '/camera/image_raw/compressed',
    'heartbeat_topic': '/heartbeat',
    'output_topic': '/semantic_map/cached_objects',
    'status_topic': '/onboard_yolo/status',
    'odom_frame': 'odom',
    'base_frame': 'base_footprint',
    'heartbeat_timeout_s': 3.0,
    'failback_stable_s': 2.0,
    'failback_max_gap_s': 0.5,
    'require_first_heartbeat': True,
    'force_active': False,
    'rate_hz': 2.5,
    'backoff_rate_hz': 1.5,
    'thermal_backoff_c': 76.0,
    'thermal_recover_c': 70.0,
    'thermal_zone_path': '/sys/class/thermal/thermal_zone0/temp',
    'num_threads': 2,
    'conf_thres': 0.40,
    'iou_thres': 0.70,
    'max_det': 50,
    'max_frame_age_s': 0.5,
    'max_consecutive_errors': 10,
    'image_width': 640,
    'image_height': 480,
    'fx': 530.0,
    'fy': 530.0,
    'cx': 320.0,
    'cy': 240.0,
    'dist_coeffs': [0.0, 0.0, 0.0, 0.0, 0.0],
    'rotation_angle': 270,
    'camera_height_m': 0.0,
    'camera_pitch_deg': 0.0,
    'camera_yaw_deg': 0.0,
    'camera_offset_x_m': 0.04,
    'camera_offset_y_m': 0.0,
    'min_depression_deg': 1.0,
    'min_range_m': 0.20,
    'max_range_m': 3.0,
    'bottom_margin_px': 8,
    'median_window': 5,
    'ema_alpha': 0.7,
    'track_ttl_s': 5.0,
    'assoc_gate_low_obstacle_m': 0.5,
    'assoc_gate_person_m': 0.8,
    'min_publish_hits': 3,
    'low_conf_hits_threshold': 3,
    'marker_id_offset': 90000,
    'ch1_radius_m': 0.22,
    'ch2_radius_m': 0.55,
}


class DetectorLike(Protocol):
    names: Dict[int, str]
    imgsz: int

    def detect(self, bgr: np.ndarray, conf_thres: float, iou_thres: float, max_det: int) -> np.ndarray:
        """(K, 6) rows of x1, y1, x2, y2, conf, class in frame pixels."""
        ...

    def warmup(self) -> Optional[str]:
        ...


DetectorFactory = Callable[[str, int], DetectorLike]
PoseProvider = Callable[[], Optional[Tuple[float, float, float]]]


class OnboardYoloNode(Node):
    def __init__(self, detector_factory: Optional[DetectorFactory] = None,
                 pose_provider: Optional[PoseProvider] = None, **node_kwargs: Any):
        super().__init__('onboard_yolo_ncnn_node', **node_kwargs)
        for name, default in PARAM_DEFAULTS.items():
            self.declare_parameter(name, default)
        p = {name: self.get_parameter(name).value for name in PARAM_DEFAULTS}
        self._p = p
        cv2.setNumThreads(1)

        now = self._now()
        self._state = 'IDLE'
        self._reason = ''
        self._detector: Optional[DetectorLike] = None
        self._names: Dict[int, str] = dict(EXPECTED_NAMES)
        self._radii = {0: float(p['ch1_radius_m']), 1: float(p['ch2_radius_m'])}
        self._drops = {k: 0 for k in DROP_REASONS}
        self._frames = 0
        self._published = 0
        self._consecutive_errors = 0
        self._latest: Optional[Tuple[Any, float]] = None
        self._image_sub: Any = None
        self._next_due = now
        self._last_thermal = -math.inf
        self._temp_c: Optional[float] = None
        self._throttled: Optional[str] = None
        self._lat_last: Dict[str, float] = {}
        self._lat_avg: Dict[str, float] = {}

        self._sup = FailoverSupervisor(
            heartbeat_timeout_s=float(p['heartbeat_timeout_s']), failback_stable_s=float(p['failback_stable_s']),
            failback_max_gap_s=float(p['failback_max_gap_s']),
            require_first_heartbeat=bool(p['require_first_heartbeat']), force_active=bool(p['force_active']),
            start_s=now)
        self._gov = ThermalGovernor(rate_hz=float(p['rate_hz']), backoff_rate_hz=float(p['backoff_rate_hz']),
                                    backoff_c=float(p['thermal_backoff_c']), recover_c=float(p['thermal_recover_c']))
        self._rate_hz = self._gov.rate_hz
        # Wall-clock start time, so a restarted node never reuses the marker ids of the previous run (§6.6).
        self._tracker = OnboardTracker(TrackerConfig(
            median_window=int(p['median_window']), ema_alpha=float(p['ema_alpha']),
            track_ttl_s=float(p['track_ttl_s']),
            gates_m={0: float(p['assoc_gate_low_obstacle_m']), 1: float(p['assoc_gate_person_m'])},
            min_publish_hits=int(p['min_publish_hits']), low_conf_hits_threshold=int(p['low_conf_hits_threshold']),
            marker_id_offset=int(p['marker_id_offset']), run_index=run_index_from_time(time.time())))
        # The camera is mounted sideways (#18): frames are turned upright like the Host's, and the intrinsics with them.
        self._rotation = int(p['rotation_angle'])
        k_upright, dist_upright = rotate_camera(
            CameraIntrinsics(fx=float(p['fx']), fy=float(p['fy']), cx=float(p['cx']), cy=float(p['cy']),
                             width=int(p['image_width']), height=int(p['image_height'])),
            [float(c) for c in p['dist_coeffs']], self._rotation if self._rotation in ROTATIONS else 0)
        self._projector = GroundProjector(
            k_upright,
            dist_upright,
            CameraExtrinsics(height_m=float(p['camera_height_m']), pitch_deg=float(p['camera_pitch_deg']),
                             yaw_deg=float(p['camera_yaw_deg']), offset_x_m=float(p['camera_offset_x_m']),
                             offset_y_m=float(p['camera_offset_y_m'])),
            GroundGuards(min_depression_deg=float(p['min_depression_deg']), min_range_m=float(p['min_range_m']),
                         max_range_m=float(p['max_range_m']), bottom_margin_px=int(p['bottom_margin_px'])))

        reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self._image_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                                     depth=1)
        self._pub_status = self.create_publisher(String, str(p['status_topic']), 10)
        self._pub_out = self.create_publisher(String, str(p['output_topic']), reliable)
        self.create_timer(1.0, self._publish_status)

        reason = self._startup(detector_factory)
        if reason:
            self._disable(reason)
            return
        if pose_provider is None:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            pose_provider = self._tf_pose
        self._pose_provider: PoseProvider = pose_provider
        self.create_subscription(Header, str(p['heartbeat_topic']), self._cb_heartbeat, reliable)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"onboard YOLO ready (IDLE): rate {self._rate_hz} Hz, conf {p['conf_thres']}, "
            f"camera h {p['camera_height_m']} m pitch {p['camera_pitch_deg']} deg")

    # ------------------------------------------------------------------ state
    @property
    def state(self) -> str:
        return self._state

    @property
    def disabled_reason(self) -> str:
        return self._reason if self._state == 'DISABLED' else ''

    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _startup(self, detector_factory: Optional[DetectorFactory]) -> str:
        """'' when the node can run, else why it is DISABLED. An injected factory skips the model-folder checks."""
        p = self._p
        if not float(p['camera_height_m']) > 0.0:
            return 'camera extrinsics not calibrated (camera_height_m <= 0)'
        if self._rotation not in ROTATIONS:
            return f'rotation_angle {self._rotation} is not one of {ROTATIONS}'
        model_dir = str(p['model_dir'])
        threads = int(p['num_threads'])
        factory = detector_factory
        if factory is None:
            if not model_dir:
                return 'model_dir is empty'
            try:
                manifest = load_manifest(model_dir)
            except (OSError, ValueError) as e:
                return f'cannot read the model manifest in {model_dir!r}: {e}'
            err = check_manifest(manifest, imgsz=MODEL_IMGSZ)
            if err:
                return f'model manifest mismatch: {err}'
            set_thread_env(threads)
            factory = NcnnDetector
        try:
            detector = factory(model_dir, threads)
        except Exception as e:  # ImportError of ncnn, a load failure: the node cannot run, say why
            return f'cannot load the model: {e!r}'
        names = {int(k): str(v) for k, v in dict(detector.names).items()}
        if int(detector.imgsz) != MODEL_IMGSZ or names != EXPECTED_NAMES:
            return f'model is imgsz {detector.imgsz} with names {names}, expected {MODEL_IMGSZ} and {EXPECTED_NAMES}'
        err = detector.warmup()
        if err:
            return err
        self._detector = detector
        self._names = names
        return ''

    def _disable(self, reason: str) -> None:
        self._state = 'DISABLED'
        self._reason = reason
        self._drop_image_sub()
        self.get_logger().error(f'onboard YOLO DISABLED: {reason}')

    def _drop_image_sub(self) -> None:
        if self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
        self._latest = None

    def _enter_active(self, now: float) -> None:
        self._tracker.reset()
        self._latest = None
        self._next_due = now
        self._image_sub = self.create_subscription(
            CompressedImage, str(self._p['image_topic']), self._cb_image, self._image_qos)
        self._state = 'ACTIVE'
        self.get_logger().warning('heartbeat lost: onboard YOLO ACTIVE')

    def _enter_idle(self) -> None:
        self._drop_image_sub()
        self._state = 'IDLE'
        self.get_logger().info('heartbeat steady again: onboard YOLO IDLE')

    # -------------------------------------------------------------- callbacks
    def _cb_heartbeat(self, _msg: Any) -> None:
        self._sup.on_heartbeat(self._now())

    def _cb_image(self, msg: Any) -> None:
        self._latest = (msg, self._now())

    def _tf_pose(self) -> Optional[Tuple[float, float, float]]:
        """The latest odom -> base pose (x, y, yaw), or None when TF has none."""
        try:
            tf = self._tf_buffer.lookup_transform(str(self._p['odom_frame']), str(self._p['base_frame']), Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), float(yaw)

    def _tick(self) -> None:
        """10 Hz: thermal check once a second, failover state, then one frame when ACTIVE and due (§6.3)."""
        if self._state == 'DISABLED':
            return
        now = self._now()
        if now - self._last_thermal >= 1.0:
            self._last_thermal = now
            self._temp_c = read_temp_c(str(self._p['thermal_zone_path']))
            self._throttled = read_throttled(THROTTLED_PATH)
            self._rate_hz = self._gov.update(self._temp_c)
        active = self._sup.update(now)
        if active and self._state == 'IDLE':
            self._enter_active(now)
        elif not active and self._state == 'ACTIVE':
            self._enter_idle()
        if self._state != 'ACTIVE' or now < self._next_due:
            return
        try:
            self._process(now)
            self._consecutive_errors = 0
        except Exception as e:  # one bad frame must not stop the node; ten in a row disable it (§6.9)
            self._drops['error'] += 1
            self._consecutive_errors += 1
            self.get_logger().warning(f'frame skipped after an error: {e!r}')
            limit = int(self._p['max_consecutive_errors'])
            if self._consecutive_errors >= limit:
                self._disable(f'{limit} consecutive processing errors, last: {e!r}')
                return
        # A late frame does not queue more work: the next one starts at the next tick.
        self._next_due = max(now + 1.0 / self._rate_hz, self._now())

    def _process(self, now: float) -> None:
        """One frame in the order of design §6.3."""
        p = self._p
        item, self._latest = self._latest, None
        if item is None or now - item[1] > float(p['max_frame_age_s']):
            self._drops['stale_frame'] += 1
            return
        pose = self._pose_provider()  # fixed when the frame is taken, before the ~0.3 s inference (§6.5)
        if pose is None:
            self._drops['tf'] += 1
            return
        t0 = time.perf_counter()
        bgr = cv2.imdecode(np.frombuffer(item[0].data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.size == 0:
            self._drops['decode'] += 1
            return
        bgr = rotate_frame(bgr, self._rotation)
        self._frames += 1
        t1 = time.perf_counter()
        assert self._detector is not None
        boxes = self._detector.detect(bgr, float(p['conf_thres']), float(p['iou_thres']), int(p['max_det']))
        t2 = time.perf_counter()
        h, w = bgr.shape[:2]
        dets: List[Detection] = []
        for row in np.asarray(boxes, dtype=np.float64).reshape(-1, 6):
            pt, reason = self._projector.project_box(row[:4].tolist(), w, h)
            if pt is None:
                self._drops[reason] += 1
                continue
            ox, oy = base_to_odom(pt.x, pt.y, pose)
            dets.append(Detection(class_id=int(row[5]), x=ox, y=oy, conf=float(row[4]), truncated=pt.truncated))
        self._tracker.update(dets, now)
        views = self._tracker.publishable(now)
        if views:
            msg = String()
            msg.data = build_payload(views, self._names, self._radii, frame_id=str(p['odom_frame']))
            self._pub_out.publish(msg)
            self._published += 1
        t3 = time.perf_counter()
        for stage, sec in zip(LATENCY_STAGES, (t1 - t0, t2 - t1, t3 - t2, t3 - t0)):
            ms = 1000.0 * sec
            self._lat_last[stage] = ms
            prev = self._lat_avg.get(stage)
            self._lat_avg[stage] = ms if prev is None else LATENCY_EMA_ALPHA * ms + (1.0 - LATENCY_EMA_ALPHA) * prev

    def _publish_status(self) -> None:
        """1 Hz, every state (design §6.8); latency averages are an EMA with alpha 0.2."""
        age = self._sup.seconds_since_heartbeat(self._now())
        doc = {
            'state': self._state,
            'reason': self._reason,
            'rate_hz': self._rate_hz,
            'temp_c': None if self._temp_c is None else round(self._temp_c, 2),
            'throttled': self._throttled,
            'frames': self._frames,
            'latency_ms': {
                'last': {k: round(v, 2) for k, v in self._lat_last.items()},
                'avg': {k: round(v, 2) for k, v in self._lat_avg.items()},
            },
            'tracks': len(self._tracker),
            'published': self._published,
            'drops': dict(self._drops),
            'heartbeat_age_s': None if age is None else round(age, 3),
        }
        msg = String()
        msg.data = json.dumps(doc)
        self._pub_status.publish(msg)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = OnboardYoloNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
