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
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Protocol, Tuple

# Keep OpenBLAS/MKL single-threaded before numpy/cv2 initialise BLAS pools on RPi 4 (§6.3).
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import Header, String  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from disaster_recovery.onboard_yolo_geometry import (  # noqa: E402
    CameraExtrinsics,
    GroundGuards,
    GroundProjector,
    ROTATIONS,
    base_to_odom,
    rotate_frame,
)
from disaster_recovery.onboard_yolo_runtime import (  # noqa: E402
    EXPECTED_NAMES,
    NcnnDetector,
    check_manifest,
    load_manifest,
    set_thread_env,
)
from disaster_recovery.onboard_yolo_supervisor import (  # noqa: E402
    FailoverSupervisor,
    ThermalGovernor,
    read_temp_c,
    read_throttled,
)
from disaster_recovery.onboard_yolo_tracker import (  # noqa: E402
    Detection,
    OnboardTracker,
    TrackerConfig,
    build_payload,
    run_index_from_time,
)
from disaster_recovery.semantic_mapper_core import CameraIntrinsics  # noqa: E402

MODEL_IMGSZ = 416
THROTTLED_PATH = '/sys/devices/platform/soc/soc:firmware/get_throttled'
DROP_REASONS = ('stale_frame', 'tf', 'decode', 'horizon', 'range', 'error')
LATENCY_STAGES = ('decode', 'infer', 'post', 'total')
LATENCY_EMA_ALPHA = 0.2

# Every parameter and its default (design §6.10); config/onboard_yolo_params.yaml carries the same values.
PARAM_DEFAULTS: Dict[str, Any] = {
    'model_dir': '',
    'image_topic': '/robot_local/camera/image_raw/compressed',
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
    'deadline_dispatch': False,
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
    'camera_roll_deg': 0.0,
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


@dataclass(frozen=True)
class _FrameJob:
    raw_bytes: bytes
    pose: Tuple[float, float, float]
    stamp_s: float
    start_s: float
    epoch: int


@dataclass(frozen=True)
class _FrameResult:
    epoch: int
    stamp_s: float
    start_s: float
    dets: List[Detection]
    drop_decode: bool
    drop_horizon: int
    drop_range: int
    latencies_ms: Optional[Tuple[float, float, float]]
    error: Optional[Exception]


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
        self._last_start: Optional[float] = None
        self._last_tick: Optional[float] = None
        self._deadline_timer = None
        self._result_ready = None
        self._last_thermal = -math.inf
        self._temp_c: Optional[float] = None
        self._throttled: Optional[str] = None
        self._lat_last: Dict[str, float] = {}
        self._lat_avg: Dict[str, float] = {}
        self._active_epoch = 0
        self._worker_lock = threading.Lock()
        self._job_event = threading.Event()
        self._pending_job: Optional[_FrameJob] = None
        self._pending_result: Optional[_FrameResult] = None
        self._worker_busy = False
        self._stop_worker = False
        self._worker: Optional[threading.Thread] = None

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
        rot_for_proj = self._rotation if self._rotation in ROTATIONS else 0
        self._projector = GroundProjector(
            CameraIntrinsics(fx=float(p['fx']), fy=float(p['fy']), cx=float(p['cx']), cy=float(p['cy']),
                             width=int(p['image_width']), height=int(p['image_height'])),
            [float(c) for c in p['dist_coeffs']],
            CameraExtrinsics(height_m=float(p['camera_height_m']), pitch_deg=float(p['camera_pitch_deg']),
                             yaw_deg=float(p['camera_yaw_deg']), offset_x_m=float(p['camera_offset_x_m']),
                             offset_y_m=float(p['camera_offset_y_m']), roll_deg=float(p['camera_roll_deg'])),
            GroundGuards(min_depression_deg=float(p['min_depression_deg']), min_range_m=float(p['min_range_m']),
                         max_range_m=float(p['max_range_m']), bottom_margin_px=int(p['bottom_margin_px'])),
            rotation_deg=rot_for_proj)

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
        # Keep heartbeat and temperature supervision on the original timer. An optional
        # guard wakes the executor on completion, then a one-shot timer waits out the rate limit.
        if p['deadline_dispatch']:
            self._deadline_timer = self.create_timer(0.1, self._on_deadline)
            self._deadline_timer.cancel()
            self._result_ready = self.create_guard_condition(self._tick)
        self._worker = threading.Thread(target=self._worker_loop, name='onboard_yolo_worker', daemon=True)
        self._worker.start()
        self.create_subscription(Header, str(p['heartbeat_topic']), self._cb_heartbeat, reliable)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"onboard YOLO ready (IDLE): rate {self._rate_hz} Hz, conf {p['conf_thres']}, "
            f"camera h {p['camera_height_m']} m pitch {p['camera_pitch_deg']} yaw {p['camera_yaw_deg']} "
            f"roll {p['camera_roll_deg']} deg")

    def destroy_node(self) -> bool:
        if self._worker is not None:
            with self._worker_lock:
                self._stop_worker = True
                self._pending_job = None
            self._job_event.set()
            self._worker.join(timeout=2.0)
            self._worker = None
        return super().destroy_node()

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
        self._active_epoch += 1
        self._state = 'DISABLED'
        self._reason = reason
        self._drop_image_sub()
        self.get_logger().error(f'onboard YOLO DISABLED: {reason}')

    def _drop_image_sub(self) -> None:
        if self._deadline_timer is not None:
            self._deadline_timer.cancel()
        self._last_start = None
        if self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
        self._latest = None

    def _enter_active(self, now: float) -> None:
        self._active_epoch += 1
        self._tracker.reset()
        self._latest = None
        self._next_due = now + 0.1
        self._arm_deadline()
        self._image_sub = self.create_subscription(
            CompressedImage, str(self._p['image_topic']), self._cb_image, self._image_qos)
        self._state = 'ACTIVE'
        self.get_logger().warning('heartbeat lost: onboard YOLO ACTIVE')

    def _enter_idle(self) -> None:
        self._active_epoch += 1
        self._drop_image_sub()
        self._state = 'IDLE'
        self.get_logger().info('heartbeat steady again: onboard YOLO IDLE')

    # -------------------------------------------------------------- callbacks
    def _cb_heartbeat(self, _msg: Any) -> None:
        self._sup.on_heartbeat(self._now())

    def _frame_time(self, msg: Any, recv_s: float) -> float:
        """Prefer non-zero header.stamp on the shared RPi clock; fall back to receive time if unset or > 60 s off."""
        header = getattr(msg, 'header', None)
        stamp = getattr(header, 'stamp', None)
        if stamp is not None:
            sec = int(getattr(stamp, 'sec', 0))
            nsec = int(getattr(stamp, 'nanosec', 0))
            if sec != 0 or nsec != 0:
                stamp_s = float(sec) + float(nsec) * 1e-9
                if abs(recv_s - stamp_s) <= 60.0:
                    return stamp_s
        return recv_s

    def _cb_image(self, msg: Any) -> None:
        recv_s = self._now()
        self._latest = (msg, self._frame_time(msg, recv_s))

    def _tf_pose(self) -> Optional[Tuple[float, float, float]]:
        """The latest odom -> base pose (x, y, yaw), or None when TF has none."""
        try:
            tf = self._tf_buffer.lookup_transform(str(self._p['odom_frame']), str(self._p['base_frame']), Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), float(yaw)

    def _arm_deadline(self) -> None:
        timer = self._deadline_timer
        if timer is not None and timer.is_canceled():
            remaining = self._next_due - self._now()
            timer.timer_period_ns = max(1_000_000, math.ceil(remaining * 1e9))
            timer.reset()

    def _on_deadline(self) -> None:
        self._deadline_timer.cancel()
        self._tick()

    def _tick(self) -> None:
        """10 Hz non-blocking loop: thermal check, failover state, drain worker result, dispatch next frame (§6.3)."""
        if self._state == 'DISABLED':
            return
        now = self._now()
        previous_tick = self._last_tick
        self._last_tick = now
        if self._deadline_timer is not None and (
            (previous_tick is not None and now < previous_tick)
            or (self._last_start is not None and now < self._last_start)
        ):
            # A ROS clock reset must not mix old results or wait for an absolute time in a past epoch.
            self._active_epoch += 1
            self._tracker.reset()
            self._latest = None
            self._last_start = None
            self._last_thermal = -math.inf
            self._deadline_timer.cancel()
            self._next_due = now + 1.0 / self._rate_hz
        if now - self._last_thermal >= 1.0:
            self._last_thermal = now
            self._temp_c = read_temp_c(str(self._p['thermal_zone_path']))
            self._throttled = read_throttled(THROTTLED_PATH)
            self._rate_hz = self._gov.update(self._temp_c)
        active = self._sup.update(now)
        if active and self._state == 'IDLE':
            self._enter_active(now)
            return
        if not active and self._state == 'ACTIVE':
            self._enter_idle()
        self._consume_result(now)
        if self._state != 'ACTIVE':
            return
        if self._deadline_timer is not None and self._last_start is not None:
            self._next_due = max(self._next_due, self._last_start + 1.0 / self._rate_hz)
        if now < self._next_due:
            self._arm_deadline()
            return
        with self._worker_lock:
            # A result may have arrived just after _consume_result released the lock.
            if self._worker_busy or self._pending_result is not None:
                return
        if self._deadline_timer is not None:
            self._deadline_timer.cancel()
        self._dispatch_frame(now)
        if self._deadline_timer is not None and self._next_due > now:
            # No fresh frame or pose. Keep the existing retry delay.
            self._arm_deadline()

    def _dispatch_frame(self, now: float) -> None:
        """Take the latest fresh frame and pose on the ROS thread, then hand heavy decode/NCNN work to the worker."""
        item, self._latest = self._latest, None
        if item is None or now - item[1] > float(self._p['max_frame_age_s']):
            self._drops['stale_frame'] += 1
            self._next_due = now + 0.1
            return
        raw_bytes = bytes(item[0].data)
        if not raw_bytes:
            self._drops['decode'] += 1
            self._next_due = now + 0.1
            return
        pose = self._pose_provider()  # fixed when the frame is taken, before the ~0.3 s inference (§6.5)
        if pose is None:
            self._drops['tf'] += 1
            self._next_due = now + 0.1
            return
        if self._deadline_timer is not None:
            # The transform lookup can take time. Limit from handoff, and reject frames that aged in the meantime.
            handoff = self._now()
            if handoff < now or handoff - item[1] > float(self._p['max_frame_age_s']):
                self._drops['stale_frame'] += 1
                self._next_due = handoff + 0.1
                return
            now = handoff
        job = _FrameJob(raw_bytes=raw_bytes, pose=pose, stamp_s=item[1], start_s=now, epoch=self._active_epoch)
        with self._worker_lock:
            self._pending_job = job
            self._worker_busy = True
        self._last_start = now
        self._job_event.set()

    def _worker_loop(self) -> None:
        while True:
            self._job_event.wait()
            self._job_event.clear()
            with self._worker_lock:
                if self._stop_worker:
                    return
                job = self._pending_job
                self._pending_job = None
            if job is None:
                continue
            res = self._run_job(job)
            with self._worker_lock:
                if self._stop_worker:
                    return
                self._pending_result = res
                self._worker_busy = False
                if self._result_ready is not None:
                    try:
                        self._result_ready.trigger()
                    except RuntimeError:
                        # Shutdown can race with a completed job. Periodic polling also drains results.
                        if not rclpy.ok(context=self.context):
                            return

    def _run_job(self, job: _FrameJob) -> _FrameResult:
        """Decode, rotate, infer and project on the worker thread so /heartbeat callbacks are never blocked."""
        p = self._p
        try:
            if not job.raw_bytes:
                return _FrameResult(job.epoch, job.stamp_s, job.start_s, [], True, 0, 0, None, None)
            t0 = time.perf_counter()
            bgr = cv2.imdecode(np.frombuffer(job.raw_bytes, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.size == 0:
                return _FrameResult(job.epoch, job.stamp_s, job.start_s, [], True, 0, 0, None, None)
            bgr = rotate_frame(bgr, self._rotation)
            t1 = time.perf_counter()
            assert self._detector is not None
            boxes = self._detector.detect(bgr, float(p['conf_thres']), float(p['iou_thres']), int(p['max_det']))
            t2 = time.perf_counter()
            h, w = bgr.shape[:2]
            dets: List[Detection] = []
            drop_horizon = 0
            drop_range = 0
            for row in np.asarray(boxes, dtype=np.float64).reshape(-1, 6):
                pt, reason = self._projector.project_box(row[:4].tolist(), w, h)
                if pt is None:
                    if reason == 'horizon':
                        drop_horizon += 1
                    elif reason == 'range':
                        drop_range += 1
                    continue
                ox, oy = base_to_odom(pt.x, pt.y, job.pose)
                dets.append(Detection(class_id=int(row[5]), x=ox, y=oy, conf=float(row[4]), truncated=pt.truncated))
            t3 = time.perf_counter()
            lat = (1000.0 * (t1 - t0), 1000.0 * (t2 - t1), 1000.0 * (t3 - t2))
            return _FrameResult(job.epoch, job.stamp_s, job.start_s, dets, False, drop_horizon, drop_range, lat, None)
        except Exception as e:  # one bad frame must not stop the node; ten in a row disable it (§6.9)
            return _FrameResult(job.epoch, job.stamp_s, job.start_s, [], False, 0, 0, None, e)

    def _consume_result(self, now: float) -> None:
        with self._worker_lock:
            res = self._pending_result
            self._pending_result = None
        if res is None:
            return
        if self._state != 'ACTIVE' or res.epoch != self._active_epoch:
            return
        if res.error is not None:
            self._drops['error'] += 1
            self._consecutive_errors += 1
            self.get_logger().warning(f'frame skipped after an error: {res.error!r}')
            limit = int(self._p['max_consecutive_errors'])
            if self._consecutive_errors >= limit:
                self._disable(f'{limit} consecutive processing errors, last: {res.error!r}')
                return
            self._next_due = max(res.start_s + 1.0 / self._rate_hz, now)
            return
        if res.drop_decode:
            self._last_start = None
            self._drops['decode'] += 1
            self._next_due = now + 0.1
            return
        self._consecutive_errors = 0
        self._frames += 1
        self._drops['horizon'] += res.drop_horizon
        self._drops['range'] += res.drop_range
        t_track0 = time.perf_counter()
        self._tracker.update(res.dets, now)
        views = self._tracker.publishable(now)
        if views and self._sup.should_publish(now):
            msg = String()
            msg.data = build_payload(views, self._names, self._radii, frame_id=str(self._p['odom_frame']))
            self._pub_out.publish(msg)
            self._published += 1
        t_track1 = time.perf_counter()
        if res.latencies_ms is not None:
            dec_ms, inf_ms, proj_ms = res.latencies_ms
            post_ms = proj_ms + 1000.0 * (t_track1 - t_track0)
            for stage, ms in zip(LATENCY_STAGES, (dec_ms, inf_ms, post_ms, dec_ms + inf_ms + post_ms)):
                self._lat_last[stage] = ms
                prev = self._lat_avg.get(stage)
                self._lat_avg[stage] = ms if prev is None else LATENCY_EMA_ALPHA * ms + (1.0 - LATENCY_EMA_ALPHA) * prev
        # A late frame does not queue more work: the next one starts at the next tick.
        self._next_due = max(res.start_s + 1.0 / self._rate_hz, now)

    def _publish_status(self) -> None:
        """1 Hz, every state (design §6.8); latency averages are an EMA with alpha 0.2."""
        now = self._now()
        age = self._sup.seconds_since_heartbeat(now)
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
            'tracks': self._tracker.live_count(now),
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
