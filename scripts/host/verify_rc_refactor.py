#!/usr/bin/env python3
"""Behaviour-invariance and timing harness for the recovery_controller refactor (#51).

``trace``, ``bench``, ``profile`` and ``coverage`` need rclpy, so they run inside the ROS 2 Humble container;
``snapshot`` needs git and runs on the host; the others run anywhere. SRC is a package source root: the directory
that holds ``disaster_recovery/`` and ``config/`` (``src/disaster_recovery`` in the repository, or in a snapshot).

  verify_rc_refactor.py snapshot REF                    host: unpack REF's package outside the repository
  verify_rc_refactor.py trace --src SRC --out FILE      closed-loop scenarios -> per-tick JSON trace
  verify_rc_refactor.py diff FILE_A FILE_B              exit 1 at the first difference of any scenario
  verify_rc_refactor.py bench --src SRC [--repeat 5]    per-callback timings over repeated runs (real clock)
  verify_rc_refactor.py benchcmp A.json B.json          median total time per callback, flag > +3 %
  verify_rc_refactor.py profile --src SRC               cProfile of one run per scenario (real clock)
  verify_rc_refactor.py coverage --src SRC [--missing F]  lines of the S1 modules the scenarios execute
  verify_rc_refactor.py comments --base SRC --cand SRC  protected comments of BASE must survive in CAND
  verify_rc_refactor.py astdiff --base SRC --cand SRC [--show]  S1 definitions compared modulo annotations,
                                                        casts and docstring wrapping, wherever they moved

Each scenario runs the real RecoveryController node in its own process, built from SRC's config/recovery_params.yaml
plus per-scenario overrides. Callbacks are called directly (the node is never spun). Before the node is built, Node's
get_clock, get_logger and create_publisher are swapped for a fake ROS clock and recorders, so __init__ already runs
against them. The robot follows the published /cmd_vel in a small simulated room (unicycle model, 360-beam LiDAR ray
cast, odometry with a 3 % / 2 % scale error), so every output feeds back.

``trace`` records, per tick, what the node published and logged, and every attribute of the node that changed (scalars
exactly, arrays by hash, package objects such as the tracker and the planner recursively). It freezes
``time.perf_counter`` so that wall-clock budgets (the planner's A* deadlines) never cut a search short: the trace is
then a function of the code alone, and two runs of the same code must be identical.
"""
import argparse
import ast
import collections
import cProfile
import enum
import hashlib
import io
import json
import math
import os
import pstats
import re
import statistics
import subprocess
import sys
import tarfile
import tempfile
import time
import tokenize
import types
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_SNAPSHOT_ROOT = os.path.abspath(os.path.join(REPO_ROOT, "..", ".rc_snapshots"))
# recovery_controller.py and the modules stage S1 splits out of it: the files ``coverage`` measures.
S1_FILES = ("recovery_controller.py", "recovery_types.py", "recovery_math.py", "asset_paths.py",
            "semantic_object_cache.py", "scan_matching.py", "crossing_lane_scheduler.py")

# --------------------------------------------------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------------------------------------------------
DURATION_S = 70.0
CLOCK_ORIGIN_NS = 100 * 10**9
ROOM = (-1.5, -2.0, 4.5, 3.0)  # x_min, y_min, x_max, y_max of the walls
STATIC_CIRCLES = ((2.4, -0.6, 0.25), (0.6, 1.4, 0.20))
# Operator teleop while the link is up: (t_start, t_end, v, w). About 1.2 m out, a left turn, 0.8 m on.
TELEOP = ((1.0, 9.0, 0.15, 0.0), (9.0, 11.5, 0.08, 0.6), (11.5, 17.0, 0.15, 0.0), (17.0, 18.0, 0.0, 0.0))
LINK_LOST_S = 18.0
# (t_start, t_end, kind): teleop (4-8.3 s), the EMERGENCY_STOP entry at 20.9 s (#50 review 3), backtracking
# (27-31.5 s), and the 60.5 s link restore, which completes about 1.2 s later inside the 60-62.5 s NaN window
# (#50 review 4).
FAULTS = (
    (4.0, 4.5, "pose_nan"),
    (6.0, 6.5, "twist_nonfinite"),
    (7.0, 7.3, "scan_angle_nan"),
    (8.0, 8.3, "pose_far"),
    (20.5, 21.5, "pose_nan"),
    (27.0, 27.5, "scan_angle_nan"),
    (29.0, 29.3, "pose_far"),
    (31.0, 31.5, "twist_nonfinite"),
    (60.0, 62.5, "pose_nan"),
)
PROPOSED = {"recovery_strategy": "proposed", "enable_cbf_safety_shield": True, "enable_dynamic_tracker": True}
# x0, y0, vx, vy, r, t_start, t_end. CROSSING_MOVER crosses the proposed shortcut home about 0.7 m ahead of the robot
# at 25.5 s; BLOCKER stands on the Method A return leg along y = 0. With TD3 off, Method A reaches it at 39.7 s and
# waits in OBSTACLE_HOLD until it vanishes at 40 s.
CROSSING_MOVER = (1.555, -0.75, -0.171, 0.246, 0.15, 20.5, 30.5)
BLOCKER = (0.75, 0.0, 0.0, 0.0, 0.12, 26.0, 40.0)
SEMANTIC_PAYLOAD = {"frame_id": "odom", "objects": [
    {"class_name": "debris", "x": 2.0, "y": -0.4, "radius": 0.2, "channel": 1, "conf": 0.9},
    {"class_name": "person", "x": -0.8, "y": 1.5, "radius": 0.3, "channel": 2, "conf": 0.8},
]}
SCENARIOS: Dict[str, Dict[str, Any]] = {
    "baseline_roundtrip": {"params": {"recovery_strategy": "baseline"}, "restore_s": 62.0},
    "baseline_nonfinite": {"params": {"recovery_strategy": "baseline"}, "faults": True, "restore_s": 60.5},
    "baseline_translate_aruco": {
        "params": {"recovery_strategy": "baseline", "enable_hybrid_tracking": False, "use_aruco_docking": True},
        "mover": BLOCKER, "dock_after_s": 2.0, "restore_s": 64.0},
    "baseline_obstacle_hold": {
        "params": {"recovery_strategy": "baseline", "enable_hybrid_tracking": False, "enable_td3_avoidance": False},
        "mover": BLOCKER, "restore_s": 62.0},
    "proposed_dynamic": {"params": PROPOSED, "mover": CROSSING_MOVER, "semantic": True, "restore_s": 62.0},
    "proposed_nonfinite": {"params": PROPOSED, "faults": True, "restore_s": 60.5},
    "proposed_gas": {"params": PROPOSED, "gas": (1.45, 0.75), "restore_s": None, "reset_s": 66.0},
    "proposed_rl": {"params": dict(PROPOSED, recovery_strategy="proposed_rl", enable_teleop_rl_warmup=True,
                                   enable_lidar_slip_residual=True),
                    "mover": CROSSING_MOVER, "semantic": True, "restore_s": 62.0},
    # The robot's start-up (robot_onboard_real.launch.py): recovery_params_real.yaml, which loads the 4-channel
    # real_tb3_policy_student_phase4.onnx, with the launch's enable_phase4 switching these three on (#54).
    "proposed_rl_phase4": {"params_file": "recovery_params_real.yaml",
                           "params": {"use_semantic_rl_policy": True, "enable_dynamic_tracker": True,
                                      "enable_cbf_safety_shield": True},
                           "mover": CROSSING_MOVER, "semantic": True, "restore_s": 62.0},
}


def _teleop_cmd(t: float) -> Optional[Tuple[float, float]]:
    for t0, t1, v, w in TELEOP:
        if t0 <= t < t1:
            return v, w
    return None


def _fault_at(t: float, spec: Dict[str, Any]) -> Optional[str]:
    if not spec.get("faults"):
        return None
    for t0, t1, kind in FAULTS:
        if t0 <= t < t1:
            return kind
    return None


def _link_up(t: float, spec: Dict[str, Any]) -> bool:
    restore = spec.get("restore_s")
    return t < LINK_LOST_S or (restore is not None and t >= restore)


def _circles_at(t: float, spec: Dict[str, Any]) -> List[Tuple[float, float, float]]:
    circles = list(STATIC_CIRCLES)
    mover = spec.get("mover")
    if mover is not None:
        x0, y0, vx, vy, r, t0, t1 = mover
        if t0 <= t <= t1:
            circles.append((x0 + vx * (t - t0), y0 + vy * (t - t0), r))
    return circles


def _ray_cast(x: float, y: float, th: float, circles: List[Tuple[float, float, float]], n: int = 360,
              r_max: float = 3.5) -> Any:
    import numpy as np

    ang = th + np.arange(n) * (2.0 * math.pi / n)
    dx, dy = np.cos(ang), np.sin(ang)
    best: Any = np.full(n, np.inf)
    x0, y0, x1, y1 = ROOM
    for sx, sy, ex, ey in ((x0, y0, x1 - x0, 0.0), (x1, y0, 0.0, y1 - y0), (x1, y1, x0 - x1, 0.0),
                           (x0, y1, 0.0, y0 - y1)):
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((sx - x) * ey - (sy - y) * ex) / den
            u = ((sx - x) * dy - (sy - y) * dx) / den
        hit = (np.abs(den) > 1e-12) & (t > 0.0) & (u >= 0.0) & (u <= 1.0) & (t < best)
        best = np.where(hit, t, best)
    for cx, cy, r in circles:
        ox, oy = cx - x, cy - y
        b = dx * ox + dy * oy
        disc = b * b - (ox * ox + oy * oy - r * r)
        with np.errstate(invalid="ignore"):
            t = b - np.sqrt(disc)
        hit = (disc >= 0.0) & (t > 0.0) & (t < best)
        best = np.where(hit, t, best)
    best[best > r_max] = np.inf
    return best


# --------------------------------------------------------------------------------------------------------------------
# Child process: one scenario against the RecoveryController found under --src
# --------------------------------------------------------------------------------------------------------------------
class _Recorder:
    """Stands in for the node's logger and publishers; everything lands in the current tick's lists."""

    def __init__(self) -> None:
        self.pubs: List[List[Any]] = []
        self.logs: List[List[str]] = []
        self.cmd = (0.0, 0.0)

    def logger(self) -> Any:
        rec = self

        class _Logger:
            def _log(self, level: str, msg: Any) -> None:
                rec.logs.append([level, str(msg)])

            def debug(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("debug", msg)

            def info(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("info", msg)

            def warn(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("warn", msg)

            def warning(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("warn", msg)

            def error(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("error", msg)

            def fatal(self, msg: Any, *_a: Any, **_k: Any) -> None:
                self._log("fatal", msg)

        return _Logger()

    def publisher(self, name: str) -> Any:
        rec = self

        class _Publisher:
            def publish(self, msg: Any) -> None:
                if hasattr(msg, "linear"):
                    v, w = float(msg.linear.x), float(msg.angular.z)
                    rec.pubs.append([name, repr(v), repr(w)])
                    if name == "/cmd_vel":
                        rec.cmd = (v, w)
                elif hasattr(msg, "data"):
                    data = msg.data
                    rec.pubs.append([name, data if isinstance(data, (bool, str)) else repr(data)])
                else:
                    rec.pubs.append([name, repr(msg)])

        return _Publisher()


class _StateDigest:
    """Address-free JSON snapshot of the node's own attributes, delta-encoded against the previous call.

    Scalars are kept exactly (floats as repr), arrays as shape, dtype and a hash, containers and objects of the
    disaster_recovery package recursively. Anything else is reduced to its type name, so no memory address leaks in.
    """

    MAX_DEPTH = 5
    INLINE_CHARS = 100

    def __init__(self, node: Any, skip: Set[str], np_mod: Any, time_cls: Any) -> None:
        self.node = node
        self.skip = skip
        self.np = np_mod
        self.time_cls = time_cls
        self.prev: Dict[str, str] = {}

    def _fp(self, value: Any, depth: int) -> Any:
        np = self.np
        if value is None or isinstance(value, (bool, str)) or type(value) is int:
            return value
        if type(value) is float:
            return repr(value)
        if isinstance(value, enum.Enum):
            return str(value)
        if isinstance(value, np.ndarray):
            if value.dtype == object:
                return ["nd-object", self._fp(value.tolist(), depth)]
            data = np.ascontiguousarray(value)
            return f"nd{data.shape}{data.dtype}:{hashlib.sha1(data.tobytes()).hexdigest()[:16]}"
        if isinstance(value, (np.generic, int, float)):
            return f"{type(value).__name__}:{value!r}"
        if isinstance(value, self.time_cls):
            return f"time:{value.nanoseconds}"
        if value is self.node:
            return "<node>"
        if depth >= self.MAX_DEPTH:
            return f"<{type(value).__name__}>"
        if isinstance(value, (list, tuple, collections.deque)):
            return [self._fp(v, depth + 1) for v in value]
        if isinstance(value, (set, frozenset)):
            return sorted(json.dumps(self._fp(v, depth + 1), sort_keys=True) for v in value)
        if isinstance(value, dict):
            out = {}
            for k, v in value.items():
                key = str(k)
                out[f"<{type(k).__name__}>" if " at 0x" in key else key] = self._fp(v, depth + 1)
            return out
        if type(value).__module__.startswith("disaster_recovery") and hasattr(value, "__dict__"):
            return {k: self._fp(v, depth + 1) for k, v in vars(value).items()}
        return f"<{type(value).__name__}>"

    def delta(self) -> Dict[str, Any]:
        cur = {name: json.dumps(self._fp(value, 0), sort_keys=True, separators=(",", ":"))
               for name, value in vars(self.node).items() if name not in self.skip}
        changed = {}
        for name, text in cur.items():
            if self.prev.get(name) != text:
                inline = len(text) <= self.INLINE_CHARS
                changed[name] = text if inline else "#" + hashlib.sha1(text.encode()).hexdigest()[:16]
        removed = sorted(set(self.prev) - set(cur))
        self.prev = cur
        return {"changed": changed, "removed": removed}


def _start_line_trace(prefixes: Tuple[str, ...], hits: Dict[str, Set[int]]) -> None:
    """Record every executed line of the S1 files under ``prefixes``; other frames run untraced."""
    wanted = tuple(prefix + fn for prefix in prefixes for fn in S1_FILES)

    def _local(frame: Any, event: str, _arg: Any) -> Any:
        if event == "line":
            hits.setdefault(os.path.basename(frame.f_code.co_filename), set()).add(frame.f_lineno)
        return _local

    def _global(frame: Any, _event: str, _arg: Any) -> Any:
        return _local if frame.f_code.co_filename in wanted else None

    sys.settrace(_global)


def _frozen_perf_counter() -> float:
    return 0.0


def _ros_value(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _wp_repr(wp: Any) -> Optional[List[str]]:
    return None if wp is None else [repr(float(wp.x)), repr(float(wp.y))]


def _run_child(src: str, name: str, mode: str) -> Dict[str, Any]:
    if mode == "trace":
        setattr(time, "perf_counter", _frozen_perf_counter)
    sys.path.insert(0, src)
    import numpy as np
    import rclpy
    from rclpy.clock import ClockType
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float32, Header, String

    import disaster_recovery.recovery_controller as rc

    module_file = os.path.realpath(rc.__file__)
    if not module_file.startswith(os.path.realpath(src) + os.sep):
        raise SystemExit(f"imported {module_file}, not the copy under {src}")
    spec = SCENARIOS[name]
    args = ["--ros-args", "--params-file", os.path.join(src, "config", spec.get("params_file", "recovery_params.yaml"))]
    for key, value in spec["params"].items():
        args += ["-p", f"{key}:={_ros_value(value)}"]
    rclpy.init(args=args)

    rec = _Recorder()
    clock_ns = [CLOCK_ORIGIN_NS]

    class _Clock:
        clock_type = ClockType.ROS_TIME

        def now(self) -> Any:
            return Time(nanoseconds=clock_ns[0], clock_type=ClockType.ROS_TIME)

    fake_clock = _Clock()
    fake_logger = rec.logger()

    def _get_clock(_node: Any) -> Any:
        return fake_clock

    def _get_logger(_node: Any) -> Any:
        return fake_logger

    rclpy_create_publisher = Node.create_publisher

    def _create_publisher(node_: Any, msg_type: Any, topic: str, *a: Any, **k: Any) -> Any:
        if topic in ("/parameter_events", "/rosout"):  # rclpy's own, stamped with the wall clock
            return rclpy_create_publisher(node_, msg_type, topic, *a, **k)
        return rec.publisher(topic)

    probe = Node("verify_rc_probe")
    skip = set(vars(probe))  # rclpy's own Node state, not the controller's
    probe.destroy_node()
    setattr(Node, "get_clock", _get_clock)
    setattr(Node, "get_logger", _get_logger)
    setattr(Node, "create_publisher", _create_publisher)
    lines_hit: Dict[str, Set[int]] = {}
    if mode == "coverage":
        _start_line_trace((os.path.dirname(rc.__file__) + os.sep, os.path.dirname(module_file) + os.sep), lines_hit)
    node = rc.RecoveryController()
    digest = _StateDigest(node, skip, np, Time) if mode == "trace" else None
    init_record = {"logs": rec.logs, "pubs": rec.pubs, "attrs": digest.delta()} if digest is not None else None

    period = 1.0 / max(1.0, float(node.cbf_inner_loop_hz))
    n_ticks = int(round(DURATION_S / period))
    gas = spec.get("gas")
    tx = ty = tth = 0.0  # true pose
    ox = oy = oth = 0.0  # odometry pose
    ticks: List[Dict[str, Any]] = []
    timings: Dict[str, List[int]] = {}
    profiler = cProfile.Profile() if mode == "profile" else None

    def _stamp(msg: Any) -> None:
        header = msg.header if hasattr(msg, "header") else msg  # /heartbeat is a bare std_msgs/Header
        header.stamp.sec = clock_ns[0] // 10**9
        header.stamp.nanosec = clock_ns[0] % 10**9

    def _call(cb_name: str, *cb_args: Any) -> None:
        fn: Callable[..., Any] = getattr(node, cb_name)
        if mode == "bench":
            t0 = time.perf_counter_ns()
            fn(*cb_args)
            timings.setdefault(cb_name, []).append(time.perf_counter_ns() - t0)
        else:
            fn(*cb_args)

    error: Optional[List[str]] = None
    aruco_ticks = 0
    dock_after = spec.get("dock_after_s")
    reset_s = spec.get("reset_s")
    semantic_json = json.dumps(SEMANTIC_PAYLOAD)
    if profiler is not None:
        profiler.enable()
    for k in range(n_ticks):
        t = (k + 1) * period
        clock_ns[0] = CLOCK_ORIGIN_NS + int(round(t * 1e9))
        rec.pubs, rec.logs = [], []
        fault = _fault_at(t, spec)
        try:
            odom = Odometry()
            _stamp(odom)
            odom.pose.pose.position.x = math.nan if fault == "pose_nan" else (1.0e9 if fault == "pose_far" else ox)
            odom.pose.pose.position.y = oy
            odom.pose.pose.orientation.z = math.sin(oth / 2.0)
            odom.pose.pose.orientation.w = math.cos(oth / 2.0)
            v_cmd, w_cmd = rec.cmd
            odom.twist.twist.linear.x = math.nan if fault == "twist_nonfinite" else 1.03 * v_cmd
            odom.twist.twist.angular.z = math.inf if fault == "twist_nonfinite" else 1.02 * w_cmd
            _call("cb_odometry", odom)
            if k % 2 == 0:
                scan = LaserScan()
                _stamp(scan)
                scan.header.frame_id = "base_scan"
                inc = 2.0 * math.pi / 360.0
                scan.angle_min = math.nan if fault == "scan_angle_nan" else 0.0
                scan.angle_increment = inc
                scan.angle_max = scan.angle_min + 359.0 * inc
                scan.range_min = 0.12
                scan.range_max = 3.5
                scan.ranges = [float(r) for r in _ray_cast(tx, ty, tth, _circles_at(t, spec))]
                _call("cb_scan", scan)
            level = 0.0
            if gas is not None:
                level = 0.9 * math.exp(-((math.hypot(tx - gas[0], ty - gas[1]) / 0.35) ** 2))
            _call("cb_gas", Float32(data=float(level)))
            if _link_up(t, spec):
                hb = Header()
                _stamp(hb)
                _call("cb_heartbeat", hb)
                teleop = _teleop_cmd(t)
                if teleop is not None:
                    tw = Twist()
                    tw.linear.x, tw.angular.z = teleop
                    _call("cb_remote_teleop", tw)
            if spec.get("semantic") and k % 10 == 5:
                _call("cb_semantic_cached_objects", String(data=semantic_json))
            if dock_after is not None and str(node.state) == str(rc.SystemState.ARUCO_DOCKING):
                aruco_ticks += 1
                if aruco_ticks == int(round(dock_after / period)):
                    _call("cb_dock_complete", Bool(data=True))
            if reset_s is not None and abs(t - reset_s) < 0.5 * period:
                _call("cb_reset_episode", Bool(data=True))
            _call("control_loop")
        except Exception as exc:  # a crash ends the node: record it and stop, both copies must agree
            error = [type(exc).__name__, str(exc)]
        if digest is not None:
            stack = list(node.waypoint_stack)
            ticks.append({
                "k": k,
                "state": str(node.state),
                "pubs": rec.pubs,
                "logs": rec.logs,
                "pose": [repr(float(node.current_x)), repr(float(node.current_y)), repr(float(node.current_theta))],
                "corr": [repr(float(node.corr_x)), repr(float(node.corr_y)), repr(float(node.corr_th))],
                "stack": [len(stack), _wp_repr(stack[0] if stack else None), _wp_repr(stack[-1] if stack else None)],
                "target": _wp_repr(getattr(node, "active_target_wp", None)),
                "start": _wp_repr(node.start_pose),
                "fault": str(node.fault_reason),
                "error": error,
                "attrs": digest.delta(),
            })
        if error is not None:
            break
        v, w = rec.cmd
        tx, ty, tth = tx + v * math.cos(tth) * period, ty + v * math.sin(tth) * period, tth + w * period
        ox, oy = ox + 1.03 * v * math.cos(oth) * period, oy + 1.03 * v * math.sin(oth) * period
        oth = oth + 1.02 * w * period
    if mode == "coverage":
        sys.settrace(None)
    out: Dict[str, Any] = {"module": module_file, "ticks_run": k + 1, "error": error, "period": period,
                           "rl_loaded": getattr(node, "context_rl_policy", None) is not None,
                           "rl_channels": int(getattr(getattr(node, "context_rl_policy", None), "patch_channels", 0)),
                           "numpy": np.__version__}
    if profiler is not None:
        profiler.disable()
        buf = io.StringIO()
        pstats.Stats(profiler, stream=buf).sort_stats("tottime").print_stats(30)
        out["profile"] = buf.getvalue()
    if digest is not None:
        out["init"] = init_record
        out["ticks"] = ticks
    if mode == "bench":
        out["timings"] = timings
    if mode == "coverage":
        out["lines"] = {fn: sorted(lines) for fn, lines in lines_hit.items()}
    node.destroy_node()
    rclpy.shutdown()
    return out


def _spawn(src: str, name: str, mode: str) -> Dict[str, Any]:
    env = dict(os.environ, PYTHONHASHSEED="0", ROS_DOMAIN_ID="87", ROS_LOCALHOST_ONLY="1")
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tmp:
        out_path = tmp.name
    try:
        proc = subprocess.run(
            [sys.executable, os.path.abspath(__file__), "_child", "--src", src, "--scenario", name, "--mode", mode,
             "--out", out_path],
            env=env, capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            raise SystemExit(
                f"[{name}] child failed ({proc.returncode}):\n{proc.stdout[-2000:]}\n{proc.stderr[-4000:]}")
        with open(out_path, "r", encoding="utf-8") as f:
            return json.load(f)
    finally:
        os.unlink(out_path)


def _selected(names: Optional[List[str]]) -> List[str]:
    chosen = names or list(SCENARIOS)
    unknown = [n for n in chosen if n not in SCENARIOS]
    if unknown:
        raise SystemExit(f"unknown scenario(s): {unknown}; choose from {list(SCENARIOS)}")
    return chosen


# --------------------------------------------------------------------------------------------------------------------
# Subcommands
# --------------------------------------------------------------------------------------------------------------------
def cmd_snapshot(ref: str, root: str) -> int:
    sha = subprocess.check_output(["git", "-C", REPO_ROOT, "rev-parse", "--short=12", ref], text=True).strip()
    dest = os.path.join(root, sha)
    if not os.path.isdir(dest):
        os.makedirs(dest)
        data = subprocess.check_output(
            ["git", "-C", REPO_ROOT, "archive", "--format=tar", sha, "src/disaster_recovery"])
        with tarfile.open(fileobj=io.BytesIO(data)) as tar:
            if hasattr(tarfile, "data_filter"):
                tar.extractall(dest, filter="data")
            else:  # pragma: no cover - Python without the extraction-filter backport
                tar.extractall(dest)
    print(os.path.join(dest, "src", "disaster_recovery"))
    return 0


def cmd_trace(src: str, out: str, names: Optional[List[str]]) -> int:
    result: Dict[str, Any] = {"src": os.path.realpath(src), "scenarios": {}}
    for name in _selected(names):
        res = _spawn(src, name, "trace")
        states = sorted({tick["state"] for tick in res["ticks"]})
        print(f"{name}: {res['ticks_run']} ticks, error={res['error']}, rl_loaded={res['rl_loaded']}, states={states}")
        result["scenarios"][name] = res
    with open(out, "w", encoding="utf-8") as f:
        json.dump(result, f, separators=(",", ":"))
    print(f"trace written to {out} (modules from {result['src']})")
    return 0


def cmd_diff(path_a: str, path_b: str) -> int:
    with open(path_a, "r", encoding="utf-8") as f:
        trace_a = json.load(f)["scenarios"]
    with open(path_b, "r", encoding="utf-8") as f:
        trace_b = json.load(f)["scenarios"]
    status = 0
    for name in sorted(set(trace_a) | set(trace_b)):
        if name not in trace_a or name not in trace_b:
            print(f"{name}: only in {'A' if name in trace_a else 'B'}")
            status = 1
            continue
        init_a, init_b = trace_a[name].get("init"), trace_b[name].get("init")
        if init_a != init_b:
            status = 1
            print(f"{name}: differs right after construction")
            _print_difference("init", init_a, init_b)
            continue
        ticks_a, ticks_b = trace_a[name]["ticks"], trace_b[name]["ticks"]
        first = next((i for i, (a, b) in enumerate(zip(ticks_a, ticks_b)) if a != b), None)
        if first is None and len(ticks_a) == len(ticks_b):
            print(f"{name}: identical ({len(ticks_a)} ticks)")
            continue
        status = 1
        if first is None:
            print(f"{name}: tick counts differ ({len(ticks_a)} vs {len(ticks_b)})")
            continue
        t_first = (first + 1) * float(trace_a[name].get("period", 0.1))
        print(f"{name}: first difference at tick {first} (t = {t_first:.1f} s)")
        _print_difference("tick", ticks_a[first], ticks_b[first])
    return status


def _print_difference(label: str, a: Any, b: Any) -> None:
    if isinstance(a, dict) and isinstance(b, dict):
        for key in sorted(set(a) | set(b)):
            if a.get(key) != b.get(key):
                _print_difference(f"{label}.{key}", a.get(key), b.get(key))
        return
    print(f"  {label}:\n    A={str(a)[:600]}\n    B={str(b)[:600]}")


def _pct(values: List[float], q: float) -> float:
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(round(q * (len(ordered) - 1))))]


def cmd_bench(src: str, repeat: int, names: Optional[List[str]], out: Optional[str]) -> int:
    report: Dict[str, Any] = {"src": os.path.realpath(src), "repeat": repeat, "scenarios": {}}
    print(f"{'scenario':<20} {'callback':<18} {'calls':>6} {'total ms (min/med)':>20} {'median us':>10} {'p95 us':>9}")
    for name in _selected(names):
        runs = [_spawn(src, name, "bench")["timings"] for _ in range(repeat)]
        rows: Dict[str, Any] = {}
        for cb in sorted(runs[0]):
            totals = [sum(run[cb]) / 1e6 for run in runs]
            medians = [statistics.median(run[cb]) / 1e3 for run in runs]
            p95s = [_pct(run[cb], 0.95) / 1e3 for run in runs]
            rows[cb] = {"calls": len(runs[0][cb]), "total_ms_min": min(totals),
                        "total_ms_median": statistics.median(totals), "median_us": statistics.median(medians),
                        "p95_us": statistics.median(p95s)}
            r = rows[cb]
            print(f"{name:<20} {cb:<18} {r['calls']:>6} {r['total_ms_min']:>9.1f}/{r['total_ms_median']:<10.1f} "
                  f"{r['median_us']:>10.1f} {r['p95_us']:>9.1f}")
        report["scenarios"][name] = rows
    if out:
        with open(out, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=1)
        print(f"bench written to {out}")
    return 0


# A callback that adds up to less than this over a whole scenario (a few microseconds per call) moves by several
# per cent between identical runs, so it is printed but not judged.
BENCH_NOISE_FLOOR_MS = 20.0


def cmd_benchcmp(path_a: str, path_b: str, limit_pct: float) -> int:
    """Per scenario and callback, change of the median total time from A to B; exit 1 past +limit_pct."""
    with open(path_a, "r", encoding="utf-8") as f:
        bench_a = json.load(f)["scenarios"]
    with open(path_b, "r", encoding="utf-8") as f:
        bench_b = json.load(f)["scenarios"]
    status = 0
    print(f"{'scenario':<26} {'callback':<28} {'A ms':>8} {'B ms':>8} {'change':>8}")
    for name in sorted(set(bench_a) & set(bench_b)):
        cbs = sorted(set(bench_a[name]) & set(bench_b[name]))
        rows = [(cb, bench_a[name][cb]["total_ms_median"], bench_b[name][cb]["total_ms_median"]) for cb in cbs]
        rows.append(("(all callbacks)", sum(r[1] for r in rows), sum(r[2] for r in rows)))
        for cb, a, b in rows:
            pct = 100.0 * (b - a) / max(a, 1e-9)
            if a < BENCH_NOISE_FLOOR_MS:
                note = "  (not judged: below the noise floor)"
            else:
                note = "  REGRESSION" if pct > limit_pct else ""
                status = 1 if note else status
            print(f"{name:<26} {cb:<28} {a:>8.1f} {b:>8.1f} {pct:>+7.1f}%{note}")
    return status


def cmd_profile(src: str, names: Optional[List[str]]) -> int:
    for name in _selected(names):
        print(f"===== {name} =====")
        print(_spawn(src, name, "profile")["profile"])
    return 0


def _executable_lines(source: str, path: str) -> Set[int]:
    lines: Set[int] = set()
    stack = [compile(source, path, "exec")]
    while stack:
        code = stack.pop()
        lines.update(ln for _, _, ln in code.co_lines() if ln is not None)
        stack.extend(c for c in code.co_consts if isinstance(c, types.CodeType))
    return lines


def _function_spans(source: str) -> List[Tuple[str, int, int]]:
    """(name, first body line, last line) of every module-level function and method; nested defs count as body."""
    spans: List[Tuple[str, int, int]] = []

    def visit(parent: ast.AST, prefix: str) -> None:
        for child in ast.iter_child_nodes(parent):
            if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
                spans.append((prefix + child.name, child.body[0].lineno, child.end_lineno or child.lineno))
            elif isinstance(child, ast.ClassDef):
                visit(child, prefix + child.name + ".")

    visit(ast.parse(source), "")
    return spans


def _ranges(lines: List[int]) -> str:
    out: List[str] = []
    for ln in sorted(lines):
        if out and ln == int(out[-1].split("-")[-1]) + 1:
            out[-1] = f"{out[-1].split('-')[0]}-{ln}"
        else:
            out.append(str(ln))
    return ", ".join(out)


def cmd_coverage(src: str, names: Optional[List[str]], top: int, missing: Optional[str]) -> int:
    hits: Dict[str, Set[int]] = {}
    for name in _selected(names):
        res = _spawn(src, name, "coverage")
        for fn, lines in res["lines"].items():
            hits.setdefault(fn, set()).update(lines)
        print(f"{name}: {res['ticks_run']} ticks, error={res['error']}")
    pkg = os.path.join(src, "disaster_recovery")
    for fn in S1_FILES:
        path = os.path.join(pkg, fn)
        if not os.path.exists(path):
            continue
        with open(path, "r", encoding="utf-8") as f:
            source = f.read()
        exe = _executable_lines(source, path)
        hit = hits.get(fn, set())
        rows = []
        for qual, lo, hi in _function_spans(source):
            body = {ln for ln in exe if lo <= ln <= hi}
            rows.append((qual, body, body & hit))
        n_exe = sum(len(r[1]) for r in rows)
        n_hit = sum(len(r[2]) for r in rows)
        share = 100.0 * n_hit / max(1, n_exe)
        print(f"== {fn}: {n_hit}/{n_exe} executable lines of function bodies run ({share:.1f} %)")
        for qual, body, ran in sorted(rows, key=lambda r: -len(r[1]))[:top]:
            print(f"   {qual:<58} {len(ran):>5}/{len(body):<5} {100.0 * len(ran) / max(1, len(body)):5.1f} %")
        for qual, body, ran in rows:
            if missing and qual.split(".")[-1] == missing:
                print(f"   lines of {qual} never run: {_ranges(sorted(body - ran))}")
    return 0


class _Normalizer(ast.NodeTransformer):
    """Drops what cannot change behaviour: annotations, typing.cast wrappers, docstring line breaks, typing imports."""

    @staticmethod
    def _clean_docstring(node: Any) -> None:
        body = node.body
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) \
                and isinstance(body[0].value.value, str):
            body[0].value.value = " ".join(body[0].value.value.split())

    def visit_Module(self, node: ast.Module) -> Any:
        self._clean_docstring(node)
        self.generic_visit(node)
        return node

    def visit_ClassDef(self, node: ast.ClassDef) -> Any:
        self._clean_docstring(node)
        self.generic_visit(node)
        return node

    def visit_FunctionDef(self, node: ast.FunctionDef) -> Any:
        self._clean_docstring(node)
        node.returns = None
        self.generic_visit(node)
        return node

    def visit_AsyncFunctionDef(self, node: ast.AsyncFunctionDef) -> Any:
        self._clean_docstring(node)
        node.returns = None
        self.generic_visit(node)
        return node

    def visit_arg(self, node: ast.arg) -> Any:
        node.annotation = None
        return node

    def visit_AnnAssign(self, node: ast.AnnAssign) -> Any:
        self.generic_visit(node)
        if node.value is None:
            return None
        return ast.Assign(targets=[node.target], value=node.value, type_comment=None)

    def visit_Call(self, node: ast.Call) -> Any:
        self.generic_visit(node)
        func = node.func
        is_cast = (isinstance(func, ast.Name) and func.id == "cast") or (
            isinstance(func, ast.Attribute) and func.attr == "cast"
            and isinstance(func.value, ast.Name) and func.value.id == "typing")
        if is_cast and len(node.args) == 2 and not node.keywords:
            return node.args[1]
        return node

    def visit_ImportFrom(self, node: ast.ImportFrom) -> Any:
        return None if node.module == "typing" else node


def _definitions(src: str) -> Dict[str, Tuple[str, Any]]:
    """Normalised definitions of the S1 files, keyed by qualified name whichever file holds them.

    Functions, methods, class headers (bases, decorators, class-level statements) and module-level assignments are
    compared; imports are not, since splitting the module rewrites them on purpose.
    """
    defs: Dict[str, Tuple[str, Any]] = {}

    def put(key: str, fn: str, node: Any) -> None:
        if key in defs:
            raise SystemExit(f"{key} is defined in both {defs[key][0]} and {fn}")
        defs[key] = (fn, node)

    pkg = os.path.join(src, "disaster_recovery")
    for fn in S1_FILES:
        path = os.path.join(pkg, fn)
        if not os.path.exists(path):
            continue
        with open(path, "r", encoding="utf-8") as f:
            tree = _Normalizer().visit(ast.parse(f.read()))
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                put(node.name, fn, node)
            elif isinstance(node, ast.ClassDef):
                methods = [n for n in node.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
                header = ast.ClassDef(name=node.name, bases=node.bases, keywords=node.keywords,
                                      decorator_list=node.decorator_list,
                                      body=[n for n in node.body if n not in methods] or [ast.Pass()])
                put(f"class {node.name}", fn, header)
                for method in methods:
                    put(f"{node.name}.{method.name}", fn, method)
            elif isinstance(node, (ast.Assign, ast.AugAssign)):
                put(f"assign {ast.unparse(node).split('=')[0].strip()}", fn, node)
    return defs


def cmd_astdiff(base: str, cand: str, show: bool) -> int:
    import difflib

    defs_a, defs_b = _definitions(base), _definitions(cand)
    same: List[str] = []
    changed: List[str] = []
    for key in sorted(set(defs_a) & set(defs_b)):
        (same if ast.dump(defs_a[key][1]) == ast.dump(defs_b[key][1]) else changed).append(key)
    missing = sorted(set(defs_a) - set(defs_b))
    added = sorted(set(defs_b) - set(defs_a))
    moved = [k for k in same if defs_a[k][0] != defs_b[k][0]]
    print(f"{len(same)} definitions identical after normalisation ({len(moved)} of them moved to another file)")
    for key in changed:
        print(f"CHANGED  {key}  ({defs_a[key][0]} -> {defs_b[key][0]})")
        if show:
            text_a = ast.unparse(defs_a[key][1]).splitlines()
            text_b = ast.unparse(defs_b[key][1]).splitlines()
            for line in difflib.unified_diff(text_a, text_b, "base", "cand", n=1, lineterm=""):
                print(f"    {line}")
    for key in missing:
        print(f"MISSING  {key}  (was in {defs_a[key][0]})")
    for key in added:
        print(f"NEW      {key}  ({defs_b[key][0]})")
    return 1 if missing else 0


# Comments that record why the code is the way it is: issue and review references, measured or physical numbers with
# units, hardware and simulator names, failure words, and any Korean text.
PROTECTED = re.compile(
    r"#\d{2}\b|\breview\b|\d(?:\.\d+)?\s*(?:m|s|ms|us|Hz|rad|deg|cm|mm|%|m/s|rad/s|m/s\^?2)(?![A-Za-z])"
    r"|[가-힣]|\b(?:RPi|Raspberry|Gazebo|TurtleBot|LDS|MQ-2|ADS1115|Humble|ONNX|NaN|inf|IMM|ICP|CBF)\b"
    r"|\b(?:measur|physic|limit|regress|crash|overflow|bug|hardware|real robot|field)",
    re.IGNORECASE)


def _comment_items(path: str) -> List[List[str]]:
    """Comment blocks (runs of consecutive comment lines) and docstrings of one file, as whitespace-normalised lines."""
    with open(path, "r", encoding="utf-8") as f:
        source = f.read()
    items: List[List[str]] = []
    block: List[str] = []
    last_row = -2
    for tok in tokenize.generate_tokens(io.StringIO(source).readline):
        if tok.type == tokenize.COMMENT:
            text = tok.string.lstrip("#").strip()
            if tok.start[0] != last_row + 1 and block:
                items.append(block)
                block = []
            block.append(text)
            last_row = tok.start[0]
    if block:
        items.append(block)
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            doc = ast.get_docstring(node, clean=True)
            if doc:
                items.append(doc.splitlines())
    lines = ([" ".join(line.split()) for line in item] for item in items)
    return [[line for line in item if line] for item in lines if any(item)]


def _package_items(src: str) -> Dict[str, List[List[str]]]:
    pkg = os.path.join(src, "disaster_recovery")
    return {fn: _comment_items(os.path.join(pkg, fn)) for fn in sorted(os.listdir(pkg)) if fn.endswith(".py")}


def cmd_comments(base: str, cand: str) -> int:
    """Account for every comment block and docstring of BASE in CAND, by exact text: first in the same file, then
    in any file (code moved between modules), then line by line (a block split up or regrouped). Each match uses
    up what it matched, so a comment that also exists elsewhere still counts as removed where it went away."""
    base_items = _package_items(base)
    cand_items = _package_items(cand)
    left_in_file = {fn: collections.Counter(" ".join(item) for item in items) for fn, items in cand_items.items()}
    left_anywhere: "collections.Counter[str]" = collections.Counter()
    for counter in left_in_file.values():
        left_anywhere.update(counter)
    left_lines: "collections.Counter[str]" = collections.Counter(
        line for items in cand_items.values() for item in items for line in item)

    def take(fn: str, item: List[str], same_file: bool) -> bool:
        text = " ".join(item)
        pool = left_in_file.get(fn, collections.Counter()) if same_file else left_anywhere
        if pool[text] <= 0:
            return False
        pool[text] -= 1
        if same_file:
            left_anywhere[text] -= 1
        else:
            owner = next(f for f, counter in left_in_file.items() if counter[text] > 0)
            left_in_file[owner][text] -= 1
        left_lines.subtract(item)
        return True

    pending = [(fn, item) for fn, items in base_items.items() for item in items if not take(fn, item, True)]
    pending = [(fn, item) for fn, item in pending if not take(fn, item, False)]
    missing_protected: List[Tuple[str, str]] = []
    removed: List[Tuple[str, str]] = []
    split: List[Tuple[str, str]] = []
    for fn, item in pending:
        text = " ".join(item)
        need = collections.Counter(item)
        if all(left_lines[line] >= n for line, n in need.items()):
            left_lines.subtract(need)
            split.append((fn, text))  # split up or regrouped, every line kept word for word
            continue
        (missing_protected if PROTECTED.search(text) else removed).append((fn, text))
    for fn, text in split:
        print(f"split    {fn}: {text[:160]}")
    for fn, text in removed:
        print(f"removed  {fn}: {text[:160]}")
    for fn, text in missing_protected:
        print(f"PROTECTED MISSING  {fn}: {text[:200]}")
    print(f"{len(removed)} unprotected comment(s) removed, {len(missing_protected)} protected comment(s) missing, "
          f"{len(split)} split with every line kept")
    return 1 if missing_protected else 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("snapshot")
    p.add_argument("ref")
    p.add_argument("--root", default=DEFAULT_SNAPSHOT_ROOT)
    for cmd in ("trace", "bench", "profile", "coverage"):
        p = sub.add_parser(cmd)
        p.add_argument("--src", required=True)
        p.add_argument("--scenario", action="append")
        if cmd == "trace":
            p.add_argument("--out", required=True)
        if cmd == "bench":
            p.add_argument("--repeat", type=int, default=5)
            p.add_argument("--out")
        if cmd == "coverage":
            p.add_argument("--top", type=int, default=15)
            p.add_argument("--missing", help="also list the never-run lines of this function or method")
    p = sub.add_parser("diff")
    p.add_argument("a")
    p.add_argument("b")
    p = sub.add_parser("benchcmp")
    p.add_argument("a")
    p.add_argument("b")
    p.add_argument("--limit-pct", type=float, default=3.0)
    p = sub.add_parser("astdiff")
    p.add_argument("--base", required=True)
    p.add_argument("--cand", required=True)
    p.add_argument("--show", action="store_true", help="print a diff of every changed definition")
    p = sub.add_parser("comments")
    p.add_argument("--base", required=True)
    p.add_argument("--cand", required=True)
    p = sub.add_parser("_child")
    p.add_argument("--src", required=True)
    p.add_argument("--scenario", required=True)
    p.add_argument("--mode", choices=("trace", "bench", "profile", "coverage"), required=True)
    p.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    if args.cmd == "snapshot":
        return cmd_snapshot(args.ref, args.root)
    if args.cmd == "trace":
        return cmd_trace(args.src, args.out, args.scenario)
    if args.cmd == "diff":
        return cmd_diff(args.a, args.b)
    if args.cmd == "bench":
        return cmd_bench(args.src, args.repeat, args.scenario, args.out)
    if args.cmd == "profile":
        return cmd_profile(args.src, args.scenario)
    if args.cmd == "coverage":
        return cmd_coverage(args.src, args.scenario, args.top, args.missing)
    if args.cmd == "benchcmp":
        return cmd_benchcmp(args.a, args.b, args.limit_pct)
    if args.cmd == "astdiff":
        return cmd_astdiff(args.base, args.cand, args.show)
    if args.cmd == "comments":
        return cmd_comments(args.base, args.cand)
    result = _run_child(os.path.abspath(args.src), args.scenario, args.mode)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(result, f, separators=(",", ":"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
