#!/usr/bin/env python3
"""Replay harness for the S2 hot-path refactor (#52): cbf_safety_shield, dynamic_tracker and local_grid_planner;
with ``--stage s3`` for the S3 policy refactor (#54): rl_context_policy and td3_policy.

``--stage`` (before the command, default s2) picks the modules, TARGETS and capture scenarios below; child processes
inherit it, and a capture records its stage, which replay and lines check. A target is a method, a static method or a
module function. Static methods and module functions are stored as ``(None, args, kwargs)`` and replayed through the
module. The recorder replaces module functions on their module before the controller is imported, so the names the
controller imports from there are the recording ones too. ONNX sessions (``onnxruntime.InferenceSession``) do not
pickle; a capture stores each model once as ``models/<sha256>.onnx`` beside the streams and pickles a session as its
key (model sha256, thread counts, optimisation level, providers). A replay makes one session per key from there, and
the digest of a session is its key.

``capture`` runs the closed-loop proposed scenarios of ``verify_rc_refactor.py`` (and, with --pytest, a test run) and
stores every call of the TARGETS below as a pickle of ``(self, args, kwargs)`` taken just before the call. Calls a
target makes through ``self`` pass the same wrapper, so they are stored too. ``replay`` feeds the stored calls to a
copy of the code. Per call it records a digest of the return value (or exception) together with the state of
``self`` and of the arguments afterwards, and the median time of repeated runs. ``compare`` requires every digest of
the base and candidate replays (two or more of each; the gate runs three) to equal a reference replay, and the median
over the candidate replays of the time per target to stay within a limit of the median over the base replays. Its
noise is per replay: the median over the targets of the replay's time over its side's. On a shared machine a whole
replay runs 1-2 % faster or slower than the next one of the same code, which more repetitions of each call cannot
remove (#52, Task 4); the median over three replays can, and the noise names a replay the machine moved too far.
With ``--noise-trim N`` the noise leaves out the N runs of each side farthest from their side: runs the median of
five cannot follow (#52, Task 17, where one replay in ten ran 1.6 % slow twice in a row). With ``--gate-modules M ...``
the time limit holds only for the targets of those modules; the others are listed, and marked when above it. The
same code reads -0.1 % to +3.3 % against the base from one gate to the next (each candidate tree has its own fixed
bias, #52, Task 17), so a module the change leaves alone is no evidence of a regression.

capture, replay, lines, coverage and pytest run inside the ROS 2 Humble container (the scenarios need rclpy, and
digests are only comparable under one numpy); compare, astdiff and splitcheck run anywhere. SRC is a package source
root, as for verify_rc_refactor.py: the directory that holds ``disaster_recovery/`` and ``config/``.

  capture --src SRC --out DIR [--scenario N ...] [--pytest TESTS]  store the targets' calls (DIR/index.json, *.pkl)
  replay --src SRC --capture DIR --out FILE [--repeat 7] [--cov F] digest and median time of every stored call
  compare --ref REF --base B1 B2 [B3 ...] --cand C1 C2 [C3 ...] [--prev P1 P2 [P3 ...] --gain-target T]
          [--noise-trim N] [--gate-modules [M ...]]               digests equal REF; time limit, noise, gain
  lines --src SRC --capture DIR --target T [--top 15]             share of a target's time per source line
  coverage --src SRC --tests DIR --out FILE [--floor FILE]        lines of the stage's files the scenarios, tests run
  astdiff --base SRC --cand SRC [--expect-changed K ...] [--allow-missing K ...] [--show]
                                                                  stage definitions compared modulo annotations, casts
  splitcheck --base SRC --cand SRC                                split-off methods hold their parent's statements
  pytest --src SRC [--slow-clock F] [--cov-out FILE] -- ARGS      pytest with SRC's stage modules

Scenarios and replays freeze time.perf_counter, as ``verify_rc_refactor.py trace`` does, so the planner's A* budgets
never cut a search short. Test runs slow the clock down instead (--slow-clock): a wait for a deadline still ends, but
the slowdown of a line tracer does not trip the latency asserts or the budgets.

Run this file as a script: Python then puts scripts/host first on sys.path, and the S1 tool imports as a module.
Commands that run package code re-execute themselves with PYTHONHASHSEED=0 when started without it.
"""
import argparse
import ast
import collections
import copyreg
import difflib
import functools
import gc
import hashlib
import importlib
import json
import linecache
import os
import pickle
import statistics
import struct
import subprocess
import sys
import tempfile
import time
import types
from typing import Any, BinaryIO, Callable, Dict, Iterator, List, NamedTuple, Optional, Sequence, Set, Tuple

import numpy as np

if os.path.dirname(os.path.abspath(__file__)) not in sys.path:  # imported as a module rather than run as a script
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import verify_rc_refactor as rc_tool


class _Stage(NamedTuple):
    modules: Tuple[str, ...]
    targets: Tuple[Tuple[str, str, str], ...]  # (module, class or "" for a module function, name)
    scenarios: Tuple[str, ...]  # the scenarios capture runs by default


# Per stage, the entry points the controller calls and the heavy methods below them.
S2_TARGETS: Tuple[Tuple[str, str, str], ...] = (
    ("cbf_safety_shield", "DiscreteSoftCBFShield", "filter"),
    ("cbf_safety_shield", "DiscreteSoftCBFShield", "build_constraints"),
    ("cbf_safety_shield", "DiscreteSoftCBFShield", "enforce_post_deadzone_safety"),
    ("dynamic_tracker", "DynamicObstacleTracker", "update"),
    ("dynamic_tracker", "DynamicObstacleTracker", "_kf_step_and_associate"),
    ("dynamic_tracker", "DynamicObstacleTracker", "_update_background_grids"),
    ("dynamic_tracker", "DynamicObstacleTracker", "sync_icp_correction"),
    ("local_grid_planner", "ProposedRecoveryPlanner", "step"),
    ("local_grid_planner", "ProposedRecoveryPlanner", "observe"),
    ("local_grid_planner", "ProposedRecoveryPlanner", "sync_icp_correction"),
    ("local_grid_planner", "ProposedRecoveryPlanner", "_plan_topological_astar"),
    ("local_grid_planner", "RollingLocalGrid", "update_scan"),
    ("local_grid_planner", "RollingLocalGrid", "build_cost_maps"),
)
S3_TARGETS: Tuple[Tuple[str, str, str], ...] = (
    ("rl_context_policy", "ContextRLStudentPolicy", "predict"),
    ("rl_context_policy", "ContextRLStudentPolicy", "observe"),
    ("rl_context_policy", "ContextRLStudentPolicy", "_build_step_and_patch"),
    ("rl_context_policy", "ContextRLStudentPolicy", "project_semantic_channels"),
    ("td3_policy", "TD3LocalAvoidancePolicy", "predict"),
    ("td3_policy", "", "extract_state_vector"),
    ("td3_policy", "", "check_line_of_sight_clear"),
    ("td3_policy", "", "compute_expert_avoidance_action"),
)
STAGES: Dict[str, _Stage] = {
    "s2": _Stage(("cbf_safety_shield", "dynamic_tracker", "local_grid_planner"), S2_TARGETS,
                 ("proposed_dynamic", "proposed_nonfinite", "proposed_gas", "proposed_rl")),
    "s3": _Stage(("rl_context_policy", "td3_policy"), S3_TARGETS,
                 ("proposed_rl", "proposed_rl_phase4", "baseline_translate_aruco")),
}


def _target_key(target: Tuple[str, str, str]) -> str:
    """module.Class.name, or module.name for a module function."""
    return ".".join(part for part in target if part)


STAGE = "s2"
STAGE_MODULES = STAGES[STAGE].modules
STAGE_FILES = tuple(name + ".py" for name in STAGE_MODULES)
TARGETS = STAGES[STAGE].targets
TARGET_KEYS = tuple(_target_key(target) for target in TARGETS)
CAPTURE_SCENARIOS = STAGES[STAGE].scenarios


def _set_stage(name: str) -> None:
    """Bind the module globals above to stage ``name``."""
    global STAGE, STAGE_MODULES, STAGE_FILES, TARGETS, TARGET_KEYS, CAPTURE_SCENARIOS
    stage = STAGES[name]
    STAGE = name
    STAGE_MODULES = stage.modules
    STAGE_FILES = tuple(module + ".py" for module in stage.modules)
    TARGETS = stage.targets
    TARGET_KEYS = tuple(_target_key(target) for target in stage.targets)
    CAPTURE_SCENARIOS = stage.scenarios


PYTEST_SOURCE = "pytest"
PYTEST_ARGS = ("-p", "no:anyio", "-p", "no:cacheprovider", "-q")
_PERF_NS = time.perf_counter_ns  # the real clock, kept before anything slows it down
_MISSING = object()
_SLOTS: Dict[type, Tuple[str, ...]] = {}  # slot names per class, for _digest


# --------------------------------------------------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------------------------------------------------
def _load_json(path: str) -> Any:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _write_json(path: str, data: Any) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, separators=(",", ":"))


def _ensure_hashseed() -> None:
    """Re-execute with PYTHONHASHSEED=0, the seed of the captured run, so that set orders of strings match."""
    if os.environ.get("PYTHONHASHSEED") != "0":
        sys.stdout.flush()
        env = dict(os.environ, PYTHONHASHSEED="0")
        os.execve(sys.executable, [sys.executable, os.path.abspath(__file__)] + sys.argv[1:], env)


def _run_tool(args: List[str], domain: int, quiet: bool) -> int:
    """Run this script in a child process with the fixed hash seed, its own ROS domain and this stage."""
    env = dict(os.environ, PYTHONHASHSEED="0", ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1")
    cmd = [sys.executable, os.path.abspath(__file__), "--stage", STAGE] + args
    sys.stdout.flush()
    if not quiet:
        return subprocess.run(cmd, env=env, check=False).returncode
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        print(f"child {args[0]} failed ({proc.returncode}):\n{proc.stdout[-2000:]}\n{proc.stderr[-4000:]}")
    return proc.returncode


def _import_stage(src: str) -> Dict[str, types.ModuleType]:
    sys.path.insert(0, src)
    mods = {name: importlib.import_module("disaster_recovery." + name) for name in STAGE_MODULES}
    _check_stage(src, mods)
    return mods


def _check_stage(src: str, mods: Dict[str, types.ModuleType]) -> None:
    """The stage modules in sys.modules must still be the copies under SRC (a test could have imported others)."""
    root = os.path.realpath(src) + os.sep
    for name, mod in mods.items():
        path = os.path.realpath(str(mod.__file__))
        if sys.modules.get("disaster_recovery." + name) is not mod or not path.startswith(root):
            raise SystemExit(f"disaster_recovery.{name} is not the copy under {src} (imported {path})")


def _module_files(mods: Dict[str, types.ModuleType]) -> Set[str]:
    files: Set[str] = set()
    for mod in mods.values():
        path = str(mod.__file__)
        files.update((path, os.path.realpath(path)))
    return files


def _trace_lines(files: Set[str], hits: Dict[str, Set[int]]) -> None:
    """Record every executed line of ``files`` (by base name) with sys.settrace; other frames run untraced."""

    def _local(frame: types.FrameType, event: str, _arg: Any) -> Any:
        if event == "line":
            hits.setdefault(os.path.basename(frame.f_code.co_filename), set()).add(frame.f_lineno)
        return _local

    def _global(frame: types.FrameType, _event: str, _arg: Any) -> Any:
        return _local if frame.f_code.co_filename in files else None

    sys.settrace(_global)


def _slow_down_clock(factor: float) -> None:
    """Make time.perf_counter(_ns) run ``factor`` times slower than the real clock."""
    real, real_ns = time.perf_counter, time.perf_counter_ns
    t0, ns0 = real(), real_ns()

    def _slow() -> float:
        return t0 + (real() - t0) / factor

    def _slow_ns() -> int:
        return ns0 + int((real_ns() - ns0) / factor)

    setattr(time, "perf_counter", _slow)
    setattr(time, "perf_counter_ns", _slow_ns)


def _coverage_report(src: str, hits: Dict[str, Set[int]]) -> Dict[str, Any]:
    """Executable lines of the function and method bodies of the stage files (as in verify_rc_refactor.py coverage)."""
    files: Dict[str, Any] = {}
    functions: Dict[str, List[int]] = {}
    for fn in STAGE_FILES:
        path = os.path.join(src, "disaster_recovery", fn)
        with open(path, "r", encoding="utf-8") as f:
            source = f.read()
        exe = rc_tool._executable_lines(source, path)
        hit = hits.get(fn, set())
        lines: Set[int] = set()
        for qual, lo, hi in rc_tool._function_spans(source):
            body = {ln for ln in exe if lo <= ln <= hi}
            lines |= body
            functions[f"{fn}:{qual}"] = [len(body & hit), len(body)]
        files[fn] = {"executable": len(lines), "covered": len(lines & hit), "missed": sorted(lines - hit)}
    return {"src": os.path.realpath(src), "files": files, "functions": functions,
            "lines": {fn: sorted(hit) for fn, hit in sorted(hits.items())}}


def _print_coverage(report: Dict[str, Any]) -> None:
    for fn, row in report["files"].items():
        share = 100.0 * row["covered"] / max(1, row["executable"])
        print(f"== {fn}: {row['covered']}/{row['executable']} executable lines of function bodies run "
              f"({share:.1f} %), {len(row['missed'])} missed")


# --------------------------------------------------------------------------------------------------------------------
# ONNX sessions
# --------------------------------------------------------------------------------------------------------------------
_MODEL_DIR: Optional[str] = None
_SESSION_KEYS: Dict[int, Tuple[Any, str]] = {}  # id(session) -> (session, key); the session is kept alive
_SESSIONS: Dict[str, Any] = {}  # key -> the one session replays use


def _is_session(obj: Any) -> bool:
    kind = type(obj)
    return kind.__name__ == "InferenceSession" and kind.__module__.startswith("onnxruntime")


def _session_model(sess: Any) -> bytes:
    data = getattr(sess, "_model_bytes", None)
    if data:
        return bytes(data)
    with open(str(getattr(sess, "_model_path")), "rb") as f:
        return f.read()


def _session_key(sess: Any) -> str:
    """sha256 of the model / intra-op threads / inter-op threads / optimisation level / providers."""
    known = _SESSION_KEYS.get(id(sess))
    if known is not None and known[0] is sess:
        return known[1]
    opts = sess.get_session_options()
    key = "/".join([hashlib.sha256(_session_model(sess)).hexdigest(), str(opts.intra_op_num_threads),
                    str(opts.inter_op_num_threads), str(int(opts.graph_optimization_level)),
                    ",".join(sess.get_providers())])
    _SESSION_KEYS[id(sess)] = (sess, key)
    return key


def _session_from_key(key: str) -> Any:
    """The session of ``key`` made from the model directory's copy of its model, one per key."""
    sess = _SESSIONS.get(key)
    if sess is None:
        import onnxruntime as ort

        sha, intra, inter, level, providers = key.split("/")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = int(intra)
        opts.inter_op_num_threads = int(inter)
        opts.graph_optimization_level = ort.GraphOptimizationLevel(int(level))
        sess = ort.InferenceSession(os.path.join(str(_MODEL_DIR), sha + ".onnx"), sess_options=opts,
                                    providers=providers.split(","))
        _SESSIONS[key] = sess
        _SESSION_KEYS[id(sess)] = (sess, key)
    return sess


def _reduce_session(sess: Any) -> Tuple[Callable[[str], Any], Tuple[str]]:
    if _MODEL_DIR is None:
        raise pickle.PicklingError("an ONNX session pickles only after _use_model_dir")
    key = _session_key(sess)
    path = os.path.join(_MODEL_DIR, key.split("/", 1)[0] + ".onnx")
    if not os.path.exists(path):
        os.makedirs(_MODEL_DIR, exist_ok=True)
        with open(path + ".part", "wb") as f:
            f.write(_session_model(sess))
        os.replace(path + ".part", path)
    return _session_from_key, (key,)


def _use_model_dir(path: str) -> None:
    """Pickle ONNX sessions by key, with their models stored once in PATH, and make them again from there."""
    global _MODEL_DIR
    _MODEL_DIR = os.path.abspath(path)
    try:
        from onnxruntime import InferenceSession
    except ImportError:  # no session to pickle
        return
    copyreg.pickle(InferenceSession, _reduce_session)


# --------------------------------------------------------------------------------------------------------------------
# Digest
# --------------------------------------------------------------------------------------------------------------------
def _qualname(obj: Any) -> str:
    return f"{getattr(obj, '__module__', '?')}.{getattr(obj, '__qualname__', type(obj).__qualname__)}"


def _put_sized(put: Callable[[bytes], None], tag: bytes, data: bytes) -> None:
    put(tag + str(len(data)).encode() + b":")
    put(data)


def _slot_names(cls: type) -> Tuple[str, ...]:
    cached = _SLOTS.get(cls)
    if cached is None:
        names: Set[str] = set()
        for klass in cls.__mro__:
            slots = klass.__dict__.get("__slots__", ())
            for name in [slots] if isinstance(slots, str) else list(slots):
                if name in ("__dict__", "__weakref__"):
                    continue
                if name.startswith("__") and not name.endswith("__"):
                    name = f"_{klass.__name__.lstrip('_')}{name}"  # private names are mangled
                names.add(name)
        cached = _SLOTS[cls] = tuple(sorted(names))
    return cached


def _feed_items(put: Callable[[bytes], None], items: Sequence[Any], memo: Dict[int, int]) -> None:
    put(str(len(items)).encode() + b";")
    for item in items:
        _feed(put, item, memo)


def _feed_set(put: Callable[[bytes], None], tag: bytes, items: Any) -> None:
    digests = sorted(_digest(item) for item in items)
    put(tag + str(len(digests)).encode() + b";" + "".join(digests).encode())


def _builtin_value(obj: Any) -> Any:
    """The plain value of an instance of a subclass of int, float or str (an IntEnum member, ...), else _MISSING."""
    if isinstance(obj, int):
        return int.__index__(obj)
    if isinstance(obj, float):
        return float.__float__(obj)
    if isinstance(obj, str):
        return str.__str__(obj)
    return _MISSING


def _feed_object(put: Callable[[bytes], None], obj: Any, memo: Dict[int, int]) -> None:
    _put_sized(put, b"o", _qualname(type(obj)).encode())
    value = _builtin_value(obj)
    if value is not _MISSING:
        _feed(put, value, memo)
    state = getattr(obj, "__dict__", None)
    slots = _slot_names(type(obj))
    if not isinstance(state, dict) and not slots:
        _put_sized(put, b"r", repr(obj).encode("utf-8", "surrogatepass"))
        return
    if isinstance(state, dict):
        put(b"v" + str(len(state)).encode() + b";")
        for name in sorted(state):
            _feed(put, name, memo)
            _feed(put, state[name], memo)
    for name in slots:
        value = getattr(obj, name, _MISSING)
        _feed(put, name, memo)
        if value is _MISSING:
            put(b"U")
        else:
            _feed(put, value, memo)


def _feed_mutable(put: Callable[[bytes], None], obj: Any, memo: Dict[int, int]) -> None:
    kind = type(obj)
    if isinstance(obj, np.ndarray):
        put(b"a" + obj.dtype.str.encode() + repr(obj.shape).encode() + b";")
        if obj.dtype.hasobject:
            _feed_items(put, obj.ravel().tolist(), memo)
        else:
            _put_sized(put, b"", np.ascontiguousarray(obj).tobytes())
    elif isinstance(obj, list):
        _put_sized(put, b"[", _qualname(kind).encode())
        _feed_items(put, obj, memo)
    elif isinstance(obj, collections.deque):
        _put_sized(put, b"d", f"{_qualname(kind)}/{obj.maxlen}".encode())
        _feed_items(put, obj, memo)
    elif isinstance(obj, dict):
        _put_sized(put, b"{", _qualname(kind).encode())
        if isinstance(obj, collections.defaultdict):
            _feed(put, obj.default_factory, memo)
        put(str(len(obj)).encode() + b";")
        for key, value in obj.items():
            _feed(put, key, memo)
            _feed(put, value, memo)
    elif isinstance(obj, set):
        _feed_set(put, b"S", obj)
    elif isinstance(obj, bytearray):
        _put_sized(put, b"Y", bytes(obj))
    elif isinstance(obj, types.MethodType):
        _put_sized(put, b"m", _qualname(obj.__func__).encode())
        _feed(put, obj.__self__, memo)
    elif _is_session(obj):
        _put_sized(put, b"X", _session_key(obj).encode())
    else:
        _feed_object(put, obj, memo)


def _feed(put: Callable[[bytes], None], obj: Any, memo: Dict[int, int]) -> None:
    """Feed a type-tagged encoding of ``obj``. Mutable objects are numbered on first sight; a later sight of the
    same object (shared or cyclic) feeds only its number, so aliasing is part of the digest."""
    kind = type(obj)
    if obj is None:
        put(b"N")
    elif kind is bool:
        put(b"T" if obj else b"F")
    elif kind is int:
        _put_sized(put, b"i", str(obj).encode())
    elif kind is float:
        put(b"f" + struct.pack("<d", obj))  # every bit, NaN sign and payload included
    elif kind is str:
        _put_sized(put, b"s", obj.encode("utf-8", "surrogatepass"))
    elif kind is bytes:
        _put_sized(put, b"y", obj)
    elif isinstance(obj, np.generic):
        _put_sized(put, b"g" + obj.dtype.str.encode() + b"/", obj.tobytes())
    elif isinstance(obj, (types.FunctionType, types.BuiltinFunctionType, type)):
        _put_sized(put, b"q", _qualname(obj).encode())
    elif isinstance(obj, types.ModuleType):
        _put_sized(put, b"M", obj.__name__.encode())
    elif isinstance(obj, tuple):
        _put_sized(put, b"(", _qualname(kind).encode())
        _feed_items(put, obj, memo)
    elif isinstance(obj, frozenset):
        _feed_set(put, b"z", obj)
    elif id(obj) in memo:
        put(b"R" + str(memo[id(obj)]).encode() + b";")
    else:
        memo[id(obj)] = len(memo)
        _feed_mutable(put, obj, memo)


def _digest(obj: Any) -> str:
    """sha256 of a type-tagged encoding of ``obj``: floats and arrays bit for bit, objects by sorted attributes."""
    h = hashlib.sha256()
    _feed(h.update, obj, {})
    return h.hexdigest()


# --------------------------------------------------------------------------------------------------------------------
# capture
# --------------------------------------------------------------------------------------------------------------------
class _Recorder:
    """Appends ``(target, nodeid, pickle((self, args, kwargs)))`` to a pickle stream before every target call; self is
    None for a static method or a module function.

    Scenarios keep every call. A test run keeps, per (test, target), calls 1-3 and then every ``every``-th, at most
    ``limit`` of them (0: no limit). It is also a pytest plugin: the hooks below name the running test.
    """

    def __init__(self, out: BinaryIO, every: int, limit: int) -> None:
        self.out = out
        self.every = max(1, every)
        self.limit = limit
        self.nodeid = ""
        self.per_test: Dict[Tuple[str, str], int] = {}
        self.kept_per_test: Dict[Tuple[str, str], int] = {}
        self.seen: Dict[str, int] = {}
        self.calls: Dict[str, int] = {}
        self.skipped: Dict[str, int] = {}

    def pytest_runtest_logstart(self, nodeid: str) -> None:
        self.nodeid = nodeid

    def pytest_runtest_logfinish(self, nodeid: str) -> None:
        self.nodeid = ""

    def record(self, target: str, args: Tuple[Any, ...], kwargs: Dict[str, Any], bound: bool = True) -> None:
        key = (self.nodeid, target)
        n = self.per_test.get(key, 0) + 1
        self.per_test[key] = n
        self.seen[target] = self.seen.get(target, 0) + 1
        if n > 3 and n % self.every != 0:
            return
        if self.limit and self.kept_per_test.get(key, 0) >= self.limit:
            return
        try:
            call = (args[0], args[1:], kwargs) if bound else (None, args, kwargs)
            blob = pickle.dumps(call, protocol=5)
        except Exception:  # an instance with a patched-in lambda, a local class, ...
            self.skipped[target] = self.skipped.get(target, 0) + 1
            return
        self.kept_per_test[key] = self.kept_per_test.get(key, 0) + 1
        self.calls[target] = self.calls.get(target, 0) + 1
        pickle.dump((target, self.nodeid, blob), self.out, protocol=5)


def _recording(target: str, func: Callable[..., Any], rec: _Recorder, bound: bool) -> Callable[..., Any]:
    @functools.wraps(func)
    def _wrapper(*args: Any, **kwargs: Any) -> Any:
        rec.record(target, args, kwargs, bound)
        return func(*args, **kwargs)

    return _wrapper


def _install_recorder(mods: Dict[str, types.ModuleType], rec: _Recorder) -> None:
    """Replace each target where it is defined: a method or static method on its class, so that calls through
    ``self`` or the class inside the package are recorded too, and a module function on its module."""
    for target in TARGETS:
        module_name, cls_name, name = target
        owner: Any = getattr(mods[module_name], cls_name) if cls_name else mods[module_name]
        func = owner.__dict__.get(name)
        if cls_name and isinstance(func, staticmethod):
            setattr(owner, name, staticmethod(_recording(_target_key(target), func.__func__, rec, bound=False)))
        elif isinstance(func, types.FunctionType):
            setattr(owner, name, _recording(_target_key(target), func, rec, bound=bool(cls_name)))
        else:
            raise SystemExit(f"{_target_key(target)} is not a plain method, static method or module function")


def _run_pytest(src: str, mods: Dict[str, types.ModuleType], args: List[str], slow_clock: float,
                plugins: List[object], hits: Optional[Dict[str, Set[int]]]) -> int:
    import pytest

    if slow_clock > 1.0:
        _slow_down_clock(slow_clock)  # after importing pytest, which keeps the real clock for its own timing
    if hits is not None:
        _trace_lines(_module_files(mods), hits)
    try:
        code = int(pytest.main(args, plugins=plugins))
    finally:
        sys.settrace(None)
    _check_stage(src, mods)
    return code


def _capture_child(src: str, source: str, out: str, summary: str, tests: Optional[str], every: int, limit: int,
                   slow_clock: float) -> None:
    mods = _import_stage(src)
    _use_model_dir(os.path.join(os.path.dirname(os.path.abspath(out)), "models"))
    result: Dict[str, Any] = {}
    with open(out, "wb") as stream:
        if source == PYTEST_SOURCE:
            rec = _Recorder(stream, every, limit)
            _install_recorder(mods, rec)
            result["pytest_exit"] = _run_pytest(src, mods, [str(tests)] + list(PYTEST_ARGS), slow_clock, [rec], None)
        else:
            rec = _Recorder(stream, 1, 0)
            _install_recorder(mods, rec)
            res = rc_tool._run_child(src, source, "trace")
            result.update(ticks_run=res["ticks_run"], error=res["error"], rl_loaded=res["rl_loaded"],
                          rl_channels=res["rl_channels"])
    _check_stage(src, mods)
    result.update(calls=rec.calls, skipped=rec.skipped, seen=rec.seen)
    _write_json(summary, result)


def cmd_capture(src: str, out: str, scenarios: Optional[List[str]], tests: Optional[str], every: int, limit: int,
                slow_clock: float, domain: int) -> int:
    names = scenarios or list(CAPTURE_SCENARIOS)
    unknown = [n for n in names if n not in rc_tool.SCENARIOS]
    if unknown:
        print(f"unknown scenario(s): {unknown}; choose from {list(rc_tool.SCENARIOS)}")
        return 1
    os.makedirs(out, exist_ok=True)
    tests_dir = None
    if tests:
        tests_dir = os.path.realpath(tests if os.path.isdir(tests) else os.path.dirname(tests))
    index: Dict[str, Any] = {"stage": STAGE, "src": os.path.realpath(src), "python": sys.version.split()[0],
                             "numpy": np.__version__, "tests": tests_dir, "sources": {}}
    jobs: List[Tuple[str, List[str]]] = [(name, []) for name in names]
    if tests:
        jobs.append((PYTEST_SOURCE, ["--tests", tests, "--every", str(every), "--max", str(limit),
                                     "--slow-clock", str(slow_clock)]))
    status = 0
    with tempfile.TemporaryDirectory() as tmp:
        for source, extra in jobs:
            t0 = time.time()
            summary = os.path.join(tmp, source + ".json")
            code = _run_tool(["_capture_child", "--src", src, "--source", source, "--out",
                              os.path.join(out, source + ".pkl"), "--summary", summary] + extra,
                             domain, quiet=source != PYTEST_SOURCE)
            if code != 0 or not os.path.exists(summary):
                print(f"{source}: capture failed")
                return 1
            res = _load_json(summary)
            entry = dict(res, file=source + ".pkl", bytes=os.path.getsize(os.path.join(out, source + ".pkl")))
            index["sources"][source] = entry
            skipped = sum(res["skipped"].values())
            print(f"{source}: {sum(res['calls'].values())} calls stored, {skipped} not picklable, "
                  f"{entry['bytes'] / 1e6:.0f} MB, {time.time() - t0:.0f} s"
                  + (f", pytest exit {res['pytest_exit']}" if source == PYTEST_SOURCE else
                     f", {res['ticks_run']} ticks, error={res['error']}, rl_loaded={res['rl_loaded']}"
                     f", rl_channels={res['rl_channels']}"), flush=True)
            if skipped and source != PYTEST_SOURCE:
                print(f"{source}: SCENARIO CALLS NOT PICKLABLE {res['skipped']}")
                status = 1
    _write_json(os.path.join(out, "index.json"), index)
    print(f"{'target':<70}" + "".join(f"{s[:16]:>17}" for s in index["sources"]))
    for key in TARGET_KEYS:
        counts = [src_info["calls"].get(key, 0) for src_info in index["sources"].values()]
        print(f"{key:<70}" + "".join(f"{c:>17}" for c in counts))
        if not any(c for s, c in zip(index["sources"], counts) if s != PYTEST_SOURCE):
            print(f"   note: {key} is never called in the scenarios captured")
    print(f"index written to {os.path.join(out, 'index.json')}")
    return status


# --------------------------------------------------------------------------------------------------------------------
# replay
# --------------------------------------------------------------------------------------------------------------------
def _read_stream(path: str) -> Iterator[Tuple[str, str, bytes]]:
    with open(path, "rb") as f:
        while True:
            try:
                target, nodeid, blob = pickle.load(f)
            except EOFError:
                return
            yield target, nodeid, blob


def _sources(index: Dict[str, Any], capture: str) -> Iterator[Tuple[str, str]]:
    for source, info in index["sources"].items():
        yield source, os.path.join(capture, info["file"])


def _load_index(capture: str) -> Dict[str, Any]:
    """The capture's index, which must be of this stage (captures without one are S2's); its sessions' models."""
    index: Dict[str, Any] = _load_json(os.path.join(capture, "index.json"))
    stage = index.get("stage", "s2")
    if stage != STAGE:
        raise SystemExit(f"{capture} holds a capture of stage {stage}, not {STAGE}: run with --stage {stage}")
    _use_model_dir(os.path.join(capture, "models"))
    return index


def _resolve(target: str, obj: Any, mods: Dict[str, types.ModuleType]) -> Callable[..., Any]:
    """The callable of a stored call: the method of ``obj``, else the static method or module function of target."""
    parts = target.split(".")
    owner: Any = obj
    if obj is None:
        owner = mods[parts[0]]
        for name in parts[1:-1]:
            owner = getattr(owner, name)
    func: Callable[..., Any] = getattr(owner, parts[-1])
    return func


def _call(target: str, blob: bytes,
          mods: Dict[str, types.ModuleType]) -> Tuple[Any, Any, Tuple[Any, ...], Dict[str, Any], int]:
    """Run one stored call on fresh objects: (outcome, self, args, kwargs, nanoseconds), gc off while it runs."""
    obj, args, kwargs = pickle.loads(blob)
    method = _resolve(target, obj, mods)
    gc.disable()
    t0 = _PERF_NS()
    try:
        outcome: Any = ("ret", method(*args, **kwargs))
    except Exception as exc:
        outcome = ("exc", _qualname(type(exc)), exc.args)
    elapsed = _PERF_NS() - t0
    gc.enable()
    return outcome, obj, args, kwargs, elapsed


def cmd_replay(src: str, capture: str, out: str, repeat: int, cov: Optional[str]) -> int:
    index = _load_index(capture)
    mods = _import_stage(src)
    if index.get("tests"):
        sys.path.append(index["tests"])  # classes the tests define, for unpickling
    files = _module_files(mods)
    hits: Dict[str, Set[int]] = {}
    records: List[List[Any]] = []
    for source, path in _sources(index, capture):
        timed = source != PYTEST_SOURCE
        counters: Dict[str, int] = {}
        t_start = time.time()
        for target, nodeid, blob in _read_stream(path):
            i = counters.get(target, 0)
            counters[target] = i + 1
            setattr(time, "perf_counter", rc_tool._frozen_perf_counter)
            outcome, obj, args, kwargs, elapsed = _call(target, blob, mods)
            digest = _digest((outcome, obj, args, kwargs))
            del outcome, obj, args, kwargs
            times = [elapsed]
            for _ in range(repeat - 1 if timed else 0):
                times.append(_call(target, blob, mods)[4])
            if cov is not None:
                obj, args, kwargs = pickle.loads(blob)
                method = _resolve(target, obj, mods)
                _trace_lines(files, hits)
                try:
                    method(*args, **kwargs)
                except Exception:
                    pass
                finally:
                    sys.settrace(None)
            records.append([source, target, i, nodeid, digest, statistics.median(times) if timed else None])
        print(f"{source}: {sum(counters.values())} calls replayed in {time.time() - t_start:.0f} s", flush=True)
    _check_stage(src, mods)
    _write_json(out, {"src": os.path.realpath(src), "capture": os.path.realpath(capture), "numpy": np.__version__,
                      "repeat": repeat, "records": records})
    print(f"{len(records)} records written to {out}")
    if cov is not None:
        report = _coverage_report(src, hits)
        _write_json(cov, report)
        _print_coverage(report)
        print(f"replay coverage written to {cov}")
    return 0


# --------------------------------------------------------------------------------------------------------------------
# compare
# --------------------------------------------------------------------------------------------------------------------
RecordKey = Tuple[str, str, int]


def _load_replay(path: str) -> Dict[RecordKey, Tuple[str, Optional[float]]]:
    return {(source, target, int(i)): (digest, median)
            for source, target, i, _nodeid, digest, median in _load_json(path)["records"]}


def _target_times(recs: Dict[RecordKey, Tuple[str, Optional[float]]]) -> Dict[str, float]:
    """t(T): over the scenario sources, the median of the sum of the per-call medians of target T."""
    sums: Dict[str, Dict[str, float]] = {}
    for (source, target, _i), (_digest_hex, median) in recs.items():
        if median is not None:
            by_source = sums.setdefault(target, {})
            by_source[source] = by_source.get(source, 0.0) + median
    return {target: float(statistics.median(by_source.values())) for target, by_source in sums.items()}


def _side_times(times: List[Dict[str, float]]) -> Dict[str, float]:
    """t(T) of a side: the median over its replays, for the targets every one of them timed."""
    targets = set(times[0]).intersection(*times[1:])
    return {target: float(statistics.median(run[target] for run in times)) for target in targets}


def _run_factor(run: Dict[str, float], side: Dict[str, float]) -> float:
    """The median over the targets of t_run / t_side: above 1 when the whole replay ran slower than its side. One
    target alone, slower in one replay only, does not move it."""
    ratios = [run[target] / side[target] for target in side]
    return float(statistics.median(ratios)) if ratios else 1.0


def cmd_compare(ref: str, base: List[str], cand: List[str], prev: Optional[List[str]], gain_target: Optional[str],
                limit_pct: float, gain_pct: float, noise_pct: float, noise_trim: int = 0,
                gate_modules: Optional[List[str]] = None) -> int:
    sides = {"B": base, "C": cand, "P": prev or []}
    if len(base) < 2 or len(cand) < 2 or (prev is not None and len(prev) < 2):
        print("--base, --cand and --prev take two replays at least each")
        return 1
    if noise_trim < 0 or (noise_trim > 0 and any(len(files) - noise_trim < 3 for files in sides.values() if files)):
        print(f"--noise-trim {noise_trim} must leave three runs at least on each side")
        return 1
    modules = {target[0] for target in TARGETS}
    for module in gate_modules or []:
        if module not in modules:
            print(f"--gate-modules: {module} has no targets (modules: {', '.join(sorted(modules))})")
            return 1
    if gain_target is not None and not prev:
        print("--gain-target needs --prev P1 P2 ...")
        return 1
    ref_recs = _load_replay(ref)
    members = {side: [f"{side}{k}" for k in range(1, len(files) + 1)] for side, files in sides.items() if files}
    paths = {f"{side}{k}": path for side, files in sides.items() for k, path in enumerate(files, 1)}
    runs = {label: _load_replay(path) for label, path in paths.items()}
    status = 0
    for label, recs in runs.items():
        bad = sorted(key for key in set(ref_recs) | set(recs)
                     if key not in ref_recs or key not in recs or ref_recs[key][0] != recs[key][0])
        if not bad:
            print(f"{label}: {len(recs)}/{len(ref_recs)} digests identical to the reference")
            continue
        status = 1
        print(f"{label}: {len(bad)} of {len(ref_recs)} calls DIFFER from the reference; the first {min(5, len(bad))}:")
        for key in bad[:5]:
            print(f"   {key[0]} {key[1]} #{key[2]}: ref {ref_recs.get(key, ('-',))[0][:16]} "
                  f"{label} {runs[label].get(key, ('-',))[0][:16]}")
    t = {label: _target_times(recs) for label, recs in runs.items()}
    side_t = {side: _side_times([t[label] for label in labels]) for side, labels in members.items()}
    if gate_modules is not None:
        print(f"time limit gates the targets of: {', '.join(gate_modules) or 'no module'}")
    header = f"{'target':<70} {'base us':>10} {'cand us':>10} {'delta %':>8}"
    print(header + (f" {'prev us':>10} {'gain %':>7}" if prev else ""))
    for target in TARGET_KEYS:
        if any(target not in times for times in side_t.values()):
            continue
        tb, tc = side_t["B"][target], side_t["C"][target]
        delta = tc / tb - 1.0
        row = f"{target:<70} {tb / 1e3:>10.1f} {tc / 1e3:>10.1f} {100.0 * delta:>+8.2f}"
        if prev:
            tp = side_t["P"][target]
            row += f" {tp / 1e3:>10.1f} {100.0 * (1.0 - tc / tp):>+7.2f}"
        if delta > limit_pct / 100.0 and (gate_modules is None or target.split(".", 1)[0] in gate_modules):
            status = 1
            row += f"  REGRESSION > {limit_pct} %"
        elif delta > limit_pct / 100.0:
            row += f"  above {limit_pct} %, not gated"
        print(row)
    factors = {label: _run_factor(t[label], side_t[side]) for side, labels in members.items() for label in labels}
    print("run factor - 1 (median over the targets of t_run / t_side - 1): "
          + ", ".join(f"{label} {100.0 * (factor - 1.0):+.2f} %" for label, factor in factors.items()))
    # The farthest noise_trim runs of each side (the first in run order on a tie) leave the noise check.
    left_out = [label for labels in members.values()
                for label in sorted(labels, key=lambda name: -abs(factors[name] - 1.0))[:noise_trim]]
    noise = max(abs(factor - 1.0) for label, factor in factors.items() if label not in left_out)
    if noise_trim:
        print(f"noise max |run factor - 1| without the farthest {noise_trim} run(s) of each side "
              f"({', '.join(left_out)}) = {100.0 * noise:.2f} % (limit {noise_pct} %)")
    else:
        print(f"noise max |run factor - 1| = {100.0 * noise:.2f} % (limit {noise_pct} %)")
    if noise > noise_pct / 100.0:
        status = 1
        print("NOISE ABOVE LIMIT")
    if gain_target is not None:
        if gain_target not in side_t["P"] or gain_target not in side_t["C"]:
            print(f"gain target {gain_target} has no timed calls")
            return 1
        tp, tc = side_t["P"][gain_target], side_t["C"][gain_target]
        gain = 1.0 - tc / tp
        print(f"gain of {gain_target} over prev: {100.0 * gain:+.2f} % (needs >= {gain_pct} %)")
        if gain < gain_pct / 100.0:
            status = 1
            print("GAIN BELOW TARGET")
    print("compare: PASS" if status == 0 else "compare: FAIL")
    return status


# --------------------------------------------------------------------------------------------------------------------
# lines
# --------------------------------------------------------------------------------------------------------------------
class _LineTimer:
    """Exclusive time per executed line of the traced files: each interval goes to the line that was running."""

    def __init__(self, files: Set[str], totals: Dict[Tuple[str, int], int]) -> None:
        self.files = files
        self.totals = totals
        self.stack: List[List[Any]] = []  # [path, line, start] per traced frame

    def _charge(self, now: int) -> None:
        if self.stack:
            top = self.stack[-1]
            key = (top[0], top[1])
            self.totals[key] = self.totals.get(key, 0) + now - top[2]
            top[2] = now

    def global_trace(self, frame: types.FrameType, _event: str, _arg: Any) -> Any:
        if frame.f_code.co_filename not in self.files:
            return None
        now = _PERF_NS()
        self._charge(now)
        self.stack.append([frame.f_code.co_filename, frame.f_lineno, now])
        return self.local_trace

    def local_trace(self, frame: types.FrameType, event: str, _arg: Any) -> Any:
        now = _PERF_NS()
        if event == "line":
            self._charge(now)
            self.stack[-1][1] = frame.f_lineno
        elif event == "return":
            self._charge(now)
            self.stack.pop()
            if self.stack:
                self.stack[-1][2] = now
        return self.local_trace


def cmd_lines(src: str, capture: str, target: str, top: int) -> int:
    if target not in TARGET_KEYS:
        print(f"unknown target {target}; choose from {list(TARGET_KEYS)}")
        return 1
    index = _load_index(capture)
    mods = _import_stage(src)
    setattr(time, "perf_counter", rc_tool._frozen_perf_counter)
    totals: Dict[Tuple[str, int], int] = {}
    n_calls = 0
    for source, path in _sources(index, capture):
        if source == PYTEST_SOURCE:
            continue
        for rec_target, _nodeid, blob in _read_stream(path):
            if rec_target != target:
                continue
            obj, args, kwargs = pickle.loads(blob)
            method = _resolve(target, obj, mods)
            timer = _LineTimer(_module_files(mods), totals)
            sys.settrace(timer.global_trace)
            try:
                method(*args, **kwargs)
            except Exception:
                pass
            finally:
                sys.settrace(None)
            n_calls += 1
    total = max(1, sum(totals.values()))
    print(f"{target}: {n_calls} scenario calls replayed under a line tracer. Shares only: the absolute times include "
          "the tracer's overhead.")
    for (path, line), ns in sorted(totals.items(), key=lambda item: -item[1])[:top]:
        text = linecache.getline(path, line).strip()
        print(f"{100.0 * ns / total:6.2f} %  {os.path.basename(path)}:{line:<5} {text[:100]}")
    return 0


# --------------------------------------------------------------------------------------------------------------------
# coverage and pytest
# --------------------------------------------------------------------------------------------------------------------
def _cov_child(src: str, name: str, out: str) -> None:
    setattr(time, "perf_counter", rc_tool._frozen_perf_counter)
    mods = _import_stage(src)
    hits: Dict[str, Set[int]] = {}
    _trace_lines(_module_files(mods), hits)
    try:
        res = rc_tool._run_child(src, name, "bench")
    finally:
        sys.settrace(None)
    _check_stage(src, mods)
    _write_json(out, {"ticks_run": res["ticks_run"], "error": res["error"],
                      "lines": {fn: sorted(lines) for fn, lines in hits.items()}})


def _pytest_child(src: str, slow_clock: float, cov_out: Optional[str], result: str, args: List[str]) -> None:
    mods = _import_stage(src)
    hits: Optional[Dict[str, Set[int]]] = {} if cov_out else None
    code = _run_pytest(src, mods, args, slow_clock, [], hits)
    if cov_out and hits is not None:
        _write_json(cov_out, dict(_coverage_report(src, hits), pytest_args=args, pytest_exit=code,
                                  slow_clock=slow_clock))
    _write_json(result, {"pytest_exit": code})


def _spawn_pytest(src: str, slow_clock: float, domain: int, cov_out: Optional[str], args: List[str]) -> int:
    with tempfile.TemporaryDirectory() as tmp:
        result = os.path.join(tmp, "result.json")
        extra = ["--cov-out", cov_out] if cov_out else []
        _run_tool(["_pytest_child", "--src", src, "--slow-clock", str(slow_clock), "--result", result] + extra
                  + ["--"] + args, domain, quiet=False)
        if not os.path.exists(result):
            raise SystemExit("the pytest child did not finish")
        return int(_load_json(result)["pytest_exit"])


def cmd_pytest(src: str, slow_clock: Optional[float], domain: int, cov_out: Optional[str], args: List[str]) -> int:
    factor = slow_clock if slow_clock is not None else (50.0 if cov_out else 1.0)
    code = _spawn_pytest(src, factor, domain, cov_out, args or [os.path.join(src, "test")] + list(PYTEST_ARGS))
    if cov_out:
        _print_coverage(_load_json(cov_out))
    print(f"pytest exit {code} ({STAGE} modules from {src}, clock slowed x{factor:g})")
    return code


def cmd_coverage(src: str, tests: str, out: str, floor: Optional[str], domain: int) -> int:
    hits: Dict[str, Set[int]] = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in rc_tool.SCENARIOS:
            path = os.path.join(tmp, name + ".json")
            if _run_tool(["_cov_child", "--src", src, "--scenario", name, "--out", path], domain, quiet=True) != 0:
                return 1
            res = _load_json(path)
            for fn, lines in res["lines"].items():
                hits.setdefault(fn, set()).update(lines)
            print(f"{name}: {res['ticks_run']} ticks, error={res['error']}", flush=True)
        path = os.path.join(tmp, "pytest.json")
        code = _spawn_pytest(src, 50.0, domain, path, [tests] + list(PYTEST_ARGS))
        for fn, lines in _load_json(path)["lines"].items():
            hits.setdefault(fn, set()).update(lines)
        print(f"pytest exit {code}")
    report = _coverage_report(src, hits)
    report["pytest_exit"] = code
    _write_json(out, report)
    _print_coverage(report)
    print(f"coverage written to {out}")
    if floor is None:
        return 0
    status = 0
    for fn, row in _load_json(floor)["files"].items():
        missed, allowed = len(report["files"][fn]["missed"]), len(row["missed"])
        verdict = "ok" if missed <= allowed else "ABOVE FLOOR"
        status = status if missed <= allowed else 1
        print(f"floor {fn}: {missed} missed lines, floor {allowed}: {verdict}")
    return status


# --------------------------------------------------------------------------------------------------------------------
# astdiff and splitcheck
# --------------------------------------------------------------------------------------------------------------------
def _normalized(src: str, fn: str) -> ast.Module:
    with open(os.path.join(src, "disaster_recovery", fn), "r", encoding="utf-8") as f:
        tree = rc_tool._Normalizer().visit(ast.parse(f.read()))
    if not isinstance(tree, ast.Module):
        raise SystemExit(f"cannot normalise {fn}")
    return ast.fix_missing_locations(tree)  # the normaliser's new Assign nodes, for ast.unparse


def _dump_text(nodes: Sequence[ast.AST]) -> Tuple[str, str]:
    return "[" + ", ".join(ast.dump(n) for n in nodes) + "]", "\n".join(ast.unparse(n) for n in nodes)


def _class_definitions(fn: str, node: ast.ClassDef, qual: str, defs: Dict[str, Tuple[str, str]]) -> None:
    rest: List[ast.stmt] = []
    for child in node.body:
        if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
            _put_definition(defs, f"{fn}:{qual}.{child.name}", _dump_text([child]))
        elif isinstance(child, ast.ClassDef):
            _class_definitions(fn, child, f"{qual}.{child.name}", defs)
        else:
            rest.append(child)
    parts = [_dump_text(node.bases), _dump_text(node.keywords), _dump_text(node.decorator_list), _dump_text(rest)]
    head = "class " + node.name
    _put_definition(defs, f"{fn}:{qual}", (head + "|".join(p[0] for p in parts),
                                           head + "\n" + "\n".join(p[1] for p in parts)))


def _put_definition(defs: Dict[str, Tuple[str, str]], key: str, value: Tuple[str, str]) -> None:
    if key in defs:
        raise SystemExit(f"{key} is defined twice")
    defs[key] = value


def _definitions(src: str) -> Dict[str, Tuple[str, str]]:
    """Normalised (dump, text) keyed <file>:<module> (statements outside def and class; typing imports are dropped
    by the normaliser), <file>:<Class> (bases, decorators, statements outside methods) and <file>:<qualname>."""
    defs: Dict[str, Tuple[str, str]] = {}
    for fn in STAGE_FILES:
        module_stmts: List[ast.stmt] = []
        for node in _normalized(src, fn).body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                _put_definition(defs, f"{fn}:{node.name}", _dump_text([node]))
            elif isinstance(node, ast.ClassDef):
                _class_definitions(fn, node, node.name, defs)
            else:
                module_stmts.append(node)
        _put_definition(defs, f"{fn}:<module>", _dump_text(module_stmts))
    return defs


def cmd_astdiff(base: str, cand: str, expect_changed: List[str], allow_missing: List[str], show: bool) -> int:
    defs_a, defs_b = _definitions(base), _definitions(cand)
    common = sorted(set(defs_a) & set(defs_b))
    changed = [key for key in common if defs_a[key][0] != defs_b[key][0]]
    missing = sorted(set(defs_a) - set(defs_b))
    added = sorted(set(defs_b) - set(defs_a))
    status = 0
    print(f"{len(common) - len(changed)} definitions identical after normalisation")
    for key in changed:
        expected = key in expect_changed
        status = status if expected else 1
        print(f"CHANGED  {key}" + ("  (expected)" if expected else "  UNEXPECTED"))
        if show:
            for line in difflib.unified_diff(defs_a[key][1].splitlines(), defs_b[key][1].splitlines(), "base", "cand",
                                             n=1, lineterm=""):
                print(f"    {line}")
    for key in missing:
        allowed = key in allow_missing
        status = status if allowed else 1
        print(f"MISSING  {key}" + ("  (allowed)" if allowed else "  UNEXPECTED"))
    for key in added:
        print(f"NEW      {key}")
    for key in expect_changed:
        if key not in changed:
            print(f"note: {key} was expected to change but did not")
    print(f"astdiff: {len(changed)} changed, {len(missing)} missing, {len(added)} new: "
          + ("PASS" if status == 0 else "FAIL"))
    return status


def _methods(tree: ast.Module) -> Dict[str, Dict[str, ast.FunctionDef]]:
    return {node.name: {m.name: m for m in node.body if isinstance(m, ast.FunctionDef)}
            for node in tree.body if isinstance(node, ast.ClassDef)}


def _calls_self(node: ast.AST, name: str, cls_name: str) -> bool:
    """Whether ``node`` calls method ``name`` through self, or through its class (a static piece)."""
    return any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == name
               and isinstance(n.func.value, ast.Name) and n.func.value.id in ("self", cls_name)
               for n in ast.walk(node))


def _contains(have: List[str], want: List[str]) -> bool:
    return any(have[i:i + len(want)] == want for i in range(len(have) - len(want) + 1))


def _locate(piece: ast.FunctionDef, parent: ast.FunctionDef) -> Optional[str]:
    """Where the piece's statements (docstring dropped) run contiguously in PREV's parent: its top-level body, or the
    body or else-branch of one of its top-level ifs. A trailing return that PREV lacks is tried without."""
    stmts = list(piece.body)
    first = stmts[0] if stmts else None
    if isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant) and isinstance(first.value.value, str):
        stmts = stmts[1:]
    wants = [[ast.dump(s) for s in stmts]]
    if len(stmts) > 1 and isinstance(stmts[-1], ast.Return):
        wants.append(wants[0][:-1])
    places: List[Tuple[str, List[ast.stmt]]] = [("top", parent.body)]
    for stmt in parent.body:
        if isinstance(stmt, ast.If):
            places += [(f"if@{stmt.lineno}", stmt.body), (f"else@{stmt.lineno}", stmt.orelse)]
    for want in wants:
        for label, seq in places:
            if want and _contains([ast.dump(s) for s in seq], want):
                return label
    return None


def cmd_splitcheck(base: str, cand: str) -> int:
    status = 0
    pieces = 0
    for fn in STAGE_FILES:
        prev_classes, cand_classes = _methods(_normalized(base, fn)), _methods(_normalized(cand, fn))
        for cls_name, cand_methods in cand_classes.items():
            prev_methods = prev_classes.get(cls_name, {})
            for piece in (name for name in cand_methods if name not in prev_methods):
                pieces += 1
                parents = [name for name, node in cand_methods.items()
                           if name in prev_methods and _calls_self(node, piece, cls_name)]
                if len(parents) != 1:
                    status = 1
                    print(f"FAIL {fn}:{cls_name}.{piece}: called through self or {cls_name} by {len(parents)} existing "
                          f"methods "
                          f"{parents}, not exactly one")
                    continue
                where = _locate(cand_methods[piece], prev_methods[parents[0]])
                if where is None:
                    status = 1
                    print(f"FAIL {fn}:{cls_name}.{piece}: its statements are not a contiguous run of "
                          f"{cls_name}.{parents[0]} in base")
                else:
                    print(f"OK {cls_name}.{piece} <- {cls_name}.{parents[0]} [{where}]")
    print(f"splitcheck: {pieces} new methods: " + ("PASS" if status == 0 else "FAIL"))
    return status


# --------------------------------------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------------------------------------
def _after_dashes(args: List[str]) -> List[str]:
    return args[1:] if args[:1] == ["--"] else args


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--stage", choices=sorted(STAGES), default="s2", help="the refactor stage (default: s2)")
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("capture")
    p.add_argument("--src", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--scenario", action="extend", nargs="+",
                   help="; ".join(f"{name} default: {' '.join(stage.scenarios)}" for name, stage in STAGES.items()))
    p.add_argument("--pytest", help="also capture a test run of this test folder or file")
    p.add_argument("--pytest-every", type=int, default=10)
    p.add_argument("--pytest-max", type=int, default=12, help="calls kept per test and target; 0: no limit")
    p.add_argument("--slow-clock", type=float, default=50.0)
    p.add_argument("--domain", type=int, default=88)
    p = sub.add_parser("replay")
    p.add_argument("--src", required=True)
    p.add_argument("--capture", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--repeat", type=int, default=7)
    p.add_argument("--cov", help="also write the lines of the stage files the replayed calls run")
    p = sub.add_parser("compare")
    p.add_argument("--ref", required=True)
    p.add_argument("--base", nargs="+", required=True)
    p.add_argument("--cand", nargs="+", required=True)
    p.add_argument("--prev", nargs="+")
    p.add_argument("--gain-target")
    p.add_argument("--limit-pct", type=float, default=3.0)
    p.add_argument("--gain-pct", type=float, default=5.0)
    p.add_argument("--noise-pct", type=float, default=1.5)
    p.add_argument("--noise-trim", type=int, default=0, help="runs of each side left out of the noise check")
    p.add_argument("--gate-modules", nargs="*", help="modules whose targets the time limit holds for (default: all)")
    p = sub.add_parser("lines")
    p.add_argument("--src", required=True)
    p.add_argument("--capture", required=True)
    p.add_argument("--target", required=True)
    p.add_argument("--top", type=int, default=15)
    p = sub.add_parser("coverage")
    p.add_argument("--src", required=True)
    p.add_argument("--tests", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--floor", help="a coverage file; fail if a file misses more lines than it does")
    p.add_argument("--domain", type=int, default=90)
    p = sub.add_parser("astdiff")
    p.add_argument("--base", required=True)
    p.add_argument("--cand", required=True)
    p.add_argument("--expect-changed", action="extend", nargs="*", default=[])
    p.add_argument("--allow-missing", action="extend", nargs="*", default=[])
    p.add_argument("--show", action="store_true", help="print a diff of every changed definition")
    p = sub.add_parser("splitcheck")
    p.add_argument("--base", required=True)
    p.add_argument("--cand", required=True)
    p = sub.add_parser("pytest")
    p.add_argument("--src", required=True)
    p.add_argument("--slow-clock", type=float, help="default: 50 with --cov-out, else 1 (the real clock)")
    p.add_argument("--domain", type=int, default=88)
    p.add_argument("--cov-out")
    p.add_argument("pytest_args", nargs=argparse.REMAINDER)
    p = sub.add_parser("_capture_child")
    p.add_argument("--src", required=True)
    p.add_argument("--source", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--summary", required=True)
    p.add_argument("--tests")
    p.add_argument("--every", type=int, default=10)
    p.add_argument("--max", type=int, default=12)
    p.add_argument("--slow-clock", type=float, default=50.0)
    p = sub.add_parser("_cov_child")
    p.add_argument("--src", required=True)
    p.add_argument("--scenario", required=True)
    p.add_argument("--out", required=True)
    p = sub.add_parser("_pytest_child")
    p.add_argument("--src", required=True)
    p.add_argument("--slow-clock", type=float, required=True)
    p.add_argument("--result", required=True)
    p.add_argument("--cov-out")
    p.add_argument("pytest_args", nargs=argparse.REMAINDER)
    a = parser.parse_args(argv)
    _set_stage(a.stage)
    if a.cmd in ("capture", "replay", "lines", "coverage", "pytest"):
        _ensure_hashseed()
    if a.cmd in ("compare", "astdiff", "splitcheck"):
        if a.cmd == "compare":
            return cmd_compare(a.ref, a.base, a.cand, a.prev, a.gain_target, a.limit_pct, a.gain_pct, a.noise_pct,
                               a.noise_trim, a.gate_modules)
        if a.cmd == "astdiff":
            return cmd_astdiff(os.path.abspath(a.base), os.path.abspath(a.cand), a.expect_changed, a.allow_missing,
                               a.show)
        return cmd_splitcheck(os.path.abspath(a.base), os.path.abspath(a.cand))
    src = os.path.abspath(a.src)
    if a.cmd == "capture":
        return cmd_capture(src, a.out, a.scenario, a.pytest, a.pytest_every, a.pytest_max, a.slow_clock, a.domain)
    if a.cmd == "replay":
        return cmd_replay(src, a.capture, a.out, a.repeat, a.cov)
    if a.cmd == "lines":
        return cmd_lines(src, a.capture, a.target, a.top)
    if a.cmd == "coverage":
        return cmd_coverage(src, a.tests, a.out, a.floor, a.domain)
    if a.cmd == "pytest":
        return cmd_pytest(src, a.slow_clock, a.domain, a.cov_out, _after_dashes(a.pytest_args))
    if a.cmd == "_capture_child":
        _capture_child(src, a.source, a.out, a.summary, a.tests, a.every, a.max, a.slow_clock)
    elif a.cmd == "_cov_child":
        _cov_child(src, a.scenario, a.out)
    else:
        _pytest_child(src, a.slow_clock, a.cov_out, a.result, _after_dashes(a.pytest_args))
    return 0


if __name__ == "__main__":
    sys.exit(main())
