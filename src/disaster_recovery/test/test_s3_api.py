#!/usr/bin/env python3
"""Contract of the S3 policy-inference modules (#54).

Refactor stage S3 restructures rl_context_policy and td3_policy without changing what they do. recovery_controller,
the tests, the training scripts and scripts/host import or call the names below, and the robot imports both modules
without torch (it has onnxruntime and numpy only). So each name has to stay importable as the same kind of object
with the same parameters, the torch training classes keep their state_dict keys (the checkpoints), the modules keep
their one-way dependencies on the rest of the package, and an import without torch defines the same names and gives
the same outputs, bit for bit, as one with it.
"""
import ast
import inspect
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Set, Tuple

import pytest

import disaster_recovery.dynamic_tracker as dt
import disaster_recovery.rl_context_policy as rl
import disaster_recovery.td3_policy as td3

PKG_DIR = Path(rl.__file__).resolve().parent
CONFIG_DIR = PKG_DIR.parent / "config"
MODULES: Dict[str, Any] = {"rl_context_policy": rl, "td3_policy": td3}
TORCH_ONLY = ("TemporalContextActorCritic", "DistilledEdgeStudent", "scale_raw_action")

CONTRACT: Dict[Any, Dict[str, List[str]]] = {
    rl: {
        "classes": ["ContextRLStudentPolicy"],
        "constants": ["FLAT_INPUT_DIM", "HISTORY_LEN", "PATCH_SIZE", "PATCH_SPAN_M", "PHASE4_FLAT_INPUT_DIM",
                      "PHASE4_PATCH_CHANNELS", "SEMANTIC_FLAT_INPUT_DIM", "STEP_FEAT_DIM", "TB3_MAX_V", "TB3_MAX_W",
                      "TB3_MIN_V"],
        "functions": ["_wrap_angle", "compute_flat_input_dim", "compute_homotopy_blend", "compute_homotopy_gate"],
    },
    td3: {
        "classes": ["TD3Actor", "TD3Critic", "TD3LocalAvoidancePolicy"],
        "constants": [],
        "functions": ["check_line_of_sight_clear", "compute_expert_avoidance_action", "extract_state_vector",
                      "normalize_angle"],
    },
}


def test_s3_modules_keep_their_import_contract() -> None:
    problems: List[str] = []
    for mod, spec in CONTRACT.items():
        short = mod.__name__.rsplit(".", 1)[-1]
        for name in spec["classes"]:
            if not inspect.isclass(getattr(mod, name, None)):
                problems.append(f"{short}.{name} is gone or no longer a class")
        for name in spec["constants"]:
            if not isinstance(getattr(mod, name, None), (int, float)):
                problems.append(f"{short}.{name} is gone or no longer an int or float")
        for name in spec["functions"]:
            if not inspect.isfunction(getattr(mod, name, None)):
                problems.append(f"{short}.{name} is gone or no longer a function")
    if rl.HAS_TORCH:
        for name in TORCH_ONLY:
            if not callable(getattr(rl, name, None)):
                problems.append(f"rl_context_policy.{name} is gone although torch is there")
    policy = rl.ContextRLStudentPolicy
    for name in ("predict", "observe", "reset"):
        if not inspect.isfunction(inspect.getattr_static(policy, name, None)):
            problems.append(f"ContextRLStudentPolicy.{name} is gone or no longer a plain method")
    for name in ("_build_step_and_patch", "project_semantic_channels"):
        if not isinstance(inspect.getattr_static(policy, name, None), staticmethod):
            problems.append(f"ContextRLStudentPolicy.{name} is gone or no longer a static method")
    instance = policy(str(CONFIG_DIR / "real_tb3_policy_student.onnx"))
    for name in ("patch_channels", "last_ch123_peak", "sess", "input_name", "hist"):
        if not hasattr(instance, name):
            problems.append(f"ContextRLStudentPolicy instances lost the attribute {name}")
    assert not problems, "\n".join(problems)


# Package modules each file may import: the policies may lean on the math and the tracker, never the other way round
# (test_s2_api.py keeps dynamic_tracker free of package imports).
ALLOWED_PACKAGE_IMPORTS: Dict[str, Set[str]] = {
    "rl_context_policy.py": {"disaster_recovery.dynamic_tracker", "disaster_recovery.recovery_math"},
    "td3_policy.py": set(),
}


def _imported_modules(path: Path) -> Set[str]:
    """Every module ``path`` imports, at any depth, with relative imports spelled disaster_recovery.<module>."""
    names: Set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"), filename=str(path))):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            base = node.module or ""
            if node.level:
                base = "disaster_recovery." + base if base else "disaster_recovery"
            if base == "disaster_recovery":
                names.update("disaster_recovery." + alias.name for alias in node.names)
            else:
                names.add(base)
    return names


def test_s3_package_dependencies_stay_one_way() -> None:
    allowed_roots = set(sys.stdlib_module_names) | {"numpy", "torch", "onnxruntime", "disaster_recovery"}
    problems: List[str] = []
    for file_name, allowed in ALLOWED_PACKAGE_IMPORTS.items():
        names = _imported_modules(PKG_DIR / file_name)
        foreign = sorted(name for name in names if name.split(".")[0] not in allowed_roots)
        if foreign:
            problems.append(f"{file_name} imports beyond the standard library, numpy, torch, onnxruntime: {foreign}")
        package = sorted(name for name in names if name.split(".")[0] == "disaster_recovery" and name not in allowed)
        if package:
            problems.append(f"{file_name} imports package modules beyond {sorted(allowed)}: {package}")
    assert not problems, "\n".join(problems)


def test_s3_patch_geometry_matches_the_tracker() -> None:
    assert rl.PATCH_SIZE == dt.PATCH_SIZE
    assert rl.PATCH_SPAN_M == dt.PATCH_SPAN_M
    for name in ("_EGO_GRID_X", "_EGO_GRID_Y"):
        mine, tracker = getattr(rl, name), getattr(dt, name)
        assert mine.dtype == tracker.dtype == "float32", name
        assert mine.shape == tracker.shape, name
        assert mine.tobytes() == tracker.tobytes(), name


def _plain_signature(obj: Any) -> str:
    sig = inspect.signature(obj)
    params = [p.replace(annotation=inspect.Parameter.empty) for p in sig.parameters.values()]
    return str(sig.replace(parameters=params, return_annotation=inspect.Signature.empty))


# The callables the controller, the tests, the training scripts and scripts/host call, as _plain_signature printed
# them at 12603b7 (Python 3.10, torch 2.6). Keys are "module.Class.attr" or "module.func". The torch classes are only
# defined with torch; td3_policy then defines empty TD3Actor and TD3Critic.
SIGNATURES: Dict[str, str] = {
    "rl_context_policy.ContextRLStudentPolicy.__init__": (
        "(self, onnx_path, v_max=0.2, w_max=0.65, phase2b_mode=False, patch_channels=None, v_min=-0.1)"
    ),
    "rl_context_policy.ContextRLStudentPolicy._build_step_and_patch": (
        "(scan_ranges, rx, ry, rth, tx, ty, cmd_v, cmd_w, act_v, act_w, step_norm=0.0, near_latch_ttl=None, "
        "patch_channels=1, semantic_obstacles=None, semantic_hazards=None, dynamic_ch3=None, angle_min=0.0, "
        "angle_increment=None)"
    ),
    "rl_context_policy.ContextRLStudentPolicy.observe": (
        "(self, scan_ranges, rx, ry, rth, tx, ty, cmd_v, cmd_w, act_v, act_w, step_norm=0.0, "
        "semantic_obstacles=None, semantic_hazards=None, dynamic_ch3=None, angle_min=0.0, angle_increment=None)"
    ),
    "rl_context_policy.ContextRLStudentPolicy.predict": (
        "(self, scan_ranges, rx, ry, rth, tx, ty, cmd_v, cmd_w, act_v, act_w, step_norm=0.0, "
        "semantic_obstacles=None, semantic_hazards=None, dynamic_ch3=None, angle_min=0.0, angle_increment=None)"
    ),
    "rl_context_policy.ContextRLStudentPolicy.project_semantic_channels": (
        "(rx, ry, rth, semantic_obstacles=None, semantic_hazards=None)"
    ),
    "rl_context_policy.ContextRLStudentPolicy.reset": "(self)",
    "rl_context_policy._wrap_angle": "(angle)",
    "rl_context_policy.compute_flat_input_dim": "(patch_channels=1)",
    "rl_context_policy.compute_homotopy_blend": (
        "(v_base, w_base, v_rl, w_rl, alpha_rl, ch123_peak, v_min=-0.1, v_max=0.2, w_max=0.65)"
    ),
    "rl_context_policy.compute_homotopy_gate": "(ch123_peak)",
    "rl_context_policy.scale_raw_action": "(raw_tanh)",
    "rl_context_policy.TemporalContextActorCritic.__init__": "(self, hidden_dim=64, patch_channels=1)",
    "rl_context_policy.TemporalContextActorCritic.encode": "(self, obs_hist, local_patch)",
    "rl_context_policy.TemporalContextActorCritic.forward": "(self, obs_hist, local_patch)",
    "rl_context_policy.TemporalContextActorCritic.get_action_and_value": (
        "(self, obs_hist, local_patch, action_taken=None, deterministic=False)"
    ),
    "rl_context_policy.DistilledEdgeStudent.__init__": "(self, patch_channels=1)",
    "rl_context_policy.DistilledEdgeStudent.forward": "(self, flat_obs, local_patch=None)",
    "td3_policy.check_line_of_sight_clear": (
        "(scan_ranges, robot_x, robot_y, robot_yaw, target_x, target_y, clearance_dist=0.38)"
    ),
    "td3_policy.compute_expert_avoidance_action": "(state, max_v=0.15, min_v=0.03, max_w=0.6)",
    "td3_policy.extract_state_vector": (
        "(scan_ranges, robot_x, robot_y, robot_yaw, target_x, target_y, last_v=0.0, last_w=0.0, max_v=0.15, "
        "max_w=0.6, num_laser_bins=24, max_laser_range=3.5)"
    ),
    "td3_policy.normalize_angle": "(angle)",
    "td3_policy.TD3LocalAvoidancePolicy.__init__": (
        "(self, model_path=None, max_v=0.15, min_v=0.03, max_w=0.6, device='cpu', allow_untrained=False)"
    ),
    "td3_policy.TD3LocalAvoidancePolicy.export_onnx": "(self, output_path)",
    "td3_policy.TD3LocalAvoidancePolicy.load": "(self, path)",
    "td3_policy.TD3LocalAvoidancePolicy.predict": "(self, state)",
    "td3_policy.TD3Actor.__init__": "(self, state_dim=28, action_dim=2, max_v=0.15, min_v=0.03, max_w=0.6)",
    "td3_policy.TD3Actor.forward": "(self, state)",
    "td3_policy.TD3Critic.__init__": "(self, state_dim=28, action_dim=2)",
    "td3_policy.TD3Critic.forward": "(self, state, action)",
    "td3_policy.TD3Critic.q1": "(self, state, action)",
}
TORCH_KEYS = {key for key in SIGNATURES
              if key.split(".")[1] in ("TemporalContextActorCritic", "DistilledEdgeStudent", "scale_raw_action",
                                       "TD3Actor", "TD3Critic")}


def test_s3_entry_point_signatures() -> None:
    assert len(SIGNATURES) == 30 and len(TORCH_KEYS) == 12
    problems: List[str] = []
    for key, expected in SIGNATURES.items():
        if key in TORCH_KEYS and not (rl.HAS_TORCH and td3.TORCH_AVAILABLE):
            continue
        module_name, *attrs = key.split(".")
        obj: Any = MODULES[module_name]
        for attr in attrs:
            obj = getattr(obj, attr, None)
        if obj is None:
            problems.append(f"{key} is gone")
            continue
        actual = _plain_signature(obj)
        if actual != expected:
            problems.append(f"{key}\n  expected {expected}\n  actual   {actual}")
    assert not problems, "\n".join(problems)


# (name, shape) of every state_dict entry, in order, at 12603b7: the keys the training checkpoints store.
STATE_DICT_KEYS: Dict[str, List[Tuple[str, Tuple[int, ...]]]] = {
    "TemporalContextActorCritic": [
        ("log_std", (2,)), ("spatial_conv.0.weight", (16, 4, 3, 3)), ("spatial_conv.0.bias", (16,)),
        ("spatial_conv.2.weight", (24, 16, 3, 3)), ("spatial_conv.2.bias", (24,)),
        ("spatial_conv.6.weight", (48, 216)), ("spatial_conv.6.bias", (48,)), ("temporal_proj.0.weight", (64, 34)),
        ("temporal_proj.0.bias", (64,)), ("temporal_proj.1.weight", (64,)), ("temporal_proj.1.bias", (64,)),
        ("gru.weight_ih_l0", (192, 64)), ("gru.weight_hh_l0", (192, 64)), ("gru.bias_ih_l0", (192,)),
        ("gru.bias_hh_l0", (192,)), ("actor_net.0.weight", (128, 146)), ("actor_net.0.bias", (128,)),
        ("actor_net.2.weight", (128, 128)), ("actor_net.2.bias", (128,)), ("actor_net.4.weight", (2, 128)),
        ("actor_net.4.bias", (2,)), ("critic_net.0.weight", (128, 146)), ("critic_net.0.bias", (128,)),
        ("critic_net.2.weight", (128, 128)), ("critic_net.2.bias", (128,)), ("critic_net.4.weight", (1, 128)),
        ("critic_net.4.bias", (1,)),
    ],
    "DistilledEdgeStudent": [
        ("tcn.0.weight", (48, 34, 4)), ("tcn.0.bias", (48,)), ("tcn.2.weight", (64, 48, 3)), ("tcn.2.bias", (64,)),
        ("tcn.5.weight", (64, 192)), ("tcn.5.bias", (64,)), ("spatial.0.weight", (12, 4, 3, 3)),
        ("spatial.0.bias", (12,)), ("spatial.2.weight", (16, 12, 3, 3)), ("spatial.2.bias", (16,)),
        ("spatial.6.weight", (48, 144)), ("spatial.6.bias", (48,)), ("head.0.weight", (96, 146)),
        ("head.0.bias", (96,)), ("head.2.weight", (64, 96)), ("head.2.bias", (64,)), ("head.4.weight", (2, 64)),
        ("head.4.bias", (2,)),
    ],
    "TD3Actor": [
        ("sector_weights", (1, 6)), ("fc1.weight", (128, 28)), ("fc1.bias", (128,)), ("ln1.weight", (128,)),
        ("ln1.bias", (128,)), ("fc2.weight", (128, 128)), ("fc2.bias", (128,)), ("ln2.weight", (128,)),
        ("ln2.bias", (128,)), ("fc3.weight", (2, 128)), ("fc3.bias", (2,)),
    ],
    "TD3Critic": [
        ("q1_fc1.weight", (128, 30)), ("q1_fc1.bias", (128,)), ("q1_fc2.weight", (128, 128)), ("q1_fc2.bias", (128,)),
        ("q1_fc3.weight", (1, 128)), ("q1_fc3.bias", (1,)), ("q2_fc1.weight", (128, 30)), ("q2_fc1.bias", (128,)),
        ("q2_fc2.weight", (128, 128)), ("q2_fc2.bias", (128,)), ("q2_fc3.weight", (1, 128)), ("q2_fc3.bias", (1,)),
    ],
}


def test_s3_torch_classes_keep_their_state_dict_keys() -> None:
    if not (rl.HAS_TORCH and td3.TORCH_AVAILABLE):
        pytest.skip("torch is not installed")
    models: Dict[str, Any] = {
        "TemporalContextActorCritic": rl.TemporalContextActorCritic(hidden_dim=64, patch_channels=4),
        "DistilledEdgeStudent": rl.DistilledEdgeStudent(patch_channels=4),
        "TD3Actor": td3.TD3Actor(),
        "TD3Critic": td3.TD3Critic(),
    }
    for name, model in models.items():
        assert [(key, tuple(value.shape)) for key, value in model.state_dict().items()] == STATE_DICT_KEYS[name], name


# Runs in a child process: with block_torch, "import torch" fails as on the robot. Prints the names an import defines
# and, as float.hex, every output of the real models on a fixed scan, plus the bytes of the history they were fed.
_CHILD = r"""
import hashlib, json, math, sys
cfg = json.loads(sys.argv[1])
if cfg["block_torch"]:
    sys.modules["torch"] = None
sys.path[:0] = cfg["path"]
from pathlib import Path
import numpy as np
import disaster_recovery.rl_context_policy as rl
import disaster_recovery.td3_policy as td3
config = Path(cfg["config"])
scan = np.linspace(0.2, 3.0, 360, dtype=np.float32)
scan[10], scan[200], scan[300] = np.nan, np.inf, 0.0
semantic = {"semantic_obstacles": [(0.5, 0.2, 0.1)], "semantic_hazards": [(0.8, -0.3, 0.2)]}
phase4 = dict(semantic, dynamic_ch3=np.full((12, 12), 0.25, np.float32))
outputs = []
for name, extra in (("real_tb3_policy_student.onnx", {}), ("real_tb3_policy_student_semantic_v3.onnx", semantic),
                    ("real_tb3_policy_student_phase4.onnx", phase4)):
    policy = rl.ContextRLStudentPolicy(str(config / name))
    for k in range(3):
        v, w = policy.predict(scan, 0.1 * k, 0.0, 0.05 * k, 1.5, 0.5, 0.1, 0.0, 0.08, 0.01, step_norm=0.1 * k,
                              angle_min=0.0, angle_increment=2.0 * math.pi / 360.0, **extra)
        hist = hashlib.sha256(np.stack(list(policy.hist)).tobytes()).hexdigest()
        outputs.append([name, policy.patch_channels, float(v).hex(), float(w).hex(),
                        float(policy.last_ch123_peak).hex(), hist])
state = td3.extract_state_vector(scan, 0.0, 0.0, 0.0, 1.0, 0.5)
engine = td3.TD3LocalAvoidancePolicy(str(config / "recovery_td3.onnx"))
fallback = td3.TD3LocalAvoidancePolicy(None)
outputs.append(["td3 state", hashlib.sha256(state.tobytes()).hexdigest()])
outputs.append([engine.model_type] + [float(x).hex() for x in engine.predict(state)])
outputs.append([fallback.model_type] + [float(x).hex() for x in fallback.predict(state)])
print(json.dumps({"rl_file": rl.__file__, "td3_file": td3.__file__,
                  "torch_loaded": sys.modules.get("torch") is not None,
                  "HAS_TORCH": rl.HAS_TORCH, "TORCH_AVAILABLE": td3.TORCH_AVAILABLE,
                  "torch_names": [name for name in ("TemporalContextActorCritic", "DistilledEdgeStudent",
                                                    "scale_raw_action") if hasattr(rl, name)],
                  "mro": [len(td3.TD3Actor.__mro__), len(td3.TD3Critic.__mro__)], "outputs": outputs}))
"""


def _child(block_torch: bool) -> Dict[str, Any]:
    # The source root this process imported the package from goes first: other test modules put their own copy on
    # sys.path when collected, after a harness may already have imported another (verify_s2_refactor.py --src).
    path = [str(Path(rl.__file__).parent.parent)] + sys.path
    cfg = json.dumps({"block_torch": block_torch, "path": path, "config": str(CONFIG_DIR)})
    proc = subprocess.run([sys.executable, "-c", _CHILD, cfg], capture_output=True, text=True, timeout=300,
                          check=False)
    assert proc.returncode == 0, proc.stderr[-4000:]
    result: Dict[str, Any] = json.loads(proc.stdout.strip().splitlines()[-1])
    return result


def test_s3_torch_free_import_and_inference() -> None:
    robot, full = _child(block_torch=True), _child(block_torch=False)
    for result in (robot, full):
        assert (result["rl_file"], result["td3_file"]) == (rl.__file__, td3.__file__)
    assert robot["torch_loaded"] is False
    assert robot["HAS_TORCH"] is False and robot["TORCH_AVAILABLE"] is False
    assert robot["torch_names"] == []
    assert robot["mro"] == [2, 2]  # the empty stand-ins: class TD3Actor: pass, class TD3Critic: pass
    assert [row[:2] for row in robot["outputs"][:9]] == (
        [["real_tb3_policy_student.onnx", 1]] * 3 + [["real_tb3_policy_student_semantic_v3.onnx", 3]] * 3
        + [["real_tb3_policy_student_phase4.onnx", 4]] * 3)
    assert [row[0] for row in robot["outputs"][10:]] == ["onnx", "fallback"]
    assert robot["outputs"] == full["outputs"]
    assert math.isfinite(float.fromhex(robot["outputs"][0][2]))


def test_rl_wrap_angle_is_the_recovery_math_function() -> None:
    from disaster_recovery import recovery_math, rl_context_policy
    assert rl_context_policy._wrap_angle is recovery_math.normalize_angle


def test_rl_ego_grid_is_the_tracker_grid() -> None:
    from disaster_recovery import dynamic_tracker, rl_context_policy
    assert rl_context_policy._EGO_GRID_X is dynamic_tracker._EGO_GRID_X
    assert rl_context_policy._EGO_GRID_Y is dynamic_tracker._EGO_GRID_Y
