"""Tests of ``verify_s2_refactor.py``: compare (#52), the median of several replays per side and noise per run;
the S3 stage (#54), its targets, the recorder for static methods and module functions, ONNX sessions and
splitcheck for static pieces.

Run at the repository root: python3 -m pytest -q -p no:cacheprovider scripts/host/test_verify_s2_refactor.py
"""
import ast
import io
import json
import os
import pickle
import types
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple

import numpy as np
import pytest

import verify_s2_refactor as tool

SOURCES = ("proposed_dynamic", "proposed_gas")
FILTER = "cbf_safety_shield.DiscreteSoftCBFShield.filter"
CALLS = len(SOURCES) * len(tool.TARGET_KEYS) + 1


def _replay(tmp_path: Path, name: str, scale: float = 1.0, target_scale: Optional[Dict[str, float]] = None,
            bad_digest: bool = False) -> str:
    """A replay file: one call per target and scenario source, 1000 ns x ``scale``, and one untimed test call."""
    records: List[List[object]] = []
    for source in SOURCES:
        for target in tool.TARGET_KEYS:
            ns = 1000.0 * scale * (target_scale or {}).get(target, 1.0)
            records.append([source, target, 0, "", f"{source}/{target}", ns])
    records.append([tool.PYTEST_SOURCE, FILTER, 0, "test_x", "pytest/filter", None])
    if bad_digest:
        records[0][4] = "changed"
    path = tmp_path / (name + ".json")
    path.write_text(json.dumps({"src": "", "capture": "", "numpy": "", "repeat": 7, "records": records}))
    return str(path)


def _runs(tmp_path: Path, side: str, target_scale: Optional[Dict[str, float]] = None) -> List[str]:
    """Three replay files of one side, all with the same times."""
    return [_replay(tmp_path, f"{side}{k}", target_scale=target_scale) for k in (1, 2, 3)]


def _compare(capsys: "pytest.CaptureFixture[str]", *args: str) -> Tuple[int, str]:
    status = tool.main(["compare", *args])
    return status, capsys.readouterr().out


def _row(out: str, target: str) -> str:
    return next(line for line in out.splitlines() if line.startswith(target + " "))


def test_compare_takes_the_median_of_the_runs_on_each_side(tmp_path: Path,
                                                           capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    cand = [_replay(tmp_path, "c1"), _replay(tmp_path, "c2", target_scale={FILTER: 1.10}), _replay(tmp_path, "c3")]
    status, out = _compare(capsys, "--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *cand)
    assert status == 0, out
    assert f"C3: {CALLS}/{CALLS} digests identical to the reference" in out
    assert _row(out, FILTER).split()[-1] == "+0.00"
    assert "noise max |run factor - 1| = 0.00 % (limit 1.5 %)" in out  # one target of one run is no run factor


def test_compare_fails_when_the_median_of_the_candidate_runs_regresses(tmp_path: Path,
                                                                       capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    cand = [_replay(tmp_path, f"c{k}", target_scale={FILTER: 1.04}) for k in (1, 2, 3)]
    status, out = _compare(capsys, "--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *cand)
    assert status == 1
    assert _row(out, FILTER).endswith("+4.00  REGRESSION > 3.0 %")
    assert out.rstrip().endswith("compare: FAIL")


def test_compare_checks_the_digests_of_every_run(tmp_path: Path, capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    cand = [_replay(tmp_path, "c1"), _replay(tmp_path, "c2"), _replay(tmp_path, "c3", bad_digest=True)]
    status, out = _compare(capsys, "--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *cand)
    assert status == 1
    assert f"C3: 1 of {CALLS} calls DIFFER from the reference" in out


def test_compare_flags_a_run_the_whole_machine_slowed(tmp_path: Path, capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    base = [_replay(tmp_path, "b1"), _replay(tmp_path, "b2", scale=1.03), _replay(tmp_path, "b3")]
    status, out = _compare(capsys, "--ref", ref, "--base", *base, "--cand", *_runs(tmp_path, "c"))
    assert status == 1
    assert "B2 +3.00 %" in out
    assert "noise max |run factor - 1| = 3.00 % (limit 1.5 %)" in out
    assert "NOISE ABOVE LIMIT" in out


def test_compare_measures_the_gain_against_the_median_of_the_prev_runs(tmp_path: Path,
                                                                       capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    prev = [_replay(tmp_path, "p1"), _replay(tmp_path, "p2", target_scale={FILTER: 0.5}), _replay(tmp_path, "p3")]
    args = ["--ref", ref, "--base", *_runs(tmp_path, "b"), "--prev", *prev, "--gain-target", FILTER]
    status, out = _compare(capsys, *args, "--cand", *_runs(tmp_path, "c", target_scale={FILTER: 0.94}))
    assert status == 0, out
    assert f"gain of {FILTER} over prev: +6.00 % (needs >= 5.0 %)" in out
    status, out = _compare(capsys, *args, "--cand", *_runs(tmp_path, "s", target_scale={FILTER: 0.97}))
    assert status == 1
    assert "GAIN BELOW TARGET" in out


def test_compare_needs_two_runs_on_each_side(tmp_path: Path, capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    status, out = _compare(capsys, "--ref", ref, "--base", _replay(tmp_path, "b1"), "--cand", *_runs(tmp_path, "c"))
    assert status == 1
    assert "two replays at least" in out


def _five(tmp_path: Path, side: str, scales: Tuple[float, ...] = (1.0,) * 5) -> List[str]:
    """Five replay files of one side; run k scaled by scales[k - 1] as a whole."""
    return [_replay(tmp_path, f"{side}{k}", scale=scale) for k, scale in enumerate(scales, 1)]


def test_compare_noise_trim_leaves_out_the_farthest_run_of_each_side(tmp_path: Path,
                                                                     capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    base = _five(tmp_path, "b", (1.0, 1.03, 1.0, 1.0, 1.0))
    status, out = _compare(capsys, "--ref", ref, "--base", *base, "--cand", *_five(tmp_path, "c"), "--noise-trim", "1")
    assert status == 0, out
    assert "B2 +3.00 %" in out  # still listed
    assert ("noise max |run factor - 1| without the farthest 1 run(s) of each side (B2, C1) = 0.00 % (limit 1.5 %)"
            in out)


def test_compare_noise_trim_still_fails_on_a_second_far_run(tmp_path: Path,
                                                            capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    base = _five(tmp_path, "b", (1.0, 1.03, 1.0, 1.02, 1.0))
    status, out = _compare(capsys, "--ref", ref, "--base", *base, "--cand", *_five(tmp_path, "c"), "--noise-trim", "1")
    assert status == 1
    assert "(B2, C1) = 2.00 % (limit 1.5 %)" in out
    assert "NOISE ABOVE LIMIT" in out


def test_compare_noise_trim_keeps_three_runs_of_each_side(tmp_path: Path,
                                                          capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    status, out = _compare(capsys, "--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *_runs(tmp_path, "c"),
                           "--noise-trim", "1")
    assert status == 1
    assert "--noise-trim 1 must leave three runs at least on each side" in out


def test_compare_gate_modules_limits_the_time_check_to_their_targets(tmp_path: Path,
                                                                     capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    args = ["--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *_runs(tmp_path, "c", {FILTER: 1.04})]
    status, out = _compare(capsys, *args, "--gate-modules", "local_grid_planner")
    assert status == 0, out
    assert "time limit gates the targets of: local_grid_planner" in out
    assert _row(out, FILTER).endswith("+4.00  above 3.0 %, not gated")
    status, out = _compare(capsys, *args, "--gate-modules", "cbf_safety_shield", "local_grid_planner")
    assert status == 1
    assert _row(out, FILTER).endswith("+4.00  REGRESSION > 3.0 %")
    status, out = _compare(capsys, *args, "--gate-modules")
    assert status == 0, out
    assert "time limit gates the targets of: no module" in out


def test_compare_gate_modules_refuses_an_unknown_module(tmp_path: Path,
                                                        capsys: "pytest.CaptureFixture[str]") -> None:
    ref = _replay(tmp_path, "ref")
    status, out = _compare(capsys, "--ref", ref, "--base", *_runs(tmp_path, "b"), "--cand", *_runs(tmp_path, "c"),
                           "--gate-modules", "recovery_math")
    assert status == 1
    assert "--gate-modules: recovery_math has no targets" in out


# --------------------------------------------------------------------------------------------------------------------
# S3 stage (#54)
# --------------------------------------------------------------------------------------------------------------------
TD3_ONNX = Path(__file__).resolve().parents[2] / "src/disaster_recovery/config/recovery_td3.onnx"


@pytest.fixture
def s3_stage() -> Iterator[None]:
    tool._set_stage("s3")
    try:
        yield
    finally:
        tool._set_stage("s2")


def test_stage_s3_targets_the_policy_modules(s3_stage: None) -> None:
    assert tool.STAGE_FILES == ("rl_context_policy.py", "td3_policy.py")
    assert "td3_policy.extract_state_vector" in tool.TARGET_KEYS
    assert "rl_context_policy.ContextRLStudentPolicy._build_step_and_patch" in tool.TARGET_KEYS
    assert tool.CAPTURE_SCENARIOS == ("proposed_rl", "proposed_rl_phase4", "baseline_translate_aruco")


def _launch_phase4_overrides() -> Dict[str, Any]:
    """robot_onboard_real.launch.py: the recovery_controller parameters set to the enable_phase4 argument, and that
    argument's default."""
    path = Path(tool.__file__).resolve().parents[2] / "src/disaster_recovery/launch/robot_onboard_real.launch.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    keys = [k.value for node in ast.walk(tree) if isinstance(node, ast.Dict)
            for k, v in zip(node.keys, node.values)
            if isinstance(k, ast.Constant) and isinstance(v, ast.Name) and v.id == "enable_phase4"]
    defaults = [kw.value.value for node in ast.walk(tree) if isinstance(node, ast.Call)
                and node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == "enable_phase4"
                for kw in node.keywords if kw.arg == "default_value" and isinstance(kw.value, ast.Constant)]
    return {"keys": sorted(keys), "default": defaults}


def test_phase4_scenario_starts_the_controller_as_the_robot_launch_does() -> None:
    # The robot runs robot_onboard_real.launch.py: recovery_params_real.yaml (4-channel
    # real_tb3_policy_student_phase4.onnx) with enable_phase4 (default true) switching three parameters on.
    spec = tool.rc_tool.SCENARIOS["proposed_rl_phase4"]
    launch = _launch_phase4_overrides()
    assert launch["default"] == ["true"]
    assert spec["params_file"] == "recovery_params_real.yaml"
    assert sorted(spec["params"]) == launch["keys"] == [
        "enable_cbf_safety_shield", "enable_dynamic_tracker", "use_semantic_rl_policy"]
    assert all(value is True for value in spec["params"].values())
    assert spec["mover"] == tool.rc_tool.CROSSING_MOVER and spec["semantic"] is True


def _stored(stream: io.BytesIO) -> List[Tuple[str, str, bytes]]:
    stream.seek(0)
    calls = []
    while True:
        try:
            calls.append(pickle.load(stream))
        except EOFError:
            return calls


def test_recorder_keeps_static_and_module_calls_without_self(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = types.ModuleType("m")

    class C:
        @staticmethod
        def s(x: int) -> int:
            return x + 1

    def f(x: int) -> int:
        return 2 * x

    setattr(mod, "C", C)
    setattr(mod, "f", f)
    monkeypatch.setattr(tool, "TARGETS", (("m", "C", "s"), ("m", "", "f")))
    stream = io.BytesIO()
    tool._install_recorder({"m": mod}, tool._Recorder(stream, 1, 0))
    assert isinstance(C.__dict__["s"], staticmethod)
    assert C.s(1) == 2
    assert getattr(mod, "f")(2) == 4
    calls = _stored(stream)
    assert [target for target, _nodeid, _blob in calls] == ["m.C.s", "m.f"]
    assert [pickle.loads(blob) for _target, _nodeid, blob in calls] == [(None, (1,), {}), (None, (2,), {})]
    assert [tool._call(target, blob, {"m": mod})[0] for target, _nodeid, blob in calls] == [("ret", 2), ("ret", 4)]


def _td3_session() -> Any:
    import onnxruntime as ort

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    return ort.InferenceSession(str(TD3_ONNX), sess_options=opts, providers=["CPUExecutionProvider"])


def test_inference_session_pickles_by_model_hash_and_digests_alike(tmp_path: Path) -> None:
    models = tmp_path / "models"
    tool._use_model_dir(str(models))
    a, b = _td3_session(), _td3_session()
    blob_a, blob_b = pickle.dumps(a, protocol=5), pickle.dumps(b, protocol=5)
    files = os.listdir(models)
    assert len(files) == 1 and files[0].endswith(".onnx") and len(files[0]) == 64 + len(".onnx")
    back = pickle.loads(blob_a)
    assert pickle.loads(blob_b) is back  # one session per key on replay
    assert tool._digest(a) == tool._digest(b) == tool._digest(back)
    name = a.get_inputs()[0].name
    feed = {name: np.zeros((1, 28), dtype=np.float32)}
    assert back.run(None, feed)[0].tobytes() == a.run(None, feed)[0].tobytes()


def test_splitcheck_accepts_static_pieces_called_through_the_class(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: "pytest.CaptureFixture[str]") -> None:
    base = (
        "class K:\n"
        "    @staticmethod\n"
        "    def p(a):\n"
        "        b = a + 1\n"
        "        c = b * 2\n"
        "        return c\n"
    )
    cand = (
        "class K:\n"
        "    @staticmethod\n"
        "    def p(a):\n"
        "        return K._q(a)\n"
        "\n"
        "    @staticmethod\n"
        "    def _q(a):\n"
        '        """The three statements of p."""\n'
        "        b = a + 1\n"
        "        c = b * 2\n"
        "        return c\n"
    )
    for name, text in (("base", base), ("cand", cand)):
        (tmp_path / name / "disaster_recovery").mkdir(parents=True)
        (tmp_path / name / "disaster_recovery" / "x.py").write_text(text)
    monkeypatch.setattr(tool, "STAGE_FILES", ("x.py",))
    status = tool.cmd_splitcheck(str(tmp_path / "base"), str(tmp_path / "cand"))
    out = capsys.readouterr().out
    assert status == 0, out
    assert "OK K._q <- K.p" in out
