"""Tests of ``verify_s2_refactor.py compare`` (#52): the median of several replays per side, noise per run.

Run at the repository root: python3 -m pytest -q -p no:cacheprovider scripts/host/test_verify_s2_refactor.py
"""
import json
from pathlib import Path
from typing import Dict, List, Optional, Tuple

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
