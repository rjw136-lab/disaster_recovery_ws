"""Unit tests for data loading and seed validation in scripts/host/plot_scenario_routes_15_atlas.py."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_HOST_DIR = REPO_ROOT / "scripts" / "host"
if str(SCRIPTS_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_HOST_DIR))

import plot_scenario_routes_15_atlas as atlas  # noqa: E402


def test_all_15_scenarios_load_from_benchmark_results_with_matching_seeds() -> None:
    """All 15 panels resolve strictly under benchmark_results and share identical 3-stage seeds."""
    bm_root = (REPO_ROOT / "benchmark_results").resolve()
    assert not hasattr(atlas, "HDD_ROOT")
    assert len(atlas.PANELS) == 15

    for sc, _title, t_idx, _world, _roi in atlas.PANELS:
        p_p2b, p_p3 = atlas._stage_json_paths(sc)
        for path_str in (p_p2b, p_p3):
            resolved = Path(path_str).resolve()
            assert resolved.is_file(), f"Missing benchmark JSON: {resolved}"
            assert resolved.is_relative_to(bm_root), f"Path outside benchmark_results: {resolved}"

        stages = atlas._load_stage_trials(sc)
        assert set(stages.keys()) == {"bas", "p2b", "p3"}

        trial_ids = (1, 2) if sc == "dynamic_gauntlet" else (t_idx,)
        for tid in trial_ids:
            selected = {
                "baseline": atlas._select_trial(stages["bas"], tid, sc, "baseline"),
                "phase2b": atlas._select_trial(stages["p2b"], tid, sc, "phase2b"),
                "phase3": atlas._select_trial(stages["p3"], tid, sc, "phase3"),
            }
            atlas._validate_stage_identity(sc, tid, selected)
            seeds = {rec["seed"] for rec in selected.values()}
            assert len(seeds) == 1, f"{sc} T#{tid}: mismatched seeds {seeds}"


def test_validate_stage_identity_rejects_mismatched_seed() -> None:
    """_validate_stage_identity raises RuntimeError when any stage uses a different seed."""
    bad_records = {
        "baseline": {"trial": 1, "seed": 2127},
        "phase2b": {"trial": 1, "seed": 2127},
        "phase3": {"trial": 1, "seed": 3127},
    }
    with pytest.raises(RuntimeError, match="different seeds"):
        atlas._validate_stage_identity("collapsed", 1, bad_records)


def test_load_stage_trials_rejects_baseline_seed_or_debris_mismatch(tmp_path: Path) -> None:
    """_load_stage_trials raises RuntimeError if phase2b and phase3 baseline seed or debris differ."""
    src_p2b, src_p3 = atlas._stage_json_paths("collapsed")
    p2b_dir = tmp_path / "phase2b_strict_clean"
    p3_dir = tmp_path / "phase3_option2_clean"
    p2b_dir.mkdir()
    p3_dir.mkdir()

    raw_p2b = json.loads(Path(src_p2b).read_text(encoding="utf-8"))
    raw_p3 = json.loads(Path(src_p3).read_text(encoding="utf-8"))

    # Case 1: baseline seed mismatch
    bad_seed_p3 = json.loads(json.dumps(raw_p3))
    bad_seed_p3["baseline"]["trials"][0]["seed"] = 999999
    (p2b_dir / "ab_collapsed_10trials.json").write_text(json.dumps(raw_p2b), encoding="utf-8")
    (p3_dir / "ab_collapsed_10trials.json").write_text(json.dumps(bad_seed_p3), encoding="utf-8")
    with pytest.raises(RuntimeError, match="baseline seed mismatch"):
        atlas._load_stage_trials("collapsed", bm_root=str(tmp_path))

    # Case 2: baseline debris_positions mismatch
    bad_deb_p3 = json.loads(json.dumps(raw_p3))
    bad_deb_p3["baseline"]["trials"][0]["debris_positions"] = [[99.0, 99.0]]
    (p3_dir / "ab_collapsed_10trials.json").write_text(json.dumps(bad_deb_p3), encoding="utf-8")
    with pytest.raises(RuntimeError, match="debris_positions mismatch"):
        atlas._load_stage_trials("collapsed", bm_root=str(tmp_path))
