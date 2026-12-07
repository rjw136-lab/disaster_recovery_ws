"""Tests for scripts/host/replot_learning_curves.py (reproducibility against committed PNGs)."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_HOST_DIR = REPO_ROOT / "scripts" / "host"
if str(SCRIPTS_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_HOST_DIR))

import replot_learning_curves as rlc  # noqa: E402


def test_replot_phase4_v3_real_tb3_matches_committed_png_sha256(tmp_path: Path) -> None:
    """Replot Phase 4 v3 real_tb3 from committed history JSONs and verify exact SHA-256 parity."""
    out_png = tmp_path / "phase4_cppo_learning_curves_real_tb3.png"
    rc = rlc.main(["--preset", "phase4_v3_real_tb3", "--out", str(out_png)])
    assert rc == 0
    assert out_png.is_file()

    expected_png = REPO_ROOT / "docs" / "images" / "evidence" / "phase4_cppo_learning_curves_real_tb3.png"
    assert expected_png.is_file()
    assert rlc.sha256_file(out_png) == rlc.sha256_file(expected_png)


def test_replot_phase4_v4_4_sim_matches_committed_png_sha256(tmp_path: Path) -> None:
    """Replot Phase 4 v4.4 sim from committed history JSONs and verify exact SHA-256 parity."""
    out_png = tmp_path / "phase4_cppo_learning_curves_sim.png"
    rc = rlc.main(["--preset", "phase4_v4_4_sim", "--out", str(out_png)])
    assert rc == 0
    assert out_png.is_file()

    expected_png = (
        REPO_ROOT / "docs" / "images" / "evidence_phase4_v4_4_full" / "phase4_cppo_learning_curves_sim.png"
    )
    assert expected_png.is_file()
    assert rlc.sha256_file(out_png) == rlc.sha256_file(expected_png)


def test_load_replot_inputs_validates_all_presets_and_rejects_mismatch(tmp_path: Path) -> None:
    """All four repository presets load cleanly and seed/metric mismatches fail fast."""
    for name, preset in rlc.PRESETS.items():
        seeds, distill = rlc.load_replot_inputs(
            REPO_ROOT / preset.summary_rel,
            REPO_ROOT / preset.history_dir_rel,
            preset.track,
        )
        assert [s["seed"] for s in seeds] == [101, 202, 303], name
        assert all(isinstance(s["history"], list) and len(s["history"]) >= 7 for s in seeds), name
        assert "onnx_eval" in distill, name

    # Copy one preset history dir and corrupt best_unseen_sr to verify fail-fast validation.
    preset = rlc.PRESETS["phase3_sim"]
    bad_dir = tmp_path / "bad_hist"
    bad_dir.mkdir()
    for src in (REPO_ROOT / preset.history_dir_rel).glob("history_seed*.json"):
        doc = json.loads(src.read_text(encoding="utf-8"))
        if doc["seed"] == 101:
            doc["best_unseen_sr"] = 0.0
        (bad_dir / src.name).write_text(json.dumps(doc), encoding="utf-8")

    with pytest.raises(ValueError, match="best_unseen_sr mismatch"):
        rlc.load_replot_inputs(REPO_ROOT / preset.summary_rel, bad_dir, preset.track)
