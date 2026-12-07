#!/usr/bin/env python3
"""Replot Dual-Track RL learning curve PNGs from committed history and summary JSONs.

Combines per-seed update history archives under ``benchmark_results/learning_curve_histories/``
with ``benchmark_results/*_training_summary.json`` and invokes
``train_phase2_v100.plot_learning_curves()`` to reproduce learning curve PNGs deterministically.

Examples:
    python3 scripts/host/replot_learning_curves.py --preset phase3_sim
    python3 scripts/host/replot_learning_curves.py --preset phase4_v3_real_tb3 --out /tmp/v3.png
    python3 scripts/host/replot_learning_curves.py \\
        --summary benchmark_results/phase3_option2_training_summary.json \\
        --history-dir benchmark_results/learning_curve_histories/phase3_option2/sim \\
        --track sim \\
        --out docs/images/evidence_v4/phase3_learning_curves_sim.png
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple


SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]


@dataclass(frozen=True)
class ReplotPreset:
    """Repository-relative input and output locations for a canonical learning curve."""

    summary_rel: str
    history_dir_rel: str
    track: str
    default_out_rel: str


PRESETS: Dict[str, ReplotPreset] = {
    "phase3_sim": ReplotPreset(
        summary_rel="benchmark_results/phase3_option2_training_summary.json",
        history_dir_rel="benchmark_results/learning_curve_histories/phase3_option2/sim",
        track="sim",
        default_out_rel="docs/images/evidence_v4/phase3_learning_curves_sim.png",
    ),
    "phase3_real_tb3": ReplotPreset(
        summary_rel="benchmark_results/phase3_option2_training_summary.json",
        history_dir_rel="benchmark_results/learning_curve_histories/phase3_option2/real_tb3",
        track="real_tb3",
        default_out_rel="docs/images/evidence_v4/phase3_learning_curves_real_tb3.png",
    ),
    "phase4_v3_real_tb3": ReplotPreset(
        summary_rel="benchmark_results/phase4_cppo_v3_training_summary.json",
        history_dir_rel="benchmark_results/learning_curve_histories/phase4_cppo_v3/real_tb3",
        track="real_tb3",
        default_out_rel="docs/images/evidence/phase4_cppo_learning_curves_real_tb3.png",
    ),
    "phase4_v4_4_sim": ReplotPreset(
        summary_rel="benchmark_results/phase4_cppo_v4_4_full_training_summary.json",
        history_dir_rel="benchmark_results/learning_curve_histories/phase4_cppo_v4_4_full/sim",
        track="sim",
        default_out_rel="docs/images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_sim.png",
    ),
}


def sha256_file(path: Path) -> str:
    """Compute the hex SHA-256 digest of a file."""
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_json_dict(path: Path) -> Dict[str, object]:
    with path.open("r", encoding="utf-8") as fh:
        loaded = json.load(fh)
    if not isinstance(loaded, dict):
        raise ValueError(f"Expected JSON object in {path}")
    return loaded


def _as_int(value: object, context: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"Expected int for {context}, got {type(value).__name__}")
    return value


def _as_float(value: object, context: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"Expected float for {context}, got {type(value).__name__}")
    return float(value)


def load_replot_inputs(
    summary_path: Path,
    history_dir: Path,
    track: str,
) -> Tuple[List[Dict[str, object]], Dict[str, object]]:
    """Load summary JSON and per-seed history JSONs and verify cross-file consistency."""
    summary_doc = _load_json_dict(summary_path)
    track_obj = summary_doc.get(track)
    if not isinstance(track_obj, dict):
        raise ValueError(f"Track '{track}' not found in {summary_path}")

    raw_seeds = track_obj.get("seeds")
    if not isinstance(raw_seeds, list) or not raw_seeds:
        raise ValueError(f"Track '{track}' in {summary_path} has no seed entries")

    distill_obj = track_obj.get("distilled_onnx")
    if not isinstance(distill_obj, dict):
        raise ValueError(f"Track '{track}' in {summary_path} is missing distilled_onnx")

    if not history_dir.is_dir():
        raise ValueError(f"History directory does not exist: {history_dir}")

    history_by_seed: Dict[int, Dict[str, object]] = {}
    for hist_path in sorted(history_dir.glob("history_seed*.json")):
        hist_doc = _load_json_dict(hist_path)
        seed_val = _as_int(hist_doc.get("seed"), f"{hist_path}:seed")
        if seed_val in history_by_seed:
            raise ValueError(f"Duplicate history file for seed {seed_val} in {history_dir}")
        history_by_seed[seed_val] = hist_doc

    merged_seeds: List[Dict[str, object]] = []
    for raw_seed in raw_seeds:
        if not isinstance(raw_seed, dict):
            raise ValueError(f"Invalid seed entry in {summary_path}")
        seed_val = _as_int(raw_seed.get("seed"), f"{summary_path}:seeds[].seed")
        matched_hist = history_by_seed.get(seed_val)
        if matched_hist is None:
            raise ValueError(f"Missing history_seed*.json for seed {seed_val} in {history_dir}")

        hist_track = matched_hist.get("track")
        if hist_track != track:
            raise ValueError(
                f"Track mismatch for seed {seed_val}: summary has '{track}', history has '{hist_track}'"
            )

        summary_best = _as_float(raw_seed.get("best_unseen_sr"), f"summary seed {seed_val} best_unseen_sr")
        hist_best = _as_float(matched_hist.get("best_unseen_sr"), f"history seed {seed_val} best_unseen_sr")
        if abs(summary_best - hist_best) > 1e-9:
            raise ValueError(
                f"best_unseen_sr mismatch for seed {seed_val}: summary={summary_best}, history={hist_best}"
            )

        if raw_seed.get("early_stopped_at") != matched_hist.get("early_stopped_at"):
            raise ValueError(
                f"early_stopped_at mismatch for seed {seed_val}: "
                f"summary={raw_seed.get('early_stopped_at')}, history={matched_hist.get('early_stopped_at')}"
            )

        hist_rows = matched_hist.get("history")
        if not isinstance(hist_rows, list) or not hist_rows:
            raise ValueError(f"Seed {seed_val} history is empty or invalid in {history_dir}")

        merged_entry: Dict[str, object] = dict(raw_seed)
        merged_entry["history"] = hist_rows
        merged_seeds.append(merged_entry)

    return merged_seeds, dict(distill_obj)


def replot_learning_curve(
    summary_path: Path,
    history_dir: Path,
    track: str,
    out_png: Path,
) -> str:
    """Replot one learning curve PNG via train_phase2_v100.plot_learning_curves()."""
    seed_summaries, distill_res = load_replot_inputs(summary_path, history_dir, track)

    script_dir_str = str(SCRIPT_DIR)
    if script_dir_str not in sys.path:
        sys.path.insert(0, script_dir_str)
    from train_phase2_v100 import plot_learning_curves

    plot_learning_curves(track, seed_summaries, distill_res, str(out_png))
    return sha256_file(out_png)


def _resolve_preset_paths(preset_name: str, repo_root: Path) -> Tuple[Path, Path, str, Path]:
    preset = PRESETS[preset_name]
    return (
        repo_root / preset.summary_rel,
        repo_root / preset.history_dir_rel,
        preset.track,
        repo_root / preset.default_out_rel,
    )


def build_parser() -> argparse.ArgumentParser:
    """Build the CLI argument parser."""
    parser = argparse.ArgumentParser(
        description="Replot RL learning curve PNGs from repository history JSONs and training summaries."
    )
    parser.add_argument(
        "--preset",
        choices=sorted(PRESETS.keys()) + ["all"],
        default=None,
        help="Named repository preset to replot (or 'all' for all four presets).",
    )
    parser.add_argument("--summary", type=Path, default=None, help="Path to *_training_summary.json.")
    parser.add_argument("--history-dir", type=Path, default=None, help="Directory with history_seed*.json files.")
    parser.add_argument("--track", choices=["sim", "real_tb3"], default=None, help="Track key inside summary JSON.")
    parser.add_argument("--out", type=Path, default=None, help="Output PNG path (overrides preset default).")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=REPO_ROOT,
        help="Repository root used to resolve preset paths.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    """CLI entry point."""
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.preset is not None:
        if args.preset == "all":
            if args.out is not None:
                parser.error("--out cannot be used with --preset all")
            names = sorted(PRESETS.keys())
        else:
            names = [args.preset]

        for name in names:
            summary_p, history_d, track, default_out = _resolve_preset_paths(name, args.repo_root)
            out_p = args.out if args.out is not None else default_out
            digest = replot_learning_curve(summary_p, history_d, track, out_p)
            print(f"[OK] {name}: {out_p} ({out_p.stat().st_size} B, sha256={digest})")
        return 0

    missing = [
        flag
        for flag, val in (
            ("--summary", args.summary),
            ("--history-dir", args.history_dir),
            ("--track", args.track),
            ("--out", args.out),
        )
        if val is None
    ]
    if missing:
        parser.error(f"Either --preset or all of --summary/--history-dir/--track/--out required (missing: {missing})")

    digest = replot_learning_curve(args.summary, args.history_dir, args.track, args.out)
    print(f"[OK] {args.track}: {args.out} ({args.out.stat().st_size} B, sha256={digest})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
