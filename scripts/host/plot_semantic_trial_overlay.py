#!/usr/bin/env python3
"""Regenerate paper Fig. 6 (semantic 10-trial overlay) deterministically from the benchmark log.

Source : benchmark_results/phase4_semantic/semantic_avoidance_phase4_10trials.json
Output : docs/images/evidence_v4/phase4_real_trial10_trajectory_overlay.png

Usage  : python3 scripts/host/plot_semantic_trial_overlay.py [--mode phase4_real] [--trial 10] [--out PATH]
All paths are resolved relative to the repository root (no machine-specific paths).
"""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "benchmark_results/phase4_semantic/semantic_avoidance_phase4_10trials.json"
DEFAULT_OUT = REPO / "docs/images/evidence_v4/phase4_real_trial10_trajectory_overlay.png"
ZONE_R = 0.55  # conservative isotropic isolation radius used in the paper caption [m]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="phase4_real")
    ap.add_argument("--trial", type=int, default=10)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    a = ap.parse_args()

    log = json.loads(LOG.read_text())
    t = next(x for x in log["trials"][a.mode] if int(x["trial"]) == a.trial)
    ob = list(zip(*t["outbound_path"]))
    rt = list(zip(*t["return_path"]))

    plt.rcParams.update({"font.size": 11, "svg.hashsalt": "fig6"})
    fig, ax = plt.subplots(figsize=(8.0, 4.88), dpi=200)
    for i, (x, y) in enumerate(t["low_obstacles"]):
        ax.add_patch(Circle((x, y), ZONE_R, fc="#f2a65a", ec="#b35c00", alpha=0.25, lw=1.2,
                            label="Low-obstacle zone (r=0.55 m)" if i == 0 else None))
        ax.plot(x, y, "s", color="#b35c00", ms=7, label="Low obstacle" if i == 0 else None)
    gx, gy = t["gas_zone"]
    ax.add_patch(Circle((gx, gy), ZONE_R, fc="#9b59b6", ec="#6c3483", alpha=0.22, lw=1.2,
                        label="Virtual gas zone (r=0.55 m)"))
    ax.plot(*ob, "--", color="#7f8c8d", lw=1.6, label="Outbound path")
    ax.plot(*rt, "-", color="#1f77b4", lw=2.2, label="Return path (Proposed)")
    ax.plot(ob[0][0], ob[1][0], "*", color="#27ae60", ms=14, label="Start / home")
    ax.plot(rt[0][-1], rt[1][-1], "o", color="#c0392b", ms=6, label="Return end")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title(f"{a.mode} (Real-ONNX, Sim speed profile) Trial #{a.trial} (seed {t['seed']})\nreturn {t['return_duration_s']:.1f} s, "
                 f"terminal err {t['terminal_error_cm']:.2f} cm, min low {t['min_low_obstacle_dist_m']:.3f} m, "
                 f"min gas {t['min_gas_zone_dist_m']:.3f} m, mq2_escape {t['cbf_mq2_escape_steps']}, "
                 f"max_dyn {t['max_confirmed_dyn_tracks']}", fontsize=9)
    ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.18), ncol=4)
    fig.tight_layout()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.out, bbox_inches="tight", metadata={"Software": None})
    plt.close(fig)
    print(f"wrote {a.out.relative_to(REPO) if a.out.is_relative_to(REPO) else a.out}")


if __name__ == "__main__":
    main()
