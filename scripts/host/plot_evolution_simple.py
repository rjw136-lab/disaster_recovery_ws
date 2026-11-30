#!/usr/bin/env python3
"""Render a clean 4-panel vertical-stack development-evolution plot.

Outputs docs/images/evolution_full_roadmap_simple.png using ONLY real measured
trajectories from benchmark_results/ JSON logs (no synthetic paths).
"""

import json
import os
import struct
import sys

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, Patch  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, "..", ".."))
if os.path.exists(os.path.join(HERE, "world_map_geometry.py")):
    sys.path.insert(0, HERE)
else:
    sys.path.insert(0, "/tmp/evo_plot")
from world_map_geometry import extract_world_footprint  # noqa: E402

WORLD_FILE = os.environ.get(
    "EVO_WORLD_FILE",
    os.path.join(
        WS, "src", "disaster_recovery", "worlds", "disaster_dynamic_crossfire_world.world"
    ),
)
OUT_PNG = os.environ.get(
    "EVO_OUT_PNG",
    os.path.join(WS, "docs", "images", "evolution_full_roadmap_simple.png"),
)
J_PHASE2B = os.environ.get(
    "EVO_J_PHASE2B",
    os.path.join(
        WS, "benchmark_results", "phase2b_strict_clean", "ab_dynamic_crossfire_alley_10trials.json"
    ),
)
J_PHASE3 = os.environ.get(
    "EVO_J_PHASE3",
    os.path.join(
        WS, "benchmark_results", "phase3_option2_clean", "ab_dynamic_crossfire_alley_10trials.json"
    ),
)
J_PHASE4 = os.environ.get(
    "EVO_J_PHASE4",
    os.path.join(
        WS, "benchmark_results", "opt1_fix_sim_crossfire", "ab_dynamic_crossfire_alley_10trials.json"
    ),
)

WALL_COLOR = "#2c3e50"
BG_COLOR = "#fafbfc"
# Dynamic crossfire gate sweep corridors (x_obs, y_min, y_max) from world spec
DYN_GATES = [(2.15, -0.58, 0.58), (5.05, -0.58, 0.58)]


def load_trial(json_path, strategy_key, trial_idx=4, require_success=False):
    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    trials = data[strategy_key]["trials"]
    if require_success:
        if not trials[trial_idx].get("success"):
            picks = [i for i, t in enumerate(trials) if t.get("success")]
            if not picks:
                raise RuntimeError(f"No successful trial in {json_path}/{strategy_key}")
            trial_idx = picks[0]
    t = trials[trial_idx]
    out_xy = np.asarray(t.get("outbound_path", []), dtype=float)
    ret_xy = np.asarray(t.get("return_path", []), dtype=float)
    return t, out_xy, ret_xy


def png_size(path):
    with open(path, "rb") as f:
        header = f.read(24)
    return struct.unpack(">II", header[16:24])


def main():
    fp = extract_world_footprint(WORLD_FILE)
    walls = [
        (lbl, poly)
        for (lbl, poly) in fp.polygons
        if lbl.startswith("dynamic_crossfire_walls")
    ]

    p1 = load_trial(J_PHASE2B, "baseline", trial_idx=4)
    p2 = load_trial(J_PHASE2B, "proposed", trial_idx=4)
    p3 = load_trial(J_PHASE3, "proposed", trial_idx=4)
    p4 = load_trial(J_PHASE4, "proposed", trial_idx=4, require_success=True)

    panels = [
        ("Stage 1: Baseline (Strict 0/10)", p1, "#d62728", "X"),
        ("Stage 2: Phase 2-B | 1-Ch RL + Layer-0 (Strict 0/10)", p2, "#e67e22", "X"),
        ("Stage 3: Phase 3 | 3-Ch Semantic RL (Strict 0/10)", p3, "#0096c7", "X"),
        ("Stage 4: Phase 4 | 4-Ch RL + CBF-QP + IMM + 2D Lane (Strict 8/10)", p4, "#2ca02c", "o"),
    ]

    fig, axes = plt.subplots(4, 1, figsize=(9.2, 11.4), sharex=True, sharey=True)
    fig.patch.set_facecolor("white")

    fig.suptitle(
        "Disaster Recovery Evolution: Baseline to Phase 4 (dynamic_crossfire_alley)",
        fontsize=13.5,
        fontweight="bold",
        y=0.985,
    )

    legend_handles = [
        Patch(facecolor=WALL_COLOR, edgecolor="none", label="Concrete Wall"),
        Patch(facecolor="#e74c3c", alpha=0.22, edgecolor="#c0392b", lw=0.8, label="Dynamic Sweep Zone"),
        Patch(facecolor="#5dade2", alpha=0.20, edgecolor="#2e86c1", lw=0.9, label="ArUco Zone (r=0.5m)"),
        Line2D([0], [0], marker="*", color="none", mfc="#e74c3c", mec="#922b21", ms=13, label="Base Camp (0,0)"),
        Line2D([0], [0], color="#95a5a6", lw=1.2, ls="--", label="Outbound"),
        Line2D([0], [0], color="#2c3e50", lw=2.1, ls="-", label="Return Path"),
        Line2D([0], [0], marker="X", color="none", mfc="#d62728", mec="#7b1113", ms=10, label="Collision / Fail"),
    ]
    fig.legend(
        handles=legend_handles,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.948),
        ncol=4,
        frameon=True,
        fancybox=True,
        framealpha=0.95,
        edgecolor="#dcdcdc",
        fontsize=8.8,
        columnspacing=1.2,
        handletextpad=0.5,
    )

    plt.subplots_adjust(top=0.865, bottom=0.06, left=0.09, right=0.97, hspace=0.38)

    for ax, (title, (trial, out_xy, ret_xy), line_color, end_marker) in zip(axes, panels):
        ax.set_facecolor(BG_COLOR)
        ax.grid(True, linestyle="--", alpha=0.32, color="#bdc3c7", zorder=0)

        # Dynamic obstacle sweep zones
        for gx, y0, y1 in DYN_GATES:
            ax.fill_between(
                [gx - 0.19, gx + 0.19], y0, y1,
                color="#e74c3c", alpha=0.16, edgecolor="#c0392b", lw=0.7, ls=":", zorder=1,
            )

        # Static walls
        for _, poly in walls:
            ax.fill(poly[:, 0], poly[:, 1], color=WALL_COLOR, zorder=2)

        # ArUco capture zone
        ax.add_patch(
            Circle(
                (0.0, 0.0), 0.5,
                facecolor="#5dade2", alpha=0.20,
                edgecolor="#2e86c1", lw=1.0, zorder=2,
            )
        )

        # Outbound path (subtle dashed)
        if len(out_xy) > 1:
            ax.plot(
                out_xy[:, 0], out_xy[:, 1],
                color="#95a5a6", lw=1.1, ls="--", alpha=0.75, zorder=3,
            )

        # Return path (bold solid)
        if len(ret_xy) > 1:
            ax.plot(
                ret_xy[:, 0], ret_xy[:, 1],
                color=line_color, lw=2.1, solid_capstyle="round", zorder=4,
            )
            ex, ey = ret_xy[-1]
            if end_marker == "X":
                ax.plot(
                    ex, ey, marker="X", ms=11,
                    mfc="#d62728", mec="#7b1113", mew=0.9, zorder=6,
                )
            else:
                ax.plot(
                    ex, ey, marker="o", ms=8,
                    mfc="#2ca02c", mec="#145a32", mew=1.0, zorder=6,
                )

        # Base Camp star
        ax.plot(
            [0.0], [0.0], marker="*", ms=15,
            mfc="#e74c3c", mec="#922b21", mew=0.8, ls="none", zorder=7,
        )

        ax.set_title(title, fontsize=10.5, fontweight="bold", pad=7, color="#1f2937")
        ax.set_ylabel("Lateral (Y) [m]", fontsize=9.2, color="#374151")
        ax.set_xlim(-1.9, 11.6)
        ax.set_ylim(-2.65, 2.65)
        ax.set_aspect("equal", adjustable="box")
        ax.tick_params(labelsize=8.8, colors="#374151")
        for spine in ax.spines.values():
            spine.set_edgecolor("#9ca3af")
            spine.set_linewidth(0.8)

    axes[-1].set_xlabel(
        "Longitudinal (X) [m] (Base Camp = 0.0m)",
        fontsize=10,
        fontweight="bold",
        color="#1f2937",
        labelpad=6,
    )

    os.makedirs(os.path.dirname(OUT_PNG), exist_ok=True)
    fig.savefig(OUT_PNG, dpi=220, bbox_inches="tight", pad_inches=0.18)
    plt.close(fig)

    w, h = png_size(OUT_PNG)
    print(f"Saved: {OUT_PNG} ({w} x {h} px @ dpi=220)")
    for i, (title, (trial, out_xy, ret_xy), _, _) in enumerate(panels, 1):
        print(
            f"Panel {i}: trial={trial['trial']} seed={trial['seed']} "
            f"out={len(out_xy)} ret={len(ret_xy)} pass={trial.get('success')} "
            f"err={trial.get('terminal_error_cm')}cm"
        )


if __name__ == "__main__":
    main()