#!/usr/bin/env python3
"""Generate the 15-Scenario 2D Structural Map & 3-Stage Clean Return Route Atlas."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import urllib.request
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.lines as mlines  # noqa: E402
import matplotlib.patches as mpatches  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402
import numpy as np  # noqa: E402

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from world_map_geometry import extract_world_footprint  # noqa: E402

WS_WORLDS = os.path.join(WS_ROOT, "src", "disaster_recovery", "worlds")
BM_ROOT = os.path.join(WS_ROOT, "benchmark_results")
MODEL_ROOTS = ""

# Required Gazebo models for the House and Maze maps. Keep local installations
# when available; otherwise cache the official SDF files inside the workspace.
MODEL_CACHE_ROOT = os.path.join(WS_ROOT, ".cache_atlas_models")
REFERENCE_MODEL_FILES = {
    "turtlebot3_house/model.sdf": (
        "https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3_simulations/main/"
        "turtlebot3_gazebo/models/turtlebot3_house/model.sdf"
    ),
    "turtlebot3_dqn_world/model.sdf": (
        "https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3_simulations/main/"
        "turtlebot3_gazebo/models/turtlebot3_dqn_world/model.sdf"
    ),
    "turtlebot3_dqn_world/inner_walls/model.sdf": (
        "https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3_simulations/main/"
        "turtlebot3_gazebo/models/turtlebot3_dqn_world/inner_walls/model.sdf"
    ),
    # The tunnel world defines tunnel_1 as a mesh collision, not primitive walls.
    # Its DAE is the actual interior shell used by disaster_tunnel_world.world.
    "tunnel_1/meshes/model.dae": (
        "https://raw.githubusercontent.com/Zhefan-Xu/drone_gazebo/"
        "ad138e698384b17277cff402d69b7a34001696e6/models/tunnel_1/meshes/model.dae"
    ),
}


def ensure_reference_model_cache(ws_root: str) -> str:
    """Resolve House/Maze SDFs and the Tunnel COLLADA mesh; never accept blank geometry."""
    roots: List[str] = []
    raw_roots = [
        os.environ.get("GAZEBO_MODEL_PATH", ""),
        os.environ.get("GAZEBO_MODELS_DIR", ""),
        os.path.expanduser("~/.gazebo/models"),
        os.path.join(os.path.dirname(ws_root), ".gazebo", "models"),
        "/opt/ros/humble/share/turtlebot3_gazebo/models",
        "/opt/ros/jazzy/share/turtlebot3_gazebo/models",
        "/usr/share/gazebo-11/models",
        os.path.join(ws_root, "models"),
        os.path.join(ws_root, "src", "disaster_recovery", "models"),
    ]
    for raw in raw_roots:
        for item in raw.split(os.pathsep):
            item = item.strip()
            if not item:
                continue
            root = os.path.abspath(os.path.expanduser(item))
            if os.path.isdir(root) and root not in roots:
                roots.append(root)

    os.makedirs(MODEL_CACHE_ROOT, exist_ok=True)
    for rel_path, url in REFERENCE_MODEL_FILES.items():
        target = os.path.join(MODEL_CACHE_ROOT, rel_path)
        os.makedirs(os.path.dirname(target), exist_ok=True)
        if os.path.isfile(target) and os.path.getsize(target) > 500:
            continue

        source = None
        for root in roots:
            candidate = os.path.join(root, rel_path)
            if os.path.isfile(candidate) and os.path.getsize(candidate) > 500:
                source = candidate
                break

        if source:
            shutil.copy2(source, target)
            print("[MODEL] Reused local SDF: " + source)
        else:
            print("[MODEL] Downloading missing Gazebo asset: " + rel_path)
            try:
                urllib.request.urlretrieve(url, target)
            except Exception as exc:
                raise RuntimeError(
                    "Cannot obtain " + rel_path
                    + ". Install the official turtlebot3_simulations Gazebo models "
                    "or allow HTTPS access."
                ) from exc
            if not os.path.isfile(target) or os.path.getsize(target) < 500:
                raise RuntimeError("Downloaded SDF is empty or invalid: " + target)

    # Cache first for deterministic House/Maze resolution; retain host model roots
    # for the other environments (vehicles, debris, and dynamic obstacles).
    return os.pathsep.join([MODEL_CACHE_ROOT] + roots)


# (scenario_key, title_label, trial_1idx, world_filename, roi)
PANELS: List[Tuple[str, str, int, str, Tuple[float, float, float, float]]] = [
    ("collapsed", "#1 Collapsed (Basic) (T#03)", 3, "disaster_collapsed_building.world", (-4.5, 12.5, -5.5, 13.5)),
    ("collapsed_heavy", "#2 Collapsed Heavy (T#02)", 2, "disaster_collapsed_building.world", (-4.5, 12.5, -5.5, 13.5)),
    ("tunnel", "#3 Tunnel (Basic) (T#05)", 5, "disaster_tunnel_world.world", (-5.5, 5.5, -4.2, 18.0)),
    ("house", "#4 House (Indoor) (T#04)", 4, "disaster_house_world.world", (-7.6, 7.6, -5.6, 5.4)),
    ("maze", "#5 Maze (Dynamic) (T#07)", 7, "disaster_maze_world.world", (-2.75, 2.75, -2.75, 2.75)),
    ("collapsed_hard", "#6 Collapsed HARD (T#01)", 1, "disaster_collapsed_building.world", (-4.5, 12.5, -5.5, 13.5)),
    (
        "collapsed_heavy_hard",
        "#7 Collapsed EXTREME (T#01)",
        1,
        "disaster_collapsed_building.world",
        (-4.5, 12.5, -5.5, 13.5),
    ),
    ("tunnel_hard", "#8 Tunnel HARD (T#01)", 1, "disaster_tunnel_world.world", (-5.5, 5.5, -4.2, 19.8)),
    ("house_hard", "#9 House HARD (T#08)", 8, "disaster_house_world.world", (-7.6, 7.6, -5.6, 5.4)),
    ("maze_hard", "#10 Maze HARD (T#01)", 1, "disaster_maze_world.world", (-2.75, 2.75, -2.75, 2.75)),
    ("u_pocket_trap", "#11 U-Pocket Trap (T#10)", 10, "disaster_u_pocket_world.world", (-1.3, 11.4, -3.5, 3.5)),
    (
        "slip_chicane",
        "#12 Slip Chicane (mu=0.32) (T#01)",
        1,
        "disaster_slip_chicane_world.world",
        (-1.7, 11.4, -2.6, 2.6),
    ),
    (
        "dynamic_gauntlet",
        "#13 Dynamic Gauntlet (T#01)",
        1,
        "disaster_dynamic_gauntlet_world.world",
        (-4.2, 4.2, -4.2, 4.2),
    ),
    (
        "dynamic_crossfire_alley",
        "#14 Dynamic Crossfire Alley (T#01)",
        1,
        "disaster_dynamic_crossfire_world.world",
        (-1.7, 11.4, -2.6, 2.6),
    ),
    (
        "smoke_lidar_corruption",
        "#15 Smoke LiDAR Hazard (T#01)",
        1,
        "disaster_smoke_hazard_world.world",
        (-1.7, 11.4, -2.6, 2.6),
    ),
]


def _stage_json_paths(sc: str, bm_root: str = BM_ROOT) -> Tuple[str, str]:
    """Return repository-local clean benchmark JSON paths for Phase 2-B and Phase 3."""
    p_p2b = os.path.join(bm_root, "phase2b_strict_clean", f"ab_{sc}_10trials.json")
    p_p3 = os.path.join(bm_root, "phase3_option2_clean", f"ab_{sc}_10trials.json")
    return p_p2b, p_p3


def _validate_baseline_parity(
    sc: str,
    p2b_baseline: List[dict],
    p3_baseline: List[dict],
) -> None:
    """Verify baseline trials match on seed and debris_positions between clean Phase 2-B and Phase 3."""
    p2b_by_trial = {int(r["trial"]): r for r in p2b_baseline if r.get("trial") is not None}
    p3_by_trial = {int(r["trial"]): r for r in p3_baseline if r.get("trial") is not None}
    if not p2b_by_trial or set(p2b_by_trial.keys()) != set(p3_by_trial.keys()):
        raise RuntimeError(
            f"{sc}: baseline trial IDs differ between phase2b_strict_clean and phase3_option2_clean: "
            f"{sorted(p2b_by_trial.keys())} vs {sorted(p3_by_trial.keys())}"
        )

    for tid in sorted(p2b_by_trial.keys()):
        r2b = p2b_by_trial[tid]
        r3 = p3_by_trial[tid]
        if r2b.get("seed") != r3.get("seed"):
            raise RuntimeError(
                f"{sc} Trial #{tid}: baseline seed mismatch between phase2b_strict_clean "
                f"({r2b.get('seed')}) and phase3_option2_clean ({r3.get('seed')})"
            )
        if r2b.get("debris_positions") != r3.get("debris_positions"):
            raise RuntimeError(
                f"{sc} Trial #{tid}: baseline debris_positions mismatch between "
                "phase2b_strict_clean and phase3_option2_clean"
            )


def _load_stage_trials(sc: str, bm_root: str = BM_ROOT) -> Dict[str, List[dict]]:
    """Load the 3 clean benchmark stage records (baseline, p2b, p3) from benchmark_results."""
    p_p2b, p_p3 = _stage_json_paths(sc, bm_root=bm_root)

    with open(p_p2b, "r", encoding="utf-8") as fh:
        j_p2b = json.load(fh)
    with open(p_p3, "r", encoding="utf-8") as fh:
        j_p3 = json.load(fh)

    bas_p2b = j_p2b["baseline"]["trials"]
    bas_p3 = j_p3["baseline"]["trials"]
    _validate_baseline_parity(sc, bas_p2b, bas_p3)

    return {
        "bas": bas_p2b,
        "p2b": j_p2b["proposed"]["trials"],
        "p3": j_p3["proposed"]["trials"],
    }


def _select_trial(records: List[dict], trial_num: int, scenario: str, stage: str) -> dict:
    """Select by stored trial ID, never by an assumed JSON array position."""
    matches = [r for r in records if int(r.get("trial", -1)) == int(trial_num)]
    if len(matches) != 1:
        found = [r.get("trial") for r in records]
        raise RuntimeError(
            f"{scenario}/{stage}: expected exactly one Trial #{trial_num}, "
            f"found {len(matches)}; available trial IDs={found}"
        )
    return matches[0]


def _validate_stage_identity(scenario: str, trial_num: int, records: Dict[str, dict]) -> None:
    """Reject cross-run overlays when the three phases do not share the same trial seed."""
    trials = {stage: rec.get("trial") for stage, rec in records.items()}
    if any(value is None or int(value) != int(trial_num) for value in trials.values()):
        raise RuntimeError(
            f"{scenario}: trial identity mismatch for requested Trial #{trial_num}: {trials}"
        )

    seeds = {stage: rec.get("seed") for stage, rec in records.items()}
    known_seeds = {value for value in seeds.values() if value is not None}
    if len(known_seeds) > 1:
        raise RuntimeError(
            f"{scenario} Trial #{trial_num}: phase JSONs use different seeds {seeds}. "
            "These trajectories must not be overlaid as one A/B comparison. "
            "Regenerate/copy all phases from the same fixed-spec run."
        )
    if scenario == "dynamic_gauntlet" and len(known_seeds) != 1:
        raise RuntimeError(
            f"{scenario} Trial #{trial_num}: seed metadata is missing; "
            "cannot verify the clockwise-entry / west-shortcut comparison."
        )

    print(
        f"[TRIAL] {scenario} #{trial_num:02d}: "
        + ", ".join(f"{stage}={seeds.get(stage, 'no-seed')}" for stage in records)
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate the 15-Scenario 2D Structural Map & 3-Stage Clean Return Route Atlas."
    )
    parser.add_argument(
        "--out",
        default=os.path.join(WS_ROOT, "docs", "images", "scenario_routes_15_atlas.png"),
        help="Output PNG path.",
    )
    args = parser.parse_args(argv)

    global MODEL_ROOTS
    MODEL_ROOTS = ensure_reference_model_cache(WS_ROOT)
    print(f"[MODEL] Gazebo model lookup roots: {MODEL_ROOTS}")
    fig, axes = plt.subplots(3, 5, figsize=(26, 15.5), facecolor="#f8fafc")

    for ax, (sc, title_base, t_idx, w_file, roi) in zip(axes.flat, PANELS):
        ax.set_facecolor("#ffffff")
        stages = _load_stage_trials(sc)
        selected = {
            "baseline": _select_trial(stages["bas"], t_idx, sc, "baseline"),
            "phase2b": _select_trial(stages["p2b"], t_idx, sc, "phase2b"),
            "phase3": _select_trial(stages["p3"], t_idx, sc, "phase3"),
        }
        _validate_stage_identity(sc, t_idx, selected)
        r_bas = selected["baseline"]
        r_p2b = selected["phase2b"]
        r_p3 = selected["phase3"]

        gauntlet_trials: Dict[int, Dict[str, dict]] = {}
        if sc == "dynamic_gauntlet":
            for trial_num in (1, 2):
                records = {
                    "baseline": _select_trial(stages["bas"], trial_num, sc, "baseline"),
                    "phase2b": _select_trial(stages["p2b"], trial_num, sc, "phase2b"),
                    "phase3": _select_trial(stages["p3"], trial_num, sc, "phase3"),
                }
                _validate_stage_identity(sc, trial_num, records)
                gauntlet_trials[trial_num] = records

        if sc == "dynamic_gauntlet":
            for stage_name, rec in selected.items():
                out = np.asarray(rec.get("outbound_path", []), dtype=float)
                ret = np.asarray(rec.get("return_path", []), dtype=float)
                turnoff = rec.get("turnoff_pose")
                print(
                    f"[GAUNTLET TRACE] {stage_name}: "
                    f"out={len(out)} pts {out[0].tolist() if len(out) else None}"
                    f" -> {out[-1].tolist() if len(out) else None}; "
                    f"return={len(ret)} pts {ret[0].tolist() if len(ret) else None}"
                    f" -> {ret[-1].tolist() if len(ret) else None}; "
                    f"turnoff={turnoff}; "
                    f"duration={rec.get('return_duration_s')}s; "
                    f"success={rec.get('success')}"
                )

        # 1. Gazebo collision geometry at LiDAR height (0.17m).
        # Explicit model roots prevent House/Maze partitions from silently disappearing.
        fp = extract_world_footprint(
            os.path.join(WS_WORLDS, w_file),
            models_root=MODEL_ROOTS,
            z_slice=0.17,
        )
        wall_count = len(fp.polygons)
        if sc in {"house", "house_hard"} and wall_count < 24:
            raise RuntimeError(
                f"{sc}: only {wall_count} wall polygons found; expected the "
                "TurtleBot3 House partitions. Check .cache_atlas_models/turtlebot3_house/model.sdf."
            )
        if sc in {"maze", "maze_hard"} and wall_count < 11:
            raise RuntimeError(
                f"{sc}: only {wall_count} wall polygons found; expected 4 perimeter "
                "walls + 7 inner partitions. Check turtlebot3_dqn_world/inner_walls/model.sdf."
            )
        segment_count = len(fp.segments)
        if sc in {"tunnel", "tunnel_hard"} and segment_count < 30:
            raise RuntimeError(
                f"{sc}: only {segment_count} tunnel mesh slice segments found. "
                "The tunnel_1 COLLADA collision mesh was not resolved or sliced at z=0.17 m. "
                "Check .cache_atlas_models/tunnel_1/meshes/model.dae."
            )
        if sc in {"house", "house_hard", "maze", "maze_hard"}:
            print(f"[GEOMETRY] {sc}: {wall_count} collision polygons loaded at z=0.17 m")
        if sc in {"tunnel", "tunnel_hard"}:
            print(f"[GEOMETRY] {sc}: {segment_count} tunnel mesh slice segments loaded at z=0.17 m")

        if fp.polygons:
            polys = [p for _, p in fp.polygons if len(p) >= 3]
            pc = PolyCollection(
                polys,
                facecolor="#cbd5e1",
                edgecolor="#334155",
                linewidths=0.95,
                alpha=0.92,
                antialiased=True,
                zorder=1,
            )
            ax.add_collection(pc)
        if fp.segments:
            segs = [s for _, s in fp.segments]
            if sc in {"tunnel", "tunnel_hard"}:
                # Darker, slightly heavier mesh cross-section makes the tunnel
                # interior shell legible at the atlas panel's print scale.
                lc = LineCollection(
                    segs, colors="#334155", linewidths=1.05,
                    alpha=0.92, antialiased=True, zorder=1
                )
            else:
                lc = LineCollection(segs, colors="#475569", linewidths=0.75, alpha=0.80, zorder=1)
            ax.add_collection(lc)
        if sc == "dynamic_crossfire_alley":
            # Active return-phase sweep trajectories across Gate 1 & Gate 2
            amp = 0.36 / 0.95
            for cx, cy0, col in ((2.15, 0.00, "#dc2626"), (5.05, 0.725, "#ea580c")):
                ax.plot([cx, cx], [cy0 - amp, cy0 + amp], color=col, ls="--", lw=2.0, alpha=0.85, zorder=2)
                ax.add_patch(
                    mpatches.Circle(
                        (cx, cy0), 0.21, facecolor="#fca5a5",
                        edgecolor=col, ls="--", lw=1.2, alpha=0.75, zorder=2,
                    )
                )
        else:
            for _, dx, dy, dr in fp.dynamic_markers:
                ax.add_patch(
                    mpatches.Circle(
                        (dx, dy), max(dr, 0.16), facecolor="#fca5a5",
                        edgecolor="#b91c1c", ls="--", lw=1.0, alpha=0.7, zorder=2,
                    )
                )

        if sc == "dynamic_gauntlet":
            stage_colors = {
                "baseline": "#dc2626",
                "phase2b": "#0891b2",
                "phase3": "#16a34a",
            }
            trial_styles = {
                1: {"outbound": ":", "return": "-", "debris": "o", "turnoff": "X"},
                2: {"outbound": "-.", "return": "--", "debris": "s", "turnoff": "D"},
            }

            for trial_num, records in gauntlet_trials.items():
                style = trial_styles[trial_num]

                for deb in records["phase2b"].get("debris_positions", []):
                    ax.scatter(
                        [deb[0]], [deb[1]], marker=style["debris"], s=42,
                        facecolor="#a855f7" if trial_num == 1 else "#e879f9",
                        edgecolor="#581c87", linewidth=0.8, alpha=0.78, zorder=3,
                    )

                for stage_name, rec in records.items():
                    color = stage_colors[stage_name]
                    out_pts = np.asarray(rec.get("outbound_path", []), dtype=float)
                    ret_pts = np.asarray(rec.get("return_path", []), dtype=float)

                    if out_pts.ndim == 2 and len(out_pts) >= 2 and out_pts.shape[1] >= 2:
                        ax.plot(
                            out_pts[:, 0], out_pts[:, 1], color=color,
                            ls=style["outbound"], lw=1.05, alpha=0.48, zorder=4,
                        )
                    else:
                        print(f"[WARN] T{trial_num} {stage_name}: invalid outbound_path")

                    if ret_pts.ndim == 2 and len(ret_pts) >= 2 and ret_pts.shape[1] >= 2:
                        ax.plot(
                            ret_pts[:, 0], ret_pts[:, 1], color=color,
                            ls=style["return"], lw=1.55, alpha=0.88, zorder=6,
                        )
                    else:
                        print(f"[WARN] T{trial_num} {stage_name}: invalid return_path")

                    tp = rec.get("turnoff_pose")
                    if tp is not None and len(tp) >= 2:
                        ax.scatter(
                            [tp[0]], [tp[1]], marker=style["turnoff"], s=34,
                            color=color, edgecolor="#0f172a", linewidth=0.45, zorder=9,
                        )
                    else:
                        print(f"[WARN] T{trial_num} {stage_name}: missing turnoff_pose")

            base = gauntlet_trials[1]["baseline"].get("outbound_path", [])
            if len(base):
                ax.scatter(
                    [base[0][0]], [base[0][1]], marker="*", s=160,
                    color="#2563eb", edgecolor="#0f172a", lw=0.7, zorder=10,
                )
        else:
            for deb in r_p2b.get("debris_positions", []):
                ax.add_patch(mpatches.Circle(
                    (deb[0], deb[1]), 0.22, facecolor="#a855f7",
                    edgecolor="#581c87", lw=0.8, alpha=0.72, zorder=3
                ))

            out_pts = np.array(r_p2b.get("outbound_path", []), dtype=float)
            if len(out_pts) >= 2:
                ax.plot(
                    out_pts[:, 0], out_pts[:, 1], color="#64748b",
                    ls="--", lw=1.25, alpha=0.85, zorder=4
                )

            for rec, col, ls, lw, zo in (
                (r_bas, "#dc2626", ":", 1.30, 5),
                (r_p2b, "#0891b2", "-", 1.90, 8),
                (r_p3, "#16a34a", "-", 2.35, 9),
            ):
                r_pts = np.array(rec.get("return_path", []), dtype=float)
                if len(r_pts) >= 2:
                    ax.plot(
                        r_pts[:, 0], r_pts[:, 1], color=col,
                        ls=ls, lw=lw, alpha=0.92, zorder=zo
                    )

            if len(out_pts) >= 1:
                ax.scatter(
                    [out_pts[0, 0]], [out_pts[0, 1]], marker="*", s=160,
                    color="#2563eb", edgecolor="#0f172a", lw=0.7, zorder=10
                )
            tp = r_p2b.get("turnoff_pose")
            if tp:
                ax.scatter(
                    [tp[0]], [tp[1]], marker="X", s=85, color="#f59e0b",
                    edgecolor="#78350f", lw=0.8, zorder=10
                )

        if sc == "dynamic_gauntlet":
            status_lines = []
            for trial_num, records in gauntlet_trials.items():
                status = " | ".join(
                    f"{label}:{'O' if records[key]['success'] else 'X'}"
                    for label, key in (
                        ("BAS", "baseline"),
                        ("P2B", "phase2b"),
                        ("P3", "phase3"),
                    )
                )
                status_lines.append(f"T{trial_num} [{status}]")
            tag_s = "\n".join(status_lines)
            panel_title = "#13 Dynamic Gauntlet (Trial 1 + 2)"
        else:
            if sc in {"house", "house_hard", "maze", "maze_hard"}:
                geometry_tag = f"WALLS:{wall_count} | "
            elif sc in {"tunnel", "tunnel_hard"}:
                geometry_tag = f"MESH SEG:{segment_count} | "
            else:
                geometry_tag = ""
            tag_s = (
                f"[{geometry_tag}BAS:{'O' if r_bas['success'] else 'X'} | "
                f"P2B:{'O' if r_p2b['success'] else 'X'} | "
                f"P3:{'O' if r_p3['success'] else 'X'}]"
            )
            panel_title = title_base

        ax.set_title(f"{panel_title}\n{tag_s}", fontsize=9.8, fontweight="bold", pad=6, color="#0f172a")
        ax.set_xlim(roi[0], roi[1])
        ax.set_ylim(roi[2], roi[3])
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, ls=":", alpha=0.45, color="#94a3b8")
        ax.tick_params(labelsize=7.5)

    handles = [
        mlines.Line2D(
            [], [], color="#cbd5e1", marker="s", markersize=8,
            markeredgecolor="#475569", ls="None", label="Gazebo Walls / Obstacles",
        ),
        mlines.Line2D(
            [], [], color="#2563eb", marker="*", markersize=11,
            markeredgecolor="#0f172a", ls="None", label="Base Camp",
        ),
        mlines.Line2D([], [], color="#dc2626", ls=":", lw=1.6, label="Baseline"),
        mlines.Line2D([], [], color="#0891b2", ls="-", lw=2.0, label="Phase 2-B"),
        mlines.Line2D([], [], color="#16a34a", ls="-", lw=2.5, label="Phase 3"),
        mlines.Line2D([], [], color="#64748b", ls=":", lw=1.5, label="T1 Outbound"),
        mlines.Line2D([], [], color="#64748b", ls="-", lw=1.5, label="T1 Return"),
        mlines.Line2D([], [], color="#64748b", ls="-.", lw=1.5, label="T2 Outbound"),
        mlines.Line2D([], [], color="#64748b", ls="--", lw=1.5, label="T2 Return"),
        mlines.Line2D(
            [], [], color="#a855f7", marker="o", markersize=7,
            markeredgecolor="#581c87", ls="None", label="T1 Debris",
        ),
        mlines.Line2D(
            [], [], color="#e879f9", marker="s", markersize=7,
            markeredgecolor="#581c87", ls="None", label="T2 Debris",
        ),
        mlines.Line2D([], [], color="#64748b", marker="X", markersize=7, ls="None", label="T1 Turnoff"),
        mlines.Line2D([], [], color="#64748b", marker="D", markersize=7, ls="None", label="T2 Turnoff"),
        mlines.Line2D(
            [], [], color="#fca5a5", marker="o", markersize=8,
            markeredgecolor="#dc2626", ls="--", lw=1.4, label="Dynamic Moving Obstacle",
        ),
    ]
    fig.legend(
        handles=handles,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.962),
        ncol=7,
        fontsize=8.0,
        frameon=True,
        facecolor="#ffffff",
        edgecolor="#cbd5e1",
    )
    fig.suptitle(
        "15 Disaster Scenarios: 2D Architectural Walls, Outbound Routes, Debris & 3-Stage Clean Return Trajectories",
        fontsize=14.5,
        fontweight="bold",
        y=0.988,
        color="#0f172a",
    )
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.90))
    out_png = args.out
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    print(f"[SAVED] {out_png} ({os.path.getsize(out_png)} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
