#!/usr/bin/env python3
"""Contract of the S2 numeric hot-path modules (#52).

Refactor stage S2 restructures cbf_safety_shield, dynamic_tracker and local_grid_planner without changing what they
do. recovery_controller, the other package modules, the tests and scripts/host import or call the names below, so
each one has to stay importable under the same name, as the same kind of object, with the same parameters, and the
three modules keep their one-way dependencies on the rest of the package.
"""
import ast
import inspect
import sys
from pathlib import Path
from typing import Any, Dict, List, Set

import disaster_recovery.cbf_safety_shield as cbf
import disaster_recovery.dynamic_tracker as dt
import disaster_recovery.local_grid_planner as lgp

PKG_DIR = Path(cbf.__file__).resolve().parent

CONTRACT: Dict[Any, Dict[str, Any]] = {
    cbf: {
        "classes": ["DiscreteSoftCBFShield"],
        "constants": ["DEFAULT_LIDAR_OFFSET_X", "DEFAULT_L_F", "DEFAULT_L_R", "DEFAULT_R_CIRCLE",
                      "DEFAULT_R_SAFE_STATIC", "DEFAULT_W_W"],
        "functions": ["_wrap_angle", "compute_alpha", "compute_kkt_residual", "solve_soft_cbf_qp_pdas",
                      "transform_scan_to_base_footprint", "voxel_downsample_nearest_2circle", "max_eigenvalue_2x2"],
        "methods": {"DiscreteSoftCBFShield": ["_apply_near_ray_latch", "_select_safe_lifo_waypoint"]},
    },
    dt: {
        "classes": ["DynamicObstacleTracker", "TrackedObstacle"],
        "constants": ["CH3_MAX_R_INFL", "PATCH_SIZE", "PATCH_SPAN_M"],
        "functions": ["correct_cluster_center_and_radius", "damped_cv_matrices", "propagate_state_cov",
                      "predict_track_trajectory", "max_eigenvalue_2x2"],
        "methods": {"DynamicObstacleTracker": ["_kf_step_and_associate", "_recenter_grid",
                                               "_update_background_grids"]},
    },
    lgp: {
        "classes": ["ProposedRecoveryPlanner", "RollingLocalGrid"],
        "constants": [],
        "functions": ["_normalize_angle", "astar_2d"],
        "methods": {"ProposedRecoveryPlanner": ["_extract_safe_subgoal", "_plan_topological_astar"],
                    "RollingLocalGrid": ["_recenter"]},
    },
}
MODULES: Dict[str, Any] = {mod.__name__.rsplit(".", 1)[-1]: mod for mod in CONTRACT}


def test_s2_modules_keep_their_import_contract() -> None:
    # The two max_eigenvalue_2x2 helpers stay separate functions: unifying them is a decision of its own.
    assert cbf.max_eigenvalue_2x2 is not dt.max_eigenvalue_2x2
    problems: List[str] = []
    for short, mod in MODULES.items():
        spec = CONTRACT[mod]
        for name in spec["classes"]:
            if not inspect.isclass(getattr(mod, name, None)):
                problems.append(f"{short}.{name} is gone or no longer a class")
        for name in spec["constants"]:
            if not isinstance(getattr(mod, name, None), (int, float)):
                problems.append(f"{short}.{name} is gone or no longer an int or float")
        for name in spec["functions"]:
            if not inspect.isfunction(getattr(mod, name, None)):
                problems.append(f"{short}.{name} is gone or no longer a function")
        for cls_name, methods in spec["methods"].items():
            cls = getattr(mod, cls_name, None)
            for name in methods:
                if not inspect.isfunction(getattr(cls, name, None)):
                    problems.append(f"{short}.{cls_name}.{name} is gone or no longer a plain method")
    assert not problems, "\n".join(problems)


# Package modules each file may import. recovery_math is local_grid_planner's dependency, so it is held to the same
# rule: an import cycle back into the S2 modules would start there.
ALLOWED_PACKAGE_IMPORTS: Dict[str, Set[str]] = {
    "cbf_safety_shield.py": set(),
    "dynamic_tracker.py": {"disaster_recovery.recovery_math"},
    "local_grid_planner.py": {"disaster_recovery.dynamic_tracker", "disaster_recovery.recovery_math"},
    "recovery_math.py": set(),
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
                # from disaster_recovery import x (or from . import x): each x is a module of the package.
                names.update("disaster_recovery." + alias.name for alias in node.names)
            else:
                names.add(base)
    return names


def test_s2_package_dependencies_stay_one_way() -> None:
    allowed_roots = set(sys.stdlib_module_names) | {"numpy", "disaster_recovery"}
    problems: List[str] = []
    for file_name, allowed in ALLOWED_PACKAGE_IMPORTS.items():
        names = _imported_modules(PKG_DIR / file_name)
        foreign = sorted(name for name in names if name.split(".")[0] not in allowed_roots)
        if foreign:
            problems.append(f"{file_name} imports beyond the standard library and numpy: {foreign}")
        package = sorted(name for name in names if name.split(".")[0] == "disaster_recovery" and name not in allowed)
        if package:
            problems.append(f"{file_name} imports package modules beyond {sorted(allowed)}: {package}")
    assert not problems, "\n".join(problems)


def _plain_signature(obj: Any) -> str:
    sig = inspect.signature(obj)
    params = [p.replace(annotation=inspect.Parameter.empty) for p in sig.parameters.values()]
    return str(sig.replace(parameters=params, return_annotation=inspect.Signature.empty))


# The 53 callables that recovery_controller, the package, the tests and scripts/host call, plus those the S2 design
# names, as _plain_signature printed them for the S2 modules of 9546ad9 (Python 3.10). Keys are "module.Class.attr"
# or "module.func"; TrackedObstacle is the dataclass itself.
SIGNATURES: Dict[str, str] = {
    "cbf_safety_shield.DiscreteSoftCBFShield.__init__": (
        "(self, l_f=0.02, l_r=0.06, r_circle=0.098, static_point_radius=0.015, static_margin=0.02, "
        "dynamic_margin_base=0.04, dynamic_cov_sigma_mult=1.2, semantic_margin=0.05, lidar_offset_x=-0.032, "
        "lidar_offset_y=0.0, v_min=-0.1, v_max=0.2, w_max=0.65, gamma_dynamic=3.0, gamma_static=6.0, gamma_gas=8.0, "
        "p_delta_dynamic=5000.0, p_delta_static=2000.0, p_delta_gas=400.0, front_circle_priority=2.0, w_v=1.0, "
        "w_w=0.05, slip_margin_mps=0.005, a_o_max_dynamic=0.4, dynamic_max_speed_mps=1.0, dynamic_graze_buffer_m=0.06, "
        "lidar_voxel_m=0.1, lidar_max_points=16, lidar_min_range_m=0.12, lidar_max_range_m=1.2, "
        "enable_mq2_lifo_escape=True, dt_default=0.1, max_pdas_iters=25, kkt_tol=1e-09, chatter_deadband_mps=0.01, "
        "rate_penalty_v=0.25, rate_penalty_w=0.01, rate_penalty_w_static=0.3, singularity_rate_v=1.5, "
        "singularity_rate_w=1.5, tangential_steer_gain=0.55, reverse_hysteresis_ticks=1, rear_reverse_block_m=0.165)"
    ),
    "cbf_safety_shield.DiscreteSoftCBFShield.reset": "(self)",
    "cbf_safety_shield.DiscreteSoftCBFShield.filter": (
        "(self, v_nom, w_nom, rx=0.0, ry=0.0, rth=0.0, dt=None, scan_ranges=None, angle_min=0.0, angle_increment=None, "
        "scan_pts_sensor=None, scan_pose=None, dynamic_obstacles=None, ch1_obstacles=None, ch2_hazards=None, "
        "lifo_waypoints=None, safe_escape_wp=None, update_stats=True, prefer_no_reverse=False, "
        "suppress_tangential_steer=False, now_sec=None, rays=None)"
    ),
    "cbf_safety_shield.DiscreteSoftCBFShield.build_constraints": (
        "(self, rx=0.0, ry=0.0, rth=0.0, dt=None, scan_ranges=None, angle_min=0.0, angle_increment=None, "
        "scan_pts_sensor=None, scan_pose=None, dynamic_obstacles=None, ch1_obstacles=None, ch2_hazards=None, "
        "lifo_waypoints=None, safe_escape_wp=None, use_near_latch=False, rays=None)"
    ),
    "cbf_safety_shield.DiscreteSoftCBFShield.enforce_post_deadzone_safety": "(self, v_dz, w_dz, v_cbf, w_cbf)",
    "cbf_safety_shield.DiscreteSoftCBFShield.get_stats": "(self)",
    "cbf_safety_shield.DiscreteSoftCBFShield._apply_near_ray_latch": (
        "(self, ranges, rx=0.0, ry=0.0, rth=0.0, cos_lut=None, sin_lut=None)"
    ),
    "cbf_safety_shield.DiscreteSoftCBFShield._select_safe_lifo_waypoint": (
        "(self, rx, ry, rth, violated_ch2_world, lifo_waypoints, safe_escape_wp)"
    ),
    "cbf_safety_shield._wrap_angle": "(angle)",
    "cbf_safety_shield.compute_alpha": "(gamma, dt)",
    "cbf_safety_shield.compute_kkt_residual": "(u, u_nom, A, b, p_delta, w_v, w_w, u_lo, u_hi)",
    "cbf_safety_shield.solve_soft_cbf_qp_pdas": (
        "(u_nom, A, b, p_delta, w_v, w_w, u_lo, u_hi, max_iters=25, kkt_tol=1e-09)"
    ),
    "cbf_safety_shield.transform_scan_to_base_footprint": (
        "(scan_ranges=None, angle_min=0.0, angle_increment=None, scan_pts_sensor=None, lidar_offset_x=-0.032, "
        "lidar_offset_y=0.0, min_range=0.12, max_range=1.2, cos_lut=None, sin_lut=None, origins=None)"
    ),
    "cbf_safety_shield.voxel_downsample_nearest_2circle": (
        "(pts_body, l_f=0.02, l_r=0.06, voxel_size=0.1, max_points=16, max_dist_m=1.2)"
    ),
    "cbf_safety_shield.max_eigenvalue_2x2": "(cov_2x2)",
    "dynamic_tracker.TrackedObstacle": (
        "(track_id, x, y, vx, vy, radius, P_4x4, last_update_stamp, age, hits, is_confirmed, consecutive_hits=1, "
        "missed_ticks=0, q_acc_scale=1.0, vel_history=(), birth_x=0.0, birth_y=0.0, max_speed_seen=0.0, "
        "max_disp_seen=0.0, pos_history=(), imm_valid=False, imm_u_hat=(1.0, 0.0), imm_p_c=(0.0, 0.0), imm_amp=0.0, "
        "imm_omega=0.0, imm_phi=0.0, imm_t_ref=0.0, imm_mu_cv=1.0, imm_mu_harm=0.0, imm_sigma_h0=0.03, "
        "imm_sigma_omega=0.25, imm_harm_rmse=0.0, imm_cv_rmse=0.0)"
    ),
    "dynamic_tracker.DynamicObstacleTracker.__init__": (
        "(self, grid_size_m=6.0, grid_res_m=0.04, static_occ_decay=0.992, static_occ_thresh=0.75, "
        "observed_free_decay=0.985, observed_free_thresh=0.5, omega_rot_guard_rad_s=0.45, dynamic_mask_margin_m=0.08, "
        "cluster_dist_thresh_m=0.18, cluster_max_ray_gap=2, min_cluster_points=3, min_chord_m=0.08, max_chord_m=0.7, "
        "min_radius_m=0.05, max_radius_m=0.45, kappa_arc=0.65, beta_damping=0.35, q_acc_base=0.3, "
        "q_acc_adapt_mult=3.0, meas_noise_std_m=0.03, init_vel_std_mps=0.6, gating_dist_m=0.45, confirm_min_hits=5, "
        "confirm_min_speed_mps=0.12, confirm_min_diameter_m=0.2, confirm_max_diameter_m=0.55, "
        "max_confirm_spike_ratio=0.03, imm_history_window_sec=6.0, imm_min_samples=10, imm_min_span_sec=1.8, "
        "max_coast_ticks=2, lidar_min_range_m=0.12, lidar_max_range_m=3.5, lidar_offset_x_m=0.0, "
        "confirm_min_disp_m=0.08, ch3_horizons=(0.5, 1.0, 1.5), ch3_weights=(1.0, 0.75, 0.5), ch3_eps=0.001, "
        "enable_spatiotemporal_dynamic_control=True)"
    ),
    "dynamic_tracker.DynamicObstacleTracker.reset": "(self)",
    "dynamic_tracker.DynamicObstacleTracker.update": (
        "(self, rx, ry, rth, raw_ranges, scan_stamp_sec, now_sec=None, omega=0.0, angle_min=0.0, angle_increment=None, "
        "external_observed_free=None, ext_origin_ix=0, ext_origin_iy=0, ext_res=0.04, freeze_velocity=False, "
        "spike_ratio=0.0, scan_corrupted=False, rays=None, beam_s=0.0)"
    ),
    "dynamic_tracker.DynamicObstacleTracker.sync_icp_correction": "(self, old_corr, new_corr)",
    "dynamic_tracker.DynamicObstacleTracker.predict_future": "(self, track, tau)",
    "dynamic_tracker.DynamicObstacleTracker.predict_trajectory": "(self, track, taus)",
    "dynamic_tracker.DynamicObstacleTracker.project_ch3": (
        "(self, rx, ry, rth, now_sec=None, horizons=None, weights=None)"
    ),
    "dynamic_tracker.DynamicObstacleTracker.get_extrapolated_tracks": "(self, now_sec=None, confirmed_only=True)",
    "dynamic_tracker.DynamicObstacleTracker.get_predicted_risk_circles": (
        "(self, now_sec=None, horizons=None, weights=None)"
    ),
    "dynamic_tracker.DynamicObstacleTracker._kf_step_and_associate": (
        "(self, detections, dt, stamp_sec, freeze_velocity=False, allow_confirm=True, rot_guard_active=False, "
        "ages=None)"
    ),
    "dynamic_tracker.DynamicObstacleTracker._recenter_grid": "(self, rx, ry)",
    "dynamic_tracker.DynamicObstacleTracker._update_background_grids": (
        "(self, rx, ry, rth, ranges, cos_lut, sin_lut, r_valid, wx_valid, wy_valid, ix_valid, iy_valid, "
        "pre_obs_free_valid, rot_guard_active=False, offsets=None)"
    ),
    "dynamic_tracker._build_ego_grid_xy": "()",
    "dynamic_tracker.correct_cluster_center_and_radius": (
        "(pts, robot_xy, min_radius_m=0.05, max_radius_m=0.45, kappa_arc=0.65, min_spread_ratio=0.012, "
        "max_fit_rmse_m=0.06)"
    ),
    "dynamic_tracker.damped_cv_matrices": "(dt, beta=0.35, q_acc=0.3)",
    "dynamic_tracker.propagate_state_cov": "(state, cov_4x4, tau, beta=0.35, q_acc=0.3)",
    "dynamic_tracker.predict_track_trajectory": "(track, taus, beta=0.35, q_acc_base=0.3, enable_harmonic=True)",
    "dynamic_tracker.max_eigenvalue_2x2": "(cov_2x2)",
    "local_grid_planner.RollingLocalGrid.__init__": (
        "(self, size_m=8.0, resolution_m=0.1, inflation_radius_m=0.16, soft_radius_m=0.28, phase2b_mode=False, "
        "enable_spatiotemporal_dynamic_control=True)"
    ),
    "local_grid_planner.RollingLocalGrid.reset": "(self)",
    "local_grid_planner.RollingLocalGrid.sync_icp_correction": "(self, old_corr, new_corr)",
    "local_grid_planner.RollingLocalGrid.update_scan": (
        "(self, rx, ry, rth, scan_pts_robot, raw_ranges=None, ray_angles=None, lidar=(0.0, 0.0))"
    ),
    "local_grid_planner.RollingLocalGrid.build_cost_maps": (
        "(self, rx, ry, extra_world_pts=None, tight=False, semantic_obstacles=None, semantic_hazards=None, "
        "dynamic_obstacles=None, reuse_soft_cost=None, path_dir=None, waypoint_list=None)"
    ),
    "local_grid_planner.RollingLocalGrid.world_to_grid": "(self, wx, wy)",
    "local_grid_planner.RollingLocalGrid.grid_to_world": "(self, ix, iy)",
    "local_grid_planner.RollingLocalGrid.in_bounds": "(self, ix, iy, margin=0)",
    "local_grid_planner.RollingLocalGrid._recenter": "(self, rx, ry)",
    "local_grid_planner.ProposedRecoveryPlanner.__init__": (
        "(self, size_m=6.0, resolution_m=0.04, inflation_radius_m=0.085, lookahead_m=0.5, shortcut_rejoin_dist_m=3.2, "
        "unstuck_window_sec=2.8, unstuck_min_disp_m=0.06, phase2b_mode=False, "
        "enable_spatiotemporal_dynamic_control=True)"
    ),
    "local_grid_planner.ProposedRecoveryPlanner.reset": "(self)",
    "local_grid_planner.ProposedRecoveryPlanner.sync_icp_correction": "(self, old_corr, new_corr)",
    "local_grid_planner.ProposedRecoveryPlanner.observe": "(self, rx, ry, rth, scan_pts, lidar=(0.0, 0.0))",
    "local_grid_planner.ProposedRecoveryPlanner.step": (
        "(self, rx, ry, rth, waypoint_stack, start_pose, scan_pts, v_max, w_max, now_sec, wp_reach_radius, "
        "docking_dist_th, raw_ranges=None, semantic_obstacles=None, semantic_hazards=None, dynamic_obstacles=None, "
        "cbf_intervened=False, cbf_max_slack=0.0, cbf_singularity=0.0, applied_v=None, applied_w=None, map_scan=None)"
    ),
    "local_grid_planner.ProposedRecoveryPlanner.get_last_path_world": "(self)",
    "local_grid_planner.ProposedRecoveryPlanner._plan_topological_astar": (
        "(self, rx, ry, waypoint_list, hard_blocked, soft_cost, allow_shortcuts=True, deadline=None, "
        "fallback_budget_sec=0.004)"
    ),
    "local_grid_planner.ProposedRecoveryPlanner._extract_safe_subgoal": "(self, path_ij, hard_blocked, soft_cost)",
    "local_grid_planner.astar_2d": (
        "(hard_blocked, soft_cost, start_ij, goal_ij, max_expansions=3500, deadline=None, heuristic_weight=1.0, "
        "hard_flat=None, soft_flat=None)"
    ),
    "local_grid_planner._normalize_angle": "(angle)",
}


def test_s2_entry_point_signatures() -> None:
    assert len(SIGNATURES) == 53
    problems: List[str] = []
    for key, expected in SIGNATURES.items():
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
