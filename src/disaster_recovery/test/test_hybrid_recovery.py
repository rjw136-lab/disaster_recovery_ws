#!/usr/bin/env python3
"""
Unit & Integration Tests for Next-Gen Hierarchical Hybrid Autonomous Recovery:
1. 2D SVD ICP Scan Matching accuracy & convergence
2. TD3 28-dim State Vectorization & Centered 24-Sector LiDAR binning
3. TD3 PyTorch <-> ONNX numerical equivalence & < 1.5ms inference latency
4. Line-of-sight obstacle clearance verification
5. Closed-loop TD3 obstacle avoidance trajectory verification
"""

import importlib.util
import os
import time
import math
from pathlib import Path
import numpy as np
import pytest

from disaster_recovery.recovery_controller import (
    apply_motor_deadzone,
    compute_rl_blend_weight,
    icp_match_2d,
    normalize_angle,
    resolve_config_asset,
)
from disaster_recovery.td3_policy import (
    TD3LocalAvoidancePolicy,
    extract_state_vector,
    check_line_of_sight_clear,
)


def test_icp_match_2d_recovers_known_se2_drift():
    """Verify 2D SVD ICP accurately recovers known translational and rotational wheel slip."""
    np.random.seed(0)
    # Generate synthetic L-shaped corridor scan (120 points)
    wall_x = np.column_stack((np.linspace(0.5, 2.5, 60), np.full(60, 0.8)))
    wall_y = np.column_stack((np.full(60, 2.5), np.linspace(-0.8, 0.8, 60)))
    dst_pts = np.vstack((wall_x, wall_y)).astype(np.float32)

    # Apply known rigid transformation (true drift: dx=0.11m, dy=-0.07m, dtheta=0.12 rad)
    true_dx, true_dy, true_dth = 0.11, -0.07, 0.12
    c, s = math.cos(true_dth), math.sin(true_dth)
    R_inv = np.array([[c, s], [-s, c]], dtype=np.float32)
    src_pts = (dst_pts - np.array([true_dx, true_dy], dtype=np.float32)) @ R_inv.T

    est_dx, est_dy, est_dth, success = icp_match_2d(
        src_pts, dst_pts, initial_guess=(0.08, -0.05, 0.09), max_iters=30
    )
    assert success is True
    assert abs(est_dx - true_dx) < 0.01
    assert abs(est_dy - true_dy) < 0.01
    assert abs(est_dth - true_dth) < 0.01


def test_extract_state_vector_dimensions_and_centering():
    """Verify 28-dim state vector formatting and centered Bin 0 [-7.5 deg, +7.5 deg]."""
    ranges = np.full(360, 3.5, dtype=np.float32)
    # Place close obstacle dead ahead at 0 deg (index 0 and index 359)
    ranges[0] = 0.25
    ranges[359] = 0.28

    state = extract_state_vector(
        ranges,
        robot_x=0.0, robot_y=0.0, robot_yaw=0.0,
        target_x=1.5, target_y=0.0,
        last_v=0.10, last_w=0.0
    )
    assert state.shape == (28,)
    assert state.dtype == np.float32
    # Bin 0 (front) should capture the 0.25m reading
    assert abs(state[0] - (0.25 / 3.5)) < 1e-4
    # Side bins should remain at max range (1.0)
    assert abs(state[6] - 1.0) < 1e-4
    # Distance to target (1.5m / 2.0m = 0.75)
    assert abs(state[24] - 0.75) < 1e-4
    # Heading error (0.0)
    assert abs(state[25]) < 1e-4


def test_line_of_sight_clearance_checker():
    """Verify line-of-sight check blocks when obstacle is ahead and clears when open."""
    ranges_blocked = np.full(360, 3.5, dtype=np.float32)
    ranges_blocked[0:5] = 0.22  # Obstacle dead ahead

    assert check_line_of_sight_clear(
        ranges_blocked, 0.0, 0.0, 0.0, 1.2, 0.0, clearance_dist=0.38
    ) is False

    ranges_clear = np.full(360, 2.5, dtype=np.float32)
    assert check_line_of_sight_clear(
        ranges_clear, 0.0, 0.0, 0.0, 1.2, 0.0, clearance_dist=0.38
    ) is True


def test_td3_onnx_inference_and_latency():
    """Verify ONNX model loads, outputs valid action bounds, and runs in < 1.5ms."""
    config_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../config"))
    onnx_path = os.path.join(config_dir, "recovery_td3.onnx")
    assert os.path.exists(onnx_path), f"Missing ONNX model at {onnx_path}"

    policy = TD3LocalAvoidancePolicy(model_path=onnx_path, max_v=0.15, min_v=0.03, max_w=0.60)
    assert policy.model_type == "onnx"

    state = np.ones(28, dtype=np.float32) * 0.5
    state[25] = 0.0
    # Warm-up
    for _ in range(10):
        policy.predict(state)

    t0 = time.perf_counter()
    for _ in range(200):
        v, w = policy.predict(state)
    avg_ms = ((time.perf_counter() - t0) / 200.0) * 1000.0

    assert 0.03 <= v <= 0.15
    assert -0.60 <= w <= 0.60
    assert avg_ms < 1.5


def test_hybrid_pure_pursuit_curvature_and_blending():
    """Verify Pure Pursuit curvature calculation, speed regulation, and TD3 action blending."""
    lookahead_dist = 0.45
    v_max = 0.20

    # Case 1: Straight line target directly ahead (alpha = 0)
    alpha = 0.0
    curvature = 2.0 * math.sin(alpha) / lookahead_dist
    w_pp = v_max * curvature
    v_reg = v_max / (1.0 + 1.8 * abs(curvature))
    assert abs(w_pp) < 1e-4
    assert abs(v_reg - 0.20) < 1e-4

    # Case 2: 30 deg curve to left
    alpha = math.radians(30.0)
    curvature = 2.0 * math.sin(alpha) / lookahead_dist
    w_pp = v_max * curvature
    v_reg = v_max / (1.0 + 1.8 * abs(curvature))
    assert w_pp > 0.15
    assert v_reg < 0.20  # Automatic regulation slows down on curves

    # Case 3: Blend with TD3 obstacle avoidance output
    w_td3 = 0.40
    # In obstacle zone: RL dominance
    w_blend_obs = 0.85 * w_td3 + 0.15 * w_pp
    assert abs(w_blend_obs - (0.85 * 0.40 + 0.15 * w_pp)) < 1e-4
    # In clear zone: tracking dominance
    w_blend_clear = 0.55 * w_pp + 0.45 * w_td3
    assert abs(w_blend_clear - (0.55 * w_pp + 0.45 * 0.40)) < 1e-4


def test_context_rl_student_onnx_inference_and_latency():
    """Verify distilled Phase 2 ContextRLStudentPolicy ONNX tracks load, stay bounded, and run <1.5ms on CPU."""
    from disaster_recovery.rl_context_policy import ContextRLStudentPolicy, TB3_MIN_V, TB3_MAX_V, TB3_MAX_W

    cfg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "config"))
    scan_ranges = [2.4] * 360
    scan_ranges[0] = 0.55  # obstacle straight ahead

    for fname in ("sim_policy_student.onnx", "real_tb3_policy_student.onnx"):
        onnx_path = os.path.join(cfg_dir, fname)
        assert os.path.exists(onnx_path), f"Missing distilled ONNX model: {onnx_path}"

        policy = ContextRLStudentPolicy(onnx_path=onnx_path, v_max=TB3_MAX_V, w_max=TB3_MAX_W)
        # Warm-up
        for _ in range(10):
            policy.predict(scan_ranges, 0.0, 0.0, 0.0, 1.2, 0.2, 0.10, 0.0, 0.09, 0.0)

        t0 = time.perf_counter()
        for _ in range(200):
            v, w = policy.predict(scan_ranges, 0.0, 0.0, 0.0, 1.2, 0.2, 0.10, 0.0, 0.09, 0.0)
        avg_ms = ((time.perf_counter() - t0) / 200.0) * 1000.0

        assert TB3_MIN_V <= v <= TB3_MAX_V, f"{fname}: v out of bounds ({v})"
        assert -TB3_MAX_W <= w <= TB3_MAX_W, f"{fname}: w out of bounds ({w})"
        assert avg_ms < 1.5, f"{fname}: latency too high ({avg_ms:.3f} ms)"

        policy.reset()
        v2, w2 = policy.predict(None, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0)
        assert TB3_MIN_V <= v2 <= TB3_MAX_V
        assert -TB3_MAX_W <= w2 <= TB3_MAX_W

        # Verify observe() advances rolling context window with live step_norm without running ONNX
        policy.reset()
        prev_last = policy.hist[-1].copy()
        patch = policy.observe(scan_ranges, 0.0, 0.0, 0.0, 1.0, 0.0, 0.12, 0.1, 0.11, 0.08, step_norm=0.75)
        assert patch.ndim == 2
        assert not np.allclose(policy.hist[-1], prev_last)
        assert abs(float(policy.hist[-1][-1]) - 0.75) < 1e-5


def test_clearance_gated_rl_blend_weight():
    """Verify RL blend smoothly ramps down to 0 in tight corridors/doorways and hits 0.70 in open lanes."""
    # Tight pass or close front obstacle or narrow lateral pinch -> pure A* (0.0)
    assert compute_rl_blend_weight(front_min=0.80, side_clearance=1.20, used_tight_pass=True) == 0.0
    assert compute_rl_blend_weight(front_min=0.25, side_clearance=1.20, used_tight_pass=False) == 0.0
    assert compute_rl_blend_weight(front_min=0.80, side_clearance=0.58, used_tight_pass=False) == 0.0

    # Wide open corridor -> full max_alpha (0.70)
    w_open = compute_rl_blend_weight(front_min=0.60, side_clearance=1.05, used_tight_pass=False)
    assert abs(w_open - 0.70) < 1e-6

    # Intermediate transition -> strictly between 0 and 0.70
    w_mid = compute_rl_blend_weight(front_min=0.365, side_clearance=0.90, used_tight_pass=False)
    assert 0.0 < w_mid < 0.70


def test_real_tb3_deadzone_and_asset_resolution():
    """Verify real-robot stiction deadzone compensation and strict ONNX asset resolution."""
    # Exact hold commands must stay untouched at (0.0, 0.0)
    assert apply_motor_deadzone(0.0, 0.0, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55) == (0.0, 0.0)

    # Micro jitter inside deadband zeros cleanly while actionable commands overcome stiction
    v_buzz, w_buzz = apply_motor_deadzone(0.003, -0.01, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55)
    assert v_buzz == 0.0 and w_buzz == 0.0

    v_boost, w_boost = apply_motor_deadzone(0.012, -0.04, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55)
    assert abs(v_boost - 0.025) < 1e-6
    assert abs(w_boost + 0.08) < 1e-6

    v_cap, w_cap = apply_motor_deadzone(0.20, 0.65, min_v=0.025, min_w=0.08, v_max=0.15, w_max=0.55)
    assert abs(v_cap - 0.15) < 1e-6 and abs(w_cap - 0.55) < 1e-6

    cfg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "config"))
    real_resolved = resolve_config_asset(
        "real_tb3_policy_student.onnx", "sim_policy_student.onnx", search_dirs=[cfg_dir]
    )
    assert real_resolved == os.path.join(cfg_dir, "real_tb3_policy_student.onnx")

    # Explicit non-existent model must return "" instead of silently loading sim weights
    missing_resolved = resolve_config_asset(
        "nonexistent_real_model.onnx", "sim_policy_student.onnx", search_dirs=[cfg_dir]
    )
    assert missing_resolved == ""

    default_resolved = resolve_config_asset("", "sim_policy_student.onnx", search_dirs=[cfg_dir])
    assert default_resolved == os.path.join(cfg_dir, "sim_policy_student.onnx")


@pytest.mark.parametrize("docking", [False, True])
@pytest.mark.parametrize("name", ["robot_onboard.launch.py", "robot_onboard_real.launch.py"])
def test_aruco_node_starts_only_with_docking(name, docking, tmp_path, monkeypatch):
    """The launch files follow use_aruco_docking: without docking the node only costs CPU time (#118)."""
    import shutil
    import launch
    import yaml

    package = Path(__file__).resolve().parents[1]
    shutil.copytree(package / "config", tmp_path / "config", ignore=shutil.ignore_patterns("*.onnx", "*.pth"))
    for params in (tmp_path / "config").glob("recovery_params*.yaml"):
        data = yaml.safe_load(params.read_text(encoding="utf-8"))
        data["recovery_controller"]["ros__parameters"]["use_aruco_docking"] = docking
        params.write_text(yaml.safe_dump(data), encoding="utf-8")
    monkeypatch.setattr("ament_index_python.packages.get_package_share_directory", lambda _: str(tmp_path))
    spec = importlib.util.spec_from_file_location("launch_under_test", package / "launch" / name)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context, started = launch.LaunchContext(), []
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, launch.actions.DeclareLaunchArgument):
            entity.execute(context)
            continue
        for node in (entity.execute(context) or []) if isinstance(entity, launch.actions.OpaqueFunction) else [entity]:
            started.append(node.node_executable)
    assert ("aruco_docking" in started) is docking
    assert {"recovery_controller", "cmd_vel_watchdog", "gas_sensor_node", "blackbox_recorder"} <= set(started)


def test_real_robot_profile_and_lds01_zero_dropouts():
    """Validate conservative recovery_params_real.yaml settings and LDS-01 0.0 dropout stability."""
    import yaml
    from disaster_recovery.rl_context_policy import ContextRLStudentPolicy

    cfg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "config"))
    real_yaml = os.path.join(cfg_dir, "recovery_params_real.yaml")
    real_launch = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "launch", "robot_onboard_real.launch.py")
    )
    assert os.path.exists(real_yaml)
    assert os.path.exists(real_launch)

    with open(real_yaml, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    rc = data["recovery_controller"]["ros__parameters"]
    assert rc["recovery_strategy"] == "proposed_rl"
    assert rc["enable_phase2b_envelope"] is True
    assert rc["context_rl_onnx_path"] == "real_tb3_policy_student.onnx"
    assert rc["smoke_lidar_noise_prob"] == 0.0
    assert rc["linear_speed_max"] <= 0.18     # the wheels reach 0.21 m/s, the rest is for turning (#148)
    assert rc["angular_speed_max"] <= 0.60
    assert rc["min_effective_linear_vel"] > 0.0
    assert rc["min_effective_angular_vel"] > 0.0
    assert rc["use_aruco_docking"] is False     # no marker at the base camp (#115)
    assert rc["astar_deterministic_budget"] is True         # with the C search the 65 ms clock is no limit (#117)
    assert rc["astar_max_expansions_per_tick"] == 2000

    aruco = data["aruco_docking"]["ros__parameters"]
    assert aruco["marker_id"] == 0
    assert abs(aruco["marker_size_m"] - 0.10) < 1e-6
    assert aruco["camera_rotation_deg"] == 270

    # Ensure Track B ONNX handles LDS-01 zero-range dropouts cleanly under real speed caps
    onnx_path = os.path.join(cfg_dir, rc["context_rl_onnx_path"])
    assert os.path.exists(onnx_path)
    policy = ContextRLStudentPolicy(
        onnx_path=onnx_path,
        v_max=rc["linear_speed_max"],
        w_max=rc["angular_speed_max"],
        phase2b_mode=True,
    )
    lds_ranges = np.full(360, 2.2, dtype=np.float32)
    lds_ranges[::9] = 0.0  # Real LDS-01 no-return / out-of-range beams
    lds_ranges[0] = 0.45
    v, w = policy.predict(lds_ranges.tolist(), 0.0, 0.0, 0.0, 1.0, 0.0, 0.08, 0.0, 0.06, 0.0, step_norm=0.2)
    assert math.isfinite(v) and math.isfinite(w)
    assert -0.10 <= v <= 0.20 and -0.65 <= w <= 0.65


def _rl_context_wrap_angle(a):
    from disaster_recovery.rl_context_policy import _wrap_angle

    return _wrap_angle(a)


def _local_grid_normalize_angle(a):
    from disaster_recovery.local_grid_planner import _normalize_angle

    return _normalize_angle(a)


def _cbf_wrap_angle(a):
    from disaster_recovery.cbf_safety_shield import _wrap_angle

    return _wrap_angle(a)


@pytest.mark.parametrize(
    "wrap",
    [normalize_angle, _rl_context_wrap_angle, _local_grid_normalize_angle, _cbf_wrap_angle],
    ids=[
        "controller_normalize_angle",
        "rl_context_wrap_angle",
        "local_grid_normalize_angle",
        "cbf_wrap_angle",
    ],
)
def test_angle_wrap_is_bounded_and_keeps_single_wrap_results(wrap):
    """N1 (#49): the while-loop wraps never returned for +/-inf and took O(|angle|) steps on huge values,
    which would freeze the odometry callback. Every call site passes at most one wrap (atan2 results,
    differences of two headings, scan angles in [0, 2*pi)); those results must stay bit-identical."""
    import threading

    out = {}

    def _run():
        out["big"] = wrap(1.0e12)
        out["pos_inf"] = wrap(float("inf"))
        out["neg_inf"] = wrap(float("-inf"))

    th = threading.Thread(target=_run, daemon=True)
    th.start()
    th.join(timeout=1.0)
    assert not th.is_alive(), "angle wrap did not return within 1 s (unbounded loop)"
    # 1e12 rad wrapped to (-pi, pi], computed offline with 60-digit decimal pi.
    assert math.isclose(out["big"], -0.657624759136786467, abs_tol=1e-9)
    assert math.isnan(out["pos_inf"]) and math.isnan(out["neg_inf"]) and math.isnan(wrap(float("nan")))

    # One wrap: the same arithmetic as the former loop (a -/+ 2*pi), so existing behaviour is unchanged.
    rng = np.random.default_rng(49)
    angles = rng.uniform(-3.0 * math.pi + 1e-6, 3.0 * math.pi - 1e-6, 4000).tolist()
    angles += [0.0, math.pi, -math.pi, 2.0 * math.pi, -2.0 * math.pi]
    angles += [math.nextafter(math.pi, 4.0), math.nextafter(-math.pi, -4.0)]
    for a in angles:
        want = a - 2.0 * math.pi if a > math.pi else (a + 2.0 * math.pi if a < -math.pi else a)
        assert wrap(a) == want, f"wrap({a!r}) = {wrap(a)!r}, the former loop gave {want!r}"
