#!/usr/bin/env python3
"""Import contract of disaster_recovery.recovery_controller (#51).

The tests, scripts/host/verify_extreme_stress.py, scripts/host/verify_hybrid_recovery.py and the setup.py entry point
import the names below from recovery_controller. Refactor stage S1 moves most of them into modules of their own;
recovery_controller has to keep exporting every one of them under the same name.
"""
import inspect

from disaster_recovery import recovery_controller as rc

# Every name an importer in the repository takes from recovery_controller, plus quaternion_to_yaw.
PUBLIC_CLASSES = ("SystemState", "Waypoint", "SemanticObjectCache", "CrossingDecision", "CrossingLaneScheduler",
                  "RecoveryController")
PUBLIC_FUNCTIONS = ("normalize_angle", "apply_motor_deadzone", "quaternion_to_yaw", "compute_rl_blend_weight",
                    "resolve_config_asset", "resolve_semantic_rl_asset", "icp_match_2d", "estimate_scan_velocity_icp",
                    "main")
SYSTEM_STATES = ("INIT", "NORMAL_TELEOP", "EMERGENCY_STOP", "BACKTRACKING_ROTATE", "BACKTRACKING_TRANSLATE",
                 "BACKTRACKING_HYBRID", "LOCAL_TD3_AVOIDANCE", "OBSTACLE_HOLD", "HANDOVER_TO_ARUCO", "ARUCO_DOCKING",
                 "MISSION_COMPLETE")


def test_recovery_controller_keeps_its_import_contract():
    for name in PUBLIC_CLASSES:
        assert inspect.isclass(getattr(rc, name, None)), f"recovery_controller.{name} is gone or no longer a class"
    for name in PUBLIC_FUNCTIONS:
        assert inspect.isfunction(getattr(rc, name, None)), f"recovery_controller.{name} is gone or not a function"
    # __all__ keeps the re-exports public for linters and `import *`.
    assert set(PUBLIC_CLASSES + PUBLIC_FUNCTIONS) <= set(getattr(rc, "__all__", ()))
    # The states are plain strings, compared by value in the node, the tests and the /recovery/status text.
    assert {s: getattr(rc.SystemState, s, None) for s in SYSTEM_STATES} == {s: s for s in SYSTEM_STATES}
    # perform_scan_matching_correction has to find pl_icp_se2_map among recovery_controller's globals: sixteen
    # monkeypatch.setattr(rc_mod, "pl_icp_se2_map", ...) calls in test_phase4_batch_regression_fixes.py rely on it.
    method = rc.RecoveryController.perform_scan_matching_correction
    assert method.__globals__ is vars(rc)
    assert "pl_icp_se2_map" in method.__code__.co_names
