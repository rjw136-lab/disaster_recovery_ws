#!/usr/bin/env python3
"""
=================================================================================================
Project: Disaster Recovery TurtleBot3 Burger System
Node: recovery_controller.py
Author: Kyungpook National University / Jong Woo Ro

Description:
  Unified Fail-Safe, Odometry Logger, Watchdog, Obstacle Avoidance, and Autonomous Waypoint
  Backtracking State Machine for TurtleBot3 Burger. Operates onboard Raspberry Pi 4 without external compute.

Key Behaviors:
  1. Normal Exploration Mode:
     - Relays remote teleop commands (/cmd_vel_remote) to motors (/cmd_vel).
     - Monitors /odom and logs waypoints to a LIFO stack when:
       * Cumulative distance delta >= 0.3 m OR
       * Cumulative heading delta >= 25.0 deg (0.4363 rad).
  2. Safety Watchdog:
     - Monitors /heartbeat timeout (> 3.0 sec).
     - Monitors /gas/level for hazardous combustible gas concentration (threshold >= 0.40).
     - Upon fault detection:
       * Emits emergency stop (v=0, w=0).
       * Cuts off remote teleoperation.
       * Signals onboard blackbox recorder to initiate local sensor/video logging.
       * Transitions to AUTONOMOUS_BACKTRACKING mode.
  3. Autonomous Backtracking:
     - Pops waypoints sequentially from LIFO stack.
     - Implements Method A: Rotate-then-Translate 2-phase trajectory following.
     - Subscribes to LDS-01 /scan: Halts immediately if obstacles detected within +/-20 deg at 0.12~0.25m.
     - Upon reaching proximity of initial start point (< 0.50 m or empty stack), handoffs control
       to the ArUco precision docking node.
=================================================================================================
"""

import os
import math
import signal
import threading
import time
import collections
from contextlib import nullcontext
from functools import partial
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple, cast
import numpy as np
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Header, Float32, Bool, String
except ImportError:  # pragma: no cover - allows importing pure utility functions without ROS 2
    rclpy = None
    Node = object
    QoSProfile = ReliabilityPolicy = HistoryPolicy = DurabilityPolicy = None
    Twist = Odometry = LaserScan = Header = Float32 = Bool = String = Any

from disaster_recovery.td3_policy import (
    TD3LocalAvoidancePolicy,
    extract_state_vector,
    check_line_of_sight_clear
)
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.rl_context_policy import (
    ContextRLStudentPolicy,
    compute_homotopy_blend,
)
from disaster_recovery.dynamic_tracker import DynamicObstacleTracker
from disaster_recovery.robust_cbf_output import PERIOD_MS, RobustCbfOutput, obstacle_view
from disaster_recovery.variable_robust_cbf import ObstacleView
from disaster_recovery.cbf_safety_shield import DEFAULT_LIDAR_OFFSET_X, DiscreteSoftCBFShield
from disaster_recovery.recovery_types import SystemState, _POSE_ABS_LIMIT_M, Waypoint
from disaster_recovery.stop_signals import STOP_DELIVERY_S, STOP_SIGNALS, run_until_stop_signal
from disaster_recovery.recovery_math import (
    FAST_PATHS,
    normalize_angle,
    normalize_angles,
    apply_motor_deadzone,
    compute_rl_blend_weight,
    quaternion_to_yaw,
    scan_angles_finite_f32,
    scan_range_limits,
)
from disaster_recovery.asset_paths import resolve_config_asset, resolve_semantic_rl_asset
from disaster_recovery.semantic_object_cache import SemanticObjectCache
from disaster_recovery.route_localizer import LOOK_FIRST_S, LOST_AFTER, SCAN_STALE_TIMEOUT_S, RouteLocalizer
from disaster_recovery.scan_matching import (
    KeyframeScanOdometryCorrector,
    estimate_scan_velocity_icp,
    icp_match_2d,
    pl_icp_se2_map,
)
from disaster_recovery.crossing_lane_scheduler import CrossingDecision, CrossingLaneScheduler
from disaster_recovery.return_clearance import ReturnClearance
from disaster_recovery.low_box_memory import LowBoxMemory
from disaster_recovery.safe_interval_planner import HALF_TRACK_M, SafeIntervalDriver, on_known_wall

# Other code imports these from here (pinned by test_recovery_controller_api.py), wherever they are defined.
__all__ = [
    "SystemState", "Waypoint", "SemanticObjectCache", "CrossingDecision", "CrossingLaneScheduler",
    "RecoveryController", "normalize_angle", "apply_motor_deadzone", "quaternion_to_yaw",
    "compute_rl_blend_weight", "resolve_config_asset", "resolve_semantic_rl_asset", "icp_match_2d",
    "estimate_scan_velocity_icp", "main",
]

# Spatio-temporal despike guards (2026-12-08 field incident): a persistent thin/soft obstacle (chair leg ~4 cm,
# backpack) returns 1-2 rays that the spatial-only continuity filter classified as smoke. A previous-scan return
# inside the same +/-3 deg window within DESPIKE_TEMPORAL_SUPPORT_TOL_M marks a persistent obstacle, protected
# below DESPIKE_PROTECT_RANGE_M; transient backscatter keeps no support and is still despiked.
DESPIKE_PROTECT_RANGE_M = 1.20
DESPIKE_TEMPORAL_SUPPORT_TOL_M = 0.12
DESPIKE_MAX_SCAN_DT_S = 0.5

# The same for /odom: the longest gap in two drives of the real robot was 0.16 s (#145).
ODOM_STALE_TIMEOUT_S = 0.5
# H-2: cruise refreshes /cmd_vel_remote every 0.10 s. With cruise off, key release sends zero after 0.50 s.
TELEOP_DEADMAN_TIMEOUT_S = 1.0


_BOX_RETURN_STATES = (
    SystemState.BACKTRACKING_ROTATE, SystemState.BACKTRACKING_TRANSLATE,
    SystemState.BACKTRACKING_HYBRID, SystemState.LOCAL_TD3_AVOIDANCE,
)


def _uses_box_route(state, fault_reason):
    # A LiDAR pause resumes this same route. Docking and other missions do not.
    return ((state in _BOX_RETURN_STATES or state == SystemState.OBSTACLE_HOLD)
            and str(fault_reason).startswith("HEARTBEAT_TIMEOUT"))


class RecoveryController(Node):
    def __init__(self):
        super().__init__('recovery_controller')
        self._declare_parameters()
        self._read_parameters()
        self._init_control_state()
        self._create_recovery_layers()
        self._init_runtime_state()
        self._create_ros_interfaces()

    def destroy_node(self):
        try:
            return super().destroy_node()
        finally:
            scheduler = getattr(self, 'crossing_scheduler', None)
            if isinstance(scheduler, SafeIntervalDriver):
                scheduler.close()

    def _declare_parameters(self):
        self.declare_parameter('heartbeat_timeout_sec', 3.0)
        self.declare_parameter('gas_threshold', 0.40)
        self.declare_parameter('gas_stale_timeout_sec', 2.0)
        self.declare_parameter('gas_stale_triggers_recovery', False)
        self.declare_parameter('log_dist_threshold_m', 0.30)
        self.declare_parameter('log_angle_threshold_deg', 25.0)
        self.declare_parameter('waypoint_reach_radius_m', 0.08)
        self.declare_parameter('heading_tolerance_rad', 0.08)  # ~4.6 degrees
        self.declare_parameter('linear_speed_max', 0.12)       # Safe speed for TB3 Burger (m/s)
        self.declare_parameter('angular_speed_max', 0.45)      # Safe angular rate (rad/s)
        self.declare_parameter('kp_linear', 0.50)
        self.declare_parameter('kp_angular', 1.20)
        self.declare_parameter('lidar_min_range_m', 0.12)
        self.declare_parameter('lidar_max_danger_range_m', 0.25)
        self.declare_parameter('lidar_fov_half_deg', 20.0)
        self.declare_parameter('docking_start_distance_m', 0.50)
        self.declare_parameter('enable_scan_matching', True)
        self.declare_parameter('enable_pre_disconnect_scan_matching', False)
        self.declare_parameter('enable_return_keyframe_scan_matching', False)
        self.declare_parameter('apply_lidar_offset_to_return_pipeline', False)
        # Phase 5: place and heading against the scans of the way out, see route_localizer.py. Replaces the three above.
        self.declare_parameter('enable_route_localizer', False)
        # Where the LiDAR sits in base_link: this x (#109), y and yaw. The defaults are the simulated robot; on ours it
        # is 2.5 cm in front of the axle, see recovery_params_real.yaml (#140)
        self.declare_parameter('pre_disconnect_scan_offset_x_m', DEFAULT_LIDAR_OFFSET_X)
        self.declare_parameter('lidar_offset_y_m', 0.0)
        self.declare_parameter('lidar_yaw_deg', 0.0)
        # Beam times as the LDS-01 driver sends them; switch off for a LiDAR with another driver (#140)
        self.declare_parameter('enable_lds01_scan_deskew', True)
        # Forward speed limit (m/s) of the return while not one beam comes back: a hall wider than the LiDAR sees and a
        # broken LiDAR look the same (#143)
        self.declare_parameter('empty_scan_speed_max', 0.15)
        # What a wheel can do, 0 for no limit. Those of the Burger reach 0.21 m/s (61 rpm, #148)
        self.declare_parameter('wheel_speed_max', 0.0)
        # Past moving obstacles with safe interval path planning (#150); false: the lane scheduler before it
        self.declare_parameter('enable_safe_interval_planner', True)
        # A plan is made for this long (s) from now. The robot makes it in a thread beside the control loop, a simulator
        # that waits for the controller at once. Both use it only then, so that both drive the same way
        self.declare_parameter('safe_interval_planning_s', 0.4)
        self.declare_parameter('safe_interval_plan_in_thread', False)
        self.declare_parameter('scan_match_weight', 0.40)
        self.declare_parameter('scan_match_max_dist_m', 0.40)
        self.declare_parameter('use_aruco_docking', True)
        self.declare_parameter('aruco_docking_timeout_sec', 12.0)
        self.declare_parameter('enable_td3_avoidance', True)
        self.declare_parameter('td3_model_path', '')
        self.declare_parameter('td3_clearance_dist_m', 0.38)
        self.declare_parameter('td3_max_avoid_steps', 150)
        self.declare_parameter('enable_hybrid_tracking', True)
        self.declare_parameter('lookahead_dist_m', 0.45)
        self.declare_parameter('recovery_strategy', 'baseline')
        self.declare_parameter('local_grid_size_m', 6.0)
        self.declare_parameter('local_grid_res_m', 0.04)
        self.declare_parameter('local_grid_inflation_m', 0.085)
        self.declare_parameter('shortcut_rejoin_dist_m', 3.2)
        self.declare_parameter('unstuck_window_sec', 2.8)
        self.declare_parameter('unstuck_min_disp_m', 0.06)
        self.declare_parameter('reset_corr_on_episode', False)
        self.declare_parameter('context_rl_onnx_path', '')
        self.declare_parameter('use_semantic_rl_policy', False)
        self.declare_parameter('semantic_rl_onnx_path', '')
        self.declare_parameter('phase4_rl_onnx_path', '')
        self.declare_parameter('enable_phase2b_envelope', True)
        self.declare_parameter('smoke_lidar_noise_prob', 0.0)
        self.declare_parameter('enable_lidar_despike', False)
        self.declare_parameter('clear_stack_on_link_restore', False)
        self.declare_parameter('enable_semantic_astar_cost', False)
        self.declare_parameter('enable_dynamic_headon_hold', False)
        self.declare_parameter('enable_teleop_rl_warmup', False)
        self.declare_parameter('enable_lidar_slip_residual', False)
        self.declare_parameter('min_effective_linear_vel', 0.0)
        self.declare_parameter('min_effective_angular_vel', 0.0)
        self.declare_parameter('enable_dynamic_tracker', False)
        self.declare_parameter('enable_cbf_safety_shield', False)
        self.declare_parameter('cbf_inner_loop_hz', 10.0)
        self.declare_parameter('cbf_front_offset_m', 0.020)
        self.declare_parameter('cbf_rear_offset_m', 0.060)
        self.declare_parameter('cbf_circle_radius_m', 0.098)
        self.declare_parameter('cbf_v_min', -0.10)
        self.declare_parameter('cbf_gamma_dynamic_s', 3.0)
        self.declare_parameter('cbf_gamma_static_s', 6.0)
        self.declare_parameter('cbf_gamma_gas_s', 8.0)
        self.declare_parameter('cbf_w_v', 1.0)
        self.declare_parameter('cbf_w_w', 0.05)
        self.declare_parameter('cbf_slip_margin_mps', 0.015)
        self.declare_parameter('cbf_lidar_voxel_m', 0.10)
        self.declare_parameter('cbf_lidar_max_points', 16)
        self.declare_parameter('cbf_enable_mq2_lifo_escape', True)
        self.declare_parameter('dynamic_graze_buffer_m', 0.06)
        self.declare_parameter('alpha_max_step_base', 0.15)
        self.declare_parameter('alpha_max_step_sem_gain', 0.10)
        self.declare_parameter('alpha_valve_deadband', 0.02)
        self.declare_parameter('enable_spatiotemporal_dynamic_control', True)
        self.declare_parameter('astar_deterministic_budget', False)
        self.declare_parameter('astar_max_expansions_total', 24000)
        self.declare_parameter('astar_max_expansions_per_tick', 0)  # deterministic mode only, 0 = no cap
        self.declare_parameter('physical_robot', False)  # the hardware may have exactly the simulated geometry
        self.declare_parameter('enable_variable_robust_cbf', False)  # last filter of recovery commands (#111)
        self.declare_parameter('variable_robust_cbf_directional', False)  # per-obstacle directional bound

    def _read_parameters(self):
        self.heartbeat_timeout = self.get_parameter('heartbeat_timeout_sec').value
        self.gas_threshold = self.get_parameter('gas_threshold').value
        self.gas_stale_timeout = self.get_parameter('gas_stale_timeout_sec').value
        self.gas_stale_triggers = self.get_parameter('gas_stale_triggers_recovery').value
        self.log_dist_th = self.get_parameter('log_dist_threshold_m').value
        self.log_angle_th = math.radians(self.get_parameter('log_angle_threshold_deg').value)
        self.wp_reach_radius = self.get_parameter('waypoint_reach_radius_m').value
        self.heading_tol = self.get_parameter('heading_tolerance_rad').value
        self.v_max = self.get_parameter('linear_speed_max').value
        self.w_max = self.get_parameter('angular_speed_max').value
        self.kp_lin = self.get_parameter('kp_linear').value
        self.kp_ang = self.get_parameter('kp_angular').value
        self.lidar_min_dist = self.get_parameter('lidar_min_range_m').value
        self.lidar_danger_dist = self.get_parameter('lidar_max_danger_range_m').value
        self.lidar_fov = math.radians(self.get_parameter('lidar_fov_half_deg').value)
        self.docking_dist_th = self.get_parameter('docking_start_distance_m').value
        self.enable_scan_matching = self.get_parameter('enable_scan_matching').value
        self.enable_pre_disconnect_scan_matching = bool(
            self.get_parameter('enable_pre_disconnect_scan_matching').value
        )
        self.enable_return_keyframe_scan_matching = bool(
            self.get_parameter('enable_return_keyframe_scan_matching').value
        )
        self.apply_lidar_offset_to_return_pipeline = bool(
            self.get_parameter('apply_lidar_offset_to_return_pipeline').value
        )
        self.pre_disconnect_scan_offset_x_m = float(self.get_parameter('pre_disconnect_scan_offset_x_m').value)
        self.lidar_offset_y_m = float(self.get_parameter('lidar_offset_y_m').value)
        self.lidar_yaw_rad = math.radians(float(self.get_parameter('lidar_yaw_deg').value))
        self.enable_lds01_scan_deskew = bool(self.get_parameter('enable_lds01_scan_deskew').value)
        self.empty_scan_speed_max = float(self.get_parameter('empty_scan_speed_max').value)
        self.wheel_speed_max = float(self.get_parameter('wheel_speed_max').value)
        self.enable_safe_interval_planner = bool(self.get_parameter('enable_safe_interval_planner').value)
        self.scan_match_weight = self.get_parameter('scan_match_weight').value
        self.scan_match_max_dist = self.get_parameter('scan_match_max_dist_m').value
        self.use_aruco_docking = self.get_parameter('use_aruco_docking').value
        self.aruco_timeout = self.get_parameter('aruco_docking_timeout_sec').value
        self.enable_td3_avoidance = self.get_parameter('enable_td3_avoidance').value
        self.td3_model_path = self.get_parameter('td3_model_path').value
        self.td3_clearance_dist = self.get_parameter('td3_clearance_dist_m').value
        self.td3_max_avoid_steps = self.get_parameter('td3_max_avoid_steps').value
        self.enable_hybrid = self.get_parameter('enable_hybrid_tracking').value
        self.lookahead_dist = self.get_parameter('lookahead_dist_m').value
        self.recovery_strategy = str(self.get_parameter('recovery_strategy').value).lower()
        self.local_grid_size_m = float(self.get_parameter('local_grid_size_m').value)
        self.local_grid_res_m = float(self.get_parameter('local_grid_res_m').value)
        self.local_grid_inflation_m = float(self.get_parameter('local_grid_inflation_m').value)
        self.shortcut_rejoin_dist_m = float(self.get_parameter('shortcut_rejoin_dist_m').value)
        self.unstuck_window_sec = float(self.get_parameter('unstuck_window_sec').value)
        self.unstuck_min_disp_m = float(self.get_parameter('unstuck_min_disp_m').value)
        self.context_rl_onnx_path = str(self.get_parameter('context_rl_onnx_path').value)
        self.use_semantic_rl_policy = bool(self.get_parameter('use_semantic_rl_policy').value)
        self.semantic_rl_onnx_path = str(self.get_parameter('semantic_rl_onnx_path').value)
        self.phase4_rl_onnx_path = str(self.get_parameter('phase4_rl_onnx_path').value)
        self.enable_phase2b_envelope = bool(self.get_parameter('enable_phase2b_envelope').value)
        self.smoke_lidar_noise_prob = float(self.get_parameter('smoke_lidar_noise_prob').value)
        self.enable_lidar_despike = bool(self.get_parameter('enable_lidar_despike').value)
        self.clear_stack_on_link_restore = bool(self.get_parameter('clear_stack_on_link_restore').value)
        self.enable_semantic_astar_cost = bool(self.get_parameter('enable_semantic_astar_cost').value)
        self.enable_dynamic_headon_hold = bool(self.get_parameter('enable_dynamic_headon_hold').value)
        self.enable_teleop_rl_warmup = bool(self.get_parameter('enable_teleop_rl_warmup').value)
        self.enable_lidar_slip_residual = bool(self.get_parameter('enable_lidar_slip_residual').value)
        self.min_effective_linear_vel = float(self.get_parameter('min_effective_linear_vel').value)
        self.min_effective_angular_vel = float(self.get_parameter('min_effective_angular_vel').value)
        self.enable_dynamic_tracker = bool(self.get_parameter('enable_dynamic_tracker').value)
        self.enable_spatiotemporal_dynamic_control = bool(
            self.get_parameter('enable_spatiotemporal_dynamic_control').value
        )
        self.astar_deterministic_budget = bool(self.get_parameter('astar_deterministic_budget').value)
        self.astar_max_expansions_total = int(self.get_parameter('astar_max_expansions_total').value)
        self.astar_max_expansions_per_tick = int(self.get_parameter('astar_max_expansions_per_tick').value)
        self.enable_cbf_safety_shield = bool(self.get_parameter('enable_cbf_safety_shield').value)
        self.physical_robot = bool(self.get_parameter('physical_robot').value)
        self.enable_variable_robust_cbf = bool(self.get_parameter('enable_variable_robust_cbf').value)
        self.variable_robust_cbf_directional = bool(
            self.get_parameter('variable_robust_cbf_directional').value
        )
        self.cbf_inner_loop_hz = float(self.get_parameter('cbf_inner_loop_hz').value)
        self.cbf_front_offset_m = float(self.get_parameter('cbf_front_offset_m').value)
        self.cbf_rear_offset_m = float(self.get_parameter('cbf_rear_offset_m').value)
        self.cbf_circle_radius_m = float(self.get_parameter('cbf_circle_radius_m').value)
        self.cbf_v_min = float(self.get_parameter('cbf_v_min').value)
        self.cbf_gamma_dynamic_s = float(self.get_parameter('cbf_gamma_dynamic_s').value)
        self.cbf_gamma_static_s = float(self.get_parameter('cbf_gamma_static_s').value)
        self.cbf_gamma_gas_s = float(self.get_parameter('cbf_gamma_gas_s').value)
        self.cbf_w_v = float(self.get_parameter('cbf_w_v').value)
        self.cbf_w_w = float(self.get_parameter('cbf_w_w').value)
        self.cbf_slip_margin_mps = float(self.get_parameter('cbf_slip_margin_mps').value)
        self.cbf_lidar_voxel_m = float(self.get_parameter('cbf_lidar_voxel_m').value)
        self.cbf_lidar_max_points = int(self.get_parameter('cbf_lidar_max_points').value)
        self.cbf_enable_mq2_lifo_escape = bool(self.get_parameter('cbf_enable_mq2_lifo_escape').value)
        self.dynamic_graze_buffer_m = float(self.get_parameter('dynamic_graze_buffer_m').value)
        self.alpha_max_step_base = float(self.get_parameter('alpha_max_step_base').value)
        self.alpha_max_step_sem_gain = float(self.get_parameter('alpha_max_step_sem_gain').value)
        self.alpha_valve_deadband = float(self.get_parameter('alpha_valve_deadband').value)
        self.is_phase2b = (self.recovery_strategy == 'proposed_rl') and self.enable_phase2b_envelope
        self.semantic_cache = SemanticObjectCache()
        self._scan_tick_seq = 0
        self._prev_despike_scan: Optional[Tuple[np.ndarray, Optional[float]]] = None
        self._prev_escape_count = 0
        self._rl_cooldown_until = 0.0
        self._rl_lockout_anchor = None
        self._rl_lockout_until = 0.0
        self._prev_front_min = None
        self._prev_front_time = None
        self._prev_alpha_rl = 0.0
        self._dynamic_hold_until = 0.0
        self._dynamic_hold_cooldown_until = 0.0
        self._prev_slip_scan_pts = None
        self._prev_slip_scan_stamp = None
        self._icp_done_scan_stamp = None
        self._icp_section_ms_total = 0.0
        self._icp_section_ms_max = 0.0
        self._icp_section_count = 0
        self._icp_section_last_log = 0.0
        self._icp_run_count = 0
        self._icp_skip_count = 0
        self._last_planner_mode = "NORMAL"
        self._last_planner_diag_log_sec = 0.0
        self.icp_degenerate = False
        self.scan_vel_v = 0.0
        self.scan_vel_w = 0.0
        self.reset_corr_on_episode = bool(self.get_parameter('reset_corr_on_episode').value) or (
            self.recovery_strategy in ('proposed', 'proposed_rl')
        )

    def _init_control_state(self):
        self.state = SystemState.INIT
        self.previous_state = SystemState.INIT

        # TD3 Local Reactive Avoidance Variables
        self.latest_raw_ranges = []
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.actual_v = 0.0
        self.actual_w = 0.0
        self.td3_avoid_step = 0
        self.recovery_step_count = 0

    def _create_recovery_layers(self):
        self.cbf_output: Optional[RobustCbfOutput] = None
        if self.enable_variable_robust_cbf:
            if self.physical_robot:
                raise ValueError("enable_variable_robust_cbf is proven for the simulated body only (#144)")
            if round(1000.0 / self.cbf_inner_loop_hz) != PERIOD_MS:
                raise ValueError(f"enable_variable_robust_cbf needs cbf_inner_loop_hz 10, not {self.cbf_inner_loop_hz}")
            if (self.cbf_front_offset_m, self.cbf_rear_offset_m, self.pre_disconnect_scan_offset_x_m,
                    self.lidar_offset_y_m, self.lidar_yaw_rad, self.cbf_circle_radius_m) != (
                        0.020, 0.060, DEFAULT_LIDAR_OFFSET_X, 0.0, 0.0, 0.098):
                raise ValueError("enable_variable_robust_cbf is proven for the simulated body only (#144)")
            self.cbf_output = RobustCbfOutput(directional=self.variable_robust_cbf_directional)
        # Initialize TD3 Local Avoidance Policy (Layer 2) — skipped for proposed / proposed_rl
        if self.enable_td3_avoidance and self.recovery_strategy not in ('proposed', 'proposed_rl'):
            model_path = self.td3_model_path
            if not model_path or not os.path.exists(model_path):
                candidates = []
                try:
                    from ament_index_python.packages import get_package_share_directory
                    pkg_cfg = os.path.join(get_package_share_directory("disaster_recovery"), "config")
                    candidates.extend([
                        os.path.join(pkg_cfg, "recovery_td3.onnx"),
                        os.path.join(pkg_cfg, "recovery_td3.pth"),
                    ])
                except Exception:
                    pass
                mod_dir = os.path.dirname(os.path.abspath(__file__))
                src_cfg = os.path.abspath(os.path.join(mod_dir, "..", "config"))
                candidates.extend([
                    os.path.join(src_cfg, "recovery_td3.onnx"),
                    os.path.join(src_cfg, "recovery_td3.pth"),
                ])
                for c in candidates:
                    if os.path.exists(c):
                        model_path = c
                        break
            # recovery_td3.onnx/.pth is trained with normalization constants (max_v=0.15, max_w=0.60);
            # keep policy scale fixed to model constants and apply runtime limits (self.v_max, self.w_max) on output
            # clipping.
            self.td3_norm_max_v = 0.15
            self.td3_norm_max_w = 0.60
            self.td3_policy: Optional[TD3LocalAvoidancePolicy] = TD3LocalAvoidancePolicy(
                model_path=model_path,
                max_v=self.td3_norm_max_v,
                min_v=0.03,
                max_w=self.td3_norm_max_w
            )
            self.get_logger().info(
                f"[TD3] Local Reactive Avoidance active (Engine: {self.td3_policy.model_type.upper()})"
            )
        else:
            self.td3_policy = None

        self._return_clearance = None
        self._low_boxes = LowBoxMemory() if self.physical_robot else None
        if self.physical_robot:
            # The axle turns with both body circles. Plan around their full sweep before the tight pass.
            self.local_grid_inflation_m = max(
                self.local_grid_inflation_m,
                self.cbf_circle_radius_m + max(self.cbf_front_offset_m, self.cbf_rear_offset_m),
            )
            self._return_clearance = ReturnClearance(
                self.cbf_front_offset_m, self.cbf_circle_radius_m, self.local_grid_res_m)
        self.context_rl_policy = None
        if self.recovery_strategy in ('proposed', 'proposed_rl'):
            self.local_planner: Optional[ProposedRecoveryPlanner] = ProposedRecoveryPlanner(
                size_m=self.local_grid_size_m,
                resolution_m=self.local_grid_res_m,
                inflation_radius_m=self.local_grid_inflation_m,
                lookahead_m=max(0.45, self.lookahead_dist),
                shortcut_rejoin_dist_m=self.shortcut_rejoin_dist_m,
                unstuck_window_sec=self.unstuck_window_sec,
                unstuck_min_disp_m=self.unstuck_min_disp_m,
                phase2b_mode=self.is_phase2b,
                enable_spatiotemporal_dynamic_control=self.enable_spatiotemporal_dynamic_control,
            )
            if self.astar_deterministic_budget:
                self.local_planner.configure_deterministic_astar_budget(
                    enabled=True,
                    max_expansions_total=self.astar_max_expansions_total,
                    max_expansions_per_tick=self.astar_max_expansions_per_tick or None,
                )
            if self.recovery_strategy == 'proposed_rl':
                phase4_active = self.enable_cbf_safety_shield or self.enable_dynamic_tracker
                if self.use_semantic_rl_policy:
                    if phase4_active and (not self.semantic_rl_onnx_path.strip()) and self.phase4_rl_onnx_path.strip():
                        rl_path = resolve_config_asset(
                            self.phase4_rl_onnx_path,
                            "sim_policy_student_phase4.onnx",
                        )
                        if not rl_path:
                            rl_path, _ = resolve_semantic_rl_asset(
                                "",
                                fallback_onnx_path=self.context_rl_onnx_path,
                                default_semantic_filename="sim_policy_student_semantic_v3.onnx",
                                default_fallback_filename="sim_policy_student.onnx",
                            )
                    else:
                        rl_path, is_sem = resolve_semantic_rl_asset(
                            self.semantic_rl_onnx_path,
                            fallback_onnx_path=self.context_rl_onnx_path,
                            default_semantic_filename="sim_policy_student_semantic_v3.onnx",
                            default_fallback_filename="sim_policy_student.onnx",
                        )
                        if not is_sem and rl_path:
                            self.get_logger().warn(
                                "[PROPOSED_RL] Semantic ONNX not found; falling back gracefully to 1ch "
                                f"{os.path.basename(rl_path)}"
                            )
                else:
                    rl_path = resolve_config_asset(self.context_rl_onnx_path, "sim_policy_student.onnx")
                if rl_path and os.path.exists(rl_path):
                    try:
                        self.context_rl_policy = ContextRLStudentPolicy(
                            onnx_path=rl_path,
                            v_max=self.v_max,
                            w_max=self.w_max,
                            phase2b_mode=self.is_phase2b,
                            v_min=self.cbf_v_min,
                        )
                        if self.context_rl_policy.patch_channels >= 4 and (
                            (not self.enable_cbf_safety_shield) or (not self.enable_dynamic_tracker)
                        ):
                            self.get_logger().warn(
                                f"[PROPOSED_RL SAFETY WARNING] Loaded 4-Ch Phase 4 ONNX ({os.path.basename(rl_path)}) "
                                f"with enable_cbf_safety_shield={self.enable_cbf_safety_shield}, "
                                f"enable_dynamic_tracker={self.enable_dynamic_tracker}! "
                                "Phase 4 4-Ch models omit internal SemanticCorridorSafetyHead and require CBF + "
                                "DynamicTracker."
                            )
                        self.get_logger().info(
                            f"[PROPOSED_RL] Context-RL ONNX active: {os.path.basename(rl_path)} "
                            f"(channels={self.context_rl_policy.patch_channels}, v_min={self.cbf_v_min:+.2f}, "
                            f"semantic={self.use_semantic_rl_policy})"
                        )
                    except Exception as exc:
                        self.get_logger().warn(f"[PROPOSED_RL] ONNX load failed ({exc}), falling back to A*")
                else:
                    target_name = (
                        self.semantic_rl_onnx_path.strip()
                        or (self.phase4_rl_onnx_path.strip() if phase4_active
                            else "sim_policy_student_semantic_v3.onnx")
                        if self.use_semantic_rl_policy
                        else self.context_rl_onnx_path.strip() or "sim_policy_student.onnx"
                    )
                    self.get_logger().warn(f"[PROPOSED_RL] {target_name} not found, falling back to A*")
            else:
                self.get_logger().info(
                    "[PROPOSED] Rolling 2D Grid A* + Topological Shortcut + Unstuck Escape active"
                )
        else:
            self.local_planner = None

        self.dynamic_tracker = (
            DynamicObstacleTracker(
                imm_history_window_sec=16.0,  # one whole swing of the slowest obstacle, 14 s (#149)
                grid_size_m=self.local_grid_size_m,
                grid_res_m=self.local_grid_res_m,
                lidar_min_range_m=self.lidar_min_dist,
                lidar_offset_x_m=self.pre_disconnect_scan_offset_x_m,
                enable_spatiotemporal_dynamic_control=self.enable_spatiotemporal_dynamic_control,
            )
            if self.enable_dynamic_tracker
            else None
        )
        self.cbf_shield = (
            DiscreteSoftCBFShield(
                l_f=self.cbf_front_offset_m,
                l_r=self.cbf_rear_offset_m,
                r_circle=self.cbf_circle_radius_m,
                lidar_offset_x=self.pre_disconnect_scan_offset_x_m,
                lidar_offset_y=self.lidar_offset_y_m,
                v_min=self.cbf_v_min,
                v_max=self.v_max,
                w_max=self.w_max,
                gamma_dynamic=self.cbf_gamma_dynamic_s,
                gamma_static=self.cbf_gamma_static_s,
                gamma_gas=self.cbf_gamma_gas_s,
                w_v=self.cbf_w_v,
                w_w=self.cbf_w_w,
                slip_margin_mps=self.cbf_slip_margin_mps,
                lidar_voxel_m=self.cbf_lidar_voxel_m,
                lidar_max_points=self.cbf_lidar_max_points,
                lidar_min_range_m=self.lidar_min_dist,
                enable_mq2_lifo_escape=self.cbf_enable_mq2_lifo_escape,
                dynamic_graze_buffer_m=self.dynamic_graze_buffer_m,
                dt_default=1.0 / max(1.0, self.cbf_inner_loop_hz),
            )
            if self.enable_cbf_safety_shield
            else None
        )
        self.latest_cbf_result = None
        if self.cbf_shield is not None:
            self.get_logger().info(
                f"[STAGE2 CBF] 2-Circle Soft-CBF-QP Shield active "
                f"(l_f={self.cbf_front_offset_m:.3f}, l_r={self.cbf_rear_offset_m:.3f}, "
                f"r={self.cbf_circle_radius_m:.3f}, LiDAR at {self.pre_disconnect_scan_offset_x_m:.3f}, "
                f"{self.lidar_offset_y_m:.3f} m, {math.degrees(self.lidar_yaw_rad):.1f} deg, "
                f"v_min={self.cbf_v_min:.2f}, "
                f"Q=diag({self.cbf_w_v:.2f},{self.cbf_w_w:.3f}))"
            )
        self.latest_scan_stamp_sec = None
        self.latest_scan_pose = None
        self.latest_scan_angle_min = 0.0
        self.latest_scan_angle_increment = None
        self.latest_dynamic_tracks = []
        self.latest_dynamic_ch3 = None
        self.crossing_scheduler: Any = None
        if self.enable_spatiotemporal_dynamic_control:
            self.crossing_scheduler = (
                SafeIntervalDriver(
                    self.wheel_speed_max,
                    (self.cbf_front_offset_m, self.cbf_rear_offset_m),
                    planning_s=float(self.get_parameter('safe_interval_planning_s').value),
                    in_thread=bool(self.get_parameter('safe_interval_plan_in_thread').value),
                    back_max=min(0.10, abs(self.cbf_v_min)),
                )
                if self.enable_safe_interval_planner
                else CrossingLaneScheduler()
            )
            if isinstance(self.crossing_scheduler, SafeIntervalDriver):
                self.crossing_scheduler.prepare(self.v_max, self.w_max)

    def _init_runtime_state(self):
        # Robot Odometry State
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        self.odom_initialized = False

        # Raw Odometry and SE(2) Scan Matching Correction Offset
        self.raw_odom_x = 0.0
        self.raw_odom_y = 0.0
        self.raw_odom_theta = 0.0
        self.corr_x = 0.0
        self.corr_y = 0.0
        self.corr_th = 0.0

        # LiDAR Scan Matching State
        self.latest_scan_pts = None
        self._latest_scan_pts_sensor = None
        self._latest_match_pts = None
        self._latest_map_pts = None
        self._latest_rays = None
        self._latest_beam_s = 0.0
        self._sparse_scan_pts = None
        self._scan_is_empty = False
        self._odom_history: Deque[Tuple[float, float, float, float]] = collections.deque(maxlen=64)  # stamp, raw pose
        self.latest_scan_spike_ratio = 0.0
        self.latest_scan_time_s = 0.0
        self.start_scan_pts = None
        self.scan_match_count = 0
        self.aruco_start_time = None
        self._pre_disconnect_corrector = KeyframeScanOdometryCorrector()
        self._route_localizer: Optional[RouteLocalizer] = None
        if bool(self.get_parameter('enable_route_localizer').value):
            self._route_localizer = RouteLocalizer((
                float(self.get_parameter('pre_disconnect_scan_offset_x_m').value),
                float(self.get_parameter('lidar_offset_y_m').value),
            ))
        self._home_best, self._home_back, self._home_still = math.inf, 0, 0
        self._look_until: Optional[float] = None
        self._dock_timed_out = False
        self._doubtful_from: Optional[int] = None

        # Waypoint Logging Stack (LIFO: Last-In, First-Out)
        self.waypoint_stack: Deque[Waypoint] = collections.deque()
        self.last_logged_x = 0.0
        self.last_logged_y = 0.0
        self.last_logged_theta = 0.0
        self.start_pose = None

        # Watchdog Tracking
        self.last_heartbeat_time = self.get_clock().now()
        self.current_gas_level = 0.0
        self.last_gas_time = None  # None until gas_sensor_node finishes warm-up/baseline
        self.heartbeat_received_once = False
        self.fault_reason = ""

        # Sensor & Obstacle Flags
        self.obstacle_detected = False
        self._cmd_lock = threading.Lock()
        self._tick_start_ns = 0
        self._odom_rx_ns = 0
        self._odom_seen_ns = 0      # when the last /odom came, 0 before the first
        self._cmd_inhibit_event = threading.Event()
        self._cmd_inhibit_reason = ""
        self.td3_obstacle_detected = False
        self.active_target_wp = None
        self.aruco_docking_complete = False

        # Teleop dead-man tracking (H-2): last finite /cmd_vel_remote reception and whether it was non-zero
        self._last_teleop_rx_sec: Optional[float] = None
        self._last_teleop_nonzero: bool = False

    def _create_ros_interfaces(self):
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.cb_odometry, sensor_qos
        )
        self.sub_heartbeat = self.create_subscription(
            Header, '/heartbeat', self.cb_heartbeat, reliable_qos
        )
        self.sub_gas = self.create_subscription(
            Float32, '/gas/level', self.cb_gas, reliable_qos
        )
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.cb_scan, sensor_qos
        )
        self.sub_remote_teleop = self.create_subscription(
            Twist, '/cmd_vel_remote', self.cb_remote_teleop, reliable_qos
        )
        self.sub_dock_complete = self.create_subscription(
            Bool, '/aruco/dock_complete', self.cb_dock_complete, reliable_qos
        )
        self.sub_reset_episode = self.create_subscription(
            Bool, '/recovery/reset_episode', self.cb_reset_episode, reliable_qos
        )
        if self._low_boxes is not None:
            self.sub_low_boxes = self.create_subscription(
                String, '/robot_local/low_boxes', self.cb_low_boxes, sensor_qos
            )
        self.sub_semantic_cached = self.create_subscription(
            String, '/semantic_map/cached_objects', self.cb_semantic_cached_objects, reliable_qos
        )

        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_blackbox_trigger = self.create_publisher(Bool, '/blackbox/trigger', 10)
        self.pub_dock_trigger = self.create_publisher(Bool, '/aruco/dock_trigger', 10)
        self.pub_system_status = self.create_publisher(String, '/recovery/status', 10)

        control_period_s = 1.0 / max(1.0, float(self.cbf_inner_loop_hz))
        self.timer = self.create_timer(control_period_s, self.control_loop)

        if FAST_PATHS is None:
            self.get_logger().warn("No usable compiled search and scan matching, using the slow Python versions (#117)")
        self.get_logger().info("Recovery Controller Node Initialized. Awaiting sensors and heartbeat...")

    # -----------------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------------
    def cb_low_boxes(self, msg: String):
        """A local detector reports the front edge at exposure time, never a laser return."""
        if self._low_boxes is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        returning = self.state in _BOX_RETURN_STATES
        # Check the current mode at delivery, independently of the last control
        # tick. Gas return still receives the original detections and brakes.
        route = _uses_box_route(self.state, self.fault_reason)
        if not self._low_boxes.observe(msg.data, now, self._odom_history, use_return_evidence=route):
            return
        # A frame arriving just after a 10 Hz tick can otherwise cost another
        # 100 ms. Only cancel a forward return. The planner owns every restart.
        guard = self._return_clearance
        if guard is not None and self.last_cmd_v > 0. and returning:
            pose = (self.raw_odom_x, self.raw_odom_y, self.raw_odom_theta)
            if self._low_boxes.front_limit(now, pose, guard.front + guard.radius, guard_retreat=route) == 0.:
                self.stop_robot()

    def _box_geometry(self):
        """Short-lived discs for A*/CBF in the corrected frame, edges for sector clearances in body axes."""
        boxes = getattr(self, '_low_boxes', None)
        if boxes is None:
            return [], None
        pose = (self.raw_odom_x, self.raw_odom_y, self.raw_odom_theta)
        guard = self._return_clearance
        local = boxes.planning_discs(pose, guard.front + guard.radius) if guard is not None else boxes.discs(pose)
        if not local:
            return [], None
        c, s = math.cos(self.current_theta), math.sin(self.current_theta)
        world = [(self.current_x + c*x - s*y, self.current_y + s*x + c*y, r) for x, y, r in local]
        a = np.arange(24) * (math.pi / 12.)
        ring = np.column_stack((np.cos(a), np.sin(a)))
        return world, np.concatenate([r*ring + (x, y) for x, y, r in local])

    def cb_semantic_cached_objects(self, msg: String):
        """Cache verified permanent semantic objects (transformed into ICP-corrected frame) across comm loss."""
        if not msg.data:
            return
        self.semantic_cache.update_from_json(
            msg.data,
            corr_se2=(self.corr_x, self.corr_y, self.corr_th),
            logger=self.get_logger(),
        )

    def _get_active_semantic_channels(
        self,
    ) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
        """Return (ch1_obstacles, ch2_hazards) when semantic RL or 4-Ch ONNX is active, else ([], [])."""
        has_4ch_rl = self.context_rl_policy is not None and self.context_rl_policy.patch_channels >= 4
        if not (self.use_semantic_rl_policy or has_4ch_rl):
            return [], []
        return self.semantic_cache.get_channel_tuples()

    def _get_rl_actual_velocity(self) -> Tuple[float, float]:
        """Return ICP scan-based velocity when enable_lidar_slip_residual is active and non-degenerate, else wheel
        odom."""
        if self.enable_lidar_slip_residual and (not self.icp_degenerate) and self._prev_slip_scan_pts is not None:
            return float(self.scan_vel_v), float(self.scan_vel_w)
        return float(self.actual_v), float(self.actual_w)

    def _compute_homotopy_rl_command(
        self,
        v_base: float,
        w_base: float,
        alpha_rl: float,
        target_xy: Tuple[float, float],
        step_norm: float,
        sem_obs: Sequence[Tuple[float, float, float]],
        sem_haz: Sequence[Tuple[float, float, float]],
        sem_prox: float,
        left_min: float,
        right_min: float,
    ) -> Tuple[float, float, float]:
        """
        Compute RL / homotopy-blended nominal command (v_cmd, w_cmd, g_res).
        Evaluates homotopy activation OUTSIDE `alpha_rl > 0.0` so narrow passages (`alpha_rl == 0.0`)
        still transition smoothly via `compute_homotopy_blend` when Ch1/Ch2/Ch3 are active under CBF.
        Uses cached `context_rl_policy.last_ch123_peak` to avoid duplicate semantic projections.
        """
        policy = cast(ContextRLStudentPolicy, self.context_rl_policy)  # the caller checks it is loaded
        act_v_rl, act_w_rl = self._get_rl_actual_velocity()
        homotopy_enabled = bool(self.enable_cbf_safety_shield) and (policy.patch_channels >= 3)
        has_ch3 = (
            policy.patch_channels >= 4
            and self.latest_dynamic_ch3 is not None
            and float(np.max(np.abs(self.latest_dynamic_ch3))) > 1e-4
        )
        has_sem_or_dyn = bool(sem_obs) or bool(sem_haz) or has_ch3

        if alpha_rl > 0.0 or (homotopy_enabled and has_sem_or_dyn):
            v_rl, w_rl = policy.predict(
                scan_ranges=self.latest_raw_ranges,
                rx=self.current_x,
                ry=self.current_y,
                rth=self.current_theta,
                tx=target_xy[0],
                ty=target_xy[1],
                cmd_v=self.last_cmd_v,
                cmd_w=self.last_cmd_w,
                act_v=act_v_rl,
                act_w=act_w_rl,
                step_norm=step_norm,
                semantic_obstacles=sem_obs,
                semantic_hazards=sem_haz,
                dynamic_ch3=self.latest_dynamic_ch3,
                angle_min=self.latest_scan_angle_min,
                angle_increment=self.latest_scan_angle_increment,
            )
            if self.enable_cbf_safety_shield:
                ch123_peak = float(policy.last_ch123_peak) if homotopy_enabled else 0.0
                return compute_homotopy_blend(
                    v_base=v_base,
                    w_base=w_base,
                    v_rl=v_rl,
                    w_rl=w_rl,
                    alpha_rl=alpha_rl,
                    ch123_peak=ch123_peak,
                    v_min=self.cbf_v_min,
                    v_max=self.v_max,
                    w_max=self.w_max,
                )
            alpha_astar = 1.0 - alpha_rl
            v_blend = max(-0.10, min(self.v_max, alpha_rl * v_rl + alpha_astar * v_base))
            w_blend = max(-self.w_max, min(self.w_max, alpha_rl * w_rl + alpha_astar * w_base))
            wall_push_guard = (
                (left_min < 0.32 and w_rl > w_base + 0.05)
                or (right_min < 0.32 and w_rl < w_base - 0.05)
            )
            opp_steer_conflict = (w_rl * w_base < -0.04) and (abs(w_rl - w_base) > 0.50)
            if self.is_phase2b and wall_push_guard:
                return min(v_blend, v_base), w_base, 0.0
            if self.is_phase2b and opp_steer_conflict:
                v_out = (1.0 - sem_prox) * min(v_blend, v_base) + sem_prox * v_blend
                w_out = (1.0 - sem_prox) * w_base + sem_prox * w_blend
                return v_out, w_out, 0.0
            return v_blend, w_blend, 0.0

        policy.observe(
            scan_ranges=self.latest_raw_ranges,
            rx=self.current_x,
            ry=self.current_y,
            rth=self.current_theta,
            tx=target_xy[0],
            ty=target_xy[1],
            cmd_v=self.last_cmd_v,
            cmd_w=self.last_cmd_w,
            act_v=act_v_rl,
            act_w=act_w_rl,
            step_norm=step_norm,
            semantic_obstacles=sem_obs,
            semantic_hazards=sem_haz,
            dynamic_ch3=self.latest_dynamic_ch3,
            angle_min=self.latest_scan_angle_min,
            angle_increment=self.latest_scan_angle_increment,
        )
        return float(v_base), float(w_base), 0.0

    def _update_dynamic_tracker(self, now_sec: float) -> None:
        """
        Update Stage 1 dynamic tracker using 5 Hz scan.header.stamp gating and
        mid-tick damped-KF extrapolation (10 Hz / 20 Hz). Must run before
        local_planner.observe/step clears observed_free at new scan hit cells.
        """
        if self.dynamic_tracker is None or not self.odom_initialized or not self.latest_raw_ranges:
            return
        stamp_sec = self.latest_scan_stamp_sec if self.latest_scan_stamp_sec is not None else now_sec
        ext_free = None
        ext_ox = 0
        ext_oy = 0
        ext_res = self.local_grid_res_m
        if self.local_planner is not None and self.local_planner.grid.initialized:
            ext_free = self.local_planner.grid.observed_free
            ext_ox = self.local_planner.grid.origin_ix
            ext_oy = self.local_planner.grid.origin_iy
            ext_res = self.local_planner.grid.res
        srx, sry, srth = (
            self.latest_scan_pose
            if self.latest_scan_pose is not None
            else (self.current_x, self.current_y, self.current_theta)
        )
        self.latest_dynamic_tracks = self.dynamic_tracker.update(
            rx=srx,
            ry=sry,
            rth=srth,
            raw_ranges=self._free_space_ranges(),
            scan_stamp_sec=stamp_sec,
            now_sec=now_sec,
            omega=self.actual_w,
            angle_min=self.latest_scan_angle_min,
            angle_increment=self.latest_scan_angle_increment,
            rays=self._tracker_rays(),
            beam_s=getattr(self, "_latest_beam_s", 0.0),
            external_observed_free=ext_free,
            ext_origin_ix=ext_ox,
            ext_origin_iy=ext_oy,
            ext_res=ext_res,
            spike_ratio=float(getattr(self, "latest_scan_spike_ratio", 0.0)),
        )
        self.latest_dynamic_ch3 = self.dynamic_tracker.project_ch3(
            rx=self.current_x,
            ry=self.current_y,
            rth=self.current_theta,
            now_sec=now_sec,
        )

    def _without_movers(self, pts: Optional[np.ndarray]) -> Optional[np.ndarray]:
        """The scan points (robot frame) without those on a confirmed moving obstacle, unless a wall is known there."""
        movers = [t for t in self.latest_dynamic_tracks if getattr(t, "is_confirmed", False)]
        if pts is None or not len(pts) or not movers or self.dynamic_tracker is None:
            return pts
        c, s = math.cos(self.current_theta), math.sin(self.current_theta)
        wx = self.current_x + c * pts[:, 0] - s * pts[:, 1]
        wy = self.current_y + s * pts[:, 0] + c * pts[:, 1]
        on = np.zeros(len(pts), dtype=bool)
        for t in movers:
            on |= (wx - t.x) ** 2 + (wy - t.y) ** 2 <= (t.radius + 0.08) ** 2
        return pts[~on | on_known_wall(self.dynamic_tracker, wx, wy)] if on.any() else pts

    def _dynamic_approach_active(self) -> bool:
        """True when a confirmed dynamic track is near the robot and closing on it."""
        for t in self.latest_dynamic_tracks:
            if not t.is_confirmed:
                continue
            dx = t.x - self.current_x
            dy = t.y - self.current_y
            if math.hypot(dx, dy) > 1.5:
                continue
            if t.speed < 0.05:
                continue
            if dx * t.vx + dy * t.vy < 0.0:
                return True
        return False

    def _headon_dynamic_closing_active(
        self,
        confirmed_tracks: Sequence[Any],
        v_ref: float = 0.0,
        max_dist_m: float = 0.85,
        min_closing_mps: float = 0.25,
        min_obs_approach_mps: float = 0.05,
        min_front_cos: float = 0.50,
    ) -> bool:
        """
        True when a confirmed dynamic track is close ahead (d_dyn < 0.85 m within +/-60 deg
        of robot heading) and closing fast head-on (relative closing_speed > 0.25 m/s while
        the obstacle itself is approaching > 0.05 m/s; never triggers when receding).
        """
        if not bool(getattr(self, "enable_spatiotemporal_dynamic_control", True)):
            return False
        if not confirmed_tracks:
            return False
        fx = math.cos(self.current_theta)
        fy = math.sin(self.current_theta)
        v_rob = max(0.0, float(getattr(self, "actual_v", 0.0)), float(v_ref))
        vrx = v_rob * fx
        vry = v_rob * fy
        for t in confirmed_tracks:
            if not getattr(t, "is_confirmed", False):
                continue
            dx = float(t.x) - self.current_x
            dy = float(t.y) - self.current_y
            d_dyn = math.hypot(dx, dy)
            if d_dyn <= 1e-4 or d_dyn >= max_dist_m:
                continue
            ux = dx / d_dyn
            uy = dy / d_dyn
            if (ux * fx + uy * fy) < min_front_cos:
                continue
            tvx = float(t.vx)
            tvy = float(t.vy)
            obs_approach = -(ux * tvx + uy * tvy)
            if obs_approach <= min_obs_approach_mps:
                continue
            closing_speed = (vrx - tvx) * ux + (vry - tvy) * uy
            if closing_speed > min_closing_mps:
                return True
        return False

    def _apply_cbf_safety_shield(
        self,
        v_nom: float,
        w_nom: float,
        now_sec: Optional[float] = None,
        prefer_no_reverse: bool = False,
        suppress_tangential_steer: bool = False,
    ) -> Tuple[float, float]:
        """Filter nominal control (v_nom, w_nom) through Stage 2 2-Circle Soft-CBF-QP."""
        wheel_max = float(getattr(self, "wheel_speed_max", 0.0))
        if wheel_max > 0.0:
            # Asked for more than the outer wheel can do, the robot turns less than it was told. It goes slower instead.
            room = max(0.0, wheel_max - HALF_TRACK_M * abs(float(w_nom)))
            v_nom = max(-room, min(room, float(v_nom)))
        if self.cbf_shield is None or not self.odom_initialized:
            return float(v_nom), float(w_nom)
        dt_step = 1.0 / max(1.0, self.cbf_inner_loop_hz)
        if not (self._pose_usable() and self._scan_angles_finite()):
            # Out-of-range finite pose (> _POSE_ABS_LIMIT_M) or overflowing scan bearings: reuse the
            # shield's _fail_safe_stop path instead of running an ordinary QP (#58).
            res = self.cbf_shield.filter(
                v_nom=float(v_nom),
                w_nom=float(w_nom),
                rx=math.nan,
                ry=math.nan,
                rth=math.nan,
                dt=dt_step,
                now_sec=now_sec,
            )
            self.latest_cbf_result = res
            return res.v, res.w
        ch1_obs, ch2_haz = self.semantic_cache.get_cbf_channel_tuples()
        if getattr(self, '_low_boxes', None) is not None:
            discs, _ = self._box_geometry()
            if discs:
                ch1_obs = list(ch1_obs) + discs
        has_ranges = bool(self.latest_raw_ranges)
        res = self.cbf_shield.filter(
            v_nom=float(v_nom),
            w_nom=float(w_nom),
            rx=self.current_x,
            ry=self.current_y,
            rth=self.current_theta,
            dt=dt_step,
            scan_ranges=(self.latest_raw_ranges if has_ranges else None),
            angle_min=self.latest_scan_angle_min,
            angle_increment=self.latest_scan_angle_increment,
            scan_pts_sensor=(None if has_ranges else getattr(self, "_latest_scan_pts_sensor", self.latest_scan_pts)),
            scan_pose=self.latest_scan_pose,
            rays=(self._tracker_rays() if has_ranges else None),
            dynamic_obstacles=(self.latest_dynamic_tracks if self.latest_dynamic_tracks else None),
            ch1_obstacles=(ch1_obs if ch1_obs else None),
            ch2_hazards=(ch2_haz if ch2_haz else None),
            lifo_waypoints=self.waypoint_stack,
            prefer_no_reverse=prefer_no_reverse,
            suppress_tangential_steer=suppress_tangential_steer,
            now_sec=now_sec,
        )
        self.latest_cbf_result = res
        return res.v, res.w

    def _compute_semantic_proximity(
        self,
        sem_obs: Sequence[Tuple[float, float, float]],
        sem_haz: Sequence[Tuple[float, float, float]],
        outer_reach_m: float = 1.20,
        inner_reach_m: float = 0.65,
        target_xy: Optional[Tuple[float, float]] = None,
    ) -> float:
        """
        Return continuous semantic proximity in [0.0, 1.0] from nearest cached obstacle/hazard
        clearance with forward-hemisphere / receding-object directional attenuation so rear
        objects already behind the robot (e.g., survivor at start of return) do not falsely
        saturate sem_prox and suppress nominal consistency guards.
        """
        max_prox = 0.0
        span = max(1e-6, outer_reach_m - inner_reach_m)
        fx = math.cos(float(self.current_theta))
        fy = math.sin(float(self.current_theta))
        has_tgt = False
        tx_u = 0.0
        ty_u = 0.0
        if target_xy is not None:
            tdx = float(target_xy[0]) - float(self.current_x)
            tdy = float(target_xy[1]) - float(self.current_y)
            td = math.hypot(tdx, tdy)
            if td > 1e-4:
                tx_u = tdx / td
                ty_u = tdy / td
                has_tgt = True
        for items in (sem_obs, sem_haz):
            for ox, oy, rad in items:
                dx = float(ox) - float(self.current_x)
                dy = float(oy) - float(self.current_y)
                dist = math.hypot(dx, dy)
                clearance = dist - float(rad)
                if clearance < outer_reach_m:
                    base_prox = max(0.0, min(1.0, (outer_reach_m - clearance) / span))
                    if clearance <= 0.15 or dist <= 1e-4:
                        dir_w = 1.0
                    else:
                        ux = dx / dist
                        uy = dy / dist
                        cos_hdg = ux * fx + uy * fy
                        if has_tgt:
                            cos_tgt = ux * tx_u + uy * ty_u
                            eff_cos = min(cos_hdg, cos_tgt) if cos_hdg < 0.25 else cos_hdg
                        else:
                            eff_cos = cos_hdg
                        if eff_cos >= 0.0:
                            dir_w = 1.0
                        elif eff_cos <= -0.35:
                            dir_w = 0.0
                        else:
                            dir_w = (eff_cos + 0.35) / 0.35
                    prox = base_prox * dir_w
                    if prox > max_prox:
                        max_prox = prox
        return float(max_prox)

    def _has_nearby_semantic_item(
        self,
        sem_obs: Sequence[Tuple[float, float, float]],
        sem_haz: Sequence[Tuple[float, float, float]],
        reach_m: float = 0.95,
    ) -> bool:
        return self._compute_semantic_proximity(
            sem_obs, sem_haz, outer_reach_m=reach_m, inner_reach_m=max(0.10, reach_m - 0.30)
        ) > 0.0

    def _reset_trial_runtime_state(
        self,
        clear_stack: bool = True,
        clear_sensors: bool = False,
        reset_corr: bool = True,
        await_fresh_odom: bool = False,
    ) -> None:
        """Unified inter-trial / link-restore runtime state reset helper."""
        if getattr(self, "_return_clearance", None) is not None:
            self._return_clearance.reset()
        if getattr(self, '_low_boxes', None) is not None:
            self._low_boxes.reset()
        self.cancel_aruco_docking()
        self.stop_robot()
        get_clock_fn = getattr(self, "get_clock", None)
        if callable(get_clock_fn):
            try:
                self.last_heartbeat_time = get_clock_fn().now()
            except Exception:
                pass

        if await_fresh_odom:
            self.odom_initialized = False
            getattr(self, "_odom_history", collections.deque()).clear()

        effective_reset_corr = bool(reset_corr) and bool(clear_stack)
        if effective_reset_corr:
            scan_pose = getattr(self, "latest_scan_pose", None)
            if scan_pose is not None:
                self.latest_scan_pose = self._odometry_pose(*scan_pose)     # as if it had never been corrected (#139)
            self.corr_x = 0.0
            self.corr_y = 0.0
            self.corr_th = 0.0
            self.scan_match_count = 0
            self.current_x = self.raw_odom_x
            self.current_y = self.raw_odom_y
            self.current_theta = self.raw_odom_theta
            pre_corr = getattr(self, "_pre_disconnect_corrector", None)
            if pre_corr is not None:
                pre_corr.reset()
        route = getattr(self, "_route_localizer", None)
        if route is not None and clear_stack:       # another mission, another way
            route.reset()
        self._home_best, self._home_back, self._home_still = math.inf, 0, 0
        self._doubtful_from = None

        if clear_sensors:
            self.current_gas_level = 0.0
            self.last_gas_time = None
            self.obstacle_detected = False
            self.td3_obstacle_detected = False
            self.latest_raw_ranges = []
            self.latest_scan_pts = None
            self._latest_scan_pts_sensor = None
            self._latest_match_pts = None
            self._latest_map_pts = None
            self._latest_rays = None
            self._sparse_scan_pts = None
            self.latest_scan_spike_ratio = 0.0

        if clear_stack:
            self.waypoint_stack.clear()
            if self.odom_initialized and self._pose_usable():
                self._register_start_pose()
            else:
                # No usable pose to anchor the return on. A link restored while /odom was NaN anchored start_pose at
                # (nan, y): on the next emergency Method A HYBRID published (0.2, 0.65) toward it every tick and
                # proposed_rl crashed in local_planner.step(), and a NaN last_logged_x stopped every later breadcrumb
                # (#50 review 4). Wait for the next usable /odom: cb_odometry() then registers the anchor and the
                # breadcrumb origin. An emergency before that finds the stack empty and hands over to ArUco docking.
                self.odom_initialized = False
                self.start_pose = None
                self.start_scan_pts = None

        self.previous_state = SystemState.INIT
        self.active_target_wp = None
        self.aruco_docking_complete = False
        self.aruco_start_time = None
        self._dock_timed_out = False
        self.td3_avoid_step = 0
        self.fault_reason = "NONE"
        self._link_restored_timer = None
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.actual_v = 0.0
        self.actual_w = 0.0
        self.recovery_step_count = 0
        self._prev_escape_count = 0
        self._rl_cooldown_until = 0.0
        self._rl_lockout_anchor = None
        self._rl_lockout_until = 0.0
        self._prev_front_min = None
        self._prev_front_time = None
        self._prev_alpha_rl = 0.0
        self._dynamic_hold_until = 0.0
        self._dynamic_hold_cooldown_until = 0.0
        self._prev_slip_scan_pts = None
        self._prev_slip_scan_stamp = None
        self._prev_despike_scan = None
        self._last_teleop_rx_sec = None
        self._last_teleop_nonzero = False
        self._icp_done_scan_stamp = None
        self._icp_section_ms_total = 0.0
        self._icp_section_ms_max = 0.0
        self._icp_section_count = 0
        self._icp_section_last_log = 0.0
        self._icp_run_count = 0
        self._icp_skip_count = 0
        self._last_planner_mode = "NORMAL"
        self._last_planner_diag_log_sec = 0.0
        self._start_icp_diag_count = 0
        self.last_icp_stats: Optional[Dict[str, float]] = None
        self.icp_degenerate = False
        self.scan_vel_v = 0.0
        self.scan_vel_w = 0.0
        if clear_stack:
            self.semantic_cache.clear()
            if self.local_planner is not None:
                self.local_planner.reset()
        if self.context_rl_policy is not None:
            self.context_rl_policy.reset()
        if self.dynamic_tracker is not None:
            self.dynamic_tracker.reset()
        if self.cbf_shield is not None:
            self.cbf_shield.reset()
        cross_sched = getattr(self, "crossing_scheduler", None)
        if cross_sched is not None:
            cross_sched.reset()
        self.latest_cbf_result = None
        self.latest_scan_stamp_sec = None
        if getattr(self, "latest_scan_pts", None) is None:
            self.latest_scan_pose = None        # kept with its points: the next waypoint may still store them
        self.latest_dynamic_tracks = []
        self.latest_dynamic_ch3 = None

    def _free_space_ranges(self) -> Any:
        """
        The latest ranges for the tracker: +inf within nine or more silent beams (0.0) side by side.

        Gazebo sends +inf where nothing comes back and the LDS-01 sends 0.0, half of all its beams in our rooms. Read
        as a dropout, it never told the tracker that a place was free: an obstacle that swung to and fro before open
        space was taken for a wall, the robot drove into its way and was dragged along (#151). Nine, because six beams
        are lost with one packet of the LDS-01. Nobody else gets these ranges: the map of the A* planner forgot posts
        and walls that did not answer, and the robot drove into them.
        """
        ranges = np.array(self.latest_raw_ranges, dtype=np.float32)
        silent = ranges == 0.0
        # Fewer than five answers: stray returns from a LiDAR that may be dead
        if len(ranges) < 36 or not silent.any() or np.count_nonzero(ranges > 0.0) < 5:
            return self.latest_raw_ranges
        answers = np.flatnonzero(~silent)
        n = len(ranges)
        # The two beams at either end stay 0.0, and all of them beside something nearer than 0.20 m: what stands
        # closer than the LiDAR can measure is silent too
        after = np.append(answers[1:], answers[0] + n)
        far = ranges >= 0.20            # nor NaN: that is no answer either
        clear = (after - answers > 9) & far[answers] & far[after % n]           # nine silent ones lie between them
        for a, b in zip(answers[clear], after[clear]):
            ranges[np.arange(a + 3, b - 2) % n] = np.inf
        return ranges

    def _tracker_rays(self) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """Keep real beam origins even for an axial sensor while the pose history is filling."""
        rays = getattr(self, "_latest_rays", None)
        if rays is None:
            return None
        if not (getattr(self, "physical_robot", False) or isinstance(rays[1], np.ndarray)
                or rays[2] or getattr(self, "lidar_yaw_rad", 0.0)):
            return None
        angle, x, y = (np.broadcast_to(np.asarray(q, dtype=np.float64), rays[0].shape) for q in rays)
        return angle, x, y

    def _known_scan_pose(self) -> Optional[Tuple[float, float, float]]:
        """Pose of base_link at the latest scan. None when the pose was not usable when that scan came."""
        pose = getattr(self, "latest_scan_pose", None)
        if pose is None or not math.isfinite(pose[2]):
            return None
        return pose if all(abs(q) <= _POSE_ABS_LIMIT_M for q in pose[:2]) else None

    def _register_start_pose(self) -> None:
        """Anchor the return at the current pose: start_pose, with a copy of the latest scan, goes onto the waypoint
        stack, and the breadcrumbs start from it. Both callers run it on an empty stack, so start_pose is its bottom."""
        pts_copy = self.latest_scan_pts.copy() if self.latest_scan_pts is not None else None
        self.start_pose = Waypoint(
            self.current_x, self.current_y, self.current_theta, pts_copy,
            match_pts=getattr(self, "_latest_match_pts", None), scan_pose=self._known_scan_pose(),
        )
        self.start_scan_pts = pts_copy
        self.waypoint_stack.append(self.start_pose)
        self.last_logged_x = self.current_x
        self.last_logged_y = self.current_y
        self.last_logged_theta = self.current_theta

    def cb_reset_episode(self, msg: Bool):
        """Reset inter-trial odometry correction, waypoint stack, and local planner cleanly."""
        if not msg.data:
            return
        self._reset_trial_runtime_state(
            clear_stack=True,
            clear_sensors=True,
            reset_corr=True,
            await_fresh_odom=True,
        )
        self.state = (
            SystemState.NORMAL_TELEOP
            if (self.odom_initialized and self.heartbeat_received_once)
            else SystemState.INIT
        )
        self.get_logger().info(">>> Episode state reset via /recovery/reset_episode. <<<")

    def cb_odometry(self, msg: Odometry):
        if hasattr(self, "_odom_seen_ns"):
            self._odom_seen_ns = self.get_clock().now().nanoseconds
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        # A NaN/inf twist component reads 0.0. It came with a finite pose, so it passed every pose guard and reached
        # the RL history (one NaN frame made the policy output NaN until it left the 16-frame window) and the ICP
        # velocity prior (#50 review 3). 0.0, not the last finite value: the other readers (tracker turn-rate gate,
        # dynamic-hold and legacy alpha gates, head-on closing speed) treated NaN like 0, and a held turn rate kept
        # them switched while the twist stayed NaN (#50 review 4).
        v_meas = float(msg.twist.twist.linear.x)
        w_meas = float(msg.twist.twist.angular.z)
        self.actual_v = v_meas if math.isfinite(v_meas) else 0.0
        self.actual_w = w_meas if math.isfinite(w_meas) else 0.0
        if getattr(self, "cbf_output", None) is not None and math.isfinite(v_meas) and math.isfinite(w_meas):
            self._odom_rx_ns = self.get_clock().now().nanoseconds
        self.raw_odom_x = pos.x
        self.raw_odom_y = pos.y
        self.raw_odom_theta = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
        history = getattr(self, "_odom_history", None)
        last = history[-1] if history else None
        self._remember_odometry(msg)
        if getattr(self, "_route_localizer", None) is not None and last is not None and history:
            self._follow_a_jump(last, history[-1])

        # Apply persistent SE(2) scan matching correction transform
        c_c = math.cos(self.corr_th)
        s_c = math.sin(self.corr_th)
        self.current_x = self.corr_x + self.raw_odom_x * c_c - self.raw_odom_y * s_c
        self.current_y = self.corr_y + self.raw_odom_x * s_c + self.raw_odom_y * c_c
        self.current_theta = normalize_angle(self.raw_odom_theta + self.corr_th)

        if not self.odom_initialized:
            if not self._pose_usable():
                self.get_logger().warn("Ignoring non-finite or out-of-range initial odometry message.")
                return
            self._register_start_pose()
            self.odom_initialized = True
            self.get_logger().info(f"Start Pose Anchor Registered at ({self.current_x:.3f}, {self.current_y:.3f})")

        # In NORMAL_TELEOP state, log waypoints according to delta thresholds. Never an unusable pose: inf passed the
        # distance test (hypot = inf) and left an (inf, nan) breadcrumb on the LIFO stack for good (#50 review 2).
        if self.state == SystemState.NORMAL_TELEOP and self._pose_usable():
            delta_dist = math.hypot(self.current_x - self.last_logged_x, self.current_y - self.last_logged_y)
            delta_angle = abs(normalize_angle(self.current_theta - self.last_logged_theta))
            min_angle_log_dist = min(0.12, 0.5 * float(self.log_dist_th))

            if delta_dist >= self.log_dist_th or (
                delta_angle >= self.log_angle_th and delta_dist >= min_angle_log_dist
            ):
                # Keep the last safe anchor during short contact maneuvers. Bound the
                # gap so sustained travel along a wall still records the route.
                scan_pose = getattr(self, "latest_scan_pose", None)
                if (scan_pose is not None and self.latest_scan_pts is not None and len(self.latest_scan_pts)
                        and delta_dist <= 1.5 * self.log_dist_th
                        and math.hypot(self.current_x - scan_pose[0], self.current_y - scan_pose[1]) < 0.05
                        and abs(normalize_angle(self.current_theta - scan_pose[2])) < 0.25
                        and np.min(np.hypot(self.latest_scan_pts[:, 0], self.latest_scan_pts[:, 1])) < 0.15
                        and self._is_record_los_clear(self.last_logged_x, self.last_logged_y)):
                    return
                # Conservative record-time loop-closure pruning: preserve waypoint_stack[0] (start_pose)
                # and never prune across walls/obstacles.
                pruned_to_idx = self._prune_teleop_loop_closure(self.current_x, self.current_y)
                if pruned_to_idx is not None:
                    self.last_logged_x = self.waypoint_stack[-1].x
                    self.last_logged_y = self.waypoint_stack[-1].y
                    self.last_logged_theta = self.current_theta
                    self.get_logger().info(
                        f"[ODOM LOGGER] Loop-closure pruned stack to #{len(self.waypoint_stack)} "
                        f"(idx={pruned_to_idx}) at ({self.current_x:.2f}, {self.current_y:.2f})"
                    )
                else:
                    wp = Waypoint(
                        self.current_x, self.current_y, self.current_theta, scan_pts=self.latest_scan_pts,
                        match_pts=getattr(self, "_latest_match_pts", None), scan_pose=self._known_scan_pose(),
                    )
                    self.waypoint_stack.append(wp)
                    self.last_logged_x = self.current_x
                    self.last_logged_y = self.current_y
                    self.last_logged_theta = self.current_theta
                    self.get_logger().info(
                        f"[ODOM LOGGER] Recorded Waypoint #{len(self.waypoint_stack)}: "
                        f"x={self.current_x:.2f}, y={self.current_y:.2f}, th={math.degrees(self.current_theta):.1f}° "
                        f"(Scan Points: {len(self.latest_scan_pts) if self.latest_scan_pts is not None else 0})"
                    )
            elif delta_angle >= self.log_angle_th:
                # Pure in-place rotation: advance last_logged_theta only so waypoint_stack[-1].theta
                # remains consistent with its captured scan_pts for ICP scan matching.
                self.last_logged_theta = self.current_theta

    def _is_record_los_clear(self, target_x: float, target_y: float) -> bool:
        """Fail-closed line-of-sight check to a candidate loop-closure waypoint using grid and/or LiDAR."""
        dx = float(target_x) - float(self.current_x)
        dy = float(target_y) - float(self.current_y)
        dist = math.hypot(dx, dy)

        lp = getattr(self, "local_planner", None)
        has_grid = lp is not None and getattr(lp.grid, "initialized", False)
        scan_pts = getattr(self, "latest_scan_pts", None)
        has_scan = scan_pts is not None and len(scan_pts) > 0
        scan_pose = getattr(self, "latest_scan_pose", None)
        if has_scan and scan_pose is not None:
            if math.hypot(
                float(scan_pose[0]) - float(self.current_x), float(scan_pose[1]) - float(self.current_y)
            ) > 0.15:
                has_scan = False
            elif len(scan_pose) >= 3 and abs(normalize_angle(float(scan_pose[2]) - float(self.current_theta))) > 0.25:
                has_scan = False

        # Fail-closed when neither occupancy grid nor LiDAR scan evidence is available
        if not has_grid and not has_scan:
            return False

        # 1. Local occupancy grid check: reject if segment exits bounds or any cell/8-neighbor has occ >= 0.35
        grid_observed = has_grid
        if has_grid and lp is not None:
            grid = lp.grid
            steps = max(3, int(math.ceil(dist / max(0.02, 0.5 * grid.res))))
            for s in range(1, steps + 1):
                t = s / float(steps)
                ix, iy = grid.world_to_grid(self.current_x + t * dx, self.current_y + t * dy)
                if not grid.in_bounds(ix, iy):
                    return False
                grid_observed = grid_observed and grid.observed_free[ix, iy] > 0.25
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        nx, ny = ix + di, iy + dj
                        if not grid.in_bounds(nx, ny):
                            return False
                        if float(grid.occ[nx, ny]) >= 0.35:
                            return False

        # 2. Current LiDAR scan check in robot frame along bearing to target
        if has_scan:
            pts = np.asarray(scan_pts, dtype=np.float32)
            bearing = normalize_angle(math.atan2(dy, dx) - float(self.current_theta))
            angs = np.arctan2(pts[:, 1], pts[:, 0])
            ang_diff = np.abs(normalize_angles(angs - bearing))
            in_cone = ang_diff <= math.radians(12.0)
            if np.any(in_cone):
                r_cone = np.hypot(pts[in_cone, 0], pts[in_cone, 1])
                if float(np.min(r_cone)) < (dist - 0.02):
                    return False
            elif not grid_observed:
                # Neither mapped free space nor a hit in the cone: require an open raw ray.
                raw_ranges = getattr(self, "latest_raw_ranges", None)
                if raw_ranges is None or len(raw_ranges) == 0:
                    return False
                n_r = len(raw_ranges)
                a_min = float(getattr(self, "latest_scan_angle_min", 0.0))
                a_inc_raw = getattr(self, "latest_scan_angle_increment", None)
                a_inc = (
                    float(a_inc_raw) if a_inc_raw is not None and float(a_inc_raw) != 0.0
                    else 2.0 * math.pi / float(max(1, n_r))
                )
                r_arr = np.asarray(raw_ranges, dtype=np.float32)
                r_angs = a_min + np.arange(n_r, dtype=np.float32) * a_inc
                cone_raw = np.abs(normalize_angles(r_angs - bearing)) <= math.radians(12.0)
                if not np.any(cone_raw):
                    return False
                rc_vals = r_arr[cone_raw]
                # Require at least one confirmed open/far ray (inf or > dist) and no close obstacle return
                close_hit = np.isfinite(rc_vals) & (rc_vals > 0.0) & (rc_vals < (dist - 0.02))
                open_ray = np.isposinf(rc_vals) | (np.isfinite(rc_vals) & (rc_vals >= dist))
                if np.any(close_hit) or not np.any(open_ray):
                    return False

        return bool(has_scan or grid_observed)

    def _prune_teleop_loop_closure(
        self,
        rx: float,
        ry: float,
        loop_radius_m: float = 0.35,
        min_loop_len: int = 3,
    ) -> Optional[int]:
        """Prune tangled teleop loops when returning near an earlier visible waypoint; never pops index 0."""
        n_stack = len(self.waypoint_stack)
        # An immediate out-and-back may have only one intervening breadcrumb.
        if n_stack >= 2:
            previous = self.waypoint_stack[-2]
            if previous.distance_to(rx, ry) < 0.10 and self._is_record_los_clear(previous.x, previous.y):
                self.waypoint_stack.pop()
                return n_stack - 2
        if n_stack <= min_loop_len:
            return None
        search_end = n_stack - min_loop_len
        for idx in range(search_end):
            wp = self.waypoint_stack[idx]
            if wp.distance_to(rx, ry) <= loop_radius_m and self._is_record_los_clear(wp.x, wp.y):
                while len(self.waypoint_stack) - 1 > idx:
                    self.waypoint_stack.pop()
                return idx
        return None

    def cb_heartbeat(self, msg: Header):
        self.last_heartbeat_time = self.get_clock().now()
        if not self.heartbeat_received_once:
            self.heartbeat_received_once = True
            self.get_logger().info("First Heartbeat packet received from Host PC.")

    def cb_gas(self, msg: Float32):
        self.current_gas_level = float(msg.data)
        self.last_gas_time = self.get_clock().now()
        if self.current_gas_level >= self.gas_threshold and self.odom_initialized and self._pose_usable():
            self.semantic_cache.record_local_gas_hazard(
                x=self.current_x,
                y=self.current_y,
                gas_level=self.current_gas_level,
            )

    @staticmethod
    def _despike_lidar_ranges(
        ranges: np.ndarray,
        prev_ranges: Optional[np.ndarray] = None,
        dt_s: Optional[float] = None,
    ) -> np.ndarray:
        """
        Phase 2-B Layer-0 Spatio-Temporal Angular-Cluster Continuity Filter:
        Removes isolated 1-2 ray airborne smoke/dust backscatter spikes (< 2.2m)
        that lack spatial support (< 3 agreeing rays within +/-3 deg window),
        while preserving solid obstacles and ultra-close positive returns (0 < r < 0.10 -> 0.12).

        With a previous raw scan (prev_ranges) and a valid dt_s in (0, DESPIKE_MAX_SCAN_DT_S], a candidate spike
        below DESPIKE_PROTECT_RANGE_M whose +/-3 deg window holds a previous-scan return within
        DESPIKE_TEMPORAL_SUPPORT_TOL_M is preserved: a thin obstacle seen on consecutive scans (chair leg,
        backpack) survives, while a single-frame spike without previous support is still replaced by the
        background percentile. Without prev_ranges the output is bit-identical to the spatial-only filter.
        """
        n = len(ranges)
        if n < 7:
            return ranges
        pos_close = np.isfinite(ranges) & (ranges > 0.0) & (ranges < 0.10)
        clean = np.where(
            np.isfinite(ranges) & (ranges >= 0.10),
            ranges,
            np.where(pos_close, 0.12, 3.5),
        ).astype(np.float32)
        # Build 7-ray circular neighborhood matrix (7, N)
        # Row k is np.roll(clean, k - 3), sliced from a copy padded with the 3 rays from the other end on each side:
        # np.roll took about half of this filter's time.
        padded = np.concatenate((clean[-3:], clean, clean[:3]))
        neighbors = np.stack([padded[3 - shift:3 - shift + n] for shift in range(-3, 4)], axis=0)
        close_count = np.sum(np.abs(neighbors - clean[None, :]) < 0.24, axis=0)
        spike_mask = (clean < 2.20) & (close_count < 3) & (~pos_close) & np.isfinite(ranges) & (ranges > 0.0)
        if (
            prev_ranges is not None
            and len(prev_ranges) == n
            and dt_s is not None
            and 0.0 < dt_s <= DESPIKE_MAX_SCAN_DT_S
        ):
            # Temporal support: the same ray's previous-scan return inside the wrapped +/-3 ray window.
            prev_pos = np.isfinite(prev_ranges) & (prev_ranges > 0.0)
            prev_filled = np.where(prev_pos, prev_ranges, np.inf).astype(np.float32)
            ppadded = np.concatenate((prev_filled[-3:], prev_filled, prev_filled[:3]))
            prev_win = np.stack([ppadded[3 - shift:3 - shift + n] for shift in range(-3, 4)], axis=0)
            temporal_support = np.min(np.abs(prev_win - ranges[None, :]), axis=0) <= DESPIKE_TEMPORAL_SUPPORT_TOL_M
            temporal_keep = (
                temporal_support
                & (ranges < DESPIKE_PROTECT_RANGE_M)
                & np.isfinite(ranges)
                & (ranges > 0.0)
            )
            spike_mask &= ~temporal_keep
        if np.any(spike_mask):
            bg_val = np.percentile(neighbors, 75, axis=0).astype(np.float32)
            out = ranges.copy()
            out[spike_mask] = bg_val[spike_mask]
            return out
        return ranges

    def _scan_stamp_seconds(self, msg: LaserScan) -> Optional[float]:
        """Scan stamp in seconds: header stamp first, wall clock fallback, None when neither is available."""
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        if stamp is not None and (int(getattr(stamp, 'sec', 0)) != 0 or int(getattr(stamp, 'nanosec', 0)) != 0):
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9
        try:
            return self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            return None

    def _follow_a_jump(self, last: Tuple[float, float, float, float], now: Tuple[float, float, float, float]) -> None:
        """An odometry node that started again counts from zero, and an encoder can jump by metres. The robot is where
        it was: the correction takes the jump, before a waypoint or a command can use the pose."""
        loc = self._route_localizer
        assert loc is not None
        if not loc.jumped(last[1:], now[1:], max(now[0] - last[0], 0.0)):
            return
        c, s = math.cos(self.corr_th), math.sin(self.corr_th)
        x, y = self.corr_x + last[1] * c - last[2] * s, self.corr_y + last[1] * s + last[2] * c
        th = normalize_angle(last[3] + self.corr_th)
        self.corr_th = normalize_angle(th - now[3])
        c, s = math.cos(self.corr_th), math.sin(self.corr_th)
        self.corr_x, self.corr_y = x - (now[1] * c - now[2] * s), y - (now[1] * s + now[2] * c)
        if self.state == SystemState.INIT:
            # A heartbeat can enable teleop before the next scan gets to clear this pre-mission jump.
            loc.start_from(now[1:], (x, y, th), now[0])
        else:
            loc.rebase(last[1:], now[1:])
        if getattr(self, '_low_boxes', None) is not None:
            self._low_boxes.reset()
        self._odom_history.clear()      # nothing may be interpolated across the jump
        self._odom_history.append(now)
        self.get_logger().warn(
            f"[ROUTE] The odometry jumped from ({last[1]:.2f}, {last[2]:.2f}, {math.degrees(last[3]):.0f} deg) to "
            f"({now[1]:.2f}, {now[2]:.2f}, {math.degrees(now[3]):.0f} deg); the robot stays where it was."
        )

    def _remember_odometry(self, msg: Odometry) -> None:
        """Keep the last odometry poses with their stamps, for _beam_rays()."""
        history = getattr(self, "_odom_history", None)
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        pose = (self.raw_odom_x, self.raw_odom_y, self.raw_odom_theta)
        if history is None or stamp is None or not all(math.isfinite(q) for q in pose):
            return
        t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if history and t < history[-1][0]:      # a clock that started again: another drive, maybe another origin
            history.clear()
            if getattr(self, '_low_boxes', None) is not None:
                self._low_boxes.reset()
        elif history and t == history[-1][0]:
            history.pop()
        history.append((t, *pose))

    def _beam_rays(self, angles: np.ndarray, stamp_s: Optional[float], beam_s: float) -> Tuple[Any, Any, Any]:
        """Direction and origin (angle, x, y) of every beam, in base_link at the last odometry, as latest_scan_pose.

        The LDS-01 takes 0.2 s for a turn, 6 deg of the robot's own turning at 0.55 rad/s. Its driver reads the whole
        turn, stamps it after that, and fills ranges from the last element to the first: beam k was taken
        k * time_increment BEFORE the stamp, the reverse of the definition of LaserScan. On the real robot this order
        brought the heading of a match from 2.4 to 0.6 deg rms while turning; the defined order made it 4.2 (#140).
        Simulated scans are taken at once (time_increment 0): their beams start at one point, given as two numbers. The
        same goes for a scan that the odometry does not cover.
        """
        x0 = float(getattr(self, "pre_disconnect_scan_offset_x_m", DEFAULT_LIDAR_OFFSET_X))
        y0 = float(getattr(self, "lidar_offset_y_m", 0.0))
        yaw = float(getattr(self, "lidar_yaw_rad", 0.0))
        fixed = (angles + np.float32(yaw) if yaw else angles, x0, y0)
        history = getattr(self, "_odom_history", None)
        if not getattr(self, "enable_lds01_scan_deskew", False) or not history or stamp_s is None:
            return fixed
        if not (0.0 < beam_s <= 0.01):
            return fixed
        when = stamp_s - np.arange(len(angles)) * beam_s
        rows = np.array(history)
        t = rows[max(0, int(np.searchsorted(rows[:, 0], when.min(), side="right")) - 1):, 0]
        x, y, th = rows[-len(t):, 1:].T
        if len(t) < 2 or t[0] > when.min() or when.max() - t[-1] > 0.15 or np.diff(t).max() > 0.15:
            return fixed
        th, dt = np.unwrap(th), np.diff(t)
        if (np.hypot(np.diff(x), np.diff(y)) > 1.0 * dt).any() or (np.abs(np.diff(th)) > 5.0 * dt).any():
            return fixed        # faster than this robot can be: the odometry was set anew or is wrong
        ahead = np.maximum(0.0, when - t[-1]) / dt[-1]      # beams after the last odometry: same motion on
        bx, by, bth = (np.interp(when, t, q) + ahead * (q[-1] - q[-2]) for q in (x, y, th))
        dx = bx + np.cos(bth) * x0 - np.sin(bth) * y0 - x[-1]
        dy = by + np.sin(bth) * x0 + np.cos(bth) * y0 - y[-1]
        c, s = math.cos(th[-1]), math.sin(th[-1])
        return angles + yaw + bth - th[-1], c * dx + s * dy, -s * dx + c * dy

    @staticmethod
    def _ray_points(ranges: np.ndarray, rays: Tuple[Any, Any, Any], beams: np.ndarray) -> np.ndarray:
        """Where the given beams ended, in the frame of rays."""
        angle, x, y = rays[0][beams], *(q[beams] if isinstance(q, np.ndarray) else q for q in rays[1:])
        return np.column_stack((ranges[beams] * np.cos(angle) + x, ranges[beams] * np.sin(angle) + y))

    def _map_scan(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Tuple[float, float]]:
        """The latest scan for the grid map, in base_link as it stands now: points, directions of all beams, the LiDAR.

        The map is drawn at every tick and a scan is up to 0.2 s old then. Put at the pose of the tick as if it had just
        been taken, every third wall point was more than two cells off while the real robot turned (#141).
        """
        pts, rays = getattr(self, "_latest_map_pts", None), getattr(self, "_latest_rays", None)
        pose = self._known_scan_pose()
        if rays is None:
            return self.latest_scan_pts, None, (0.0, 0.0)
        if pose is None:
            return None, None, (0.0, 0.0)
        turned = normalize_angle(pose[2] - self.current_theta)
        dx, dy = pose[0] - self.current_x, pose[1] - self.current_y
        c0, s0, c, s = math.cos(self.current_theta), math.sin(self.current_theta), math.cos(turned), math.sin(turned)
        mx, my = c0 * dx + s0 * dy, -s0 * dx + c0 * dy
        x0, y0 = float(np.mean(rays[1])), float(np.mean(rays[2]))       # it moves by 4 cm at the most during a turn
        lidar = (mx + c * x0 - s * y0, my + s * x0 + c * y0)
        if pts is not None:
            pts = np.column_stack((mx + c * pts[:, 0] - s * pts[:, 1], my + s * pts[:, 0] + c * pts[:, 1]))
        return pts, rays[0] + turned, lidar

    def cb_scan(self, msg: LaserScan):
        """
        1. Fast vectorized obstacle detection within forward +/- lidar_fov.
        2. Cartesian point extraction for 2D LiDAR Scan Matching odometry correction.
        """
        if not msg.ranges:
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        # REP 117 (#57): a finite return beyond range_max is out of range, the same as no return within range, which
        # Gazebo sends as +inf. The LDS-01 driver passes such readings unclamped (up to 65.535 m). 0.0 (the LDS-01's no
        # return) and returns below range_min stay: the masks below and the policies keep them as a dropout and as an
        # ultra-close obstacle on purpose. Only the tracker reads them otherwise (_free_space_ranges). The
        # smoke model below lands on the same rays with the same values either way.
        limits = scan_range_limits(msg)
        if limits is not None:
            ranges[ranges > np.float32(limits[1])] = np.inf
        self._scan_tick_seq += 1

        # Spatio-temporal despike support: snapshot the pre-smoke raw scan plus the stamp for the next cb_scan.
        # The smoke simulation below fabricates transient single-tick spikes; a pre-smoke snapshot leaves them
        # temporally unsupported, so they are still despiked exactly as before this filter gained temporal support.
        stamp_s = self._scan_stamp_seconds(msg)
        prev_despike_scan = None
        if self.enable_lidar_despike:
            prev_despike_scan = self._prev_despike_scan
            self._prev_despike_scan = (ranges.copy(), stamp_s)

        # Simulate fire-smoke / airborne dust LiDAR backscatter & dropout during emergency return
        if (
            self.smoke_lidar_noise_prob > 0.0
            and self.state not in (SystemState.INIT, SystemState.NORMAL_TELEOP)
        ):
            rng = np.random.default_rng(20261115 + self._scan_tick_seq * 131)
            n_rays = len(ranges)
            # Isolated single-ray backscatter spikes separated by >= 6 deg
            n_spikes = max(4, int(round(n_rays * self.smoke_lidar_noise_prob * 0.5)))
            base_idx = int(rng.integers(0, 6))
            stride = max(6, n_rays // max(1, n_spikes))
            spike_indices = (base_idx + np.arange(0, n_rays, stride)) % n_rays
            spike_dists = rng.uniform(0.18, 0.68, size=len(spike_indices)).astype(np.float32)
            ranges[spike_indices] = np.minimum(ranges[spike_indices], spike_dists)
            # Beam attenuation dropouts (~6%)
            drop_mask = rng.random(n_rays) < 0.06
            drop_mask[spike_indices] = False
            ranges[drop_mask] = np.inf

        if self.enable_lidar_despike:
            raw_pre_despike = ranges
            prev_ranges = None
            dt_s = None
            if prev_despike_scan is not None and stamp_s is not None:
                prev_ranges, prev_stamp_s = prev_despike_scan
                if prev_stamp_s is not None:
                    dt_s = stamp_s - prev_stamp_s
            ranges = self._despike_lidar_ranges(ranges, prev_ranges=prev_ranges, dt_s=dt_s)
            diff_mask = np.isfinite(raw_pre_despike) & (raw_pre_despike > 0.0) & (
                (~np.isfinite(ranges)) | (np.abs(ranges - raw_pre_despike) > 1e-3)
            )
            self.latest_scan_spike_ratio = float(np.count_nonzero(diff_mask)) / float(max(1, len(ranges)))
        else:
            self.latest_scan_spike_ratio = 0.0

        self.latest_raw_ranges = list(ranges)
        beam_s = float(getattr(msg, "time_increment", 0.0))
        in_turn = getattr(self, "enable_lds01_scan_deskew", False) and 0.0 < beam_s <= 0.01
        self._latest_beam_s = beam_s if in_turn else 0.0
        # Never the pose of an earlier scan. While the odometry is out the scan is from nowhere: NaN, which the tracker
        # counts as a missed scan (#50) and _known_scan_pose() refuses.
        self.latest_scan_pose = (
            None if not self.odom_initialized
            else (math.nan, math.nan, math.nan) if self._odometry_is_old()
            else (self.current_x, self.current_y, self.current_theta)
        )
        self.latest_scan_stamp_sec = stamp_s
        self.latest_scan_time_s = float(getattr(msg, 'scan_time', 0.0))
        self.latest_scan_angle_min = float(getattr(msg, 'angle_min', 0.0))
        ang_inc = float(getattr(msg, 'angle_increment', 0.0))
        if len(ranges) >= 2 and ang_inc == 0.0:
            self.latest_scan_angle_increment = 0.0
        else:
            self.latest_scan_angle_increment = ang_inc if ang_inc != 0.0 else None
        if not self._scan_angles_finite():
            # Keep the unusable angle metadata: the CBF fails safe to (0, 0), and control_loop() stops every
            # backtracking path and skips the RL warm-up (_scan_angles_finite) until the next valid scan. The flags
            # keep any other reader conservative (#50, #58).
            self.latest_scan_pts = None
            self._latest_scan_pts_sensor = None
            self._latest_match_pts = None
            self._latest_map_pts = None
            self._latest_rays = None
            self._sparse_scan_pts = None
            self.obstacle_detected = True
            self.td3_obstacle_detected = True
            return
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        # Preserve positive ultra-close returns (0 < r < lidar_min_dist -> lidar_min_dist) while excluding 0.0 dropouts
        eff_ranges = np.where(
            np.isfinite(ranges) & (ranges > 0.0) & (ranges < self.lidar_min_dist),
            np.float32(self.lidar_min_dist),
            ranges,
        )

        # 1. Forward obstacle check
        norm_angles = normalize_angles(angles).astype(np.float32)
        fwd_mask = ((np.abs(norm_angles) <= self.lidar_fov) &
                    (eff_ranges >= self.lidar_min_dist) & (eff_ranges <= self.lidar_danger_dist) &
                    np.isfinite(eff_ranges))
        self.obstacle_detected = bool(np.any(fwd_mask))

        td3_mask = ((np.abs(norm_angles) <= self.lidar_fov) &
                    (eff_ranges >= self.lidar_min_dist) & (eff_ranges <= self.td3_clearance_dist) &
                    np.isfinite(eff_ranges))
        self.td3_obstacle_detected = bool(np.any(td3_mask))

        # 2. Extract 2D Cartesian scan points (downsample step=2 for fast ~180 points)
        sub_ranges = eff_ranges[::2]
        sub_angles = norm_angles[::2]
        valid_mask = (sub_ranges >= self.lidar_min_dist) & (sub_ranges <= 3.5) & np.isfinite(sub_ranges)

        # Where the beams end, for the map and the tracker. Fewer than 20 points are no scan to match or to log, but
        # one of them may be a chair leg right in front of the robot: every beam counts as an obstacle (#143).
        full_mask = (eff_ranges >= self.lidar_min_dist) & (eff_ranges <= 3.5) & np.isfinite(eff_ranges)
        self._scan_is_empty = not np.any(full_mask)
        dense = int(np.sum(valid_mask)) >= 20
        seen = 2 * np.flatnonzero(valid_mask) if dense else np.flatnonzero(full_mask)
        rays = self._beam_rays(norm_angles, stamp_s, float(getattr(msg, "time_increment", 0.0)))
        self._latest_rays = rays
        self._latest_map_pts = self._ray_points(eff_ranges, rays, seen) if len(seen) else None
        self._sparse_scan_pts = (
            None if dense or not len(seen)
            else self._ray_points(eff_ranges, (norm_angles, 0.0, 0.0), seen).astype(np.float32)
        )

        route = getattr(self, "_route_localizer", None)
        if route is not None and stamp_s is not None:
            if self.odom_initialized and self._pose_usable() and not self._odometry_is_old():
                own = np.flatnonzero(full_mask & (ranges >= self.lidar_min_dist))     # not those moved out to it
                self._localize_on_route(self._ray_points(ranges, rays, own), stamp_s)

        if dense:
            r_valid = sub_ranges[valid_mask]
            a_valid = sub_angles[valid_mask]
            cur_pts_sensor = np.column_stack(
                (r_valid * np.cos(a_valid), r_valid * np.sin(a_valid))
            ).astype(np.float32)
            self._latest_scan_pts_sensor = cur_pts_sensor
            if getattr(self, "apply_lidar_offset_to_return_pipeline", False):
                cur_pts = cur_pts_sensor.copy()
                cur_pts[:, 0] += float(getattr(self, "pre_disconnect_scan_offset_x_m", DEFAULT_LIDAR_OFFSET_X))
            else:
                cur_pts = cur_pts_sensor
            if (self.enable_lidar_slip_residual and self._prev_slip_scan_pts is not None
                    and self._prev_slip_scan_stamp is not None and self.latest_scan_stamp_sec is not None):
                dt_scan = self.latest_scan_stamp_sec - self._prev_slip_scan_stamp
                v_s, w_s, is_deg = estimate_scan_velocity_icp(
                    self._prev_slip_scan_pts,
                    cur_pts,
                    dt_scan,
                    prev_vw=(self.actual_v, self.actual_w),
                )
                self.scan_vel_v = v_s
                self.scan_vel_w = w_s
                self.icp_degenerate = is_deg
            self._prev_slip_scan_pts = cur_pts.copy()
            self._prev_slip_scan_stamp = self.latest_scan_stamp_sec
            self.latest_scan_pts = cur_pts
            # Every beam, not the [::2] subset: at half density distant walls lose their surface normals. The corrected
            # pose is base_link's, so the points must be too: matched in the sensor frame, turning on the spot shifts
            # the pose by up to twice the offset (#109, #139).
            full_pts = self._ray_points(eff_ranges, rays, np.flatnonzero(full_mask))
            self._latest_match_pts = full_pts

            run_keyframe_icp = (
                (
                    self.state == SystemState.NORMAL_TELEOP
                    and getattr(self, "enable_pre_disconnect_scan_matching", False)
                )
                or (
                    self.state in (
                        SystemState.BACKTRACKING_ROTATE,
                        SystemState.BACKTRACKING_TRANSLATE,
                        SystemState.BACKTRACKING_HYBRID,
                        SystemState.LOCAL_TD3_AVOIDANCE,
                        SystemState.OBSTACLE_HOLD,
                    )
                    and getattr(self, "enable_return_keyframe_scan_matching", False)
                )
            )
            if (
                route is None
                and run_keyframe_icp
                and self.odom_initialized
                and self._pose_usable()
            ):
                pre_corr = getattr(self, "_pre_disconnect_corrector", None)
                if pre_corr is None:
                    pre_corr = KeyframeScanOdometryCorrector()
                    self._pre_disconnect_corrector = pre_corr
                old_corr = (self.corr_x, self.corr_y, self.corr_th)
                if self.state != SystemState.NORMAL_TELEOP and getattr(self, "latest_dynamic_tracks", None):
                    c_th = math.cos(self.current_theta)
                    s_th = math.sin(self.current_theta)
                    static_keep = np.ones(len(full_pts), dtype=bool)
                    for trk in self.latest_dynamic_tracks:
                        if getattr(trk, "is_confirmed", False):
                            tdx = trk.x - self.current_x
                            tdy = trk.y - self.current_y
                            tx_r = c_th * tdx + s_th * tdy
                            ty_r = -s_th * tdx + c_th * tdy
                            r_mask = float(getattr(trk, "radius", 0.2)) + 0.20
                            dist_sq = (full_pts[:, 0] - tx_r) ** 2 + (full_pts[:, 1] - ty_r) ** 2
                            static_keep &= dist_sq > (r_mask * r_mask)
                    full_pts = full_pts[static_keep]        # too few left: update() leaves the pose alone
                ex, ey, eth, updated = pre_corr.update(
                    self.raw_odom_x,
                    self.raw_odom_y,
                    self.raw_odom_theta,
                    full_pts,
                    spike_ratio=float(getattr(self, "latest_scan_spike_ratio", 0.0)),
                )
                if updated:
                    self.corr_x = pre_corr.corr_x
                    self.corr_y = pre_corr.corr_y
                    self.corr_th = pre_corr.corr_th
                    self.current_x = ex
                    self.current_y = ey
                    self.current_theta = eth
                    self.latest_scan_pose = (ex, ey, eth)
                    new_corr = (self.corr_x, self.corr_y, self.corr_th)
                    tracker = getattr(self, "dynamic_tracker", None)
                    if tracker is not None:
                        tracker.sync_icp_correction(old_corr, new_corr)
                    shield = getattr(self, "cbf_shield", None)
                    if shield is not None:
                        shield.sync_icp_correction(old_corr, new_corr)
                    sem_cache = getattr(self, "semantic_cache", None)
                    if sem_cache is not None:
                        sem_cache.sync_icp_correction(old_corr, new_corr)
                    lp = getattr(self, "local_planner", None)
                    if lp is not None and hasattr(lp, "sync_icp_correction"):
                        lp.sync_icp_correction(old_corr, new_corr)
                    cross_sched = getattr(self, "crossing_scheduler", None)
                    if cross_sched is not None and hasattr(cross_sched, "sync_icp_correction"):
                        cross_sched.sync_icp_correction(old_corr, new_corr)
                    self.scan_match_count = getattr(self, "scan_match_count", 0) + 1

            # The start is matched against the first scan with a known pose. One that came before the first odometry has
            # none, and may even show the place the robot was put away from: it only fills in until the next scan.
            start, seen_from = getattr(self, "start_pose", None), self._known_scan_pose()
            if self.odom_initialized and (
                self.start_scan_pts is None
                or (start is not None and start.scan_pose is None and seen_from is not None)
            ):
                self.start_scan_pts = self.latest_scan_pts.copy()
                if start is not None and (start.scan_pts is None or start.scan_pose is None):
                    start.scan_pts = self.start_scan_pts
                    start.match_pts = self._latest_match_pts
                    start.scan_pose = seen_from
        else:
            # Invalidate stale scan points so old scans never stamp ghost obstacles at a new pose
            self.latest_scan_pts = None
            self._latest_scan_pts_sensor = None
            self._latest_match_pts = None

    def _localize_on_route(self, pts: np.ndarray, stamp_s: float) -> None:
        """Phase 5: this scan against those of the way out. The pose then follows the odometry until the next scan."""
        loc = self._route_localizer
        assert loc is not None
        raw = (self.raw_odom_x, self.raw_odom_y, self.raw_odom_theta)
        before = (self.current_x, self.current_y, self.current_theta)
        if loc.raw is None or self.state == SystemState.INIT:       # the way begins when the robot may be driven
            loc.start_from(raw, before, stamp_s)
            if self.state == SystemState.INIT:
                return
        # What moves is no landmark
        c, s = math.cos(before[2]), math.sin(before[2])
        for trk in getattr(self, "latest_dynamic_tracks", None) or ():
            if getattr(trk, "is_confirmed", False):
                dx, dy = trk.x - before[0], trk.y - before[1]
                off = np.hypot(pts[:, 0] - (c * dx + s * dy), pts[:, 1] - (-s * dx + c * dy))
                pts = pts[off > float(getattr(trk, "radius", 0.2)) + 0.20]
        old_corr = (self.corr_x, self.corr_y, self.corr_th)
        doubtful = loc.doubtful
        used = loc.update(stamp_s, raw, pts, self.state == SystemState.NORMAL_TELEOP)
        x, y, th = loc.pose
        self.corr_th = normalize_angle(th - raw[2])
        c, s = math.cos(self.corr_th), math.sin(self.corr_th)
        self.corr_x, self.corr_y = x - (raw[0] * c - raw[1] * s), y - (raw[0] * s + raw[1] * c)
        self.current_x, self.current_y, self.current_theta = x, y, th
        self.latest_scan_pose = (x, y, th)
        self._forget_doubtful_waypoints(doubtful)
        # Tracks, and what the shield remembers in its blind spots, are where the robot saw them, so they move with its
        # pose, however little. Objects of the semantic map were put on the route when they were seen, and stay there.
        # The map follows only when the robot turns out to be somewhere else, by half a cell or more anywhere in view:
        # what it holds was put where it belongs as long as the pose was right.
        new_corr = (self.corr_x, self.corr_y, self.corr_th)
        moved = math.hypot(x - before[0], y - before[1]) + 3.5 * abs(normalize_angle(th - before[2]))
        parts = ["dynamic_tracker", "cbf_shield", "crossing_scheduler"]
        if moved >= 0.5 * float(getattr(self, "local_grid_res_m", 0.05)):
            parts.append("local_planner")
        for part in parts:
            obj = getattr(self, part, None)
            if obj is not None and hasattr(obj, "sync_icp_correction"):
                obj.sync_icp_correction(old_corr, new_corr)
        self.scan_match_count += int(used)
        if loc.misses == 3 or self.scan_match_count % 50 == 1:
            m = loc.last
            self.get_logger().info(
                f"[ROUTE] pose=({x:.2f}, {y:.2f}, {math.degrees(th):.1f} deg) anchors={len(loc.anchors)} "
                + (f"share={m.share:.2f} rms={m.rms * 1000:.0f} mm " if m is not None else f"{loc.reason} ")
                + f"misses={loc.misses} gyro={loc.x[3] * 100:+.2f} % wheels={loc.x[4] * 100:+.2f} %"
            )

    def _forget_doubtful_waypoints(self, before: Optional[int]) -> None:
        """Breadcrumbs of wheels that spun on the spot lead nowhere: they go together with the anchors taken there."""
        loc = self._route_localizer
        assert loc is not None
        if before is None and loc.doubtful is not None:
            self._doubtful_from = len(self.waypoint_stack)
        elif before is not None and loc.doubtful is None:
            if self._doubtful_from is not None and len(loc.anchors) <= before:
                while len(self.waypoint_stack) > max(1, self._doubtful_from):
                    self.waypoint_stack.pop()
                if self.waypoint_stack:
                    top = self.waypoint_stack[-1]
                    self.last_logged_x, self.last_logged_y, self.last_logged_theta = top.x, top.y, top.theta
            self._doubtful_from = None

    def _home_unconfirmed(self) -> bool:
        loc = getattr(self, "_route_localizer", None)
        return loc is not None and not loc.sure_of_home and self.start_pose is not None and (
            self.start_pose.distance_to(self.current_x, self.current_y) <= self.wp_reach_radius
        )

    def _home_reached(self, dist: float) -> bool:
        """At the start? Anywhere within the arrival radius, or with the route localizer as near as the robot gets: at
        2 cm, or within 10 cm when it moves away again or has come no nearer for 1.5 s."""
        route = getattr(self, "_route_localizer", None)
        if route is None or dist > self.wp_reach_radius:
            if dist > 2.0 * self.wp_reach_radius:
                self._home_best, self._home_back, self._home_still = math.inf, 0, 0
            return dist <= self.wp_reach_radius
        if not route.sure_of_home:      # by guesswork at the start is not at the start
            return False
        if dist <= 0.02:
            return True
        self._home_back = self._home_back + 1 if dist > self._home_best + 0.015 else 0
        self._home_still = 0 if dist < self._home_best - 0.005 else self._home_still + 1
        self._home_best = min(self._home_best, dist)
        near = min(self.wp_reach_radius, 0.10)
        return (self._home_best <= near and self._home_back >= 2) or (dist <= near and self._home_still >= 15)

    def cb_remote_teleop(self, msg: Twist):
        # Forward remote teleop to robot motors ONLY in normal teleop mode
        if self.state == SystemState.NORMAL_TELEOP:
            v = float(msg.linear.x)
            w = float(msg.angular.z)
            other_finite = (
                math.isfinite(float(getattr(msg.linear, 'y', 0.0)))
                and math.isfinite(float(getattr(msg.linear, 'z', 0.0)))
                and math.isfinite(float(getattr(msg.angular, 'x', 0.0)))
                and math.isfinite(float(getattr(msg.angular, 'y', 0.0)))
            )
            if not (math.isfinite(v) and math.isfinite(w) and other_finite):
                self.last_cmd_v = 0.0
                self.last_cmd_w = 0.0
                self.pub_cmd_vel.publish(Twist())
                return
            self.last_cmd_v = v
            self.last_cmd_w = w
            try:
                rx_sec = self.get_clock().now().nanoseconds * 1e-9
            except Exception:
                rx_sec = None
            if rx_sec is not None:
                self._last_teleop_rx_sec = rx_sec
                self._last_teleop_nonzero = (abs(v) > 1e-4 or abs(w) > 1e-4)
            self.publish_cmd_vel_safe(msg)

    def cb_dock_complete(self, msg: Bool):
        if not msg.data:
            return
        if self.state not in (SystemState.ARUCO_DOCKING, SystemState.HANDOVER_TO_ARUCO):
            self.get_logger().info(
                f"Ignoring stale /aruco/dock_complete while in state {self.state}."
            )
            return
        loc = getattr(self, "_route_localizer", None)
        if loc is not None:
            # aruco_docking publishes True both on convergence and when its marker search expires.
            # The handover perimeter is wider than the arrival radius, so True alone cannot finish the return.
            now = self.get_clock().now().nanoseconds * 1e-9
            if (self.state != SystemState.ARUCO_DOCKING or not loc.sure_of_home or not self._pose_usable()
                    or loc.time is None or now - loc.time > SCAN_STALE_TIMEOUT_S or self.start_pose is None
                    or self.start_pose.distance_to(self.current_x, self.current_y) > self.wp_reach_radius):
                self.stop_robot()
                return
        self.aruco_docking_complete = True
        self.state = SystemState.MISSION_COMPLETE
        self.stop_robot()
        self.get_logger().info(">>> Mission complete after docking signal. <<<" if loc is not None else
                               ">>> ArUco Precision Docking Verified Complete! Mission Success. <<<")

    # -----------------------------------------------------------------------------
    # State Machine and Control Logic
    # -----------------------------------------------------------------------------
    def _pose_usable(self) -> bool:
        """False while the pose is NaN/inf or farther than _POSE_ABS_LIMIT_M from the odometry origin (abs() of NaN or
        inf fails the bound too), or no /odom has come for ODOM_STALE_TIMEOUT_S: nothing may act on it or record it
        until /odom is sane again. On an old pose the robot drove on for as long as the scans came (#145)."""
        return (
            not self._odometry_is_old()
            and abs(float(self.current_x)) <= _POSE_ABS_LIMIT_M
            and abs(float(self.current_y)) <= _POSE_ABS_LIMIT_M
            and math.isfinite(float(self.current_theta))
        )

    def _odometry_is_old(self) -> bool:
        """True, with a warning, once /odom has stopped coming. The clock is the node's own, not the stamps."""
        seen_ns = getattr(self, "_odom_seen_ns", 0)
        if not seen_ns:
            return False
        age_s = (self.get_clock().now().nanoseconds - seen_ns) * 1e-9
        if age_s <= ODOM_STALE_TIMEOUT_S:
            return False
        self.get_logger().warn(
            f"ODOM_STALE: no /odom for {age_s:.2f}s (> {ODOM_STALE_TIMEOUT_S}s); stopped using the pose.",
            throttle_duration_sec=1.0,
        )
        return True

    def _scan_angles_finite(self) -> bool:
        """False while the latest /scan has non-finite, float32-overflowing, or zero-increment multi-ray angle
        metadata. cb_scan() keeps that metadata so the CBF fails safe, but the scan's ranges then have no bearings,
        and nothing may place them until the next valid scan (#50, #58, #63)."""
        a_min = float(self.latest_scan_angle_min)
        inc = self.latest_scan_angle_increment
        if not math.isfinite(a_min):
            return False
        raw_ranges = getattr(self, "latest_raw_ranges", None)
        n_rays = len(raw_ranges) if raw_ranges else 0
        if inc is None:
            return scan_angles_finite_f32(max(1, n_rays), a_min, None)
        inc_f = float(inc)
        if not math.isfinite(inc_f):
            return False
        if n_rays > 1:
            span = float(n_rays - 1) * inc_f
            if not (math.isfinite(span) and math.isfinite(a_min + span)):
                return False
        return scan_angles_finite_f32(n_rays, a_min, inc_f)

    def _route_hold(self, now_sec: float) -> str:
        """Check before releasing the last tick's command. The localizer handles jumps during the return."""
        loc = getattr(self, "_route_localizer", None)
        if loc is not None and self.state == SystemState.ARUCO_DOCKING and not loc.sure_of_home:
            return 'HOME_UNCONFIRMED'
        if loc is None or self.state not in (
            SystemState.EMERGENCY_STOP, SystemState.BACKTRACKING_ROTATE, SystemState.BACKTRACKING_TRANSLATE,
            SystemState.BACKTRACKING_HYBRID, SystemState.LOCAL_TD3_AVOIDANCE, SystemState.OBSTACLE_HOLD,
            SystemState.HANDOVER_TO_ARUCO,
        ):
            return ''
        if self._look_until is None:
            self._look_until = now_sec + LOOK_FIRST_S
        # One empty scan may be a dropout. Count consecutive scans, never the faster control ticks.
        if not loc.lost or loc.sparse_scans >= LOST_AFTER:
            self._look_until = now_sec
        if self.start_pose is None or self._home_unconfirmed():
            return 'HOME_UNCONFIRMED'
        if loc.broke and loc.jump_since is None:
            loc.jump_since = now_sec
        if loc.hold_at(now_sec):
            return 'LOST_HOLD'
        if self.state == SystemState.HANDOVER_TO_ARUCO and (self._dock_timed_out or not loc.sure_of_home):
            return 'HOME_UNCONFIRMED'
        return 'LOST_SEARCH' if now_sec < self._look_until else ''

    def control_loop(self):
        """Timer callback. The sections run in this order within one tick, so a state that one section sets is
        handled by the sections after it in the same tick; a section that returns True ends the tick."""
        now = self.get_clock().now()
        loc = getattr(self, "_route_localizer", None)
        if getattr(self, '_low_boxes', None) is not None:
            self._low_boxes.prune(
                now.nanoseconds * 1e-9, (self.raw_odom_x, self.raw_odom_y),
                self.state not in (SystemState.INIT, SystemState.NORMAL_TELEOP),
                use_return_evidence=_uses_box_route(self.state, self.fault_reason))
        hold = self._route_hold(now.nanoseconds * 1e-9) if loc is not None else ''
        if hold and loc is not None:
            self.stop_robot()  # cancel even a command accepted for this tick
            if self.state == SystemState.ARUCO_DOCKING:
                self.cancel_aruco_docking()
                self.state = SystemState.HANDOVER_TO_ARUCO
            if self.dynamic_tracker is not None and self._pose_usable() and self._scan_angles_finite():
                self._update_dynamic_tracker(now.nanoseconds * 1e-9)
            self._planner_waits()
            self.get_logger().warn(
                f"[ROUTE] {hold}: strayed={loc.strayed:.2f} m jump={loc.broke}. "
                "Waiting for localization or operator control.", throttle_duration_sec=5.0,
            )
        self._release_accepted_command(now.nanoseconds)
        dt_heartbeat = (now - self.last_heartbeat_time).nanoseconds / 1e9

        # Publish Diagnostic Status String with ICP Corrected Pose
        self._publish_status(hold)

        # 0. Global Link Restoration Check
        self._tick_link_restoration(now, dt_heartbeat, hold)
        if hold:
            return

        # 1. State: INIT
        if self._tick_init():
            return

        # 2. Watchdog Fault Detection (Active in NORMAL_TELEOP)
        if self._tick_teleop_watchdog(now, dt_heartbeat):
            return

        # 3. State: EMERGENCY_STOP
        if self._tick_emergency_stop():
            return

        # 3b. Proposed / Proposed_RL Strategy: Rolling 2D Grid A* + Topological Shortcut (+ Context RL ONNX)
        if self._tick_proposed_recovery(now):
            return

        # 3c. Method A has the same need (#50 review 2): with a NaN pose every comparison is false, so ROTATE took the
        # heading as aligned, TRANSLATE the waypoint as reached, and HYBRID's min/max clamps of NaN published
        # (v_max, w_max); a scan with no bearings armed td3_obstacle_detected and sent ROTATE/TRANSLATE into TD3
        # avoidance, which drives at v >= 0.03 m/s without the CBF; an out-of-range pose crashed the tracker in
        # section 5 (#50 review 3). Stop until the inputs are usable again.
        if self._tick_method_a_input_guard():
            return

        # 4. Obstacle Hold / TD3 Bypass Check during Backtracking
        if self._tick_obstacle_check():
            return

        # State: OBSTACLE_HOLD (Baseline C)
        if self._tick_obstacle_hold():
            return

        # State: LOCAL_TD3_AVOIDANCE (Next-Gen Layer 2)
        if self._tick_td3_avoidance():
            return

        # 5. Method A Backtracking Logic: Rotate-then-Translate or Continuous Hybrid
        self._tick_backtracking_and_docking(now)

    def _publish_status(self, route_hold: str = '') -> None:
        status_msg = String()
        fault = self.fault_reason
        if getattr(getattr(self, "_return_clearance", None), "blocked", False):
            fault += " RETURN_BLOCKED"
        status_data = (
            f"STATE:{self.state}|FAULTS:{fault}|STACK:{len(self.waypoint_stack)}"
            f"|POSE:{self.current_x:.3f},{self.current_y:.3f},{self.current_theta:.3f}"
        )
        if self.cbf_shield is not None:
            st = self.cbf_shield.get_stats()
            status_data += (
                f"|CBF:{int(st['total_steps'])},{int(st['intervention_steps'])},"
                f"{int(st['v_sign_reversals'])},{int(st['v_stall_toggles'])},"
                f"{int(st['reverse_steps'])},{st['max_slack_seen']:.4f},{st['mean_solve_ms']:.3f},"
                f"{st['max_solve_ms']:.3f},{int(st['mq2_escape_steps'])}"
            )
        n_conf_dyn = sum(
            1 for t in (getattr(self, "latest_dynamic_tracks", None) or ())
            if getattr(t, "is_confirmed", False)
        )
        cross_sched_st = getattr(self, "crossing_scheduler", None)
        if cross_sched_st is None:
            cross_mode = "NONE"
        else:
            last_dec_st = getattr(cross_sched_st, "last_decision", None)
            if last_dec_st is not None and hasattr(last_dec_st, "mode"):
                cross_mode = str(last_dec_st.mode)
            else:
                cross_mode = str(
                    getattr(
                        cross_sched_st,
                        "_mode",
                        "ACTIVE" if getattr(cross_sched_st, "active", False) else "INACTIVE",
                    )
                )
        status_data += f"|DYN:{n_conf_dyn}|CROSS:{cross_mode}"
        if route_hold:
            status_data += f"|ROUTE:{route_hold}"
        status_msg.data = status_data
        self.pub_system_status.publish(status_msg)

    def _tick_link_restoration(self, now: Any, dt_heartbeat: float, route_hold: str = '') -> None:
        # Exclude active GAS_-triggered recovery from auto-cancellation until MISSION_COMPLETE or explicit reset, or
        # until it stands still because it does not know where it is: then only the operator can help.
        if self.state not in [SystemState.NORMAL_TELEOP, SystemState.INIT]:
            is_active_gas_recovery = (
                str(self.fault_reason).startswith("GAS_")
                and self.state != SystemState.MISSION_COMPLETE
                and route_hold not in ('LOST_HOLD', 'HOME_UNCONFIRMED')
            )
            if (not is_active_gas_recovery) and dt_heartbeat < 0.5 and self.current_gas_level < self.gas_threshold:
                if not hasattr(self, '_link_restored_timer') or self._link_restored_timer is None:
                    self._link_restored_timer = now
                elif (now - self._link_restored_timer).nanoseconds / 1e9 > 1.2:
                    dist_home_now = (
                        self.start_pose.distance_to(self.current_x, self.current_y)
                        if self.start_pose is not None
                        else 0.0
                    )
                    should_clear_stack = (
                        self.state == SystemState.MISSION_COMPLETE
                        or self.clear_stack_on_link_restore
                        # Handing control back inside the docking perimeter does not mean the robot arrived.
                        or (not getattr(self, "physical_robot", False)
                            and getattr(self, "_route_localizer", None) is None
                            and dist_home_now <= self.docking_dist_th)
                    )
                    was_aruco = self.state in (SystemState.ARUCO_DOCKING, SystemState.HANDOVER_TO_ARUCO)
                    self.state = SystemState.NORMAL_TELEOP
                    self._reset_trial_runtime_state(
                        clear_stack=should_clear_stack,
                        clear_sensors=False,
                        reset_corr=bool(self.reset_corr_on_episode) and should_clear_stack,
                    )
                    aruco_note = " | cancelled active ArUco docking" if was_aruco else ""
                    self.get_logger().info(
                        f">>> Heartbeat link restored! Controller reset to NORMAL_TELEOP mode "
                        f"(clear_stack={should_clear_stack}{aruco_note}). <<<"
                    )
            else:
                self._link_restored_timer = None

    def _tick_init(self) -> bool:
        if self.state == SystemState.INIT:
            if self.odom_initialized and self.heartbeat_received_once:
                self.state = SystemState.NORMAL_TELEOP
                self.get_logger().info("System ready. Transitioned to NORMAL_TELEOP mode.")
            return True
        return False

    def _tick_teleop_watchdog(self, now: Any, dt_heartbeat: float) -> bool:
        if self.state == SystemState.NORMAL_TELEOP:
            # H-2 dead-man: a non-zero teleop that stopped arriving (teleop process died or froze while driving)
            # must halt the robot; the base holds the last cmd_vel until a new one arrives.
            now_sec = now.nanoseconds / 1e9
            last_rx = getattr(self, "_last_teleop_rx_sec", None)
            if getattr(self, "_last_teleop_nonzero", False) and last_rx is not None:
                dead_dt = now_sec - last_rx
                if dead_dt > TELEOP_DEADMAN_TIMEOUT_S:
                    self.get_logger().warn(
                        f"TELEOP_DEADMAN: no /cmd_vel_remote for {dead_dt:.2f}s "
                        f"(> {TELEOP_DEADMAN_TIMEOUT_S}s) after a non-zero command; halting.",
                        throttle_duration_sec=1.0,
                    )
                    self.stop_robot()
                    self._last_teleop_nonzero = False
                    return True
            pose_usable = self._pose_usable()
            if pose_usable and self.dynamic_tracker is not None and self.odom_initialized and self.latest_raw_ranges:
                self._update_dynamic_tracker(now.nanoseconds / 1e9)
            if (
                pose_usable
                and self.recovery_strategy in ('proposed', 'proposed_rl')
                and self.local_planner is not None
                and self.odom_initialized
                and self.latest_scan_pts is not None
            ):
                map_pts, _, lidar = self._map_scan()
                self.local_planner.observe(self.current_x, self.current_y, self.current_theta, map_pts, lidar)
            if (
                pose_usable
                and self.enable_teleop_rl_warmup
                and self.context_rl_policy is not None
                and self.odom_initialized
                and self.latest_raw_ranges
                # a scan with no bearings collapsed every ray into one bin (#50 review 2)
                and self._scan_angles_finite()
            ):
                sem_obs_w, sem_haz_w = self._get_active_semantic_channels()
                tx_w = self.start_pose.x if self.start_pose is not None else self.current_x
                ty_w = self.start_pose.y if self.start_pose is not None else self.current_y
                act_v_w, act_w_w = self._get_rl_actual_velocity()
                self.context_rl_policy.observe(
                    scan_ranges=self.latest_raw_ranges,
                    rx=self.current_x,
                    ry=self.current_y,
                    rth=self.current_theta,
                    tx=tx_w,
                    ty=ty_w,
                    cmd_v=self.last_cmd_v,
                    cmd_w=self.last_cmd_w,
                    act_v=act_v_w,
                    act_w=act_w_w,
                    step_norm=0.0,
                    semantic_obstacles=sem_obs_w,
                    semantic_hazards=sem_haz_w,
                    dynamic_ch3=self.latest_dynamic_ch3,
                    angle_min=self.latest_scan_angle_min,
                    angle_increment=self.latest_scan_angle_increment,
                )
            fault_triggered = False
            if dt_heartbeat > self.heartbeat_timeout:
                self.fault_reason = f"HEARTBEAT_TIMEOUT ({dt_heartbeat:.2f}s > {self.heartbeat_timeout}s)"
                fault_triggered = True
            elif self.current_gas_level >= self.gas_threshold:
                self.fault_reason = f"GAS_DANGER_EXCEEDED (Val={self.current_gas_level:.2f} >= {self.gas_threshold})"
                fault_triggered = True
            elif self.last_gas_time is not None:
                dt_gas = (now - self.last_gas_time).nanoseconds / 1e9
                if dt_gas > self.gas_stale_timeout:
                    if self.gas_stale_triggers:
                        self.fault_reason = f"GAS_SENSOR_STALE ({dt_gas:.1f}s)"
                        fault_triggered = True
                    else:
                        self.get_logger().warn(
                            f"/gas/level stale for {dt_gas:.1f}s (gas monitoring degraded)",
                            throttle_duration_sec=5.0)

            if fault_triggered:
                self.get_logger().error(f"[FAIL-SAFE TRIGGERED] {self.fault_reason}. Halting and beginning recovery!")
                self.trigger_emergency_transition()
                return True
        return False

    def _tick_emergency_stop(self) -> bool:
        if self.state == SystemState.EMERGENCY_STOP:
            self.stop_robot()
            # Discard any waypoints in the stack that are already within reach radius of current position
            while (len(self.waypoint_stack) > 1
                   and self.waypoint_stack[-1].distance_to(self.current_x, self.current_y) <= self.wp_reach_radius):
                discarded = self.waypoint_stack.pop()
                self.get_logger().info(f"Skipping already-reached WP ({discarded.x:.2f}, {discarded.y:.2f})")

            # Verify and select immediate backtrack waypoint
            if not self.waypoint_stack and self._route_localizer is not None and self.start_pose is not None:
                # Link restoration may interrupt a return after the last waypoint was popped.
                self.waypoint_stack.append(self.start_pose)
            if not self.waypoint_stack:
                self.get_logger().warn("Waypoint stack is empty at emergency stop! Directly requesting ArUco docking.")
                self.state = SystemState.HANDOVER_TO_ARUCO
            else:
                if not self._pose_usable():
                    # A NaN pose made heading_diff NaN and the test below false, so the robot skipped ROTATE into
                    # HYBRID/TRANSLATE whatever its heading (#50 review 3). Stay stopped here until the pose is usable.
                    self.get_logger().warn(
                        "EMERGENCY_STOP: pose is non-finite, out of range or too old; holding until /odom recovers.",
                        throttle_duration_sec=2.0,
                    )
                    return True
                self.active_target_wp = self.waypoint_stack[-1]
                self._choose_backtracking_state(self.active_target_wp)

                self.get_logger().info(
                    f"Selected initial backtrack WP: ({self.active_target_wp.x:.2f}, {self.active_target_wp.y:.2f}). "
                    f"Remaining in stack: {len(self.waypoint_stack)} | Initial state: {self.state}"
                )
            return True
        return False

    def _halt_without_fresh_scan(self, now_sec: float) -> bool:
        """
        H-1: stop, and return True, while the last /scan is too old or none has come at all.

        The planner would carve frozen ranges into the rolling grid and drive on them. A LiDAR that never sent a scan
        left the robot to return blind at up to 0.15 m/s (#119). The return goes on with the next scan.
        """
        scan_stamp = self.latest_scan_stamp_sec
        if scan_stamp is None:
            problem = "no /scan has arrived yet; halting backtracking without a LiDAR."
        elif math.isfinite(scan_stamp) and now_sec - scan_stamp > SCAN_STALE_TIMEOUT_S:
            problem = (f"/scan is {now_sec - scan_stamp:.2f}s old (> {SCAN_STALE_TIMEOUT_S}s); "
                       "halting backtracking on frozen ranges.")
        else:
            return False
        self.get_logger().warn(f"SCAN_STALE: {problem}", throttle_duration_sec=1.0)
        self.stop_robot()
        return True

    def _planner_waits(self) -> None:
        restart = getattr(self.local_planner, "restart_stuck_timers", None)
        if restart is not None:
            restart()

    def _return_stalled(self, now_sec: float) -> bool:
        guard = getattr(self, "_return_clearance", None)
        if guard is None or self.start_pose is None or not str(self.fault_reason).startswith("HEARTBEAT_TIMEOUT"):
            return False
        if guard.blocked:
            return True
        distance = self.start_pose.distance_to(self.current_x, self.current_y)
        if getattr(self, '_low_boxes', None) is not None:
            discs, _ = self._box_geometry()
            obstructed = needs_detour = False
            covered = None
            if discs and distance > self.wp_reach_radius and not getattr(self.crossing_scheduler, 'active', False):
                ux, uy = (self.start_pose.x-self.current_x)/distance, (self.start_pose.y-self.current_y)/distance
                blockers = set()
                for i, (x, y, r) in enumerate(discs):
                    dx, dy = x-self.current_x, y-self.current_y
                    if (0 < dx*ux + dy*uy < min(1.45, distance+r)
                            and abs(dy*ux - dx*uy) < r + guard.radius):
                        blockers.add(i)
                obstructed = bool(blockers)
                if self.waypoint_stack:
                    centers = self._low_boxes.footprint_centers()
                    tail = self.waypoint_stack[-1]
                    covering = tuple(i for i, (x, y, r) in enumerate(discs)
                                     if tail.distance_to(x, y) <= r + self.local_grid_inflation_m)
                    # A separate obstacle or an unmeasured braking lane cannot start the retry.
                    if (covering and len(centers) == len(discs)
                            and (not blockers or not blockers.isdisjoint(covering))):
                        following = self.waypoint_stack[-2] if len(self.waypoint_stack) >= 2 else self.start_pose
                        tx, ty = following.x - tail.x, following.y - tail.y
                        length = math.hypot(tx, ty)
                        if length > 1e-6:
                            covered = (tail.x, tail.y, following.x, following.y, centers, covering)
                            # A diagonal toward home may still cross the box after a sideways escape.
                            # Check the direction of the recorded route through the buried waypoint.
                            for i in covering:
                                x, y, r = discs[i]
                                dx, dy = x - self.current_x, y - self.current_y
                                if (i in blockers and dx*tx + dy*ty > 0
                                        and abs(dy*tx - dx*ty) < length * (r + guard.radius)):
                                    needs_detour = True
                                    break
            if guard.camera_stalled(now_sec, distance, obstructed, self.unstuck_window_sec,
                                    covered=covered, needs_detour=needs_detour):
                return True
        if (distance > self.shortcut_rejoin_dist_m or distance <= self.wp_reach_radius
                or getattr(self.crossing_scheduler, "active", False)):
            guard.restart_progress()
            return False
        return guard.stalled(now_sec, distance, self._latest_map_pts, self.unstuck_window_sec)

    def _tick_proposed_recovery(self, now: Any) -> bool:
        if (
            self.recovery_strategy in ('proposed', 'proposed_rl')
            and self.local_planner is not None
            and self.state in [
                SystemState.BACKTRACKING_ROTATE,
                SystemState.BACKTRACKING_TRANSLATE,
                SystemState.BACKTRACKING_HYBRID,
                SystemState.LOCAL_TD3_AVOIDANCE,
                SystemState.OBSTACLE_HOLD,
            ]
        ):
            now_sec = now.nanoseconds / 1e9
            if not (self._pose_usable() and self._scan_angles_finite()):
                # Guard before local_planner.step(): a non-finite pose crashed it without publishing (0, 0) (#50), and
                # a scan with no bearings had its raw ranges carved into the rolling grid as if they started at 0 rad
                # (#50 review 2); an out-of-range pose crashed the tracker (#50 review 3). Stop, and still record the
                # fail-safe tick on cbf_shield.
                if self.cbf_shield is not None:
                    self._apply_cbf_safety_shield(0.0, 0.0, now_sec)
                self.stop_robot()
                self._planner_waits()
                return True
            if self._halt_without_fresh_scan(now_sec):
                self._planner_waits()
                return True
            if getattr(self, "_latest_rays", None) is not None and self._known_scan_pose() is None:
                # The odometry is back, but the last scan came without it: wait for the next one (#145)
                if self.dynamic_tracker is not None:
                    self._update_dynamic_tracker(now_sec)       # for it a missed scan (#50)
                self.stop_robot()
                self._planner_waits()
                return True
            if self.active_target_wp is None:
                self.active_target_wp = (
                    self.waypoint_stack[-1] if len(self.waypoint_stack) > 0 else self.start_pose
                )
            _sec_t0 = time.perf_counter()
            self.perform_scan_matching_correction()
            if self.dynamic_tracker is not None:
                self._update_dynamic_tracker(now_sec)
            scan_corrupted = float(getattr(self, "latest_scan_spike_ratio", 0.0)) >= 0.03
            confirmed_dyn_tracks = (
                [t for t in self.latest_dynamic_tracks if getattr(t, "is_confirmed", False)]
                if (self.latest_dynamic_tracks and not scan_corrupted)
                else []
            )
            spatiotemporal_enabled = bool(
                getattr(self, "enable_spatiotemporal_dynamic_control", True)
            )
            if self._return_stalled(now_sec):
                self.stop_robot()
                self._planner_waits()
                self.get_logger().warn("RETURN_BLOCKED: no progress past obstacle, awaiting operator handover",
                                       throttle_duration_sec=5.0)
                return True
            if self.enable_semantic_astar_cost:
                astar_sem_obs, astar_sem_haz = self.semantic_cache.get_channel_tuples()
                astar_dyn_tracks = confirmed_dyn_tracks if confirmed_dyn_tracks else None
            else:
                astar_sem_obs, astar_sem_haz = None, None
                astar_dyn_tracks = (
                    confirmed_dyn_tracks
                    if (spatiotemporal_enabled and confirmed_dyn_tracks)
                    else None
                )
            prev_cbf = getattr(self, "latest_cbf_result", None)
            map_scan = self._map_scan()
            timed = isinstance(getattr(self, "crossing_scheduler", None), SafeIntervalDriver) and spatiotemporal_enabled
            if timed:
                # The way is planned past what stands still; when to go past what moves is up to the timed plan. With
                # the cost of it on the map the A* path went to and fro between two ways, and the robot with it (#150)
                astar_dyn_tracks = None
                map_scan = (self._without_movers(map_scan[0]), *map_scan[1:])
            near_pts = self.latest_scan_pts if self.latest_scan_pts is not None else getattr(
                self, "_sparse_scan_pts", None
            )
            camera_detour_goal = None
            if getattr(self, '_low_boxes', None) is not None:
                discs, edges = self._box_geometry()
                guard = self._return_clearance
                if (discs and not astar_sem_obs and not astar_sem_haz and not confirmed_dyn_tracks
                        and not scan_corrupted and guard is not None):
                    camera_detour_goal = guard.camera_detour_goal(now_sec, self.unstuck_window_sec)
                if discs:
                    astar_sem_obs = list(astar_sem_obs or ()) + discs
                    near_pts = edges if near_pts is None else np.vstack((near_pts, edges))
            plan = self.local_planner.step
            if camera_detour_goal is not None:
                plan = partial(self.local_planner.step_with_camera_detour, camera_detour_goal=camera_detour_goal)
            status_tag, v_cmd, w_cmd, subgoal_xy = plan(
                rx=self.current_x,
                ry=self.current_y,
                rth=self.current_theta,
                waypoint_stack=self.waypoint_stack,
                start_pose=self.start_pose,
                scan_pts=near_pts,
                v_max=self.v_max,
                w_max=self.w_max,
                now_sec=now_sec,
                wp_reach_radius=self.wp_reach_radius,
                docking_dist_th=self.docking_dist_th,
                raw_ranges=self.latest_raw_ranges,
                semantic_obstacles=astar_sem_obs,
                semantic_hazards=astar_sem_haz,
                dynamic_obstacles=astar_dyn_tracks,
                cbf_intervened=bool(prev_cbf.intervened) if prev_cbf is not None else False,
                cbf_max_slack=float(prev_cbf.max_slack) if prev_cbf is not None else 0.0,
                cbf_singularity=(
                    float(getattr(prev_cbf, "lateral_singularity", 0.0))
                    if prev_cbf is not None
                    else 0.0
                ),
                applied_v=float(self.last_cmd_v),
                applied_w=float(self.last_cmd_w),
                map_scan=map_scan,
            )
            if camera_detour_goal is not None and self.local_planner.last_used_camera_leg:
                guard.camera_leg_selected(now_sec, self.unstuck_window_sec)
            _sec_ms = (time.perf_counter() - _sec_t0) * 1e3
            self._icp_section_ms_total += _sec_ms
            if _sec_ms > self._icp_section_ms_max:
                self._icp_section_ms_max = _sec_ms
            self._icp_section_count += 1
            if _sec_ms > 50.0 and (now_sec - self._icp_section_last_log) > 2.0:
                self._icp_section_last_log = now_sec
                self.get_logger().warn(
                    f"[ICP/TRK/A*] section slow: {_sec_ms:.1f} ms "
                    f"(mean={self._icp_section_ms_total / max(1, self._icp_section_count):.1f} ms "
                    f"over {self._icp_section_count} loops, max={self._icp_section_ms_max:.1f} ms, "
                    f"icp run={self._icp_run_count} skip={self._icp_skip_count})"
                )
            if status_tag == "ARRIVED" and self._home_unconfirmed():
                # Where the start should be, but no scan fits: stand still while the localizer goes on looking
                self.stop_robot()
                self.get_logger().warn(
                    "[ROUTE] The start should be here, but the scan does not fit it. Standing still, looking for it.",
                    throttle_duration_sec=5.0,
                )
                return True
            if status_tag == "ARRIVED":
                cross_sched = getattr(self, "crossing_scheduler", None)
                if cross_sched is not None and cross_sched.active:
                    cross_sched.reset()
                dist_to_origin = (
                    self.start_pose.distance_to(self.current_x, self.current_y)
                    if self.start_pose is not None
                    else 0.0
                )
                if self.start_pose is None or self._home_reached(dist_to_origin):
                    self.waypoint_stack.clear()
                    self.active_target_wp = None
                    self.stop_robot()
                    self.state = SystemState.MISSION_COMPLETE
                    return True
                if self.use_aruco_docking and dist_to_origin <= self.docking_dist_th:
                    self.waypoint_stack.clear()
                    self.active_target_wp = None
                    self.stop_robot()
                    self.state = SystemState.HANDOVER_TO_ARUCO
                    return True
                # Final precision approach to start_pose wrapped by CBF shield (never falls through to unshielded TD3)
                dx_a = self.start_pose.x - self.current_x
                dy_a = self.start_pose.y - self.current_y
                ang_a = normalize_angle(math.atan2(dy_a, dx_a) - self.current_theta)
                if abs(ang_a) > 0.85:
                    v_cmd = 0.0
                    w_cmd = max(-self.w_max, min(self.w_max, self.kp_ang * ang_a))
                else:
                    v_cmd = max(0.04, min(self.v_max, self.kp_lin * dist_to_origin)) * max(0.2, math.cos(ang_a))
                    w_cmd = max(-self.w_max, min(self.w_max, self.kp_ang * ang_a))
                v_pre_cbf, w_pre_cbf = float(v_cmd), float(w_cmd)
                if self.cbf_shield is not None:
                    v_cmd, w_cmd = self._apply_cbf_safety_shield(v_cmd, w_cmd, now_sec)
                v_cbf, w_cbf = float(v_cmd), float(w_cmd)
                cbf_int = bool(
                    self.cbf_shield is not None
                    and self.latest_cbf_result is not None
                    and self.latest_cbf_result.intervened
                )
                v_cmd, w_cmd = apply_motor_deadzone(
                    v_cmd,
                    w_cmd,
                    min_v=self.min_effective_linear_vel,
                    min_w=self.min_effective_angular_vel,
                    v_max=self.v_max,
                    w_max=self.w_max,
                    min_v_reverse=(self.cbf_v_min if self.enable_cbf_safety_shield else -0.10),
                    suppress_v_boost=(cbf_int and abs(v_cmd) < abs(v_pre_cbf) - 1e-4),
                    suppress_w_boost=(cbf_int and abs(w_cmd) < abs(w_pre_cbf) - 1e-4),
                )
                if self.cbf_shield is not None and hasattr(self.cbf_shield, "enforce_post_deadzone_safety"):
                    v_cmd, w_cmd = self.cbf_shield.enforce_post_deadzone_safety(
                        v_cmd, w_cmd, v_cbf, w_cbf
                    )
                cmd = Twist()
                cmd.linear.x = float(v_cmd)
                cmd.angular.z = float(w_cmd)
                self.last_cmd_v = cmd.linear.x
                self.last_cmd_w = cmd.angular.z
                self.publish_cmd_vel_safe(cmd)
                return True
            else:
                cross_sched = (
                    getattr(self, "crossing_scheduler", None)
                    if spatiotemporal_enabled
                    else None
                )
                cross_dec = None
                if isinstance(cross_sched, SafeIntervalDriver):
                    cross_dec = cross_sched.step(
                        rx=self.current_x,
                        ry=self.current_y,
                        rth=self.current_theta,
                        v_max=self.v_max,
                        w_max=self.w_max,
                        now_sec=now_sec,
                        # One bad scan does not make a moving obstacle go away
                        confirmed_tracks=[t for t in self.latest_dynamic_tracks if getattr(t, "is_confirmed", False)],
                        path_world=(
                            self.local_planner.get_last_path_world()
                            if status_tag in ("ASTAR_TRACK", "ROTATE_ALIGN") else None
                        ),
                        waypoint_stack=self.waypoint_stack,
                        subgoal_xy=subgoal_xy,
                        local_grid=self.local_planner.grid,
                        dynamic_tracker=self.dynamic_tracker,
                        scan_pts=map_scan[0],
                        semantic_obstacles=astar_sem_obs,
                        applied_v=self.last_cmd_v,
                    )
                    if cross_dec.active:
                        self._planner_waits()       # standing still for an obstacle is not being stuck
                elif cross_sched is not None:
                    if (
                        (not scan_corrupted)
                        and status_tag in ("ASTAR_TRACK", "ROTATE_ALIGN")
                        and (confirmed_dyn_tracks or cross_sched.active)
                    ):
                        path_world = (
                            self.local_planner.get_last_path_world()
                            if hasattr(self.local_planner, "get_last_path_world")
                            else None
                        )
                        cross_dec = cross_sched.step(
                            rx=self.current_x,
                            ry=self.current_y,
                            rth=self.current_theta,
                            v_max=self.v_max,
                            w_max=self.w_max,
                            now_sec=now_sec,
                            confirmed_tracks=confirmed_dyn_tracks,
                            path_world=path_world,
                            waypoint_stack=self.waypoint_stack,
                            subgoal_xy=subgoal_xy,
                            local_grid=self.local_planner.grid,
                            dynamic_tracker=self.dynamic_tracker,
                            scan_pts=self.latest_scan_pts,
                            scan_corrupted=scan_corrupted,
                        )
                    elif cross_sched.active:
                        cross_sched.reset()

                if cross_dec is not None and cross_dec.active:
                    v_cmd = float(cross_dec.v_ref)
                    w_cmd = float(cross_dec.w_ref)
                    if cross_dec.refresh_watchdog:
                        self.local_planner._anchor_time = now_sec
                        self.local_planner._anchor_x = self.current_x
                        self.local_planner._anchor_y = self.current_y
                        self.local_planner._anchor_th = self.current_theta
                    if self.recovery_strategy == 'proposed_rl' and self.context_rl_policy is not None:
                        self.recovery_step_count += 1
                        step_norm = min(1.0, self.recovery_step_count / 320.0)
                        target_xy_c = (
                            cross_dec.target_xy
                            if cross_dec.target_xy is not None
                            else (subgoal_xy if subgoal_xy is not None else (self.current_x, self.current_y))
                        )
                        front_min_c = self.local_planner.last_clearances[0]
                        sem_obs_c, sem_haz_c = self._get_active_semantic_channels()
                        act_v_c, act_w_c = self._get_rl_actual_velocity()
                        self._prev_alpha_rl = 0.0
                        self.context_rl_policy.observe(
                            scan_ranges=self.latest_raw_ranges,
                            rx=self.current_x,
                            ry=self.current_y,
                            rth=self.current_theta,
                            tx=target_xy_c[0],
                            ty=target_xy_c[1],
                            cmd_v=self.last_cmd_v,
                            cmd_w=self.last_cmd_w,
                            act_v=act_v_c,
                            act_w=act_w_c,
                            step_norm=step_norm,
                            semantic_obstacles=sem_obs_c,
                            semantic_hazards=sem_haz_c,
                            dynamic_ch3=self.latest_dynamic_ch3,
                            angle_min=self.latest_scan_angle_min,
                            angle_increment=self.latest_scan_angle_increment,
                        )
                        self._prev_front_min = front_min_c
                        self._prev_front_time = now_sec
                elif self.recovery_strategy == 'proposed_rl' and self.context_rl_policy is not None:
                    self.recovery_step_count += 1
                    step_norm = min(1.0, self.recovery_step_count / 320.0)
                    if subgoal_xy is not None:
                        target_xy = subgoal_xy
                    elif len(self.waypoint_stack) > 0:
                        target_xy = (self.waypoint_stack[-1].x, self.waypoint_stack[-1].y)
                    elif self.start_pose is not None:
                        target_xy = (self.start_pose.x, self.start_pose.y)
                    else:
                        target_xy = (self.current_x, self.current_y)

                    front_min, left_min, right_min, _ = self.local_planner.last_clearances
                    sem_obs, sem_haz = self._get_active_semantic_channels()
                    sem_prox = (
                        self._compute_semantic_proximity(sem_obs, sem_haz, target_xy=target_xy)
                        if (sem_obs or sem_haz)
                        else 0.0
                    )
                    df_dt = 0.0
                    if (
                        (self.is_phase2b or self.enable_dynamic_headon_hold)
                        and self._prev_front_min is not None
                        and self._prev_front_time is not None
                    ):
                        dt_f = now_sec - self._prev_front_time
                        if 0.03 <= dt_f <= 0.50:
                            df_dt = (front_min - self._prev_front_min) / dt_f

                    use_legacy_guards = self.is_phase2b and (not self.enable_cbf_safety_shield)
                    use_dynamic_hold = use_legacy_guards or self.enable_dynamic_headon_hold

                    if use_legacy_guards:
                        cur_esc = self.local_planner.escape_count
                        if cur_esc > self._prev_escape_count:
                            self._rl_cooldown_until = now_sec + 4.5
                            if self.local_planner._repeat_escape_count >= 1:
                                self._rl_lockout_anchor = (self.current_x, self.current_y)
                                self._rl_lockout_until = now_sec + 7.0
                        self._prev_escape_count = cur_esc
                        if self._rl_lockout_anchor is not None:
                            lockout_radius = (
                                0.50 if self.local_planner._repeat_escape_count >= 3 else 1.20
                            )
                            if now_sec >= self._rl_lockout_until or math.hypot(
                                self.current_x - self._rl_lockout_anchor[0],
                                self.current_y - self._rl_lockout_anchor[1],
                            ) >= lockout_radius:
                                self._rl_lockout_anchor = None

                    if use_dynamic_hold:
                        # Dynamic obstacle head-on detection: brief pause instead of backing into corners
                        if (
                            now_sec >= self._dynamic_hold_until
                            and now_sec >= self._dynamic_hold_cooldown_until
                            and max(abs(self.last_cmd_w), abs(self.actual_w)) < 0.35
                            and df_dt < -0.25
                            and 0.20 <= front_min <= 0.55
                        ):
                            self._dynamic_hold_until = now_sec + 1.2
                            self._dynamic_hold_cooldown_until = now_sec + 4.0

                    act_v_rl, act_w_rl = self._get_rl_actual_velocity()
                    if use_dynamic_hold and now_sec < self._dynamic_hold_until and 0.20 <= front_min <= 0.60:
                        v_cmd = 0.0
                        w_cmd = 0.0
                        self._prev_alpha_rl = 0.0
                        self.context_rl_policy.observe(
                            scan_ranges=self.latest_raw_ranges,
                            rx=self.current_x,
                            ry=self.current_y,
                            rth=self.current_theta,
                            tx=target_xy[0],
                            ty=target_xy[1],
                            cmd_v=self.last_cmd_v,
                            cmd_w=self.last_cmd_w,
                            act_v=act_v_rl,
                            act_w=act_w_rl,
                            step_norm=step_norm,
                            semantic_obstacles=sem_obs,
                            semantic_hazards=sem_haz,
                            dynamic_ch3=self.latest_dynamic_ch3,
                            angle_min=self.latest_scan_angle_min,
                            angle_increment=self.latest_scan_angle_increment,
                        )
                    elif status_tag == "ASTAR_TRACK" and subgoal_xy is not None:
                        if use_dynamic_hold and front_min < 0.20:
                            self._dynamic_hold_until = 0.0
                        if use_legacy_guards and (
                            now_sec < self._rl_cooldown_until
                            or self._rl_lockout_anchor is not None
                        ):
                            alpha_rl = 0.0
                        else:
                            alpha_rl = compute_rl_blend_weight(
                                front_min=front_min,
                                side_clearance=left_min + right_min,
                                used_tight_pass=self.local_planner.last_used_tight_pass,
                                min_side=(
                                    None
                                    if use_legacy_guards
                                    else min(left_min, right_min)
                                ),
                                semantic_proximity=sem_prox,
                                valve_deadband=(
                                    0.0 if use_legacy_guards else self.alpha_valve_deadband
                                ),
                                prev_alpha=(0.0 if use_legacy_guards else self._prev_alpha_rl),
                            )
                            if (
                                use_legacy_guards
                                and alpha_rl > 0.0
                                and max(abs(self.last_cmd_w), abs(self.actual_w)) < 0.35
                                and df_dt < -0.25
                            ):
                                alpha_rl *= max(0.0, 1.0 + df_dt / 0.50)

                        if use_legacy_guards:
                            if front_min < 0.24 or min(left_min, right_min) < 0.17:
                                alpha_rl = 0.0
                                self._prev_alpha_rl = alpha_rl
                            else:
                                delta_a = alpha_rl - self._prev_alpha_rl
                                max_step_a = self.alpha_max_step_base + self.alpha_max_step_sem_gain * sem_prox
                                if abs(delta_a) > max_step_a:
                                    alpha_rl = self._prev_alpha_rl + (max_step_a if delta_a > 0.0 else -max_step_a)
                                self._prev_alpha_rl = alpha_rl
                        elif self.enable_cbf_safety_shield:
                            if self._dynamic_approach_active():
                                delta_a = alpha_rl - self._prev_alpha_rl
                                max_step_a = self.alpha_max_step_base + self.alpha_max_step_sem_gain * sem_prox
                                if abs(delta_a) > max_step_a:
                                    alpha_rl = self._prev_alpha_rl + (max_step_a if delta_a > 0.0 else -max_step_a)
                            self._prev_alpha_rl = alpha_rl

                        v_astar_ref, w_astar_ref = float(v_cmd), float(w_cmd)
                        v_cmd, w_cmd, g_res = self._compute_homotopy_rl_command(
                            v_base=v_astar_ref,
                            w_base=w_astar_ref,
                            alpha_rl=alpha_rl,
                            target_xy=target_xy,
                            step_norm=step_norm,
                            sem_obs=sem_obs,
                            sem_haz=sem_haz,
                            sem_prox=sem_prox,
                            left_min=left_min,
                            right_min=right_min,
                        )
                        # Phase 4 Sim/Real nominal consistency guard (pure Ch3 dynamic regime without Ch1/Ch2):
                        # keep A* path heading authority anchored so Sim ONNX does not prematurely reverse
                        # and Real ONNX does not wander off-route when g_res saturates from distant Ch3 halos.
                        if self.enable_cbf_safety_shield and sem_prox < 0.10:
                            if g_res > 0.25 and (not sem_obs) and (not sem_haz):
                                w_cmd = 0.50 * w_cmd + 0.50 * w_astar_ref
                                if self._dynamic_approach_active():
                                    v_cap = 0.85 * v_astar_ref
                                    if (not scan_corrupted) and self._headon_dynamic_closing_active(
                                        confirmed_dyn_tracks, v_ref=v_cmd
                                    ):
                                        v_cap = min(v_cap, 0.09)
                                    v_cmd = min(v_cmd, v_cap)
                                elif front_min > 0.40 and v_cmd < 0.0 and v_astar_ref > 0.05:
                                    v_cmd = 0.60 * v_astar_ref
                            elif self._dynamic_approach_active():
                                if (
                                    (not sem_obs)
                                    and (not sem_haz)
                                    and (not scan_corrupted)
                                    and self._headon_dynamic_closing_active(
                                        confirmed_dyn_tracks, v_ref=v_cmd
                                    )
                                ):
                                    v_cmd = min(v_cmd, min(0.85 * v_astar_ref, 0.09))
                            elif front_min >= 0.40:
                                if v_cmd < 0.0 and v_astar_ref > 0.05:
                                    v_cmd = 0.55 * v_astar_ref
                                if (w_cmd * w_astar_ref < -0.06) and (abs(w_cmd - w_astar_ref) > 0.55):
                                    w_cmd = 0.5 * (w_cmd + w_astar_ref)
                                # Prevent open-corner RL/A* steering cancellation when no semantic/dynamic hazard is
                                # present
                                if abs(w_astar_ref) >= 0.35:
                                    w_dir = 1.0 if w_astar_ref > 0.0 else -1.0
                                    if (w_cmd * w_dir) < 0.55 * abs(w_astar_ref):
                                        w_cmd = w_dir * max(
                                            abs(0.5 * (w_cmd + w_astar_ref)),
                                            0.60 * abs(w_astar_ref),
                                        )
                                        if v_astar_ref > 0.0:
                                            v_cmd = min(v_cmd, max(v_astar_ref * 1.15, 0.04))
                    else:
                        self._prev_alpha_rl = 0.0
                        self.context_rl_policy.observe(
                            scan_ranges=self.latest_raw_ranges,
                            rx=self.current_x,
                            ry=self.current_y,
                            rth=self.current_theta,
                            tx=target_xy[0],
                            ty=target_xy[1],
                            cmd_v=self.last_cmd_v,
                            cmd_w=self.last_cmd_w,
                            act_v=act_v_rl,
                            act_w=act_w_rl,
                            step_norm=step_norm,
                            semantic_obstacles=sem_obs,
                            semantic_hazards=sem_haz,
                            dynamic_ch3=self.latest_dynamic_ch3,
                            angle_min=self.latest_scan_angle_min,
                            angle_increment=self.latest_scan_angle_increment,
                        )
                    self._prev_front_min = front_min
                    self._prev_front_time = now_sec
                self.state = SystemState.BACKTRACKING_HYBRID
                self.active_target_wp = (
                    self.waypoint_stack[-1] if len(self.waypoint_stack) > 0 else self.start_pose
                )
                v_pre_cbf, w_pre_cbf = float(v_cmd), float(w_cmd)
                cross_protect_cbf = bool(
                    cross_dec is not None
                    and cross_dec.active
                    and cross_dec.mode in ("HOLD", "DASH", "DASH_FALLBACK", "WAIT", "GO")
                )
                if self.cbf_shield is not None:
                    v_cmd, w_cmd = self._apply_cbf_safety_shield(
                        v_cmd,
                        w_cmd,
                        now_sec,
                        prefer_no_reverse=cross_protect_cbf and v_cmd >= 0.0,
                        suppress_tangential_steer=cross_protect_cbf,
                    )
                v_cbf, w_cbf = float(v_cmd), float(w_cmd)
                cbf_int = bool(
                    self.cbf_shield is not None
                    and self.latest_cbf_result is not None
                    and self.latest_cbf_result.intervened
                )
                v_cmd, w_cmd = apply_motor_deadzone(
                    v_cmd,
                    w_cmd,
                    min_v=self.min_effective_linear_vel,
                    min_w=self.min_effective_angular_vel,
                    v_max=self.v_max,
                    w_max=self.w_max,
                    min_v_reverse=(self.cbf_v_min if self.enable_cbf_safety_shield else -0.10),
                    suppress_v_boost=(cbf_int and abs(v_cmd) < abs(v_pre_cbf) - 1e-4),
                    suppress_w_boost=(cbf_int and abs(w_cmd) < abs(w_pre_cbf) - 1e-4),
                )
                if self.cbf_shield is not None and hasattr(self.cbf_shield, "enforce_post_deadzone_safety"):
                    v_cmd, w_cmd = self.cbf_shield.enforce_post_deadzone_safety(
                        v_cmd, w_cmd, v_cbf, w_cbf
                    )
                cmd = Twist()
                cmd.linear.x = float(v_cmd)
                cmd.angular.z = float(w_cmd)
                self.last_cmd_v = cmd.linear.x
                self.last_cmd_w = cmd.angular.z
                self.publish_cmd_vel_safe(cmd)

                # Structured planner/CBF blackbox diagnostic log (immediate on NORMAL/STUCK/ESCAPE transition,
                # throttled 1 Hz during STUCK/ESCAPE/CBF-slack and 5 Hz-equivalent -> 5 s in normal cruising)
                cur_mode = str(getattr(self.local_planner, "planner_mode", "NORMAL"))
                prev_mode = str(getattr(self, "_last_planner_mode", "NORMAL"))
                last_diag_sec = float(getattr(self, "_last_planner_diag_log_sec", 0.0))
                cbf_res = self.latest_cbf_result
                cbf_slack = float(cbf_res.max_slack) if cbf_res is not None else 0.0
                cbf_sing = float(getattr(cbf_res, "lateral_singularity", 0.0)) if cbf_res is not None else 0.0
                mode_changed = cur_mode != prev_mode
                diag_period = (
                    1.0
                    if (cur_mode in ("STUCK", "ESCAPE") or (cbf_int and (cbf_slack > 1e-4 or cbf_sing > 0.1)))
                    else 5.0
                )
                if mode_changed or (now_sec - last_diag_sec) >= diag_period:
                    min_lidar = float(getattr(self.local_planner, "last_min_lidar_dist", 3.5))
                    stuck_reason = str(getattr(self.local_planner, "last_stuck_reason", "NONE"))
                    esc_cnt = int(getattr(self.local_planner, "escape_count", 0))
                    rep_cnt = int(getattr(self.local_planner, "_repeat_escape_count", 0))
                    esc_lvl = int(getattr(self.local_planner, "_escape_escalation_level", 0))
                    diag_msg = (
                        f"[PLANNER_DIAG] mode={prev_mode}->{cur_mode} tag={status_tag} reason={stuck_reason} "
                        f"esc={esc_cnt}(rep={rep_cnt},lvl={esc_lvl}) cbf_int={int(cbf_int)} "
                        f"slack={cbf_slack:.4f} sing={cbf_sing:.2f} min_lidar={min_lidar:.3f}m "
                        f"cmd=({cmd.linear.x:+.3f},{cmd.angular.z:+.3f})"
                    )
                    if cur_mode in ("STUCK", "ESCAPE") or cbf_slack > 1e-3:
                        self.get_logger().warn(diag_msg)
                    else:
                        self.get_logger().info(diag_msg)
                    self._last_planner_diag_log_sec = now_sec
                self._last_planner_mode = cur_mode
                return True
        return False

    def _tick_method_a_input_guard(self) -> bool:
        if self.state in (
            SystemState.BACKTRACKING_ROTATE,
            SystemState.BACKTRACKING_TRANSLATE,
            SystemState.BACKTRACKING_HYBRID,
            SystemState.LOCAL_TD3_AVOIDANCE,
            SystemState.OBSTACLE_HOLD,
        ):
            if not (self._pose_usable() and self._scan_angles_finite()):
                self.stop_robot()
                return True
            if self._halt_without_fresh_scan(self.get_clock().now().nanoseconds * 1e-9):
                return True
        return False

    def _tick_obstacle_check(self) -> bool:
        if self.state in [SystemState.BACKTRACKING_ROTATE, SystemState.BACKTRACKING_TRANSLATE]:
            if self.enable_td3_avoidance and self.td3_policy is not None and self.td3_obstacle_detected:
                self.previous_state = self.state
                self.state = SystemState.LOCAL_TD3_AVOIDANCE
                self.td3_avoid_step = 0

                # Skip any waypoint in the stack that sits inside/too close to the fallen obstacle
                while (
                    self.active_target_wp is not None
                    and self.active_target_wp.distance_to(self.current_x, self.current_y) < 1.05
                    and len(self.waypoint_stack) > 0
                ):
                    self.active_target_wp = self.waypoint_stack.pop()

                # ROTATE/TRANSLATE are only entered with a target, and the loop above only swaps in popped waypoints.
                self.get_logger().warn(
                    f"[HIERARCHICAL RECOVERY] Obstacle detected within {self.td3_clearance_dist}m! "
                    f"Engaging Layer 2: TD3 Local Reactive Avoidance -> Target WP: "
                    f"({cast(Waypoint, self.active_target_wp).x:.2f}, {cast(Waypoint, self.active_target_wp).y:.2f})"
                )
                return True
            elif self.obstacle_detected:
                self.stop_robot()
                self.previous_state = self.state
                self.state = SystemState.OBSTACLE_HOLD
                self.get_logger().warn(
                    f"[LIDAR SAFETY] Obstacle detected within {self.lidar_danger_dist}m! "
                    "Pausing backtracking (Baseline C)."
                )
                return True
        return False

    def _tick_obstacle_hold(self) -> bool:
        if self.state == SystemState.OBSTACLE_HOLD:
            self.stop_robot()
            if not self.obstacle_detected:
                self.get_logger().info("[LIDAR SAFETY] Obstacle cleared. Resuming backtracking.")
                self.state = self.previous_state
            return True
        return False

    def _tick_td3_avoidance(self) -> bool:
        if self.state == SystemState.LOCAL_TD3_AVOIDANCE:
            self.td3_avoid_step += 1
            self.perform_scan_matching_correction()

            if self.active_target_wp is None:
                self.select_next_waypoint()
                if self.active_target_wp is None:
                    self.state = SystemState.HANDOVER_TO_ARUCO
                    return True

            dx = self.active_target_wp.x - self.current_x
            dy = self.active_target_wp.y - self.current_y
            dist_to_wp = math.hypot(dx, dy)

            # Condition 1: Waypoint reached during bypass maneuver
            if dist_to_wp <= self.wp_reach_radius * 1.5:
                self.get_logger().info(
                    f"[TD3 AVOIDANCE] Target WP reached ({dist_to_wp:.2f}m)! "
                    f"Applying Layer 3 ICP Drift Reset."
                )
                self.perform_scan_matching_correction()
                self.check_proximity_or_next_waypoint()
                return True

            # Condition 2: Obstacle bypassed and line-of-sight to post-obstacle WP clear
            los_clear = check_line_of_sight_clear(
                self.latest_raw_ranges,
                self.current_x, self.current_y, self.current_theta,
                self.active_target_wp.x, self.active_target_wp.y,
                clearance_dist=self.td3_clearance_dist
            )
            if self.td3_avoid_step >= 10 and (not self.obstacle_detected) and los_clear:
                self.get_logger().info(
                    f"[TD3 AVOIDANCE] Obstacle bypassed after {self.td3_avoid_step} steps! "
                    f"Engaging Layer 3: 2D ICP Drift Reset & returning to breadcrumbs."
                )
                self.stop_robot()
                self.perform_scan_matching_correction()
                self.state = SystemState.BACKTRACKING_ROTATE
                return True

            # Condition 3: Avoidance maneuver timeout
            if self.td3_avoid_step > self.td3_max_avoid_steps:
                self.get_logger().warn(
                    f"[TD3 AVOIDANCE] Maneuver reached step budget ({self.td3_avoid_step} steps). "
                    f"Advancing WP and resuming backtrack."
                )
                self.stop_robot()
                self.perform_scan_matching_correction()
                self.check_proximity_or_next_waypoint()
                self.state = SystemState.BACKTRACKING_ROTATE
                return True

            # Execute TD3 inference (normalize state with policy training constants, clip outputs to runtime limits)
            td3_norm_v = float(getattr(self, "td3_norm_max_v", 0.15))
            td3_norm_w = float(getattr(self, "td3_norm_max_w", 0.60))
            state_vec = extract_state_vector(
                self.latest_raw_ranges,
                self.current_x, self.current_y, self.current_theta,
                self.active_target_wp.x, self.active_target_wp.y,
                self.last_cmd_v, self.last_cmd_w,
                max_v=td3_norm_v, max_w=td3_norm_w
            )
            # Section 4 enters LOCAL_TD3_AVOIDANCE only while td3_policy is loaded.
            v_cmd, w_cmd = cast(TD3LocalAvoidancePolicy, self.td3_policy).predict(state_vec)

            cmd = Twist()
            cmd.linear.x = max(0.03, min(self.v_max, float(v_cmd)))
            cmd.angular.z = max(-self.w_max, min(self.w_max, float(w_cmd)))
            self.last_cmd_v = cmd.linear.x
            self.last_cmd_w = cmd.angular.z
            self.publish_cmd_vel_safe(cmd)
            return True
        return False

    def _tick_backtracking_and_docking(self, now: Any) -> None:
        if self.state in [SystemState.BACKTRACKING_ROTATE, SystemState.BACKTRACKING_TRANSLATE,
                          SystemState.BACKTRACKING_HYBRID]:
            self.perform_scan_matching_correction()
            if self.dynamic_tracker is not None:
                self._update_dynamic_tracker(now.nanoseconds / 1e9)

        if self.state == SystemState.BACKTRACKING_ROTATE:
            if self.active_target_wp is None:
                self.select_next_waypoint()
                return

            dx = self.active_target_wp.x - self.current_x
            dy = self.active_target_wp.y - self.current_y
            dist_to_wp = math.hypot(dx, dy)

            # Skip rotation and advance immediately if waypoint is already reached within reach radius
            if dist_to_wp <= self.wp_reach_radius:
                self.get_logger().info(
                    f"Target WP ({self.active_target_wp.x:.2f}, {self.active_target_wp.y:.2f}) reached "
                    f"({dist_to_wp:.2f}m <= {self.wp_reach_radius}m). Advancing to next WP."
                )
                self.check_proximity_or_next_waypoint()
                return

            target_heading = math.atan2(dy, dx)
            heading_diff = normalize_angle(target_heading - self.current_theta)

            if abs(heading_diff) > self.heading_tol:
                # In-place pure rotation
                cmd = Twist()
                cmd.linear.x = 0.0
                angular_speed = self.kp_ang * heading_diff
                # Clamp to safe angular speed limits
                cmd.angular.z = max(-self.w_max, min(self.w_max, angular_speed))
                self.last_cmd_v = cmd.linear.x
                self.last_cmd_w = cmd.angular.z
                self.publish_cmd_vel_safe(cmd)
            else:
                # Target heading aligned
                self.stop_robot()
                if self.enable_hybrid:
                    self.state = SystemState.BACKTRACKING_HYBRID
                    self.get_logger().info(
                        "Heading aligned. Transitioning to BACKTRACKING_HYBRID "
                        "(Continuous Pure Pursuit + Residual RL).")
                else:
                    self.state = SystemState.BACKTRACKING_TRANSLATE
                    self.get_logger().info("Heading aligned. Transitioning to BACKTRACKING_TRANSLATE.")

        elif self.state == SystemState.BACKTRACKING_TRANSLATE:
            if self.active_target_wp is None:
                self.select_next_waypoint()
                return

            dx = self.active_target_wp.x - self.current_x
            dy = self.active_target_wp.y - self.current_y
            dist_to_wp = math.hypot(dx, dy)
            target_heading = math.atan2(dy, dx)
            heading_diff = normalize_angle(target_heading - self.current_theta)

            # If heading diverged substantially, re-align
            if abs(heading_diff) > (self.heading_tol * 2.5):
                self.stop_robot()
                self.state = SystemState.BACKTRACKING_ROTATE
                return

            if dist_to_wp > self.wp_reach_radius:
                # Drive forward with minor steering correction
                cmd = Twist()
                lin_speed = self.kp_lin * dist_to_wp
                cmd.linear.x = max(0.03, min(self.v_max, lin_speed))
                cmd.angular.z = max(-self.w_max, min(self.w_max, self.kp_ang * 0.5 * heading_diff))
                self.last_cmd_v = cmd.linear.x
                self.last_cmd_w = cmd.angular.z
                self.publish_cmd_vel_safe(cmd)
            else:
                # Waypoint reached
                self.stop_robot()
                self.get_logger().info(
                    f"Reached Waypoint ({self.active_target_wp.x:.2f}, {self.active_target_wp.y:.2f})."
                )
                self.check_proximity_or_next_waypoint()

        elif self.state == SystemState.BACKTRACKING_HYBRID:
            # 1. Base Camp Arrival & Proximity Check
            dist_to_origin = 999.0
            if self.start_pose:
                dist_to_origin = self.start_pose.distance_to(self.current_x, self.current_y)

            if dist_to_origin <= self.wp_reach_radius:
                self.stop_robot()
                self.get_logger().info(
                    f">>> [HYBRID RECOVERY] Base camp origin reached (dist={dist_to_origin*100.0:.1f}cm <= "
                    f"{self.wp_reach_radius*100.0:.1f}cm). MISSION_COMPLETE! <<<"
                )
                self.state = SystemState.MISSION_COMPLETE
                return

            if self.use_aruco_docking and dist_to_origin <= self.docking_dist_th:
                self.stop_robot()
                self.get_logger().info(
                    f"[HYBRID RECOVERY] Within docking perimeter ({dist_to_origin:.2f}m). Handing over to ArUco."
                )
                self.state = SystemState.HANDOVER_TO_ARUCO
                return

            # 2. Prune nearby passed waypoints while protecting the final base-camp anchor (start_pose)
            while len(self.waypoint_stack) > 1:
                top_wp = self.waypoint_stack[-1]
                d = top_wp.distance_to(self.current_x, self.current_y)
                dx_wp = top_wp.x - self.current_x
                dy_wp = top_wp.y - self.current_y
                forward_proj = dx_wp * math.cos(self.current_theta) + dy_wp * math.sin(self.current_theta)
                # Only prune waypoints within 0.22m or closely behind the robot (< 0.60m)
                if d < 0.22 or (d < 0.60 and forward_proj < -0.05):
                    self.waypoint_stack.pop()
                else:
                    break

            # 3. Target Waypoint Selection (Lookahead Pure Pursuit)
            target_wp = None
            if len(self.waypoint_stack) > 0:
                for wp in reversed(self.waypoint_stack):
                    if wp.distance_to(self.current_x, self.current_y) >= self.lookahead_dist:
                        target_wp = wp
                        break
                if target_wp is None:
                    target_wp = self.waypoint_stack[-1]
            elif self.start_pose:
                target_wp = self.start_pose

            if target_wp is None:
                self.stop_robot()
                self.state = SystemState.MISSION_COMPLETE
                return

            self.active_target_wp = target_wp

            dx = target_wp.x - self.current_x
            dy = target_wp.y - self.current_y
            dist_to_target = math.hypot(dx, dy)
            target_heading = math.atan2(dy, dx)
            alpha = normalize_angle(target_heading - self.current_theta)

            # If heading diverged substantially (> 95 deg), re-align with quick pivot
            if abs(alpha) > 1.65:
                self.stop_robot()
                self.state = SystemState.BACKTRACKING_ROTATE
                return

            # 4. Pure Pursuit Curvature and Regulated Velocity
            L_d = max(0.25, min(self.lookahead_dist, dist_to_target))
            curvature = 2.0 * math.sin(alpha) / L_d
            w_pp = self.v_max * curvature
            w_pp = max(-self.w_max, min(self.w_max, w_pp))

            # Regulated speed: keep robust velocity on tunnel straightaways while respecting v_max
            v_floor = min(0.14, 0.7 * self.v_max)
            v_regulated = self.v_max / (1.0 + 0.6 * abs(curvature))
            v_regulated = max(v_floor, min(self.v_max, v_regulated))

            # 5. Continuous Residual RL (TD3) Obstacle Avoidance & Wall Repulsion
            if self.enable_td3_avoidance and self.td3_policy is not None and len(self.latest_raw_ranges) > 0:
                td3_norm_v = float(getattr(self, "td3_norm_max_v", 0.15))
                td3_norm_w = float(getattr(self, "td3_norm_max_w", 0.60))
                state_vec = extract_state_vector(
                    self.latest_raw_ranges,
                    self.current_x, self.current_y, self.current_theta,
                    target_wp.x, target_wp.y,
                    self.last_cmd_v, self.last_cmd_w,
                    max_v=td3_norm_v, max_w=td3_norm_w
                )
                v_td3, w_td3 = self.td3_policy.predict(state_vec)

                if self.td3_obstacle_detected:
                    # Obstacle nearby: RL obstacle avoidance takes dominance
                    w_blend = 0.85 * w_td3 + 0.15 * w_pp
                    v_blend = min(v_regulated, max(v_floor, float(v_td3)))
                else:
                    # Clear corridor: Pure Pursuit line tracking with smooth RL wall repulsion & slip residual
                    w_blend = 0.55 * w_pp + 0.45 * w_td3
                    v_blend = v_regulated
            else:
                w_blend = w_pp
                v_blend = v_regulated

            # 6. Proportional Deceleration when approaching base camp
            if dist_to_origin <= self.docking_dist_th:
                v_blend = max(min(0.08, v_floor), min(v_blend, 0.50 * dist_to_origin))

            cmd = Twist()
            cmd.linear.x = max(min(0.08, v_floor), min(self.v_max, float(v_blend)))
            cmd.angular.z = max(-self.w_max, min(self.w_max, float(w_blend)))
            self.last_cmd_v = cmd.linear.x
            self.last_cmd_w = cmd.angular.z
            self.publish_cmd_vel_safe(cmd)

        # 6. Handover to ArUco Visual Docking
        elif self.state == SystemState.HANDOVER_TO_ARUCO:
            self.stop_robot()
            if not self.use_aruco_docking:
                self.get_logger().info(
                    "ArUco docking disabled (use_aruco_docking=False). MISSION_COMPLETE at base camp.")
                self.state = SystemState.MISSION_COMPLETE
                return

            self.aruco_start_time = self.get_clock().now()
            trigger_msg = Bool()
            trigger_msg.data = True
            self.pub_dock_trigger.publish(trigger_msg)
            self.get_logger().info("Triggered ArUco Precision Docking Node. Handing over control.")
            self.state = SystemState.ARUCO_DOCKING

        elif self.state == SystemState.ARUCO_DOCKING:
            # Backup safety timeout in case aruco node or camera stalls
            if self.aruco_start_time is not None:
                elapsed = (now - self.aruco_start_time).nanoseconds / 1e9
                if elapsed > self.aruco_timeout:
                    if self._route_localizer is not None:
                        # A timeout supplies no evidence of arrival. Cancel once and await operator recovery.
                        self.cancel_aruco_docking()
                        self.stop_robot()
                        self._dock_timed_out = True
                        self.state = SystemState.HANDOVER_TO_ARUCO
                        self.get_logger().warn("ArUco docking timed out. Arrival unconfirmed.")
                        return
                    self.get_logger().warn(
                        "[RECOVERY TIMEOUT] ArUco docking exceeded backup timeout "
                        f"({elapsed:.1f}s > {self.aruco_timeout}s). "
                        "Marking MISSION_COMPLETE at current location."
                    )
                    self.cancel_aruco_docking()
                    self.stop_robot()
                    self.state = SystemState.MISSION_COMPLETE

        elif self.state == SystemState.MISSION_COMPLETE:
            self.stop_robot()
            # Transition back to NORMAL_TELEOP on link restoration is handled consistently in Section 0.

    def _match_points(self, match_pts, scan_pts):
        """Points of one scan in base_link: every beam when the scan came through cb_scan, else the given subset."""
        if match_pts is not None or scan_pts is None or getattr(self, "apply_lidar_offset_to_return_pipeline", False):
            return match_pts if match_pts is not None else scan_pts
        pts = np.array(scan_pts, dtype=np.float32)
        pts[:, 0] += float(getattr(self, "pre_disconnect_scan_offset_x_m", DEFAULT_LIDAR_OFFSET_X))
        return pts

    def _odometry_pose(self, x: float, y: float, theta: float) -> Tuple[float, float, float]:
        """The odometry pose behind a corrected pose: the inverse of the correction in use."""
        c, s = math.cos(self.corr_th), math.sin(self.corr_th)
        dx, dy = x - self.corr_x, y - self.corr_y
        return c * dx + s * dy, -s * dx + c * dy, normalize_angle(theta - self.corr_th)

    def perform_scan_matching_correction(self):
        """
        Refines (self.current_x, self.current_y, self.current_theta) using 2D LiDAR scan matching.
        Eliminates accumulated wheel odometry slip during backtracking by maintaining a persistent SE(2) correction.

        A match measures where the robot was when the scan was taken, relative to where it was when the reference scan
        was taken. Both poses are therefore those of the scans, not the pose at this moment or at the logging of the
        waypoint, and all points are in base_link like the poses. Mixing them moved a pose that was right by up to 0.4 m
        (#139).
        """
        if (
            not self.enable_scan_matching or getattr(self, "_route_localizer", None) is not None
            or self.latest_scan_pts is None or self.active_target_wp is None
        ):
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return

        ref_wp = self.active_target_wp
        ref_scan = ref_wp.scan_pts
        is_start_match = False
        if self.start_pose and self.start_scan_pts is not None:
            dist_orig = self.start_pose.distance_to(self.current_x, self.current_y)
            if dist_orig <= max(self.docking_dist_th, 0.80):
                ref_wp = self.start_pose
                ref_scan = self.start_scan_pts
                is_start_match = True

        if ref_scan is None:
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return

        # Believed pose at the time of the scan, and of the reference scan. Waypoints logged while the LiDAR is silent
        # keep its last scan, so the way between the two scans limits a match as well.
        scan_pose, ref_pose = self._known_scan_pose(), getattr(ref_wp, "scan_pose", None)
        if (scan_pose is None and getattr(self, "_latest_match_pts", None) is not None) or (
            ref_pose is None and getattr(ref_wp, "match_pts", None) is not None
        ):
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return      # a scan from nobody knows where
        px, py, pth = scan_pose or (self.current_x, self.current_y, self.current_theta)
        wx, wy, wp_th = ref_pose or (ref_wp.x, ref_wp.y, ref_wp.theta)
        dist_to_wp = max(ref_wp.distance_to(self.current_x, self.current_y), math.hypot(px - wx, py - wy))
        max_match_d = max(self.scan_match_max_dist, 0.80) if is_start_match else self.scan_match_max_dist
        if dist_to_wp > max_match_d:
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return

        # ICP cache: at most one ICP run per received scan (unifies the 2x/loop call sites)
        scan_stamp = getattr(self, "latest_scan_stamp_sec", None)
        refused_stamp, refused_by = getattr(self, "_icp_refused", (None, None))
        if scan_stamp is not None and (
            getattr(self, "_icp_done_scan_stamp", None) == scan_stamp
            or (refused_stamp == scan_stamp and refused_by is ref_wp)       # the same question gives the same answer
        ):
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return

        src_pts = self._match_points(getattr(self, "_latest_match_pts", None), self.latest_scan_pts)
        ref_pts = self._match_points(getattr(ref_wp, "match_pts", None), ref_scan)

        # Filter out scan points belonging to confirmed dynamic obstacles so moving cylinders
        # cannot drag the static-background ICP estimate into drift. Too few points left means no match, not all points.
        dyn_tracks = getattr(self, "latest_dynamic_tracks", None)
        if dyn_tracks and len(src_pts) >= 20:
            c_r, s_r = math.cos(pth), math.sin(pth)
            keep_mask = np.ones(len(src_pts), dtype=bool)
            for trk in dyn_tracks:
                if not getattr(trk, "is_confirmed", False):
                    continue
                dxw = trk.x - px
                dyw = trk.y - py
                if dxw * dxw + dyw * dyw > 6.25:
                    continue
                xb = c_r * dxw + s_r * dyw
                yb = -s_r * dxw + c_r * dyw
                rad_m = float(getattr(trk, "radius", 0.18)) + 0.18
                keep_mask &= ((src_pts[:, 0] - xb) ** 2 + (src_pts[:, 1] - yb) ** 2) > (rad_m * rad_m)
            src_pts = src_pts[keep_mask]

        # Reject 1D-degenerate straight-wall scans. The limits below are for every second beam: with all of them the
        # neighbours on a wall nearer than 1.1 m are less than 2 cm apart and would not count.
        beam_pts = src_pts[::2] if getattr(self, "_latest_match_pts", None) is not None else src_pts
        y_eig_degenerate = False
        if len(beam_pts) >= 15:
            centered = beam_pts - np.mean(beam_pts, axis=0, keepdims=True)
            cov = (centered.T @ centered) / float(len(beam_pts))
            tr_c = float(cov[0, 0] + cov[1, 1])
            if tr_c > 1e-6:
                disc_c = math.sqrt(max(0.0, (float(cov[0, 0] - cov[1, 1])) ** 2 + 4.0 * float(cov[0, 1]) ** 2))
                lam_max = 0.5 * (tr_c + disc_c)
                lam_min = max(0.0, 0.5 * (tr_c - disc_c))
                if lam_max > 1e-6 and (lam_min / lam_max) < 0.045:
                    self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
                    return
                if is_start_match:
                    c_w = math.cos(pth)
                    s_w = math.sin(pth)
                    checked_h_yy = False
                    if len(beam_pts) >= 16:
                        wx_p = c_w * beam_pts[:, 0] - s_w * beam_pts[:, 1]
                        wy_p = s_w * beam_pts[:, 0] + c_w * beam_pts[:, 1]
                        dwx = np.diff(wx_p)
                        dwy = np.diff(wy_p)
                        seg_d2 = dwx * dwx + dwy * dwy
                        valid_seg = (seg_d2 > 4e-4) & (seg_d2 < 0.1225)
                        if int(np.count_nonzero(valid_seg)) >= 10:
                            checked_h_yy = True
                            h_yy = float(np.mean((dwx[valid_seg] ** 2) / seg_d2[valid_seg]))
                            if h_yy < 0.04:
                                y_eig_degenerate = True
                    if not checked_h_yy:
                        wy_c = s_w * centered[:, 0] + c_w * centered[:, 1]
                        var_wy = float(np.mean(wy_c * wy_c))
                        if (var_wy / max(tr_c, 1e-6)) < 0.08:
                            y_eig_degenerate = True

        # Initial guess: the robot at the scan, seen from the reference scan
        c_th, s_th = math.cos(wp_th), math.sin(wp_th)
        guess = (
            c_th * (px - wx) + s_th * (py - wy),
            -s_th * (px - wx) + c_th * (py - wy),
            normalize_angle(pth - wp_th),
        )
        spike_ratio = float(getattr(self, "latest_scan_spike_ratio", 0.0))
        self._icp_refused = (scan_stamp, ref_wp)        # until it is accepted below
        self._icp_run_count = getattr(self, "_icp_run_count", 0) + 1
        # Point to line, with the believed pose as prior: a long wall alone leaves the position along it as it is,
        # where nearest points of the wall ends and of new debris used to pull it.
        # No search over turned guesses: a yaw innovation of 0.14 rad is refused below anyway.
        dx_rel, dy_rel, dth_rel, ok, icp_stats = pl_icp_se2_map(
            src_pts, ref_pts, odom_prior=guess, initial_guess=guess, yaw_seeds=(),
        )
        if not ok and is_start_match and spike_ratio < 0.03:
            # Rescue for a clean start scan with more than 0.30 m of drift: search wider, judge the result as strictly
            dx_rel, dy_rel, dth_rel, ok, icp_stats = pl_icp_se2_map(
                src_pts, ref_pts, odom_prior=guess, initial_guess=guess, yaw_seeds=(), corr_thresh_m=0.38,
            )
        num_inliers = int(icp_stats.get("num_inliers", 0))
        inlier_ratio = float(icp_stats.get("inlier_ratio", 0.0))
        # Something flat that moved in front of the robot fits as well as a robot that moved. So the whole scan must fit
        # better than from the believed pose, and what fits must not be one straight piece, the less so the smaller its
        # share is.
        if float(icp_stats.get("misfit_change", -1.0)) >= 0.0 or (
            float(icp_stats.get("inlier_shape", 1.0)) < (0.045 if inlier_ratio >= 0.65 else 0.10)
        ):
            ok = False
        mean_err = float(icp_stats.get("final_err", 99.0))
        # Pure sensor/ICP observation classifier (no simulation-parameter reference)
        is_scan_corrupted = bool(spike_ratio >= 0.03 or inlier_ratio < 0.65 or mean_err > 0.08)
        self.last_icp_stats = {
            "spike_ratio": spike_ratio,
            "num_inliers": num_inliers,
            "inlier_ratio": inlier_ratio,
            "mean_err": mean_err,
            "is_scan_corrupted": is_scan_corrupted,
            "is_start_match": is_start_match,
            "ok": bool(ok),
        }

        if is_start_match:
            diag_n = getattr(self, "_start_icp_diag_count", 0)
            if diag_n % 5 == 0:
                self.get_logger().info(
                    f"[ICP_START_DIAG #{diag_n}] ok={int(bool(ok))} corrupt={int(is_scan_corrupted)} "
                    f"spk={spike_ratio:.4f} inl={inlier_ratio:.3f} ({num_inliers}) "
                    f"merr={mean_err:.4f} y_deg={int(y_eig_degenerate)}"
                )
            self._start_icp_diag_count = diag_n + 1
        if not ok:
            return

        # Measured pose of the robot at the time of the scan
        x_meas = wx + (c_th * dx_rel - s_th * dy_rel)
        y_meas = wy + (s_th * dx_rel + c_th * dy_rel)
        th_meas = normalize_angle(wp_th + dth_rel)

        # Robot-pose innovation outlier rejection:
        # - Corrupted/low-quality scans keep Step A conservative guard (0.12m jump / 0.16m drift cap)
        # - Clean high-quality start-anchor scans restore 0.38m jump / 0.42m drift cap for real drift
        if is_start_match:
            clean = not is_scan_corrupted and num_inliers >= 25
            max_p_jump, drift_cap = (0.38, 0.42) if clean else (0.12, 0.16)
        else:
            max_p_jump, drift_cap = 0.13, 0.14
        if math.hypot(x_meas - px, y_meas - py) >= max_p_jump or abs(normalize_angle(th_meas - pth)) >= 0.14:
            return

        old_corr = (self.corr_x, self.corr_y, self.corr_th)
        raw_x, raw_y, raw_th = self._odometry_pose(px, py, pth)     # at the time of the scan
        alpha = self.scan_match_weight
        x_blend = (1.0 - alpha) * px + alpha * x_meas
        if y_eig_degenerate or is_scan_corrupted:
            y_blend, th_blend, new_corr_th = py, pth, self.corr_th
        else:
            y_blend = (1.0 - alpha) * py + alpha * y_meas
            th_blend = normalize_angle(pth + alpha * normalize_angle(th_meas - pth))
            new_corr_th = normalize_angle(th_blend - raw_th)

        # Guard against cumulative false-ICP debris/wall-slip runaway (robot-frame displacement & yaw)
        robot_drift_old = math.hypot(px - raw_x, py - raw_y)
        robot_drift_new = math.hypot(x_blend - raw_x, y_blend - raw_y)
        if (robot_drift_new > drift_cap and robot_drift_new > robot_drift_old) or (
            abs(new_corr_th) > 0.06 and abs(new_corr_th) > abs(self.corr_th)
        ):
            self._icp_skip_count = getattr(self, "_icp_skip_count", 0) + 1
            return

        c_c, s_c = math.cos(new_corr_th), math.sin(new_corr_th)
        self.corr_x = x_blend - (raw_x * c_c - raw_y * s_c)
        self.corr_y = y_blend - (raw_x * s_c + raw_y * c_c)
        self.corr_th = new_corr_th
        new_corr = (self.corr_x, self.corr_y, self.corr_th)
        pre_corr = getattr(self, "_pre_disconnect_corrector", None)
        if pre_corr is not None:
            pre_corr.sync_external_correction(*new_corr)
        for part in ("dynamic_tracker", "cbf_shield", "semantic_cache", "local_planner", "crossing_scheduler"):
            obj = getattr(self, part, None)
            if obj is not None and hasattr(obj, "sync_icp_correction"):
                obj.sync_icp_correction(old_corr, new_corr)
        if getattr(self, "latest_scan_pose", None) is not None:
            self.latest_scan_pose = (x_blend, y_blend, th_blend)

        # The pose now: the new correction applied to the latest odometry
        self.current_x = self.corr_x + self.raw_odom_x * c_c - self.raw_odom_y * s_c
        self.current_y = self.corr_y + self.raw_odom_x * s_c + self.raw_odom_y * c_c
        self.current_theta = normalize_angle(self.raw_odom_theta + self.corr_th)

        self.scan_match_count += 1
        self._icp_done_scan_stamp = scan_stamp
        if self.scan_match_count % 10 == 1:
            self.get_logger().info(
                f"[LIDAR SCAN MATCH #{self.scan_match_count}] Drift Compensated: "
                f"Pose=({self.current_x:.2f}, {self.current_y:.2f}, {math.degrees(self.current_theta):.1f}°) | "
                f"Offset=({self.corr_x:.3f}, {self.corr_y:.3f}, {math.degrees(self.corr_th):.1f}°) | "
                f"spk={spike_ratio:.3f} inl={inlier_ratio:.2f} merr={mean_err:.3f} "
                f"corrupt={int(is_scan_corrupted)}"
            )

    def check_proximity_or_next_waypoint(self):
        """Check if robot is within origin, or fetch next backtrack waypoint."""
        if self.start_pose:
            dist_to_origin = self.start_pose.distance_to(self.current_x, self.current_y)
            if self.use_aruco_docking and dist_to_origin <= self.docking_dist_th:
                self.get_logger().info(
                    f"Robot arrived within docking perimeter ({dist_to_origin:.2f}m <= {self.docking_dist_th}m). "
                    f"Switching to ArUco Visual Docking."
                )
                self.state = SystemState.HANDOVER_TO_ARUCO
                return
            elif not self.use_aruco_docking and self._home_reached(dist_to_origin):
                self.get_logger().info(
                    f"Robot arrived at base camp origin ({dist_to_origin:.2f}m <= {self.wp_reach_radius}m). "
                    f"MISSION_COMPLETE."
                )
                self.stop_robot()
                self.state = SystemState.MISSION_COMPLETE
                return

        self._advance_waypoint(announce=True)

    def select_next_waypoint(self):
        self._advance_waypoint(announce=False)

    def _advance_waypoint(self, announce: bool) -> None:
        """Pop the next backtrack waypoint and head for it. With the stack empty, head for start_pose while it is
        farther than wp_reach_radius (only without ArUco docking), otherwise stop and finish."""
        if len(self.waypoint_stack) > 0:
            self.active_target_wp = self.waypoint_stack.pop()
            if announce:
                self.get_logger().info(
                    f"Next backtrack WP: ({self.active_target_wp.x:.2f}, {self.active_target_wp.y:.2f}). "
                    f"Remaining stack size: {len(self.waypoint_stack)}"
                )
            self._choose_backtracking_state(self.active_target_wp)
        elif (
            self.start_pose
            and ((not self.use_aruco_docking
                  and self.start_pose.distance_to(self.current_x, self.current_y) > self.wp_reach_radius)
                 or (self._route_localizer is not None and self.use_aruco_docking
                     and self.start_pose.distance_to(self.current_x, self.current_y) > self.docking_dist_th))
        ):
            self.active_target_wp = self.start_pose
            self.state = SystemState.BACKTRACKING_ROTATE
        else:
            if announce:
                self.get_logger().info("All backtracked waypoints exhausted. Mission complete.")
            self.stop_robot()
            self.state = (SystemState.MISSION_COMPLETE if not self.use_aruco_docking
                          else SystemState.HANDOVER_TO_ARUCO)

    def _choose_backtracking_state(self, target: Waypoint) -> None:
        """BACKTRACKING_ROTATE while the heading to target is off by more than heading_tol, otherwise HYBRID, or
        TRANSLATE without hybrid tracking."""
        dx = target.x - self.current_x
        dy = target.y - self.current_y
        target_heading = math.atan2(dy, dx)
        heading_diff = abs(normalize_angle(target_heading - self.current_theta))
        if heading_diff > self.heading_tol:
            self.state = SystemState.BACKTRACKING_ROTATE
        else:
            self.state = (SystemState.BACKTRACKING_HYBRID if self.enable_hybrid
                          else SystemState.BACKTRACKING_TRANSLATE)

    def trigger_emergency_transition(self):
        self.stop_robot()
        self.state = SystemState.EMERGENCY_STOP
        self._look_until = None
        self.recovery_step_count = 0
        if self.context_rl_policy is not None and (not self.enable_teleop_rl_warmup):
            self.context_rl_policy.reset()

        # Trigger onboard blackbox recorder to save sensor and camera data locally
        bb_msg = Bool()
        bb_msg.data = True
        self.pub_blackbox_trigger.publish(bb_msg)

    def cancel_aruco_docking(self):
        """Immediately cancel any active ArUco visual docking via /aruco/dock_trigger=False."""
        pub = getattr(self, "pub_dock_trigger", None)
        if pub is None:
            return
        try:
            cancel_msg = Bool()
            cancel_msg.data = False
            pub.publish(cancel_msg)
        except Exception:
            pass

    def _zero_twist(self) -> Any:
        if Twist is not Any:
            return Twist()
        from types import SimpleNamespace
        return SimpleNamespace(
            linear=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        )

    def inhibit_command_output(self, reason: str = "") -> None:
        """Atomically block non-zero commands BEFORE waiting for _cmd_lock, then emit zero."""
        inhibit_ev = getattr(self, "_cmd_inhibit_event", None)
        if inhibit_ev is None:
            inhibit_ev = threading.Event()
            self._cmd_inhibit_event = inhibit_ev
        inhibit_ev.set()
        self._cmd_inhibit_reason = str(reason)
        self.stop_robot()

    def clear_command_inhibit(self) -> None:
        """Explicitly clear command inhibition on verified re-arm."""
        inhibit_ev = getattr(self, "_cmd_inhibit_event", None)
        if inhibit_ev is not None:
            inhibit_ev.clear()
        self._cmd_inhibit_reason = ""

    def _release_accepted_command(self, now_ns: int) -> None:
        """Robust CBF on: publish at the start of a tick what the last tick accepted, as the model assumes (#111)."""
        output = getattr(self, "cbf_output", None)
        if output is None:
            return
        self._tick_start_ns = now_ns
        command = output.begin_tick(now_ns // 1_000_000)
        if self.state in (SystemState.NORMAL_TELEOP, SystemState.ARUCO_DOCKING):
            output.stop(other_driver=True)      # the operator or the docking node drives, without this filter
        if command is not None:
            self.last_cmd_v, self.last_cmd_w = command
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = command
            self._publish_unless_inhibited(cmd)

    def _request_command(self, output: RobustCbfOutput, v: float, w: float) -> bool:
        """Robust CBF on: ask for the command of the next tick, stop the robot when it is refused."""
        self.last_cmd_v, self.last_cmd_w = output.active    # the callers left their wish here; keep what is applied
        now_ns = self.get_clock().now().nanoseconds
        at_rest = (abs(self.actual_v) <= 0.005 and abs(self.actual_w) <= 0.02
                   and 0 <= now_ns - self._odom_rx_ns <= 200_000_000)
        if (v != 0.0 or w != 0.0) and output.request(
            v, w, self._robust_cbf_view(output), now_ns - self._tick_start_ns, at_rest
        ):
            return True
        if output.active != (0.0, 0.0):
            self.get_logger().warn(f"[ROBUST_CBF] stop: {output.reason}", throttle_duration_sec=1.0)
        self.stop_robot()
        return False

    def _robust_cbf_view(self, output: RobustCbfOutput) -> Optional[ObstacleView]:
        """The latest scan and the confirmed movers for the gate, or None when the scan cannot be used.

        The view is as old as the oldest beam. Drivers disagree on which end of a turn they stamp (the one of the LDS-01
        reads the whole turn first), so a turn is added to the age of the stamp; simulated scans have scan_time 0.
        """
        stamp, increment = self.latest_scan_stamp_sec, self.latest_scan_angle_increment
        if (stamp is None or increment is None or not self.latest_raw_ranges or not self._scan_angles_finite()
                or not 0.0 <= self.latest_scan_time_s <= 1.0):
            return None
        oldest_ms = math.floor(1000.0 * (stamp - self.latest_scan_time_s) + 1e-3)
        age_ms = self._tick_start_ns // 1_000_000 - output.late_ms - oldest_ms
        c, s = math.cos(self.current_theta), math.sin(self.current_theta)
        movers = []
        for t in self.latest_dynamic_tracks or ():
            if t.is_confirmed:
                dx, dy = t.x - self.current_x, t.y - self.current_y
                movers.append((c * dx + s * dy, c * dy - s * dx, c * t.vx + s * t.vy, c * t.vy - s * t.vx, t.radius))
        return obstacle_view(output.slot_ms - max(0, age_ms), self.latest_raw_ranges, self.latest_scan_angle_min,
                             increment, DEFAULT_LIDAR_OFFSET_X, movers, directional=output.directional)

    def publish_cmd_vel_safe(self, cmd: Any) -> bool:
        """Publish cmd_vel. With the robust CBF on, a recovery command is only requested here: what it accepts goes out
        at the start of the next tick, and False means that the robot is being stopped. Teleop is never filtered."""
        if not (math.isfinite(float(cmd.linear.x)) and math.isfinite(float(cmd.angular.z))):
            self.get_logger().error("a speed that is not a number was asked for: stopping", throttle_duration_sec=1.0)
            self.stop_robot()
            return False
        output = getattr(self, "cbf_output", None)
        clearance = getattr(self, "_return_clearance", None)
        if clearance is not None and self.state != SystemState.NORMAL_TELEOP:
            if getattr(self, "_scan_is_empty", False):
                self.last_cmd_v = cmd.linear.x = 0.0
                self.last_cmd_w = cmd.angular.z = 0.0
            else:
                # Keep the safety filter's curvature. The stale-scan window plus one LDS-01 turn
                # allows time for the next observation. Never generate a new turn or reverse here.
                pose = (self.raw_odom_x, self.raw_odom_y, self.raw_odom_theta)
                points, _, lidar = self._map_scan()
                limit = clearance.limit(points, pose, SCAN_STALE_TIMEOUT_S + 0.20, lidar)
                if getattr(self, '_low_boxes', None) is not None:
                    limit = min(limit, self._low_boxes.front_limit(
                        self.get_clock().now().nanoseconds * 1e-9, pose, clearance.front + clearance.radius,
                        guard_retreat=_uses_box_route(self.state, self.fault_reason)))
                # At 5 Hz a newly inserted obstacle can stay unseen for 20 mm even at 0.10 m/s.
                if (self.start_pose is not None and not str(self.fault_reason).startswith("GAS_")
                        and self.start_pose.distance_to(self.current_x, self.current_y) <= self.shortcut_rejoin_dist_m):
                    limit = min(limit, 0.10)
                self._slow_down(cmd, limit, float(cmd.linear.x))
        elif getattr(self, "_scan_is_empty", False) and self.state != SystemState.NORMAL_TELEOP:
            self._slow_down(cmd, self.empty_scan_speed_max, float(cmd.linear.x))
        wheel_max = float(getattr(self, "wheel_speed_max", 0.0))
        if wheel_max > 0.0 and self.state != SystemState.NORMAL_TELEOP:
            self._slow_down(cmd, wheel_max, abs(float(cmd.linear.x)) + HALF_TRACK_M * abs(float(cmd.angular.z)))
        if output is not None and self.state != SystemState.NORMAL_TELEOP:
            return self._request_command(output, float(cmd.linear.x), float(cmd.angular.z))
        return self._publish_unless_inhibited(cmd)

    def _slow_down(self, cmd: Any, most: float, asked: float) -> None:
        """Bring what was asked down to the most allowed, on the same curve. The safety filter has already chosen the
        command: where the robot may stop it may also do the same slower, but not turn as fast at a lower speed (#148).
        """
        if asked > most:
            cmd.linear.x = self.last_cmd_v = float(cmd.linear.x) * most / asked
            cmd.angular.z = self.last_cmd_w = float(cmd.angular.z) * most / asked

    def _publish_unless_inhibited(self, cmd: Any) -> bool:
        """Publish cmd_vel under _cmd_lock, forcing zero if command inhibition is active."""
        lock = getattr(self, "_cmd_lock", None)
        guard = lock if lock is not None else nullcontext()
        inhibit_ev = getattr(self, "_cmd_inhibit_event", None)
        with guard:
            if inhibit_ev is not None and inhibit_ev.is_set():
                self.last_cmd_v = 0.0
                self.last_cmd_w = 0.0
                pub = getattr(self, "pub_cmd_vel", None)
                if pub is not None:
                    try:
                        pub.publish(self._zero_twist())
                    except Exception as exc:
                        self.get_logger().error(f"zero cmd_vel was not published: {exc!r}")
                return False
            self.pub_cmd_vel.publish(cmd)
            return True

    def stop_robot(self) -> bool:
        """Publish a zero command. Returns False when it could not be sent (the base may keep its last command)."""
        output = getattr(self, "cbf_output", None)
        if output is not None:
            output.stop()
        lock = getattr(self, "_cmd_lock", None)
        guard = lock if lock is not None else nullcontext()
        with guard:
            self.last_cmd_v = 0.0
            self.last_cmd_w = 0.0
            pub = getattr(self, "pub_cmd_vel", None)
            if pub is None or (rclpy is not None and not rclpy.ok()):
                return False
            try:
                pub.publish(self._zero_twist())
            except Exception as exc:
                self.get_logger().error(f"zero cmd_vel was not published: {exc!r}")
                return False
            return True


def shutdown_controller_safely(node: Any, rclpy_shutdown_fn: Optional[Any] = None) -> None:
    """Signal-shielded shutdown sequence ensuring a second stop signal cannot abort cleanup."""
    in_main_thread = threading.current_thread() is threading.main_thread()
    prev_handlers: Dict[signal.Signals, Any] = {}
    if in_main_thread:
        for sig in STOP_SIGNALS:
            try:
                prev_handlers[sig] = signal.getsignal(sig)
                signal.signal(sig, signal.SIG_IGN)
            except (ValueError, OSError):
                pass

    def _stop_or_fail() -> None:
        if node.stop_robot() is False:
            raise RuntimeError("zero cmd_vel was not sent: the robot may keep its last command")

    def _default_rclpy_shutdown() -> None:
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()

    shutdown_fn = rclpy_shutdown_fn if rclpy_shutdown_fn is not None else _default_rclpy_shutdown
    steps = (
        ("inhibit_command_output", lambda: node.inhibit_command_output("SHUTDOWN")),
        ("stop_robot", _stop_or_fail),
        ("deliver_stop", lambda: time.sleep(STOP_DELIVERY_S)),
        ("destroy_node", node.destroy_node),
        ("rclpy_shutdown", shutdown_fn),
    )
    errors: List[Exception] = []
    try:
        for step_name, step_fn in steps:
            try:
                step_fn()
            except Exception as exc:
                errors.append(exc)
                try:
                    node.get_logger().error(f"shutdown step {step_name} failed: {exc!r}")
                except Exception:
                    pass
    finally:
        for sig, handler in prev_handlers.items():
            try:
                # None: the old handler was installed from C and cannot be put back; never stay on SIG_IGN
                signal.signal(sig, handler if handler is not None else signal.SIG_DFL)
            except (ValueError, OSError):
                pass
    if errors:
        raise errors[0]


def main(args=None):
    run_until_stop_signal(RecoveryController, shutdown_controller_safely, args)


if __name__ == '__main__':
    main()
