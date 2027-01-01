#!/usr/bin/env python3
"""
Fixed-Variable A/B Benchmark Runner for Disaster Autonomous Recovery:
Compares:
  1. Baseline: Current 4-layer hybrid recovery (recovery_strategy:=baseline)
  2. Proposed: Upgraded Layer-2 Rolling 2D Grid A* + Topological Shortcut
               + Unstuck Escape + Episode SE(2) Reset (recovery_strategy:=proposed)

Across identical fixed seeds, target depths, goal pools, and identical fallen-rock
coordinates across 5 distinct disaster environments/situations:
  - collapsed       : Collapsed building (12-20m, 3-6 rocks)
  - collapsed_heavy : Severe secondary collapse (14-20m, 6-9 rocks)
  - tunnel          : Underground disaster tunnel (10-16m, 3-6 rocks)
  - house           : Multi-room indoor apartment (7-12m, 2-4 rocks)
  - maze            : Tight inner maze + 2 dynamic moving obstacles (6-10m, 2-4 rocks)
"""

import argparse
import json
import math
import os
import random
import shlex
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
os.environ.setdefault("GAZEBO_IP", "127.0.0.1")
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(line_buffering=True)

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Empty
try:
    from gazebo_msgs.msg import ModelStates
    HAS_GAZEBO_MSGS = True
except ImportError:
    ModelStates = None
    HAS_GAZEBO_MSGS = False

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS_ROOT, "src", "disaster_recovery"))
from debris_utils import (  # noqa: E402
    delete_debris_entities,
    few_rocks_warning,
    rocks_of_trial,
    spawn_random_debris_cluster,
)
from disaster_recovery.local_grid_planner import RollingLocalGrid, astar_2d  # noqa: E402
from contact_evaluation import (  # noqa: E402
    ContactRun, LEGACY_VERSION, ScanFrames, summarize_contacts,
)


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


@dataclass
class ScenarioConfig:
    name: str
    label_ko: str
    world_file: str
    reset_pose: Tuple[float, float, float]
    max_step_size: float
    explore_x_range: Tuple[float, float]
    explore_y_range: Tuple[float, float]
    min_depth: float
    max_depth: float
    debris_min: int
    debris_max: int
    min_spacing: float
    outbound_timeout_sim: float
    return_timeout_base: float
    funnel_collapsed: bool = False
    use_guided_outbound: bool = False
    min_blackout_dist: float = 0.0
    min_checkpoints: int = 0
    doorway_keepouts: Tuple[Tuple[float, float, float], ...] = ()
    smoke_noise_prob: float = 0.0
    crossfire_dynamic: bool = False


WS_WORLDS = os.path.join(WS_ROOT, "src", "disaster_recovery", "worlds")

SCENARIOS: Dict[str, ScenarioConfig] = {
    "collapsed": ScenarioConfig(
        name="collapsed",
        label_ko="붕괴 건물 (기본 재난환경)",
        world_file=f"{WS_WORLDS}/disaster_collapsed_building.world",
        reset_pose=(0.0, -4.0, 1.5708),
        max_step_size=0.004,
        explore_x_range=(-2.0, 10.0),
        explore_y_range=(2.0, 12.0),
        min_depth=12.0,
        max_depth=20.0,
        debris_min=3,
        debris_max=6,
        min_spacing=1.20,
        outbound_timeout_sim=150.0,
        return_timeout_base=240.0,
        funnel_collapsed=True,
    ),
    "collapsed_heavy": ScenarioConfig(
        name="collapsed_heavy",
        label_ko="붕괴 건물 (고밀도 다중 낙석)",
        world_file=f"{WS_WORLDS}/disaster_collapsed_building.world",
        reset_pose=(0.0, -4.0, 1.5708),
        max_step_size=0.004,
        explore_x_range=(-2.0, 10.0),
        explore_y_range=(2.0, 12.0),
        min_depth=14.0,
        max_depth=20.0,
        debris_min=6,
        debris_max=9,
        min_spacing=0.90,
        outbound_timeout_sim=160.0,
        return_timeout_base=260.0,
        funnel_collapsed=True,
    ),
    "tunnel": ScenarioConfig(
        name="tunnel",
        label_ko="지하 터널 (협소 험지·차량 잔해)",
        world_file=f"{WS_WORLDS}/disaster_tunnel_world.world",
        reset_pose=(-0.5, -3.0, 1.5708),
        max_step_size=0.001,
        explore_x_range=(-2.5, 2.5),
        explore_y_range=(2.0, 22.0),
        min_depth=10.0,
        max_depth=16.0,
        debris_min=3,
        debris_max=6,
        min_spacing=1.05,
        outbound_timeout_sim=140.0,
        return_timeout_base=220.0,
        funnel_collapsed=False,
    ),
    "house": ScenarioConfig(
        name="house",
        label_ko="실내 가옥 (다실 문틀·직각 복도)",
        world_file=f"{WS_WORLDS}/disaster_house_world.world",
        reset_pose=(-2.0, -0.5, 0.0),
        max_step_size=0.001,
        explore_x_range=(-6.6, 6.6),
        explore_y_range=(-4.2, 4.8),
        min_depth=14.8,
        max_depth=17.8,
        debris_min=2,
        debris_max=4,
        min_spacing=0.95,
        outbound_timeout_sim=150.0,
        return_timeout_base=240.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.2,
        min_checkpoints=6,
        doorway_keepouts=(
            (1.10, -0.17, 0.65),
            (-5.15, 3.30, 0.60),
            (-6.30, 0.92, 0.65),
            (2.30, 4.63, 0.65),
            (6.22, -0.17, 0.65),
        ),
    ),
    "maze": ScenarioConfig(
        name="maze",
        label_ko="미로 격벽 (동적 이동 장애물 포함)",
        world_file=f"{WS_WORLDS}/disaster_maze_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.001,
        explore_x_range=(-2.0, 2.0),
        explore_y_range=(-2.0, 2.0),
        min_depth=9.0,
        max_depth=12.5,
        debris_min=2,
        debris_max=3,
        min_spacing=0.90,
        outbound_timeout_sim=130.0,
        return_timeout_base=210.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=1.65,
        min_checkpoints=7,
        doorway_keepouts=(
            (-1.03, -1.50, 0.55),
            (1.25, 0.94, 0.55),
        ),
    ),
    # ------------------------------------------------------------------
    # Group B: Hardened Variants of the Classic 5 Scenarios
    # ------------------------------------------------------------------
    "collapsed_hard": ScenarioConfig(
        name="collapsed_hard",
        label_ko="붕괴 건물 HARD (고밀도·심부 탐사)",
        world_file=f"{WS_WORLDS}/disaster_collapsed_building.world",
        reset_pose=(0.0, -4.0, 1.5708),
        max_step_size=0.004,
        explore_x_range=(-2.0, 10.0),
        explore_y_range=(2.0, 12.0),
        min_depth=15.0,
        max_depth=22.0,
        debris_min=6,
        debris_max=9,
        min_spacing=0.90,
        outbound_timeout_sim=170.0,
        return_timeout_base=270.0,
        funnel_collapsed=True,
    ),
    "collapsed_heavy_hard": ScenarioConfig(
        name="collapsed_heavy_hard",
        label_ko="붕괴 건물 EXTREME (10~13개 초고밀도 군집)",
        world_file=f"{WS_WORLDS}/disaster_collapsed_building.world",
        reset_pose=(0.0, -4.0, 1.5708),
        max_step_size=0.004,
        explore_x_range=(-2.0, 10.0),
        explore_y_range=(2.0, 12.0),
        min_depth=16.0,
        max_depth=23.0,
        debris_min=10,
        debris_max=13,
        min_spacing=0.72,
        outbound_timeout_sim=180.0,
        return_timeout_base=290.0,
        funnel_collapsed=True,
    ),
    "tunnel_hard": ScenarioConfig(
        name="tunnel_hard",
        label_ko="지하 터널 HARD (7~10개 교대 봉쇄)",
        world_file=f"{WS_WORLDS}/disaster_tunnel_world.world",
        reset_pose=(-0.5, -3.0, 1.5708),
        max_step_size=0.001,
        explore_x_range=(-2.5, 2.5),
        explore_y_range=(2.0, 22.0),
        min_depth=14.0,
        max_depth=21.0,
        debris_min=7,
        debris_max=10,
        min_spacing=0.78,
        outbound_timeout_sim=170.0,
        return_timeout_base=270.0,
        funnel_collapsed=False,
    ),
    "house_hard": ScenarioConfig(
        name="house_hard",
        label_ko="실내 가옥 HARD (다실 문틀 + 4~7개 낙석)",
        world_file=f"{WS_WORLDS}/disaster_house_world.world",
        reset_pose=(-2.0, -0.5, 0.0),
        max_step_size=0.001,
        explore_x_range=(-6.6, 6.6),
        explore_y_range=(-4.2, 4.8),
        min_depth=16.5,
        max_depth=21.0,
        debris_min=4,
        debris_max=7,
        min_spacing=0.75,
        outbound_timeout_sim=180.0,
        return_timeout_base=280.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.5,
        min_checkpoints=7,
        doorway_keepouts=(
            (1.10, -0.17, 0.55),
            (-5.15, 3.30, 0.55),
            (-6.30, 0.92, 0.55),
            (2.30, 4.63, 0.55),
            (6.22, -0.17, 0.55),
        ),
    ),
    "maze_hard": ScenarioConfig(
        name="maze_hard",
        label_ko="미로 격벽 HARD (동적 장애물 + 4~6개 낙석)",
        world_file=f"{WS_WORLDS}/disaster_maze_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.001,
        explore_x_range=(-2.0, 2.0),
        explore_y_range=(-2.0, 2.0),
        min_depth=11.5,
        max_depth=16.0,
        debris_min=4,
        debris_max=6,
        min_spacing=0.72,
        outbound_timeout_sim=160.0,
        return_timeout_base=260.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=1.80,
        min_checkpoints=8,
        doorway_keepouts=(
            (-1.03, -1.50, 0.50),
            (1.25, 0.94, 0.50),
        ),
    ),
    # ------------------------------------------------------------------
    # Group C: 3 Brand-New Disaster Benchmark Worlds
    # ------------------------------------------------------------------
    "u_pocket_trap": ScenarioConfig(
        name="u_pocket_trap",
        label_ko="ㄷ자 막다른 함정 (후진·대우회 필수)",
        world_file=f"{WS_WORLDS}/disaster_u_pocket_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.002,
        explore_x_range=(1.0, 10.5),
        explore_y_range=(-3.5, 3.5),
        min_depth=13.5,
        max_depth=18.5,
        debris_min=4,
        debris_max=7,
        min_spacing=0.85,
        outbound_timeout_sim=160.0,
        return_timeout_base=260.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.5,
        min_checkpoints=5,
        doorway_keepouts=(
            (4.80, 1.65, 0.45),
            (7.20, -1.80, 0.45),
        ),
    ),
    "slip_chicane": ScenarioConfig(
        name="slip_chicane",
        label_ko="저마찰 슬립 S자 연속 문틀 (mu=0.32)",
        world_file=f"{WS_WORLDS}/disaster_slip_chicane_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.001,
        explore_x_range=(0.5, 10.2),
        explore_y_range=(-2.0, 2.0),
        min_depth=12.5,
        max_depth=17.5,
        debris_min=4,
        debris_max=6,
        min_spacing=0.85,
        outbound_timeout_sim=165.0,
        return_timeout_base=260.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.5,
        min_checkpoints=6,
        doorway_keepouts=(
            (2.00, -1.425, 0.65),
            (4.20, 1.375, 0.65),
            (6.40, -1.325, 0.65),
            (8.60, 1.275, 0.65),
        ),
    ),
    "dynamic_gauntlet": ScenarioConfig(
        name="dynamic_gauntlet",
        label_ko="동적 장애물 교차 홀 (다중 낙석 + 회전 격벽)",
        world_file=f"{WS_WORLDS}/disaster_dynamic_gauntlet_world.world",
        reset_pose=(-3.2, 2.8, 0.0),
        max_step_size=0.001,
        explore_x_range=(-3.6, 3.6),
        explore_y_range=(-3.6, 3.6),
        min_depth=13.0,
        max_depth=18.5,
        debris_min=5,
        debris_max=8,
        min_spacing=0.82,
        outbound_timeout_sim=165.0,
        return_timeout_base=260.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=3.0,
        min_checkpoints=5,
    ),
    "dynamic_crossfire_alley": ScenarioConfig(
        name="dynamic_crossfire_alley",
        label_ko="동적 교차 협곡 (잔상 장벽·대각선 교차 장애물)",
        world_file=f"{WS_WORLDS}/disaster_dynamic_crossfire_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.001,
        explore_x_range=(0.5, 10.2),
        explore_y_range=(-1.8, 1.8),
        min_depth=12.5,
        max_depth=16.5,
        debris_min=3,
        debris_max=5,
        min_spacing=0.95,
        outbound_timeout_sim=165.0,
        return_timeout_base=250.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.5,
        min_checkpoints=5,
        doorway_keepouts=(
            (2.30, 0.00, 1.10),
            (5.20, 0.72, 1.10),
            (8.20, -0.72, 0.90),
        ),
        crossfire_dynamic=True,
    ),
    "smoke_lidar_corruption": ScenarioConfig(
        name="smoke_lidar_corruption",
        label_ko="화재 연기·분진 협곡 (LiDAR 산란 스파이크·결측)",
        world_file=f"{WS_WORLDS}/disaster_smoke_hazard_world.world",
        reset_pose=(0.0, 0.0, 0.0),
        max_step_size=0.001,
        explore_x_range=(0.5, 10.2),
        explore_y_range=(-2.0, 2.0),
        min_depth=12.5,
        max_depth=16.5,
        debris_min=3,
        debris_max=5,
        min_spacing=0.90,
        outbound_timeout_sim=165.0,
        return_timeout_base=250.0,
        funnel_collapsed=False,
        use_guided_outbound=True,
        min_blackout_dist=4.5,
        min_checkpoints=5,
        doorway_keepouts=(
            (2.20, -1.42, 0.70),
            (5.20, 1.42, 0.70),
            (8.20, -1.42, 0.70),
        ),
        smoke_noise_prob=0.14,
    ),
}

CLASSIC_5 = ("collapsed", "collapsed_heavy", "tunnel", "house", "maze")
HARD_8 = (
    "collapsed_hard",
    "collapsed_heavy_hard",
    "tunnel_hard",
    "house_hard",
    "maze_hard",
    "u_pocket_trap",
    "slip_chicane",
    "dynamic_gauntlet",
)

# Verified multi-doorway room traversal routes for turtlebot3_house (0.25m+ wall clearance)
HOUSE_ROUTES: List[List[Tuple[float, float]]] = [
    [(1.10, -0.65), (1.10, 0.38), (-1.40, 0.38), (-2.60, 2.80), (-5.15, 3.30), (-6.35, 3.20), (-6.30, 0.92), (-6.35, -2.10)],
    [(1.10, -0.65), (1.10, 0.38), (4.20, 0.38), (5.80, 2.00), (5.20, 4.10), (2.30, 4.63), (1.15, 4.30), (1.15, 2.50), (1.15, 4.20)],
    [(1.10, -0.65), (1.10, 0.38), (6.22, 0.38), (6.22, -0.17), (6.22, -4.10), (5.65, -2.10), (6.65, -3.70)],
    [(1.10, -0.65), (1.10, 0.38), (-1.40, 0.38), (-3.50, 3.50), (-5.15, 3.30), (-6.35, 4.10), (-6.35, 1.80), (-6.30, 0.92), (-6.35, -2.50)],
]

# Verified inner-partition traversal routes for turtlebot3_dqn_world maze (0.25m+ wall clearance)
MAZE_ROUTES: List[List[Tuple[float, float]]] = [
    [(-0.55, -0.80), (-1.03, -1.50), (-1.03, -1.92), (-1.75, -1.92), (-1.03, -1.92), (-1.03, -1.50), (-1.80, -0.75), (-1.80, 0.25), (-1.80, 1.82), (-0.45, 1.94), (0.60, 1.92), (0.60, 0.94), (1.80, 0.94), (1.80, 1.82)],
    [(0.55, 0.45), (0.60, 0.94), (1.80, 0.94), (1.80, 1.82), (1.80, 0.94), (0.60, 0.94), (0.60, 1.92), (-0.45, 1.94), (-1.80, 1.82), (-1.80, -0.60), (-1.03, -1.50), (-1.03, -1.92), (-1.75, -1.92)],
    [(0.30, -0.95), (0.30, -1.86), (1.72, -1.86), (1.80, -0.15), (0.55, -0.15), (0.60, 0.94), (1.80, 0.94), (1.80, 1.82), (1.80, 0.94), (0.60, 0.94), (0.60, 1.92), (-0.45, 1.94), (-1.80, 1.82)],
    [(-0.55, -0.85), (-1.80, -0.85), (-1.80, 1.82), (-0.45, 1.94), (0.60, 1.92), (0.60, 0.94), (1.80, 0.94), (1.80, 1.82), (1.80, 0.94), (0.55, 0.45), (0.55, -0.15), (1.80, -0.15), (1.72, -1.86), (0.30, -1.86)],
]

U_POCKET_ROUTES: List[List[Tuple[float, float]]] = [
    [(1.50, 1.00), (2.50, 1.65), (4.80, 1.65), (6.40, 2.30), (8.60, 2.50), (10.30, 0.50), (8.80, -1.80), (6.00, -1.70), (2.50, -1.70)],
    [(1.50, -1.00), (2.50, -1.65), (5.00, -1.65), (6.60, -2.00), (9.00, -2.00), (10.30, 0.20), (8.60, 2.50), (6.20, 2.30), (4.80, 1.65)],
]

SLIP_CHICANE_ROUTES: List[List[Tuple[float, float]]] = [
    [(1.10, -0.80), (2.00, -1.425), (3.10, -0.20), (4.20, 1.375), (5.30, 0.00), (6.40, -1.325), (7.50, 0.00), (8.60, 1.275), (9.90, 0.00), (9.90, -1.50)],
    [(1.10, -1.20), (2.00, -1.425), (3.10, 0.40), (4.20, 1.375), (5.30, -0.40), (6.40, -1.325), (7.50, 0.40), (8.60, 1.275), (10.20, 0.80), (10.20, -1.40)],
]

DYNAMIC_GAUNTLET_ROUTES: List[List[Tuple[float, float]]] = [
    [(-1.50, 2.80), (0.00, 2.80), (2.85, 2.80), (3.40, 0.50), (3.40, -2.80), (0.00, -3.00), (-3.20, -3.00), (-3.40, -0.40)],
    [(-3.40, 0.20), (-3.20, -3.00), (0.50, -3.00), (3.40, -2.80), (3.40, 0.20), (2.95, 2.75), (0.00, 2.80), (-1.80, 2.80)],
]

DYNAMIC_CROSSFIRE_ROUTES: List[List[Tuple[float, float]]] = [
    [(1.20, 0.00), (2.50, 0.00), (3.90, 0.50), (5.40, 0.72), (6.80, 0.00), (8.20, -0.72), (9.80, -0.50), (9.80, 0.80)],
    [(1.20, -0.15), (2.50, 0.00), (3.90, 0.65), (5.40, 0.72), (6.80, -0.20), (8.20, -0.72), (9.90, -0.80), (9.90, 0.60)],
]

SMOKE_HAZARD_ROUTES: List[List[Tuple[float, float]]] = [
    [(1.10, -0.80), (2.20, -1.42), (3.70, 0.00), (5.20, 1.42), (6.70, 0.00), (8.20, -1.42), (9.80, -0.60), (9.80, 1.10)],
    [(1.10, -1.10), (2.20, -1.42), (3.70, 0.35), (5.20, 1.42), (6.70, -0.35), (8.20, -1.42), (9.90, 0.50), (9.90, -1.10)],
]

ROUTE_MAP: Dict[str, List[List[Tuple[float, float]]]] = {
    "house": HOUSE_ROUTES,
    "house_hard": HOUSE_ROUTES,
    "maze": MAZE_ROUTES,
    "maze_hard": MAZE_ROUTES,
    "u_pocket_trap": U_POCKET_ROUTES,
    "slip_chicane": SLIP_CHICANE_ROUTES,
    "dynamic_gauntlet": DYNAMIC_GAUNTLET_ROUTES,
    "dynamic_crossfire_alley": DYNAMIC_CROSSFIRE_ROUTES,
    "smoke_lidar_corruption": SMOKE_HAZARD_ROUTES,
}


class SimHarnessNode(Node):
    """ROS 2 sim-time client node for benchmark driving, watchdog, and telemetry."""

    def __init__(self):
        super().__init__(
            "ab_benchmark_harness",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub_cmd_remote = self.create_publisher(Twist, "/cmd_vel_remote", 10)
        self.pub_heartbeat = self.create_publisher(Header, "/heartbeat", 10)
        self.pub_dyn_obs1 = self.create_publisher(Twist, "/dyn_obs1/cmd_vel", 10)
        self.pub_dyn_obs2 = self.create_publisher(Twist, "/dyn_obs2/cmd_vel", 10)
        self.pub_reset_ep = self.create_publisher(Bool, "/recovery/reset_episode", reliable_qos)
        self.cli_reset_world = self.create_client(Empty, "/reset_world")

        self.sub_odom = self.create_subscription(Odometry, "/odom", self._cb_odom, sensor_qos)
        self.sub_scan = self.create_subscription(LaserScan, "/scan", self._cb_scan, sensor_qos)
        self.sub_status = self.create_subscription(String, "/recovery/status", self._cb_status, 10)
        self.sub_cmd_vel = self.create_subscription(Twist, "/cmd_vel", self._cb_cmd_vel, 10)
        if HAS_GAZEBO_MSGS:
            self.sub_gz_models = self.create_subscription(
                ModelStates, "/gazebo/model_states", self._cb_model_states, sensor_qos
            )
            self.sub_models = self.create_subscription(
                ModelStates, "/model_states", self._cb_model_states, sensor_qos
            )

        self.odom_ready = False
        self.scan_ready = False
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_th = 0.0
        self.true_pose_ready = False
        self.true_x = 0.0
        self.true_y = 0.0
        self.true_th = 0.0
        self.recording_return_path = False
        self.return_trajectory: List[List[float]] = []

        self.ctrl_state = "INIT"
        self.ctrl_stack = 0
        self.ctrl_pose = (0.0, 0.0, 0.0)
        self.last_status_ts = 0.0
        self.cbf_status_stats: Dict[str, float] = {}
        self.max_confirmed_dyn_tracks = 0
        self.crossing_scheduler_modes: set = set()
        self.ctrl_hz_sum = 0.0
        self.ctrl_hz_n = 0
        self.ctrl_hz_min = float("inf")
        self._last_cb_status_ts: Optional[float] = None
        self.recording_cmd_telemetry = False
        self.cmd_v_hist: List[float] = []
        self.cmd_w_hist: List[float] = []

        self.scan_front_min = 10.0
        self.scan_left_min = 10.0
        self.scan_right_min = 10.0
        self.scan_all_min = 10.0
        self.scan_ranges: Optional[np.ndarray] = None
        self.scan_angles: Optional[np.ndarray] = None
        self.scan_pts_robot: Optional[np.ndarray] = None
        self.scan_seq = 0
        self.evaluation_scan_frames = None
        self.last_grid_scan_seq = -1
        self.outbound_grid = RollingLocalGrid(
            size_m=7.2,
            resolution_m=0.06,
            inflation_radius_m=0.12,
            soft_radius_m=0.24,
        )

        self.heartbeat_enabled = True
        self.crossfire_dynamic = False
        self.crossfire_t0 = 0.0
        self.hb_seq = 0
        self.hb_timer = self.create_timer(0.10, self._hb_tick)

    def sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def sim_sleep(self, sim_sec: float) -> None:
        t0 = self.sim_now()
        tw0 = time.time()
        max_w = max(4.0, float(sim_sec) * 3.0)
        while self.sim_now() - t0 < sim_sec and (time.time() - tw0) < max_w:
            rclpy.spin_once(self, timeout_sec=0.01)

    def _hb_tick(self):
        if self.heartbeat_enabled:
            hdr = Header()
            hdr.stamp = self.get_clock().now().to_msg()
            hdr.frame_id = f"ab_bench_hb_{self.hb_seq}"
            self.pub_heartbeat.publish(hdr)
            self.hb_seq += 1
        t_sim = self.sim_now()
        tw1 = Twist()
        tw2 = Twist()
        if self.crossfire_dynamic:
            if not self.heartbeat_enabled:
                dt_cf = max(0.0, t_sim - self.crossfire_t0)
                tw1.linear.x = 0.0
                tw1.linear.y = 0.36 * math.cos(0.95 * dt_cf)
                tw2.linear.x = 0.0
                tw2.linear.y = -0.36 * math.cos(0.95 * dt_cf)
        else:
            tw1.linear.x = 0.42 * math.cos(0.45 * t_sim)
            tw2.linear.x = -0.42 * math.cos(0.45 * t_sim + 0.8)
        self.pub_dyn_obs1.publish(tw1)
        self.pub_dyn_obs2.publish(tw2)

    def _append_return_point(self, x: float, y: float) -> None:
        if not self.return_trajectory:
            self.return_trajectory.append([round(x, 3), round(y, 3)])
            return
        lx, ly = self.return_trajectory[-1]
        dist = math.hypot(x - lx, y - ly)
        if dist >= 0.08:
            if dist > 0.24:
                n_seg = int(math.ceil(dist / 0.20))
                for s_i in range(1, n_seg):
                    frac = s_i / float(n_seg)
                    self.return_trajectory.append(
                        [round(lx + frac * (x - lx), 3), round(ly + frac * (y - ly), 3)]
                    )
            self.return_trajectory.append([round(x, 3), round(y, 3)])

    def _cb_model_states(self, msg):
        try:
            idx = msg.name.index("burger")
        except ValueError:
            return
        pose = msg.pose[idx]
        self.true_x = float(pose.position.x)
        self.true_y = float(pose.position.y)
        q = pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.true_th = math.atan2(siny, cosy)
        self.true_pose_ready = True

    def _cb_odom(self, msg: Odometry):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.cur_th = math.atan2(siny, cosy)
        self.odom_ready = True

    def _cb_scan(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi

        clean = np.where((ranges >= 0.10) & (ranges <= 3.5) & np.isfinite(ranges), ranges, 3.5)
        valid = (ranges >= 0.10) & (ranges <= 3.5) & np.isfinite(ranges)
        fwd = valid & (np.abs(angles) <= math.radians(25.0))
        left = valid & (angles > math.radians(25.0)) & (angles <= math.radians(85.0))
        right = valid & (angles < -math.radians(25.0)) & (angles >= -math.radians(85.0))

        self.scan_front_min = float(np.min(ranges[fwd])) if np.any(fwd) else 10.0
        self.scan_left_min = float(np.min(ranges[left])) if np.any(left) else 10.0
        self.scan_right_min = float(np.min(ranges[right])) if np.any(right) else 10.0
        phys_valid = (ranges >= 0.120) & (ranges <= 3.5) & np.isfinite(ranges)
        self.scan_all_min = float(np.min(ranges[phys_valid])) if np.any(phys_valid) else 10.0
        if self.evaluation_scan_frames is not None:
            stamp = msg.header.stamp
            self.evaluation_scan_frames.add(
                msg.header.frame_id, stamp.sec * 1_000_000_000 + stamp.nanosec,
                self.scan_all_min if np.any(phys_valid) else None,
            )
        self.scan_ranges = clean
        self.scan_angles = angles
        pts_mask = (ranges >= 0.13) & (ranges <= 3.5) & np.isfinite(ranges)
        if np.any(pts_mask):
            rx_pts = ranges[pts_mask] * np.cos(angles[pts_mask])
            ry_pts = ranges[pts_mask] * np.sin(angles[pts_mask])
            self.scan_pts_robot = np.column_stack([rx_pts, ry_pts]).astype(np.float32)
        else:
            self.scan_pts_robot = None
        self.scan_seq += 1
        self.scan_ready = True

    def _cb_status(self, msg: String):
        self.last_status_ts = self.sim_now()
        t_now = time.time()
        if self._last_cb_status_ts is not None:
            period = t_now - self._last_cb_status_ts
            if 0.0 < period < 5.0:
                self.ctrl_hz_sum += 1.0 / period
                self.ctrl_hz_n += 1
                self.ctrl_hz_min = min(self.ctrl_hz_min, 1.0 / period)
        self._last_cb_status_ts = t_now
        for part in msg.data.split("|"):
            if part.startswith("STATE:"):
                self.ctrl_state = part.split(":", 1)[1]
            elif part.startswith("STACK:"):
                try:
                    self.ctrl_stack = int(part.split(":", 1)[1])
                except ValueError:
                    pass
            elif part.startswith("POSE:"):
                try:
                    xs, ys, ths = part.split(":", 1)[1].split(",")
                    self.ctrl_pose = (float(xs), float(ys), float(ths))
                except ValueError:
                    pass
            elif part.startswith("CBF:"):
                try:
                    vals = part.split(":", 1)[1].split(",")
                    if len(vals) >= 7:
                        self.cbf_status_stats = {
                            "total_steps": float(vals[0]),
                            "intervention_steps": float(vals[1]),
                            "v_sign_reversals": float(vals[2]),
                            "v_stall_toggles": float(vals[3]),
                            "reverse_steps": float(vals[4]),
                            "max_slack_seen": float(vals[5]),
                            "mean_solve_ms": float(vals[6]),
                        }
                        if len(vals) >= 8:
                            self.cbf_status_stats["max_solve_ms"] = float(vals[7])
                except ValueError:
                    pass
            elif part.startswith("DYN:"):
                try:
                    n_dyn = int(part.split(":", 1)[1])
                    if n_dyn > self.max_confirmed_dyn_tracks:
                        self.max_confirmed_dyn_tracks = n_dyn
                except ValueError:
                    pass
            elif part.startswith("CROSS:"):
                mode_s = part.split(":", 1)[1].strip()
                if mode_s:
                    self.crossing_scheduler_modes.add(mode_s)

    def _cb_cmd_vel(self, msg: Twist):
        if self.recording_cmd_telemetry:
            self.cmd_v_hist.append(float(msg.linear.x))
            self.cmd_w_hist.append(float(msg.angular.z))

    def drive_raw(self, v: float, w: float):
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.pub_cmd_remote.publish(tw)

    def stop_drive(self):
        for _ in range(3):
            self.drive_raw(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.01)

    def set_heartbeat(self, enabled: bool):
        self.heartbeat_enabled = enabled
        if enabled:
            self._hb_tick()

    def trigger_episode_reset(self):
        msg = Bool()
        msg.data = True
        self.pub_reset_ep.publish(msg)

    def reset_gazebo_world(self, timeout_s: float = 3.0) -> bool:
        if self.cli_reset_world.wait_for_service(timeout_sec=2.0):
            fut = self.cli_reset_world.call_async(Empty.Request())
            t0 = time.time()
            while not fut.done() and (time.time() - t0) < timeout_s:
                rclpy.spin_once(self, timeout_sec=0.02)
            return bool(fut.done())
        return False

    def choose_open_gap_cmd(self, goal_x: float, goal_y: float) -> Tuple[float, float]:
        if self.scan_ranges is None or self.scan_angles is None:
            return 0.14, 0.0
        if self.scan_front_min < 0.28:
            w_turn = 0.55 if self.scan_left_min >= self.scan_right_min else -0.55
            return -0.08, w_turn

        goal_rel = normalize_angle(math.atan2(goal_y - self.cur_y, goal_x - self.cur_x) - self.cur_th)
        cand_angles = np.deg2rad(np.arange(-95, 96, 5))
        half_win = math.radians(18.0)

        best_score = -1e9
        best_ang = 0.0
        for cand in cand_angles:
            mask = np.abs(((self.scan_angles - cand + math.pi) % (2.0 * math.pi)) - math.pi) <= half_win
            sector_min = float(np.min(self.scan_ranges[mask])) if np.any(mask) else 3.5
            if sector_min < 0.34:
                continue
            goal_align = math.cos(normalize_angle(float(cand) - goal_rel))
            score = min(sector_min, 2.5) + 0.70 * goal_align - 0.12 * abs(float(cand))
            if score > best_score:
                best_score = score
                best_ang = float(cand)

        if best_score < -1e8:
            w_turn = 0.55 if self.scan_left_min >= self.scan_right_min else -0.55
            return 0.0, w_turn

        w_cmd = max(-0.62, min(0.62, 1.35 * best_ang))
        v_cmd = 0.20 if self.scan_front_min > 0.65 else 0.14
        if abs(best_ang) > 0.85:
            v_cmd = 0.06
        return v_cmd, w_cmd

    def reset_outbound_grid(self):
        self.outbound_grid.reset()
        self.last_grid_scan_seq = -1

    def choose_guided_astar_cmd(self, goal_x: float, goal_y: float) -> Tuple[float, float]:
        """Follow doorway/partition checkpoints cleanly using rolling 2D occupancy + A*."""
        if self.scan_seq != self.last_grid_scan_seq and self.scan_pts_robot is not None:
            self.outbound_grid.update_scan(self.cur_x, self.cur_y, self.cur_th, self.scan_pts_robot)
            self.last_grid_scan_seq = self.scan_seq

        if not self.outbound_grid.initialized:
            return self.choose_open_gap_cmd(goal_x, goal_y)

        hard_blocked, soft_cost = self.outbound_grid.build_cost_maps(self.cur_x, self.cur_y)
        sx, sy = self.outbound_grid.world_to_grid(self.cur_x, self.cur_y)
        sx = max(1, min(self.outbound_grid.n - 2, sx))
        sy = max(1, min(self.outbound_grid.n - 2, sy))
        hard_blocked[sx, sy] = False

        half = 0.5 * self.outbound_grid.size_m - 0.35
        dx = goal_x - self.cur_x
        dy = goal_y - self.cur_y
        scale = 1.0
        if abs(dx) > half:
            scale = min(scale, half / abs(dx))
        if abs(dy) > half:
            scale = min(scale, half / abs(dy))
        gx, gy = self.outbound_grid.world_to_grid(self.cur_x + dx * scale, self.cur_y + dy * scale)
        gx = max(1, min(self.outbound_grid.n - 2, gx))
        gy = max(1, min(self.outbound_grid.n - 2, gy))

        if hard_blocked[gx, gy]:
            best_ij = None
            best_d2 = 1e9
            for rad in range(1, 13):
                for di in range(-rad, rad + 1):
                    for dj in range(-rad, rad + 1):
                        nx, ny = gx + di, gy + dj
                        if self.outbound_grid.in_bounds(nx, ny, margin=1) and not hard_blocked[nx, ny]:
                            d2 = di * di + dj * dj
                            if d2 < best_d2:
                                best_d2 = d2
                                best_ij = (nx, ny)
                if best_ij is not None:
                    break
            if best_ij is not None:
                gx, gy = best_ij

        path_ij, _ = astar_2d(hard_blocked, soft_cost, (sx, sy), (gx, gy), max_expansions=7000)
        if not path_ij:
            return self.choose_open_gap_cmd(goal_x, goal_y)

        look_cells = max(4, int(round(0.50 / self.outbound_grid.res)))
        sub_ij = path_ij[min(look_cells, len(path_ij) - 1)]
        sub_x, sub_y = self.outbound_grid.grid_to_world(sub_ij[0], sub_ij[1])
        alpha = normalize_angle(math.atan2(sub_y - self.cur_y, sub_x - self.cur_x) - self.cur_th)

        if abs(alpha) > 1.05:
            return 0.0, float(max(-0.62, min(0.62, 1.55 * alpha)))

        if self.scan_front_min < 0.19:
            w_dir = 1.0 if alpha >= 0.0 else -1.0
            if abs(alpha) < 0.15:
                w_dir = 1.0 if self.scan_left_min >= self.scan_right_min else -1.0
            return 0.0, float(0.55 * w_dir)

        ang_scale = max(0.20, math.cos(alpha))
        if self.scan_front_min < 0.34:
            prox = max(0.25, (self.scan_front_min - 0.18) / (0.34 - 0.18))
            v_cmd = 0.14 * prox * ang_scale
        else:
            v_cmd = 0.22 * ang_scale
        w_cmd = max(-0.65, min(0.65, 1.65 * alpha))
        return float(v_cmd), float(w_cmd)


def get_gazebo_true_pose(model_name: str = "burger") -> Optional[Tuple[float, float, float]]:
    try:
        out = subprocess.check_output(
            f"gz model -m {model_name} -p", shell=True, stderr=subprocess.DEVNULL, timeout=2.0
        ).decode().strip()
        vals = [float(x) for x in out.split()]
        if len(vals) >= 6:
            return vals[0], vals[1], vals[5]
    except Exception:
        pass
    return None


def run_cmd_bounded(cmd: str, timeout_s: float = 4.0) -> int:
    proc = subprocess.Popen(
        ["bash", "-c", cmd],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )
    try:
        return proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            pass
        return -1


def _kill_matching_gazebo_procs(gz_master_uri: str) -> None:
    """Terminate leftover Gazebo/ROS processes matching only this worker's GAZEBO_MASTER_URI."""
    target_env = f"GAZEBO_MASTER_URI={gz_master_uri}".encode()
    targets = ("gzserver", "gzclient", "recovery_controller", "robot_state_publish")
    my_pid = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == my_pid:
            continue
        try:
            with open(f"/proc/{pid}/comm", "rb") as f:
                comm = f.read().decode(errors="ignore").strip()
            if comm != "gz" and not any(comm.startswith(t[:15]) for t in targets):
                continue
            with open(f"/proc/{pid}/environ", "rb") as f:
                env_entries = f.read().split(b"\x00")
            if target_env in env_entries:
                os.kill(pid, signal.SIGKILL)
        except (FileNotFoundError, PermissionError, ProcessLookupError, ValueError):
            continue


def launch_stack(
    cfg: ScenarioConfig,
    strategy: str,
    rtf: float,
    gz_port: int = 11345,
    ros_domain_id: Optional[int] = None,
    kill_stale: bool = False,
    context_rl_onnx_path: str = "",
    disable_phase2b_envelope: bool = False,
    extra_controller_params: Optional[Sequence[str]] = None,
    contact_run: Optional[ContactRun] = None,
):
    gz_master_uri = f"http://127.0.0.1:{gz_port}"
    if kill_stale:
        subprocess.call(
            "killall -9 gzserver gzclient recovery_controller 2>/dev/null || true",
            shell=True,
        )
    else:
        _kill_matching_gazebo_procs(gz_master_uri)
    time.sleep(1.0)

    world_file = cfg.world_file
    if contact_run is None:
        os.makedirs("/tmp/disaster_recovery", exist_ok=True)
        log_gz = open(f"/tmp/disaster_recovery/ab_gz_{cfg.name}_{strategy}_{gz_port}.log", "w")
        log_ctrl = open(f"/tmp/disaster_recovery/ab_ctrl_{cfg.name}_{strategy}_{gz_port}.log", "w")
    else:
        world_file, log_dir = contact_run.prepare_world(world_file)
        log_gz = open(f"{log_dir}/ab_gz_{cfg.name}_{strategy}_{gz_port}.log", "w")
        log_ctrl = open(f"{log_dir}/ab_ctrl_{cfg.name}_{strategy}_{gz_port}.log", "w")

    rx, ry, ryaw = cfg.reset_pose
    gazebo_models = os.path.expanduser("~/.gazebo/models")
    pkg_models = os.path.join(WS_ROOT, "src", "disaster_recovery", "models")
    domain_export = f"ROS_DOMAIN_ID={ros_domain_id} " if ros_domain_id is not None else ""
    env_prefix = (
        f"export ROS_LOCALHOST_ONLY=1 {domain_export}GAZEBO_IP=127.0.0.1 "
        f"GAZEBO_MASTER_URI={gz_master_uri} "
        "GAZEBO_MODEL_DATABASE_URI='' "
        f"GAZEBO_MODEL_PATH='{gazebo_models}:{pkg_models}:/opt/ros/humble/share/turtlebot3_gazebo/models' "
        "TURTLEBOT3_MODEL=burger && "
        "source /opt/ros/humble/setup.bash && "
        f"source {WS_ROOT}/install/setup.bash && "
    )

    gz_cmd = (
        env_prefix
        + f"ros2 launch disaster_recovery disaster_world.launch.py "
        f"x_pose:={rx} y_pose:={ry} yaw_pose:={ryaw} world:={shlex.quote(world_file)} gui:=false"
    )
    p_gz = subprocess.Popen(
        ["bash", "-c", gz_cmd],
        stdout=log_gz,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
    )

    # Allow Gazebo world & mesh loading cleanly without poking physics or spawning slow ros2 CLI subprocesses
    for _ in range(12):
        time.sleep(0.5)
        if p_gz.poll() is not None:
            raise RuntimeError(f"Gazebo launch exited prematurely for {cfg.name}/{strategy}")

    params_file = os.path.join(WS_ROOT, "src", "disaster_recovery", "config", "recovery_params.yaml")
    if strategy in ("phase4", "phase4_real"):
        actual_strategy = "proposed_rl"
        default_p4_name = (
            "real_tb3_policy_student_phase4.onnx"
            if strategy == "phase4_real"
            else "sim_policy_student_phase4.onnx"
        )
        default_cbf_v_min = -0.08 if strategy == "phase4_real" else -0.06
        eff_onnx = context_rl_onnx_path or os.path.join(
            WS_ROOT, "src", "disaster_recovery", "config", default_p4_name
        )
        onnx_override = (
            f" -p use_semantic_rl_policy:=true"
            f" -p enable_dynamic_tracker:=true"
            f" -p enable_cbf_safety_shield:=true"
            f" -p cbf_v_min:={default_cbf_v_min}"
            f" -p context_rl_onnx_path:={eff_onnx}"
            f" -p semantic_rl_onnx_path:={eff_onnx}"
            f" -p phase4_rl_onnx_path:={eff_onnx}"
        )
    else:
        actual_strategy = strategy
        onnx_override = f" -p context_rl_onnx_path:={context_rl_onnx_path}" if context_rl_onnx_path else ""
    env_override = " -p enable_phase2b_envelope:=false" if disable_phase2b_envelope else ""
    smoke_override = f" -p smoke_lidar_noise_prob:={cfg.smoke_noise_prob}" if cfg.smoke_noise_prob > 0.0 else ""
    extra_override = "".join(f" -p {p}" for p in (extra_controller_params or ()))
    ctrl_cmd = (
        env_prefix
        + "ros2 run disaster_recovery recovery_controller --ros-args "
        f"--params-file {params_file} "
        f"-p use_sim_time:=true -p use_aruco_docking:=false -p recovery_strategy:={actual_strategy}"
        + onnx_override
        + env_override
        + smoke_override
        + extra_override
    )
    p_ctrl = subprocess.Popen(
        ["bash", "-c", ctrl_cmd],
        stdout=log_ctrl,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
    )
    time.sleep(1.5)
    return [p_gz, p_ctrl], [log_gz, log_ctrl]


def stop_stack(procs, logs, gz_port: int = 11345):
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except Exception:
            pass
    time.sleep(0.5)
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except Exception:
            pass
    _kill_matching_gazebo_procs(f"http://127.0.0.1:{gz_port}")
    for f in logs:
        try:
            f.close()
        except Exception:
            pass
    time.sleep(0.5)


def generate_fixed_scenarios(cfg: ScenarioConfig, trials: int, base_seed: int) -> List[dict]:
    """Pre-generate deterministic seed, target depth, and goal pool per trial."""
    specs = []
    for i in range(1, trials + 1):
        trial_seed = base_seed + i * 101
        rng = random.Random(trial_seed)
        target_depth = round(rng.uniform(cfg.min_depth, cfg.max_depth), 2)
        if cfg.use_guided_outbound:
            routes = ROUTE_MAP.get(cfg.name, MAZE_ROUTES)
            base_route = routes[(i - 1) % len(routes)]
            full_route = list(base_route) + list(reversed(base_route[:-1])) + list(base_route[1:])
            goal_pool = [(round(px, 3), round(py, 3)) for px, py in full_route]
        else:
            goal_pool = [
                (
                    round(rng.uniform(*cfg.explore_x_range), 3),
                    round(rng.uniform(*cfg.explore_y_range), 3),
                )
                for _ in range(30)
            ]
        specs.append({
            "trial": i,
            "seed": trial_seed,
            "target_depth": target_depth,
            "goal_pool": goal_pool,
            "debris_positions": None,  # Populated during baseline run, replayed in proposed run
            "reference_outbound_path": None,
            "reference_turnoff_pose": None,
            "reference_explored_m": None,
        })
    return specs


def _write_json_atomic(path: str, payload: dict) -> None:
    """Atomically write JSON via PID-scoped temporary file + os.replace to protect parallel writers."""
    tmp_path = f"{path}.{os.getpid()}.tmp"
    with open(tmp_path, "w") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
    os.replace(tmp_path, path)


def _check_trials(specs: List[dict], trials: List[dict], source: str) -> Set[int]:
    """Return the completed trial numbers only if their seeds and ordered layouts match."""
    try:
        by_trial = {int(s["trial"]): s for s in specs}
        numbers = [int(row["trial"]) for row in trials]
    except (KeyError, TypeError, ValueError):
        raise SystemExit(f"{source}: missing or invalid trial number") from None
    if len(by_trial) != len(specs):
        raise SystemExit(f"{source}: duplicate trial in fixed_specs")
    seen = set()
    for trial, row in zip(numbers, trials):
        if trial not in by_trial:
            raise SystemExit(f"{source}: trial {trial} missing from fixed_specs")
        if trial in seen:
            raise SystemExit(f"{source}: duplicate trial {trial}")
        seen.add(trial)
        for field in ("seed", "debris_positions"):
            if row.get(field) is None or row[field] != by_trial[trial].get(field):
                raise SystemExit(f"{source}: trial {trial} {field} missing or different from fixed_specs")
    return seen


def _rock_counts(cfg: ScenarioConfig, trials: List[dict]) -> dict:
    """Older records may lack counts or the timing data needed for a full summary."""
    enough_rocks = []
    for row in trials:
        count = row.get("debris_count")
        if count is None and isinstance(row.get("debris_positions"), list):
            count = len(row["debris_positions"])
        if count is not None and count >= cfg.debris_min:
            enough_rocks.append(row)
    return {
        "trials_with_enough_rocks": len(enough_rocks),
        "passes_with_enough_rocks": sum(1 for r in enough_rocks if r["success"]),
    }


def _summarize_results(cfg: ScenarioConfig, strategy: str, results: List[dict]) -> dict:
    """Aggregate summary statistics across completed trials for one strategy."""
    ordered = sorted(results, key=lambda r: int(r["trial"]))
    passes = [r for r in ordered if r["success"]]
    arrival_passes = [r for r in ordered if r.get("arrival_success", r["success"])]
    collision_trials = [r for r in ordered if not r.get("collision_free", True)]
    summary = {
        "scenario": cfg.name,
        "label_ko": cfg.label_ko,
        "strategy": strategy,
        "trials": len(ordered),
        "passes": len(passes),
        "success_rate_pct": round(100.0 * len(passes) / max(1, len(ordered)), 1),
        "arrival_passes": len(arrival_passes),
        "arrival_success_rate_pct": round(100.0 * len(arrival_passes) / max(1, len(ordered)), 1),
        "collision_trials": len(collision_trials),
        **_rock_counts(cfg, ordered),
        "mean_error_cm_all": round(float(np.mean([r["terminal_error_cm"] for r in ordered])), 2),
        "mean_error_cm_pass": round(float(np.mean([r["terminal_error_cm"] for r in passes])), 2) if passes else None,
        "mean_time_s_all": round(float(np.mean([r["return_duration_s"] for r in ordered])), 2),
        "mean_time_s_pass": round(float(np.mean([r["return_duration_s"] for r in passes])), 2) if passes else None,
        "mean_ret_path_m_pass": round(float(np.mean([r["return_path_len_m"] for r in passes])), 2) if passes else None,
        "mean_explored_m": round(float(np.mean([r["explored_path_m"] for r in ordered])), 2),
    }
    if any("contact_evaluation" in row for row in ordered):
        summary["contact_evaluation"] = summarize_contacts(ordered)
    return {"summary": summary, "trials": ordered}


def run_strategy_suite(
    cfg: ScenarioConfig,
    strategy: str,
    scenario_specs: List[dict],
    rtf: float,
    save_debris_into_specs: bool,
    initial_results: Optional[List[dict]] = None,
    on_trial_done: Optional[Callable[[dict, List[dict]], None]] = None,
    gz_port: int = 11345,
    ros_domain_id: Optional[int] = None,
    kill_stale: bool = False,
    context_rl_onnx_path: str = "",
    disable_phase2b_envelope: bool = False,
    strict_collision_free: bool = True,
    max_arrival_error_m: float = 0.25,
    extra_controller_params: Optional[Sequence[str]] = None,
    contact_run: Optional[ContactRun] = None,
) -> dict:
    results: List[dict] = list(initial_results) if initial_results else []
    done_trials = _check_trials(scenario_specs, results, f"{cfg.name} {strategy}")
    pending_specs = [s for s in scenario_specs if int(s["trial"]) not in done_trials]

    print(f"\n{'='*86}")
    print(
        f"  [BENCHMARK] Scenario={cfg.name} ({cfg.label_ko}) | Strategy={strategy.upper()} | "
        f"Trials={len(scenario_specs)} (cached={len(done_trials)}, pending={len(pending_specs)})"
    )
    print(f"{'='*86}")
    if not pending_specs:
        return _summarize_results(cfg, strategy, results)

    gz_master_uri = f"http://127.0.0.1:{gz_port}"
    u_rate = int(round(rtf / cfg.max_step_size))
    rclpy.init()
    procs: List[subprocess.Popen] = []
    logs: list = []
    node: Optional[SimHarnessNode] = None

    def _start_stack_and_wait() -> Tuple[List[subprocess.Popen], list, SimHarnessNode]:
        new_procs, new_logs = launch_stack(
            cfg,
            strategy,
            rtf,
            gz_port=gz_port,
            ros_domain_id=ros_domain_id,
            kill_stale=kill_stale,
            context_rl_onnx_path=context_rl_onnx_path,
            disable_phase2b_envelope=disable_phase2b_envelope,
            extra_controller_params=extra_controller_params,
            contact_run=contact_run,
        )
        new_node = SimHarnessNode()
        new_node.crossfire_dynamic = cfg.crossfire_dynamic
        t_wait = time.time()
        while time.time() - t_wait < 60.0:
            rclpy.spin_once(new_node, timeout_sec=0.05)
            if new_node.odom_ready and new_node.scan_ready and new_node.sim_now() > 0.1:
                break
        if not (new_node.odom_ready and new_node.scan_ready):
            stop_stack(new_procs, new_logs, gz_port=gz_port)
            new_node.destroy_node()
            raise RuntimeError("Sensors failed to become ready in benchmark suite")
        run_cmd_bounded(
            f"GAZEBO_MASTER_URI={gz_master_uri} timeout -k 1 2 gz physics -u {u_rate} >/dev/null 2>&1",
            timeout_s=4.0,
        )
        return new_procs, new_logs, new_node

    def _restart_stack(reason: str) -> None:
        nonlocal procs, logs, node
        print(f"  [STACK RECOVERY] {cfg.name}/{strategy}: restarting Gazebo/ROS stack ({reason})...")
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
            node = None
        if procs or logs:
            stop_stack(procs, logs, gz_port=gz_port)
        procs, logs, node = _start_stack_and_wait()

    try:
        procs, logs, node = _start_stack_and_wait()
    except Exception:
        rclpy.shutdown()
        raise

    base_x, base_y, base_yaw = cfg.reset_pose
    debris_cleanup_count = max(16, cfg.debris_max + 2)

    try:
        for spec in pending_specs:
            t_wall_trial0 = time.time()
            t_sim_trial0 = node.sim_now()
            t_idx = spec["trial"]
            rng = random.Random(spec["seed"])
            target_depth = spec["target_depth"]
            goal_pool = spec["goal_pool"]

            def _stack_alive() -> bool:
                return all(p.poll() is None for p in procs)

            def _perform_verified_reset() -> None:
                for stack_restart_idx in range(3):
                    if not _stack_alive():
                        _restart_stack(f"process exited before trial #{t_idx}")
                    reset_ok = False
                    for rst_attempt in range(1, 5):
                        if not _stack_alive():
                            break
                        node.set_heartbeat(True)
                        node.stop_drive()
                        node.recording_return_path = False
                        node.trigger_episode_reset()
                        node.sim_sleep(0.2)
                        delete_debris_entities(max_count=debris_cleanup_count)
                        node.reset_gazebo_world(timeout_s=3.0)
                        rc_pose = run_cmd_bounded(
                            f"GAZEBO_MASTER_URI={gz_master_uri} timeout -k 1 2 gz model -m burger -x {base_x} -y {base_y} -z 0.01 -R 0 -P 0 -Y {base_yaw} >/dev/null 2>&1",
                            timeout_s=3.0,
                        )
                        run_cmd_bounded(
                            f"GAZEBO_MASTER_URI={gz_master_uri} timeout -k 1 2 gz physics -u {u_rate} >/dev/null 2>&1",
                            timeout_s=4.0,
                        )
                        node.sim_sleep(0.6)
                        node.trigger_episode_reset()
                        node.sim_sleep(0.6)

                        # Confirm controller ready in NORMAL_TELEOP with pose error < 0.10m and monotonic /clock
                        wait_t0 = node.sim_now()
                        wait_w0 = time.time()
                        prev_clk = wait_t0
                        mono_ticks = 0
                        while (time.time() - wait_w0) < 12.0:
                            rclpy.spin_once(node, timeout_sec=0.02)
                            now_clk = node.sim_now()
                            if now_clk < prev_clk - 1e-3:
                                mono_ticks = 0
                                wait_t0 = now_clk
                            elif now_clk > prev_clk + 1e-3:
                                mono_ticks += 1
                            prev_clk = now_clk
                            pose_err = math.hypot(node.cur_x - base_x, node.cur_y - base_y)
                            if (
                                rc_pose == 0
                                and node.ctrl_state == "NORMAL_TELEOP"
                                and pose_err < 0.10
                                and mono_ticks >= 5
                            ):
                                reset_ok = True
                                break
                            if (now_clk - wait_t0) >= 6.0 and mono_ticks >= 5:
                                break
                        if reset_ok:
                            break
                        print(
                            f"  [RESET RETRY {rst_attempt}/4] {cfg.name} #{t_idx:02d}: "
                            f"state={node.ctrl_state}, dist={math.hypot(node.cur_x - base_x, node.cur_y - base_y):.3f}m (require < 0.10m)"
                        )
                    if reset_ok:
                        node.trigger_episode_reset()
                        node.reset_outbound_grid()
                        node.sim_sleep(0.4)
                        final_reset_err = math.hypot(node.cur_x - base_x, node.cur_y - base_y)
                        if final_reset_err < 0.10:
                            return
                    if stack_restart_idx < 2:
                        _restart_stack(
                            f"reset failed for trial #{t_idx} (state={node.ctrl_state}, alive={_stack_alive()})"
                        )
                final_reset_err = math.hypot(node.cur_x - base_x, node.cur_y - base_y)
                raise RuntimeError(
                    f"Reset verification failed for {cfg.name} trial #{t_idx}: "
                    f"pose=({node.cur_x:.3f}, {node.cur_y:.3f}) vs reset_pose=({base_x:.3f}, {base_y:.3f}), "
                    f"err={final_reset_err:.3f}m >= 0.10m"
                )

            ref_out_path = spec.get("reference_outbound_path") if not save_debris_into_specs else None
            ref_turnoff = spec.get("reference_turnoff_pose") if not save_debris_into_specs else None
            ref_explored = spec.get("reference_explored_m") if not save_debris_into_specs else None

            outbound_path: List[List[float]] = []
            explored_m = 0.0
            for out_attempt in range(2):
                _perform_verified_reset()

                # Phase 1: Outbound Exploration (Reference Replay, Guided Doorway/Partition A*, or Open-Gap)
                use_ref_replay = bool(ref_out_path and len(ref_out_path) >= 2)
                active_pool = [tuple(p) for p in ref_out_path[1:]] if use_ref_replay else list(goal_pool)
                goal_ptr = 0
                goal_x, goal_y = active_pool[goal_ptr]
                goal_ptr += 1
                checkpoints_done = 0
                cp_start_t = node.sim_now()
                outbound_path = [[round(node.cur_x, 3), round(node.cur_y, 3)]]
                explored_m = 0.0
                prev_x, prev_y = node.cur_x, node.cur_y
                anchor_x, anchor_y = node.cur_x, node.cur_y
                anchor_t = node.sim_now()
                t_exp_start = node.sim_now()
                target_exp_cap = float(ref_explored) if (use_ref_replay and ref_explored) else float(target_depth)

                def _phase1_done() -> bool:
                    if (node.sim_now() - t_exp_start) >= cfg.outbound_timeout_sim:
                        return True
                    if use_ref_replay:
                        if goal_ptr >= len(active_pool) and math.hypot(node.cur_x - goal_x, node.cur_y - goal_y) < 0.15:
                            return True
                        if explored_m >= target_exp_cap and ref_turnoff and math.hypot(node.cur_x - ref_turnoff[0], node.cur_y - ref_turnoff[1]) < 0.25:
                            return True
                        if explored_m >= target_exp_cap * 1.04:
                            return True
                        return False
                    if explored_m < target_depth:
                        return False
                    if cfg.min_blackout_dist > 0.0 and math.hypot(node.cur_x - base_x, node.cur_y - base_y) < cfg.min_blackout_dist:
                        return False
                    if cfg.min_checkpoints > 0 and checkpoints_done < cfg.min_checkpoints:
                        return False
                    return True

                t_wall_out0 = time.time()
                max_wall_out = max(120.0, cfg.outbound_timeout_sim * 1.5)
                while not _phase1_done():
                    if time.time() - t_wall_out0 > max_wall_out:
                        break
                    t_tick = node.sim_now()
                    t_w_tick = time.time()
                    while node.sim_now() - t_tick < 0.05 and (time.time() - t_w_tick) < 0.6:
                        rclpy.spin_once(node, timeout_sec=0.01)

                    step_d = math.hypot(node.cur_x - prev_x, node.cur_y - prev_y)
                    explored_m += step_d
                    prev_x, prev_y = node.cur_x, node.cur_y
                    if len(outbound_path) == 0 or math.hypot(node.cur_x - outbound_path[-1][0], node.cur_y - outbound_path[-1][1]) >= 0.12:
                        outbound_path.append([round(node.cur_x, 3), round(node.cur_y, 3)])

                    if use_ref_replay:
                        while goal_ptr < len(active_pool) and math.hypot(node.cur_x - goal_x, node.cur_y - goal_y) < 0.16:
                            goal_x, goal_y = active_pool[goal_ptr]
                            goal_ptr += 1
                            checkpoints_done += 1
                            cp_start_t = node.sim_now()
                        v_cmd, w_cmd = node.choose_guided_astar_cmd(goal_x, goal_y)
                    elif cfg.funnel_collapsed and node.cur_y < 1.2:
                        target_h = max(1.10, min(2.04, 1.57 + 0.45 * (node.cur_x - (-0.75))))
                        h_diff = normalize_angle(target_h - node.cur_th)
                        w_cmd = max(-0.35, min(0.35, 1.2 * h_diff + 0.25 * (node.scan_right_min - node.scan_left_min)))
                        v_cmd = 0.20
                        if node.scan_front_min < 0.45:
                            v_cmd = 0.08
                            w_cmd = 0.45 if node.scan_left_min > node.scan_right_min else -0.45
                    elif cfg.use_guided_outbound:
                        if math.hypot(node.cur_x - goal_x, node.cur_y - goal_y) < 0.55:
                            goal_x, goal_y = goal_pool[goal_ptr % len(goal_pool)]
                            goal_ptr += 1
                            checkpoints_done += 1
                            cp_start_t = node.sim_now()
                        elif node.sim_now() - cp_start_t > 15.0:
                            goal_x, goal_y = goal_pool[goal_ptr % len(goal_pool)]
                            goal_ptr += 1
                            cp_start_t = node.sim_now()

                        if node.sim_now() - anchor_t > 3.5:
                            if math.hypot(node.cur_x - anchor_x, node.cur_y - anchor_y) < 0.12:
                                turn_d = 0.60 if node.scan_left_min >= node.scan_right_min else -0.60
                                esc_t0 = node.sim_now()
                                esc_w0 = time.time()
                                while node.sim_now() - esc_t0 < 0.9 and (time.time() - esc_w0) < 3.0:
                                    node.drive_raw(-0.08, turn_d)
                                    rclpy.spin_once(node, timeout_sec=0.01)
                            anchor_x, anchor_y = node.cur_x, node.cur_y
                            anchor_t = node.sim_now()

                        v_cmd, w_cmd = node.choose_guided_astar_cmd(goal_x, goal_y)
                    else:
                        if math.hypot(node.cur_x - goal_x, node.cur_y - goal_y) < 1.3:
                            goal_x, goal_y = goal_pool[goal_ptr % len(goal_pool)]
                            goal_ptr += 1

                        if node.sim_now() - anchor_t > 3.5:
                            if math.hypot(node.cur_x - anchor_x, node.cur_y - anchor_y) < 0.12:
                                turn_d = 0.60 if node.scan_left_min >= node.scan_right_min else -0.60
                                esc_t0 = node.sim_now()
                                esc_w0 = time.time()
                                while node.sim_now() - esc_t0 < 1.0 and (time.time() - esc_w0) < 3.0:
                                    node.drive_raw(-0.10, turn_d)
                                    rclpy.spin_once(node, timeout_sec=0.01)
                                goal_x, goal_y = goal_pool[goal_ptr % len(goal_pool)]
                                goal_ptr += 1
                            anchor_x, anchor_y = node.cur_x, node.cur_y
                            anchor_t = node.sim_now()

                        v_cmd, w_cmd = node.choose_open_gap_cmd(goal_x, goal_y)

                    node.drive_raw(v_cmd, w_cmd)

                node.stop_drive()
                node.sim_sleep(0.3)

                if ref_turnoff is not None and ref_explored is not None:
                    d_exp = abs(explored_m - float(ref_explored))
                    d_turn = math.hypot(node.cur_x - float(ref_turnoff[0]), node.cur_y - float(ref_turnoff[1]))
                    if (d_exp >= 1.0 or d_turn >= 1.5) and out_attempt == 0:
                        print(
                            f"  [OUTBOUND ASYMMETRY RETRY] {cfg.name} #{t_idx:02d}: "
                            f"|d_exp|={d_exp:.2f}m, d_turn={d_turn:.2f}m -> retrying outbound"
                        )
                        continue
                    elif d_exp >= 1.0 or d_turn >= 1.5:
                        print(
                            f"  [OUTBOUND ASYMMETRY WARN] {cfg.name} #{t_idx:02d}: "
                            f"|d_exp|={d_exp:.2f}m, d_turn={d_turn:.2f}m"
                        )
                break

            if save_debris_into_specs:
                spec["reference_outbound_path"] = list(outbound_path)
                spec["reference_turnoff_pose"] = [round(node.cur_x, 3), round(node.cur_y, 3)]
                spec["reference_explored_m"] = round(explored_m, 3)

            # Phase 2: Spawn Identical Debris While Heartbeat Remains Active, Then Trigger Blackout
            def _spawn_hb_tick():
                node.drive_raw(0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.01)

            debris_positions = rocks_of_trial(cfg, spec, outbound_path, rng, save_debris_into_specs, _spawn_hb_tick)
            few = few_rocks_warning(len(debris_positions), cfg.debris_min)
            if few:
                print(f"  {few}")
            if debris_positions:
                spawn_random_debris_cluster(
                    debris_positions,
                    wait=True,
                    tick_fn=_spawn_hb_tick,
                )
            node.stop_drive()
            node.sim_sleep(0.2)

            turnoff_x, turnoff_y = node.cur_x, node.cur_y
            if save_debris_into_specs:
                spec["reference_turnoff_pose"] = [round(turnoff_x, 3), round(turnoff_y, 3)]
            dist_from_base = math.hypot(turnoff_x - base_x, turnoff_y - base_y)
            if cfg.crossfire_dynamic:
                run_cmd_bounded(
                    f"GAZEBO_MASTER_URI={gz_master_uri} timeout -k 1 2 gz model -m dyn_obs_1 -x 2.15 -y 0.00 -z 0.25 >/dev/null 2>&1 && "
                    f"GAZEBO_MASTER_URI={gz_master_uri} timeout -k 1 2 gz model -m dyn_obs_2 -x 5.05 -y 0.725 -z 0.25 >/dev/null 2>&1",
                    timeout_s=4.0,
                )
            node.crossfire_t0 = node.sim_now()
            node.return_trajectory = [[round(turnoff_x, 3), round(turnoff_y, 3)]]
            node.recording_return_path = True
            evaluation_offset = contact_run.mark() if contact_run is not None else None
            if contact_run is not None:
                node.evaluation_scan_frames = ScanFrames()
            node.set_heartbeat(False)
            t_blackout = node.sim_now()
            if contact_run is not None:
                evaluation_start_ns = node.get_clock().now().nanoseconds
                evaluation_start_wall_ns = time.monotonic_ns()
            prev_sim_clock = t_blackout
            sim_elapsed_s = 0.0

            # Phase 3: Autonomous Recovery Monitoring (sim-time with monotonic clock guard)
            max_return_wait = max(cfg.return_timeout_base, explored_m * 16.0)
            saw_recovery = False
            success = False
            states_visited = set()
            min_scan_m = 10.0
            lidar_collision_steps = 0
            min_debris_dist_m = 99.0
            node.cmd_v_hist = []
            node.cmd_w_hist = []
            node.cbf_status_stats = {}
            node.max_confirmed_dyn_tracks = 0
            node.crossing_scheduler_modes = set()
            node.ctrl_hz_sum = 0.0
            node.ctrl_hz_n = 0
            node.ctrl_hz_min = float("inf")
            node._last_cb_status_ts = None
            node.recording_cmd_telemetry = True

            t_wall_ret0 = time.time()
            max_wall_ret = max(180.0, max_return_wait * 1.5)
            latest_tp: List[Optional[Tuple[float, float, float]]] = [get_gazebo_true_pose("burger")]
            stop_tp_poll = threading.Event()

            def _poll_true_pose() -> None:
                while not stop_tp_poll.is_set():
                    tp_val = get_gazebo_true_pose("burger")
                    if tp_val is not None:
                        latest_tp[0] = tp_val
                    stop_tp_poll.wait(0.04)

            tp_thread = threading.Thread(target=_poll_true_pose, daemon=True)
            tp_thread.start()
            try:
                while sim_elapsed_s < max_return_wait and (node.sim_now() - t_blackout) < max_return_wait:
                    if time.time() - t_wall_ret0 > max_wall_ret:
                        break
                    t_step = node.sim_now()
                    t_w_step = time.time()
                    while (node.sim_now() - t_step) < 0.10 and (time.time() - t_w_step) < 0.8:
                        rclpy.spin_once(node, timeout_sec=0.01)
                        now_clk = node.sim_now()
                        dt_clk = now_clk - prev_sim_clock
                        if 0.0 < dt_clk < 5.0:
                            sim_elapsed_s += dt_clk
                        elif dt_clk < -1e-3:
                            # Guard against asynchronous /clock reset jump
                            t_step = now_clk
                        prev_sim_clock = now_clk

                    for _ in range(25):
                        rclpy.spin_once(node, timeout_sec=0.0)

                    tp_now = (
                        (node.true_x, node.true_y, node.true_th)
                        if node.true_pose_ready
                        else latest_tp[0]
                    )
                    px_chk, py_chk = (
                        (tp_now[0], tp_now[1]) if tp_now is not None else (node.cur_x, node.cur_y)
                    )

                    states_visited.add(node.ctrl_state)
                    if node.ctrl_state in (
                        "BACKTRACKING_ROTATE",
                        "BACKTRACKING_TRANSLATE",
                        "BACKTRACKING_HYBRID",
                        "LOCAL_TD3_AVOIDANCE",
                        "OBSTACLE_HOLD",
                        "HANDOVER_TO_ARUCO",
                        "MISSION_COMPLETE",
                    ):
                        saw_recovery = True
                    elif (
                        node.ctrl_state != "NORMAL_TELEOP"
                        and math.hypot(px_chk - turnoff_x, py_chk - turnoff_y) >= 0.15
                    ):
                        saw_recovery = True
                    elif (
                        "EMERGENCY_STOP" in states_visited
                        and node.ctrl_state == "NORMAL_TELEOP"
                        and math.hypot(px_chk - base_x, py_chk - base_y) <= max_arrival_error_m
                    ):
                        saw_recovery = True

                    if saw_recovery:
                        if node.scan_all_min < min_scan_m:
                            min_scan_m = node.scan_all_min
                        if node.scan_all_min <= 0.121:
                            lidar_collision_steps += 1
                        if debris_positions:
                            cur_debris_d = min(math.hypot(px_chk - dx, py_chk - dy) for dx, dy in debris_positions)
                            min_debris_dist_m = min(min_debris_dist_m, cur_debris_d)

                    node._append_return_point(px_chk, py_chk)

                    if node.ctrl_state == "MISSION_COMPLETE":
                        saw_recovery = True
                        success = True
                        break
                    if saw_recovery and node.ctrl_state in ("NORMAL_TELEOP", "ARUCO_DOCKING"):
                        success = True
                        break
            finally:
                stop_tp_poll.set()
                tp_thread.join(timeout=1.0)

            contact_arrival_state = success or (
                node.ctrl_state in ("MISSION_COMPLETE", "ARUCO_DOCKING")
                and (saw_recovery or "EMERGENCY_STOP" in states_visited)
            )
            if contact_run is not None:
                evaluation_end_ns = node.get_clock().now().nanoseconds
                evaluation_end_wall_ns = time.monotonic_ns()
            evaluation_scan_frames = node.evaluation_scan_frames
            node.evaluation_scan_frames = None
            node.recording_return_path = False
            node.recording_cmd_telemetry = False
            raw_return_duration = node.sim_now() - t_blackout
            if raw_return_duration >= 0.0 and abs(raw_return_duration - sim_elapsed_s) < 5.0:
                return_duration = raw_return_duration
            else:
                return_duration = max(0.0, sim_elapsed_s)

            true_pose = (
                (node.true_x, node.true_y, node.true_th)
                if node.true_pose_ready
                else (get_gazebo_true_pose("burger") or latest_tp[0])
            )
            if true_pose is not None:
                final_x, final_y, final_th = true_pose
            else:
                final_x, final_y, final_th = node.cur_x, node.cur_y, node.cur_th
            node._append_return_point(final_x, final_y)
            return_trajectory = list(node.return_trajectory)

            err_m = math.hypot(final_x - base_x, final_y - base_y)
            if success and err_m > max_arrival_error_m:
                # Physical Gazebo pose missed base camp beyond strict arrival threshold
                success = False
            elif (
                not success
                and err_m <= max_arrival_error_m
                and node.ctrl_state in ("MISSION_COMPLETE", "ARUCO_DOCKING")
                and (saw_recovery or "EMERGENCY_STOP" in states_visited)
            ):
                success = True

            arrival_success = bool(success)
            debris_collision = bool(debris_positions and min_debris_dist_m < 0.265)
            lidar_collision = bool(lidar_collision_steps >= 4)
            collision_free = not (debris_collision or lidar_collision)
            if strict_collision_free:
                success = bool(arrival_success and collision_free)

            # Return path travel distance
            ret_path_len = 0.0
            for k in range(1, len(return_trajectory)):
                ret_path_len += math.hypot(
                    return_trajectory[k][0] - return_trajectory[k - 1][0],
                    return_trajectory[k][1] - return_trajectory[k - 1][1],
                )

            # Return-phase /cmd_vel velocity sign-reversal (chattering) telemetry
            v_hist = node.cmd_v_hist
            w_hist = node.cmd_w_hist
            cmd_v_reversals = 0
            cmd_v_stall_toggles = 0
            cmd_v_reverse_steps = 0
            prev_sign = 0
            prev_fwd = None
            for v_val in v_hist:
                if v_val < -0.01:
                    cmd_v_reverse_steps += 1
                    sgn = -1
                elif v_val > 0.01:
                    sgn = 1
                else:
                    sgn = 0
                if sgn != 0:
                    if prev_sign != 0 and sgn != prev_sign:
                        cmd_v_reversals += 1
                    prev_sign = sgn
                is_fwd = v_val > 0.02
                is_stl = v_val <= 0.005
                if prev_fwd is None:
                    if is_fwd:
                        prev_fwd = True
                    elif is_stl:
                        prev_fwd = False
                else:
                    if prev_fwd and is_stl:
                        cmd_v_stall_toggles += 1
                        prev_fwd = False
                    elif (not prev_fwd) and is_fwd:
                        cmd_v_stall_toggles += 1
                        prev_fwd = True
            cmd_mean_abs_dv = (
                float(np.mean(np.abs(np.diff(v_hist)))) if len(v_hist) >= 2 else 0.0
            )
            cmd_mean_abs_dw = (
                float(np.mean(np.abs(np.diff(w_hist)))) if len(w_hist) >= 2 else 0.0
            )

            rec = {
                "trial": t_idx,
                "seed": spec["seed"],
                "strategy": strategy,
                "scenario": cfg.name,
                "target_depth_m": target_depth,
                "explored_path_m": round(explored_m, 3),
                "dist_from_base_m": round(dist_from_base, 3),
                "turnoff_pose": [round(turnoff_x, 3), round(turnoff_y, 3)],
                "debris_count": len(debris_positions),
                "debris_positions": spec["debris_positions"],
                "success": success,
                "arrival_success": arrival_success,
                "collision_free": collision_free,
                "debris_collision": debris_collision,
                "lidar_collision": lidar_collision,
                "min_debris_dist_m": round(min_debris_dist_m, 3) if debris_positions else None,
                "min_scan_m": round(min_scan_m, 3) if min_scan_m < 9.9 else None,
                "lidar_collision_steps": lidar_collision_steps,
                "return_duration_s": round(return_duration, 2),
                "terminal_error_cm": round(err_m * 100.0, 2),
                "final_pose": [round(final_x, 3), round(final_y, 3), round(final_th, 3)],
                "return_path_len_m": round(ret_path_len, 3),
                "final_ctrl_state": node.ctrl_state,
                "states_visited": sorted(states_visited),
                "cmd_steps": len(v_hist),
                "cmd_v_sign_reversals": cmd_v_reversals,
                "cmd_v_sign_reversal_rate_pct": round(100.0 * cmd_v_reversals / max(1, len(v_hist) - 1), 3),
                "cmd_v_stall_toggles": cmd_v_stall_toggles,
                "cmd_v_reverse_steps": cmd_v_reverse_steps,
                "cmd_mean_abs_dv": round(cmd_mean_abs_dv, 5),
                "cmd_mean_abs_dw": round(cmd_mean_abs_dw, 5),
                "cbf_stats": dict(node.cbf_status_stats) if node.cbf_status_stats else None,
                "max_confirmed_dyn_tracks": int(node.max_confirmed_dyn_tracks),
                "crossing_scheduler_modes": sorted(node.crossing_scheduler_modes),
                "cbf_max_solve_ms": (
                    round(node.cbf_status_stats["max_solve_ms"], 3)
                    if node.cbf_status_stats and "max_solve_ms" in node.cbf_status_stats
                    else None
                ),
                "ctrl_hz_mean": (
                    round(node.ctrl_hz_sum / node.ctrl_hz_n, 3) if node.ctrl_hz_n > 0 else None
                ),
                "ctrl_hz_min": round(node.ctrl_hz_min, 3) if node.ctrl_hz_n > 0 else None,
                "outbound_path": outbound_path,
                "return_path": return_trajectory,
            }
            if contact_run is not None:
                contact = contact_run.finish(
                    evaluation_start_ns, evaluation_end_ns, (base_x, base_y),
                    contact_arrival_state, max_arrival_error_m,
                )
                contact["source"] = str(contact_run.path.relative_to(contact_run.root.parents[2]))
                contact["legacy_proxy_version"] = LEGACY_VERSION
                contact["clock_window_ns"] = [evaluation_start_ns, evaluation_end_ns]
                contact["wall_monotonic_window_ns"] = [evaluation_start_wall_ns, evaluation_end_wall_ns]
                contact["physics_epoch"] = contact_run.epoch
                contact["trace_file_offset_bytes"] = evaluation_offset
                contact["scan_frames"] = evaluation_scan_frames.report(
                    evaluation_start_ns, evaluation_end_ns,
                )
                rec["contact_evaluation"] = contact
            results.append(rec)
            if on_trial_done is not None:
                on_trial_done(rec, results)
            tag = "PASS" if success else ("COL_FAIL" if arrival_success and not collision_free else "FAIL")
            wall_dt = max(0.1, time.time() - t_wall_trial0)
            sim_dt = max(0.0, node.sim_now() - t_sim_trial0)
            print(
                f"  [{strategy.upper():8s} | {cfg.name:15s} #{t_idx:02d}/{len(scenario_specs)}] "
                f"{tag:8s} | depth={explored_m:5.2f}m | rocks={len(debris_positions)} | "
                f"d_rock={min_debris_dist_m:4.2f}m | err={err_m*100:6.1f}cm | time={return_duration:6.1f}s | end={node.ctrl_state} | RTF={sim_dt/wall_dt:.1f}x"
            )
    finally:
        delete_debris_entities(max_count=debris_cleanup_count)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.shutdown()
        stop_stack(procs, logs, gz_port=gz_port)

    return _summarize_results(cfg, strategy, results)


def main():
    parser = argparse.ArgumentParser(description="Fixed-Variable A/B Disaster Recovery Benchmark")
    parser.add_argument(
        "--scenario",
        default="collapsed",
        choices=list(SCENARIOS.keys()) + ["all", "hard8", "all13", "all15"],
        help="Scenario name, 'all' (classic 5), 'hard8' (new 8 hard/novel), or 'all15' (all 15 scenarios; 'all13' kept as legacy alias)",
    )
    parser.add_argument("--trials", type=int, default=10, help="Trials per strategy (default 10)")
    parser.add_argument("--seed", type=int, default=2026, help="Base deterministic seed")
    parser.add_argument("--rtf", type=float, default=4.0, help="Target Gazebo RTF factor (default 4.0)")
    parser.add_argument(
        "--max-arrival-error-m",
        type=float,
        default=0.25,
        help="Strict maximum physical terminal error in meters for arrival success (default 0.25m = 25cm)",
    )
    parser.add_argument(
        "--out-dir",
        default=os.path.join(WS_ROOT, "benchmark_results", "ab_comparison"),
        help="Output JSON directory",
    )
    parser.add_argument(
        "--reuse-baseline",
        action="store_true",
        help="Reuse saved fixed_specs and baseline results from existing baseline-dir/out-dir JSON and run proposed only",
    )
    parser.add_argument(
        "--baseline-dir",
        default="",
        help="Optional directory to read existing fixed_specs & baseline when --out-dir differs (e.g. phase2_sim2sim)",
    )
    parser.add_argument(
        "--proposed-strategy",
        default="proposed",
        choices=["proposed", "proposed_rl", "phase4", "phase4_real"],
        help="Controller recovery_strategy to benchmark for the proposed slot (default proposed; phase4/phase4_real auto-enables Phase 4 ONNX + dynamic tracker + CBF shield)",
    )
    parser.add_argument(
        "--context-rl-onnx",
        default="",
        help="Optional override path for recovery_controller context_rl_onnx_path parameter",
    )
    parser.add_argument(
        "--disable-phase2b-envelope",
        action="store_true",
        help="Disable Phase 2-B safety & perception envelope (for benchmarking Phase 2-A mode)",
    )
    parser.add_argument(
        "--proposed-only",
        action="store_true",
        help="Run only the proposed strategy slot without running baseline first",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Resume unfinished trials from .partial.json checkpoint in --out-dir",
    )
    parser.add_argument(
        "--gz-port",
        type=int,
        default=11345,
        help="Unique Gazebo master TCP port for parallel runs (default 11345)",
    )
    parser.add_argument(
        "--ros-domain-id",
        type=int,
        default=None,
        help="Unique ROS_DOMAIN_ID for parallel runs (optional)",
    )
    parser.add_argument(
        "--kill-stale",
        action="store_true",
        help="Kill all global gzserver/recovery_controller before start (unsafe during parallel runs)",
    )
    parser.add_argument(
        "--allow-collision-pass",
        action="store_true",
        help="Allow arrival with debris/LiDAR collision to count as PASS (legacy mode; default is strict collision-free)",
    )
    parser.add_argument(
        "--controller-param",
        action="append",
        default=[],
        help="Extra ROS 2 parameter override for proposed recovery_controller (repeatable, e.g. enable_cbf_safety_shield:=true)",
    )
    parser.add_argument(
        "--disable-spatiotemporal-control",
        action="store_true",
        help="Pass enable_spatiotemporal_dynamic_control:=false to recovery_controller for Step B~B-4 ablation control",
    )
    parser.add_argument(
        "--contact-plugin", type=Path, metavar="SHARED_LIBRARY",
        help="Record optional Gazebo 11 physics contacts in a new, empty --out-dir",
    )
    args = parser.parse_args()
    if args.contact_plugin is not None:
        if not args.contact_plugin.is_file():
            parser.error("--contact-plugin must point to a compiled shared library")
        if args.out_dir == os.path.join(WS_ROOT, "benchmark_results", "ab_comparison"):
            parser.error("--contact-plugin requires a dedicated --out-dir")
        if args.resume or args.kill_stale:
            parser.error("--contact-plugin requires a fresh run without --resume or --kill-stale")
        if os.path.exists(args.out_dir) and any(os.scandir(args.out_dir)):
            parser.error("--contact-plugin requires a new or empty --out-dir")

    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["GAZEBO_MASTER_URI"] = f"http://127.0.0.1:{args.gz_port}"
    if args.ros_domain_id is not None:
        os.environ["ROS_DOMAIN_ID"] = str(args.ros_domain_id)

    os.makedirs(args.out_dir, exist_ok=True)
    if args.scenario == "all":
        selected = list(CLASSIC_5)
    elif args.scenario == "hard8":
        selected = list(HARD_8)
    elif args.scenario in ("all13", "all15"):
        selected = list(SCENARIOS.keys())
    else:
        selected = [args.scenario]
    all_reports: Dict[str, dict] = {}
    pending = []

    for s_idx, s_name in enumerate(selected):
        cfg = SCENARIOS[s_name]
        out_path = os.path.join(args.out_dir, f"ab_{s_name}_{args.trials}trials.json")
        partial_path = os.path.join(args.out_dir, f"ab_{s_name}_{args.trials}trials.partial.json")

        base_trials_init: List[dict] = []
        prop_trials_init: List[dict] = []
        base_res: Optional[dict] = None

        base_src_dir = args.baseline_dir if args.baseline_dir else args.out_dir
        base_in_path = os.path.join(base_src_dir, f"ab_{s_name}_{args.trials}trials.json")

        if args.resume and os.path.exists(out_path):
            with open(out_path, "r") as f:
                done_data = json.load(f)
            done_base = list(done_data.get("baseline", {}).get("trials", []))
            done_prop = list(done_data.get("proposed", {}).get("trials", []))
            _check_trials(done_data.get("fixed_specs", []), done_base, f"{out_path} baseline")
            _check_trials(done_data.get("fixed_specs", []), done_prop, f"{out_path} proposed")
            base_ok = args.proposed_only or len(done_base) >= args.trials
            if base_ok and len(done_prop) >= args.trials:
                all_reports[s_name] = {}
                for strategy, rows in (("baseline", done_base), ("proposed", done_prop)):
                    summary = done_data.get(strategy, {}).get("summary", {})
                    if rows:
                        summary.update(_rock_counts(cfg, rows))
                    all_reports[s_name][strategy] = summary
                print(f"\n[RESUME SKIP] {s_name}: already completed ({out_path})")
                continue

        if (args.reuse_baseline or args.proposed_only) and os.path.exists(base_in_path):
            with open(base_in_path, "r") as f:
                prev = json.load(f)
            if not prev.get("fixed_specs"):
                raise SystemExit(f"{base_in_path}: missing fixed_specs")
            specs = prev["fixed_specs"]
            prev_base = prev.get("baseline", {})
            prev_base_trials = list(prev_base.get("trials", []))
            if prev_base_trials:
                _check_trials(specs, prev_base_trials, f"{base_in_path} baseline")
                base_res = _summarize_results(cfg, "baseline", prev_base_trials)
                base_trials_init = prev_base_trials
                by_trial = {int(t["trial"]): t for t in prev_base_trials}
                for sp in specs:
                    bt = by_trial.get(int(sp["trial"]))
                    if bt:
                        if not sp.get("reference_outbound_path") and bt.get("outbound_path"):
                            sp["reference_outbound_path"] = bt["outbound_path"]
                        if not sp.get("reference_turnoff_pose") and bt.get("turnoff_pose"):
                            sp["reference_turnoff_pose"] = bt["turnoff_pose"]
                        if not sp.get("reference_explored_m") and bt.get("explored_path_m") is not None:
                            sp["reference_explored_m"] = bt["explored_path_m"]
            print(f"\n[REUSE BASELINE] Loaded {len(specs)} fixed scenarios & baseline results from {base_in_path}")
            if args.resume and os.path.exists(partial_path):
                with open(partial_path, "r") as f:
                    part = json.load(f)
                prop_trials_init = list(part.get("proposed_trials", []))
                _check_trials(specs, prop_trials_init, f"{partial_path} proposed vs {base_in_path}")
                if "fixed_specs" in part:
                    _check_trials(part["fixed_specs"], prop_trials_init, f"{partial_path} proposed")
                print(f"[RESUME PARTIAL] Loaded {len(prop_trials_init)} proposed trials from {partial_path}")
        elif args.resume and os.path.exists(partial_path):
            with open(partial_path, "r") as f:
                part = json.load(f)
            if not part.get("fixed_specs"):
                raise SystemExit(f"{partial_path}: missing fixed_specs")
            specs = part["fixed_specs"]
            base_trials_init = list(part.get("baseline_trials", []))
            prop_trials_init = list(part.get("proposed_trials", []))
            _check_trials(specs, base_trials_init, f"{partial_path} baseline")
            _check_trials(specs, prop_trials_init, f"{partial_path} proposed")
            print(
                f"\n[RESUME CHECKPOINT] Loaded baseline={len(base_trials_init)}, "
                f"proposed={len(prop_trials_init)} from {partial_path}"
            )
        else:
            specs = generate_fixed_scenarios(cfg, args.trials, args.seed + s_idx * 1000)

        if base_res is None and args.proposed_only:
            ex_trials = []
            if os.path.exists(out_path):
                with open(out_path, "r") as f:
                    existing_out = json.load(f)
                ex_trials = list(existing_out.get("baseline", {}).get("trials", []))
                _check_trials(specs, ex_trials, f"{out_path} baseline")
            base_res = _summarize_results(cfg, "baseline", ex_trials)
        elif base_res is None and prop_trials_init:
            # A new baseline would redraw rocks already used by the proposed strategy.
            completed = {int(row["trial"]) for row in base_trials_init}
            for row in prop_trials_init:
                if int(row["trial"]) not in completed:
                    raise SystemExit(f"{partial_path}: trial {row['trial']} has no baseline. "
                                     "Resuming both strategies would redraw its debris.")

        # Check every selected scenario before the first checkpoint can replace an existing file.
        pending.append((s_name, out_path, partial_path, specs, base_res, base_trials_init, prop_trials_init))

    for s_name, out_path, partial_path, specs, base_res, base_trials_init, prop_trials_init in pending:
        cfg = SCENARIOS[s_name]

        def _save_checkpoint(_rec: dict, _cur: List[dict], *, phase: str) -> None:
            payload = {
                "config": asdict(cfg),
                "fixed_specs": specs,
                "baseline_trials": _cur if phase == "baseline" else (
                    base_res["trials"] if base_res is not None else base_trials_init
                ),
                "proposed_trials": _cur if phase == "proposed" else prop_trials_init,
            }
            _write_json_atomic(partial_path, payload)

        if base_res is None:
            base_res = run_strategy_suite(
                cfg,
                "baseline",
                specs,
                rtf=args.rtf,
                save_debris_into_specs=True,
                initial_results=base_trials_init,
                on_trial_done=lambda rec, cur: _save_checkpoint(rec, cur, phase="baseline"),
                gz_port=args.gz_port,
                ros_domain_id=args.ros_domain_id,
                kill_stale=args.kill_stale,
                strict_collision_free=(not args.allow_collision_pass),
                max_arrival_error_m=args.max_arrival_error_m,
                contact_run=(ContactRun(Path(args.out_dir) / "contacts" / s_name / "baseline",
                                        args.contact_plugin) if args.contact_plugin else None),
            )
            base_trials_init = list(base_res["trials"])
            _save_checkpoint({}, base_trials_init, phase="baseline")

        prop_extra_params = list(args.controller_param)
        if args.disable_spatiotemporal_control:
            prop_extra_params.append("enable_spatiotemporal_dynamic_control:=false")

        prop_res = run_strategy_suite(
            cfg,
            args.proposed_strategy,
            specs,
            rtf=args.rtf,
            save_debris_into_specs=False,
            initial_results=prop_trials_init,
            on_trial_done=lambda rec, cur: _save_checkpoint(rec, cur, phase="proposed"),
            gz_port=args.gz_port,
            ros_domain_id=args.ros_domain_id,
            kill_stale=args.kill_stale,
            context_rl_onnx_path=args.context_rl_onnx,
            disable_phase2b_envelope=args.disable_phase2b_envelope,
            strict_collision_free=(not args.allow_collision_pass),
            max_arrival_error_m=args.max_arrival_error_m,
            extra_controller_params=prop_extra_params,
            contact_run=(ContactRun(Path(args.out_dir) / "contacts" / s_name / "proposed",
                                    args.contact_plugin) if args.contact_plugin else None),
        )

        # Save fixed specs and A/B comparison JSON
        scenario_payload = {
            "config": asdict(cfg),
            "fixed_specs": specs,
            "baseline": base_res,
            "proposed": prop_res,
        }
        _write_json_atomic(out_path, scenario_payload)
        if os.path.exists(partial_path):
            os.remove(partial_path)
        print(f"\n[SAVED] {out_path}")

        per_scen_sum_path = os.path.join(args.out_dir, f"ab_summary_{s_name}_{args.trials}trials.json")
        base_sum_to_save = base_res["summary"]
        if base_sum_to_save.get("trials", 0) == 0 and os.path.exists(per_scen_sum_path):
            try:
                with open(per_scen_sum_path, "r") as f:
                    old_sum = json.load(f)
                old_base_sum = old_sum.get(s_name, {}).get("baseline", {})
                if old_base_sum.get("trials", 0) > 0:
                    base_sum_to_save = old_base_sum
            except Exception:
                pass
        scen_report = {
            "baseline": base_sum_to_save,
            "proposed": prop_res["summary"],
        }
        _write_json_atomic(per_scen_sum_path, {s_name: scen_report})
        all_reports[s_name] = scen_report

    # Aggregate all ab_*_{trials}trials.json files in args.out_dir into ab_summary_all_{trials}trials.json
    full_dir_reports = dict(all_reports)
    for s_key, s_cfg in SCENARIOS.items():
        s_file = os.path.join(args.out_dir, f"ab_{s_key}_{args.trials}trials.json")
        if os.path.exists(s_file):
            try:
                with open(s_file, "r") as f:
                    s_data = json.load(f)
                b_tr = s_data.get("baseline", {}).get("trials", [])
                p_tr = s_data.get("proposed", {}).get("trials", [])
                b_st = s_data.get("baseline", {}).get("summary", {}).get("strategy", "baseline")
                p_st = s_data.get("proposed", {}).get("summary", {}).get("strategy", args.proposed_strategy)
                b_sum = _summarize_results(s_cfg, b_st, b_tr)["summary"] if b_tr else s_data.get("baseline", {}).get("summary", {})
                p_sum = _summarize_results(s_cfg, p_st, p_tr)["summary"] if p_tr else s_data.get("proposed", {}).get("summary", {})
                full_dir_reports[s_key] = {"baseline": b_sum, "proposed": p_sum}
            except Exception:
                pass

    all_master_path = os.path.join(args.out_dir, f"ab_summary_all_{args.trials}trials.json")
    if full_dir_reports:
        _write_json_atomic(all_master_path, full_dir_reports)
    if args.scenario not in ("all",):
        master_path = os.path.join(args.out_dir, f"ab_summary_{args.scenario}_{args.trials}trials.json")
        _write_json_atomic(master_path, all_reports)
        print(f"\n[ALL DONE] Master summary: {master_path} (Directory master: {all_master_path})")
    else:
        print(f"\n[ALL DONE] Master summary: {all_master_path}")


if __name__ == "__main__":
    main()
