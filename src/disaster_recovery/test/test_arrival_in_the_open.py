"""Home is reached when the robot stands on it, also where the LiDAR sees next to nothing (#143)."""

from __future__ import annotations

import math
from collections import deque
from typing import List, Optional, Tuple

import numpy as np
import pytest

from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_types import Waypoint

REACH_M = 0.10


def _drive_home(route: List[Tuple[float, float]], no_return: float, seconds: float) -> Tuple[str, float]:
    """A robot does what step() says, 10 Hz, from the end of the route to its beginning; the LiDAR sees too little."""
    planner = ProposedRecoveryPlanner(phase2b_mode=True)
    home, stack = Waypoint(*route[0], 0.0), deque(Waypoint(*q, 0.0) for q in route)
    (x, y), (bx, by) = route[-1], route[-2]
    th, v, w, tag = math.atan2(by - y, bx - x), 0.0, 0.0, ""
    for k in range(int(10 * seconds)):
        tag, v, w, _ = planner.step(
            rx=x, ry=y, rth=th, waypoint_stack=stack, start_pose=home, scan_pts=None, v_max=0.2, w_max=0.65,
            now_sec=100.0 + 0.1 * k, wp_reach_radius=REACH_M, docking_dist_th=0.50, raw_ranges=[no_return] * 360,
            applied_v=v, applied_w=w,
        )
        if tag == "ARRIVED" and home.distance_to(x, y) <= REACH_M:
            break
        if tag == "ARRIVED":        # the controller drives the last stretch itself
            v, w, th = 0.1, 0.0, math.atan2(home.y - y, home.x - x)
        th += 0.1 * w
        x, y = x + 0.1 * v * math.cos(th), y + 0.1 * v * math.sin(th)
    return tag, home.distance_to(x, y)


UP = [(0.0, 0.3 * i) for i in range(11)]
CORNER = UP + [(0.3 * i, 3.0) for i in range(1, 11)]
TWO_CORNERS = CORNER + [(3.0, 3.0 - 0.3 * i) for i in range(1, 9)]


@pytest.mark.parametrize("route", [UP, CORNER, TWO_CORNERS])
@pytest.mark.parametrize("no_return", [math.inf, 0.0])      # Gazebo, LDS-01
def test_comes_home_where_the_lidar_sees_too_little(route: List[Tuple[float, float]], no_return: float) -> None:
    """In a hall fewer than 20 beams come back and the scan counts as none. The breadcrumbs still lead home."""
    tag, distance = _drive_home(route, no_return, 90.0)
    assert tag == "ARRIVED" and distance <= REACH_M


@pytest.mark.parametrize("wall_y, reachable", [(None, True), (0.45, False)])
def test_no_arrival_through_a_wall(wall_y: Optional[float], reachable: bool) -> None:
    """The rule the visibility was made for: 0.25 m from home with a wall in between is not home."""
    planner = ProposedRecoveryPlanner(phase2b_mode=True)
    home = Waypoint(0.0, 0.20, 0.0)
    robot_y = 0.70
    a = np.linspace(-1.2, 1.2, 80)
    wall = np.column_stack((a, np.full(80, (wall_y or 3.0) - robot_y)))
    around = 2.5 * np.column_stack((np.cos(np.linspace(0, 6.2, 90)), np.sin(np.linspace(0, 6.2, 90))))
    pts = np.vstack((wall, around)) if wall_y else around
    tag = ""
    for k in range(5):
        tag, *_ = planner.step(
            rx=0.0, ry=robot_y, rth=-math.pi / 2, waypoint_stack=deque([home]), start_pose=home,
            scan_pts=np.column_stack((-pts[:, 1], pts[:, 0])), v_max=0.2, w_max=0.65, now_sec=1.0 + 0.1 * k,
            wp_reach_radius=REACH_M, docking_dist_th=0.60, applied_v=0.0, applied_w=0.0,
        )
    assert (tag == "ARRIVED") == reachable


def _step(planner: ProposedRecoveryPlanner, stack: deque, home: Waypoint, x: float, now: float) -> str:
    return planner.step(
        rx=x, ry=0.0, rth=math.pi, waypoint_stack=stack, start_pose=home, scan_pts=None, v_max=0.2, w_max=0.65,
        now_sec=now, wp_reach_radius=REACH_M, docking_dist_th=0.50, raw_ranges=[0.0] * 360, applied_v=0.0,
        applied_w=0.0,
    )[0]


def test_near_is_not_there() -> None:
    """Without a look only the spot under the robot is reached: not home 0.25 m away, nor the breadcrumb at 0.3 m."""
    planner = ProposedRecoveryPlanner(phase2b_mode=True)
    home = Waypoint(0.0, 0.0, 0.0)
    assert _step(planner, deque([home]), home, 0.25, 1.0) != "ARRIVED"
    stack = deque([home, Waypoint(1.0, 0.0, 0.0), Waypoint(1.3, 0.0, 0.0), Waypoint(1.6, 0.0, 0.0)])
    _step(planner, stack, home, 1.88, 1.1)
    assert len(stack) == 4
    _step(planner, stack, home, 1.66, 1.2)
    assert len(stack) == 3


@pytest.mark.parametrize("blocked", [False, True])
def test_wall_that_is_seen_counts_also_under_the_robot(blocked: bool) -> None:
    """Home 0.09 m ahead by the odometry, and the map has a wall in between: then the odometry is wrong."""
    planner = ProposedRecoveryPlanner(phase2b_mode=True)
    home = Waypoint(0.0, 0.0, 0.0)
    _step(planner, deque([home]), home, 1.0, 1.0)       # places the grid
    if blocked:
        ix, _ = planner.grid.world_to_grid(0.05, 0.0)
        planner.grid.occ[ix, :] = 1.0
    assert (_step(planner, deque([home]), home, 0.09, 1.1) == "ARRIVED") is not blocked


def test_waiting_is_not_being_stuck() -> None:
    """The controller held the robot for 5 s because no odometry came. Going on, it does not back off first."""
    planner = ProposedRecoveryPlanner(phase2b_mode=True)
    home = Waypoint(0.0, 0.0, 0.0)
    stack = deque([home])
    for k in range(10):
        assert _step(planner, stack, home, 2.0, 1.0 + 0.1 * k) != "ESCAPE"
    planner.restart_stuck_timers()
    for k in range(10):
        assert _step(planner, stack, home, 2.0, 7.0 + 0.1 * k) != "ESCAPE"
    assert "ESCAPE" in [_step(planner, stack, home, 2.0, 8.0 + 0.1 * k) for k in range(60)]     # stuck is still found
