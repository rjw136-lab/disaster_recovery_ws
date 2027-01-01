#!/usr/bin/env python3
"""What the wheels cannot do is not asked of them, and what is no number stops the robot (#148)."""
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Iterator, List, Tuple

import pytest
import rclpy
import yaml

from disaster_recovery.recovery_controller import HALF_TRACK_M, RecoveryController, SystemState

Robot = Tuple[RecoveryController, List[Tuple[float, float]]]


@pytest.fixture
def robot() -> Iterator[Robot]:
    rclpy.init(args=["--ros-args", "-p", "recovery_strategy:=proposed"])
    c, sent = RecoveryController(), []
    setattr(c, "pub_cmd_vel", SimpleNamespace(publish=lambda m: sent.append((m.linear.x, m.angular.z))))
    c.state = SystemState.BACKTRACKING_HYBRID
    yield c, sent
    c.destroy_node()
    rclpy.shutdown()


def _send(c: RecoveryController, v: float, w: float) -> bool:
    return c.publish_cmd_vel_safe(SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w)))


@pytest.mark.parametrize("v, w", [
    (0.20, 0.0), (0.20, 0.55), (0.20, -0.55), (0.10, 0.55), (-0.20, 0.55), (0.05, 3.0), (0.0, 0.65)])
def test_the_outer_wheel_keeps_up_on_the_same_curve(robot: Robot, v: float, w: float) -> None:
    c, sent = robot
    c.wheel_speed_max = 0.21
    _send(c, v, w)
    got_v, got_w = sent[-1]
    wheel = abs(v) + HALF_TRACK_M * abs(w)
    assert abs(got_v) + HALF_TRACK_M * abs(got_w) == pytest.approx(min(0.21, wheel))
    assert got_v * w == pytest.approx(got_w * v) and got_v * v >= 0.0 and got_w * w >= 0.0
    assert (c.last_cmd_v, c.last_cmd_w) == sent[-1] or wheel <= 0.21      # the next tick starts from what was sent


def test_an_empty_scan_slows_the_turn_with_the_speed(robot: Robot) -> None:
    c, sent = robot
    c._scan_is_empty, c.empty_scan_speed_max = True, 0.15
    _send(c, 0.20, 0.40)
    assert sent[-1] == (pytest.approx(0.15), pytest.approx(0.30))


def test_off_unless_set_and_never_for_the_operator(robot: Robot) -> None:
    c, sent = robot
    assert c.wheel_speed_max == 0.0
    _send(c, 0.20, 0.55)
    assert sent[-1] == (0.20, 0.55)
    c.wheel_speed_max, c.state = 0.21, SystemState.NORMAL_TELEOP
    _send(c, 0.20, 0.55)
    assert sent[-1] == (0.20, 0.55)


@pytest.mark.parametrize("v, w", [(math.nan, 0.0), (0.1, math.nan), (math.inf, 0.0), (0.0, -math.inf)])
@pytest.mark.parametrize("state", [SystemState.BACKTRACKING_HYBRID, SystemState.NORMAL_TELEOP])
def test_no_number_stops_the_robot(robot: Robot, v: float, w: float, state: SystemState) -> None:
    c, sent = robot
    c.state = state
    assert _send(c, v, w) is False
    assert sent[-1] == (0.0, 0.0)


def test_the_real_robot_has_its_limits_on() -> None:
    f = Path(__file__).resolve().parents[1] / "config/recovery_params_real.yaml"
    p = yaml.safe_load(f.read_text())["recovery_controller"]["ros__parameters"]
    assert p["linear_speed_max"] <= p["wheel_speed_max"] <= 0.0330 * 2 * math.pi * 61 / 60  # 61 rpm in the firmware
    assert p["safe_interval_plan_in_thread"] is True
