"""Tests of the opt-in wiring of the variable-command robust CBF into the recovery controller (#111).

1. The model's timing: a command accepted in one tick goes out at the start of the next one, and without a successor,
   after late ticks or after a refusal the robot gets zero and stays stopped until its wheels are surely locked.
2. The scan reduced to one obstacle per robot disk gives the same room as all its points; movers keep moving.
3. The robot slows down in front of a wall, does not stop again and again, and can always leave it.
4. In the controller: off by default and then without any effect; the teleop relay is never filtered.
5. Directional mode: many movers never push the walls out of the view, and none of them is left out (#113).
"""

from __future__ import annotations

import math
import random
from contextlib import contextmanager
from types import SimpleNamespace
from typing import Any, Iterator, List, Optional, Tuple

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist

from disaster_recovery.recovery_controller import RecoveryController
from disaster_recovery.recovery_types import SystemState
from disaster_recovery.robust_cbf_output import LOCK_MS, RobustCbfOutput, obstacle_view
from disaster_recovery.variable_robust_cbf import (
    MODE_LIMITS_UM,
    ObstacleView,
    compute_surface_gap_um,
)

INCREMENT = 2.0 * math.pi / 360.0


def _free(t_ms: int) -> ObstacleView:
    return ObstacleView(t_ms=t_ms, free_radius_mm=3400, obstacles=())


def _drive(
    output: RobustCbfOutput, ticks: int, v: float, w: float, start_ms: int
) -> List[Optional[Tuple[float, float]]]:
    """Ask for the same command in every tick in free space; returns what goes out at the start of each tick."""
    sent = []
    for t in range(start_ms, start_ms + 100 * ticks, 100):
        sent.append(output.begin_tick(t))
        output.request(v, w, _free(t), 0, at_rest=True)
    return sent


# ------------------------------------------------------------------------------------------------- timing

def test_accepted_command_goes_out_one_tick_later_in_whole_steps_below_the_wish() -> None:
    sent = _drive(RobustCbfOutput(), 5, 0.129, -0.40, 1000)
    assert sent[0] is None      # nothing accepted yet, nothing to publish
    assert sent[1:] == [(0.07, -0.31), (0.12, -0.40), (0.12, -0.40), (0.12, -0.40)]


def test_wish_above_the_limits_is_slowed_down_on_the_same_curve() -> None:
    output = RobustCbfOutput()
    v, w = _drive(output, 8, 0.30, 0.60, 1000)[-1] or (0.0, 0.0)
    _, ahead, turn = MODE_LIMITS_UM["auto"]
    assert v == ahead / 1e6 and w < turn / 1e6
    assert w / v == pytest.approx(0.60 / 0.30, abs=0.01 / v)


def test_command_without_a_successor_ends_after_one_tick() -> None:
    output = RobustCbfOutput()
    _drive(output, 3, 0.10, 0.0, 1000)
    assert output.begin_tick(1300) == (0.10, 0.0)
    assert output.begin_tick(1400) == (0.0, 0.0)
    assert output.reason == "NO_REQUEST"
    assert output.begin_tick(1500) is None


@pytest.mark.parametrize("at_rest_ms, first_ms", [(0, 1300 + LOCK_MS), (2100, 2100)])
def test_after_a_stop_the_robot_waits_until_its_wheels_are_locked(at_rest_ms: int, first_ms: int) -> None:
    """Both have to agree: the time that the model needs, and the odometry."""
    output = RobustCbfOutput()
    _drive(output, 3, 0.10, 0.0, 1000)
    output.begin_tick(1300)
    output.stop()
    accepted = {}
    for t in range(1400, 2400, 100):
        output.begin_tick(t)
        accepted[t] = output.request(0.10, 0.0, _free(t), 0, at_rest=t >= at_rest_ms)
    assert [t for t, ok in accepted.items() if ok] == list(range(first_ms, 2400, 100))


def test_stop_of_a_robot_that_stands_does_not_restart_the_wait() -> None:
    output = RobustCbfOutput()
    output.begin_tick(1000)
    output.stop()
    assert output.request(0.10, 0.0, _free(1000), 0, at_rest=True) is True


@pytest.mark.parametrize("late_ms, goes_on", [(20, True), (60, False)])
def test_ticks_that_start_late_use_up_the_hold_that_the_model_allows(late_ms: int, goes_on: bool) -> None:
    """A late start prolongs the running command. Three late ticks of 20 ms are fine, three of 60 ms are too much."""
    output = RobustCbfOutput()
    _drive(output, 4, 0.10, 0.0, 1000)
    sent = []
    for t in range(1400, 1800, 100):
        sent.append(output.begin_tick(t + (late_ms if t < 1700 else 0)))
        output.request(0.10, 0.0, _free(output.slot_ms), 0, at_rest=False)
    assert (sent[-1] == (0.10, 0.0)) is goes_on
    if not goes_on:
        assert (0.0, 0.0) in sent


@pytest.mark.parametrize("case, reason", [
    ("no scan", "UNKNOWN"), ("old scan", "UNKNOWN"), ("slow tick", "DEADLINE"), ("nan", "INVALID"),
    ("wall ahead", "STOP"), ("wall behind", "NO_MARGIN"),
])
def test_refusal_stops_the_robot(case: str, reason: str) -> None:
    output = RobustCbfOutput()
    _drive(output, 4, 0.10, 0.0, 1000)
    output.begin_tick(1400)
    view = {"no scan": None, "old scan": _free(899), "wall ahead": ObstacleView(1400, 3400, ((200, 0, 0, 0),)),
            "wall behind": ObstacleView(1400, 3400, ((-240, 0, 0, 0),))}
    accepted = output.request(math.nan if case == "nan" else 0.10, 0.0, view.get(case, _free(1400)),
                              100_000_000 if case == "slow tick" else 0, at_rest=False)
    assert (accepted, output.reason) == (False, reason)
    output.stop()
    assert output.begin_tick(1500) is None
    assert output.request(0.10, 0.0, _free(1500), 0, at_rest=True) is False


def test_turning_direction_changes_without_a_stop_while_driving() -> None:
    output = RobustCbfOutput()
    _drive(output, 4, 0.10, 0.40, 1000)
    sent = _drive(output, 5, 0.10, -0.40, 1400)
    assert sent == [(0.10, 0.40), (0.10, 0.09), (0.10, 0.0), (0.10, -0.31), (0.10, -0.40)]


# --------------------------------------------------------------------------------------------- obstacle view

def test_one_obstacle_per_disk_gives_the_room_of_the_whole_scan() -> None:
    rng = np.random.default_rng(20261222)
    for _ in range(200):
        ranges = rng.uniform(0.12, 3.5, 360) * rng.choice([1.0, 0.3, 0.1], 360)
        ranges[rng.random(360) < 0.5] = math.inf
        ranges[rng.integers(0, 360, 5)] = [math.nan, 0.0, -1.0, math.inf, math.nan]
        view = obstacle_view(500, ranges.tolist(), -math.pi, INCREMENT, -0.032)
        everything = []
        for k, r in enumerate(ranges):
            if math.isfinite(r) and r > 0.0:
                a = -math.pi + k * INCREMENT
                size = max(0.015, 0.05 * r) + r * INCREMENT / 2
                everything += [math.hypot(-0.032 + r * math.cos(a) - z, r * math.sin(a)) - size for z in (-0.06, 0.02)]
        room = compute_surface_gap_um(view, 500, ((0, 0),))
        assert room is not None
        exact = 1000 * min(everything) - 138 - view.error_mm
        assert exact - 2.5 <= room / 1000 <= exact


def test_mover_is_taken_at_its_closest_point_within_the_horizon() -> None:
    far = [math.inf] * 360
    still = obstacle_view(0, far, -math.pi, INCREMENT, -0.032, [(1.0, 0.0, 0.0, 0.0, 0.2)])
    nearer = obstacle_view(0, far, -math.pi, INCREMENT, -0.032, [(1.0, 0.0, -0.5, 0.0, 0.2)])
    passing = obstacle_view(0, far, -math.pi, INCREMENT, -0.032, [(0.02, 1.0, 0.0, -10.0, 0.2)])
    assert [o[0] for o in still.obstacles] == [1000, 1000]
    assert [o[0] for o in nearer.obstacles] == [650, 650]
    assert passing.obstacles[1][:2] == (20, 0)      # it crosses the front disk, however fast it leaves again
    assert obstacle_view(0, far, -math.pi, INCREMENT, -0.032).obstacles == ()


# -------------------------------------------------------------------------------------------- approach to a wall

def _scan_of_a_wall(distance_m: float, rng: random.Random) -> List[float]:
    """Noisy ranges of a LiDAR 32 mm behind base_link that looks at a wall distance_m ahead of base_link."""
    ranges = []
    for k in range(360):
        c = math.cos(-math.pi + k * INCREMENT)
        r = (distance_m + 0.032) / c if c > 1e-6 else math.inf
        ranges.append(r + rng.gauss(0.0, 0.005) if r <= 3.5 else math.inf)
    return ranges


def test_robot_slows_down_in_front_of_a_wall_instead_of_stopping_again_and_again() -> None:
    rng = random.Random(7)
    output, x, wall = RobustCbfOutput(), 0.0, 1.5
    speeds, view = [], None
    for k in range(400):
        t = 1000 + 100 * k
        output.begin_tick(t)
        if k % 2 == 0:
            view = obstacle_view(t, _scan_of_a_wall(wall - x, rng), -math.pi, INCREMENT, -0.032)
        if not output.request(0.15, 0.0, view, 0, at_rest=output.active == (0.0, 0.0)):
            output.stop()
        speeds.append(output.active[0])
        x += 0.1 * output.active[0]
    clearance = wall - x - 0.02 - 0.098        # front disk: centre 20 mm ahead of base_link, radius 98 mm
    assert max(speeds) == 0.15
    assert 0.04 < clearance < 0.12
    arrival = next(k for k in range(400) if x - sum(speeds[:k]) * 0.1 < 0.02)
    stops = sum(a > 0.0 and b == 0.0 for a, b in zip(speeds[:arrival], speeds[1:arrival]))
    assert stops <= 1, speeds[:arrival]
    for v, w in ((-0.06, 0.0), (0.0, 0.55), (0.0, -0.55)):     # the way back and turning on the spot stay open
        accepted = 0
        for k in range(20):
            t = output.slot_ms + 100
            output.begin_tick(t)
            view = obstacle_view(t, _scan_of_a_wall(wall - x, rng), -math.pi, INCREMENT, -0.032)
            ok = output.request(v, w, view, 0, at_rest=output.active == (0.0, 0.0))
            accepted += ok
            if not ok:
                output.stop()
        assert accepted >= 10, (v, w)
        output.stop()


@pytest.mark.parametrize("room_mm, v, accepted", [(25, 0.05, False), (25, -0.05, True), (45, 0.05, True)])
def test_robot_does_not_enter_a_place_that_it_cannot_leave(room_mm: int, v: float, accepted: bool) -> None:
    """With 25 mm of room the gate alone would accept 1 cm/s towards the obstacle, and nothing after that."""
    output = RobustCbfOutput()
    output.begin_tick(1000)
    view = ObstacleView(1000, 3400, ((20 + 138 + 2 + room_mm, 0, 0, 0),))
    assert output.request(v, 0.0, view, 0, at_rest=True) is accepted


# ------------------------------------------------------------------------------------------------- controller

@contextmanager
def _controller(*options: str) -> Iterator[Tuple[Any, List[Tuple[float, float]], List[int]]]:
    """A real node with a clock that the test sets (ns) and a list instead of the /cmd_vel publisher."""
    rclpy.init(args=["--ros-args", *[a for option in options for a in ("-p", option)]] if options else None)
    try:
        node = RecoveryController()
        try:
            sent: List[Tuple[float, float]] = []
            now = [1_000_000_000]
            node.pub_cmd_vel = SimpleNamespace(publish=lambda m: sent.append((m.linear.x, m.angular.z)))
            node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0]))
            yield node, sent, now
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def _twist(v: float, w: float) -> Twist:
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    return msg


def _see(node: Any, stamp_s: float, scan_time_s: float = 0.0, distance_m: float = 2.0) -> None:
    node.latest_raw_ranges = [distance_m] * 360
    node.latest_scan_angle_min, node.latest_scan_angle_increment = -math.pi, INCREMENT
    node.latest_scan_stamp_sec, node.latest_scan_time_s = stamp_s, scan_time_s


def _tick(node: Any, now: List[int], t_ms: int, v: float, w: float) -> bool:
    now[0] = t_ms * 1_000_000
    node._release_accepted_command(now[0])
    node._odom_rx_ns = now[0]
    node.last_cmd_v, node.last_cmd_w = v, w      # as every caller does before it publishes
    return bool(node.publish_cmd_vel_safe(_twist(v, w)))


def test_without_the_option_commands_go_out_unchanged_and_at_once() -> None:
    with _controller() as (node, sent, now):
        assert node.enable_variable_robust_cbf is False and node.cbf_output is None
        node.state = SystemState.BACKTRACKING_TRANSLATE
        assert _tick(node, now, 1000, 0.2137, -0.777) is True
        assert sent == [(0.2137, -0.777)]
        assert (node.last_cmd_v, node.last_cmd_w) == (0.2137, -0.777)


def test_with_the_option_recovery_commands_pass_the_gate_and_teleop_does_not() -> None:
    with _controller("enable_variable_robust_cbf:=true") as (node, sent, now):
        node.state = SystemState.BACKTRACKING_TRANSLATE
        _see(node, 0.99)
        assert _tick(node, now, 1000, 0.2137, 0.0) is True
        assert sent == [] and (node.last_cmd_v, node.last_cmd_w) == (0.0, 0.0)
        _tick(node, now, 1100, 0.2137, 0.0)
        assert sent == [(0.07, 0.0)] and node.last_cmd_v == 0.07    # what is in effect, not the wish
        _tick(node, now, 1200, 0.0, 0.0)
        assert sent[-2:] == [(0.14, 0.0), (0.0, 0.0)]
        node.state = SystemState.NORMAL_TELEOP
        assert node.publish_cmd_vel_safe(_twist(0.2137, -0.777)) is True
        assert sent[-1] == (0.2137, -0.777)


@pytest.mark.parametrize("at_rest_ms, first_ms", [(0, 1700), (1900, 1900)])
def test_robot_that_teleop_left_rolling_has_to_stand_first(at_rest_ms: int, first_ms: int) -> None:
    with _controller("enable_variable_robust_cbf:=true") as (node, _, now):
        node.state = SystemState.BACKTRACKING_TRANSLATE
        _see(node, 1.0, distance_m=0.15)
        assert _tick(node, now, 1000, 0.1, 0.0) is False    # armed, but no room
        node.state = SystemState.NORMAL_TELEOP
        _tick(node, now, 1100, 0.2, 0.0)
        node.stop_robot()
        node.state = SystemState.BACKTRACKING_TRANSLATE
        accepted = {}
        for t in range(1200, 2200, 100):
            _see(node, t / 1000)
            node.actual_v = 0.1 if t < at_rest_ms else 0.0
            accepted[t] = _tick(node, now, t, 0.1, 0.0)
        assert [t for t, ok in accepted.items() if ok] == list(range(first_ms, 2200, 100))


@pytest.mark.parametrize("stamp_age_s, scan_time_s, distance_m, accepted", [
    (0.1, 0.0, 2.0, True),
    (0.2, 0.2, 2.0, True),      # LDS-01: stamped after the turn, so the oldest beam is 0.4 s old
    (0.4, 0.2, 2.0, False),
    (-0.05, 0.0, 2.0, True),    # stamp just after the start of the tick
    (0.1, -0.2, 2.0, False),
    (0.1, 0.0, 0.15, False),
])
def test_age_and_distance_of_the_scan(
    stamp_age_s: float, scan_time_s: float, distance_m: float, accepted: bool
) -> None:
    with _controller("enable_variable_robust_cbf:=true") as (node, _, now):
        node.state = SystemState.BACKTRACKING_TRANSLATE
        _see(node, 5.0 - stamp_age_s, scan_time_s, distance_m)
        assert _tick(node, now, 5000, 0.1, 0.0) is accepted


def test_stop_of_the_controller_voids_an_accepted_command() -> None:
    with _controller("enable_variable_robust_cbf:=true") as (node, sent, now):
        node.state = SystemState.BACKTRACKING_TRANSLATE
        _see(node, 1.0)
        _tick(node, now, 1000, 0.1, 0.0)
        assert _tick(node, now, 1100, 0.1, 0.0) is True
        node.stop_robot()
        accepted = []
        for t in range(1200, 2000, 100):
            _see(node, t / 1000)
            if _tick(node, now, t, 0.1, 0.0):
                accepted.append(t)
        assert sent[:2] == [(0.07, 0.0), (0.0, 0.0)] and set(sent[2:-2]) == {(0.0, 0.0)}
        assert accepted == [1800, 1900]     # the gate waits as if the void command had still run from 1200 to 1300


@pytest.mark.parametrize("whole_call", [True, False])
def test_command_inhibit_also_holds_back_an_accepted_command(whole_call: bool) -> None:
    """False: another thread has set the event, but its stop_robot() has not come through yet."""
    with _controller("enable_variable_robust_cbf:=true") as (node, sent, now):
        node.state = SystemState.BACKTRACKING_TRANSLATE
        _see(node, 1.0)
        assert _tick(node, now, 1000, 0.1, 0.0) is True
        if whole_call:
            node.inhibit_command_output("TEST")
        else:
            node._cmd_inhibit_event.set()
        _tick(node, now, 1100, 0.1, 0.0)
        assert set(sent) == {(0.0, 0.0)}


def test_confirmed_tracks_are_handed_over_in_the_frame_of_the_robot() -> None:
    with _controller("enable_variable_robust_cbf:=true") as (node, _, now):
        now[0] = 1_000_000_000
        node._release_accepted_command(now[0])
        node.latest_raw_ranges = [math.inf] * 360
        node.latest_scan_angle_min, node.latest_scan_angle_increment = -math.pi, INCREMENT
        node.latest_scan_stamp_sec = 1.0
        node.current_x, node.current_y, node.current_theta = 1.0, 1.0, math.pi / 2
        track = SimpleNamespace(x=1.0, y=2.0, vx=0.0, vy=-0.5, radius=0.2, is_confirmed=True)
        node.latest_dynamic_tracks = [track]
        view = node._robust_cbf_view(node.cbf_output)
        assert view.t_ms == 1000
        assert set(view.obstacles) == {(650, 0, 201, 0)}       # 1 m ahead, 0.5 m/s towards the robot for 0.7 s
        track.is_confirmed = False
        assert node._robust_cbf_view(node.cbf_output).obstacles == ()


def test_option_needs_the_period_of_the_model() -> None:
    with pytest.raises(ValueError, match="cbf_inner_loop_hz 10"):
        with _controller("enable_variable_robust_cbf:=true", "cbf_inner_loop_hz:=20.0"):
            pass


def test_directional_output_drives_past_side_wall_without_stopping() -> None:
    """Directional RobustCbfOutput passes a tight side wall (180 mm) continuously instead of deadlocking."""
    out = RobustCbfOutput(directional=True)
    ranges = [math.inf] * 360
    # Right side wall around -90 deg (index 90 when angle_min = -pi) at 0.18 m
    for idx in range(85, 96):
        ranges[idx] = 0.18
    accepted = 0
    for k in range(10):
        t = 1000 + 100 * k
        out.begin_tick(t)
        view = obstacle_view(t, ranges, -math.pi, INCREMENT, -0.032, directional=True)
        if out.request(0.10, 0.0, view, 1_000_000, at_rest=(k == 0)):
            accepted += 1
    assert accepted == 10
    assert out.active[0] >= 0.07


def test_directional_obstacle_view_covers_multiple_movers_and_respects_cap() -> None:
    """Directional obstacle_view covers every mover's swept trajectory and stays within MAX_OBSTACLES."""
    from disaster_recovery.variable_robust_cbf import MAX_OBSTACLES

    ranges = [0.40] * 360
    movers = [
        (-0.30, 0.0, 0.0, 0.0, 0.15),     # rear mover (closer)
        (0.50, 0.0, -0.40, 0.0, 0.15),    # front mover approaching
    ]
    view = obstacle_view(1000, ranges, -math.pi, INCREMENT, -0.032, movers, directional=True)
    assert len(view.obstacles) <= MAX_OBSTACLES
    # Both rear mover and front mover swept segments must be present (rear=1 disk, front=2 disks)
    assert any(ox < -250 for ox, _, _, _ in view.obstacles)
    assert any(200 <= ox <= 500 and rad >= 210 for ox, _, rad, _ in view.obstacles)


@pytest.mark.parametrize("speed, count", [(0.0, 64), (0.5, 8), (0.5, 32), (0.5, 40), (1.6, 4), (1.6, 16)])
def test_many_movers_never_hide_a_wall_or_each_other(speed: float, count: int) -> None:
    """Movers took all 64 places of the view, and the robot drove at full speed towards a wall 0.2 m ahead (#113)."""
    from disaster_recovery.variable_robust_cbf import MAX_OBSTACLES, directional_command_safe

    ranges = [math.inf] * 360
    for beam in range(-60, 61):     # wall 0.2 m in front of base_link, 0 deg is index 180
        ranges[180 + beam] = 0.232 / math.cos(beam * INCREMENT)
    bearings = [math.pi / 2 + math.pi * k / (count - 1) for k in range(count)]      # beside and behind, driving away
    movers = [(0.9 * math.cos(b), 0.9 * math.sin(b), speed * math.cos(b), speed * math.sin(b), 0.15) for b in bearings]
    steady = ((15, 0),) * 3
    alone = obstacle_view(1000, ranges, -math.pi, INCREMENT, -0.032, directional=True)
    assert directional_command_safe(alone, 1200, steady, (15, 0)) is None
    view = obstacle_view(1000, ranges, -math.pi, INCREMENT, -0.032, movers, directional=True)
    assert len(view.obstacles) <= MAX_OBSTACLES
    assert directional_command_safe(view, 1200, steady, (15, 0)) is None

    # Every mover, now and at the end of the horizon, is one of the obstacles or beyond the free radius
    for x, y, vx, vy, radius in movers:
        for seconds in (0.0, 0.7):
            px, py = 1000 * (x + vx * seconds), 1000 * (y + vy * seconds)
            listed = any(math.hypot(px - ox, py - oy) + 1000 * radius <= r + 0.51 for ox, oy, r, _ in view.obstacles)
            assert listed or math.hypot(px, py) - 1000 * radius >= view.free_radius_mm


def test_directional_output_leaves_a_wall_that_the_error_speed_can_reach() -> None:
    """Behind the robot is a wall, 5 mm from its body. It drives away without a stop, but does not turn there (#113)."""
    for wish, moves in (((0.10, 0.0), True), ((0.02, 0.0), False), ((0.0, 0.3), False)):
        out, x, accepted = RobustCbfOutput(directional=True), 0.0, 0
        for k in range(12):
            now = 1000 + 100 * k
            out.begin_tick(now)
            ranges = [math.inf] * 360
            for beam in range(-60, 61):     # rear wall: 98 + 5 mm behind the rear disk, plus the range error of 17 mm
                ranges[beam % 360] = (0.060 + 0.103 + 0.017 - 0.032 + x) / math.cos(beam * INCREMENT)
            view = obstacle_view(now, ranges, -math.pi, INCREMENT, -0.032, directional=True)
            if out.request(*wish, view, 0, at_rest=(out.active == (0.0, 0.0))):
                accepted += 1
            else:
                out.stop()
            x += 0.1 * out.active[0]
        assert accepted == (12 if moves else 0), (wish, accepted, out.reason)


def test_directional_output_smoothly_decelerates_without_no_margin_chatter() -> None:
    """With 5 Hz scan updates (200 ms), directional lookahead decelerates cleanly in front of a wall."""
    rng = random.Random(11)
    out, x, wall = RobustCbfOutput(directional=True), 0.0, 1.0
    no_margin_stops = 0
    speeds = []
    view = None
    for k in range(150):
        t = 1000 + 100 * k
        out.begin_tick(t)
        if k % 2 == 0:
            view = obstacle_view(t, _scan_of_a_wall(wall - x, rng), -math.pi, INCREMENT, -0.032, directional=True)
        ok = out.request(0.15, 0.0, view, 0, at_rest=(out.active == (0.0, 0.0)))
        if not ok:
            if out.reason == "NO_MARGIN":
                no_margin_stops += 1
            out.stop()
        speeds.append(out.active[0])
        x += 0.1 * out.active[0]
    clearance = wall - x - 0.02 - 0.098
    assert max(speeds) == 0.15
    assert 0.04 < clearance < 0.14
    assert no_margin_stops <= 1
