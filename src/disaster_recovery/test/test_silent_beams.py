"""The LDS-01 says 0.0 where nothing comes back, Gazebo +inf: both mean that the way is free (#151)."""
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Iterator, List, Sequence

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

REAL = Path(__file__).resolve().parents[1] / "config" / "recovery_params_real.yaml"


@pytest.fixture
def node() -> Iterator[Any]:
    from disaster_recovery.recovery_controller import RecoveryController
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=["--ros-args", "--params-file", str(REAL), "-p", "enable_dynamic_tracker:=true",
                     "-p", "enable_cbf_safety_shield:=true"])
    controller = RecoveryController()
    yield controller
    controller.destroy_node()
    rclpy.shutdown()


def scan(t: float, thing_y: float, nothing: float, wall: float = math.inf) -> SimpleNamespace:
    """A cylinder of 10 cm radius 0.6 m ahead of the LiDAR, and open space or a round wall behind it."""
    a = np.radians(np.arange(360.0) + 2.6)
    along, side = 0.6 * np.cos(a) + thing_y * np.sin(a), -0.6 * np.sin(a) + thing_y * np.cos(a)
    with np.errstate(invalid="ignore"):
        ranges = np.where((np.abs(side) < 0.10) & (along > 0.0), along - np.sqrt(0.01 - side ** 2),
                          wall if wall < 3.5 else nothing)
    ns = int(round(t * 1e9))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)), ranges=ranges.tolist(),
        angle_min=0.0, angle_max=math.radians(359.0), angle_increment=math.radians(1.0), time_increment=0.2 / 360,
        scan_time=0.2, range_min=0.12, range_max=3.5)


def seen_moving(node: Any, nothing: float, wall: float = math.inf) -> List[bool]:
    """The robot stands and the cylinder swings 0.5 m to both sides, 12 s for one swing. Is it known as moving?"""
    from nav_msgs.msg import Odometry
    node.odom_initialized = True
    known = []
    for k in range(60):
        t = 100.0 + 0.2 * k
        for before in (0.15, 0.10, 0.05, 0.0):          # 20 Hz: the scan is only put right between two of them
            odom, ns = Odometry(), int(round((t - before) * 1e9))
            odom.header.stamp.sec, odom.header.stamp.nanosec = ns // 10**9, ns % 10**9
            odom.pose.pose.orientation.w = 1.0
            node.cb_odometry(odom)
        node.cb_scan(scan(t, 0.5 * math.sin(2.0 * math.pi * 0.2 * k / 12.0), nothing, wall))
        node._update_dynamic_tracker(t)
        known.append(any(trk.is_confirmed for trk in node.latest_dynamic_tracks))
    return known


@pytest.mark.parametrize("nothing, wall", [(math.inf, math.inf), (0.0, math.inf), (0.0, 2.0)])
def test_what_moves_is_known_as_moving_before_open_space_and_before_a_wall(
        node: Any, nothing: float, wall: float) -> None:
    known = seen_moving(node, nothing, wall)
    assert all(known[15:]), f"known in {sum(known)} of {len(known)} scans"


@pytest.mark.parametrize("beam_s", [0.0, 0.2 / 360])
def test_the_tracker_is_told_how_long_the_lidar_takes(node: Any, monkeypatch: Any, beam_s: float) -> None:
    """Zero for a simulated scan, which is taken at once (#152)."""
    given: List[float] = []
    update = node.dynamic_tracker.update

    def noted(*args: Any, **more: Any) -> Any:
        given.append(more["beam_s"])
        return update(*args, **more)
    monkeypatch.setattr(node.dynamic_tracker, "update", noted)
    made = scan

    def with_time(*args: Any) -> SimpleNamespace:
        msg = made(*args)
        msg.time_increment = beam_s
        return msg
    monkeypatch.setitem(globals(), "scan", with_time)
    seen_moving(node, 0.0)
    assert given[5:] == [beam_s] * (len(given) - 5)


@pytest.mark.parametrize("silent, free", [
    (range(10, 18), []), (range(10, 19), range(12, 17)), ([*range(355, 360), *range(5)], [357, 358, 359, 0, 1, 2]),
    (range(360), [])])
def test_nine_silent_beams_side_by_side_mean_free_space(node: Any, silent: Sequence[int], free: Sequence[int]) -> None:
    """Six are lost with one packet of the LiDAR. If all are silent it may be the LiDAR itself."""
    ranges = np.full(360, 1.5)
    ranges[list(silent)] = 0.0
    node.latest_raw_ranges = ranges.tolist()
    got = np.asarray(node._free_space_ranges())
    assert np.flatnonzero(np.isposinf(got)).tolist() == sorted(free)
    assert np.flatnonzero(got == 0.0).tolist() == sorted(set(silent) - set(free))


@pytest.mark.parametrize("end", [9, 25])
def test_silent_beams_beside_something_very_near_are_not_free_space(node: Any, end: int) -> None:
    """A post closer than the LiDAR can measure is silent, and its rim, where it just can, is near."""
    ranges = np.full(360, 1.5)
    ranges[10:25] = 0.0
    ranges[end] = 0.13
    node.latest_raw_ranges = ranges.tolist()
    assert not np.isposinf(np.asarray(node._free_space_ranges())).any()


@pytest.mark.parametrize("broken, others", [
    (math.nan, 0), (math.nan, 60), (-math.inf, 0), (-math.inf, 60), (2.0, 0)])
def test_a_lidar_that_hardly_answers_shows_no_free_space(node: Any, broken: float, others: int) -> None:
    """One value among silent beams, or broken ones beside them."""
    ranges = np.zeros(360)
    ranges[180] = broken
    ranges[181:181 + others] = broken
    node.latest_raw_ranges = ranges.tolist()
    assert not np.isposinf(np.asarray(node._free_space_ranges())).any()


@pytest.mark.parametrize("broken", [math.nan, -math.inf, -1.0])
def test_silence_beside_a_broken_value_is_no_free_space(node: Any, broken: float) -> None:
    """A wall on one side, broken values on the other and silence between them."""
    ranges = np.zeros(360)
    ranges[:10], ranges[180:190] = 2.0, broken
    node.latest_raw_ranges = ranges.tolist()
    assert not np.isposinf(np.asarray(node._free_space_ranges())).any()


@pytest.mark.parametrize("broken", [math.nan, -math.inf, -1.0])
def test_broken_values_do_not_make_up_the_five_answers(node: Any, broken: float) -> None:
    """Four real answers and one broken value among 355 silent beams."""
    ranges = np.zeros(360)
    ranges[178:183] = 2.0, 2.0, broken, 2.0, 2.0
    node.latest_raw_ranges = ranges.tolist()
    assert not np.isposinf(np.asarray(node._free_space_ranges())).any()


def test_only_the_tracker_reads_silence_as_free_space(node: Any, monkeypatch: Any) -> None:
    """The map of the A* planner forgot posts that did not answer, and the robot drove into them."""
    from rclpy.time import Time
    from disaster_recovery.recovery_types import SystemState, Waypoint
    given = {}

    def noting(name: str, inner: Any) -> Any:
        def call(*args: Any, **more: Any) -> Any:
            given[name] = np.asarray(more["raw_ranges"], dtype=float)
            return inner(*args, **more)
        return call
    monkeypatch.setattr(node.dynamic_tracker, "update", noting("tracker", node.dynamic_tracker.update))
    monkeypatch.setattr(node.local_planner, "step", noting("planner", node.local_planner.step))
    seen_moving(node, 0.0)
    monkeypatch.setattr(node, "get_clock", lambda: SimpleNamespace(now=lambda: Time(seconds=111.9)))
    node.last_heartbeat_time = Time(seconds=100.0)
    home = Waypoint(-1.0, 0.0, 0.0)
    node.start_pose = node.active_target_wp = home
    node.waypoint_stack.clear()
    node.waypoint_stack.append(home)
    node.state = SystemState.BACKTRACKING_HYBRID
    node.control_loop()
    assert np.isposinf(given["tracker"]).any()
    assert (given["planner"] == 0.0).any() and not np.isposinf(given["planner"]).any()


def test_a_simulated_scan_is_handed_on_as_it_is(node: Any) -> None:
    node.latest_raw_ranges = [1.0, math.inf, 2.0] * 120
    assert node._free_space_ranges() is node.latest_raw_ranges
