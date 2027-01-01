"""When /odom stops the robot stops too: the last pose is no longer where it is (#145)."""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Callable, Iterator, List, Optional, Tuple

import numpy as np
import pytest
import rclpy
from rclpy.time import Time

from disaster_recovery.recovery_controller import RecoveryController, SystemState
from disaster_recovery.recovery_types import Waypoint


def _stamp(t: float) -> SimpleNamespace:
    ns = int(round(t * 1e9))
    return SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)


class _Robot:
    """A controller with a clock of its own, in a 4 m wide room, on its way to a waypoint 2 m ahead."""

    def __init__(self, strategy: str) -> None:
        rclpy.init(args=["--ros-args", "-p", "use_aruco_docking:=false", "-p", f"recovery_strategy:={strategy}",
                         "-p", "enable_td3_avoidance:=false"])
        self.c = RecoveryController()
        self.now = 100.0
        self.sent: List[Tuple[float, float]] = []

        def publish(cmd) -> None:
            self.sent.append((cmd.linear.x, cmd.angular.z))

        setattr(self.c, "get_clock", lambda: SimpleNamespace(now=lambda: Time(seconds=self.now)))
        # what the wheels are told: the message itself, after every filter
        setattr(self.c, "pub_cmd_vel", SimpleNamespace(publish=publish))
        self.odom()
        self.scan()
        home = Waypoint(2.0, 0.0, 0.0)
        self.c.start_pose = home
        self.c.waypoint_stack.clear()
        self.c.waypoint_stack.append(home)
        self.c.active_target_wp = home
        self.c.enable_scan_matching = False
        self.c.state = SystemState.BACKTRACKING_HYBRID

    def odom(self, x: float = 0.0) -> None:
        self.c.cb_odometry(SimpleNamespace(
            header=SimpleNamespace(stamp=_stamp(self.now)),
            pose=SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=0.0, z=0.0), orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )),
            twist=SimpleNamespace(twist=SimpleNamespace(
                linear=SimpleNamespace(x=0.0, y=0.0), angular=SimpleNamespace(z=0.0),
            )),
        ))

    def scan(self, ranges: Optional[np.ndarray] = None) -> None:
        a = np.radians(np.arange(360.0))
        if ranges is None:
            with np.errstate(divide="ignore"):
                ranges = np.minimum(2.0 / np.abs(np.sin(a)), 3.0 / np.abs(np.cos(a)))
        self.c.cb_scan(SimpleNamespace(
            header=SimpleNamespace(stamp=_stamp(self.now)), ranges=ranges.tolist(), angle_min=0.0,
            angle_max=math.radians(359.0), angle_increment=math.radians(1.0), time_increment=0.0, scan_time=0.0,
            range_min=0.12, range_max=3.5,
        ))

    def tick(self) -> Tuple[float, float]:
        """One tick of the return: the last speed command it sent."""
        self.c.last_heartbeat_time = Time(seconds=self.now - 10.0)
        before = len(self.sent)
        self.c.control_loop()
        assert len(self.sent) > before, "the wheels keep the last command when nothing is sent"
        return self.sent[-1]


@pytest.fixture
def robot() -> Iterator[Callable[[str], _Robot]]:
    made: List[_Robot] = []

    def make(strategy: str) -> _Robot:
        made.append(_Robot(strategy))
        return made[-1]

    yield make
    for r in made:
        r.c.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("strategy", ["proposed", "hybrid"])
def test_stops_without_odometry_and_goes_on_with_it(robot, strategy: str) -> None:
    """The scans keep coming. 0.4 s without odometry is a late message, 0.6 s is an outage."""
    r = robot(strategy)
    assert r.tick()[0] > 0.05
    for later, drives in ((0.4, True), (0.6, False), (3.0, False)):
        r.now = 100.0 + later
        r.scan()
        v, w = r.tick()
        assert (v > 0.05) if drives else (v, w) == (0.0, 0.0), later
        assert r.c.state == SystemState.BACKTRACKING_HYBRID     # it waits, the return is not given up
    r.odom(0.1)
    if strategy == "proposed":      # the scan of the outage came from nowhere: not a map to drive by, nor to arrive on
        assert r.tick() == (0.0, 0.0)
    r.scan()
    assert r.tick()[0] > 0.05


def test_goes_on_forward_after_a_long_outage(robot) -> None:
    """5 s of standing still for want of odometry are not 5 s of being stuck."""
    r = robot("proposed")
    r.tick()
    for later in np.arange(0.1, 5.0, 0.1):
        r.now = 100.0 + later
        r.scan()
        r.tick()
    r.odom()
    r.scan()
    assert r.tick()[0] > 0.05


def test_does_not_arrive_on_a_scan_from_the_outage(robot) -> None:
    r = robot("proposed")
    r.now += 1.0
    r.scan()
    r.odom(1.95)
    r.tick()
    assert r.c.state == SystemState.BACKTRACKING_HYBRID
    r.scan()
    r.tick()
    assert r.c.state == SystemState.MISSION_COMPLETE


@pytest.mark.parametrize("nothing", [0.0, math.inf, math.nan])
def test_slow_while_the_lidar_sees_nothing_at_all(robot, nothing: float) -> None:
    """A hall, or a broken LiDAR. One beam that comes back is enough to tell that it works."""
    r = robot("proposed")
    fast, _ = r.tick()
    assert r.c.empty_scan_speed_max == 0.15
    r.c.empty_scan_speed_max = 0.04
    empty = np.full(360, nothing)
    for _ in range(30):
        r.now += 0.1
        r.odom()
        r.scan(empty)
        assert r.tick()[0] <= 0.04
    assert max(v for v, _ in r.sent[-30:]) == pytest.approx(0.04)
    r.c.local_planner.reset()
    empty[180] = 3.0
    r.now += 0.1
    r.odom()
    r.scan(empty)
    assert r.tick()[0] > 0.1 and fast > 0.1


def test_operator_is_not_slowed_down(robot) -> None:
    r = robot("proposed")
    r.c.state = SystemState.NORMAL_TELEOP
    r.scan(np.zeros(360))
    r.c.publish_cmd_vel_safe(SimpleNamespace(linear=SimpleNamespace(x=0.2), angular=SimpleNamespace(z=0.0)))
    assert r.sent[-1] == (0.2, 0.0)


def test_waits_in_the_emergency_stop_until_odometry_is_back(robot) -> None:
    """The way back starts by turning toward the last waypoint: not from a heading of long ago."""
    r = robot("hybrid")
    r.c.state = SystemState.EMERGENCY_STOP
    r.now += 1.0
    r.scan()
    r.tick()
    assert r.c.state == SystemState.EMERGENCY_STOP
    r.odom()
    r.scan()
    r.tick()
    assert r.c.state != SystemState.EMERGENCY_STOP


def test_scan_during_the_outage_has_no_place(robot) -> None:
    """It is neither drawn on the map nor kept as the scan of a waypoint as if the robot still stood there."""
    r = robot("proposed")
    assert r.c.latest_scan_pose == (0.0, 0.0, 0.0)
    r.now += 1.0
    r.scan()
    assert r.c._known_scan_pose() is None
    r.odom(0.5)
    r.scan()
    assert r.c.latest_scan_pose == (0.5, 0.0, 0.0)


def test_map_is_not_drawn_from_an_old_pose_while_driving_out(robot) -> None:
    r = robot("proposed")
    drawn: List[float] = []
    setattr(r.c.local_planner, "observe", lambda *a: drawn.append(r.now))
    r.c.state = SystemState.NORMAL_TELEOP
    r.c._tick_teleop_watchdog(Time(seconds=r.now), 0.1)
    r.now += 1.0
    r.scan()
    r.c._tick_teleop_watchdog(Time(seconds=r.now), 0.1)
    assert drawn == [100.0]
