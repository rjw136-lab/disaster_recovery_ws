"""The LiDAR's points for the page (#130, #131, #134). Needs no ROS."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from disaster_recovery.scan_points import (
    Ghosts,
    lone_returns,
    nearest_of_each,
    points_on_the_way,
    read_scan,
)

DEG = math.radians(1.0)


def message(ranges, **changes):
    return SimpleNamespace(**{'range_min': 0.12, 'range_max': 3.5, 'angle_min': 0.0, 'angle_increment': DEG,
                              'time_increment': 0.00056, 'ranges': ranges, **changes,
                              'header': SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=500000000))})


def scan_of(ranges, **changes):
    scan = read_scan(message(ranges, **changes))
    assert scan is not None
    return scan


def around(usual=1.5, **at):
    """A whole round of the same distance, but for the rays r<number>=distance."""
    ranges = np.full(360, usual)
    for ray, r in at.items():
        ranges[int(ray[1:])] = r
    return ranges


def test_only_distances_that_mean_something_are_read():
    nan, inf = math.nan, math.inf
    unset = scan_of([1.0, nan, inf, 0.5, 4.2, -0.3], range_min=0.0, range_max=0.0, angle_increment=0.5)
    assert np.array_equal(unset.ranges, [1.0, nan, nan, 0.5, nan, nan], equal_nan=True), '(#57)'
    assert np.array_equal(scan_of([0.09, 0.3, 3.6]).ranges, [nan, 0.3, nan], equal_nan=True)
    for bad in (message([1.0, 1.2], angle_increment=0.0), message([1.0], angle_min=nan), message([]), object()):
        assert read_scan(bad) is None, '(#58, #63)'


def test_the_first_ray_of_the_message_is_the_one_measured_last():
    """As the driver of the LDS-01 does it, and as the live drives show (#134)."""
    times = scan_of(around()).times
    assert (times[0], times[-1]) == pytest.approx((100.5, 100.5 - 359 * 0.00056))
    assert np.ptp(scan_of(around(), time_increment=math.nan).times) == 0.0


def test_a_lone_return_beside_the_robot():
    def lone(**at):
        return list(np.flatnonzero(lone_returns(around(**at))))
    assert lone(r249=0.131) == [249], 'as in the first live test (#131)'
    assert lone(r249=0.131, r251=0.16) == [], 'a thing: two rays meet it'
    assert lone(r0=0.13, r359=0.13) == [], 'the first ray is the neighbour of the last'
    assert lone(r249=0.25) == [], 'farther away a thin leg fills a single ray'
    assert lone(r249=0.131, r250=math.nan) == [249]
    assert list(np.flatnonzero(lone_returns(np.array([0.13, 1.5, 1.5, 1.5, 0.13]), whole_round=False))) == [0, 4]


def left_out(scans, poses=None):
    """For each scan whether a ray was left out. poses: x, y, yaw of the robot; the LiDAR sits over the axle."""
    ghosts, out = Ghosts(), []
    for k, ranges in enumerate(scans):
        pose = (0.0, 0.0, 0.0) if poses is None else poses[k]
        points = points_on_the_way(ranges, DEG * np.arange(360), (0.0, 0.0, 0.0), np.zeros(360), lambda t: pose, pose)
        out.append(bool(ghosts.find(ranges, points, DEG).any()))
    return out


def test_what_flickers_is_left_out_and_a_thin_thing_that_stays_is_not():
    ghost, free = around(r249=0.131), around()
    assert left_out([free, ghost, free, free, ghost, ghost, free]) == [False, True, False, False, True, True, False]
    assert left_out([ghost] * 6) == [True] * 4 + [False] * 2, 'a wire: there again and again'


def wire(poses, at):
    """What the LiDAR says of a wire in the room: one ray, the nearest one."""
    scans = []
    for x, y, yaw in poses:
        dx, dy = at[0] - x, at[1] - y
        scans.append(around(**{f'r{round(math.degrees(math.atan2(dy, dx) - yaw)) % 360}': math.hypot(dx, dy)}))
    return scans


@pytest.mark.parametrize('speed, turning, at', (
    (0.2, 0.0, (0.55, 0.01)),                                  # straight towards it: the nearer, the more it matters
    (0.2, 0.0, (0.35, 0.15)),                                  # past it, 15 cm beside the robot: the ray changes fast
    (0.1, 0.9, (0.18, 0.12)),                                  # and while the robot turns
))
def test_a_thin_thing_stays_in_the_picture_while_the_robot_moves(speed, turning, at):
    poses = [(speed * 0.2 * k, 0.0, turning * 0.2 * k) for k in range(12)]
    scans = wire(poses, at)
    assert min(s.min() for s in scans) < 0.2, 'this test would show nothing'
    assert not any(left_out(scans, poses)[4:])


def test_of_three_rays_the_nearest_is_drawn():
    ranges = np.array([1.0, 0.2, 1.0, math.nan, math.nan, math.nan, 0.9, 1.1, 1.2, 0.5])
    assert list(nearest_of_each(ranges, 3)) == [1, 6, 9]
    assert list(nearest_of_each(ranges[:4], 1)) == [0, 1, 2]


def test_each_ray_is_placed_from_where_the_robot_was_at_its_moment():
    """In the 0.2 s of one round a robot that turns with 0.5 rad/s has turned by 6 degrees."""
    def pose_at(t):
        return None if t > 100.48 else (0.2 * (t - 100.0), 0.0, 0.5 * (t - 100.0))
    lidar, wall = (0.025, -0.006, math.radians(2.6)), 2.0
    scan = scan_of(np.ones(360))
    ranges = np.full(360, math.nan)
    for k, t in enumerate(scan.times):
        x, yaw = 0.2 * (min(t, 100.48) - 100.0), 0.5 * (min(t, 100.48) - 100.0)
        start = x + math.cos(yaw) * lidar[0] - math.sin(yaw) * lidar[1]
        towards = math.cos(yaw + lidar[2] + scan.angles[k])
        if towards > 0.2:
            ranges[k] = (wall - start) / towards                # a wall across the way, at x = 2 m
    last = pose_at(100.48)
    assert last is not None
    points = points_on_the_way(ranges, scan.angles, lidar, scan.times, pose_at, last)
    assert np.nanmax(np.abs(points[:, 0] - wall)) < 0.02
    still = points_on_the_way(ranges, scan.angles, lidar, np.full(360, 100.5), pose_at, last)
    assert np.nanmax(np.abs(still[:, 0] - wall)) > 0.2, 'this test would show nothing'
