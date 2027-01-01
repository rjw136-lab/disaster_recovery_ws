"""The correction against waypoints and the start scan: leave a right pose alone, and still find a wrong one (#139).

The robot is driven through ray-cast rooms. Where odometry is the true pose, any movement of the believed pose is an
error of the correction; where a test gives the two apart, the correction has to find the difference.
"""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Callable, Iterator

import numpy as np
import pytest
import rclpy
from rclpy.time import Time

from disaster_recovery.recovery_controller import RecoveryController, SystemState
from disaster_recovery.recovery_types import Waypoint

LIDAR_X = -0.032        # base_scan behind base_link on the TurtleBot3 Burger, m
ROOM = [
    (-1.6, -1.4, 2.4, -1.4), (2.4, -1.4, 2.4, 1.9), (2.4, 1.9, -1.6, 1.9), (-1.6, 1.9, -1.6, -1.4),
    (0.9, 1.9, 0.9, 1.2), (0.9, 1.2, 1.5, 1.2), (1.5, 1.2, 1.5, 1.9),
]


def _ranges(pose: tuple, walls: list, disks: tuple, noise: np.random.Generator | None) -> np.ndarray:
    """360 beams of the LiDAR of a robot whose base_link stands at pose = (x, y, yaw); m, rad."""
    x, y, th = pose
    sx, sy = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
    a = th + np.radians(np.arange(360.0))
    dx, dy = np.cos(a), np.sin(a)
    best: np.ndarray = np.full(360, np.inf)
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x1 - sx) * ey - (y1 - sy) * ex) / den
            u = ((x1 - sx) * dy - (y1 - sy) * dx) / den
        best = np.where((np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1) & (t < best), t, best)
    for cx, cy, radius in disks:
        b = dx * (cx - sx) + dy * (cy - sy)
        q = b * b - ((cx - sx) ** 2 + (cy - sy) ** 2 - radius * radius)
        with np.errstate(invalid="ignore"):
            t = b - np.sqrt(q)
        best = np.where((q > 0) & (t > 0) & (t < best), t, best)
    if noise is not None:
        best = best + noise.normal(0.0, 0.01, 360)
    return np.where(best > 3.5, np.inf, best)


class _Robot:
    """A controller fed through cb_odometry and cb_scan, with odometry equal to the true pose."""

    def __init__(self, walls: list, noise: np.random.Generator | None = None) -> None:
        rclpy.init(args=["--ros-args", "-p", "use_aruco_docking:=false"])
        self.c = RecoveryController()
        self.walls, self.noise = walls, noise
        self.disks: tuple = ()
        self.t = 0.0

    def close(self) -> None:
        self.c.destroy_node()
        rclpy.shutdown()

    def odom(self, *pose: float) -> None:
        x, y, th = pose
        q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(th / 2), w=math.cos(th / 2))
        still = SimpleNamespace(linear=SimpleNamespace(x=0.0, y=0.0), angular=SimpleNamespace(z=0.0))
        self.c.cb_odometry(SimpleNamespace(
            pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0), orientation=q)),
            twist=SimpleNamespace(twist=still),
        ))

    def scan(self, *pose: float) -> None:
        self.feed(_ranges(pose, self.walls, self.disks, self.noise))

    def feed(self, ranges: np.ndarray) -> None:
        self.t += 0.2
        sec = int(self.t)
        stamp = SimpleNamespace(sec=sec, nanosec=int(round((self.t - sec) * 1e9)))
        self.c.cb_scan(SimpleNamespace(
            header=SimpleNamespace(stamp=stamp), ranges=ranges.tolist(),
            angle_min=0.0, angle_max=math.radians(359.0), angle_increment=math.radians(1.0),
            range_min=0.12, range_max=3.5, scan_time=0.2,
        ))

    def go_back_to(self, target: Waypoint | None) -> None:
        self.c.state = SystemState.BACKTRACKING_HYBRID
        self.c.active_target_wp = target

    def match(self, odometry: tuple, truth: tuple, times: int = 10) -> None:
        for _ in range(times):
            self.odom(*odometry)
            self.scan(*truth)
            self.c.perform_scan_matching_correction()

    def restore_link(self) -> None:
        for sec in (1.0, 2.3):
            self.c._tick_link_restoration(Time(seconds=sec), 0.1)
        assert self.c.state == SystemState.NORMAL_TELEOP

    def off(self, x: float, y: float) -> float:
        return math.hypot(self.c.current_x - x, self.c.current_y - y)


@pytest.fixture
def robot() -> Iterator[Callable[..., _Robot]]:
    made: list[_Robot] = []

    def make(*args, **kwargs) -> _Robot:
        made.append(_Robot(*args, **kwargs))
        return made[-1]

    yield make
    for r in made:
        r.close()


def test_facing_back_at_the_start_does_not_move_the_pose(robot) -> None:
    """The LiDAR sits 32 mm behind base_link: compared in the sensor frame, half a turn looks like 64 mm of travel."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    for _ in range(12):
        r.odom(0.05, 0.02, math.pi)
        r.scan(0.05, 0.02, math.pi)
        r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count >= 10
    assert r.off(0.05, 0.02) < 0.01


def test_scan_older_than_the_odometry_does_not_turn_the_pose(robot) -> None:
    """The robot turns at 0.6 rad/s and the correction runs 0.1 s after the scan: 3.4 deg are motion, not an error."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    for k in range(12):
        th = 0.4 + 0.12 * k
        r.odom(0.10, 0.0, th)
        r.scan(0.10, 0.0, th)
        r.odom(0.10, 0.0, th + 0.06)
        r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count >= 10
    assert abs(math.degrees(r.c.corr_th)) < 0.4
    assert r.off(0.10, 0.0) < 0.01


def test_waypoint_logged_after_its_scan_is_no_false_reference(robot) -> None:
    """A waypoint is logged up to 0.2 s after the scan it keeps. In a turn the two differ by several degrees."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.c.state = SystemState.NORMAL_TELEOP
    r.odom(0.27, 0.0, 0.40)
    r.scan(0.27, 0.0, 0.40)
    r.odom(0.31, 0.02, 0.51)        # 0.31 m from the start: logged here, with the scan from (0.27, 0.00, 0.40)
    assert len(r.c.waypoint_stack) == 2
    waypoint = r.c.waypoint_stack[-1]
    assert (waypoint.x, waypoint.y, waypoint.theta) == pytest.approx((0.31, 0.02, 0.51))    # where to drive to
    assert waypoint.scan_pose == pytest.approx((0.27, 0.0, 0.40))                           # what the scan saw
    r.c.start_pose = Waypoint(-9.0, -9.0, 0.0)      # far away, so only the waypoint is matched
    r.go_back_to(waypoint)
    for _ in range(12):
        r.odom(0.40, 0.05, 0.60)
        r.scan(0.40, 0.05, 0.60)
        r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count >= 10
    assert abs(math.degrees(r.c.corr_th)) < 0.4
    assert r.off(0.40, 0.05) < 0.01


def test_long_wall_and_new_debris_do_not_drag_the_pose_along_the_wall(robot) -> None:
    """Start of the collapsed building: one long wall and a small fragment, and debris that fell later next to both.

    Along the wall there is almost nothing to hold on to, so the debris must not decide the position there.
    """
    wall, fragment = (-6.0, -1.85, 6.0, -1.85), (2.25, 1.0, 2.40, 0.78)
    r = robot([wall, fragment], noise=np.random.default_rng(133))
    r.odom(0.0, 0.0, math.pi / 2)
    r.scan(0.0, 0.0, math.pi / 2)
    r.disks = ((2.05, 1.05, 0.18), (-0.9, -1.55, 0.18), (1.1, 1.3, 0.18))
    r.go_back_to(r.c.start_pose)
    worst = 0.0
    for k in range(60):
        s = max(0.0, 1.0 - k / 40.0)
        x, y = 0.45 * s, 0.60 * s
        r.odom(x, y, -2.2)
        r.scan(x, y, -2.2)
        r.c.perform_scan_matching_correction()
        worst = max(worst, r.off(x, y))
    assert r.c._icp_run_count >= 50 and r.c.scan_match_count >= 20
    assert worst < 0.05


def test_wrong_odometry_is_still_corrected_at_the_start(robot) -> None:
    """The other side of the rule: 0.28 m and 2 deg of wheel error are taken out within ten scans."""
    r = robot(ROOM, noise=np.random.default_rng(7))
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    for _ in range(10):
        r.odom(0.10 + 0.20, -0.05 + 0.20, 2.8 + math.radians(2.0))
        r.scan(0.10, -0.05, 2.8)
        r.c.perform_scan_matching_correction()
    assert r.off(0.10, -0.05) < 0.03
    assert abs(math.degrees(r.c.current_theta) - math.degrees(2.8)) < 0.5


def test_unusable_scan_leaves_no_points_to_match(robot) -> None:
    """The points of the matcher go with latest_scan_pts, so an old scan is never matched at a new pose."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    assert len(r.c._latest_match_pts) > 1.8 * len(r.c.latest_scan_pts)      # every beam, not every second one
    r.walls = []
    r.scan(0.0, 0.0, 0.0)
    assert r.c.latest_scan_pts is None and r.c._latest_match_pts is None


def test_near_walls_show_the_error_across_them(robot) -> None:
    """The robot stands 0.30 m from the start and odometry says 0.06 m. The only walls across y are 0.4 to 1 m away,
    where neighbouring beams are less than 2 cm apart: they must count, or the return ends here (arrival radius 0.12 m).
    """
    sides = [(x, -0.9, x, 0.9) for x in (-1.6, 1.6)]
    r = robot(sides + [(-0.4, y, 0.4, y) for y in (-0.7, 0.7)])
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.0, -0.06, 0.0), (0.0, -0.30, 0.0), times=1)
    assert r.c.current_y < -0.14
    r.match((0.0, -0.06, 0.0), (0.0, -0.30, 0.0))
    assert r.off(0.0, -0.30) < 0.02


def test_walls_close_on_both_sides_are_matched(robot) -> None:
    """Every beam on a wall 0.4 m away: adjacent points are 7 mm apart, too close for a surface normal of their own."""
    r = robot([(x, -0.24, x, 0.24) for x in (-0.4, 0.4)])
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.08, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert r.off(0.0, 0.0) < 0.01


def test_drift_beyond_the_first_search_is_found_at_the_start(robot) -> None:
    """0.37 m of drift: no wall point has its partner within the usual 0.30 m."""
    r = robot([(x, -0.4, x, 0.4) for x in (-1.0, 1.0)])
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.37, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert r.off(0.0, 0.0) < 0.01


def test_correction_does_not_come_back_after_the_link_is_restored_at_home(robot) -> None:
    """The restored link clears the correction and anchors a new start at the odometry pose. The scan kept for it was
    placed with the old correction, and the next return would find that again as an error of 0.3 m."""
    r = robot(ROOM)
    r.c.reset_corr_on_episode = True
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.0, 0.0, 0.0), (0.30, 0.0, 0.0))
    assert r.c.corr_x > 0.28
    r.c.state = SystemState.MISSION_COMPLETE
    r.restore_link()
    assert (r.c.corr_x, r.c.corr_y, r.c.corr_th) == (0.0, 0.0, 0.0)
    assert r.c.start_pose.scan_pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    r.go_back_to(r.c.start_pose)
    r.match((0.0, 0.0, 0.0), (0.30, 0.0, 0.0))
    assert r.c._icp_run_count >= 10
    assert r.off(0.0, 0.0) < 0.01


@pytest.mark.parametrize("before_first_pose", [True, False])
def test_start_scan_of_unknown_pose_is_replaced_by_the_next(robot, before_first_pose: bool) -> None:
    """A scan can arrive before the first odometry (here from where the robot stood before it was put back), or while
    odometry is not a number. It fills in as the start scan, but must not stay the reference of the whole return."""
    r = robot(ROOM)
    if before_first_pose:
        r.scan(0.20, 0.0, 0.0)
        r.odom(0.0, 0.0, 0.0)
        assert r.c.start_scan_pts is not None and r.c.start_pose.scan_pose is None
    else:
        r.odom(0.0, 0.0, 0.0)
        r.odom(math.nan, 0.0, 0.0)
        r.scan(0.0, 0.0, 0.0)
        r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    assert r.c.start_pose.scan_pose == (0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.05, 0.0, 0.0), (0.05, 0.0, 0.0))
    assert r.c.scan_match_count >= 10
    assert r.off(0.05, 0.0) < 0.01


def test_scan_from_before_a_lidar_outage_is_no_reference_far_from_it(robot) -> None:
    """Waypoints logged while the LiDAR is silent all keep its last scan. The way between two scans limits a match."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.c.state = SystemState.NORMAL_TELEOP
    for x in (0.31, 0.62, 0.93, 1.24):
        r.odom(x, 0.0, 0.0)
    last = r.c.waypoint_stack[-1]
    assert last.x == pytest.approx(1.24) and last.scan_pose == pytest.approx((0.0, 0.0, 0.0))
    r.go_back_to(last)
    r.match((1.24, 0.0, 0.0), (1.24, 0.0, 0.0))
    assert r.c.scan_match_count == 0 and r.c._icp_run_count == 0


def test_link_restored_on_the_way_keeps_the_scan_with_its_pose(robot) -> None:
    """Far from home the breadcrumbs and the last scan survive a restored link; so must the pose of that scan."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.c.state = SystemState.NORMAL_TELEOP
    r.odom(1.0, 0.0, 0.0)
    r.scan(1.0, 0.0, 0.0)
    r.go_back_to(r.c.waypoint_stack[-1])
    r.restore_link()
    r.odom(1.31, 0.0, 0.0)
    assert len(r.c.waypoint_stack) == 3
    assert r.c.waypoint_stack[-1].scan_pose == pytest.approx((1.0, 0.0, 0.0))


def test_moving_obstacle_is_not_matched_for_want_of_other_points(robot) -> None:
    """22 beams hit something fixed and 61 a moving obstacle: too few fixed points mean no match, not one on all."""
    def seen(distance: float) -> np.ndarray:
        ranges = np.zeros(360)
        for first, last in ((60, 74), (160, 174), (260, 276)):
            ranges[first:last:2] = 1.4
        beams = np.arange(-30, 31)
        ranges[beams] = distance / np.cos(np.radians(beams))
        return ranges

    r = robot([])
    r.odom(0.0, 0.0, 0.0)
    r.feed(seen(0.73))
    r.go_back_to(r.c.start_pose)
    r.c.latest_dynamic_tracks = [SimpleNamespace(is_confirmed=True, x=0.62 + LIDAR_X, y=0.0, radius=0.24)]
    r.feed(seen(0.62))
    r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 0 and r.off(0.0, 0.0) == 0.0


def test_heading_that_must_not_change_does_not_block_the_rest(robot) -> None:
    """A scan full of spikes corrects x only. The heading correction in use, here above its limit, stays exactly as it
    is: taken apart and put together again it grew by 7e-17 rad, which refused the whole correction."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.c.corr_th = 0.08
    r.odom(0.05, 0.0, 1.0)
    r.scan(0.0, 0.0, 1.08)
    r.c.latest_scan_spike_ratio = 0.04
    r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 1
    assert r.c.corr_th == 0.08
    assert r.c.corr_x < -0.01


def test_refused_scan_is_not_matched_again(robot) -> None:
    """The control loop runs twice per scan. The same scan at the same pose gives the same answer: ask it once."""
    r = robot([(x, -0.4, x, 0.4) for x in (-1.0, 1.0)])
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.odom(0.55, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    for _ in range(3):
        r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 0 and r.c._icp_run_count == 1


def test_position_along_a_bare_corridor_stays_with_the_odometry(robot) -> None:
    """Two long walls tell the way across, here 4 cm of error, and nothing about the position along them. The ends of
    what the LiDAR sees move with the robot."""
    r = robot([(-12.0, y, 12.0, y) for y in (-0.8, 0.8)], noise=np.random.default_rng(5))
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.match((0.60, 0.09, math.pi), (0.60, 0.05, math.pi), times=40)
    assert r.c._icp_run_count >= 35 and r.c.scan_match_count >= 5
    assert abs(r.c.current_y - 0.05) < 0.015 and abs(r.c.current_x - 0.60) < 0.03


def test_noise_does_not_slide_the_pose_along_a_corridor() -> None:
    """The noise of the LiDAR tilts the walls a little, and a match may use that to slide along them. The pull to the
    odometry holds it: after 8 scans 12 mm rms over these 12 corridors, 30 mm without it."""
    slid = []
    for seed in range(12):
        r = _Robot([(-12.0, y, 12.0, y) for y in (-1.2, 1.2)], noise=np.random.default_rng(seed))
        try:
            r.odom(0.0, 0.0, 0.0)
            r.scan(0.0, 0.0, 0.0)
            r.go_back_to(r.c.start_pose)
            r.match((0.60, 0.09, math.pi), (0.60, 0.05, math.pi), times=8)
            assert abs(r.c.current_y - 0.05) < 0.01
            slid.append(r.c.current_x - 0.60)
        finally:
            r.close()
    assert np.sqrt(np.mean(np.square(slid))) < 0.020, slid


def test_refused_scan_may_fit_another_reference(robot) -> None:
    """The next waypoint becomes the target before the next scan comes: that is another question."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    good = r.c.start_pose
    r.c.start_pose = Waypoint(-9.0, -9.0, 0.0)
    bad = Waypoint(0.0, 0.0, 0.0, good.scan_pts, match_pts=good.match_pts[:20], scan_pose=(0.0, 0.0, 0.0))
    r.odom(0.10, 0.0, 0.0)
    r.scan(0.06, 0.0, 0.0)
    r.go_back_to(bad)
    r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 0
    r.go_back_to(good)
    r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 1


def test_something_that_moved_is_not_the_robots_own_motion(robot) -> None:
    """The robot stands. Half of what it sees came 0.1 m nearer, the rest is new: too little agrees to correct with."""
    def seen(panel: float, others: float) -> np.ndarray:
        ranges = np.zeros(360)
        beams = np.arange(-30, 31)
        ranges[beams] = panel / np.cos(np.radians(beams))
        ranges[60:300:5] = others
        return ranges

    r = robot([])
    r.odom(0.0, 0.0, 0.0)
    r.feed(seen(1.0, 2.5))
    r.go_back_to(r.c.start_pose)
    for _ in range(10):
        r.odom(0.0, 0.0, 0.0)
        r.feed(seen(0.9, 1.5))
        r.c.perform_scan_matching_correction()
    assert r.off(0.0, 0.0) < 0.001


def _plate_in_a_room(distance: float, half_deg: int, room: float) -> np.ndarray:
    """Something flat ahead, seen under +-half_deg, in a square room of the given half width. The LiDAR sees 3.5 m."""
    a = np.radians((np.arange(360) + 180) % 360 - 180)
    with np.errstate(divide="ignore"):
        ranges = np.minimum(room / np.abs(np.cos(a)), room / np.abs(np.sin(a)))
    ahead = np.abs(np.degrees(a)) <= half_deg + 0.5
    ranges[ahead] = distance / np.cos(a[ahead])
    return np.where(ranges > 3.5, np.inf, ranges)


@pytest.mark.parametrize("half_deg, room", [(15, 1.5), (30, 1.5), (45, 1.5), (30, 3.0)])
def test_wide_thing_that_moved_does_not_pull_the_pose(robot, half_deg: int, room: float) -> None:
    """The robot stands, a door or a cupboard came 0.1 m nearer and the room stayed. A pose half way between fits both
    badly: the scan as a whole must fit better than from where the robot believes to be."""
    r = robot([])
    r.odom(0.0, 0.0, 0.0)
    r.feed(_plate_in_a_room(1.0, half_deg, room))
    r.go_back_to(r.c.start_pose)
    for _ in range(15):
        r.odom(0.0, 0.0, 0.0)
        r.feed(_plate_in_a_room(0.9, half_deg, room))
        r.c.perform_scan_matching_correction()
    assert r.off(0.0, 0.0) < 0.005


@pytest.mark.parametrize("share", ["59 %", "67 %"])
def test_one_flat_piece_is_not_enough(robot, share: str) -> None:
    """Only a plate fits, with a short piece beside it or more of the rest gone: it came nearer, not the robot."""
    def seen(plate: float, others: float) -> np.ndarray:
        ranges = np.zeros(360)
        beams = np.arange(-30, 31)
        ranges[beams] = plate / np.cos(np.radians(beams))
        ranges[100:(330 if share == "59 %" else 310):(5 if share == "59 %" else 7)] = others
        if share == "59 %":
            ranges[88:93] = 1.5
        return ranges

    r = robot([])
    r.odom(0.0, 0.0, 0.0)
    r.feed(seen(1.0, 2.5))
    r.go_back_to(r.c.start_pose)
    for _ in range(10):
        r.odom(0.0, 0.0, 0.0)
        r.feed(seen(0.9, 1.5))
        r.c.perform_scan_matching_correction()
    assert r.c.last_icp_stats["inlier_ratio"] > 0.55
    assert r.off(0.0, 0.0) < 0.001


def test_half_a_scan_of_a_corner_is_enough(robot) -> None:
    """After a collapse half of the beams meet something new. Two walls at an angle still tell the place."""
    r = robot([(1.5, -1.0, 1.5, 1.2), (-0.6, 1.2, 1.5, 1.2)], noise=np.random.default_rng(3))
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.disks = ((-1.0, 0.0, 0.45), (-0.5, -1.1, 0.40))
    r.match((0.10, 0.0, 0.0), (0.02, 0.0, 0.0), times=15)
    assert 0.45 < r.c.last_icp_stats["inlier_ratio"] < 0.65
    assert r.c.scan_match_count >= 10 and abs(r.c.current_x - 0.02) < 0.03


@pytest.mark.parametrize("nowhere", [(math.nan, 0.0, 0.0), (1.0e9, 0.0, 0.0), (0.0, 0.0, math.nan)])
def test_scan_from_an_unknown_place_is_not_matched(robot, nowhere: tuple) -> None:
    """Odometry was not a number when the scan came. The pose of the next odometry is not where it was taken."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.go_back_to(r.c.start_pose)
    r.odom(*nowhere)
    r.scan(0.20, 0.0, 0.0)
    assert r.c._known_scan_pose() is None
    r.c.latest_scan_pose, kept = (0.0, math.nan, 0.0), r.c.latest_scan_pose
    assert r.c._known_scan_pose() is None
    r.c.latest_scan_pose = kept
    r.odom(0.0, 0.0, 0.0)
    r.c.perform_scan_matching_correction()
    assert r.c.scan_match_count == 0 and r.off(0.0, 0.0) == 0.0


def test_scan_without_odometry_does_not_keep_the_pose_of_the_one_before(robot) -> None:
    """The link is restored while odometry is not a number, a scan comes, then odometry returns 1 m further on."""
    r = robot(ROOM)
    r.odom(0.0, 0.0, 0.0)
    r.scan(0.0, 0.0, 0.0)
    r.odom(math.nan, 0.0, 0.0)
    r.c.state = SystemState.MISSION_COMPLETE
    r.restore_link()
    r.scan(1.0, 0.0, 0.0)
    r.odom(1.0, 0.0, 0.0)
    assert r.c.start_pose.x == 1.0 and r.c.start_pose.scan_pose is None
    r.scan(1.0, 0.0, 0.0)
    assert r.c.start_pose.scan_pose == (1.0, 0.0, 0.0)


def test_continuous_correction_does_not_follow_a_moving_object(robot) -> None:
    """All it sees belongs to a confirmed moving object: nothing is left to correct with."""
    def plate(distance: float) -> np.ndarray:
        ranges = np.zeros(360)
        beams = np.arange(-30, 31)
        ranges[beams] = distance / np.cos(np.radians(beams))
        return ranges

    r = robot([])
    r.c.enable_return_keyframe_scan_matching = True
    r.odom(0.0, 0.0, 0.0)
    r.go_back_to(None)
    r.feed(plate(0.73))
    r.c.latest_dynamic_tracks = [SimpleNamespace(is_confirmed=True, x=0.62 + LIDAR_X, y=0.0, radius=0.4)]
    for _ in range(3):
        r.odom(0.0, 0.0, 0.0)
        r.feed(plate(0.62))
    assert r.off(0.0, 0.0) < 0.001
