"""A turning robot smears the 0.2 s sweep of the LDS-01 over its own motion; what is made of the scan must not.

The points for the matcher (#140), the grid map and the dynamic tracker (#141), with the LiDAR where it really sits.

The scans here are built the way the LDS-01 driver sends them: a whole turn is read and then stamped, and ranges is
filled from its last element to its first, so beam k was taken k * time_increment before the stamp.
"""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace
from typing import Callable, Iterator

import numpy as np
import pytest
import rclpy
import yaml
from rclpy.time import Time

from disaster_recovery.local_grid_planner import RollingLocalGrid
from disaster_recovery.recovery_controller import RecoveryController, SystemState
from disaster_recovery.recovery_types import Waypoint

LIDAR_X = -0.032                # base_scan behind base_link on the TurtleBot3 Burger, m
REAL_MOUNT = (0.025, -0.006, math.radians(2.6))     # x, y (m) and yaw of the LiDAR on our robot
REAL_OPTIONS = ("pre_disconnect_scan_offset_x_m:=0.025", "lidar_offset_y_m:=-0.006", "lidar_yaw_deg:=2.6")
BEAM_S = 0.2013 / 360           # time_increment of the real scans, s
WALLS = np.array([
    (-1.6, -1.4, 2.4, -1.4), (2.4, -1.4, 2.4, 1.9), (2.4, 1.9, -1.6, 1.9), (-1.6, 1.9, -1.6, -1.4),
    (0.9, 1.9, 0.9, 1.2), (0.9, 1.2, 1.5, 1.2), (1.5, 1.2, 1.5, 1.9),
])


def _stamp(t: float) -> SimpleNamespace:
    ns = int(round(t * 1e9))
    return SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)


def _ranges(x: np.ndarray, y: np.ndarray, th: np.ndarray, mount: tuple) -> np.ndarray:
    """Beam k (k deg to the left of its zero) of a LiDAR on a robot that stands at (x[k], y[k], th[k]) just then."""
    mx, my, yaw = mount
    sx, sy = x + mx * np.cos(th) - my * np.sin(th), y + mx * np.sin(th) + my * np.cos(th)
    a = th + yaw + np.radians(np.arange(360.0))
    dx, dy = np.cos(a), np.sin(a)
    best: np.ndarray = np.full(360, np.inf)
    for x1, y1, x2, y2 in WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x1 - sx) * ey - (y1 - sy) * ex) / den
            u = ((x1 - sx) * dy - (y1 - sy) * dx) / den
        best = np.where((np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1) & (t < best), t, best)
    return np.where(best > 3.5, np.inf, best)


class _Turning:
    """A controller on a robot that moves at constant v (m/s) and w (rad/s), with exact odometry at 20 Hz."""

    def __init__(self, v: float, w: float, options: tuple = (), mount: tuple = (LIDAR_X, 0.0, 0.0)) -> None:
        args = [a for o in ("use_aruco_docking:=false", *options) for a in ("-p", o)]
        rclpy.init(args=["--ros-args", *args])
        self.c = RecoveryController()
        self.v, self.w, self.t0 = v, w, 100.0
        self.mount = mount

    def pose(self, t):
        """True pose at time t; at rest until t0."""
        th = self.w * np.maximum(0.0, np.asarray(t, dtype=float) - self.t0)
        if self.w == 0.0:
            return self.v * np.maximum(0.0, t - self.t0), np.zeros_like(th), th
        return self.v / self.w * np.sin(th), self.v / self.w * (1.0 - np.cos(th)), th

    def odom(self, t: float) -> None:
        x, y, th = (float(q) for q in self.pose(t))
        self.c.cb_odometry(SimpleNamespace(
            header=SimpleNamespace(stamp=_stamp(t)),
            pose=SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(th / 2), w=math.cos(th / 2)),
            )),
            twist=SimpleNamespace(twist=SimpleNamespace(
                linear=SimpleNamespace(x=self.v, y=0.0), angular=SimpleNamespace(z=self.w),
            )),
        ))

    def scan(self, t: float, beam_s: float = BEAM_S) -> None:
        x, y, th = self.pose(t - np.arange(360) * beam_s)
        self.c.cb_scan(SimpleNamespace(
            header=SimpleNamespace(stamp=_stamp(t)), ranges=_ranges(x, y, th, self.mount).tolist(),
            angle_min=0.0, angle_max=math.radians(359.0), angle_increment=math.radians(1.0),
            time_increment=beam_s, scan_time=360 * beam_s, range_min=0.12, range_max=3.5,
        ))

    def run(self, seconds: float, beam_s: float = BEAM_S, then: Callable[[float], None] = lambda t: None) -> None:
        """Odometry every 50 ms; every 0.2 s a scan that arrives 30 ms after the last odometry."""
        for k in range(int(round((seconds + 1.0) / 0.05))):
            t = self.t0 - 1.0 + 0.05 * k
            self.odom(t)
            if k % 4 == 3:
                self.scan(t + 0.03, beam_s)
                then(t + 0.03)

    def error(self) -> tuple:
        """Distance (m) and heading (deg) between the believed pose and the odometry, which is the true pose."""
        c = self.c
        return math.hypot(c.current_x - c.raw_odom_x, c.current_y - c.raw_odom_y), abs(math.degrees(c.corr_th))


@pytest.fixture
def turning() -> Iterator[Callable[..., _Turning]]:
    made: list[_Turning] = []

    def make(*args, **kwargs) -> _Turning:
        made.append(_Turning(*args, **kwargs))
        return made[-1]

    yield make
    for r in made:
        r.c.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("v, w", [(0.0, 0.55), (0.0, -0.55), (0.15, 0.4)])
def test_turning_does_not_turn_the_believed_heading(turning, v: float, w: float) -> None:
    """Without the repair a right pose is turned by about 3 deg at 0.55 rad/s, enough for 0.2 m after 4 m."""
    r = turning(v, w)
    worst = [0.0, 0.0]

    def correct(t: float) -> None:
        if t < r.t0:
            return
        r.c.state = SystemState.BACKTRACKING_HYBRID
        r.c.active_target_wp = r.c.start_pose
        r.c.perform_scan_matching_correction()
        worst[:] = np.maximum(worst, r.error())

    r.run(3.0, then=correct)
    assert r.c.scan_match_count >= 10
    assert worst[1] < 0.4
    assert worst[0] < 0.01


def _off_the_walls(p: np.ndarray, x: float, y: float, th: float) -> float:
    """Largest distance (m) from a wall, of points given in base_link of a robot at (x, y, th)."""
    wx, wy = x + math.cos(th) * p[:, 0] - math.sin(th) * p[:, 1], y + math.sin(th) * p[:, 0] + math.cos(th) * p[:, 1]
    x1, y1, x2, y2 = WALLS.T
    ex, ey = x2 - x1, y2 - y1
    u = np.clip(((wx[:, None] - x1) * ex + (wy[:, None] - y1) * ey) / (ex**2 + ey**2), 0.0, 1.0)
    return float(np.hypot(wx[:, None] - x1 - u * ex, wy[:, None] - y1 - u * ey).min(axis=1).max())


@pytest.mark.parametrize("options, mount", [((), (LIDAR_X, 0.0, 0.0)), (REAL_OPTIONS, REAL_MOUNT)])
def test_points_lie_where_they_were_seen(turning, options: tuple, mount: tuple) -> None:
    """Moved into base_link at the last odometry, the points of a smeared scan are those of a scan taken all at once."""
    r = turning(0.15, 0.5, options, mount)
    r.run(1.0)
    x, y, th = (float(q) for q in r.pose(r.t0 + 0.95))
    assert (r.c.raw_odom_x, r.c.raw_odom_y, r.c.raw_odom_theta) == pytest.approx((x, y, th))
    assert len(r.c._latest_match_pts) > 300 and _off_the_walls(r.c._latest_match_pts, x, y, th) < 0.002


@pytest.mark.parametrize("beam_s", [BEAM_S, 0.0])
def test_map_gets_the_points_where_they_are_when_it_is_drawn(turning, beam_s: float) -> None:
    """0.12 s after the scan the robot has turned on by 3.4 deg. The points and the free beams go with it."""
    r = turning(0.15, 0.5, REAL_OPTIONS, REAL_MOUNT)
    r.run(1.0, beam_s=beam_s)
    t_scan, now = r.t0 + 0.98, r.t0 + 1.10
    r.odom(now)
    x, y, th = (float(q) for q in r.pose(now))
    pts, angles, lidar = r.c._map_scan()
    # a simulated scan belongs to the last odometry before it, 0.03 s old: 0.9 deg at the most
    assert len(pts) > 150 and _off_the_walls(pts, x, y, th) < (0.002 if beam_s else 0.06)
    true = r.pose(t_scan - np.arange(360) * beam_s)[2] + REAL_MOUNT[2] + np.radians(np.arange(360.0))
    off = np.angle(np.exp(1j * (np.asarray(angles) + th - true)))
    assert np.abs(off).max() < (0.001 if beam_s else 0.016)
    sx, sy = r.pose(t_scan - 0.1)[:2] if beam_s else r.pose(t_scan)[:2]      # the LiDAR in the middle of its turn
    assert math.hypot(x + math.cos(th) * lidar[0] - math.sin(th) * lidar[1] - sx, y + math.sin(th) * lidar[0]
                      + math.cos(th) * lidar[1] - sy) == pytest.approx(math.hypot(*REAL_MOUNT[:2]), abs=0.01)


def test_planner_is_given_that_scan(turning) -> None:
    """The map is drawn from observe() while driving out and from step() on the way back."""
    r = turning(0.0, 0.5, REAL_OPTIONS + ("recovery_strategy:=proposed",), REAL_MOUNT)
    r.run(1.0)
    r.odom(r.t0 + 1.10)
    pts, angles, lidar = r.c._map_scan()
    seen: dict = {}

    class Stop(Exception):
        pass

    def step(**kwargs):
        seen.update(kwargs)
        raise Stop

    r.c.local_planner = SimpleNamespace(
        observe=lambda x, y, th, p, at: seen.update(observed=(p, at)), step=step, reset=lambda: None,
        grid=SimpleNamespace(initialized=False),
    )
    r.c.state = SystemState.NORMAL_TELEOP
    r.c._tick_teleop_watchdog(r.c.get_clock().now(), 0.1)
    assert seen["observed"][0] == pytest.approx(pts) and seen["observed"][1] == pytest.approx(lidar)
    r.c.state = SystemState.BACKTRACKING_HYBRID
    r.c.enable_scan_matching = False
    with pytest.raises(Stop):
        r.c._tick_proposed_recovery(Time(seconds=r.t0 + 1.10))
    for given, made in zip(seen["map_scan"], (pts, angles, lidar)):
        assert given == pytest.approx(made)
    assert seen["scan_pts"] is r.c.latest_scan_pts      # the clearances keep the points their limits were set for


def test_free_beams_are_carved_in_their_own_direction() -> None:
    """A wall seen before is erased where a beam meets nothing: along that beam, not where an unturned one looks."""
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, phase2b_mode=True)
    ranges = np.full(360, 1.0)
    ranges[88:93] = np.inf      # free to the left of the LiDAR, which is turned by 0.2 rad
    angles = np.radians(np.arange(360.0)) + 0.2
    grid.update_scan(0.0, 0.0, 0.0, None)
    grid.occ[:] = 1.0
    grid.update_scan(0.0, 0.0, 0.0, None, raw_ranges=ranges.tolist(), ray_angles=angles)
    at = [grid.occ[grid.world_to_grid(2.0 * math.cos(a), 2.0 * math.sin(a))] for a in (math.pi / 2 + 0.2, math.pi / 2)]
    assert at[0] < 0.5 < at[1]


def test_free_beams_start_at_the_lidar() -> None:
    """The LiDAR 0.3 m to the left of the middle: what lies in front of it is erased, not in front of the robot."""
    grid = RollingLocalGrid(size_m=6.0, resolution_m=0.04, phase2b_mode=True)
    ranges = np.full(360, 1.0)
    ranges[358:], ranges[:3] = np.inf, np.inf
    grid.update_scan(0.0, 0.0, 0.0, None)
    grid.occ[:] = 1.0
    grid.update_scan(0.0, 0.0, 0.0, None, ranges.tolist(), np.radians(np.arange(360.0)), (0.0, 0.3))
    assert grid.occ[grid.world_to_grid(1.5, 0.3)] < 0.5 < grid.occ[grid.world_to_grid(1.5, 0.0)]


def _command(r: _Turning, now: float) -> tuple:
    """The speed command of one tick of the return, with the planner alone."""
    sent: list = []

    def publish(cmd) -> bool:
        sent.append((cmd.linear.x, cmd.angular.z))
        return True

    setattr(r.c, "publish_cmd_vel_safe", publish)
    setattr(r.c, "stop_robot", lambda: sent.append((0.0, 0.0)))
    r.c.state = SystemState.BACKTRACKING_HYBRID
    r.c.enable_scan_matching = False
    r.c._tick_proposed_recovery(Time(seconds=now))
    return sent[-1]


def _beams(r: _Turning, t: float, ranges: np.ndarray) -> None:
    r.c.cb_scan(SimpleNamespace(
        header=SimpleNamespace(stamp=_stamp(t)), ranges=ranges.tolist(), angle_min=0.0, angle_max=math.radians(359.0),
        angle_increment=math.radians(1.0), time_increment=BEAM_S, scan_time=0.2, range_min=0.12, range_max=3.5,
    ))


def _coming_home(turning, v: float) -> _Turning:
    """0.0 to 1 s of driving with v, home 2 m ahead."""
    r = turning(v, 0.0, ("recovery_strategy:=proposed",))
    for k in range(-20, 21):
        r.odom(r.t0 + 0.05 * k)
    home = Waypoint(2.0, 0.0, 0.0)
    r.c.start_pose, r.c.active_target_wp = home, home
    r.c.waypoint_stack.clear()
    r.c.waypoint_stack.append(home)
    return r


def test_close_obstacle_stays_when_the_robot_gets_closer(turning) -> None:
    """0.12 m in front of the LiDAR, which sits behind the axle, and 2 cm further on: 7 cm from the robot's middle."""
    r = _coming_home(turning, 0.2)
    ranges = np.full(360, 2.0)
    ranges[np.arange(-20, 21)] = 0.12 / np.cos(np.radians(np.arange(-20, 21)))
    _beams(r, r.t0 + 1.0, ranges)
    r.odom(r.t0 + 1.1)
    v, _ = _command(r, r.t0 + 1.1)
    assert v <= 0.0 and r.c.local_planner is not None
    grid = r.c.local_planner.grid
    assert grid.occ[grid.world_to_grid(r.c.current_x - 0.02 + 0.12 + LIDAR_X, 0.0)] >= 0.9


@pytest.mark.parametrize("beams", [np.arange(0, 38), np.arange(-9, 10), np.arange(-5, 0, 2)])
def test_a_few_returns_right_in_front_stop_the_robot(turning, beams: np.ndarray) -> None:
    """In a hall only the chair leg in front comes back. Fewer than 20 points are no scan to match, but no free way."""
    r = _coming_home(turning, 0.0)
    ranges = np.zeros(360)
    ranges[beams] = 0.12
    _beams(r, r.t0 + 1.0, ranges)
    assert r.c.latest_scan_pts is None
    assert np.asarray(r.c._latest_map_pts).shape == (len(beams), 2)
    assert _command(r, r.t0 + 1.0)[0] <= 0.0


def test_drives_on_where_nothing_comes_back(turning) -> None:
    r = _coming_home(turning, 0.0)
    _beams(r, r.t0 + 1.0, np.zeros(360))
    assert _command(r, r.t0 + 1.0)[0] > 0.05


def test_turning_in_a_still_room_makes_no_moving_obstacles(turning) -> None:
    """The tracker sees the corners and the box of the room slide when it is given the smeared scan."""
    r = turning(0.0, 0.6, REAL_OPTIONS + ("enable_dynamic_tracker:=true",), REAL_MOUNT)
    placed = []
    update = r.c.dynamic_tracker._update_background_grids

    def spy(rx, ry, rth, ranges, cos_lut, sin_lut, r_valid, wx, wy, *args, **kwargs):
        placed.append(_off_the_walls(np.column_stack((wx, wy)), 0.0, 0.0, 0.0))
        return update(rx, ry, rth, ranges, cos_lut, sin_lut, r_valid, wx, wy, *args, **kwargs)

    r.c.dynamic_tracker._update_background_grids = spy
    r.run(3.0, then=lambda t: r.c._update_dynamic_tracker(t))
    assert len(placed) >= 15 and max(placed) < 0.003
    assert not [t for t in r.c.latest_dynamic_tracks if t.is_confirmed]


def test_real_robot_profile_has_the_measured_mount() -> None:
    path = Path(__file__).resolve().parents[1] / "config" / "recovery_params_real.yaml"
    real = yaml.safe_load(path.read_text())["recovery_controller"]["ros__parameters"]
    assert real["pre_disconnect_scan_offset_x_m"] == REAL_MOUNT[0]
    assert real["lidar_offset_y_m"] == REAL_MOUNT[1]
    assert math.radians(real["lidar_yaw_deg"]) == pytest.approx(REAL_MOUNT[2])


def _as_seen(r: _Turning) -> np.ndarray:
    """Points of the latest scan as if all beams had been taken at once."""
    ranges = np.asarray(r.c.latest_raw_ranges, dtype=np.float32)
    ok = np.isfinite(ranges)
    a = np.radians(np.arange(360.0))[ok]
    return np.column_stack((ranges[ok] * np.cos(a) + LIDAR_X, ranges[ok] * np.sin(a)))


def test_simulated_scan_is_left_alone(turning) -> None:
    """Gazebo takes all beams at once and says so with time_increment 0."""
    r = turning(0.15, 0.5)
    r.run(1.0, beam_s=0.0)
    assert r.c._latest_match_pts == pytest.approx(_as_seen(r), abs=1e-6)


def test_switched_off_for_another_lidar(turning) -> None:
    r = turning(0.15, 0.5, options=("enable_lds01_scan_deskew:=false",))
    r.run(1.0)
    assert r.c._latest_match_pts == pytest.approx(_as_seen(r), abs=1e-6)


def test_scan_is_left_alone_when_odometry_does_not_cover_it(turning) -> None:
    """After a gap in the odometry nobody knows how the robot moved during the sweep: no guess across the gap."""
    r = turning(0.0, 0.5)
    r.run(0.5)
    r.odom(r.t0 + 2.0)
    r.scan(r.t0 + 2.03)
    assert r.c._latest_match_pts == pytest.approx(_as_seen(r), abs=1e-6)
    for k in range(1, 6):
        r.odom(r.t0 + 2.0 + 0.05 * k)
    r.scan(r.t0 + 2.28)
    assert np.abs(r.c._latest_match_pts - _as_seen(r)).max() > 0.02


@pytest.mark.parametrize("event", ["clock 0.15 s back", "same stamp again", "episode reset", "one message far away"])
def test_a_jump_of_the_odometry_is_no_motion(turning, event: str) -> None:
    """The robot stands still and its odometry starts anew elsewhere. No beam was taken on the way there."""
    r = turning(0.0, 0.0)
    r.run(0.5)
    last = max(q[0] for q in r.c._odom_history)
    at = {"clock 0.15 s back": last - 0.15, "same stamp again": last}.get(event, last + 0.05)
    if event == "episode reset":
        r.c.cb_reset_episode(SimpleNamespace(data=True))
    away = 0.04 if event == "episode reset" else 1.0        # so small a step could be a motion: only the reset tells
    r.pose = lambda t: (away, 0.0, 0.0)
    r.odom(at)
    if event == "one message far away":
        r.pose = lambda t: (0.0, 0.0, 0.0)
        at += 0.05
        r.odom(at)
    x = r.c._beam_rays(np.radians(np.arange(360.0)), at + 0.02, BEAM_S)[1]
    assert np.max(np.abs(np.asarray(x) - LIDAR_X)) < 0.001


def test_odometry_message_that_comes_twice(turning) -> None:
    r = turning(0.0, 0.3)
    r.run(0.5)
    r.odom(r.t0 + 0.45)
    rays = r.c._beam_rays(np.radians(np.arange(360.0)), r.t0 + 0.48, BEAM_S)
    assert all(np.isfinite(np.asarray(q)).all() for q in rays) and np.ptp(rays[1]) + np.ptp(rays[2]) > 0.0005


def test_two_odometry_messages_at_nearly_the_same_time(turning) -> None:
    """1 mm in 10 us is noise, not 100 m/s to go on with."""
    r = turning(0.0, 0.0)
    r.run(0.5)
    last = max(q[0] for q in r.c._odom_history)
    r.c._odom_history.append((last + 1e-5, 0.001, 0.0, 0.0))
    x = r.c._beam_rays(np.radians(np.arange(360.0)), last + 0.03, BEAM_S)[1]
    assert np.max(np.abs(np.asarray(x) - LIDAR_X)) < 0.002


def test_restarted_clock_starts_a_new_history(turning) -> None:
    """Odometry whose stamps jump back (a restarted simulation or robot) does not mix with the poses from before."""
    r = turning(0.0, 0.5)
    r.run(1.0)
    assert len(r.c._odom_history) > 10
    r.odom(r.t0 - 5.0)
    assert [q[0] for q in r.c._odom_history] == pytest.approx([r.t0 - 5.0])
