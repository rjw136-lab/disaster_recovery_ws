"""The recovery controller with the route localizer (Phase 5): what the two audits of 26 December 2026 found in it."""

import collections
import math
import os
import sys
from types import SimpleNamespace as N
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest

from disaster_recovery.cbf_safety_shield import DiscreteSoftCBFShield
from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
from disaster_recovery.recovery_controller import RecoveryController, SystemState, Waypoint
from disaster_recovery.robust_cbf_output import RobustCbfOutput
from disaster_recovery.route_localizer import compose

sys.path.insert(0, os.path.dirname(__file__))
from test_route_localizer import WORLD, Drive, box, look  # noqa: E402


class Time:
    def __init__(self, t):
        self.nanoseconds = round(1e9 * t)

    def __sub__(self, other):
        return Time(1e-9 * (self.nanoseconds - other.nanoseconds))


def controller(d, state=SystemState.BACKTRACKING_HYBRID):
    """The controller of a robot that drove like d, without a ROS node around it."""
    c: Any = RecoveryController.__new__(RecoveryController)
    c.get_parameter = lambda name: Mock(value=False)
    c.get_clock, c.get_logger = Mock(), Mock()
    c.get_clock().now.return_value = Time(d.t)
    c._init_runtime_state()
    c.state, c.odom_initialized, c.heartbeat_received_once = state, True, True
    c._route_localizer = d.loc
    c.start_pose = Waypoint(0.0, 0.0, 0.0)
    c.latest_scan_stamp_sec, c.latest_scan_pose, c.latest_raw_ranges = d.t, None, []
    c.wp_reach_radius, c.docking_dist_th, c.local_grid_res_m = 0.10, 0.50, 0.05
    c.log_dist_th, c.log_angle_th, c.gas_threshold = 0.30, 0.436, 1.0
    c.lidar_min_dist, c.lidar_fov, c.lidar_danger_dist, c.td3_clearance_dist = 0.12, 0.35, 0.25, 0.25
    c.enable_lidar_despike = c.enable_lidar_slip_residual = c.enable_scan_matching = c.use_aruco_docking = False
    c.enable_lds01_scan_deskew, c.smoke_lidar_noise_prob, c._scan_tick_seq = True, 0.0, 0
    c.clear_stack_on_link_restore = c.reset_corr_on_episode = False
    c.dynamic_tracker = c.context_rl_policy = c.cbf_shield = c.local_planner = c.crossing_scheduler = None
    c.semantic_cache = {}
    c.stop_robot = Mock()
    x, y, th = d.loc.pose
    c.corr_th = math.remainder(th - d.raw[2], 2 * math.pi)
    k, s = math.cos(c.corr_th), math.sin(c.corr_th)
    c.corr_x, c.corr_y = x - (d.raw[0] * k - d.raw[1] * s), y - (d.raw[0] * s + d.raw[1] * k)
    odometry(c, d.t, d.raw)
    return c


def stamp(t):
    return N(stamp=N(sec=int(t), nanosec=round((t - int(t)) * 1e9)))


def odometry(c, t, pose):
    c.get_clock().now.return_value = Time(t)
    turn = N(x=0.0, y=0.0, z=math.sin(pose[2] / 2), w=math.cos(pose[2] / 2))
    c.cb_odometry(N(header=stamp(t), pose=N(pose=N(position=N(x=pose[0], y=pose[1]), orientation=turn)),
                    twist=N(twist=N(linear=N(x=0.0), angular=N(z=0.0)))))


def off(c, d):
    return (math.hypot(c.current_x - d.true[0], c.current_y - d.true[1]),
            abs(math.remainder(c.current_theta - d.true[2], 2 * math.pi)))


def partly_back(way):
    d = Drive(WORLD)
    d.go(5.0, True)
    d.turn(math.pi, False)
    d.go(way, False)
    return d


def test_an_odometry_node_that_starts_again_leaves_the_robot_where_it_is():
    d = partly_back(2.0)
    c = controller(d)
    t = d.t + 0.9
    odometry(c, t, (0.0, 0.0, 0.0))
    assert off(c, d) == pytest.approx((0.0, 0.0), abs=0.03)
    for _ in range(10):
        t += 0.2
        odometry(c, t, (0.0, 0.0, 0.0))
        c._localize_on_route(look(d.true, WORLD, d.rng), t)
    assert off(c, d) == pytest.approx((0.0, 0.0), abs=0.02)
    assert not d.loc.lost


def test_an_encoder_that_jumps_is_not_seen_by_the_controller():
    d = partly_back(2.0)
    c = controller(d)
    odometry(c, d.t + 0.1, compose(d.raw, (15.0, 0.0, 0.0)))
    assert off(c, d) == pytest.approx((0.0, 0.0), abs=0.03)


@pytest.mark.parametrize('jump', [False, True])
def test_no_departure_on_unexplained_travel_or_a_jump_until_scans_fit(monkeypatch, jump):
    d = Drive(WORLD)
    d.go(1.0, True)
    c = controller(d, SystemState.EMERGENCY_STOP)
    c.waypoint_stack.append(c.start_pose)
    c.heading_tol, c.enable_hybrid = 0.1, True
    status: list = []
    sent: list = []
    monkeypatch.setattr('disaster_recovery.recovery_controller.String', N)
    monkeypatch.setattr('disaster_recovery.recovery_controller.rclpy', None)
    c.pub_system_status, c.pub_cmd_vel = N(publish=status.append), N(publish=sent.append)
    c.cbf_output = RobustCbfOutput()
    c.cbf_output._accepted = (20, 0)  # already accepted 0.2 m/s for the upcoming tick
    del c.stop_robot  # use the real zero command
    if jump:
        d.raw = (20.0, 0.0, 0.0)
        odometry(c, d.t + 0.1, d.raw)
    for k in range(4 if jump else 135):
        d.tick(0.0, 0.0, jump, wheel_way=0.0 if jump else (-1)**k * 0.04, tilt=0.4)
    assert d.loc.lost
    c.control_loop()
    assert c.state == SystemState.EMERGENCY_STOP
    assert 'LOST_HOLD' in status[-1].data
    assert [(m.linear.x, m.angular.z) for m in sent] == [(0.0, 0.0)]
    d.tick(0.0, 0.0, False)
    c.control_loop()
    assert c.state == SystemState.BACKTRACKING_ROTATE
    assert 'LOST_HOLD' not in status[-1].data


def test_the_start_stays_the_start_when_the_link_comes_back_just_before_it():
    d = partly_back(4.65)
    c = controller(d)
    c.waypoint_stack.append(c.start_pose)
    c._tick_link_restoration(Time(d.t), 0.1)
    c._tick_link_restoration(Time(d.t + 1.3), 0.1)
    assert c.state == SystemState.NORMAL_TELEOP
    odometry(c, d.t + 0.1, d.raw)
    assert (c.start_pose.x, c.start_pose.y) == (0.0, 0.0)
    assert len(d.loc.anchors) > 20


def test_a_new_mission_after_the_last_one_has_a_new_route():
    d = partly_back(4.9)
    c = controller(d, SystemState.MISSION_COMPLETE)
    c._tick_link_restoration(Time(d.t), 0.1)
    c._tick_link_restoration(Time(d.t + 1.3), 0.1)
    assert d.loc.anchors == []


def scan(t, ranges):
    return N(header=stamp(t), angle_min=0.0, angle_max=6.28, angle_increment=6.28 / 359, time_increment=0.0,
             scan_time=0.2, range_min=0.12, range_max=3.5, ranges=ranges)


def test_a_scan_without_returns_reaches_the_localizer():
    d = partly_back(2.0)
    c = controller(d)
    for k in range(1, 4):
        odometry(c, d.t + 0.2 * k, d.raw)
        c.cb_scan(scan(d.t + 0.2 * k, [0.0] * 360))
    assert d.loc.lost


def test_a_return_closer_than_the_lidar_can_measure_is_no_landmark():
    d = partly_back(2.0)
    c = controller(d)
    c._localize_on_route = Mock()
    odometry(c, d.t + 0.2, d.raw)
    c.cb_scan(scan(d.t + 0.2, [0.05] * 60 + [1.0] * 300))
    pts = c._localize_on_route.call_args[0][0]
    assert len(pts) == 300


def test_map_and_blind_spots_follow_when_the_robot_turns_out_to_be_elsewhere():
    d = partly_back(2.0)
    d.true = compose(d.true, (0.0, 0.20, 0.0))  # pushed aside, and the wheels did not turn
    c = controller(d)
    c.local_planner, c.cbf_shield = ProposedRecoveryPlanner(), DiscreteSoftCBFShield()
    grid, shield = c.local_planner.grid, c.cbf_shield
    grid.initialized = True
    grid.occ[40, 40] = 1.0
    shield._near_ray_arm_x, shield._near_ray_arm_y = np.array([c.current_x]), np.array([c.current_y])
    shield._near_ray_arm_th = np.array([c.current_theta])
    odometry(c, d.t + 0.2, d.raw)
    was = c.current_y
    c._localize_on_route(look(d.true, WORLD, d.rng), d.t + 0.2)
    assert c.current_y - was == pytest.approx(-0.20, abs=0.03)  # it looks back along the corridor
    cell = np.argwhere(grid.occ > 0.5)[0]
    assert cell[1] - 40 == pytest.approx(-0.20 / grid.res, abs=1)
    assert shield._near_ray_arm_y[0] == pytest.approx(c.current_y, abs=1e-9)


def test_a_small_correction_moves_what_is_kept_as_seen_from_the_robot_and_not_the_map():
    """An obstacle in a blind spot is remembered where the robot saw it: one centimetre of correction that the shield
    does not hear of is one centimetre that the obstacle seems to have moved."""
    d = partly_back(2.0)
    c = controller(d)
    c.local_planner, c.cbf_shield = Mock(), Mock()
    c.corr_y += 0.01
    odometry(c, d.t + 0.2, d.raw)
    was = c.current_y
    c._localize_on_route(look(d.true, WORLD, d.rng), d.t + 0.2)
    assert c.current_y - was == pytest.approx(-0.01, abs=0.004)
    c.local_planner.sync_icp_correction.assert_not_called()
    c.cbf_shield.sync_icp_correction.assert_called_once()


def test_the_shield_moves_both_kinds_of_memory_of_its_blind_spot():
    """Places in the room where the beams are known one by one, else the pose at which a beam fell silent."""
    old, new = (0.2, -0.1, 0.05), (0.5, 0.3, -0.35)
    turn = new[2] - old[2]
    c, s = math.cos(turn), math.sin(turn)

    def moved(x, y):
        return (new[0] + c * (x - old[0]) - s * (y - old[1]), new[1] + s * (x - old[0]) + c * (y - old[1]))

    for beams in (False, True):  # without them the places must move all the same
        shield = DiscreteSoftCBFShield()
        shield._near_places = np.array([[1.0, 0.4, 0.0, 0.8, 0.3, 0.1, 0.0]])
        shield._near_pose = (0.8, 0.3, 0.1)
        if beams:
            shield._near_ray_arm_x, shield._near_ray_arm_y = np.array([0.8]), np.array([0.3])
            shield._near_ray_arm_th = np.array([0.1])
        shield.sync_icp_correction(old, new)
        assert shield._near_places[0, [0, 1]] == pytest.approx(moved(1.0, 0.4))
        assert shield._near_places[0, [3, 4, 5]] == pytest.approx((*moved(0.8, 0.3), 0.1 + turn))
        assert shield._near_pose == pytest.approx((*moved(0.8, 0.3), 0.1 + turn))
        if beams:
            arm = [np.asarray(a)[0] for a in (shield._near_ray_arm_x, shield._near_ray_arm_y, shield._near_ray_arm_th)]
            assert arm == pytest.approx((*moved(0.8, 0.3), 0.1 + turn))


def test_what_moves_is_no_landmark_on_the_way_out_either():
    """Somebody stood in a bare corridor when the robot came by, and now walks away from it."""
    walls = [(-30.0, -0.8, 30.0, -0.8), (-30.0, 0.8, 30.0, 0.8)]
    d = Drive(walls + box(1.0, -0.2, 1.2, 0.2))
    d.go(0.5, True)
    c = controller(d, SystemState.NORMAL_TELEOP)
    t = d.t
    for k in range(40):
        x, t = 1.0 + 0.015 * (k + 1), t + 0.2
        odometry(c, t, d.raw)
        c.latest_dynamic_tracks = [N(is_confirmed=True, x=x + 0.1, y=0.0, radius=0.2)]
        c._localize_on_route(look(d.true, walls + box(x, -0.2, x + 0.2, 0.2), d.rng), t)
    assert off(c, d)[0] < 0.02


def test_breadcrumbs_of_spinning_wheels_go_with_the_anchors():
    c = controller(partly_back(1.0), SystemState.NORMAL_TELEOP)
    crumbs = [c.start_pose, Waypoint(1.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.1)]
    for anchors_left, kept in ((8, 3), (12, 5)):  # found again where it was, or driven on along them
        c.waypoint_stack = collections.deque(crumbs)
        loc = c._route_localizer = N(doubtful=8, anchors=[None] * 9)
        c._forget_doubtful_waypoints(None)
        c.waypoint_stack.extend([Waypoint(3.0, 0.0, 0.0), Waypoint(4.0, 0.0, 0.0)])
        loc.doubtful, loc.anchors = None, [None] * anchors_left
        c._forget_doubtful_waypoints(8)
        assert len(c.waypoint_stack) == kept
        if kept == 3:
            assert (c.last_logged_x, c.last_logged_theta) == (2.0, 0.1)


def arrival(steps, sure=True):
    c = controller(partly_back(4.9))
    c._route_localizer = N(sure_of_home=sure)
    c._home_best, c._home_back, c._home_still = math.inf, 0, 0
    return next((k for k, dist in enumerate(steps) if c._home_reached(dist)), None)


def test_arrival():
    assert arrival([0.09, 0.07, 0.05, 0.03, 0.02]) == 4  # as near as it gets
    assert arrival([0.09, 0.05, 0.066, 0.05, 0.03]) is None  # one tick of jitter is no going away
    assert arrival([0.09, 0.05, 0.066, 0.07]) == 3
    assert arrival([0.055] * 30) == 15  # held 5 cm before the start it is there
    assert arrival([0.09, 0.07, 0.05, 0.03, 0.02] * 9, sure=False) is None


def test_far_from_the_start_a_wide_arrival_radius_does_not_help():
    c = controller(partly_back(4.9))
    c._route_localizer, c.wp_reach_radius = N(sure_of_home=True), 0.25
    c._home_best, c._home_back, c._home_still = math.inf, 0, 0
    assert not any(c._home_reached(dist) for dist in [0.20, 0.22, 0.22, 0.22] + [0.20] * 30)


def test_jump_at_the_start_cannot_complete_the_mission():
    d = Drive(WORLD)
    d.go(1.0, True)
    d.go(-1.0, False)
    c = controller(d)
    odometry(c, d.t + 0.1, (15.0, 0.0, 0.0))
    assert c._home_unconfirmed()
    assert not c._home_reached(0.01)


def test_one_wall_still_fits_after_a_sideways_lift_at_the_start():
    # Same end wall as C's row of crates. A lift of 3.5 m along it leaves the wall in place,
    # but the other surfaces have disappeared before the ordinary three-miss alarm can trip.
    crates = [e for x, y in ((1., -1.6), (4., 1.2), (7., -1.6), (10., 1.2)) for e in box(x, y, x + .8, y + .5)]
    walls = crates + [(-2., -5., 13., -5.), (13., -5., 13., 5.), (13., 5., -2., 5.)]
    d = Drive([(x - 10.88, y, a - 10.88, b) for x, y, a, b in walls])
    d.go(-1.0, True)
    d.go(1.0, True)
    d.true = (d.true[0], -3.5, 0.0)
    for _ in range(18):
        d.tick(0.0, 0.0, False)
        dist = math.hypot(*d.loc.pose[:2])
        assert d.error > 3.4 and dist < 0.02
        assert not controller(d)._home_reached(dist)


def test_unconfirmed_start_waits_until_a_scan_fits(monkeypatch):
    d = Drive(WORLD)
    d.go(2.0, True)
    d.world = []
    d.go(-2.0, False)
    c = controller(d, SystemState.EMERGENCY_STOP)
    c.waypoint_stack.append(c.start_pose)
    c.heading_tol, c.enable_hybrid = 0.1, True
    status: list = []
    monkeypatch.setattr('disaster_recovery.recovery_controller.String', N)
    c.pub_system_status = N(publish=status.append)
    assert c._home_unconfirmed()
    c.control_loop()
    assert 'HOME_UNCONFIRMED' in status[-1].data
    assert 'HOME_UNCONFIRMED' in c.get_logger().warn.call_args[0][0]
    assert c.state == SystemState.EMERGENCY_STOP
    d.world = WORLD
    d.tick(0.0, 0.0, False)
    c.control_loop()
    assert 'HOME_UNCONFIRMED' not in status[-1].data
    assert not c._home_unconfirmed()


def test_lost_it_looks_first_then_goes_on_and_gone_astray_it_stands_still_and_says_so(monkeypatch):
    monkeypatch.setattr('disaster_recovery.recovery_controller.String', N)
    d = partly_back(2.0)
    c = controller(d)
    c.pub_system_status, c.fault_reason = Mock(), "HEARTBEAT_TIMEOUT"
    c._tick_init = lambda: True  # end the tick after the route check when free to go

    def stands(seconds):
        c.get_clock().now.return_value = Time(d.t + seconds)
        c.stop_robot.reset_mock()
        c.control_loop()
        says = "|ROUTE:LOST" in c.pub_system_status.publish.call_args[0][0].data
        assert c.stop_robot.called == says
        return says

    d.loc.misses = 9
    assert stands(0.0) and stands(9.9)
    assert not stands(10.0)
    d.loc.strayed = 5.0
    assert stands(30.0)
    assert c.fault_reason == "HEARTBEAT_TIMEOUT"
    c.state = SystemState.NORMAL_TELEOP
    assert not stands(31.0)
    c.state = SystemState.BACKTRACKING_HYBRID
    for _ in range(3):
        d.tick(0.0, 0.0, False)
    assert not d.loc.lost
    assert not stands(32.0)
    d.loc.misses = 9
    assert not stands(33.0)


def test_lost_where_there_is_nothing_to_see_it_does_not_wait():
    d = partly_back(2.0)
    c = controller(d)
    for _ in range(4):
        d.world = []
        d.tick(0.0, 0.0, False)
    assert d.loc.lost
    assert not c._route_hold(d.t)


def test_without_the_route_localizer_nothing_is_ever_astray(monkeypatch):
    monkeypatch.setattr('disaster_recovery.recovery_controller.String', N)
    c = controller(partly_back(0.5))
    c.pub_system_status, c._route_localizer = Mock(), None
    assert not c._route_hold(0.0)
    c._publish_status()
    assert "LOST" not in c.pub_system_status.publish.call_args[0][0].data


def test_docking_cannot_bypass_a_jump_before_the_next_scan():
    d = Drive(WORLD)
    c = controller(d, SystemState.ARUCO_DOCKING)
    odometry(c, d.t + 0.1, (15.0, 0.0, 0.0))
    c.cb_dock_complete(N(data=True))
    assert c.state != SystemState.MISSION_COMPLETE
    assert c._route_hold(d.t + 0.1) == 'HOME_UNCONFIRMED'


@pytest.mark.parametrize('strayed', [5.0, 0.0])
def test_the_operator_gets_a_robot_that_stands_lost_after_a_gas_alarm(monkeypatch, strayed):
    """With the gas gone and the link alive it stood at LOST_HOLD for good, and no command of the operator counted."""
    monkeypatch.setattr('disaster_recovery.recovery_controller.String', N)
    d = partly_back(2.0)
    c = controller(d)
    c.pub_system_status, c.fault_reason, c.current_gas_level = Mock(), 'GAS_DANGER_EXCEEDED (Val=1.20 >= 1.0)', 0.0
    c._reset_trial_runtime_state = Mock()
    c._tick_proposed_recovery = c._tick_teleop_watchdog = lambda *a: True
    d.loc.misses, d.loc.strayed = 9, strayed
    for k in range(20):
        c.get_clock().now.return_value = c.last_heartbeat_time = Time(d.t + 0.1 * k)
        c.control_loop()
    assert (c.state == SystemState.NORMAL_TELEOP) == (strayed > 0)     # while it only looks around it goes on by itself


def test_k_three_sparse_scans_not_three_ticks_end_the_initial_search():
    d = Drive(WORLD)
    d.go(1., True)
    c = controller(d)
    d.loc.misses = 9
    assert c._route_hold(d.t) == 'LOST_SEARCH'
    for world in ([], [], WORLD, [], []):
        d.world = world
        d.tick(0., 0., False, tilt=.4 if world else None)
        for dt in (0., .1):
            assert c._route_hold(d.t + dt) == 'LOST_SEARCH'
    d.tick(0., 0., False)
    assert not c._route_hold(d.t)


def test_k_a_docking_timeout_is_not_an_arrival_and_late_success_is_stale():
    d = Drive(WORLD)
    d.go(.36, True)
    c = controller(d, SystemState.ARUCO_DOCKING)
    c.use_aruco_docking, c.aruco_timeout, c.aruco_start_time = True, 12., Time(d.t)
    c.cancel_aruco_docking = Mock()
    c._tick_backtracking_and_docking(Time(d.t + 13.))
    c.cancel_aruco_docking.assert_called_once()
    c.cb_dock_complete(N(data=True))
    assert c.state != SystemState.MISSION_COMPLETE
    assert c._route_hold(d.t + 14.) == 'HOME_UNCONFIRMED'


def test_k_docking_cannot_bypass_unresolved_marks():
    d = Drive(WORLD)
    c = controller(d, SystemState.ARUCO_DOCKING)
    d.loc.adrift = 8
    c.cb_dock_complete(N(data=True))
    assert c.state != SystemState.MISSION_COMPLETE
    assert c._route_hold(d.t) == 'HOME_UNCONFIRMED'


def test_k_an_empty_stack_far_from_home_cannot_end_the_return():
    d = Drive(WORLD)
    d.go(2., True)
    c = controller(d, SystemState.EMERGENCY_STOP)
    c.heading_tol, c.enable_hybrid = .1, True
    assert not c.waypoint_stack
    c._tick_emergency_stop()
    assert c.state in (SystemState.BACKTRACKING_ROTATE, SystemState.BACKTRACKING_HYBRID)
    assert c.active_target_wp == c.start_pose


def test_k_gas_still_high_blocks_takeover_even_while_lost():
    c = controller(Drive(WORLD))
    c.current_gas_level, c.fault_reason = 1., 'GAS_DANGER_EXCEEDED'
    for sec in range(4):
        c._tick_link_restoration(Time(sec), .1, 'LOST_HOLD')
    assert c.state == SystemState.BACKTRACKING_HYBRID


def test_k_jump_between_last_init_scan_and_first_heartbeat():
    d = Drive([])
    c = controller(d, SystemState.INIT)
    odometry(c, d.t + .1, (1., 0., 0.))
    c._tick_init()
    c._localize_on_route(np.empty((0, 2)), d.t + .2)
    assert d.loc.sure_of_home and not d.loc.broke and not d.loc.lost


def test_k_the_jump_deadline_uses_the_control_clock_between_scans():
    walls = [(-10., -.8, 18., -.8), (-10., .8, 18., .8)]
    d = Drive(walls + box(.8, .35, 1.4, .8))
    d.go(2., True)
    c = controller(d)
    d.world, d.raw = walls, (0., 0., 0.)
    start = d.t + .1
    odometry(c, start, d.raw)
    assert c._route_hold(start) == 'LOST_HOLD'
    for _ in range(50):
        d.tick(0., 0., False)
    assert c._route_hold(start + 9.9) == 'LOST_HOLD'
    assert not c._route_hold(start + 10.)
    assert not d.loc.sure_of_home


@pytest.mark.parametrize('enabled,distance,complete', [(True, .36, False), (True, .036, True), (False, .36, True)])
def test_k_dock_complete_also_means_marker_timeout(enabled, distance, complete):
    # The docking node publishes exactly the same True on marker timeout as on convergence.
    d = Drive(WORLD)
    d.go(distance, True)
    c = controller(d, SystemState.ARUCO_DOCKING)
    if not enabled:
        c._route_localizer = None
    c.cb_dock_complete(N(data=True))
    assert (c.state == SystemState.MISSION_COMPLETE) == complete


def test_k_disabled_controller_keeps_legacy_timeout():
    d = Drive(WORLD)
    c = controller(d, SystemState.ARUCO_DOCKING)
    c._route_localizer, c.aruco_start_time, c.aruco_timeout = None, Time(d.t), 12.
    c._tick_backtracking_and_docking(Time(d.t + 13.))
    assert c.state == SystemState.MISSION_COMPLETE
