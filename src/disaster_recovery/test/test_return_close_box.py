"""Wheel-first H return near the last waypoint. No real ROS peer or motor is used."""
from pathlib import Path
from types import SimpleNamespace
import math

import numpy as np
import pytest


@pytest.fixture
def real():
    ros = pytest.importorskip('rclpy')
    from disaster_recovery.recovery_controller import RecoveryController, SystemState
    from nav_msgs.msg import Odometry
    if ros.ok():
        ros.shutdown()
    cfg = Path(__file__).resolve().parents[1] / 'config' / 'recovery_params_real.yaml'
    ros.init(args=['--ros-args', '--params-file', str(cfg), '-p', 'cbf_front_offset_m:=0.020',
                   '-p', 'cbf_rear_offset_m:=0.060', '-p', 'pre_disconnect_scan_offset_x_m:=-0.032',
                   '-p', 'lidar_offset_y_m:=0.0', '-p', 'lidar_yaw_deg:=0.0'])
    node = RecoveryController()
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    node.cb_odometry(odom)
    node.state = SystemState.BACKTRACKING_HYBRID
    node._publish_unless_inhibited = lambda cmd: True
    try:
        yield node
    finally:
        node.destroy_node()
        ros.shutdown()


def scan(node, distance=None, yaw=0, count=11, background=2.9):
    from sensor_msgs.msg import LaserScan
    msg = LaserScan()
    msg.angle_increment = math.pi / 180
    msg.range_min, msg.range_max = 0.12, 3.5
    msg.header.stamp = node.get_clock().now().to_msg()
    rr = np.full(360, background, dtype=np.float32)
    if distance is not None:
        rr[(np.arange(count) - count // 2 + yaw) % 360] = distance
    msg.ranges = rr.tolist()
    node.cb_scan(msg)


def request(node, v=0.17, w=0.51):
    from geometry_msgs.msg import Twist
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = v, w
    node.last_cmd_v, node.last_cmd_w = v, w
    node.publish_cmd_vel_safe(cmd)
    return node.last_cmd_v, node.last_cmd_w


def test_plan_around_ends_of_both_circles_before_using_tight_pass(real):
    assert real.local_planner.grid.inflation_radius_m >= 0.098 + 0.060


def test_new_close_face_brakes_before_forward_creep_then_missing_returns(real):
    # First three sweeps of the white carton approached at the end of the recorded return.
    scan(real, 0.255, count=28)
    v1, w1 = request(real)
    assert 0 < v1 < 0.12
    assert w1 == pytest.approx(3 * v1)
    scan(real, 0.206, count=28)
    v2, _ = request(real)
    assert 0 <= v2 < v1
    scan(real, 0.182)
    assert request(real) == (0, 0)
    scan(real, 0.0, count=60)
    assert request(real) == (0, 0)
    assert request(real, -0.06, 0.0) == (-0.06, 0.0)
    assert request(real, 0.0, 0.3) == (0.0, 0.3)


def test_clear_side_and_rear_and_teleop_remain_independent(real):
    real.current_x = 2.0
    from disaster_recovery.recovery_controller import SystemState
    for yaw in (90, 180, 270):
        scan(real, 0.19, yaw)
        assert request(real, 0.16, 0.0) == (0.16, 0.0)
    scan(real, 0.15)
    real.state = SystemState.NORMAL_TELEOP
    assert request(real, 0.16, 0.0) == (0.16, 0.0)


def test_unusable_sweep_cannot_drive_real_return(real):
    real.current_x = 2.0
    scan(real, background=0.0)
    assert request(real, 0.16, 0.0) == (0.0, 0.0)
    assert request(real, 0.0, -0.5) == (0.0, 0.0)
    scan(real)
    assert request(real, 0.16, 0.0) == (0.16, 0.0)


@pytest.mark.parametrize('complete,force,expected_clear', [(False, False, False), (True, False, True),
                                                           (False, True, True)])
def test_manual_takeover_half_a_metre_short_does_not_redefine_home(real, complete, force, expected_clear):
    from disaster_recovery.recovery_controller import SystemState
    real.state = SystemState.MISSION_COMPLETE if complete else SystemState.BACKTRACKING_HYBRID
    real.clear_stack_on_link_restore = force
    real.current_x = -0.436
    real.current_y = -0.211
    real._link_restored_timer = SimpleNamespace(nanoseconds=0)
    cleared = []
    real._reset_trial_runtime_state = lambda **kw: cleared.append(kw['clear_stack'])

    class Now:
        def __sub__(self, previous):
            return SimpleNamespace(nanoseconds=2_000_000_000)

    real._tick_link_restoration(Now(), 0.1)
    assert real.state == SystemState.NORMAL_TELEOP
    assert cleared == [expected_clear]


def test_return_brakes_before_a_new_obstacle_can_be_seen_at_five_hz(real):
    scan(real)
    real.start_pose = SimpleNamespace(distance_to=lambda x, y: 0.76)
    v, w = request(real)
    assert 0.0 < v <= 0.10
    assert w == pytest.approx(3 * v)
    assert request(real, -0.13, 0.0) == (-0.13, 0.0)
    real.start_pose = SimpleNamespace(distance_to=lambda x, y: 2.2)
    assert request(real, 0.16, 0.0) == (0.16, 0.0)


def test_face_survives_partial_dropout_and_turn_but_not_backing_clear(real):
    guard = real._return_clearance
    face = np.array([[0.29, dy] for dy in (-.015, 0, .015)])
    side = np.array([[0., -1.], [0., 1.]])
    guard.limit(face, (0., 0., 0.), 0.7)
    assert guard.limit(side, (0.13, 0., math.pi / 2), 0.7) == math.inf
    assert guard.limit(side, (0.13, 0., 0.), 0.7) < 0.01
    assert guard.limit(side, (-0.25, 0., 0.), 0.7) == math.inf
    assert guard.limit(side, (0.13, 0., 0.), 0.7) == math.inf


def test_spike_does_not_bind_and_clear_rays_release_a_removed_box(real):
    guard = real._return_clearance
    pose = (0., 0., 0.)
    side = np.array([[0., -1.], [0., 1.]])
    guard.limit(np.array([[0.14, 0.]]), pose, 0.7)
    assert guard.limit(side, pose, 0.7) == math.inf
    face = np.array([[0.145, dy] for dy in (-.01, 0, .01)])
    assert guard.limit(face, pose, 0.7) == 0.0
    far = np.array([[2., dy] for dy in (-.035, 0, .035)])
    assert guard.limit(far, pose, 0.7) > 0.17


def test_no_progress_only_holds_an_obstructed_terminal_return(real):
    scan(real, 0.24)
    real.fault_reason = 'HEARTBEAT_TIMEOUT (3.1s > 3s)'
    out = []
    real.pub_system_status = SimpleNamespace(publish=lambda msg: out.append(msg.data))
    real.current_x = 0.78
    for tick in range(330):
        assert not real._return_stalled(tick / 10)
    real.current_x = 0.62
    for tick in range(330, 680):
        assert not real._return_stalled(tick / 10)
    assert real._return_stalled(69.0)
    real._publish_status()
    assert 'RETURN_BLOCKED' in out[-1] and 'HEARTBEAT_TIMEOUT' in out[-1]
    assert 'MISSION_COMPLETE' not in out[-1]
    scan(real)
    assert real._return_stalled(70.0)
    real._return_clearance.reset()
    assert not real._return_stalled(71.0)


@pytest.mark.parametrize('distance,fault,obstacle', [(2., 'HEARTBEAT_TIMEOUT', 0.24),
                                                     (0.55, 'GAS_DANGER_EXCEEDED', 0.24),
                                                     (0.55, 'HEARTBEAT_TIMEOUT', None)])
def test_no_return_hold_on_long_detour_gas_or_open_space(real, distance, fault, obstacle):
    scan(real, obstacle)
    real.fault_reason = fault
    real.current_x = distance
    for tick in range(450):
        assert not real._return_stalled(tick / 10)


def test_backing_away_and_returning_to_same_blockage_is_not_progress(real):
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    for tick in range(480):
        backing = tick % 120 >= 80
        real.current_x = 0.78 if backing else 0.52
        scan(real, 0.63 if backing else 0.32)
        if real._return_stalled(tick / 10):
            assert not backing and tick >= 360
            break
    else:
        pytest.fail('repeated retreats kept resetting the return deadline')


def test_missing_sweeps_do_not_count_as_repeated_attempts(real):
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    real.current_x = 0.66
    scan(real, 0.35)
    for tick in range(60):
        assert not real._return_stalled(tick / 10)
    scan(real, 0.35)
    assert not real._return_stalled(44.0)


def camera(node, x=.23):
    import json
    now = node.get_clock().now().nanoseconds * 1e-9
    for t in (now-.16, now-.06):
        node._odom_history.append((t, 0., 0., 0.))
        node.cb_low_boxes(SimpleNamespace(data=json.dumps(dict(stamp=t, boxes=[[x, .12, -.12, .92, False]]))))


@pytest.mark.parametrize('state,speed,face,brake', [
    ('BACKTRACKING_HYBRID', .17, [.169, .08, -.08, .98, True], True),
    ('BACKTRACKING_TRANSLATE', .18, [.15, .12, -.12, .96, False], True),
    ('BACKTRACKING_HYBRID', .17, [.48, .12, -.12, .96, False], False),
    ('BACKTRACKING_HYBRID', .17, [.169, .23, .15, .98, True], False),
    ('NORMAL_TELEOP', .22, [.169, .08, -.08, .98, True], False),
    ('ARUCO_DOCKING', .12, [.169, .08, -.08, .98, True], False),
    ('BACKTRACKING_HYBRID', -.06, [.169, .08, -.08, .98, True], False),
    ('BACKTRACKING_HYBRID', .0, [.169, .08, -.08, .98, True], False),
])
def test_brake_on_imminent_box_before_next_tick_only_in_forward_return(real, state, speed, face, brake):
    import json
    from disaster_recovery.recovery_controller import SystemState
    sent = []
    real.pub_cmd_vel = SimpleNamespace(publish=lambda cmd: sent.append((cmd.linear.x, cmd.angular.z)))
    real.state = getattr(SystemState, state)
    real.last_cmd_v = speed
    now = real.get_clock().now().nanoseconds * 1e-9
    for t in (now-.5, now-.05, now-.05, now-.01):
        real._odom_history.append((t, 0., 0., 0.))
        real.cb_low_boxes(SimpleNamespace(data=json.dumps(dict(stamp=t, boxes=[face]))))
        if t == now-.5:
            assert not sent
    assert sent == ([(0., 0.)] if brake else [])
    assert real.last_cmd_v == (0. if brake else speed)


def test_low_box_controls_return_while_background_scan_and_teleop_remain_unchanged(real):
    from disaster_recovery.recovery_controller import SystemState
    scan(real)
    before = np.copy(real._map_scan()[0])
    camera(real)
    real.raw_odom_x = .055
    assert request(real, .17, .0) == (0., 0.)
    np.testing.assert_array_equal(before, real._map_scan()[0])
    assert real._return_clearance.face is None
    assert request(real, -.06, .0) == (-.06, 0.)
    real.state = SystemState.NORMAL_TELEOP
    assert request(real, .22, .0) == (.22, 0.)


def test_low_box_reaches_planner_and_cbf_but_not_persistent_semantics(real):
    scan(real)
    camera(real, .58)
    real.current_x, real.current_y, real.current_theta = 2., -1., math.pi/2
    scan(real)
    original_grid_points = real._map_scan()[0].copy()
    discs, edges = real._box_geometry()
    assert len(discs) == 1 and edges.shape[1] == 2
    x, y, r = discs[0]
    assert x == pytest.approx(2.) and -.43 < y < -.29 and .12 < r < .18
    assert not real.semantic_cache.get_cbf_channel_tuples()[0]
    calls = []
    real.cbf_shield = SimpleNamespace(filter=lambda **kw: calls.append(kw) or SimpleNamespace(v=.1, w=0.))
    real._apply_cbf_safety_shield(.17, 0.)
    assert calls[-1]['ch1_obstacles'] == discs
    real.cbf_shield = real.latest_cbf_result = None
    real.local_planner.step = lambda **kw: calls.append(kw) or ('ARRIVED', 0., 0., None)
    real.perform_scan_matching_correction = lambda: None
    real._tick_proposed_recovery(real.get_clock().now())
    assert calls[-1]['semantic_obstacles'] == discs
    assert np.hypot(*calls[-1]['scan_pts'].T).min() < .7
    np.testing.assert_allclose(calls[-1]['map_scan'][0], original_grid_points)


def test_low_box_does_not_bypass_a_missing_laser_or_leave_permanent_data(real):
    scan(real)
    camera(real)
    real.latest_scan_stamp_sec = None
    assert real._halt_without_fresh_scan(real.get_clock().now().nanoseconds * 1e-9)
    real._reset_trial_runtime_state(clear_stack=True)
    assert not real._box_geometry()[0]


@pytest.mark.parametrize('distance', [1.45, 2.70])
def test_confirmed_camera_blockage_cannot_keep_retreating_forever(real, distance):
    from disaster_recovery.recovery_controller import Waypoint
    scan(real)
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    real.start_pose = Waypoint(distance, 0., 0.)
    camera(real, .60)
    for tick in range(200):
        real.current_x = real.raw_odom_x = -min(.6, tick * .006)
        if real._return_stalled(tick / 10):
            assert 30 <= tick <= 150
            return
    pytest.fail('camera-only blockage allowed indefinite retreat')


def test_camera_pass_next_to_robot_does_not_trigger_blocked_or_restart_after_handover(real):
    from disaster_recovery.recovery_controller import Waypoint
    scan(real)
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    real.start_pose = Waypoint(2.7, 0., 0.)
    camera(real, .65)
    real.current_y = real.raw_odom_y = .65
    for tick in range(200):
        assert not real._return_stalled(tick / 10)


def test_adding_or_removing_box_invalidates_astar_even_between_laser_scans():
    from disaster_recovery.local_grid_planner import ProposedRecoveryPlanner
    from disaster_recovery.recovery_controller import Waypoint
    planner = ProposedRecoveryPlanner()
    planner.grid._recenter(0., 0.)
    stack = [Waypoint(1.4, 0., 0.)]
    cell = planner.grid.world_to_grid(.7, 0.)

    def blocked(t, boxes):
        result = planner._step_plan_path(0., 0., stack, t, boxes, None, None)
        assert result[2] is not None
        return bool(result[4][cell])

    assert not blocked(1., None)
    assert blocked(1.05, [(.7, 0., .14)])
    assert not blocked(1.10, [])


def test_recorded_turn_pair_is_reachable_and_not_a_fixed_centre_speed(real):
    scan(real)
    real.start_pose = SimpleNamespace(distance_to=lambda x, y: 2.7)
    assert request(real, .18, 0.) == pytest.approx((.18, 0.))
    # Nominal example with a 16 cm track. The recorded output does not
    # identify which planner command was requested upstream of this limit.
    for sign in (-1., 1.):
        v, w = request(real, .18, sign*.55)
        assert (v, w) == pytest.approx((.16875, sign*.515625))
        assert v + .08*abs(w) == pytest.approx(.21)
        assert v - .08*abs(w) == pytest.approx(.1275)
    real.start_pose = SimpleNamespace(distance_to=lambda x, y: .84)
    assert request(real, .18, 0.) == pytest.approx((.10, 0.))


def test_unmeasured_crop_protects_the_previous_braking_lane_only_during_return(real):
    import json
    from disaster_recovery.recovery_controller import SystemState
    scan(real)
    baseline = real._map_scan()[0].copy()
    m = real._low_boxes
    t0 = real.get_clock().now().nanoseconds * 1e-9 - 2.
    for dt, x in ((0., 0.), (.1, .007), (.2, .039), (.4, .039), (.5, .02), (.6, 0.), (.7, -.027)):
        t = t0+dt
        crops = [[.169, .08, -.07, .92, True]] if dt <= .1 else []
        assert m.observe(json.dumps(dict(stamp=t, boxes=crops)), t+.04, [(t, x, 0., 0.)])
        m.prune(t+.04, (x, 0.), returning=True)
    real.raw_odom_x = -.027
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    assert request(real, .06, .55) == (0., 0.)
    assert request(real, -.08, 0.) == (-.08, 0.)
    assert request(real, 0., .55) == (0., .55)
    real.fault_reason = 'GAS_DETECTED'
    assert request(real, .06, .55) == (.06, .55)
    real.state = SystemState.NORMAL_TELEOP
    assert request(real, .22, .0) == (.22, .0)
    real.state = SystemState.BACKTRACKING_HYBRID
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    m.prune(t0+1.3, (-.027, 0.), returning=True)
    assert not m.discs((-.027, 0., 0.))
    discs, points = real._box_geometry()
    assert len(discs) == 1 and points.shape == (24, 2)
    # ReturnClearance includes one extra grid cell beyond the physical nose.
    assert real._return_clearance.radius == pytest.approx(.098+.040)
    assert points[:, 0].min() == pytest.approx(.039+.027+.118+.040)
    assert not real.semantic_cache.get_cbf_channel_tuples()[0]
    np.testing.assert_array_equal(baseline, real._map_scan()[0])
    assert 0. < request(real, .17, 0.)[0] < .1
    assert request(real, -.06, .0) == (-.06, 0.)
    real.state = SystemState.NORMAL_TELEOP
    assert request(real, .22, .0) == (.22, 0.)
    m.prune(t0+1.4, (-.027, 0.), returning=False)
    assert not real._box_geometry()[0]


@pytest.mark.parametrize('case', ['active', 'early', 'new_tail', 'scheduler', 'hazard', 'mover', 'spikes',
                                  'gas', 'missing_scan', 'reset', 'manual', 'chosen', 'rejected'])
def test_camera_retry_only_reaches_the_planner_during_a_current_clear_return(real, case):
    from disaster_recovery.recovery_controller import SystemState, Waypoint

    scan(real)
    camera(real, .60)
    real.fault_reason = 'HEARTBEAT_TIMEOUT'
    real.start_pose = Waypoint(2.7, 0., 0.)
    real.waypoint_stack.clear()
    real.waypoint_stack.extend([Waypoint(1.2, 0., 0.), Waypoint(.7, 0., 0.)])
    assert len(real._low_boxes.footprint_centers()) == 1
    now = real.get_clock().now()
    stamp = now.nanoseconds / 1e9
    ticks = 17 if case == 'early' else 18
    for ago in range(ticks, 0, -1):
        assert not real._return_stalled(stamp - ago)
    real.perform_scan_matching_correction = lambda: None
    real._update_dynamic_tracker = lambda _: None
    real.crossing_scheduler = SimpleNamespace(active=(case == 'scheduler'))
    real.enable_semantic_astar_cost = True
    hazards = [(.8, .3, .2)] if case == 'hazard' else []
    real.semantic_cache.get_channel_tuples = lambda: ([], hazards)
    real.latest_dynamic_tracks = [SimpleNamespace(is_confirmed=True)] if case == 'mover' else []
    if case == 'spikes':
        real.latest_scan_spike_ratio = .03
    if case == 'new_tail':
        real.waypoint_stack[-1] = Waypoint(.71, 0., 0.)
    if case == 'gas':
        real.fault_reason = 'GAS_DANGER_EXCEEDED'
    if case == 'missing_scan':
        real.latest_scan_stamp_sec = None
    if case == 'reset':
        real._return_clearance.reset()
    if case == 'manual':
        real.state = SystemState.NORMAL_TELEOP
    plans = []

    class Planned(Exception):
        pass

    def record(**kwargs):
        plans.append(kwargs)
        if case in ('chosen', 'rejected'):
            real.local_planner.last_used_camera_leg = case == 'chosen'
            return 'ASTAR_TRACK', .0, .0, (.3, .0)
        raise Planned

    real.local_planner.step = record
    real.local_planner.step_with_camera_detour = record
    if case in ('missing_scan', 'manual'):
        real._tick_proposed_recovery(now)
        assert plans == []
    elif case in ('chosen', 'rejected'):
        real._tick_proposed_recovery(now)
        assert plans[0]['camera_detour_goal'] == (.7, 0.)
        guard = real._return_clearance
        assert not guard.camera_stalled(stamp + .1, 2.7, False, 4.5, covered=guard._covered, needs_detour=False)
        assert guard.camera_detour_goal(stamp + .1, 4.5) == ((.7, .0) if case == 'chosen' else None)
    else:
        with pytest.raises(Planned):
            real._tick_proposed_recovery(now)
        assert len(plans) == 1
        if case == 'active':
            assert plans[0]['camera_detour_goal'] == (.7, 0.)
        else:
            assert 'camera_detour_goal' not in plans[0]
        assert plans[0]['semantic_obstacles'] == real._box_geometry()[0]

@pytest.mark.parametrize('state,fault,remember', [
    ('BACKTRACKING_HYBRID', 'HEARTBEAT_TIMEOUT (4s)', True),
    ('BACKTRACKING_TRANSLATE', 'HEARTBEAT_TIMEOUT', True),
    ('BACKTRACKING_HYBRID', 'GAS_DANGER_EXCEEDED', False),
    ('BACKTRACKING_HYBRID', 'GAS_SENSOR_STALE', False),
    ('NORMAL_TELEOP', 'HEARTBEAT_TIMEOUT', False),
    ('ARUCO_DOCKING', 'HEARTBEAT_TIMEOUT', False),
    ('MISSION_COMPLETE', 'HEARTBEAT_TIMEOUT', False),
])
def test_optional_floor_evidence_only_during_route_return(real, state, fault, remember):
    import json
    from disaster_recovery.recovery_controller import SystemState
    real.state = getattr(SystemState, state)
    real.fault_reason = fault
    real.last_cmd_v = 0.
    real._low_boxes.prune(.95, (0., 0.), True)
    # A control tick can be older than a mode change in a callback.
    for i in range(61):
        t, x = 1.+.05*i, .01*i
        real.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round((t+.04)*1.e9)))
        real._odom_history.append((t, x, 0., 0.))
        boxes = [[.82, .10, -.10, .86, False]] if i == 0 else []
        hint = [.22, .10, -.10, .79, False] if i == 60 else None
        msg = json.dumps(dict(stamp=t, boxes=boxes, floor_hint=hint))
        real.cb_low_boxes(SimpleNamespace(data=msg))
    assert bool(real._low_boxes.discs((.60, .0, .0))) == remember


@pytest.mark.parametrize('state,fault,camera,keep', [
    ('BACKTRACKING_HYBRID', 'HEARTBEAT_TIMEOUT (3.2s)', False, True),
    ('BACKTRACKING_HYBRID', 'GAS_DANGER_EXCEEDED', False, False),
    ('BACKTRACKING_HYBRID', 'GAS_SENSOR_STALE', False, False),
    ('OBSTACLE_HOLD', 'HEARTBEAT_TIMEOUT', True, True),
    ('OBSTACLE_HOLD', 'HEARTBEAT_TIMEOUT', False, True),
    ('OBSTACLE_HOLD', 'GAS_SENSOR_STALE', True, False),
    ('HANDOVER_TO_ARUCO', 'HEARTBEAT_TIMEOUT', False, False),
    ('ARUCO_DOCKING', 'HEARTBEAT_TIMEOUT', False, False),
    ('MISSION_COMPLETE', 'HEARTBEAT_TIMEOUT', False, False),
    ('NORMAL_TELEOP', 'HEARTBEAT_TIMEOUT', False, False),
])
def test_braking_lane_expires_at_handover_but_survives_a_lidar_hold(real, state, fault, camera, keep):
    import json
    from disaster_recovery.recovery_controller import SystemState
    m = real._low_boxes
    start = real.get_clock().now().nanoseconds*1.e-9 - 3.
    m.prune(start-.05, (0., 0.), True)
    # A single far face, a straight approach, then a single partial view.
    for i in range(36):
        t, x = start+.05*i, .01*i
        boxes = {0: [[.53, .15, -.15, .88, False]], 35: [[.17, .09, -.08, .86, True]]}
        message = json.dumps(dict(stamp=t, boxes=boxes.get(i, [])))
        assert m.observe(message, t+.04, [(t, x, 0., 0.)])
        m.prune(t+.04, (x, 0.), True)
    pose = (.32, 0., 0.)
    m.prune(start+2.1, pose, True)
    m.prune(start+2.7, pose, True)
    assert m.planning_discs(pose, .118) and not m.discs(pose)

    real.raw_odom_x = pose[0]
    real.state = getattr(SystemState, state)
    real.fault_reason = fault
    if camera:
        stamp = start+2.96
        real._odom_history.append((stamp, *pose))
        real.cb_low_boxes(SimpleNamespace(data=json.dumps(dict(stamp=stamp, boxes=[]))))
        assert m.last_stamp == stamp
    real._route_localizer = None
    real._release_accepted_command = lambda *args: None
    real._publish_status = lambda *args: None
    real._tick_link_restoration = lambda *args: None
    real._tick_init = lambda: True
    real.control_loop()
    assert bool(m.planning_discs(pose, .118)) == keep
    assert not m.discs(pose)
