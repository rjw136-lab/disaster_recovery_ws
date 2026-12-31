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
