"""The soft CBF on the real robot: its LiDAR and its body are not where the model has them (#144)."""
import math
import os
from typing import Any

import numpy as np
import pytest
import yaml

from disaster_recovery.cbf_safety_shield import DiscreteSoftCBFShield, transform_scan_to_base_footprint

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'recovery_params_real.yaml')
with open(CONFIG, encoding='utf-8') as f:
    REAL = yaml.safe_load(f)['recovery_controller']['ros__parameters']
X0, Y0, YAW = REAL['pre_disconnect_scan_offset_x_m'], REAL['lidar_offset_y_m'], math.radians(REAL['lidar_yaw_deg'])
STEP = math.radians(1.0)
RAYS = np.arange(360) * STEP + YAW, X0, Y0


@pytest.fixture
def ros():
    rclpy = pytest.importorskip('rclpy')
    if rclpy.ok():
        rclpy.shutdown()
    yield rclpy
    if rclpy.ok():
        rclpy.shutdown()


def shield(**changes):
    return DiscreteSoftCBFShield(**{
        'l_f': REAL['cbf_front_offset_m'], 'l_r': REAL['cbf_rear_offset_m'],
        'r_circle': REAL['cbf_circle_radius_m'], 'lidar_offset_x': X0, 'lidar_offset_y': Y0,
        'v_min': REAL['cbf_v_min'], 'v_max': REAL['linear_speed_max'], 'w_max': REAL['angular_speed_max'],
        'w_w': REAL['cbf_w_w'], 'slip_margin_mps': REAL['cbf_slip_margin_mps'], **changes})


def seeing(x, y):
    """The scan of one small thing at (x, y) from the wheel axle, and the beam that meets it."""
    k = round(math.degrees(math.atan2(y - Y0, x - X0) - YAW)) % 360
    ranges = np.zeros(360)
    ranges[k] = math.hypot(x - X0, y - Y0)
    return ranges, k


def points(s, ranges, pose=(0.0, 0.0, 0.0), scan_pose=(0.0, 0.0, 0.0), rays=RAYS):
    return s._bc_static_points(pose[2], ranges, 0.0, STEP, None, scan_pose, False, math.cos(pose[2]),
                               math.sin(pose[2]), pose[0], pose[1], rays)


@pytest.mark.parametrize('place', [(0.40, 0.0), (0.05, 0.30), (-0.35, 0.02), (0.20, -0.25)])
def test_a_thing_is_where_it_is(place):
    ranges, _ = seeing(*place)
    s = shield()
    assert points(s, ranges)[0] == pytest.approx(place, abs=0.004)          # the beams are 1 deg apart
    moved = points(s, ranges, pose=(0.10, 0.0, 0.0))[0]                     # the robot has driven on since the scan
    assert moved == pytest.approx((place[0] - 0.10, place[1]), abs=0.004)
    c, sn = math.cos(0.3), math.sin(0.3)                                    # and turned to the left
    turned = points(s, ranges, pose=(0.0, 0.0, 0.3))[0]
    assert turned == pytest.approx((c * place[0] + sn * place[1], -sn * place[0] + c * place[1]), abs=0.004)


def test_the_place_of_the_lidar_is_the_measured_one():
    """Measured on the drives of 2026-12-24 (#134): 2.5 cm ahead of the axle, 6 mm to the right, 2.6 deg to the left."""
    assert (X0, Y0, math.degrees(YAW)) == pytest.approx((0.025, -0.006, 2.6))


def test_every_beam_starts_where_the_robot_was_at_its_moment():
    turned = RAYS[0] + np.linspace(0.0, -0.11, 360)                         # 0.55 rad/s for the 0.2 s of a turn
    x0, y0 = X0 * np.cos(turned - RAYS[0]), X0 * np.sin(turned - RAYS[0])
    ranges = np.zeros(360)
    ranges[300] = 0.40
    got = points(shield(), ranges, rays=(turned, x0, y0))[0]
    assert got == pytest.approx((x0[300] + 0.40 * math.cos(turned[300]), y0[300] + 0.40 * math.sin(turned[300])))


def test_without_rays_nothing_has_changed():
    rng = np.random.default_rng(5)
    ranges = rng.uniform(0.0, 1.5, 360)
    old = transform_scan_to_base_footprint(ranges, 0.0, STEP)
    new = transform_scan_to_base_footprint(
        ranges, 0.0, STEP, cos_lut=np.cos(np.arange(360) * STEP), sin_lut=np.sin(np.arange(360) * STEP),
        origins=(np.full(360, -0.032), np.zeros(360)))
    assert (old == new).all()


def test_the_two_circles_cover_the_body_without_its_cables():
    """Plates and wheels of the design, the other way round: 10.1 cm ahead of the axle, 3.7 cm behind it."""
    r, centres = REAL['cbf_circle_radius_m'], (REAL['cbf_front_offset_m'], -REAL['cbf_rear_offset_m'])
    plates = [(0.1008, 0.0), (0.0708, 0.0742), (-0.0068, 0.0742), (-0.0368, 0.0)]
    wheels = [(x, 0.0891) for x in np.arange(-0.033, 0.0335, 0.001)]        # least room at 0.020: 0.3 mm
    for x, y in plates + wheels:
        assert min(math.hypot(x - c, y) for c in centres) < r, (x, y)


@pytest.mark.parametrize('x, wanted, stops', [
    (0.19, 0.15, True), (0.24, 0.15, False),            # 9 cm before the front plate it stands, 14 cm before it drives
    (-0.15, -0.08, True), (-0.20, -0.08, False)])       # 11 and 16 cm behind the rear plate
def test_the_robot_stops_before_what_is_ahead_or_behind(x, wanted, stops):
    """With the LiDAR put right but the circles of the model it stopped only 5 cm before a wall ahead."""
    ranges, _ = seeing(x, 0.0)
    s = shield()
    result = [s.filter(wanted, 0.0, 0.0, 0.0, 0.0, dt=0.1, scan_ranges=ranges, angle_min=0.0, angle_increment=STEP,
                       scan_pose=(0.0, 0.0, 0.0), rays=RAYS, now_sec=0.1 * k) for k in range(5)][-1]
    assert (result.v * math.copysign(1.0, wanted) <= 0.0) == stops


def test_a_scan_from_nowhere_stops_the_robot_and_leaves_nothing_in_the_near_memory():
    ranges, _ = seeing(0.16, 0.0)
    s = shield()
    result = s.filter(0.1, 0.0, 0.0, 0.0, 0.0, dt=0.1, scan_ranges=ranges, angle_min=0.0, angle_increment=STEP,
                      scan_pose=(math.nan,) * 3, rays=RAYS, now_sec=0.0)
    assert (result.v, result.w) == (0.0, 0.0) and result.nonfinite_input
    assert len(s._near_places) == 0


@pytest.mark.parametrize('rays', [(RAYS[0], math.nan, 0.0), (RAYS[0][:359], X0, Y0)])
def test_beams_from_nowhere_or_too_few_stop_the_robot(rays):
    ranges, _ = seeing(0.5, 0.0)
    result = shield().filter(0.1, 0.0, 0.0, 0.0, 0.0, dt=0.1, scan_ranges=ranges, angle_min=0.0, angle_increment=STEP,
                             scan_pose=(0.0, 0.0, 0.0), rays=rays, now_sec=0.0)
    assert (result.v, result.w) == (0.0, 0.0) and result.nonfinite_input


def tick(s, things, pose, wall=2.5, blind=0.12, k=0):
    """One command of the filter for a robot at pose: a wall all around, and small things at places in the room."""
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    ranges = np.full(360, wall)
    for x, y in things:
        dx, dy = x - pose[0], y - pose[1]
        qx, qy = c * dx + sn * dy - X0, -sn * dx + c * dy - Y0
        far, beam = math.hypot(qx, qy), round(math.degrees(math.atan2(qy, qx) - YAW))
        for near in (-1, 0, 1):                                             # as wide as three beams
            ranges[(beam + near) % 360] = far if far >= blind else 0.0
    s.filter(0.0, 0.0, *pose, dt=0.1, scan_ranges=ranges, angle_min=0.0, angle_increment=STEP, scan_pose=pose,
             rays=RAYS, now_sec=0.1 * k)
    return ranges


def remembered(s, ranges, pose):
    """The points nearer than 0.30 m to the axle that the filter counts with, in the room."""
    before = s._near_places.copy()
    p = s._bc_static_points(pose[2], ranges, 0.0, STEP, None, pose, True, math.cos(pose[2]), math.sin(pose[2]),
                            pose[0], pose[1], RAYS)
    s._near_places = before
    p = p[np.hypot(p[:, 0], p[:, 1]) < 0.30]
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((pose[0] + c * p[:, 0] - sn * p[:, 1], pose[1] + sn * p[:, 0] + c * p[:, 1]))


POST = 0.13, -0.10


def test_a_post_beside_the_robot_is_not_forgotten_while_it_turns():
    """It comes nearer to the LiDAR than 0.12 m and gives no return, and the beam that met it sees the wall."""
    s = shield()
    tick(s, [POST], (0.0, 0.0, 0.0))
    for k in range(1, 6):
        pose = 0.004 * k, 0.0, -0.05 * k
        ranges = tick(s, [POST], pose, blind=0.20, k=k)
        got = remembered(s, ranges, pose)
        assert len(got) and np.hypot(*(got - POST).T).min() < 0.01, k


def test_the_rim_of_a_post_that_stands_too_near_is_enough():
    """Its middle gives no return, and beside its rim the wall is seen."""
    s = shield()
    ranges = np.full(360, 2.5)
    ahead = round(-math.degrees(YAW))
    ranges[[(ahead + k) % 360 for k in range(-3, 4)]] = 0.0
    ranges[(ahead + 3) % 360] = 0.122
    for k in range(4):
        pose = 0.0, 0.0, 0.03 * k                       # it turns: the beams move over the rim
        s.filter(0.0, 0.0, *pose, dt=0.1, scan_ranges=np.roll(ranges, -round(math.degrees(pose[2]))), angle_min=0.0,
                 angle_increment=STEP, scan_pose=pose, rays=RAYS, now_sec=0.1 * k)
        ranges[[(ahead + 2) % 360, (ahead + 3) % 360]] = 2.5        # from now on not even the rim gives a return
        assert len(s._near_places) >= 1, k


def test_what_has_gone_is_forgotten_as_soon_as_the_wall_behind_it_is_seen():
    s = shield()
    tick(s, [POST], (0.0, 0.0, 0.0))
    ranges = tick(s, [], (0.0, 0.0, 0.0), k=1)
    assert len(s._near_places) == 0 and len(remembered(s, ranges, (0.0, 0.0, 0.0))) == 0


@pytest.mark.parametrize('place, move, ticks', [
    ((0.158, 0.0), (0.0, 0.0, 0.0), 30), ((0.158, 0.0), (-0.05, 0.0, 0.0), 6), ((0.158, 0.0), (0.0, 0.0, 0.10), 6),
    ((0.150, 0.0), (0.035, 0.0, 0.0), 40), ((0.1455, 0.0), (0.0, 0.0, 0.0), 40)])   # nearer than the LiDAR can see
def test_without_any_return_a_place_is_kept_for_a_while(place, move, ticks):
    s = shield()
    tick(s, [place], (0.0, 0.0, 0.0))
    left = []
    for k in range(1, 41):
        tick(s, [place], move, blind=0.30, k=k)
        left.append(len(s._near_places) > 0)
    assert sum(left) == pytest.approx(ticks, abs=1)


def test_what_is_hidden_by_something_nearer_is_kept():
    s = shield()
    tick(s, [(0.19, 0.0)], (0.0, 0.0, 0.0))
    for k in range(1, 21):
        tick(s, [(0.15, 0.0)], (-0.04, 0.0, 0.0), k=k)
    assert np.abs(s._near_places[:, 0] - 0.19).min() < 0.005
    s.reset()
    assert len(s._near_places) == 0


def test_the_near_memory_counts_from_the_true_place():
    """0.175 m behind the LiDAR lies inside the guarded zone, 0.183 m ahead of it does not. From the place of the model
    it was the other way round."""
    s = shield()
    tick(s, [(X0 + 0.183, Y0), (X0 - 0.175, Y0)], (0.0, 0.0, 0.0))
    assert len(s._near_places) == 3 and (s._near_places[:, 0] < 0.0).all()


def test_the_near_places_move_with_a_corrected_pose():
    """A scan match says that the robot stands 4 cm further back and is turned: the post keeps its place beside it."""
    s, pose = shield(), (0.10, 0.05, 0.4)
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    post = pose[0] + c * 0.14 - sn * -0.09, pose[1] + sn * 0.14 + c * -0.09
    tick(s, [post], pose)
    old, new = (0.01, -0.02, 0.05), (-0.03, 0.01, 0.02)                     # correction: place = shift + turn * wheels
    turn = new[2] - old[2]
    dx, dy = pose[0] - old[0], pose[1] - old[1]
    after = (new[0] + math.cos(turn) * dx - math.sin(turn) * dy, new[1] + math.sin(turn) * dx + math.cos(turn) * dy,
             pose[2] + turn)
    was = s._bc_static_points(pose[2], np.zeros(360), 0.0, STEP, None, pose, True, c, sn, pose[0], pose[1], RAYS)
    s.sync_icp_correction(old, new)
    now = s._bc_static_points(after[2], np.zeros(360), 0.0, STEP, None, after, True, math.cos(after[2]),
                              math.sin(after[2]), after[0], after[1], RAYS)
    assert len(was) and now == pytest.approx(was, abs=1e-9)


def test_a_post_in_the_gap_between_the_first_and_the_last_beam_is_not_forgotten():
    """The robot turns by 6 deg during a scan: at the seam nothing looks there."""
    s = shield()
    ranges = np.full(360, 2.5)
    ranges[355:] = ranges[:3] = 0.14
    stand = 0.0, 0.0, 0.0
    s._bc_static_points(0.0, ranges, 0.0, STEP, None, stand, True, 1.0, 0.0, 0.0, 0.0, RAYS)
    turning = RAYS[0] + np.linspace(math.radians(3.2), math.radians(-3.2), 360), X0, Y0
    s._bc_static_points(0.0, np.full(360, 2.5), 0.0, STEP, None, stand, True, 1.0, 0.0, 0.0, 0.0, turning)
    left = np.degrees(np.arctan2(s._near_places[:, 1] - Y0, s._near_places[:, 0] - X0) - YAW)
    assert len(left) and np.abs(left).max() < 5.0


def test_a_farther_thing_beside_it_does_not_replace_a_near_one():
    s, stand = shield(), (0.0, 0.0, 0.0)
    for beams in ({0: 0.155}, {1: 0.184}, {}, {}):
        ranges = np.zeros(360)
        for k, r in beams.items():
            ranges[k] = r
        s._bc_static_points(0.0, ranges, 0.0, STEP, None, stand, True, 1.0, 0.0, 0.0, 0.0, RAYS)
        assert np.hypot(s._near_places[:, 0] - X0, s._near_places[:, 1] - Y0).min() == pytest.approx(0.155)


WALL = {k: 2.0 for k in range(40, 50)}       # seen elsewhere in the room: the LiDAR works


def scan_of(s, beams, pose=(0.0, 0.0, 0.0), others=0.0):
    ranges = np.full(360, others)
    for k, r in beams.items():
        ranges[k] = r
    return s._bc_static_points(pose[2], ranges, 0.0, STEP, None, pose, True, math.cos(pose[2]), math.sin(pose[2]),
                               pose[0], pose[1], RAYS)


def test_a_near_place_is_given_up_only_for_one_that_is_kept_too():
    """The second return lies 1.5 cm beside the first, but just outside the guarded zone."""
    s = shield()
    for beams in ({0: 0.162}, {3: 0.174}, {180: 2.0}):
        scan_of(s, beams)
        assert len(s._near_places) == 1


def test_far_behind_the_robot_nothing_is_kept():
    """Each place is hidden by the next one: nothing else would ever end them."""
    s, most = shield(), 0
    for k in range(400):
        scan_of(s, {177: 0.135 + 1e-4 * (k % 2)}, pose=(0.024 * k * math.cos(0.007), -0.024 * k * math.sin(0.007), 0.0))
        most = max(most, len(s._near_places))
    assert 1 < most < 40


def test_one_beam_through_the_middle_does_not_prove_that_nothing_is_there():
    s = shield()
    scan_of(s, {0: 0.15})
    wide = RAYS[0] + np.where(np.arange(360) > 0, math.radians(9.0), 0.0) * np.where(np.arange(360) < 180, 1.0, -1.0)
    s._bc_static_points(0.0, np.full(360, 2.0), 0.0, STEP, None, (0.0, 0.0, 0.0), True, 1.0, 0.0, 0.0, 0.0,
                        (wide, X0, Y0))
    assert len(s._near_places) == 1


def test_when_the_odometry_jumps_the_near_places_stay_beside_the_robot():
    s = shield()
    scan_of(s, {0: 0.15}, pose=(1.0, 0.5, 0.2))
    was = scan_of(s, {}, pose=(1.0, 0.5, 0.2))
    now = scan_of(s, {}, pose=(0.0, 0.0, -1.0))
    assert len(was) == 1 and now == pytest.approx(was, abs=1e-9)


def test_a_jump_of_the_odometry_just_after_a_scan_match_is_a_jump_too():
    s = shield()
    was = scan_of(s, {0: 0.15}, pose=(1.0, 0.5, 0.2))
    s.sync_icp_correction((0.0, 0.0, 0.0), (0.04, -0.01, 0.03))
    now = scan_of(s, {}, pose=(-1.0, 0.0, 0.0))
    assert len(was) == 1 and now == pytest.approx(was, abs=0.01)


@pytest.mark.parametrize('beams, looks, ticks', [
    ({0: 0.12}, 1, 30), ({0: 0.12}, 5, 30), ({0: 0.12, 180: 0.12}, 3, 30),      # one beam alone: a stray return
    ({0: 0.12, 1: 0.12}, 1, 100), ({0: 0.12, 1: 0.12}, 5, 100),             # two side by side: a thing
    ({0: 0.125, 1: 0.125}, 1, 30), ({0: 0.15, 1: 0.15}, 5, 30)])            # where the LiDAR would see it again
def test_what_no_beam_meets_any_more_is_kept_only_where_the_lidar_is_blind(beams, looks, ticks):
    """10 s of a robot that stands still, with nothing but one wall in the room that sends the beams back."""
    s, left = shield(), 0
    for _ in range(looks):
        scan_of(s, beams)
    for _ in range(100):
        left += len(scan_of(s, WALL)) > 0
    assert left == pytest.approx(ticks, abs=1)


def test_a_stray_return_too_near_to_be_seen_again_is_kept_for_3_s_also_when_the_robot_has_moved():
    s, left = shield(), 0
    scan_of(s, {0: 0.12, 90: 2.0})
    for _ in range(60):
        left += len(scan_of(s, {90: 2.0}, pose=(0.035, 0.0, 0.0))) > 0
    assert left == pytest.approx(30, abs=1)


def test_what_is_farther_than_the_lidar_is_trusted_is_seen_all_the_same():
    """Returns from beyond 3.5 m reach the filter as +inf: the thing at 15 cm has gone."""
    s = shield()
    scan_of(s, {0: 0.15, 1: 0.15})
    scan_of(s, {}, others=np.inf)
    assert len(s._near_places) == 0


@pytest.mark.parametrize('stray', [{}, {90: 2.0}, {90: np.inf}, {90: 2.0, 91: 2.0, 200: 2.5, 300: 3.0, 301: np.nan}])
def test_a_lidar_that_sees_hardly_anything_does_not_make_the_filter_forget(stray):
    s = shield()
    was = scan_of(s, {0: 0.15, 1: 0.15})
    for _ in range(100):
        left = scan_of(s, stray)
    assert len(was) and len(s._near_places) == 2 and np.hypot(*(left - was[0]).T).max() < 0.01


def test_a_thing_stays_known_when_only_one_of_its_beams_is_left():
    s = shield()
    scan_of(s, {0: 0.12, 1: 0.12, 90: 2.0})
    scan_of(s, {0: 0.12, 90: 2.0})
    for _ in range(100):
        left = scan_of(s, {90: 2.0})
    assert len(left) >= 1


@pytest.mark.parametrize('ask', [True, False])
def test_a_question_without_consequences_does_not_hide_the_next_jump(ask):
    """update_stats=False: what would the filter say? It must not change what it says next."""
    s, ranges = shield(), np.zeros(360)
    ranges[:2] = 0.12

    def say(now, x, r, **more):
        return s.filter(0.1, 0.0, x, 0.0, 0.0, dt=0.1, scan_ranges=r, angle_min=0.0, angle_increment=STEP,
                        scan_pose=(x, 0.0, 0.0), rays=RAYS, now_sec=now, **more)
    say(0.0, 0.0, ranges)
    if ask:
        say(0.5, 0.0, ranges, update_stats=False)
    assert say(0.1, -0.30, np.zeros(360)).v < 0.0


def test_a_robot_that_stands_between_two_stray_returns_gets_away():
    """Seen twice, ahead and behind, in open space: the filter must not hold the robot for good."""
    s = shield()
    for _ in range(2):
        scan_of(s, {0: 0.12, 180: 0.14})
    for _ in range(32):
        scan_of(s, {90: 2.0})
    assert len(s._near_places) == 0


def test_a_robot_between_two_who_have_passed_gets_away():
    """Two beams on each side saw something at 12.5 cm in one scan. The LiDAR would see it there if it still stood."""
    s = shield()
    scan_of(s, {89: 0.125, 90: 0.125, 269: 0.125, 270: 0.125, **WALL})
    for _ in range(32):
        scan_of(s, WALL)
    assert len(s._near_places) == 0


@pytest.mark.parametrize('jump', [
    (1.0, 0.5, 0.2), (0.15, 0.0, 0.0), (-0.2, 0.0, 0.0), (0.0, 0.0, 3.0), (0.0, 0.0, 0.4)])
def test_the_odometry_may_start_anew_between_two_scans(jump):
    """The robot stands. Its odometry jumps, and until the next scan, 0.2 s later, the last one is asked again."""
    s, last = shield(), np.zeros(360)
    last[:2] = 0.12
    was = scan_of(s, {0: 0.12, 1: 0.12})
    for k in range(40):
        old = k < 2
        now = s._bc_static_points(jump[2], last if old else np.zeros(360), 0.0, STEP, None,
                                  (0.0, 0.0, 0.0) if old else jump, True, math.cos(jump[2]),
                                  math.sin(jump[2]), jump[0], jump[1], RAYS)
        assert now[-2:] == pytest.approx(was, abs=1e-9), k


def test_the_memory_has_an_end_and_keeps_the_nearest():
    s, far = shield(), np.linspace(0.12, 0.45, 500)
    s._near_places = np.column_stack((far * np.cos(9.0 * far), far * np.sin(9.0 * far), np.full(500, 6.0),
                                      np.zeros((500, 3)), np.ones(500)))[::-1].copy()
    scan_of(s, {})
    assert len(s._near_places) == 300 and np.hypot(*s._near_places[:, :2].T).max() < far[301]


def test_after_a_pause_a_drive_is_not_taken_for_a_jump():
    """0.6 s without odometry, and the robot is 0.3 m further on: what stood ahead then is behind it now."""
    s, ranges = shield(), np.zeros(360)
    ranges[:2] = 0.12

    def ask(now, x, r):
        return s.filter(0.1, 0.0, x, 0.0, 0.0, dt=0.1, scan_ranges=r, angle_min=0.0, angle_increment=STEP,
                        scan_pose=(x, 0.0, 0.0), rays=RAYS, now_sec=now)
    ask(0.0, 0.0, ranges)
    place = s._near_places[:, :2].copy()
    for pause in (lambda: None, lambda: ask(0.5, math.nan, np.zeros(360))):
        pause()
        ask(0.6, 0.3, np.zeros(360))
        assert s._near_places[:, :2] == pytest.approx(place)


def test_the_same_scan_again_adds_nothing():
    """The filter runs twice as often as the LiDAR. Also a return nearer than 0.12 m, which counts as 0.12 m."""
    s, ranges = shield(), np.zeros(360)
    ranges[:60] = 0.05
    for k in range(9):
        s._bc_static_points(0.0, ranges, 0.0, STEP, None, (0.0, 0.0, 0.0), True, 1.0, 0.0, 0.004 * k, 0.0, RAYS)
        assert len(s._near_places) == 60 and (s._near_places[:, 3] == 0.0).all(), k


@pytest.mark.parametrize('real', [True, False])
def test_the_controller_gives_the_filter_the_beams_of_the_map(ros, real):
    """One place in the program knows where the LiDAR sits. In the simulation nothing changes: no beams are given."""
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from disaster_recovery.recovery_controller import RecoveryController
    ros.init(args=['--ros-args'] + (['--params-file', CONFIG] if real else []) + [
        '-p', 'enable_cbf_safety_shield:=true', '-p', 'enable_dynamic_tracker:=true'])     # as the launch file does
    node = RecoveryController()
    try:
        asked = {}
        s: Any = node.cbf_shield
        inner = s.filter
        s.filter = lambda **kw: asked.update(kw) or inner(**kw)
        odom, scan = Odometry(), LaserScan()
        odom.pose.pose.orientation.w = 1.0
        scan.angle_increment, scan.range_min, scan.range_max = STEP, 0.12, 3.5
        scan.ranges = [1.0] * 360
        node.cb_odometry(odom)
        node.cb_scan(scan)
        node._apply_cbf_safety_shield(0.1, 0.0)
        if real:
            assert (s.l_f, s.l_r, s.lidar_offset_x, s.lidar_offset_y) == (0.060, 0.020, X0, Y0)
            assert asked['scan_pose'] == (0.0, 0.0, 0.0)
            assert np.degrees(asked['rays'][0][0]) == pytest.approx(2.6, abs=1e-4)
            assert (asked['rays'][1][0], asked['rays'][2][0]) == (X0, Y0)
        else:
            assert asked['rays'] is None and (s.l_f, s.l_r, s.lidar_offset_x) == (0.020, 0.060, -0.032)
    finally:
        node.destroy_node()


def test_a_scan_match_moves_the_near_places_of_the_filter_too(ros):
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from disaster_recovery.recovery_controller import RecoveryController
    ros.init(args=['--ros-args', '--params-file', CONFIG, '-p', 'enable_cbf_safety_shield:=true'])
    node = RecoveryController()
    try:
        odom, scan = Odometry(), LaserScan()
        odom.pose.pose.orientation.w = 1.0
        scan.angle_increment, scan.range_min, scan.range_max = STEP, 0.12, 3.5
        a = np.arange(360) * STEP
        with np.errstate(divide='ignore'):                          # a room of 3 x 2 m, the robot not in its middle
            walls = np.minimum(np.where(np.cos(a) > 0, 1.8, 1.2) / np.abs(np.cos(a)),
                               np.where(np.sin(a) > 0, 1.1, 0.9) / np.abs(np.sin(a)))
        scan.ranges = [float(r) for r in walls]
        node.cb_odometry(odom)
        node.cb_scan(scan)
        node._register_start_pose()
        start: Any = node.start_pose
        node.active_target_wp = start
        x, y, yaw = start.scan_pose
        start.scan_pose = x - 0.06, y, yaw                          # so the wheels were 6 cm wrong
        shield: Any = node.cbf_shield
        shield._near_places = np.array([[0.20, 0.03, 6.0, 0.0, 0.0, 0.0, 1.0]])
        scan.header.stamp.nanosec = 200000000
        node.cb_scan(scan)
        node.perform_scan_matching_correction()
        assert node.corr_x < -0.02
        c, sn = math.cos(node.corr_th), math.sin(node.corr_th)
        assert shield._near_places[0, :2] == pytest.approx(
            (node.corr_x + c * 0.20 - sn * 0.03, node.corr_y + sn * 0.20 + c * 0.03))
    finally:
        node.destroy_node()


@pytest.mark.parametrize('changes', [[], ['cbf_front_offset_m:=0.020', 'cbf_rear_offset_m:=0.060',
                                          'pre_disconnect_scan_offset_x_m:=-0.032'],
                                         ['cbf_front_offset_m:=0.020', 'cbf_rear_offset_m:=0.060',
                                          'pre_disconnect_scan_offset_x_m:=-0.032', 'lidar_offset_y_m:=0.0',
                                          'lidar_yaw_deg:=0.0', 'cbf_circle_radius_m:=0.125']])
def test_the_filter_that_is_proven_for_the_model_does_not_start_on_the_real_body(ros, changes):
    from disaster_recovery.recovery_controller import RecoveryController
    ros.init(args=['--ros-args', '--params-file', CONFIG, '-p', 'enable_variable_robust_cbf:=true'] + [
        q for change in changes for q in ('-p', change)])
    with pytest.raises(ValueError, match='simulated body'):
        RecoveryController()


WHEEL_FIRST = ['--ros-args', '--params-file', CONFIG, '-p', 'cbf_front_offset_m:=0.020',
               '-p', 'cbf_rear_offset_m:=0.060', '-p', 'pre_disconnect_scan_offset_x_m:=-0.032',
               '-p', 'lidar_offset_y_m:=0.0', '-p', 'lidar_yaw_deg:=0.0']


def test_real_wheel_first_profile_still_refuses_the_simulation_only_filter(ros):
    from disaster_recovery.recovery_controller import RecoveryController
    ros.init(args=WHEEL_FIRST + ['-p', 'enable_variable_robust_cbf:=true'])
    with pytest.raises(ValueError, match='simulated body'):
        RecoveryController()


def test_wheel_first_scan_without_odometry_history_keeps_real_beam_origins(ros):
    from disaster_recovery.recovery_controller import RecoveryController
    from sensor_msgs.msg import LaserScan
    ros.init(args=WHEEL_FIRST + ['-p', 'enable_cbf_safety_shield:=true'])
    node = RecoveryController()
    try:
        scan = LaserScan()
        scan.angle_increment, scan.time_increment = STEP, 0.2 / 360
        scan.range_min, scan.range_max = 0.12, 3.5
        scan.ranges = [0.15] + [1.0] * 359
        node.cb_scan(scan)
        rays = node._tracker_rays()
        assert rays is not None
        assert all(len(a) == 360 for a in rays)
        assert np.all(rays[1] == -0.032) and np.all(rays[2] == 0.0)
    finally:
        node.destroy_node()
