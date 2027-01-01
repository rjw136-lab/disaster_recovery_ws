"""Synthetic odometry and local camera messages. No live robot endpoints."""
import json
import math

import pytest

from disaster_recovery.low_box_memory import LowBoxMemory

FACE = (.52, .14, -.14, .94, False)
ORIGIN = (0., 0., 0.)


def observe(mem, t, *rows, pose=ORIGIN, delay=.04):
    return mem.observe(json.dumps(dict(stamp=t, boxes=rows)), t + delay, [(t, *pose)])


def test_two_real_frames_not_two_reads_or_two_components_of_same_frame():
    m = LowBoxMemory()
    assert observe(m, 1., FACE, FACE)
    assert not m.discs(ORIGIN)
    assert not observe(m, 1., FACE)
    assert observe(m, 1.1, FACE)
    assert len(m.discs(ORIGIN)) == 1
    m.reset()
    assert not m.discs(ORIGIN)
    observe(m, 1., FACE)
    observe(m, 1.5, FACE)
    assert not m.discs(ORIGIN)


@pytest.mark.parametrize('data', ['{', '[]', '{"stamp":NaN,"boxes":[]}', '{"stamp":1,"boxes":42}',
                                   '{"stamp":1,"boxes":[[0.2,0,0,1,0]]}', '{"stamp":1,"boxes":[true]}'])
def test_malformed_input_cannot_create_a_hazard(data):
    m = LowBoxMemory()
    assert not m.observe(data, 1., [(1., *ORIGIN)])
    assert not m.discs(ORIGIN)


def test_stale_or_unplaceable_frames_and_out_of_order_messages_do_not_confirm():
    m = LowBoxMemory()
    assert not observe(m, 1., FACE, delay=.50)
    assert not observe(m, 1.1, FACE, delay=-.2)
    assert not m.observe(json.dumps(dict(stamp=1., boxes=[FACE])), 1.02, [(1.25, *ORIGIN)])
    assert not m.observe(json.dumps(dict(stamp=1., boxes=[FACE])), 1.02, [])
    assert observe(m, 1.4, FACE)
    assert not observe(m, 1.3, FACE)
    assert not m.discs(ORIGIN)


def test_world_placement_follows_camera_stamp_then_raw_odom_even_across_pi_wrap():
    m = LowBoxMemory()
    for t in (1., 1.1):
        history = [(t-.05, .99, 0., math.pi-.02), (t+.05, 1.01, 0., -math.pi+.02)]
        assert m.observe(json.dumps(dict(stamp=t, boxes=[FACE])), t+.06, history)
    x, y, r = m.discs((1., 0., 0.))[0]
    assert -.66 < x < -.52 and abs(y) < 1e-6 and .14 <= r < .21
    x2, y2, r2 = m.discs((.95, 0., math.pi/2))[0]
    assert x2 == pytest.approx(0, abs=1e-6) and y2 == pytest.approx(-x-.05)
    assert r2 == r


def test_one_truncated_frame_brakes_briefly_without_inventing_a_mapped_position():
    m = LowBoxMemory()
    observe(m, 1.1, (.19, .08, -.08, .9, True))
    assert not m.discs(ORIGIN)
    assert m.front_limit(1.16, ORIGIN, .158) == 0.
    assert math.isinf(m.front_limit(2., ORIGIN, .158))


def test_first_close_frame_can_brake_but_low_confidence_and_side_clutter_cannot():
    m = LowBoxMemory()
    observe(m, 1., (.19, .08, -.08, .1, False), (.24, .2, .17, .93, True))
    assert math.isinf(m.front_limit(1.05, ORIGIN, .158))
    observe(m, 1.1, (.20, .08, -.08, .92, False))
    assert m.front_limit(1.15, ORIGIN, .158) < .08
    assert not m.discs(ORIGIN)


def test_confirmed_near_box_survives_leaving_view_and_is_removed_after_leaving_area():
    m = LowBoxMemory()
    for t in (1., 1.1):
        observe(m, t, (.25, .12, -.12, .93, False))
    for i in range(20):
        observe(m, 1.2+i*.1)
    assert m.front_limit(4., (.06, 0., 0.), .158) == 0.
    assert math.isinf(m.front_limit(4., (0., 0., math.pi), .158))
    m.prune(4., (2.5, 0., 0.), returning=True)
    assert not m.discs(ORIGIN)


def test_manual_or_stale_far_memory_is_not_permanent():
    m = LowBoxMemory()
    for t in (1., 1.1):
        observe(m, t, FACE)
    m.prune(10., ORIGIN, returning=False)
    assert not m.discs(ORIGIN)


def test_empty_frame_breaks_confirmation_and_does_not_join_two_different_events():
    m = LowBoxMemory()
    observe(m, 1., FACE)
    observe(m, 1.066)
    observe(m, 1.133, FACE)
    assert not m.discs(ORIGIN)
    observe(m, 1.2, FACE)
    assert len(m.discs(ORIGIN)) == 1


def test_unplaceable_clipped_box_survives_camera_dropout_until_fresh_clear_view():
    m = LowBoxMemory()
    for t in (1., 1.07):
        observe(m, t, (.18, .14, -.16, .95, True))
    assert m.front_limit(2., ORIGIN, .158) == 0.
    assert not m.discs(ORIGIN)
    for i in range(6):
        observe(m, 2.1+.08*i)
    assert math.isinf(m.front_limit(2.7, ORIGIN, .158))


def test_entering_the_blind_region_after_one_strong_observation_cannot_release_the_brakes():
    m = LowBoxMemory()
    observe(m, 1., (.189, .086, -.079, .96, False))
    assert not m.discs(ORIGIN)
    for i, x in enumerate((.020, .036, .048, .056, .060, .060), 1):
        t = 1. + i*.1
        observe(m, t, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0., 0.), returning=True)
        assert m.front_limit(t+.04, (x, 0., 0.), .158) == 0.
    assert len(m.discs((.060, 0., 0.))) == 1


@pytest.mark.parametrize('count', [1, 2])
def test_braking_into_bottom_crop_does_not_clear_after_five_blank_frames(count):
    m = LowBoxMemory()
    for k in range(count):
        observe(m, 1. + k*.067, (.169, .077, -.069, .93, True), pose=(k*.012, 0., 0.))
    for i, x in enumerate((.021, .034, .045, .050, .053, .054, .054), 2):
        pose = (x, 0., 0.)
        t = 1. + i*.067
        observe(m, t, pose=pose)
        m.prune(t+.06, pose, returning=True)
    assert not m.discs(pose)  # no fictitious range from the cropped face
    assert m.front_limit(1.65, pose, .158) == 0.
    m.prune(8., pose, returning=True)
    assert m.front_limit(8., pose, .158) == 0.
    assert math.isinf(m.front_limit(8., (.054, 0., math.pi), .158))
    m.prune(9., (-.04, 0., 0.), returning=True)
    assert math.isinf(m.front_limit(9., (-.04, 0., 0.), .158))


def test_intermittent_clipped_faces_keep_the_first_braking_pose():
    m = LowBoxMemory()
    for i, x in enumerate((.020, .029, .037, .044, .050, .056, .060, .063, .065, .066, .066, .066)):
        pose = (x, 0., 0.)
        t = 1. + i*.05
        hits = [(.169, .077, -.069, .85, True)] if i in (0, 3, 6, 7) else []
        observe(m, t, *hits, pose=pose)
        m.prune(t+.06, pose, returning=True)
    for i in range(6):
        observe(m, 1.6+i*.05, pose=pose)
    m.prune(2., pose, returning=True)
    assert m.front_limit(2., pose, .158) == 0.
    m.reset()
    assert math.isinf(m.front_limit(2., pose, .158))


def test_one_near_frame_while_turning_in_place_does_not_confirm_an_obstacle():
    m = LowBoxMemory()
    observe(m, 1., (.189, .086, -.079, .96, False))
    for dt in (.1, .2, .3, .4, .5):
        m.prune(1.+dt, (0., 0., dt), returning=True)
    assert not m.discs(ORIGIN)
    assert math.isinf(m.front_limit(1.6, ORIGIN, .158))


@pytest.mark.parametrize('prior,delay,x,yaw,centre,expected', [
    (2, .10, -.008, .02, .213, True),
    (1, .10, -.008, .02, .213, False),
    (2, .35, -.008, .02, .213, False),
    (2, .10, -.008, 1.00, .213, False),
    (2, .10, -.008, .02, .500, False),
    (2, .10, .012, .02, .213, False),
])
def test_backing_up_reveals_foot_of_confirmed_crop(prior, delay, x, yaw, centre, expected):
    m = LowBoxMemory()
    for i in range(prior):
        observe(m, 1. - .05*(prior-i-1), (.169, .077, -.069, .91, True))
    assert not m.discs(ORIGIN)
    observe(m, 1.+delay/2, pose=(x/2, 0., yaw/2))
    observe(m, 1.+delay, (centre, .097, -.091, .87, False), pose=(x, 0., yaw))
    for j in range(8):
        observe(m, 1.+delay+.05*(j+1), pose=(-.05, 0., .18))
    discs = m.discs((x, 0., yaw))
    assert bool(discs) is expected
    if expected:
        assert discs[0][0]-min(.11, .68*discs[0][2]) == pytest.approx(centre)


def test_second_full_view_keeps_the_normal_two_frame_anchor_after_backing():
    m = LowBoxMemory()
    for t in (1., 1.05):
        observe(m, t, (.169, .077, -.069, .91, True))
    observe(m, 1.10, (.200, .1, -.10, .92, False), pose=(-.004, 0., 0.))
    observe(m, 1.15, (.224, .1, -.10, .95, False), pose=(-.008, 0., 0.))
    (x, _, r), = m.discs((-.008, 0., 0.))
    assert x-min(.11, .68*r) == pytest.approx(.224)


def test_uncorroborated_bottom_pattern_slows_without_creating_a_position_or_clearing_a_hold():
    m = LowBoxMemory()
    def ambiguous(t):
        return m.observe(json.dumps(dict(stamp=t, boxes=[], uncertain=True)), t+.04, [(t, *ORIGIN)])
    assert ambiguous(1.)
    assert 0. < m.front_limit(1.05, ORIGIN, .118) < .10
    assert not m.discs(ORIGIN)
    assert math.isinf(m.front_limit(1.5, ORIGIN, .118))
    for t in [2., 2.05]:
        observe(m, t, (.169, .077, -.069, .95, True))
    for i in range(12):
        assert ambiguous(2.1+i*.05)
    assert m.front_limit(2.8, ORIGIN, .118) == 0.
    for i in range(5):
        observe(m, 3.+i*.05)
    assert math.isinf(m.front_limit(3.3, ORIGIN, .118))


_NEAR_CROP = (.168, .08, -.07, .90, True)
_NEAR_FACE = (.202, .09, -.08, .85, False)


def _brake_and_reverse(returning=True, coast=True):
    memory = LowBoxMemory()
    assert observe(memory, 1., _NEAR_CROP)
    for step in range(1, 11):
        t = 1. + step / 10
        pose = (.039 if coast else 0., 0., 0.)
        memory.prune(t, pose[:2], returning)
        assert observe(memory, t, pose=pose)
    assert not memory.discs(pose)
    if coast and returning:
        assert memory.front_limit(2.1, pose, .118) == 0.
    assert observe(memory, 2.2, _NEAR_CROP, pose=(-.006, 0., 0.))
    memory.prune(2.26, (-.025, 0.), returning)
    return memory


@pytest.mark.parametrize('blank_count', [3, 4, 5])
def test_short_reappearance_after_a_real_retreat_uses_the_measured_front(blank_count):
    memory = _brake_and_reverse()
    # 15 Hz. The next measurable front arrives 267–400 ms after the crop.
    for i in range(1, blank_count+1):
        assert observe(memory, 2.2 + i/15, pose=(-.006-.004*i, 0., i*.008))
    pose = (-.034, 0., .052)
    t = 2.2 + (blank_count+1)/15
    assert observe(memory, t, _NEAR_FACE, pose=pose)
    assert not memory.discs(pose)
    assert observe(memory, t+.07, pose=pose)
    (x, y, radius), = memory.discs(pose)
    assert x-min(.11, .68*radius) == pytest.approx(_NEAR_FACE[0])
    assert y == pytest.approx(.005)


def _observe_turn(memory, face=_NEAR_FACE, pose=(-.032, 0., .51),
                  start=2.90, crop=_NEAR_CROP):
    assert observe(memory, start, crop, pose=(-.032, 0., .345))
    assert observe(memory, start+.1, pose=(-.032, 0., .400))
    assert observe(memory, start+.2, pose=(-.032, 0., .455))
    assert observe(memory, start+.3, face, pose=pose)
    assert observe(memory, start+.4, pose=pose)
    return memory.discs(pose)


def test_turn_after_retreat_recovers_one_frame_of_measurable_floor_contact():
    memory = _brake_and_reverse()
    (x, _, radius), = _observe_turn(memory)
    assert x-min(.11, .68*radius) == pytest.approx(_NEAR_FACE[0])
    memory.reset()
    assert not memory.discs(ORIGIN)


@pytest.mark.parametrize('mode', [
    'manual', 'handover', 'no_coast', 'no_foot', 'reset', 'expired', 'side', 'turned_away',
    'jump', 'far', 'low_score', 'moving_forward', 'crop_off_axis', 'crop_low_score',
])
def test_unrelated_or_incomplete_observations_do_not_fix_a_position(mode):
    memory = _brake_and_reverse(returning=mode != 'manual', coast=mode != 'no_coast')
    if mode == 'reset':
        memory.reset()
    if mode == 'handover':
        memory.prune(2.5, (-.032, 0.), returning=False)
    if mode == 'no_foot':
        pose = (-.032, 0., .1)
        for i in range(30):
            assert observe(memory, 3.+i*.07, pose=pose)
        assert math.isinf(memory.front_limit(5.1, pose, .118))
        assert not memory.discs(ORIGIN)
        return
    pose = {'turned_away': (-.032, 0., 1.6), 'jump': (-.112, 0., .51),
            'moving_forward': (-.010, 0., .51)}.get(mode, (-.032, 0., .51))
    face = {'side': (.205, .19, .12, .9, False), 'far': (.51, .1, -.08, .9, False),
            'low_score': (.2, .09, -.08, .68, False)}.get(mode, _NEAR_FACE)
    crop = {'crop_off_axis': (.169, .14, .01, .9, True),
            'crop_low_score': (.169, .08, -.07, .81, True)}.get(mode, _NEAR_CROP)
    assert not _observe_turn(memory, face, pose, start=5. if mode == 'expired' else 2.90, crop=crop)


def _cropped_approach(*, two=True, returning=True, score=.92, left=.08, right=-.07,
                      coast=.039, retreat=-.027):
    m = LowBoxMemory()
    crop = (.169, left, right, score, True)
    assert observe(m, 1., crop)
    if two:
        assert observe(m, 1.1, crop, pose=(.007, 0., 0.))
    for t, dx in [(1.2, coast), (1.4, coast), (1.5, .02 if coast > .02 else coast),
                  (1.6, 0.), (1.7, retreat)]:
        assert observe(m, t, pose=(dx, 0., 0.))
        m.prune(t+.04, (dx, 0.), returning)
    return m


def test_two_crops_and_actual_braking_protect_the_previous_path_without_a_range():
    m = _cropped_approach()
    p = (-.027, 0., .0)
    assert not m.discs(p)
    assert not m.planning_discs(p, .118)
    m.prune(2.3, p[:2], True)
    (x, y, r), = m.planning_discs(p, .118)
    assert x-r == pytest.approx(.039+.027+.118)
    assert y == pytest.approx(0.)
    assert not m.discs(p)
    assert 0. < m.front_limit(2.31, p, .118) < .10
    assert m.front_limit(2.31, (.04, 0., 0.), .118) == 0.
    assert math.isinf(m.front_limit(2.31, (.04, 0., math.pi), .118))
    (x, y, r), = m.planning_discs((-.027, .15, math.pi/2), .118)
    assert x == pytest.approx(-.15)
    assert y == pytest.approx(-(.039+.027+.118+r))


@pytest.mark.parametrize('change', [
    {'two': False}, {'returning': False}, {'score': .75}, {'left': -.01},
    {'right': .01}, {'coast': .004}, {'retreat': -.012}
])
def test_no_reentry_constraint_without_a_confirmed_braking_event(change):
    m = _cropped_approach(**change)
    p = (-.027, 0., 0.)
    m.prune(2.4, (change.get('retreat', -.027), 0.), True)
    assert not m.planning_discs(p, .118)


@pytest.mark.parametrize('reason', ['manual', 'away', 'reset', 'clock'])
def test_reentry_constraint_is_local_to_the_current_return(reason):
    m = _cropped_approach()
    p = (-.027, 0., 0.)
    m.prune(2.3, p[:2], True)
    assert m.planning_discs(p, .118)
    if reason == 'reset':
        m.reset()
    else:
        m.prune(.5 if reason == 'clock' else 2.4,
                (-1.9, 0.) if reason == 'away' else p[:2], reason != 'manual')
    assert not m.planning_discs(p, .118)


def test_measured_contact_takes_priority_over_the_braking_corridor():
    m = _cropped_approach()
    p = (-.027, 0., 0.)
    m.prune(2.3, p[:2], True)
    assert m.planning_discs(p, .118) and not m.discs(p)
    for t in (2.4, 2.5):
        assert observe(m, t, _NEAR_FACE, pose=p)
    assert len(m.discs(p)) == 1
    assert m.planning_discs(p, .118) == m.discs(p)


@pytest.mark.parametrize("angle", [-.4, .4])
def test_oblique_face_does_not_clear_the_other_half_of_the_braking_lane(angle):
    m = _cropped_approach()
    p = (-.027, 0., angle)
    m.prune(2.3, p[:2], True)
    (lane,) = m.planning_discs(p, .158)
    # A narrow patch of the front face is seen while turning after retreat.
    near = (.224, .101, -.030, .91, False) if angle < 0 else (.224, .030, -.101, .91, False)
    for t in (2.4, 2.5):
        assert observe(m, t, near, pose=p)
    (face,) = m.discs(p)
    offset = math.hypot(face[0] - lane[0], face[1] - lane[1])
    assert face[2] < offset < face[2] + lane[2]
    assert m.planning_discs(p, .158) == [face, lane]
    assert m.discs(p) == [face]
    turned = (-.02, .01, math.pi / 2)
    assert len(m.planning_discs(turned, .158)) == 2
    m.prune(2.55, turned[:2], False)
    assert m.planning_discs(turned, .158) == m.discs(turned)


def test_central_view_replaces_lane_even_when_the_measured_front_is_nearer():
    m = _cropped_approach()
    p = (-.027, 0., -.16)
    m.prune(2.3, p[:2], True)
    (lane,) = m.planning_discs(p, .158)
    for t in (2.4, 2.5):
        assert observe(m, t, (.177, .081, -.077, .94, False), pose=p)
    (face,) = m.discs(p)
    assert face[2] < math.hypot(face[0] - lane[0], face[1] - lane[1]) < face[2] + lane[2]
    assert m.planning_discs(p, .158) == [face]
