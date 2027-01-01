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
    # Only two centred crops justify carrying the stop into the retreat.
    p = (-.04, 0., 0.)
    assert math.isinf(m.front_limit(9., p, .158, guard_retreat=False))
    assert m.front_limit(9., p, .158) == (0. if count == 2 else math.inf)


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


@pytest.mark.parametrize('extra', [False, True])
def test_a_later_measured_foot_cannot_restart_the_braking_distance(extra):
    m = LowBoxMemory()
    first = (.187, .08, -.07, .94, False)
    later = (.177, .08, -.07, .94, False)
    assert observe(m, 1., first)
    assert observe(m, 1.05, pose=(.005, 0., 0.))
    if extra:
        assert observe(m, 1.1, later, pose=(.008, 0., 0.))
    m.prune(1.14, (.008, 0.), True)
    assert not m.discs(ORIGIN)
    m.prune(1.24, (.012, 0.), True)
    assert len(m.discs(ORIGIN)) == 1
    assert m.front_limit(1.8, (.05, 0., 0.), .118) == 0.


def _slow_before_crop(*, depth=.24, score=.85, left=.08, right=-.07, yaw=0.,
                      shift=.045, drift=0., elapsed=.3, reverse=.03,
                      double=True, returning=True, reset=False, crop_score=.93):
    m = LowBoxMemory()
    face = (depth, left, right, score, False)
    crop = (.169, .077, -.069, crop_score, True)
    assert observe(m, 1., face)
    m.prune(1.04, (0., 0.), returning)
    assert observe(m, 1.05)
    if reset:
        m.reset()
    t = 1.+elapsed
    assert observe(m, t, crop, pose=(shift, drift, yaw))
    if double:
        assert observe(m, t+.06, crop, pose=(shift+.003, drift, yaw))
    m.prune(t+.1, (shift+.004, drift), True)
    assert not m.discs(ORIGIN)
    for k in range(1, 8):
        assert observe(m, t+.1+k*.05, pose=(shift+.004, drift, yaw))
    m.prune(t+.6, (shift+.004, drift), True)
    assert not m.planning_discs(ORIGIN, .118)
    m.prune(t+.9, (shift-reverse, drift), True)
    m.prune(t+1.5, (shift-reverse, drift), True)
    return m


def test_reentry_uses_motion_since_measured_slowdown_when_too_little_coast_is_left():
    m = _slow_before_crop()
    assert not m.discs(ORIGIN)  # No position inferred from the bottom edge.
    (x, y, radius), = m.planning_discs(ORIGIN, .118)
    assert x-radius == pytest.approx(.045+.004+.118)
    assert y == pytest.approx(0.)
    assert m.front_limit(3., (.05, 0., 0.), .118) == 0.
    m.prune(3.1, (.05, 0.), False)
    assert not m.planning_discs(ORIGIN, .118)


@pytest.mark.parametrize('change', [
    {'depth': .30}, {'depth': .26, 'shift': .02}, {'score': .77},
    {'left': -.01}, {'right': .01}, {'yaw': .35}, {'drift': .12},
    {'depth': .18, 'shift': .004}, {'elapsed': .6}, {'reverse': .01},
    {'double': False}, {'returning': False}, {'reset': True}, {'crop_score': .77},
])
def test_reentry_needs_a_recent_aligned_approach_and_a_confirmed_stop(change):
    m = _slow_before_crop(**change)
    assert not m.planning_discs(ORIGIN, .118)


def _approach_with_hint(reason, turn=0.):
    m = LowBoxMemory()
    m.prune(.9, (0., 0.), reason != 'manual')
    far = (.82, .1, -.1, .86, False)
    if reason == 'side':
        far = (.82, .24, .02, .95, False)
    if reason != 'no_face':
        assert observe(m, 1., far, pose=(0., 0., turn))
    for i in range(1, 60):
        t = 1.+.05*i
        x = i*.01
        if reason == 'gap' and 8 < i < 21:
            continue
        if i == 39:
            if reason == 'reset':
                m.reset()
            if reason == 'return':
                m.prune(t-.01, (x, 0.), False)
            if reason == 'clock':
                m.prune(1., (0., 0.), True)
        if reason == 'crop' and i == 29:
            assert observe(m, t, (.165, .07, -.07, .86, True), pose=(x, 0., turn))
        else:
            assert observe(m, t, pose=(x*math.cos(turn), x*math.sin(turn), turn))
        m.prune(t+.04, (x*math.cos(turn), x*math.sin(turn)), reason != 'manual')
    assert not m.discs(ORIGIN)
    assert m.front_limit(4., ORIGIN, .118) == (0. if reason == 'crop' else math.inf)
    x = .60 if reason != 'stationary' else .0
    p = (x*math.cos(turn), x*math.sin(turn)+(.18 if reason=='drift' else 0.),
         turn+(.55 if reason=='turned' else 0.))
    hint = [.22, .105, -.105, .79, False]
    if reason == 'different':
        hint[0] = .34
    if reason == 'cut':
        hint[-1] = True
    if reason == 'weak':
        hint[3] = .63
    d = dict(stamp=4., boxes=[], floor_hint=hint, uncertain=(reason=='uncertain'))
    assert m.observe(json.dumps(d), 4.04, [(4., *p)])
    return m, p


@pytest.mark.parametrize('turn', [0., 1.3, -3.13])
def test_match_a_close_hint_to_a_measured_face_in_raw_odometry(turn):
    m, p = _approach_with_hint('match', turn)
    (x, y, r), = m.discs(p)
    assert .28 < x < .34 and abs(y) < 1.e-6 and r > .1
    assert m.front_limit(4.5, p, .118) < .15


@pytest.mark.parametrize('reason', [
    'no_face', 'side', 'gap', 'reset', 'return', 'clock', 'manual', 'crop',
    'stationary', 'drift', 'turned', 'different', 'cut', 'weak', 'uncertain',
])
def test_unconfirmed_hint_alone_does_not_stop_or_map_a_box(reason):
    m, p = _approach_with_hint(reason)
    assert not m.discs(p)
    expected = {'uncertain': .06, 'crop': 0.}.get(reason, math.inf)
    assert m.front_limit(4.1, p, .118) == expected

@pytest.mark.parametrize('reason', ['gap_at_odometry', 'jump', 'side_jump', 'reversal',
                                    'invalid_hint', 'unrelated_hint', 'hold_and_jump'])
def test_no_link_through_an_odometry_or_detection_discontinuity(reason):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.82, .105, -.105, .88, False))
    for i in range(1, 61):
        t = 1.+i*.05
        x, y = i*.01, 0.
        if reason == 'hold_and_jump' and i < 60:
            x = 0.
        if reason == 'jump' and 26 <= i < 30:
            x = .26
        if reason == 'side_jump' and 26 <= i < 30:
            y = .15
        if reason == 'reversal' and i == 29:
            x = .24
        if i == 33 and reason == 'gap_at_odometry':
            assert not m.observe(json.dumps(dict(stamp=t, boxes=[])), t+.04, [])
            continue
        hint = [.22, .105, -.105, .79, False] if i == 60 else None
        if reason == 'invalid_hint' and i == 60:
            hint[3] = 10**400
        if reason == 'unrelated_hint' and i == 41:
            hint = [.18, .105, -.105, .79, False]
        msg = json.dumps(dict(stamp=t, boxes=[], floor_hint=hint))
        assert m.observe(msg, t+.04, [(t, x, y, 0.)])
    assert not m.discs((.6, 0., 0.))
    assert m.front_limit(4.10, (.6, 0., 0.), .118) == math.inf

@pytest.mark.parametrize('modes,extra,expected', [
    ((True, True, True), True, True),
    ((False, True, True), True, False),
    ((True, False, True), True, False),
    ((True, None, True), True, False),
    ((True, True, False), True, False),
    ((False, False, False), True, False),
    ((False, True, True), False, True),
])
def test_brake_origin_preservation_cannot_bridge_a_manual_or_gas_transition(modes, extra, expected):
    m = LowBoxMemory()
    for i, mode in enumerate(modes):
        t, x = 1.+i*.10, i*.004
        rows = [[.187-x, .08, -.07, .94, False]] if i == 0 or (i == 2 and extra) else []
        if mode is None:
            assert observe(m, t-.05, pose=(x-.002, 0., 0.))
            m.prune(t, (x, 0.), False)
            continue
        msg = json.dumps(dict(stamp=t, boxes=rows))
        assert m.observe(msg, t+.04, [(t, x, 0., 0.)], use_return_evidence=mode)
    m.prune(1.34, (.012, 0.), True)
    assert bool(m.discs(ORIGIN)) == expected


def test_a_normal_pair_at_handover_still_marks_a_box():
    m = LowBoxMemory()
    assert observe(m, 1., FACE)
    m.prune(1.1, (0., 0.), False)
    assert observe(m, 1.2, FACE)
    assert len(m.discs(ORIGIN)) == 1

@pytest.mark.parametrize('gap', ['turn', 'reverse', 'ambiguous', 'continuous'])
def test_link_checks_all_available_odometry_between_camera_exposures(gap):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.52, .10, -.10, .86, False))
    hist = [(1., 0., 0., 0.)]
    for i in range(1, 61):
        t = 1.+.05*i
        x, yaw = .005*i, 0.
        if gap == 'turn':
            yaw = max(0., .165-.016*abs(i-30))
        if gap == 'reverse' and 28 <= i <= 34:
            # Reverse 12 mm, then resume. Looking only at i=28 and
            # i=32 would show a net forward displacement of 8 mm.
            x = (.140, .134, .128, .138, .148, .159, .170)[i-28]
        hist.append((t, x, 0., yaw))
        if 28 < i < 32:
            continue
        obj = dict(stamp=t, boxes=[])
        if gap == 'ambiguous' and i == 32:
            obj['floor_ambiguous'] = True
        if i == 60:
            obj['floor_hint'] = [.22, .105, -.105, .79, False]
        assert m.observe(json.dumps(obj), t+.04, hist)
    assert bool(m.discs((.30, 0., 0.))) == (gap == 'continuous')


@pytest.mark.parametrize('delay', [.035, .11, .24])
def test_braking_then_crop_is_matched_by_exposure_time_even_across_ticks(delay):
    m = LowBoxMemory()
    def progress(t):
        initial = .035*min(1., max(0., (t-1.)/.4))
        coast = .004*min(1., max(0., (t-1.4)/.1))
        retreat = .034*min(1., max(0., (t-2.)/.4))
        return initial + coast - retreat

    events = [(1.+i*.05+delay, i) for i in range(47)]
    events.extend((.97+i*.1, -1) for i in range(25))
    for now, i in sorted(events):
        if i == -1:
            m.prune(now, (progress(now), 0.), True)
            continue
        t = 1.+i*.05
        rows = [(.24, .08, -.07, .85, False)] if i == 0 else []
        if i in (8, 9):
            rows = [(.169, .077, -.069, .93, True)]
        assert observe(m, t, *rows, pose=(progress(t), 0., 0.), delay=delay)
    assert not m.discs(ORIGIN)
    assert len(m.planning_discs(ORIGIN, .118)) == 1


@pytest.mark.parametrize('first_hint,expect', [(.36, True), (.23, False)])
def test_only_a_consistent_early_hint_can_wait_for_enough_displacement(first_hint, expect):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.45, .10, -.10, .88, False))
    for i in range(1, 16):
        t, x = 1.+i*.05, .01*i
        hint = None
        if i in (9, 15):
            hint = [first_hint if i == 9 else .30, .10, -.10, .80, False]
        payload = json.dumps(dict(stamp=t, boxes=[], floor_hint=hint))
        assert m.observe(payload, t+.04, [(t, x, 0., 0.)])
        m.prune(t+.04, (x, 0.), True)
        if i < 15:
            assert not m.discs(ORIGIN)
            assert math.isinf(m.front_limit(t+.04, (x, 0., 0.), .118))
    assert bool(m.discs(ORIGIN)) == expect


def test_a_high_rate_odometry_jump_cannot_spend_the_tolerance_on_every_sample():
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.52, .10, -.10, .88, False))
    for i in range(1, 11):
        assert observe(m, 1.+.1*i)
    history = [(2.+i*.02, .024*i, 0., 0.) for i in range(11)]
    for i in (5, 10):
        hint = [.28, .10, -.10, .81, False] if i == 10 else None
        t = history[i][0]
        assert m.observe(json.dumps(dict(stamp=t, boxes=[], floor_hint=hint)),
                         t+.04, history[:i+1])
    assert not m.discs(ORIGIN)


def test_a_second_consistent_measurement_just_outside_the_crop_keeps_braking_progress():
    m = LowBoxMemory()
    assert observe(m, 1., (.26, .08, -.08, .94, False))
    for i in range(1, 6):
        assert observe(m, 1.+.05*i, pose=(.008*i, 0., 0.))
    assert observe(m, 1.28, (.215, .08, -.08, .94, False), pose=(.045, 0., 0.))
    assert not m.discs(ORIGIN)
    m.prune(1.36, (.051, 0.), True)
    assert len(m.discs(ORIGIN)) == 1


def test_odometry_discontinuities_do_not_establish_an_obstacle_or_braking_lane():
    m = LowBoxMemory()
    assert observe(m, 1., (.24, .08, -.08, .94, False))
    m.prune(1.2, (1., 0.), True)
    assert not m.discs(ORIGIN)
    assert not _slow_before_crop(shift=3.).planning_discs((3., 0., 0.), .118)


def test_no_forward_gap_between_retreat_and_planning_without_a_floor_distance():
    m = _cropped_approach()
    p = (-.027, 0., .0)
    for i in range(5):
        t = 1.74+.10*i
        m.prune(t, p, True)
        assert not m.planning_discs(p, .118)
        assert m.front_limit(t, p, .118) == 0.
        assert math.isinf(m.front_limit(t, (*p[:2], math.pi), .118))
        assert math.isinf(m.front_limit(t, p, .118, guard_retreat=False))
    m.prune(2.24, p, True)
    assert 0. < m.front_limit(2.24, p, .118) < .10


# A missed exposure still interrupts the normal pair rule. A separate
# corroboration requires motion into the camera's near blind region.
def _intermittent_face(change='', yaw=0.):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), returning=True)
    first = [.23, .10, -.10, .85, False]
    second = [.205, .088, -.09, .87, False]
    if change == 'side':
        first[1:3] = [.18, .01]
    if change == 'weak':
        first[3] = .8
    if change == 'different':
        second[0] = .14
    if change == 'not_close':
        first[0], second[0] = .26, .24
    if change == 'lateral':
        second[1:3] = [.18, -.01]
    if change == 'narrow':
        second[1:3] = [.04, -.05]
    assert observe(m, 1., first, pose=(0., 0., yaw))
    steps = 7 if change == 'late' else 3
    for i in range(1, steps+1):
        dist = .007*i
        angle = yaw
        rows = []
        t = 1.+.05*i
        if change == 'still':
            dist = 0.
        if change == 'reverse':
            dist = -.006*i
        if change == 'jump' and i == 1:
            dist = .15
        if change == 'turn' and i == 2:
            angle += .23
        if change == 'missing' and i < steps:
            continue
        if change == 'reset':
            m.reset()
        if change == 'multiple' and i == 1:
            rows = [FACE, FACE]
        if i == steps:
            rows = [second]
        pose = (math.cos(yaw)*dist, math.sin(yaw)*dist, math.remainder(angle, 2*math.pi))
        msg = dict(stamp=t, boxes=rows, uncertain=(i == 1 and change == 'uncertain'),
                   floor_ambiguous=(i == 1 and change == 'ambiguous'))
        if change == 'missing':
            t += .2
            msg['stamp'] = t
        assert m.observe(json.dumps(msg), t+.04, [(t, *pose)],
                         use_return_evidence=not (change == 'handover' and i == 1))
        m.prune(t+.04, pose, change != 'manual')
    return m, pose


@pytest.mark.parametrize('yaw', [0., -1.2, math.pi, -2.75])
def test_consistent_near_faces_after_misses_survive_braking(yaw):
    m, pose = _intermittent_face(yaw=yaw)
    (x, y, r), = m.discs(pose)
    assert .24 < x < .31 and abs(y) < .015 and r >= .10
    # The timer for the second slow measurement has expired.
    for i in range(8):
        assert observe(m, 1.2+.05*i, pose=pose)
    m.prune(1.7, pose, True)
    assert len(m.discs(pose)) == 1
    assert m.front_limit(1.7, pose, .118) < .13


@pytest.mark.parametrize('change', [
    'side', 'weak', 'different', 'not_close', 'lateral', 'narrow', 'still',
    'reverse', 'jump', 'turn', 'missing', 'reset', 'late', 'multiple',
    'uncertain', 'ambiguous', 'handover', 'manual',
])
def test_separated_frames_need_consistent_forward_motion_and_two_measured_faces(change):
    m, pose = _intermittent_face(change)
    assert not m.discs(pose)


def _distant_then_hidden(change='', yaw=.0):
    m = LowBoxMemory()
    m.prune(.96, (0., 0.), True)
    face = [.53, .15, -.15, .88, False]
    crop = [.17, .092, -.08, .86, True]
    if change == 'still_far':
        face[0] = .90
    if change == 'past':
        face[0] = .42
    if change == 'side':
        face[1:3] = [.26, -.02]
    if change == 'low_score':
        crop[3] = .70
    if change == 'off_axis':
        crop[1:3] = [.17, .01]
    if change == 'crop_only':
        face = None

    def at(x):
        return (x*math.cos(yaw), x*math.sin(yaw), yaw)

    if face:
        assert observe(m, 1., face, pose=at(0.))
    for i in range(1, 36):
        t = 1.+i*.05
        if change == 'gap' and 5 <= i <= 12:
            continue
        x = .01*i
        if change == 'backtrack' and i == 17:
            x -= .025
        p = at(x)
        if change == 'turn' and i == 18:
            p = (*p[:2], yaw+.2)
        boxes = [crop] if i == 35 else []
        assert m.observe(json.dumps(dict(stamp=t, boxes=boxes)), t+.04, [(t, *p)],
                         use_return_evidence=not (change == 'gas' and i == 23))
        m.prune(t+.04, p, True)
    end = .38
    for i in range(1, 11):
        t = 2.75+.05*i
        p = at(min(.35+i*.008, end))
        assert observe(m, t, pose=p)
        m.prune(t+.04, p, True)
    assert not m.discs(p)
    for i in range(1, 10):
        m.prune(3.3+.1*i, at(max(.32, end-i*.008)), True)
    m.prune(5., at(.32), True)
    return m, at(.32)


@pytest.mark.parametrize('yaw', [0., -1.4, math.pi])
def test_single_crop_after_a_consistent_approach_protects_lane_not_fake_depth(yaw):
    m, p = _distant_then_hidden(yaw=yaw)
    assert not m.discs(p)
    (x, y, r), = m.planning_discs(p, .118)
    assert x-r == pytest.approx(.118+.06)
    assert y == pytest.approx(0.)


@pytest.mark.parametrize('change', [
    'crop_only', 'still_far', 'past', 'low_score', 'off_axis', 'side',
    'backtrack', 'turn', 'gap', 'gas',
])
def test_one_crop_cannot_protect_an_unrelated_lane(change):
    m, p = _distant_then_hidden(change)
    assert not m.discs(p)
    assert not m.planning_discs(p, .118)


def _partial_view(memory, *, distance=.53, interim=0., crop_depth=.17):
    memory.prune(.95, (0., 0.), True)
    assert observe(memory, 1., (distance, .15, -.15, .88, False))
    for i in range(1, 36):
        t, x = 1.+i*.05, i*.01
        rows = []
        if interim and abs(x+interim-distance) < .001:
            rows = [(interim, .13, -.11, .86, False)]
        if i == 35:
            rows = [(crop_depth, .09, -.08, .86, True)]
        assert observe(memory, t, *rows, pose=(x, 0., 0.))
        memory.prune(t+.04, (x, 0.), True)


@pytest.mark.parametrize('coast', [0., .006, .017])
def test_verified_approach_protects_a_crop_during_an_immediate_stop_and_loss(coast):
    m = LowBoxMemory()
    _partial_view(m)
    p = (.35+coast, 0., 0.)
    for i in range(1, 10):
        t = 2.75+.05*i
        if i < 7:
            assert observe(m, t, pose=p)
        m.prune(t+.04, p, True)
    assert not m.discs(p)
    assert m.front_limit(3.9, p, .118) == 0.


@pytest.mark.parametrize('when', ['during', 'after', 'callback'])
def test_manual_and_gas_cannot_inherit_a_projected_braking_lane(when):
    m = LowBoxMemory()
    _partial_view(m)
    m.prune(2.88, (.37, 0.), True)
    if when == 'callback':
        assert m.observe(json.dumps(dict(stamp=2.9, boxes=[])), 2.94,
                         [(2.9, .37, 0., 0.)], use_return_evidence=False)
    for i in range(1, 10):
        x = max(.32, .37-i*.007)
        t = 2.9+.1*i
        if when == 'callback':
            m.prune(t, (x, 0.), True)
        else:
            m.prune(t, (x, 0.), True, use_return_evidence=when == 'after')
    m.prune(4.5, (.32, 0.), True, use_return_evidence=False)
    assert not m.planning_discs((.32, 0., 0.), .118)
    assert math.isinf(m.front_limit(4.5, (.32, 0., 0.), .118, guard_retreat=False))


@pytest.mark.parametrize('depth', [.26, .35, .39])
def test_consistent_intermediate_view_does_not_erase_approach(depth):
    m = LowBoxMemory()
    _partial_view(m, interim=depth)
    m.prune(2.95, (.37, 0.), True)
    m.prune(3.7, (.32, 0.), True)
    m.prune(4.2, (.32, 0.), True)
    assert m.planning_discs((.32, 0., 0.), .118)


def test_a_crop_with_implausible_geometry_cannot_define_the_return_lane():
    m = LowBoxMemory()
    _partial_view(m, crop_depth=1.2)
    m.prune(2.95, (.37, 0.), True)
    m.prune(3.7, (.32, 0.), True)
    m.prune(4.2, (.32, 0.), True)
    assert not m.planning_discs((.32, 0., 0.), .118)


@pytest.mark.parametrize('side', [False, True])
def test_consistent_interrupted_observations_keep_progress_even_with_other_old_boxes(side):
    m = LowBoxMemory()
    m.prune(.5, (0., 0.), True)
    if side:
        for t in (.6, .7):
            assert observe(m, t, (.49, .5, .31, .94, False))
    for i, depth in enumerate([.235, None, .219, None, .21]):
        t = 1.+i*.05
        rows = [(depth, .10, -.09, .86, False)] if depth else []
        assert observe(m, t, *rows, pose=(.004*i, 0., 0.))
        m.prune(t+.04, (.004*i, 0.), True)
    assert len(m.discs(ORIGIN)) == 1+int(side)


@pytest.mark.parametrize('issue', ['jump', 'spin', 'depth', 'width', 'lateral'])
def test_new_association_rejects_short_pose_spikes_and_unrelated_fronts(issue):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    near = [.22, .09, -.09, .86, False]
    if issue == 'width':
        near[1:3] = [.25, -.25]
    assert observe(m, 1., near)
    assert observe(m, 1.05)
    hist = [(1.05, 0., 0., 0.), (1.099, .01, 0., 0.), (1.10, .01, 0., 0.)]
    face = [.20, .07, -.07, .86, False]
    if issue == 'jump':
        hist[-2] = (1.099, 0., 0., 0.)
        hist[-1] = (1.10, .019, 0., 0.)
    if issue == 'spin':
        hist[-1] = (1.10, .01, 0., .159)
    if issue == 'depth':
        face[0] = .26
        hist[-1] = (1.10, .011, 0., 0.)
    if issue == 'lateral':
        face[1:3] = [.20, -.01]
    data = json.dumps(dict(stamp=1.1, boxes=[face]))
    assert m.observe(data, 1.14, hist)
    assert not m.discs(ORIGIN)


def test_ambiguous_images_are_not_five_clear_views_of_a_held_crop():
    m = LowBoxMemory()
    for t in (1., 1.05):
        assert observe(m, t, (.17, .1, -.1, .95, True))
    for i in range(1, 9):
        t = 1.05+i*.05
        msg = json.dumps(dict(stamp=t, boxes=[], floor_ambiguous=True))
        assert m.observe(msg, t+.04, [(t, *ORIGIN)])
    assert m.front_limit(1.6, ORIGIN, .118) == 0.
    for i in range(5):
        assert observe(m, 1.7+.05*i)
    assert math.isinf(m.front_limit(2., ORIGIN, .118))


def test_discontinuous_steering_or_encoder_tick_cannot_move_the_braking_anchor():
    m = LowBoxMemory()
    for t in (1., 1.05):
        assert observe(m, t, (.17, .1, -.1, .95, True))
    m.prune(1.15, (.4, 0.), True)
    m.prune(1.4, (-.03, 0.), True)
    m.prune(2., (-.03, 0.), True)
    assert not m.planning_discs(ORIGIN, .118)


def test_a_recent_close_measurement_survives_expiry_of_an_older_pair():
    m = LowBoxMemory()
    m.prune(.9, (0., 0.), True)
    for i in range(9):
        t, x = 1.+.05*i, .007*i
        depth = {0: .25, 4: .22, 8: .19}.get(i)
        face = [(depth, .095, -.095, .85, False)] if depth else []
        assert observe(m, t, *face, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0.), True)
    assert len(m.discs(ORIGIN)) == 1


def test_a_diagonal_retreat_within_the_wheels_does_not_clear_the_braked_lane():
    m = LowBoxMemory()
    _partial_view(m)
    m.prune(2.95, (.37, 0.), True)
    for i in range(1, 9):
        m.prune(3.+.1*i, (.37-i*.006, .009*i), True)
    m.prune(4.5, (.322, .072), True)
    assert not m.discs(ORIGIN)
    assert m.planning_discs((.322, .072, 0.), .118)


@pytest.mark.parametrize('depth', [.245, .29, .345])
def test_far_match_outside_blind_zone_leaves_anchor_to_normal_pair(depth):
    """Do not lock in an older, more distant footprint one exposure early."""
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (depth+.20, .13, -.13, .86, False))
    for i in range(1, 20):
        assert observe(m, 1.+.05*i, pose=(.01*i, 0., 0.))
    assert observe(m, 2., (depth, .10, -.10, .86, False), pose=(.20, 0., 0.))
    assert not m.discs(ORIGIN)
    assert observe(m, 2.05, (depth-.025, .10, -.10, .88, False), pose=(.21, 0., 0.))
    (x, y, radius), = m.discs(ORIGIN)
    assert x == pytest.approx(.21+depth-.025+min(.11, .68*radius))
    assert y == pytest.approx(0.)


@pytest.mark.parametrize('width,confirmed', [(.18, True), (.48, False)])
def test_far_and_full_close_measurements_need_compatible_widths(width, confirmed):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.50, .10, -.10, .86, False))
    for i in range(1, 30):
        assert observe(m, 1.+.05*i, pose=(.01*i, 0., 0.))
    assert observe(m, 2.50, (.20, width/2, -width/2, .85, False), pose=(.30, 0., 0.))
    assert bool(m.discs(ORIGIN)) == confirmed


@pytest.mark.parametrize('middle,delay,expect', [
    ('measured', 3, True), ('measured', 6, False), ('absent', 3, False),
    ('too_early', 3, False), ('different', 3, False), ('low_hint', 3, False),
])
def test_a_far_view_needs_two_recent_consistent_edges_away_from_blind_zone(middle, delay, expect):
    m = LowBoxMemory()
    m.prune(.9, (0., 0.), True)
    assert observe(m, 1., (.53, .12, -.12, .89, False))
    for i in range(1, 26):
        t, x = 1.+.05*i, .01*i
        boxes, hint = [], None
        if i == (1 if middle == 'too_early' else 25-delay):
            if middle == 'too_early':
                t, x = 1.02, .004
            row = [.53-x, .12, -.12, .88, False]
            if middle == 'different':
                row[1:3] = [.19, -.05]
            if middle == 'low_hint':
                row[3] = .62
                hint = row
            elif middle != 'absent':
                boxes = [row]
        if i == 25:
            boxes = [[.28, .11, -.11, .89, False]]
        message = json.dumps(dict(stamp=t, boxes=boxes, floor_hint=hint))
        assert m.observe(message, t+.03, [(t, x, 0., 0.)])
        m.prune(t+.03, (x, 0.), True)
    assert bool(m.discs(ORIGIN)) == expect


@pytest.mark.parametrize('change', ['consistent', 'wrong_range', 'wrong_width', 'weak', 'cut', 'no_second'])
def test_a_weaker_view_cannot_replace_or_hide_a_valid_close_pair(change):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.23, .10, -.10, .85, False))
    hint = [.209, .09, -.09, .82, False]
    if change == 'wrong_range':
        hint[0] = .35
    if change == 'wrong_width':
        hint[1:3] = [.25, -.25]
    if change == 'weak':
        hint[3] = .60
    if change == 'cut':
        hint[4] = True
    message = json.dumps(dict(stamp=1.05, boxes=[], floor_hint=hint))
    assert m.observe(message, 1.09, [(1.05, .008, 0., 0.)])
    assert not m.discs(ORIGIN)
    if change != 'no_second':
        assert observe(m, 1.10, (.205, .088, -.09, .87, False), pose=(.016, 0., 0.))
    assert bool(m.discs(ORIGIN)) == (change == 'consistent')


@pytest.mark.parametrize('first', [False, True])
def test_expiry_of_a_far_view_does_not_consume_a_recent_braking_pair(first):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    for i in range(163):
        t, x = 1.+i*.05, .005*i
        depth = {0: 1.03 if first else None, 159: .235, 162: .21}.get(i)
        rows = [(depth, .095, -.095, .88, False)] if depth else []
        assert observe(m, t, *rows, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0.), True)
    assert len(m.discs(ORIGIN)) == 1


@pytest.mark.parametrize('when', ['before_reverse', 'after_reverse'])
def test_gas_does_not_inherit_a_route_only_slowdown(when):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    assert observe(m, 1., (.24, .09, -.09, .85, False))
    for i in range(1, 8):
        views = [(.169, .077, -.069, .93, True)] if i >= 6 else []
        x = min(.045, .0075*i)
        assert observe(m, 1.+.05*i, *views, pose=(x, 0., 0.))
    m.prune(1.40, (.049, 0.), True)
    for i in range(1, 8):
        assert observe(m, 1.4+i*.05, pose=(.049, 0., 0.))
    m.prune(1.8, (.049, 0.), True)
    assert m.front_limit(1.8, (.049, 0., 0.), .118) == 0.
    if when == 'before_reverse':
        m.prune(1.81, (.049, 0.), True, use_return_evidence=False)
        assert math.isinf(m.front_limit(1.81, (.049, 0., 0.), .118, guard_retreat=False))
    m.prune(2., (.015, 0.), True, use_return_evidence=when == 'after_reverse')
    m.prune(2.6, (.015, 0.), True, use_return_evidence=False)
    assert not m.planning_discs(ORIGIN, .118)


@pytest.mark.parametrize('handover', ['prune', 'camera', 'after_reveal', 'none'])
def test_single_crop_retreat_is_scoped_to_the_current_route(handover):
    m = LowBoxMemory()
    _partial_view(m)
    m.prune(2.95, (.325, 0.), True)
    if handover == 'prune':
        m.prune(2.96, (.325, 0.), True, use_return_evidence=False)
    message = json.dumps(dict(stamp=3., boxes=[[.198, .095, -.095, .86, False]]))
    assert m.observe(message, 3.04, [(3., .325, 0., 0.)], use_return_evidence=handover != 'camera')
    if handover == 'after_reveal':
        m.prune(3.05, (.325, 0.), True, use_return_evidence=False)
    assert observe(m, 3.08, pose=(.325, 0., 0.))
    assert bool(m.discs(ORIGIN)) == (handover == 'none')


@pytest.mark.parametrize('far_width', [.38, .16])
@pytest.mark.parametrize('next_reading', ['none', 'weak', 'full'])
def test_conflicting_far_width_cannot_promote_a_hint_or_swallow_a_new_pair(far_width, next_reading):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    width = .16 if far_width == .38 else .38
    for i in range(46):
        t, x = 1.+.05*i, min(.008*i, .24)
        row = [round(.45-x, 4), .5*width, -.5*width, .86, False]
        boxes, hint = [], None
        if i == 0:
            boxes = [[.45, .5*far_width, -.5*far_width, .86, False]]
        if i == 27:
            if next_reading == 'weak':
                hint = row[:3] + [.78, False]
            else:
                boxes = [row]
        if i == 30 and next_reading != 'none':
            boxes = [row]
        msg = json.dumps(dict(stamp=t, boxes=boxes, floor_hint=hint))
        assert m.observe(msg, t+.04, [(t, x, 0., 0.)])
        m.prune(t+.04, (x, 0.), True)
        if i < 30:
            assert not m.discs(ORIGIN)
    assert bool(m.discs(ORIGIN)) == (next_reading == 'full')


@pytest.mark.parametrize('problem', ['stopped', 'width', 'position', 'none'])
def test_two_nonadjacent_edges_need_a_consistent_moving_pair(problem):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    for i in range(40):
        t, x = 1.+.05*i, min(.008*i, .16)
        if i > 36 and problem != 'stopped':
            x += (i-36)*.008
        width = .225
        y = 0.
        if i in (36, 39):
            if problem == 'width':
                width = .16 if i == 36 else .40
            if problem == 'position':
                y = .035 if i == 36 else -.035
        depth = .474-x
        rows = [(depth, y+width/2, y-width/2, .86, False)] if i in (0, 36, 39) else []
        assert observe(m, t, *rows, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0.), True)
    assert bool(m.discs(ORIGIN)) == (problem == 'none')


@pytest.mark.parametrize('change', ['move', 'yaw'])
def test_same_time_odometry_replacement_cannot_confirm_motion(change):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    for i in range(3):
        t = 1.+.033*i
        pose = [1., 0., 0., 0.]
        if i == 2:
            pose[1] = .019
            if change == 'yaw':
                pose[0] += .06
        if change == 'yaw' and i:
            pose[3] = .04
        boxes = [[.224-i*.0095, .08, -.08, .86, False]] if i != 1 else []
        assert m.observe(json.dumps(dict(stamp=t, boxes=boxes)), t+.04, [pose])
        m.prune(t+.04, (pose[1], 0.), True)
    assert not m.discs(ORIGIN)


def test_two_distant_views_are_not_a_pair_of_close_measurements():
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    for i in range(26):
        t, x = 1.+.05*i, .01*i
        rows = [(round(.60-x, 4), .12, -.12, .87, False)] if i in (0, 20, 25) else []
        assert observe(m, t, *rows, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0.), True)
    assert not m.discs(ORIGIN)


@pytest.mark.parametrize('indices,expected', [
    ((0, 2, 6), True),    # last two frames are recent and separated by 14 mm
    ((0, 2, 4), True),    # first and last span enough travel together
    ((0, 2), False),      # two measurements but only 7 mm of travel
    ((0, 6), False),      # too far apart in time
])
def test_slow_approach_keeps_independent_close_exposures(indices, expected):
    m = LowBoxMemory()
    m.prune(.95, (0., 0.), True)
    for i in range(19):
        t, x = 1.+.05*i, .0035*min(i, 6)
        depth = .209 if i >= 4 else .223
        boxes = [(depth, .08, -.08, .85, False)] if i in indices else []
        assert observe(m, t, *boxes, pose=(x, 0., 0.))
        m.prune(t+.04, (x, 0.), True)
    assert bool(m.discs(ORIGIN)) == expected
