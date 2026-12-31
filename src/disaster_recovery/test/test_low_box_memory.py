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
