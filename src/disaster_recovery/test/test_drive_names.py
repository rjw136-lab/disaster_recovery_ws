"""Names and distances on the drawn view (#129): the right place, one name for one thing, nothing on a flat floor."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
FONTS = (p for d in ('/usr/share/fonts', '/usr/share/texmf') for p in sorted(Path(d).rglob('*.[to]t[fc]')))
FONT = str(next(FONTS, ''))
pytestmark = pytest.mark.skipif(not FONT, reason='no font on this computer')

from drive_names import Names, merge  # noqa: E402
from drive_types import Found  # noqa: E402

ROWS, COLS = 320, 240


def view(*boards, lying=()):
    """foot and standing of a photo: a floor from 0.3 m on, and boards (x, first column, last column, height).
    lying: boxes (x of the near end, x of the far end, y0, y1, height) whose upper side the camera sees."""
    v, u = np.mgrid[0:ROWS, 0:COLS].astype(float)
    down, left = (v - 159.5) / 265, -(u - 119.5) / 265
    x = np.where(down > 0.004, 0.11 / np.maximum(down, 0.004), 9.0)
    standing = down <= 0.004
    for far, first, last, high in boards:
        hit = (x > far) & (u >= first) & (u <= last) & (0.11 - far * down < high)
        x, standing = np.where(hit, far, x), standing | hit
    for near, far, y0, y1, high in lying:
        face = (x > near) & (left * near > y0) & (left * near < y1) & (0.11 - near * down < high)
        top = (0.11 - high) / np.maximum(down, 1e-6)
        upper = (x > top) & (top > near) & (top < far) & (left * top > y0) & (left * top < y1) & ~face
        x, standing = np.where(face, near, np.where(upper, top, x)), standing | face | upper
    return np.stack([x, left * x, np.maximum(0.11 - x * down, 0)], -1), standing


def top_row(far, high):
    return int(159.5 + 265 * (0.11 - high) / far) - 1


def found(name, first, last, score=0.9, top=0, bottom=ROWS - 1):
    return Found(name, score, (first, top, last, bottom), None)


@pytest.fixture
def names():
    return Names(FONT)


def written(names, robot=(0.0, 0.0, 0.0), now=0.0):
    ahead = np.array([[0.0, -1, 0, 0], [0, 0, 1, 0], [0.2, 0, 0, 0], [1, 0, 0, 1.0]])     # looks along x from x = -1 m
    return names.write(np.zeros((400, 600, 3), np.uint8), ahead, robot, now)


def test_the_distance_is_to_where_the_thing_stands_and_changes_with_the_robot(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    names.see([found('chair', 95, 145)], foot, standing, (0.0, 0.0, 0.0), 0.0)
    assert written(names)[0]['distance_m'] == pytest.approx(1.5, abs=0.03)
    assert written(names, robot=(0.5, 0.0, 0.0))[0]['distance_m'] == pytest.approx(1.0, abs=0.03)


@pytest.mark.parametrize('name, legs, chair, distance', (
    ('fire extinguisher', 3, 1.5, 3.0),
    ('fire extinguisher', 3, 2.05, 3.0),                      # in the live drives also only 1.5 times as far
    ('fire extinguisher', 9, 1.5, 1.5),                       # hardly anything of it can be seen
    ('trolley', 3, None, 1.5),                                # nothing else stands there: these are its own bars
    ('trolley', 3, 0.6, 1.5),                                 # the chair is not where the bars are
    ('low_obstacle', 3, 1.5, 1.5),                            # only a box: the wall behind the chair's feet is in it
    ('person', 2, 1.5, 1.5)))                                 # of a person always the nearest part counts
def test_a_thing_seen_through_the_legs_of_a_chair_is_not_taken_for_the_chair(names, name, legs, chair, distance):
    """In the live drives a fire extinguisher at 4 m was said to be at 1.7 m. legs: columns of ten that hide it."""
    bars = 2.05 if chair == 2.05 else 1.5
    boards = [(3.0, 100, 159, 0.4)] + [(bars, first, first + legs - 1, 0.4) for first in range(100, 160, 10)]
    rest = [] if chair is None else [(chair, 160, 225, 0.4)]    # the chair is larger than what hides the thing
    foot, standing = view(*boards, *rest)
    shape, its = np.zeros((ROWS, COLS), bool), np.zeros((ROWS, COLS), bool)
    shape[top_row(3.0, 0.4) + 2:158, 100:160] = True
    its[20:215] = np.abs(foot[20:215, :, 0] - (chair or 0)) < 0.01
    its[:, 100:103] = False                                    # its shape lacks the wheel, as in the live drives
    others = [] if chair is None else [Found('chair', 0.8, (95, 20, 226, 215), its)]
    names.see([Found(name, 0.9, (100, top_row(3.0, 0.4), 159, 160), None if name == 'low_obstacle' else shape),
               *others], foot, standing, (0, 0, 0), 0.0)
    assert {w['name']: w['distance_m'] for w in written(names)}[name] == pytest.approx(distance, abs=0.05)


def test_the_frame_of_a_low_thing_goes_to_its_far_end(names):
    """A bar that points away from the robot was drawn as deep as it is wide."""
    foot, standing = view(lying=[(0.6, 1.1, -0.04, 0.04, 0.045)])
    names.see([Found('low_obstacle', 0.9, (0, 100, 239, 319), standing & (foot[..., 0] < 1.2))], foot, standing,
              (0, 0, 0), 0.0)
    x, y, _, deep, wide, high = names.low(0.0)[0]
    assert (x, y, wide, high) == pytest.approx((0.6, 0.0, 0.08, 0.045), abs=0.02)
    assert deep == pytest.approx(0.5, abs=0.07), 'one row of this small photo is 7 cm there'


def test_the_frame_of_a_slanting_cord_holds_all_of_it(names):
    ends = np.linspace(0.7, 1.3, 81)                          # its near end is on the right
    foot, standing = view(*[(x, 160 - k, 160 - k, 0.03) for k, x in enumerate(ends)])
    names.see([Found('extension cord', 0.9, (75, 100, 165, 319), standing & (foot[..., 0] < 1.4))], foot, standing,
              (0, 0, 0), 0.0)
    x, y, yaw, deep, wide, _ = names.low(0.0)[0]
    places = np.array([(x, (119.5 - 160 + k) / 265 * x) for k, x in enumerate(ends)]) - (x, y)
    along, across = places @ (np.cos(yaw), np.sin(yaw)), places @ (-np.sin(yaw), np.cos(yaw))
    assert along.min() > -0.08 and along.max() < deep + 0.04 and np.abs(across).max() < wide / 2 + 0.02
    assert written(names)[0]['distance_m'] == pytest.approx(np.hypot(0.7, 0.107), abs=0.08), 'to its near end'


@pytest.mark.parametrize('high, far', ((0.03, 0.6), (0.05, 1.0), (0.12, 1.5)))
def test_what_the_lidar_looks_over_is_told_with_its_height_and_size(names, high, far):
    foot, standing = view((far, 100, 140, high))
    thing_found = found('low_obstacle', 95, 145, top=top_row(far, high))
    tint, _ = names.see([thing_found], foot, standing, (2.0, 1.0, np.pi / 2), 0.0)
    thing, wide = names.things[0], 41 / 265 * far
    assert thing.top == pytest.approx(high, abs=0.006) and thing.wide == pytest.approx(wide, rel=0.05)
    assert written(names, robot=(2.0, 1.0, np.pi / 2))[0]['text'] == (
        f'낮은 장애물 · 높이 {thing.cm} cm · 거리 {far:.1f} m')
    x, y, yaw, deep, width, top = names.low(0.0)[0]
    assert (x, y, yaw) == pytest.approx((2.0, 1.0 + far, np.pi / 2), abs=0.03)
    assert (width, top) == (thing.wide, thing.top) and 0 < deep <= wide
    told = names.report()
    assert told['things'][0]['low'] and told['things'][0]['height_m'] == thing.cm / 100 == told['boxes'][0]['height_m']
    assert (tint[..., 3] > 0).any() and tuple(tint[tint[..., 3] > 0][0][:3]) == (255, 205, 40)


def test_a_thing_as_high_as_the_lidar_and_one_whose_top_is_not_in_the_photo_have_no_height_on_the_label(names):
    foot, standing = view((1.0, 100, 140, 0.3))
    names.see([found('storage box', 95, 145, top=20)], foot, standing, (0, 0, 0), 0.0)
    assert written(names)[0]['text'] == '상자 · 거리 1.0 m' and names.low(0.0) == []
    names.forget()
    foot, standing = view((1.0, 100, 140, 0.05))              # only its foot is in the photo: how high is it?
    names.see([found('chair', 95, 145, top=0)], foot, standing, (0, 0, 0), 0.0)
    assert written(names)[0]['text'] == '의자 · 거리 1.0 m' and names.low(0.0) == []
    foot, standing = view((1.4, 105, 135, 0.6))               # farther back the photo shows all of it
    names.see([found('chair', 100, 140, top=20)], foot, standing, (-0.4, 0, 0), 0.2)
    assert names.things[0].whole and names.things[0].top == pytest.approx(0.6, abs=0.02)


def test_a_thing_that_is_higher_than_it_was_said_to_be_is_not_low_any_more(names):
    """One photo in which the detector finds only its lower part; then it is seen from near, cut off at the top."""
    foot, standing = view((1.0, 100, 140, 0.05))
    names.see([found('storage box', 95, 145, top=top_row(1.0, 0.05))], foot, standing, (0, 0, 0), 0.0)
    assert names.things[0].low
    foot, standing = view((0.8, 100, 140, 0.35))
    names.see([found('storage box', 95, 145, top=0)], foot, standing, (0.2, 0, 0), 0.2)
    assert len(names.things) == 1 and not names.things[0].low and names.low(0.2) == []
    names.forget()
    for k, (high, top) in enumerate(((0.16, top_row(1.0, 0.16)), (0.185, 0))):     # just below and above the LiDAR
        foot, standing = view((1.0, 100, 140, high))
        names.see([found('storage box', 95, 145, top=top)], foot, standing, (0, 0, 0), 0.2 * k)
    assert names.low(0.2) == []


def test_from_another_side_a_thing_has_another_width(names):
    for k, (pose, half) in enumerate((((-1.5, 0.0, 0.0), 0.1), ((0.1, -1.5, np.pi / 2), 0.4))):
        foot, standing = view((1.5, int(119.5 - 265 * half / 1.5), int(119.5 + 265 * half / 1.5), 0.3))
        names.see([found('storage box', 10, 230, top=20)], foot, standing, pose, 0.2 * k)
    assert len(names.things) == 1 and names.things[0].wide == pytest.approx(0.8, abs=0.04)
    assert names.things[0].yaw == pytest.approx(np.pi / 2, abs=0.05)
    assert names.things[0].at == pytest.approx((0.1, 0.0), abs=0.03), 'the side that is seen now, not one in between'


def test_somebody_who_walks_keeps_one_name(names):
    for k, far in enumerate((2.0, 1.5, 1.0)):                 # 1.7 m in a second
        foot, standing = view((far, 100, 140, 0.9))
        names.see([found('person', 95, 145)], foot, standing, (0, 0, 0), 0.3 * k)
    assert len(names.things) == 1 and names.things[0].at[0] == pytest.approx(1.0, abs=0.05)


@pytest.mark.parametrize('score, times, word', ((0.4, 1, None), (0.4, 2, '사람?'), (0.9, 1, '사람?')))
def test_a_person_without_a_place_is_told_when_found_twice(names, score, times, word):
    """Lying on the floor, or too far away: nobody can say how far, but there is a person."""
    foot, standing = view()
    for k in range(times):
        names.see([found('person', 95, 145, score=score, top=200, bottom=260)], foot, standing, (0, 0, 0), 0.2 * k)
    assert [(b['word'], b['distance_m']) for b in names.report()['boxes']] == ([] if word is None else [(word, None)])
    names.glance([found('person', 96, 146, score=0.4, top=200, bottom=260)], 0.4)  # the depth of this one is no use
    assert [b['word'] for b in names.report()['boxes']] == ['사람?']


def test_an_unsure_find_of_long_ago_does_not_make_a_new_one_sure(names):
    for now in (0.0, 100.0):
        names.glance([found('person', 95, 145, score=0.42)], now)
    assert names.report()['boxes'] == []


def test_who_has_gone_does_not_stay_on_the_map_while_the_depth_is_no_use(names):
    foot, standing = view((1.0, 100, 140, 0.9))
    names.see([found('person', 95, 145)], foot, standing, (0, 0, 0), 0.0)
    names.glance([], 1.0)
    assert len(names.report()['things']) == 1
    names.glance([], 10.0)
    assert names.report() == {'boxes': [], 'things': []}


def test_somebody_who_has_been_away_does_not_hand_the_name_of_another_on(names):
    """Two people: one, at 5 m, was seen 1.4 s ago. The one at 1 m is not carried off to an unsure find at 2.8 m."""
    for now, far, agreed in ((0.0, 5.0, True), (1.35, 1.0, True), (1.40, 2.8, False)):
        foot, standing = view((far, 100, 140, 0.9))
        names.see([found('person', 95, 145, score=0.9 if agreed else 0.51)._replace(agreed=agreed)], foot, standing,
                  (0, 0, 0), now)
    assert sorted((round(t.at[0]), t.agreed) for t in names.things) == [(1, True), (3, False), (5, True)]
    assert names.report()['boxes'] == [], 'one unsure find alone is no news'


def test_a_hand_before_a_person_is_how_near_the_person_is(names):
    foot, standing = view((3.0, 100, 159, 0.9), (1.0, 100, 104, 0.9))
    shape = standing & (foot[..., 0] < 3.5)
    shape[:, 160:] = shape[:, :100] = False
    names.see([Found('person', 0.9, (100, 20, 159, 190), shape)], foot, standing, (0, 0, 0), 0.0)
    assert written(names)[0]['distance_m'] == pytest.approx(1.0, abs=0.05)


def test_nothing_is_kept_of_a_photo_that_fails(names, monkeypatch):
    foot, standing = view((1.0, 100, 140, 0.9))
    names.see([found('chair', 95, 145)], foot, standing, (0, 0, 0), 0.0)
    before = [(t.at, t.seen, t.hits) for t in names.things]

    def broken(*_):
        raise RuntimeError('no memory left')
    monkeypatch.setattr('drive_names.cv2.morphologyEx', broken)
    foot, standing = view((1.2, 100, 140, 0.9))
    with pytest.raises(RuntimeError):
        names.see([found('chair', 95, 145)], foot, standing, (0, 0, 0), 0.2)
    assert [(t.at, t.seen, t.hits) for t in names.things] == before


def test_a_narrow_thing_right_beside_a_chair_keeps_its_own_front(names):
    """Its points are beside those of the chair and as far away, but not in the box of the chair."""
    foot, standing = view((3.0, 100, 179, 0.4), (1.5, 100, 139, 0.4), (1.5, 144, 151, 0.4))
    shape, chair = np.zeros((ROWS, COLS), bool), np.zeros((ROWS, COLS), bool)
    rows = slice(top_row(3.0, 0.4) + 2, 178)
    shape[rows, 144:166] = chair[rows, 100:140] = True         # its shape holds some of the wall behind it too
    names.see([Found('chair', 0.9, (98, rows.start, 141, 178), chair),
               Found('bottle', 0.8, (143, rows.start, 167, 178), shape)], foot, standing, (0, 0, 0), 0.0)
    assert {w['name']: w['distance_m'] for w in written(names)}['bottle'] == pytest.approx(1.5, abs=0.05)


def test_a_trolley_between_two_chairs_keeps_its_own_front(names):
    """Its bars lie in the box of the chairs and are as far away as they are, but not beside their points."""
    foot, standing = view((3.0, 60, 179, 0.4), (1.5, 105, 134, 0.4), (1.5, 20, 59, 0.4), (1.5, 180, 219, 0.4))
    shape, chairs = np.zeros((ROWS, COLS), bool), np.zeros((ROWS, COLS), bool)
    shape[top_row(3.0, 0.4) + 2:158, 60:180] = True
    chairs[top_row(1.5, 0.4) + 2:178, 20:60] = chairs[top_row(1.5, 0.4) + 2:178, 180:220] = True
    names.see([Found('trolley', 0.9, (60, top_row(1.5, 0.4), 179, 178), shape),
               Found('chair', 0.8, (20, top_row(1.5, 0.4), 219, 178), chairs)], foot, standing, (0, 0, 0), 0.0)
    assert {w['name']: w['distance_m'] for w in written(names)}['trolley'] == pytest.approx(1.5, abs=0.05)


def test_a_person_whose_distance_the_network_does_not_know_gets_none(names):
    """What is no distance is taken as far away (drive_models). A few points at the rim are nearer."""
    foot, standing = view((3.0, 98, 99, 0.9), (9.0, 100, 159, 0.9))
    names.see([found('person', 98, 159, top=20, bottom=200)], np.where(foot > 8.9, 9.0, foot), standing, (0, 0, 0), 0.0)
    assert [(b['name'], b['distance_m']) for b in names.report()['boxes']] == [('person', None)]


def test_two_low_things_in_one_shape_do_not_become_one_long_one(names):
    foot, standing = view(lying=[(0.6, 0.7, -0.1, 0.1, 0.045), (1.6, 1.8, -0.1, 0.1, 0.045)])
    names.see([Found('low_obstacle', 0.9, (0, 100, 239, 319), standing & (foot[..., 0] < 1.9))], foot, standing,
              (0, 0, 0), 0.0)
    assert names.low(0.0)[0][3] < 0.2


def test_an_empty_shape_and_a_broken_box_do_no_harm():
    empty, bad = np.zeros((ROWS, COLS), bool), float('nan')
    person = Found('person', 0.8, (30, 40, 90, 200), empty)
    out = merge([person], [person._replace(score=0.7, shape=None), person._replace(box=(bad, 0, 9, 9))], [])
    assert [(f.name, f.score, f.agreed) for f in out] == [('person', 0.8, True)]


def test_a_size_seen_from_near_is_not_lost_when_the_robot_drives_away(names):
    for k, (far, high) in enumerate(((0.6, 0.05), (2.4, 0.09), (2.4, 0.09), (2.4, 0.09))):
        foot, standing = view((far, 100, 140, high))
        names.see([found('low_obstacle', 95, 145, top=top_row(far, high))], foot, standing, (0.6 - far, 0, 0), 0.2 * k)
    assert len(names.things) == 1 and names.things[0].top == pytest.approx(0.05, abs=0.008)


def test_the_height_on_the_label_does_not_flicker(names):
    seen = set()
    for k in range(12):
        high = 0.044 + 0.002 * (k % 2)                        # just below and above 4.5 cm
        foot, standing = view((1.0, 100, 140, high))
        names.see([found('low_obstacle', 95, 145, top=top_row(1.0, high))], foot, standing, (0, 0, 0), 0.2 * k)
        seen.add(names.things[0].cm)
    assert len(seen) == 1


def test_the_place_is_right_when_the_robot_looks_another_way(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    names.see([found('chair', 95, 145)], foot, standing, (2.0, 1.0, np.pi / 2), 0.0)
    assert names.things[0].at == pytest.approx((2.0, 2.5), abs=0.03)


def test_a_thing_painted_on_the_floor_gets_no_name(names):
    foot, standing = view()
    tint, people = names.see([found('low_obstacle', 95, 145, top=200, bottom=260)], foot, standing, (0, 0, 0), 0.0)
    assert names.things == [] and people is None and not tint.any()


def test_an_unsure_find_is_shown_only_when_it_is_found_again(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    for k, shown in enumerate((0, 1)):
        names.see([found('trash bin/can', 95, 145, score=0.4)], foot, standing, (0, 0, 0), 0.2 * k)
        assert len(written(names, now=0.2 * k)) == shown


def test_two_finds_of_one_thing_give_one_name_and_two_people_give_two(names):
    foot, standing = view((1.5, 80, 119, 0.3), (1.5, 120, 160, 0.3))
    names.see([found('low_obstacle', 80, 119), found('low_obstacle', 120, 160)], foot, standing, (0, 0, 0), 0.0)
    assert len(names.things) == 2 and len(written(names)) == 1
    names.forget()
    names.see([found('person', 80, 119), found('person', 120, 160)], foot, standing, (0, 0, 0), 0.0)
    assert len(written(names)) == 2


def test_the_labels_neither_cover_each_other_nor_hide_under_the_buttons(names):
    foot, standing = view((1.5, 60, 95, 0.9), (1.5, 100, 135, 0.9), (1.5, 140, 175, 0.9))
    names.see([found('person', a, a + 35) for a in (60, 100, 140)], foot, standing, (0, 0, 0), 0.0)
    ahead = np.array([[0.0, -1, 0, 0], [0, 0, 1, 0], [0.2, 0, 0, 0], [1, 0, 0, 1.0]])
    picture = np.zeros((400, 600, 3), np.uint8)
    assert len(names.write(picture, ahead, (0.0, 0.0, 0.0), 0.0)) == 3
    boxes = (abs(picture.astype(int) - (26, 20, 16)).max(-1) < 14)            # the dark ground of a label
    assert not boxes[:int(400 * names.TOP) - 1].any()
    h, w = names._label('사람 1.5 m', (255, 120, 60)).shape[:2]
    assert boxes.sum() > 3 * 0.5 * h * w, 'three whole labels'


def test_a_name_goes_when_the_thing_is_not_found_any_more(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    names.see([found('chair', 95, 145)], foot, standing, (0, 0, 0), 0.0)
    names.see([], foot, standing, (0, 0, 0), 3.5)
    assert written(names, now=3.5) == []


def test_the_people_are_marked_for_the_scene_with_their_shoes(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    shape = np.zeros((ROWS, COLS), bool)
    shape[60:200, 100:141] = True
    _, people = names.see([Found('person', 0.9, (100, 60, 140, 199), shape)], foot, standing, (0, 0, 0), 0.0)
    assert people is not None and (people == shape).all()


def test_each_detector_does_what_it_is_best_at():
    sharp = [found('person', 0, 50), found('chair', 60, 100), found('tv', 0, 9)]
    wide = [found('chair', 200, 230), found('storage box', 110, 150), found('person', 2, 50), found('kite', 0, 200)]
    own = [found('low_obstacle', 112, 148), found('low_obstacle', 160, 190), found('person', 1, 49)]
    assert [(f.name, f.box[0]) for f in merge(sharp, wide, own)] == [
        ('person', 0), ('chair', 60), ('storage box', 110), ('low_obstacle', 160)]
    assert [f.name for f in merge(None, wide, [])] == ['chair', 'storage box', 'person'], 'without that detector'
    assert [f.name for f in merge([], wide, [])] == ['storage box', 'person'], 'it looked and saw no chair'


def test_a_person_whom_only_one_detector_sees_is_shown_with_a_question_mark(names):
    foot, standing = view((1.5, 40, 90, 0.3))
    person = found('person', 35, 95)
    for now, own, name in ((0.0, [], '사람?'), (0.2, [found('person', 40, 90)], '사람'), (0.4, [], '사람')):
        names.see(merge([person], [], own), foot, standing, (0, 0, 0), now)
        assert [w['name'] for w in written(names, now=now)] == ['person']
        assert [w['text'].split()[0] for w in written(names, now=now)] == [name]
        # The 3D track can remember an earlier agreement. Each photo needs its own evidence for the alarm.
        assert [b['word'] for b in names.report()['boxes']] == ['사람' if own else '사람?']
    names.forget()
    names.see(merge([], [found('chair', 35, 95)], [person]), foot, standing, (0, 0, 0), 9.0)
    texts = [w['text'].split()[0] for w in written(names, now=9.0)]
    assert '사람?' in texts and '사람' not in texts, 'a chair at that place does not vouch for a person'


def test_a_chair_does_not_hide_the_person_who_sits_on_it():
    chair, person = found('chair', 35, 95), found('person', 36, 94)
    assert [f.name for f in merge([chair], [person], [])] == ['chair', 'person']
    assert [f.name for f in merge([person], [found('desk', 36, 94)], [])] == ['person']


def test_a_person_behind_another_keeps_a_name_and_one_person_never_gets_two():
    near, far = np.zeros((ROWS, COLS), bool), np.zeros((ROWS, COLS), bool)
    near[20:300, 40:100] = True
    far[30:90, 105:125] = True
    behind = Found('person', 0.8, (105, 30, 124, 89), far)
    front = Found('person', 0.9, (40, 20, 130, 299), near)                   # an arm makes the box wide
    both = merge([front], [behind], [])
    assert len(both) == 2 and not any(f.agreed for f in both)
    top, bottom = found('person', 40, 100, bottom=200), found('person', 40, 100, top=80, bottom=299)
    one = merge([top], [bottom], [])
    assert len(one) == 1 and one[0].agreed, 'two halves of one'


def test_a_person_whom_two_unsure_detectors_see_is_shown_at_once(names):
    foot, standing = view((1.5, 40, 90, 0.3))
    unsure = merge([found('person', 35, 95, 0.4)], [found('person', 36, 94, 0.45)], [])
    names.see(unsure, foot, standing, (0, 0, 0), 0.0)
    assert [w['text'].split()[0] for w in written(names)] == ['사람']


def test_a_low_thing_in_front_of_a_large_one_keeps_its_name():
    shape = np.zeros((ROWS, COLS), bool)
    shape[20:200, 50:200] = True
    low = found('low_obstacle', 80, 120, top=210, bottom=230)
    assert low in merge([], [Found('cabinet/shelf', 0.8, (50, 20, 200, 240), shape)], [low])
    part = found('low_obstacle', 80, 120, top=150, bottom=190)
    assert part not in merge([], [Found('cabinet/shelf', 0.8, (50, 20, 200, 240), shape)], [part]), 'its own lower edge'


def test_people_go_sooner_than_furniture_and_an_old_name_does_not_make_a_new_find_sure(names):
    foot, standing = view((1.5, 40, 90, 0.3), (1.5, 140, 190, 0.3))
    names.see([found('person', 35, 95), found('chair', 135, 195)], foot, standing, (0, 0, 0), 0.0)
    assert len(written(names, now=1.0)) == 2
    assert [w['name'] for w in written(names, now=1.7)] == ['chair'], 'people walk away'
    assert written(names, now=3.5) == []
    names.see([found('chair', 135, 195, score=0.4)], foot, standing, (0, 0, 0), 9.0)
    assert written(names, now=9.0) == [], 'an unsure find is a new one, not the chair of long ago'


def test_the_surest_find_decides_which_thing_it_is(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    names.see([found('chair', 95, 145)], foot, standing, (0, 0, 0), 0.0)
    chair = names.things[0]
    both = [found('chair', 98, 120, score=0.35), found('chair', 95, 145, score=0.95)]
    names.see(both, foot, standing, (0, 0, 0), 0.1)
    assert {t.number: t.score for t in names.things}[chair.number] == 0.95
    assert (chair.score, chair.seen) == (0.9, 0.0), 'the thread that draws may still be reading the old one'


def test_a_far_thing_keeps_one_name_although_its_distance_wavers(names):
    for k, far in enumerate((4.0, 4.5, 4.1)):
        foot, standing = view((far, 100, 140, 0.9))
        names.see([found('cabinet/shelf', 95, 145)], foot, standing, (0, 0, 0), 0.2 * k)
    assert len(names.things) == 1


def test_two_words_with_one_translation_are_one_thing(names):
    foot, standing = view((1.5, 100, 140, 0.3))
    for k, word in enumerate(('suitcase', 'luggage')):
        names.see([found(word, 95, 145)], foot, standing, (0, 0, 0), 0.1 * k)
    assert len(names.things) == 1 and len(written(names, now=0.1)) == 1


@pytest.mark.parametrize('first,last,top', [(28, 239, 229), (0, 200, 250), (13, 228, 254), (94, 239, 282)])
def test_unconfirmed_tile_at_lower_edge_does_not_raise_person_alarm(names, first, last, top):
    # Approximate regions from the corridor HUD, normalized to the test lens.
    foot, standing = view()
    f = found('person', first, last, top=top)
    for tick in range(3):
        _, people = names.see([f], foot, standing, (0, 0, 0), tick * .2, floor_confirmed=True)
        assert not names.report()['boxes'] and not names.report()['things']
        assert people is None or not people.any()


def test_floor_check_keeps_corroborated_and_raised_people_and_missing_depth(names):
    f = found('person', 10, 230, top=230)
    foot, standing = view()
    for candidate, surface, above in (
        (f._replace(agreed=True), foot, standing),
        (f, np.full_like(foot, np.nan), standing),
        (f, foot, np.ones_like(standing)),
    ):
        names.see([candidate], surface, above, (0, 0, 0), 0, floor_confirmed=True)
        assert names.report()['boxes'][0]['name'] == 'person'
    foot[265:290, 100:150, 2] = .08
    standing[265:290, 100:150] = True
    names.see([f], foot, standing, (0, 0, 0), 1, floor_confirmed=True)
    assert names.report()['boxes'][0]['name'] == 'person'
    names.glance([f], 2)
    assert names.report()['boxes'][0]['name'] == 'person'


@pytest.mark.parametrize('name,height,far', [('cabinet/shelf', .571, 2.0), ('refrigerator', 1.227, 3.0),
                                             ('cabinet/shelf', .74, 2.2)])
def test_flat_furniture_top_uses_face_range_when_mask_loses_upper_edge(names, name, height, far):
    # Lens centre measured on the robot. The depth mask stops six pixels below the detection.
    v, u = np.mgrid[:ROWS, :COLS]
    z = .118 + (159.5 - v) * far / 265
    foot = np.stack([np.full_like(z, far), (119.5 - u) * far / 265, z], -1)
    top = 159.5 - (height - .118) * 265 / far
    shape = (u >= 90) & (u <= 150) & (z > 0) & (v >= top + 6)
    hit = Found(name, .95, (90, top, 150, 159.5 + .118 * 265 / far), shape)
    names.see([hit], foot, shape, (0, 0, 0), 0., (0., 0., .118))
    report = names.report()
    for group in ('things', 'boxes'):
        assert report[group][0]['height_m'] == pytest.approx(height, abs=.001)
    assert f'높이 {round(height*100)} cm' in written(names)[0]['text']


def test_no_measured_height_for_top_cut_off_by_image(names):
    foot, standing = view((1.5, 100, 140, 1.227))
    names.see([found('refrigerator', 95, 145, top=0)], foot, standing, (0, 0, 0), 0.)
    for group in ('things', 'boxes'):
        assert names.report()[group][0]['height_m'] is None


def test_rough_floor_without_a_reliable_plane_keeps_a_possible_fallen_person(names):
    # A failed plane fit can also produce points flattened onto z=0.
    foot, standing = view()
    candidate = found('person', 20, 230, top=235)
    _, people = names.see([candidate], foot, standing, (0, 0, 0), 0.)
    assert names.report()['boxes'][0]['name'] == 'person'
    assert people is not None and people.any()


def test_chair_outline_keeps_open_back_and_unmasked_fallback():
    shape = np.zeros((100, 120), bool)
    shape[10:80, 20:90] = True
    shape[20:55, 30:80] = False
    chair = Found('chair', .95, (20, 10, 90, 80), shape)
    rings = Names.boxes_of([chair])[0]['rings']
    assert len(rings) == 2 and all(0 <= n <= 1000 for ring in rings for n in ring)
    assert 'rings' not in Names.boxes_of([chair._replace(shape=None)])[0]
    assert 'rings' not in Names.boxes_of([chair._replace(name='person')])[0]
