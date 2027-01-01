"""The web server and the program on the GPU server understand each other (#129). Needs no GPU."""
import contextlib
import http.client
import json
import math
import socket
import sys
import threading
import time
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from typing import List

import cv2
import numpy as np
import pytest

from disaster_recovery.drive_view import (
    DriveView,
    PeopleSeen,
    _Line,
    boxes_now,
    on_the_map,
    person_text,
    read_names,
    way_ahead,
)

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
import drive_view_server  # noqa: E402
from drive_types import Found  # noqa: E402

JPEG = cv2.imencode('.jpg', np.full((640, 480, 3), 50, np.uint8))[1].tobytes()
CAMERA = {'width': 480, 'height': 640, 'fx': 530.0, 'fy': 530.0, 'cx': 239.5, 'cy': 319.5,
          'foot_from_cam': [[0, 0, 1, 0.07], [-1, 0, 0, 0], [0, -1, 0, 0.11]]}
MIRRORED = {**CAMERA, 'foot_from_cam': [[0, 0, 1, 0.07], [1, 0, 0, 0], [0, -1, 0, 0.11]]}


class Drawer:
    def __init__(self):
        self.photos, self.asked, self.broken, self.empty, self.age = [], [], False, False, 0.1
        self.scans: list = []
        self.sweeps: list = []
        self.names: dict = {}
        self.last: dict = {}
        self.asked_again: list = []
        self.go_on = threading.Event()
        self.go_on.set()

    def offer(self, jpeg, pose, lens, run, waited, stamp, scan, sweep=None):
        self.sweeps.append(sweep)
        self.photos.append((jpeg, pose, lens, run, waited))
        self.scans.append(scan)
        return self.names and {**self.names, 'stamp': stamp}

    def found(self, run):
        self.asked_again.append(run)
        return self.last

    def picture(self, state):
        if self.broken:
            raise RuntimeError('the card is gone')
        self.asked.append(state)
        number = len(self.asked)
        self.go_on.wait(5.0)
        if self.empty:
            return None
        return b'\xff\xd8 picture %d' % number, {'photo_age_s': self.age, 'photos': 1, 'things': ['chair']}


def wait_for(what, seconds=3.0):
    end = time.monotonic() + seconds
    while not what():
        assert time.monotonic() < end, 'did not happen'
        time.sleep(0.01)


@pytest.fixture
def server():
    drawer = Drawer()
    http_server = drive_view_server.make_server('127.0.0.1', 0, 'right', drawer)
    threading.Thread(target=http_server.serve_forever, daemon=True).start()
    yield http_server.server_port, drawer
    http_server.shutdown()
    http_server.server_close()


@pytest.fixture
def view(server):
    made = []

    def make(token='right', port=None, pose_at=lambda stamp: (1.0, 2.0, 0.5), **more):
        said: list = []
        v = DriveView(f'http://127.0.0.1:{port or server[0]}', token, CAMERA, pose_at,
                      lambda: {'robot': [1.0, 2.0, 0.5], 'ahead': [[1.0, 2.0], [1.5, 2.0]]}, said.append, **more)
        v.PAUSE_S = 0.1
        v.start()
        made.append(v)
        return v, said
    yield make
    for v in made:
        v.stop()


def test_a_photo_arrives_with_its_place_and_camera(server, view):
    v, _ = view()
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: server[1].photos)
    jpeg, pose, lens, run, waited = server[1].photos[0]
    assert jpeg == JPEG and pose == (1.0, 2.0, 0.5) and lens.fx == 530.0 and lens.foot_from_cam[2][3] == 0.11 and run
    assert 0 <= waited < 1
    wait_for(lambda: v.state()['state'] == 'ok')


def test_the_scan_of_that_moment_goes_with_the_photo_as_far_as_the_camera_sees(server, view):
    asked: list = []

    def scan_at(stamp, pose):
        asked.append((stamp, pose))
        return np.array([[2.0, 0.5], [-1.0, 0.0], [0.3, 2.0], [1.23456, -0.2]]) if stamp > 1 else None
    v, _ = view(scan_at=scan_at)
    v.offer_photo(JPEG, 1.0)
    wait_for(lambda: len(server[1].scans) == 1)
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: len(server[1].scans) == 2)
    assert asked == [(1.0, (1.0, 2.0, 0.5)), (12.0, (1.0, 2.0, 0.5))]
    assert server[1].scans[0] is None and server[1].scans[1].tolist() == [[2.0, 0.5], [1.235, -0.2]]


def test_a_photo_without_a_known_place_is_not_sent(server, view):
    v, _ = view(pose_at=lambda stamp: None)
    v.WAIT_POSE_S = 0.05
    v.offer_photo(JPEG, 12.0)
    time.sleep(0.3)
    assert server[1].photos == []


def test_pictures_are_drawn_only_while_somebody_watches(server, view):
    v, _ = view()
    time.sleep(0.2)
    assert server[1].asked == []
    seq, got = 0, []
    with v.watched():
        for _ in range(3):
            seq, jpeg = v.next_picture(seq, 2.0)
            got.append(jpeg)
        assert v.state()['things'] == ['chair'] and v.state()['photo_age_s'] == pytest.approx(0.1, abs=0.2)
    assert got[0] == b'\xff\xd8 picture 1' and len(set(got)) == 3
    time.sleep(0.2)
    drawn = len(server[1].asked)
    time.sleep(0.3)
    assert len(server[1].asked) == drawn
    assert v.state()['photo_age_s'] is None


def test_the_viewer_moves_within_limits_and_a_new_start_empties_the_scene(server, view):
    v, _ = view()
    v.look({'turn': 0.5, 'tilt': 99, 'dist': 2})
    for bad in ({'turn': 'x'}, {'dist': math.nan}, {'tilt': None}, [1]):
        with pytest.raises((ValueError, TypeError, AttributeError)):
            v.look(bad)
    with v.watched():
        v.next_picture(0, 2.0)
        first = server[1].asked[-1]
        assert (first['turn'], first['tilt'], first['dist']) == (0.5, 1.5, 2.0)
        v.start_again()
        wait_for(lambda: server[1].asked[-1]['run'] != first['run'])


def test_a_server_that_fails_or_refuses_is_reported_and_used_again_later(server, view):
    v, said = view()
    server[1].broken = True
    with v.watched():
        wait_for(lambda: said)
        assert v.state()['state'].startswith('unreachable')
        server[1].broken = False
        assert v.next_picture(0, 3.0)[1]
        assert v.state()['state'] == 'ok'
    refused, said = view(token='wrong')
    refused.offer_photo(JPEG, 1.0)
    wait_for(lambda: said)
    assert '401' in refused.state()['state'] and len(server[1].photos) == 0
    assert 'wrong' not in refused.state()['state'] + ''.join(said), 'the token does not leave the program'


def test_photos_that_arrive_do_not_hide_that_no_picture_comes(server, view):
    v, _ = view()
    server[1].broken = True
    with v.watched():
        wait_for(lambda: v.state()['state'].startswith('unreachable'))
        for _ in range(3):
            sent = len(server[1].photos)
            v.offer_photo(JPEG, 1.0)
            wait_for(lambda: len(server[1].photos) > sent)
            time.sleep(0.02)
            assert v.state()['state'].startswith('unreachable')


def test_no_photo_yet_is_no_failure(server, view):
    v, said = view()
    server[1].empty = True
    with v.watched():
        assert v.next_picture(0, 0.5) == (0, b'')
        assert v.state()['state'] == 'ok' and said == []
        server[1].empty = False
        assert v.next_picture(0, 2.0)[1]


def test_a_new_page_does_not_get_the_picture_of_an_earlier_one(server, view):
    v, _ = view()
    v.FRESH_S = 0.3
    with v.watched():
        assert v.next_picture(0, 3.0)[1]
    server[1].broken = True
    time.sleep(0.5)
    with v.watched():
        assert v.next_picture(0, 0.2) == (0, b'')
        server[1].broken = False
        assert v.next_picture(0, 3.0)[1]


def test_when_the_server_has_no_photo_any_more_the_old_names_go(server, view):
    v, _ = view()
    with v.watched():
        wait_for(lambda: v.state()['things'])
        server[1].empty = True                          # it was started again
        wait_for(lambda: not v.state()['things'], 1.0)
        assert v.state()['photo_age_s'] is None and v.next_picture(0, 0.1) == (0, b'')


def test_the_way_to_the_server_and_back_counts_as_age(server, view):
    v, _ = view()
    server[1].go_on = SimpleNamespace(wait=lambda _: time.sleep(0.4))
    with v.watched():
        wait_for(lambda: v.state()['photo_age_s'] is not None)
        assert v.state()['photo_age_s'] >= 0.1 + 0.4


FOUND: dict = {'pose': [1.0, 2.0, 0.5], 'age_s': 0.3, 'models': ['YOLO26x'], 'boxes': [
    {'name': 'chair', 'word': '의자', 'score': 0.9, 'box': [200, 300, 280, 400], 'distance_m': 1.5}],
    'things': [{'id': 7, 'name': 'chair', 'word': '의자', 'x': 2.3, 'y': 2.7, 'score': 0.9}]}


def test_what_the_server_found_comes_back_with_the_photos_and_goes_when_it_is_old(server, view):
    v, _ = view()
    assert v.names() is None
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: server[1].photos)
    assert v.names() is None, 'nothing has been looked at yet'
    server[1].names = FOUND
    for n in range(4):
        v.offer_photo(JPEG, 13.0 + n)
        wait_for(lambda: (v.names() or {}).get('stamp') == 13.0 + n)
        time.sleep(0.05)
    names = v.names()
    unknown = {'height_m': None, 'low': False}          # an older server does not measure it
    assert names['boxes'] == [{**FOUND['boxes'][0], **unknown}] and names['run'] == v.run
    assert names['things'] == [{**FOUND['things'][0], **unknown}]
    assert names['per_s'] > 3
    assert 0.3 <= names['age_s'] < 0.6
    v.NAMES_S = 0.5
    time.sleep(0.4)
    assert v.names() is None
    v.NAMES_S = 9.0
    v.start_again()
    assert v.names() is None, 'the wheels count from another place'


def test_when_the_camera_stops_the_names_of_its_last_photo_are_asked_for(server, view):
    """The answer to a photo tells of the ones before it (#130): a person in the last one would never be told of."""
    told: list = []
    v, said = view(looked_at=told.append)
    v.ASK_S = 0.1
    server[1].last = {**FOUND, 'stamp': 12.0}
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: told)
    assert [names['stamp'] for names in told] == [12.0] and v.names() is not None and said == []
    time.sleep(0.3)
    assert len(server[1].asked_again) == 1, 'once is enough'
    server[1].last = {}                                        # this time the detectors need longer
    v.offer_photo(JPEG, 13.0)
    wait_for(lambda: len(server[1].asked_again) > 3)
    server[1].last = {**FOUND, 'stamp': 13.0}
    wait_for(lambda: len(told) == 2)
    server[1].last, v.NAMES_S = {}, 0.3
    v.offer_photo(JPEG, 14.0)
    time.sleep(0.6)
    asked = len(server[1].asked_again)
    time.sleep(0.3)
    assert len(server[1].asked_again) == asked, 'they would be too old now'


def test_a_person_of_long_ago_is_no_news(server, view):
    told: list = []
    v, _ = view(looked_at=told.append)
    server[1].names = {**FOUND, 'age_s': 8.0}
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: v._names[1] is not None)
    assert v.names() is None and told == []


def test_when_all_detectors_fail_the_last_answer_counts_no_more(server, view):
    """Else the control PC's own alarm would still be kept back (#142)."""
    v, _ = view()
    server[1].names = FOUND
    v.offer_photo(JPEG, 11.0)
    wait_for(lambda: v.names())
    server[1].names = {**FOUND, 'models': [], 'boxes': [], 'things': []}
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: v.names() is None, 1.0)
    server[1].names = FOUND
    v.offer_photo(JPEG, 13.0)
    wait_for(lambda: v.names())


def test_names_are_as_old_as_their_photo_and_an_older_answer_does_not_replace_a_newer_one(view):
    v, _ = view()
    v._photo_line.close()

    def answer(stamp, age):
        return json.dumps({**FOUND, 'stamp': stamp, 'age_s': age}).encode()
    now = time.monotonic()
    v._came[50.0], v._came[48.0] = now - 1.7, now - 1.9        # it took 1.6 s to get the photo to the server
    v._take_names(answer(50.0, 0.1), now, v.run)
    names = v.names()
    assert names is not None and names['age_s'] == pytest.approx(1.7, abs=0.1) and names['run'] == v.run
    v._take_names(answer(48.0, 0.1), now, v.run)
    assert v._names[1]['stamp'] == 50.0


def test_an_older_picture_does_not_come_back_after_the_server_has_said_that_there_is_none(server, view):
    v, _ = view()
    lines = v._picture_lines
    replies = {lines[0]: threading.Event(), lines[1]: threading.Event()}
    replies[lines[1]].set()

    def send(line, status, body):
        def once(*_):
            replies[line].wait(3.0)
            return SimpleNamespace(status=status, getheader=lambda name, usual: usual), body
        return once
    lines[0].send, lines[1].send = send(lines[0], 200, b'\xff\xd8OLD'), send(lines[1], 204, b'')
    old = threading.Thread(target=v._fetch_picture, args=(lines[0],))
    old.start()
    time.sleep(0.05)
    v._fetch_picture(lines[1])
    replies[lines[0]].set()
    old.join()
    assert v._jpeg == b'' and v.next_picture(0, 0.05) == (0, b'')


def test_when_the_server_is_gone_its_names_go_at_once(server, view):
    v, _ = view()
    server[1].names = FOUND
    v.offer_photo(JPEG, 12.0)
    wait_for(lambda: v.names())
    v._photo_line._address = '127.0.0.1', 1                    # nobody is there
    v._photo_line.close()
    v.offer_photo(JPEG, 13.0)
    wait_for(lambda: v._failure['photo'], 1.0)
    assert v.names() is None, 'from now on the control PC looks itself'


def test_only_a_detector_that_has_looked_speaks_for_a_photo():
    """All of them had failed, and the page said: nobody is there. The control PC's own alarm was kept back (#130)."""
    assert read_names(json.dumps({**FOUND, 'stamp': 1, 'models': [], 'boxes': [], 'things': []}).encode()) is None


def test_a_person_is_not_lost_behind_sixty_chairs():
    chairs = [{**FOUND['boxes'][0], 'score': 0.8}] * 60
    person = {'name': 'person', 'word': '사람', 'score': 0.79, 'box': [1, 2, 3, 4], 'distance_m': 1.0}
    photo = {**FOUND, 'stamp': 1, 'models': ['sharp', 'wide'], 'boxes': [*chairs, person]}
    names = read_names(json.dumps(photo).encode())
    assert names is not None and len(names['boxes']) == 60
    assert person_text(names) == '사람 발견 1.0 m (신뢰도 79 %)'


def test_one_detector_cannot_confirm_a_person_even_with_a_remembered_label():
    person = {'name': 'person', 'word': '사람', 'score': 0.99, 'box': [1, 2, 3, 4], 'distance_m': 1.0}
    names = read_names(json.dumps({**FOUND, 'stamp': 1, 'boxes': [person]}).encode())
    assert names is not None and len(names['models']) == 1
    assert person_text(names) == ''


def test_the_place_of_a_person_stays_on_the_map():
    people = PeopleSeen()
    there: dict = {'id': 3, 'name': 'person', 'word': '사람', 'x': 3.0, 'y': 0.0, 'score': 0.9}
    people.saw([there, {**there, 'id': 4, 'x': 9.0, 'word': '사람?'}, {**there, 'id': 5, 'name': 'chair', 'x': 6.0}],
               100.0)
    assert people.out_of_sight([(3.2, 0.0)], 101.0) == [], 'that person is drawn anyway'
    gone = people.out_of_sight([], 220.4)
    assert [(p['x'], p['seen_s']) for p in gone] == [(3.0, 120)], 'one detector alone may have seen a jacket'
    assert on_the_map({'things': gone}, [])[0]['seen_s'] == 120
    people.saw([{**there, 'id': 8, 'x': 20.0}, {**there, 'id': 9, 'x': 20.8}], 225.0)
    assert len(people.out_of_sight([(3.0, 0.0)], 226.0)) == 2, 'two people beside each other are two'
    people.forget()
    people.saw([{**there, 'x': 4.5}], 230.0)
    assert [p['x'] for p in people.out_of_sight([], 231.0)] == [4.5], 'somebody who walks leaves one place, not a row'
    for k in range(40):
        people.saw([{**there, 'id': 10 + k, 'x': 10.0 + 2 * k}], 300.0 + k)
    assert len(people.out_of_sight([], 400.0)) == PeopleSeen.MANY
    people.forget()
    assert people.out_of_sight([], 400.0) == []


@pytest.mark.parametrize('answer', [b'[]', b'{}', b'x', b'{"pose": [1, 2]}', b'null', json.dumps(
    {**FOUND, 'stamp': 1, 'things': [{**FOUND['things'][0], 'x': math.nan}]}).encode(), json.dumps(
    {**FOUND, 'stamp': 1, 'boxes': [{**FOUND['boxes'][0], 'box': [1, 2, 3]}]}).encode(), *[json.dumps(
        {**FOUND, 'stamp': 1, 'boxes': [{**FOUND['boxes'][0], what: bad}]}).encode() for what, bad in (
            ('box', [3, 4, 2, 5]), ('distance_m', -2.0), ('score', 1.5), ('height_m', -3.0))], json.dumps(
        {**FOUND, 'stamp': 1, 'things': [{**FOUND['things'][0], 'score': 9}]}).encode(), json.dumps(
            {**FOUND, 'stamp': 1, 'models': 'bad'}).encode(),
    json.dumps({**FOUND, 'stamp': 1, 'age_s': -3600.0}).encode()])
def test_an_answer_that_is_not_a_list_of_names_is_left_out(answer):
    assert read_names(answer) is None
    good = read_names(json.dumps({**FOUND, 'stamp': 1}).encode())
    assert good is not None and json.dumps(good, allow_nan=False)


def test_the_size_of_a_thing_reaches_the_page():
    size: dict = {'height_m': 0.04, 'low': True, 'size': [0.1, 0.3], 'side': 0.05, 'yaw': 0.5}
    sent = {**FOUND, 'stamp': 1, 'boxes': [{**FOUND['boxes'][0], 'height_m': 0.04, 'low': True}],
            'things': [{**FOUND['things'][0], **size}, {**FOUND['things'][0], 'id': 8, 'name': 'person'}]}
    names = read_names(json.dumps(sent).encode())
    assert names is not None and (names['boxes'][0]['height_m'], names['boxes'][0]['low']) == (0.04, True)
    person, cord = on_the_map(names, [])                       # people first
    assert {k: cord[k] for k in size} == size and cord['radius'] == 0.15
    assert person['radius'] == 0.55 and person['height_m'] is None and 'size' not in person
    wrong: list = [{'size': [0.1]}, {'size': [0.1, 'x']}, {'height_m': 'high'}, {'yaw': None}]
    for broken in wrong:
        assert read_names(json.dumps({**sent, 'things': [{**FOUND['things'][0], **size, **broken}]}).encode()) is None


def box_of(thing, pose):
    """The box of a board 0.3 m wide and high across the way ahead, as the camera sees it from there."""
    lens = drive_view_server.Lens.read(CAMERA)
    mount, out = np.array(lens.foot_from_cam), []
    c, s = math.cos(pose[2]), math.sin(pose[2])
    for side, high in ((-0.15, 0.0), (0.15, 0.0), (-0.15, 0.3), (0.15, 0.3)):
        dx, dy = thing[0] - pose[0], thing[1] + side - pose[1]
        p = (np.array([c * dx + s * dy, -s * dx + c * dy, high]) - mount[:, 3]) @ mount[:, :3]
        out.append((lens.fx * p[0] / p[2] + lens.cx, lens.fy * p[1] / p[2] + lens.cy))
    q = np.array(out)
    return [*q.min(0), *q.max(0)]


def test_the_boxes_move_with_the_thing_when_the_robot_has_moved_on():
    names: dict = {
        'pose': [0.0, 0.0, 0.0], 'boxes': [{'name': 'chair', 'box': box_of((1.5, 0.0), (0, 0, 0)), 'distance_m': 1.5}]}
    for pose in ((0.0, 0.0, 0.0), (0.0, 0.0, 0.25), (0.0, 0.0, -0.2), (0.3, 0.0, 0.0), (0.2, 0.05, 0.1)):
        now = boxes_now(names, pose, CAMERA)
        assert now[0]['box'] == pytest.approx(box_of((1.5, 0.0), pose), abs=6), pose
        assert now[0]['distance_m'] == pytest.approx(math.dist(pose[:2], (1.5, 0.0)), abs=0.03), 'as in this photo'
    assert boxes_now(names, (0.0, 0.0, 1.0), CAMERA) == [], 'it has left the photo'
    assert boxes_now(names, (1.6, 0.0, 0.0), CAMERA) == [], 'the robot has passed it'
    near: dict = {'pose': [0.0, 0.0, 0.0], 'boxes': [{'name': 'person', 'box': [10, 5, 470, 635], 'distance_m': 0.4}]}
    assert len(boxes_now(near, (0.2, 0.0, 0.44), CAMERA)) == 1, 'close by it still fills half of the photo'
    assert len(boxes_now(near, (0.1, 0.0, 0.60), CAMERA)) == 1, 'and it was cut off by the edge before'
    near['boxes'][0]['distance_m'] = 0.15
    assert boxes_now(near, (0.001, 0.0, 0.0), CAMERA) == near['boxes'], 'nothing has moved'
    names['boxes'][0]['distance_m'] = None
    assert boxes_now(names, (0.0, 0.0, 0.25), CAMERA)[0]['box'] == pytest.approx(box_of((1.5, 0), (0, 0, 0.25)), abs=8)


def test_pictures_come_fast_while_a_hand_turns_the_view_and_seldom_when_nothing_moves(server, view):
    """The answer takes longer than the time to the next picture: the questions have to overlap (#130)."""
    v, _ = view()
    server[1].go_on = SimpleNamespace(wait=lambda _: time.sleep(0.025))

    def count(seconds, turn=None):
        before, end = v._seq, time.monotonic() + seconds
        while time.monotonic() < end:
            if turn is not None:
                turn += 0.01
                v.look({'turn': turn})
            time.sleep(0.01)
        return (v._seq - before) / seconds
    with v.watched():
        time.sleep(1.8)
        assert 8 <= count(1.0) <= 12, 'nothing moves'
        assert count(1.0, turn=0.0) > 45, 'a hand turns the view'
        v._robot_now = lambda: {'robot': [time.monotonic() % 100, 2.0, 0.5], 'ahead': []}
        time.sleep(0.6)
        assert 25 <= count(1.0) <= 35, 'the robot drives'


def test_a_picture_that_was_asked_for_earlier_does_not_come_back_after_a_newer_one(server, view):
    v, _ = view()
    v._order = time.monotonic() + 60.0
    assert v._fetch_picture(v._picture_lines[0]) and server[1].asked and v._seq == 0


def test_a_photo_that_comes_slowly_is_as_old_as_it_is(server):
    head = json.dumps({'pose': [0, 0, 0], 'camera': CAMERA, 'run': 'a', 'waited_s': 0.2})
    with socket.create_connection(('127.0.0.1', server[0]), timeout=3) as line:
        line.sendall(f'POST /photo HTTP/1.1\r\nX-Auth-Token: right\r\nX-Photo: {head}\r\n'
                     f'Content-Length: {len(JPEG)}\r\n\r\n'.encode() + JPEG[:100])
        time.sleep(0.5)
        line.sendall(JPEG[100:])
        wait_for(lambda: server[1].photos)
    assert server[1].photos[0][-1] == pytest.approx(0.75, abs=0.1)


def test_a_picture_that_was_cut_off_on_the_way_is_not_shown():
    with socket.create_server(('127.0.0.1', 0)) as half:
        def answer():
            line, _ = half.accept()
            asked = b''
            while not asked.endswith(b'{}'):
                asked += line.recv(9999)
            line.sendall(b'HTTP/1.1 200 OK\r\nContent-Length: 5000\r\n\r\n\xff\xd8 half')
            line.close()
        threading.Thread(target=answer, daemon=True).start()
        with pytest.raises(Exception, match='cut off'):
            _Line(('127.0.0.1', half.getsockname()[1]), 'right').send('/picture', b'{}', {}, (200,))


def test_what_was_seen_before_the_wheels_count_anew_is_thrown_away(server, view):
    places: dict = {}
    v, _ = view(pose_at=places.get)
    with v.watched():
        wait_for(lambda: v.next_picture(0, 1.0)[1])
        server[1].go_on.clear()                         # pictures are being drawn, a photo waits for its place
        asked = len(server[1].asked)
        wait_for(lambda: len(server[1].asked) >= asked + v.LINES)
        v.offer_photo(JPEG, 5.0)
        seq, asked = v._seq, len(server[1].asked)
        v.start_again()
        assert v.state()['photo_age_s'] is None
        places[5.0] = (0.0, 0.0, 0.0)
        server[1].go_on.set()
        time.sleep(0.2)
        assert server[1].photos == [], 'taken before the start, it would stand in the wrong place'
        number, jpeg = v.next_picture(seq, 2.0)
        assert number > seq and int(jpeg.split()[-1]) > asked, 'that one was from before'


def test_a_number_that_is_none_does_not_reach_the_page(server, view):
    v, said = view()
    server[1].age = math.nan
    with v.watched():
        wait_for(lambda: said)
        json.dumps(v.state(), allow_nan=False)


def test_not_more_than_eight_pages_watch_at_once(view):
    v, _ = view()
    v.WATCHERS = 1
    with v.watched() as first, v.watched() as second:
        assert first and not second
    with v.watched() as again:
        assert again


def test_it_ends_at_once_while_the_server_is_silent(view):
    with socket.create_server(('127.0.0.1', 0)) as silent:
        v, _ = view(port=silent.getsockname()[1])
        with v.watched():
            v.offer_photo(JPEG, 1.0)
            time.sleep(0.3)
            began = time.monotonic()
            v.stop()
            assert time.monotonic() - began < 1.0 and not any(t.is_alive() for t in v._threads)


def test_the_server_refuses_what_it_cannot_use(server):
    good = {'X-Auth-Token': 'right'}
    about = {'pose': [0, 0, 0], 'camera': CAMERA, 'run': 'a'}
    state = {'robot': [0, 0, 0], 'run': 'a'}
    bad = [('/photo', JPEG, {'X-Photo': json.dumps(about)}, 401),
           ('/photo', JPEG, good, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'pose': [0, 0]})}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'pose': [0, 0, math.nan]})}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'camera': {}})}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': '[]'}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'waited_s': -1})}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'camera': {**CAMERA, 'width': math.inf}})}, 400),
           ('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'camera': MIRRORED})}, 400),
           *[('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'camera': {**CAMERA, 'lidar': lidar}})}, 400)
             for lidar in ([0.1], [math.nan, 0.0], 'ab')],
           *[('/photo', JPEG, {**good, 'X-Photo': json.dumps({**about, 'scan': scan})}, 400)
             for scan in ([[1.0]], [[1.0, math.nan]], [[1e9, 0.0]], 'abc', 5)],
           ('/picture', b'', good, 400), ('/picture', b'x', good, 400), ('/picture', b'[]', good, 400),
           ('/picture', json.dumps({**state, 'robot': [1e9, 0, 0]}).encode(), good, 400),
           ('/picture', json.dumps({**state, 'ahead': [[0, math.inf]]}).encode(), good, 400),
           *[(path, json.dumps({**state, 'run': run}).encode(), good, 400)
             for path in ('/picture', '/names') for run in ('', None, 5)],
           ('/names', b'[]', good, 400), ('/names', b'{"run": "a"}', {}, 401),
           ('/picture', b' ' * 70000, good, 400), ('/other', b'x', good, 400)]
    for path, body, headers, status in bad:
        conn = http.client.HTTPConnection('127.0.0.1', server[0], timeout=5)
        conn.request('POST', path, body, headers)
        assert conn.getresponse().status == status, (path, body[:40], headers)
        conn.close()
    assert server[1].photos == [] and server[1].asked == []
    with pytest.raises(ValueError):
        drive_view_server.make_server('127.0.0.1', 0, '', server[1])


def test_a_picture_file_that_unpacks_to_gigabytes_is_not_unpacked():
    huge = cv2.imencode('.jpg', np.zeros((2000, 1500), np.uint8))[1].tobytes()
    png = cv2.imencode('.png', np.zeros((640, 480, 3), np.uint8))[1].tobytes()
    assert drive_view_server.read_jpeg(huge) is None and drive_view_server.read_jpeg(png) is None
    good = drive_view_server.read_jpeg(JPEG)
    assert good is not None and good.shape == (640, 480, 3)


class Scene:
    """Stands for DriveScene, which needs the graphics card. photos, painted: what the drawing has been given."""
    def __init__(self, *size):
        self.photos, self.painted, self.standing = [], [], None
        self.floor_confirmed = False
        self.hold, self.drawing = threading.Event(), threading.Event()
        self.drawn, self.lean = (), 0.0
        from drive_sweep import SweepMap
        self.sweep = SweepMap()
        self.threads: dict = {}
        self.hold.set()

    def _by(self, what):
        self.threads.setdefault(what, set()).add(threading.current_thread().name)

    def forget_photos(self):
        self._by('work')
        self.standing = None

    def clear(self):
        self._by('draw')
        self.sweep.clear()
        self.photos = []

    def take(self, key, picture, depth, pose, lens, scan=None):
        self._by('work')
        self.standing = np.zeros((640, 480, 3)), np.zeros((640, 480), bool)
        return SimpleNamespace(photo=(key, pose), corners=1)

    def mark(self, key, tint, people):
        return SimpleNamespace(painted=(key, people), corners=None)

    def apply(self, change):
        self._by('draw')
        if change.corners is None:
            self.painted.append(change.painted)
        else:
            self.photos.append(change.photo)

    def prepare_sweep(self, now):
        return len(self.sweep.xy), 0

    def viewer(self, *_):
        return np.zeros(3), np.ones(3)

    def draw(self, *_):
        self.drawing.set()
        self.hold.wait(5.0)
        return np.zeros((90, 160, 3), np.uint8), np.eye(4)


@pytest.fixture
def drawer(monkeypatch):
    font = next((str(f) for f in sorted(Path('/usr/share/fonts').rglob('*.[to]t[fc]'))), None)
    if font is None:
        pytest.skip('no font on this computer')
    monkeypatch.setitem(sys.modules, 'drive_scene', SimpleNamespace(DriveScene=Scene))
    asked = []

    def depth(picture, focal, run):
        asked.append(run)
        return np.ones((640, 480), np.float32)
    d = drive_view_server.Drawer(depth, {}, font, say=asked.append)
    scenes: list = [d._scene]
    yield d, asked
    scenes[0].hold.set()
    d.close()
    assert not any(t.is_alive() for t in d._threads)


LENS = drive_view_server.Lens.read(CAMERA)


def state(run, **view):
    return drive_view_server.read_state(json.dumps({'robot': [0, 0, 0], 'run': run, **view}).encode())


def test_the_picture_for_a_narrow_window_is_narrower_and_nothing_is_cut_off_there(drawer):
    """Beside the camera the window is half as wide: a quarter of the picture on either side was not to be seen."""
    d, _ = drawer
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d._scene.painted)
    asked, sizes, draw = [], [], d._scene.draw

    def spy(*args):
        asked.append(args[-1])
        return draw(*args)
    d._scene.draw = spy
    for wide in (9.0, 1.0):
        picture = cv2.imdecode(np.frombuffer(d.picture(state('a-0', wide=wide))[0], np.uint8), cv2.IMREAD_COLOR)
        assert picture is not None
        sizes.append(picture.shape[:2])
    assert sizes == [(90, 160), (90, 90)]
    assert asked[0] == d.FOV and 2 * math.atan(math.tan(asked[1] / 2)) == pytest.approx(d.WIDE_FOV)
    picture, vp = np.arange(90 * 160 * 3).reshape(90, 160, 3), np.diag([1.0, 2.0, 1.0, 1.0])
    vp[0, 3] = 0.1                                             # a camera that looks a little to the side
    middle, moved = drive_view_server.narrowed(picture, vp, 1.0)
    for x in (-0.5, 0.0, 0.3):                                 # a place lies at the same point of the picture
        before, after = (x + 0.1 + 1) * 80, (moved @ np.array([x, 0, 0, 1.0]))[0] * 45 + 45
        assert after == pytest.approx(before - 35)
    assert (middle[:, 0] == picture[:, 35]).all()


def test_the_first_photo_of_a_start_and_one_without_distances_keep_their_people(drawer):
    d, _ = drawer
    person = Found('person', 0.9, (100, 100, 199, 299))
    d._finders = {'sharp': lambda picture: [person]}
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'z-0', 0.0, 0.5)
    wait_for(lambda: d._scene.painted)
    d._scene.hold.clear()                                      # the drawing is still busy with the last start
    busy = threading.Thread(target=d.picture, args=(state('z-0'),))
    busy.start()
    assert d._scene.drawing.wait(3.0)
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0, 1.0)
    time.sleep(0.1)
    d._scene.hold.set()
    busy.join()
    wait_for(lambda: d.found('a-0').get('stamp') == 1.0)
    assert d.found('a-0')['boxes'][0]['name'] == 'person'
    d._scene.take = lambda *_: None                            # the next photo's depth is no use
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0, 2.0)
    wait_for(lambda: d.found('a-0').get('stamp') == 2.0)
    assert [(b['word'], b['distance_m']) for b in d.found('a-0')['boxes']] == [('사람?', None)]


def test_a_person_in_the_very_first_photo_is_told_of_although_its_depth_is_no_use(drawer):
    d, _ = drawer
    d._scene.take = lambda *_: None
    d._finders = {'sharp': lambda picture: [Found('person', 0.93, (100, 100, 199, 299))]}
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0, 1.0)      # and nobody asks for a picture
    wait_for(lambda: d.found('a-0'))
    assert [(b['word'], b['distance_m']) for b in d.found('a-0')['boxes']] == [('사람?', None)]


def test_a_step_that_ends_with_a_timeout_of_its_own_does_not_hang_the_program(drawer):
    d, said = drawer
    apply = d._scene.apply

    def late(change):
        d._scene.apply = apply
        raise TimeoutError('the card')
    d._scene.apply = late
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: any('the card' in line for line in said))
    d.offer(JPEG, (1.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: len(d._scene.photos) == 1)


def test_no_name_of_the_last_start_gets_into_the_new_scene(drawer):
    """The wheels count from zero again while the names of a photo are being written down."""
    d, _ = drawer
    wall, inside, go_on = np.ones((640, 480), bool), threading.Event(), threading.Event()
    see, take = d._names.see, d._scene.take

    def slow_see(*args):
        inside.set()
        go_on.wait(5.0)
        return see(*args)

    def take_a_wall(*photo):
        change = take(*photo)
        d._scene.standing = np.full((640, 480, 3), (1.0, 0.0, 0.5), np.float32), wall
        return change
    d._scene.take, d._names.see = take_a_wall, slow_see
    d._finders = {'sharp': lambda picture: [Found('person', 0.9, (100, 100, 199, 299), wall)]}
    d.picture(state('a-1'))
    d.offer(JPEG, (5.0, 0.0, 0.0), LENS, 'a-1', 0.0)
    assert inside.wait(3.0)
    new = threading.Thread(target=d.picture, args=(state('a-2'),))
    new.start()
    time.sleep(0.05)
    go_on.set()
    new.join(3.0)
    assert d._run == 'a-2' and d._names.things == [] and d.found('a-2') == {}


def test_when_the_people_of_a_photo_cannot_be_taken_out_the_next_one_begins_anew(drawer):
    d, said = drawer
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d._scene.painted)
    begun, apply = [], d._scene.apply
    d._scene.forget_photos = lambda: begun.append(1)

    def no_masks(change):
        if change.corners is None:
            raise RuntimeError('no memory left')
        apply(change)
    d._scene.apply = no_masks
    d.offer(JPEG, (1.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: any('no memory left' in line for line in said))
    d._scene.apply = apply
    d.offer(JPEG, (2.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: len(d._scene.photos) == 3)
    assert begun == [1], 'else somebody would stand there for ever'


def test_when_a_photo_cannot_be_drawn_the_next_one_begins_anew(drawer):
    d, said = drawer
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d.picture(state('a-0')))
    begun, apply = [], d._scene.apply
    d._scene.forget_photos = lambda: begun.append(1)

    def full(change):
        raise RuntimeError('no memory left')
    d._scene.apply = full
    d.offer(JPEG, (1.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: any('no memory left' in line for line in said))
    d._scene.apply = apply
    d.offer(JPEG, (2.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: len(d._scene.photos) == 2)
    assert begun == [1], 'what is remembered would not fit what is drawn'


def test_the_drawing_program_waits_for_a_photo_and_tells_its_whole_age(drawer):
    d, asked = drawer
    assert d.picture(state('a-0')) is None
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.4)
    wait_for(lambda: d.picture(state('a-0')))
    jpeg, about = d.picture(state('a-0'))
    assert jpeg.startswith(b'\xff\xd8') and 0.4 < about['photo_age_s'] < 2.0 and asked == ['a-0']


def test_a_photo_from_before_the_last_start_does_not_bring_the_old_scene_back(drawer):
    d, said = drawer
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-9', 0.0)
    wait_for(lambda: d.picture(state('a-9')))
    d.offer(JPEG, (5.0, 0.0, 0.0), LENS, 'a-10', 0.0)
    wait_for(lambda: d.picture(state('a-10')))
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-9', 0.0)
    time.sleep(0.2)
    assert [pose[0] for _, pose in d._scene.photos] == [5.0] and d.picture(state('a-10'))
    with pytest.raises(ValueError):
        d.picture(state('a-9'))
    assert [run for run in said if run in ('a-9', 'a-10')] == ['a-9', 'a-10'], 'the depth network knows one start only'
    assert d.picture(state('b-0')) is None, 'another web server may start its own'


def test_while_a_picture_takes_long_only_the_newest_photo_waits_and_given_up_pictures_are_not_drawn(drawer):
    d, _ = drawer
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d.picture(state('a-0')))
    wait_for(lambda: d._scene.painted)                         # its names are there too
    d._scene.hold.clear()
    for _ in range(4):
        with pytest.raises(Exception):
            d.picture(state('a-0', wide=1.0), timeout=0.05)  # require a new render while the GPU is held
    for n in range(1, 5):
        d.offer(JPEG, (float(n), 0.0, 0.0), LENS, 'a-0', 0.0)
        time.sleep(0.05)
    assert [work for work, *_ in d._jobs._jobs.values()].count(d._apply) <= 2, 'one photo and its names'
    d._scene.hold.set()
    wait_for(lambda: len(d._scene.photos) == 3)
    time.sleep(0.2)
    assert [pose[0] for _, pose in d._scene.photos] == [0.0, 1.0, 4.0]


def test_pictures_come_evenly_while_the_networks_are_slow(drawer):
    """Everything in one thread made the view stutter by up to 0.3 s (#130)."""
    d, _ = drawer
    depth = d._depth

    def slow_depth(*args):
        time.sleep(0.25)
        return depth(*args)

    def slow_finder(picture):
        time.sleep(0.25)
        return []
    d._depth, d._finders = slow_depth, {'sharp': slow_finder}
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d.picture(state('a-0')))
    longest, end = 0.0, time.monotonic() + 1.0
    while time.monotonic() < end:
        d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
        t = time.monotonic()
        d.picture(state('a-0'))
        longest = max(longest, time.monotonic() - t)
    assert longest < 0.12 and len(d._scene.photos) >= 3
    assert d._scene.threads == {'draw': {'draw'}, 'work': {'look'}}, 'the graphics context belongs to one thread'


def test_the_people_of_a_photo_are_marked_also_when_the_next_photo_is_already_there(drawer):
    """They are cut out of the scene then: without the mark they would stand there for ever."""
    d, _ = drawer
    where, looked = np.zeros((640, 480), bool), threading.Event()
    where[100:300, 100:200] = True
    d._finders = {'sharp': lambda picture: looked.wait(5.0) and [Found('person', 0.9, (100, 100, 199, 299), where)]}
    for n in (1, 2):
        d.offer(JPEG, (float(n), 0.0, 0.0), LENS, 'a-0', 0.0)
        wait_for(lambda: len(d._scene.photos) == n)           # both came in before the names
    assert d._scene.painted == []
    looked.set()
    wait_for(lambda: len(d._scene.painted) == 2)
    assert [key for key, _ in d._scene.painted] == [key for key, _ in d._scene.photos]
    assert all((people == where).all() for _, people in d._scene.painted)


def test_the_answer_to_a_photo_tells_what_was_found_in_the_newest_one_that_was_looked_at(drawer):
    d, _ = drawer
    take = d._scene.take

    def take_a_wall(*photo):                        # all of it is 1 m ahead and 0.5 m above the floor
        change = take(*photo)
        d._scene.standing = np.full((640, 480, 3), (1.0, 0.0, 0.5), np.float32), np.ones((640, 480), bool)
        return change
    d._scene.take = take_a_wall
    d._finders = {'sharp': lambda picture: [Found('chair', 0.9, (100, 100, 199, 299), np.ones((640, 480), bool))]}
    d.picture(state('a-0'))                         # this start is the one that is drawn, whichever thread is first
    assert d.offer(JPEG, (2.0, 0.0, 0.0), LENS, 'a-0', 0.0) == {}
    wait_for(lambda: len(d._scene.painted) == 1)
    found = d.offer(JPEG, (2.5, 0.0, 0.0), LENS, 'a-0', 0.0)
    assert found['pose'] == [2.0, 0.0, 0.0] and 0 < found['age_s'] < 2.0
    assert [(b['name'], b['word'], b['box'], b['distance_m']) for b in found['boxes']] == [
        ('chair', '의자', [100, 100, 199, 299], 1.0)]
    assert [(t['name'], t['x'], t['y']) for t in found['things']] == [('chair', 3.0, 0.0)]
    json.dumps(found)
    assert d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-1', 0.0) == {}, 'the wheels count from zero again'


def test_the_viewer_glides_the_short_way_round_to_where_the_hand_wants_it(drawer):
    d, _ = drawer
    here = {'turn': 3.0, 'tilt': 0.2, 'dist': 1.0}
    assert d._eye_now(here, 0.0) == (3.0, 0.2, 1.0)
    there = {'turn': -3.0, 'tilt': 0.4, 'dist': 2.0}
    turn, tilt, dist = d._eye_now(there, 0.02)
    assert (turn > 3.0 or turn < -3.0) and 0.2 < tilt < 0.4 and 1.0 < dist < 2.0
    for _ in range(30):
        turn, tilt, dist = d._eye_now(there, 0.02)
    assert (turn, tilt, dist) == pytest.approx((-3.0, 0.4, 2.0), abs=1e-3)


def test_one_detector_that_fails_does_not_silence_the_others(drawer):
    d, said = drawer

    def broken(picture):
        raise RuntimeError('out of memory')
    d._finders = {'sharp': broken, 'own': lambda picture: [Found('person', 0.9, (100, 100, 199, 299))]}
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d._scene.painted)
    assert d._scene.painted[0][1].any() and any('sharp' in line and 'out of memory' in line for line in said)


def test_when_all_detectors_fail_nobody_says_that_nobody_is_there(drawer):
    d, _ = drawer

    def broken(picture):
        raise RuntimeError('out of memory')
    d._finders = {'sharp': broken, 'own': broken}
    d.picture(state('a-0'))
    d.offer(JPEG, (0.0, 0.0, 0.0), LENS, 'a-0', 0.0)
    wait_for(lambda: d.found('a-0'))
    assert d.found('a-0')['models'] == [] and read_names(json.dumps(d.found('a-0')).encode()) is None


def test_the_drawing_does_what_it_is_given_in_order_without_the_pictures_nobody_waits_for():
    done: list = []
    jobs = drive_view_server.Jobs()
    futures: List[Future] = [Future() for _ in range(4)]
    draw, given_up, left, late = futures
    jobs.put(done.append, (1,))
    jobs.put(done.append, ('given up',), given_up)
    jobs.put(done.append, ('picture',), draw)
    jobs.put(done.append, (2,))
    jobs.drop(given_up)
    for _ in range(3):
        job = jobs.get()
        assert job is not None
        job[0](*job[1])
    assert done == [1, 'picture', 2]
    jobs.put(done.append, ('never',), left)
    jobs.end()
    jobs.put(done.append, ('never',), late)
    assert jobs.get() is None and left.cancelled() and late.cancelled(), 'nobody waits for ever at the end'


def test_the_server_serves_a_limited_number_of_callers_and_recovers(server):
    idle = [socket.create_connection(('127.0.0.1', server[0]), timeout=3) for _ in range(drive_view_server.MAX_CALLERS)]
    time.sleep(0.2)
    with socket.create_connection(('127.0.0.1', server[0]), timeout=3) as more:
        try:
            assert more.recv(10) == b'', 'one too many'
        except ConnectionResetError:
            pass
    for line in idle:
        line.close()
    time.sleep(0.2)
    conn = http.client.HTTPConnection('127.0.0.1', server[0], timeout=5)
    conn.request('POST', '/picture', json.dumps({'robot': [0, 0, 0], 'run': 'a'}), {'X-Auth-Token': 'right'})
    assert conn.getresponse().status == 200
    conn.close()


def test_a_caller_for_whom_no_thread_starts_gives_the_place_back(monkeypatch):
    http_server = drive_view_server.make_server('127.0.0.1', 0, 'right', Drawer())

    def none_left(*_):
        raise RuntimeError("can't start new thread")
    monkeypatch.setattr(drive_view_server.ThreadingHTTPServer, 'process_request', none_left)
    for _ in range(drive_view_server.MAX_CALLERS + 1):
        with pytest.raises(RuntimeError):
            http_server.process_request(None, None)
    http_server.server_close()


def test_callers_who_send_a_byte_now_and_then_do_not_keep_the_places(monkeypatch):
    monkeypatch.setattr(drive_view_server.Server, 'READ_S', 0.5)
    http_server = drive_view_server.make_server('127.0.0.1', 0, 'right', Drawer())
    threading.Thread(target=http_server.serve_forever, daemon=True).start()
    slow = [socket.create_connection(('127.0.0.1', http_server.server_port), timeout=3)
            for _ in range(drive_view_server.MAX_CALLERS)]
    try:
        for _ in range(16):
            for line in slow:
                with contextlib.suppress(OSError):
                    line.sendall(b'P')
            time.sleep(0.1)
        conn = http.client.HTTPConnection('127.0.0.1', http_server.server_port, timeout=5)
        conn.request('POST', '/picture', json.dumps({'robot': [0, 0, 0], 'run': 'a'}), {'X-Auth-Token': 'right'})
        assert conn.getresponse().status == 200
        conn.close()
    finally:
        for line in slow:
            line.close()
        http_server.shutdown()
        http_server.server_close()


def test_the_way_ahead_is_an_arc_and_empty_when_the_robot_does_not_drive_forward():
    straight = way_ahead((0.0, 0.0, 0.0), 0.2, 0.0)
    assert straight[-1] == pytest.approx([0.8, 0.0], abs=1e-3)
    left = way_ahead((0.0, 0.0, 0.0), 0.2, 0.5)
    assert left[-1] == pytest.approx([0.4 * math.sin(2.0), 0.4 * (1 - math.cos(2.0))], abs=2e-3)
    for v, w in ((0.0, 0.5), (-0.1, 0.0), (math.nan, 0.0)):
        assert way_ahead((0.0, 0.0, 0.0), v, w) == []


def test_only_an_address_that_can_be_used_is_taken():
    for url in ('192.168.0.2:8791', 'https://a:1', 'http://'):
        with pytest.raises(ValueError):
            DriveView(url, '', CAMERA, lambda s: None, lambda: None, print)
    with pytest.raises(ValueError) as refused:
        DriveView('http://127.0.0.1:1', 'geheim\nX: 1', CAMERA, lambda s: None, lambda: None, print)
    assert 'geheim' not in str(refused.value)


def test_live_camera_updates_do_not_wait_for_the_idle_view_timer(view):
    v, _ = view()
    with v.watched():
        time.sleep(1.8)
        before = v._seq
        for i in range(15):
            v.offer_photo(JPEG, 70.0 + i * .066)
            time.sleep(.066)
        assert 40 <= v._seq - before <= 65, 'a live camera should keep the view ready for a 60 Hz display'


def test_server_timings_are_available_only_for_fresh_frames(server, view):
    v, _ = view()
    picture = server[1].picture

    def timed(state):
        jpeg, info = picture(state)
        return jpeg, {**info, 'ms': {'draw': 8.5, 'depth': 72, 'jpeg': 4, 'other': 'unused'}}
    server[1].picture = timed
    with v.watched():
        wait_for(lambda: v.state()['things'])
        assert v.state().get('ms') == {'draw': 8.5, 'depth': 72, 'jpeg': 4}
    assert not v.state().get('ms')


def test_finished_detection_delivered_before_next_camera_frame(server, view):
    v, _ = view()
    server[1].last = {**FOUND, 'stamp': 19.0}
    v.offer_photo(JPEG, 19.0)
    wait_for(lambda: server[1].photos)
    wait_for(lambda: v.names() is not None, .24)
    assert v.names()['stamp'] == 19.0


def test_ai_reset_keeps_the_drawn_trail_only_within_the_same_odometry(drawer):
    d, _ = drawer
    d.offer(JPEG, (0., 0., 0.), LENS, 'a-9', 0.)
    wait_for(lambda: d.picture(state('a-9')))
    trail = list(d._trail)
    assert trail and d.picture(state('a-9.1')) is None
    assert list(d._trail) == trail
    with pytest.raises(ValueError):
        d.picture(state('a-9'))
    assert d.picture(state('a-10')) is None and not d._trail
    with pytest.raises(ValueError):
        d.picture(state('a-9.1'))


def test_still_view_reuses_pixels_but_not_age_labels_geometry_or_pose(drawer, monkeypatch):
    d, _ = drawer
    draws, packed, labels = [], [], []
    draw, pack = d._scene.draw, cv2.imencode

    def spy(*args):
        draws.append(args)
        return draw(*args)

    def encode(*args):
        packed.append(1)
        return pack(*args)

    def paint(image, *args):
        labels.append(1)
        assert not image.any(), 'the background never includes labels from a previous request'
        image[:30] = 220 if len(labels) >= 3 else 100
        return []

    d._scene.draw, d._names.write = spy, paint
    monkeypatch.setattr(cv2, 'imencode', encode)
    d.offer(JPEG, (0., 0., 0.), LENS, 'a-0', 0.)
    wait_for(lambda: d._scene.painted)
    a, first = d.picture(state('a-0'))
    time.sleep(0.01)
    b, second = d.picture(state('a-0', robot=[.000001, 0, 0]))
    assert a == b and second['photo_age_s'] > first['photo_age_s']
    assert len(draws) == len(packed) == 1 and len(labels) == 2
    c, _ = d.picture(state('a-0'))
    assert c != a and len(draws) == 1 and len(packed) == 2
    d.picture(state('a-0', ahead=[[1, 1]]))
    d.picture(state('a-0', ahead=[[1, 1]], robot=[.001, 0, 0]))
    d.picture(state('a-0', wide=1.0))
    assert len(draws) == 4
    d.offer(JPEG, (0., 0., 0.), LENS, 'a-0', 0.)
    wait_for(lambda: len(d._scene.painted) == 2)
    d.picture(state('a-0', wide=1.0))
    assert len(draws) == 5


def test_parallel_detections_continue_during_depth_and_keep_newest_stamp(drawer):
    d, said = drawer
    gate, ready, sync = threading.Event(), threading.Event(), threading.Barrier(3, timeout=1)
    depth = d._depth

    def held(*args):
        ready.set()
        gate.wait(4)
        return depth(*args)

    def detect(picture):
        sync.wait()
        return [Found('person', .92, (110, 115, 211, 330))]

    d._depth = held
    d._finders = dict.fromkeys(('own', 'wide', 'sharp'), detect)
    try:
        for stamp in range(1, 5):
            d.offer(JPEG, (0., 0., 0.), LENS, 'live-0', stamp=stamp)
            assert ready.wait(1)
            wait_for(lambda: d.found('live-0').get('stamp') == stamp)
            result = d.found('live-0')
            assert len(result['models']) == 3 and result['boxes'][0]['name'] == 'person'
            assert result['boxes'][0]['distance_m'] is None and not d.found('live-1')
    finally:
        gate.set()
    wait_for(lambda: len(d._scene.painted) == 2)
    assert d.found('live-0')['stamp'] == 4
    assert len(d._scene.photos) == 2


def test_distinct_detector_stamps_only_and_no_unmatched_range():
    rate = drive_view_server.Rates()
    rate.sample(0., "run", None)
    assert rate.total == 0
    for key in range(201):
        rate.sample(key / 20., 'run', {'models': ['a'], 'stamp': key // 2})
    assert rate.total == 101
    rate.sample(10.1, 'run', {'models': [], 'stamp': 110})
    assert rate.total == 101
    rate.sample(10.2, 'run2', {'models': ['a'], 'stamp': 100})
    assert rate.total == 102
    current = {'name': 'cup', 'box': [0, 0, 20, 20], 'distance_m': None}
    prev = {**current, 'distance_m': 2., 'low': False, 'height_m': .3}
    measured = drive_view_server.Drawer._measured
    assert measured([current], [prev])[0]['distance_m'] == 2.
    assert measured([current], [prev, prev]) == [current]
    assert measured([current], [dict(prev, name='chair')]) == [current]
    assert measured([current], [dict(prev, box=[10, 0, 30, 20])]) == [current]
    assert current['distance_m'] is None


def test_sweep_survives_turn_and_outage_without_blocking_photos(server, view):
    ring = np.array([[2., 0.], [-1., 0.], [0., -1.], [0., 1.]])

    def latest(stamp, pose):
        if stamp < 3:
            return stamp - .08, ring, stamp == 1
        if stamp == 3:
            raise ValueError('lost odometry inside sweep')
        return None

    v, _ = view(sweep_at=latest)
    for stamp in range(1, 5):
        v.offer_photo(JPEG, float(stamp))
        wait_for(lambda: len(server[1].photos) == stamp)
    assert server[1].scans[0].tolist() == [[2., 0.]]
    assert server[1].scans[1:] == [None, None, None]
    assert server[1].sweeps[1][0] == pytest.approx(1.92)
    assert server[1].sweeps[1][1] == pytest.approx(ring)
    assert server[1].sweeps[2:] == [None, None]


def test_old_or_invalid_optional_sweep_is_ignored():
    for item in (None, {}, {'stamp': 2.0, 'xy': [[1., 0.]]},
                 {'stamp': 3.0, 'xy': [[float('nan'), 0.]]},
                 {'stamp': 3.0, 'xy': [[2., 0.]] * 721}):
        assert drive_view_server.read_sweep(item, 3.0) is None


def test_chair_rings_survive_transport_without_losing_range():
    rings = [[0, 0, 900, 0, 500, 990]]
    for value in (rings, [[0, 1]], [[0, 0, 999, 1001, 1, 0]], ['bad'], rings * 70):
        box = dict(FOUND['boxes'][0], rings=value)
        names = read_names(json.dumps(dict(FOUND, stamp=1, boxes=[box])).encode())
        shown = boxes_now(names, names['pose'], CAMERA)[0]
        assert shown.get('rings') == (rings if value == rings else None)
        assert shown['distance_m'] == 1.5
