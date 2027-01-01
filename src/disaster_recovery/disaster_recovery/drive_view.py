"""Gets the view from behind the robot from the GPU server (scripts/server/drive_view_server.py) for the page (#129).

One thread sends the newest photo with the robot's place at that moment, and gets back what the server has found in the
photos (#130). Two others ask for pictures, but only while a page is watching: the next question is on its way while the
answer to the last one is. Nothing here runs in the ROS thread. Without the server the page shows its own 3D view.
"""
import contextlib
import http.client
import json
import math
import socket
import threading
import time
from collections import OrderedDict, deque
from typing import Any, Callable, Deque, Dict, Iterator, List, Optional, Tuple
from urllib.parse import urlsplit

import numpy as np

from disaster_recovery.map_alignment import Pose2D

SweepAt = Callable[[float, Pose2D], Optional[Tuple[float, np.ndarray, bool]]]

MAX_PICTURE = 8 * 1024 * 1024
SERVER_ID = 200000                      # the numbers of its things on the page's map begin here
VIEW_START = {'turn': 0.0, 'tilt': 0.36, 'dist': 1.5, 'wide': 9.0}      # wide: of the window, width / height
VIEW_LIMITS = {'turn': (-math.pi, math.pi), 'tilt': (0.12, 1.5), 'dist': (0.7, 8.0), 'wide': (0.5, 9.0)}


def way_ahead(pose: Pose2D, v: float, w: float, seconds: float = 4.0, steps: int = 20) -> List[List[float]]:
    """Where the robot goes if the present command stays: nothing when it stands, turns in place or drives back."""
    if not (math.isfinite(v) and math.isfinite(w)) or v < 0.01:
        return []
    x, y, yaw = pose
    out = [[round(x, 4), round(y, 4)]]
    dt = seconds / steps
    for _ in range(steps):
        x, y = x + v * dt * math.cos(yaw + w * dt / 2), y + v * dt * math.sin(yaw + w * dt / 2)
        yaw += w * dt
        out.append([round(x, 4), round(y, 4)])
    return out


def read_names(answer: bytes) -> Optional[Dict[str, Any]]:
    """What the server found in a photo, or None. It goes to the page: only what is checked here gets there."""
    def numbers(values: Any, count: int, low: float = -math.inf, high: float = math.inf) -> List[float]:
        out = [float(v) for v in values]
        if len(out) != count or not all(math.isfinite(v) and low <= v <= high for v in out):
            raise ValueError('numbers')
        return out

    def perhaps(value: Any) -> Optional[float]:
        return None if value is None else numbers([value], 1, 0.0)[0]

    def size(d: Any) -> Dict[str, Any]:
        """An older server does not measure it."""
        return {'height_m': perhaps(d.get('height_m')), 'low': d.get('low') is True}

    def outline(b: Dict[str, Any]) -> Dict[str, Any]:
        rings = b.get('rings')
        if b.get('name') != 'chair' or not isinstance(rings, list) or not 1 <= len(rings) <= 32:
            return {}
        remaining = 512
        for ring in rings:
            if not isinstance(ring, list) or not 6 <= len(ring) <= remaining or len(ring) % 2:
                return {}
            if not all(type(n) is int and 0 <= n <= 1000 for n in ring):
                return {}
            remaining -= len(ring)
        return {'rings': rings}

    def box(values: Any) -> List[float]:
        x0, y0, x1, y1 = numbers(values, 4)
        if x1 < x0 or y1 < y0:
            raise ValueError('box')
        return [x0, y0, x1, y1]
    try:
        d = json.loads(answer)
        if not d or not d.get('models') or not isinstance(d['models'], list):
            return None                             # nothing has been looked at yet, or every detector there has failed
        people_first = [sorted(d[what], key=lambda one: one['name'] != 'person') for what in ('boxes', 'things')]
        return {
            'pose': numbers(d['pose'], 3), 'stamp': numbers([d['stamp']], 1)[0],
            'age_s': numbers([d['age_s']], 1, 0.0)[0], 'models': [str(m)[:40] for m in d.get('models', [])[:5]],
            'boxes': [{'name': str(b['name'])[:40], 'word': str(b['word'])[:40],
                       'score': numbers([b['score']], 1, 0.0, 1.0)[0], 'box': box(b['box']),
                       'distance_m': perhaps(b['distance_m']), **size(b), **outline(b)} for b in people_first[0][:60]],
            'things': [{'id': int(t['id']), 'name': str(t['name'])[:40], 'word': str(t['word'])[:40],
                        **dict(zip(('x', 'y'), numbers((t['x'], t['y']), 2))),
                        'score': numbers([t['score']], 1, 0.0, 1.0)[0], **size(t),
                        **({'yaw': numbers([t['yaw']], 1)[0], 'size': numbers(t['size'], 2, 0.0),
                            'side': numbers([t.get('side', 0.0)], 1)[0]} if 'size' in t else {})}
                       for t in people_first[1][:200]]}
    except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
        return None


def boxes_now(names: Dict[str, Any], pose: Pose2D, camera: Dict[str, Any]) -> List[Dict[str, Any]]:
    """The found boxes, and how far the things are, in a photo that is taken at `pose`: the robot has moved on since."""
    mount = np.asarray(camera['foot_from_cam'], float)[:3]
    turn, at, focal = mount[:, :3], mount[:, 3], np.array([camera['fx'], camera['fy']], float)
    centre, size = np.array([camera['cx'], camera['cy']], float), np.array([camera['width'], camera['height']], float)
    x, y, yaw = names['pose']
    c, s = math.cos(yaw - pose[2]), math.sin(yaw - pose[2])
    dx, dy = x - pose[0], y - pose[1]
    cn, sn = math.cos(pose[2]), math.sin(pose[2])
    moved = np.array([cn * dx + sn * dy, -sn * dx + cn * dy, 0.0])         # the old place, seen from the new one
    turned = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    if math.hypot(dx, dy) < 0.005 and abs(math.remainder(yaw - pose[2], 2 * math.pi)) < 0.005:
        return [dict(b) for b in names['boxes']]            # the robot stands: they are where they were found
    out = []
    for b in names['boxes']:
        x0, y0, x1, y1 = b['box']
        corners = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [(x0 + x1) / 2, (y0 + y1) / 2]])
        rays = np.concatenate([(corners - centre) / focal, np.ones((5, 1))], 1) @ turn.T
        far = max((b['distance_m'] or 3.0) - math.hypot(at[0], at[1]), 0.1) / max(math.hypot(*rays[4, :2]), 1e-6)
        now = (at + far * rays) @ turned.T + moved                             # its corners and middle, robot frame
        there = (now[:4] - at) @ turn
        if there[:, 2].max() < 0.05:
            continue                                # the robot has passed it
        points = there[:, :2] / np.maximum(there[:, 2:], 0.05) * focal + centre
        low, high = np.clip(points.min(0), 0, size), np.clip(points.max(0), 0, size)
        seen = np.prod(high - low)
        if seen < 0.3 * np.prod(points.max(0) - points.min(0)) and seen < 0.1 * np.prod(size):
            continue                                # most of it has left the photo, and it does not fill much of it
        if 'rings' in b and (np.any(points < 0) or np.any(points > size)):
            # A clipped bounding box would compress the silhouette onto the visible part.
            b = dict(b)
            b.pop('rings')
        out.append({**b, 'box': [round(float(v), 1) for v in (*low, *high)], 'distance_m':
                    None if b['distance_m'] is None else round(math.hypot(now[4, 0], now[4, 1]), 2)})
    return out


def on_the_map(names: Dict[str, Any], known: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """The things for the page's map: what the server has found takes the place of what the control PC has. From `known`
    only stays what no camera of this side can tell: gas, a cry for help, and what the robot has found by itself."""
    found = [{'marker_id': SERVER_ID + t['id'], 'class_name': t['name'], 'word': t['word'], 'x': t['x'], 'y': t['y'],
              'radius': 0.55 if t['name'] == 'person' else min(max(t.get('size', (0.44,))) / 2, 0.6),
              'channel': 2 if t['name'] == 'person' else 1, 'conf': t['score'], 'hits': 1, 'low_confidence': False,
              'source': 'server', **{k: t[k] for k in ('yaw', 'size', 'side', 'height_m', 'low', 'seen_s') if k in t}}
             for t in names['things'] if t['name'] != 'person' or not t['word'].endswith('?')]
    return found + [o for o in known if o['source'] == 'onboard'
                    or o['class_name'].lower() in ('gas_hazard', 'audio_distress')]


class PeopleSeen:
    """Where the server has seen people. The place stays on the map when they are out of sight, and the page writes how
    long ago it was. Only those of whom two detectors were sure: else a jacket on a chair would stay for ever (#131)."""
    NEAR_M, MANY = 1.0, 20

    def __init__(self) -> None:
        self._places: Tuple[Tuple[float, Dict[str, Any]], ...] = ()                # replaced, not changed

    def forget(self) -> None:
        self._places = ()

    def saw(self, things: List[Dict[str, Any]], when: float) -> None:
        here = {t['id'] for t in things}                    # two people beside each other are two
        for t in things:
            if t['name'] == 'person' and not t['word'].endswith('?'):
                kept = [p for p in self._places if p[1]['id'] != t['id'] and (p[1]['id'] in here or math.dist(
                    (p[1]['x'], p[1]['y']), (t['x'], t['y'])) > self.NEAR_M)]
                self._places = (*kept[1 - self.MANY:], (when, t))

    def out_of_sight(self, others: List[Tuple[float, float]], now: float) -> List[Dict[str, Any]]:
        """others: where a person is drawn anyway."""
        return [{**t, 'seen_s': round(now - when)} for when, t in self._places
                if all(math.dist((t['x'], t['y']), place) > self.NEAR_M for place in others)]


def person_text(names: Dict[str, Any]) -> str:
    """Only a person confirmed by two detectors in this photo can raise an alarm or mark a photo pin."""
    if len(set(names.get('models', ()))) < 2:
        return ''  # An older server can send a label remembered from a previous photo.
    people = [b for b in names['boxes'] if b['name'] == 'person' and b['word'] == '사람']
    if not people:
        return ''
    best = max(people, key=lambda b: b['score'])
    far = '' if best['distance_m'] is None else f' {best["distance_m"]:.1f} m'
    return f'사람 발견{far} (신뢰도 {best["score"] * 100:.0f} %)'


class _Refused(Exception):
    """The server answered, but not with what was asked for."""


def _short(exc: Exception) -> str:
    """For the page and the log. The text of an exception can hold a header, and with it the token."""
    return str(exc) if isinstance(exc, _Refused) else type(exc).__name__


class _Line:
    """One kept connection to the server."""
    TIMEOUT_S = 3.0

    def __init__(self, address: Tuple[str, int], token: str):
        self._address, self._token, self._ended = address, token, False
        self._conn: Optional[http.client.HTTPConnection] = None

    def send(self, path: str, body: bytes, headers: Dict[str, str],
             good: Tuple[int, ...]) -> Tuple[http.client.HTTPResponse, bytes]:
        try:
            return self._once(path, body, headers, good)
        except (http.client.RemoteDisconnected, ConnectionResetError, BrokenPipeError):
            self.close()                            # the server ended a connection that was not used for a while
            if self._ended:
                raise
            return self._once(path, body, headers, good)

    def _once(self, path: str, body: bytes, headers: Dict[str, str],
              good: Tuple[int, ...]) -> Tuple[http.client.HTTPResponse, bytes]:
        if self._conn is None:
            self._conn = http.client.HTTPConnection(*self._address, timeout=self.TIMEOUT_S)
        self._conn.request('POST', path, body, {'X-Auth-Token': self._token, **headers})
        reply = self._conn.getresponse()
        if reply.status not in good:
            raise _Refused(f'status {reply.status}')
        length = reply.length or 0
        if length > MAX_PICTURE:
            raise _Refused(f'{length} bytes')
        answer = reply.read(MAX_PICTURE)
        if len(answer) < length:
            raise _Refused('the answer was cut off')
        return reply, answer

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None

    def end(self) -> None:
        """From another thread: whoever waits for an answer on this line stops waiting."""
        self._ended = True
        conn = self._conn                           # its own thread may close it meanwhile
        line = None if conn is None else conn.sock
        if line is not None:
            with contextlib.suppress(OSError):
                line.shutdown(socket.SHUT_RDWR)


class DriveView:
    PAUSE_S, FRESH_S, NAMES_S = 3.0, 3.0, 2.0
    ASK_S = 0.035                                   # poll only while waiting for a new result
    WAIT_POSE_S, WATCHERS, LINES = 0.4, 8, 2
    HAND_S, DRIVE_S, REST_S = 1 / 60, 1 / 30, 1 / 10    # from one picture to the next: a hand turns the view, the
    AFTER_HAND_S, AFTER_DRIVE_S = 0.5, 1.5              # robot moves, nothing does; and how long the view still glides

    def __init__(self, url: str, token: str, camera: Dict[str, Any], pose_at: Callable[[float], Optional[Pose2D]],
                 robot_now: Callable[[], Optional[Dict[str, Any]]], warn: Callable[[str], Any],
                 looked_at: Callable[[Dict[str, Any]], Any] = lambda names: None,
                 scan_at: Callable[[float, Pose2D], Optional[np.ndarray]] = lambda stamp_s, pose: None,
                 *, sweep_at: Optional[SweepAt] = None):
        """robot_now: {'robot': (x, y, yaw), 'ahead': [[x, y], ...]} in the frame of the wheels, or None.
        looked_at: gets what the server has found, once for each photo it has looked at; must not raise or wait.
        scan_at: what the LiDAR sees from this pose at this moment, x and y in the robot's frame, or None (#134)."""
        parts = urlsplit(url)
        if parts.scheme != 'http' or not parts.hostname:
            raise ValueError(f'drive_view_url must look like http://<address>:<port>, not {url!r}')
        if not (token.isascii() and token.isprintable()):
            raise ValueError('drive_view_token may hold only plain letters, digits and signs')
        address = parts.hostname, parts.port or 80
        self._photo_line = _Line(address, token)
        self._picture_lines = [_Line(address, token) for _ in range(self.LINES)]
        self._camera, self._pose_at, self._robot_now, self._warn = camera, pose_at, robot_now, warn
        self._looked_at, self._scan_at, self._sweep_at = looked_at, scan_at, sweep_at
        self._photo_in: Deque[Tuple[bytes, float, str, float]] = deque(maxlen=1)
        self._new_photo, self._stop = threading.Event(), threading.Event()
        self._changed = threading.Condition()           # guards the five below
        self._jpeg, self._seq, self._watching = b'', 0, 0
        self._about: Dict[str, Any] = {}
        self._born, self._run = f'{time.time():.3f}', 0
        self._scene_number = 0
        self._view = dict(VIEW_START)
        self._answered, self._drawn = -math.inf, -math.inf
        self._order = -math.inf                         # when the newest answer was asked for, a picture or none
        self._asked, self._touched, self._moved = -math.inf, -math.inf, -math.inf
        self._place: Pose2D = (math.inf, 0.0, 0.0)
        self._names: Tuple[float, Optional[Dict[str, Any]]] = -math.inf, None
        self._looks: Deque[float] = deque(maxlen=12)    # when names of another photo came
        self._owed: Optional[float] = None              # stamp of the last photo, as long as its names have not come
        self._sent = -math.inf                          # when it was sent
        self._came: 'OrderedDict[float, float]' = OrderedDict()     # stamp of a photo -> when it came in here
        self._failure = {'photo': '', 'picture': ''}    # a photo that arrives does not hide that no picture comes
        self._threads: List[threading.Thread] = []

    def start(self) -> None:
        self._threads = [threading.Thread(target=self._photo_loop, name='drive-photo', daemon=True)] + [
            threading.Thread(target=self._picture_loop, args=(line,), name='drive-picture', daemon=True)
            for line in self._picture_lines]
        for thread in self._threads:
            thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._new_photo.set()
        with self._changed:
            self._changed.notify_all()
        for line in (self._photo_line, *self._picture_lines):
            line.end()
        for thread in self._threads:
            thread.join(timeout=_Line.TIMEOUT_S + 1.0)

    # ---- called from the ROS thread and the page's threads: only stores ----
    def offer_photo(self, jpeg: bytes, stamp_s: float) -> None:
        self._photo_in.append((jpeg, stamp_s, self._name_of_run(), time.monotonic()))
        self._new_photo.set()

    def start_again(self, *, keep_trail: bool = False) -> None:
        """Reset the AI scene. A manual reset keeps the odometry epoch."""
        with self._changed:
            if keep_trail:
                self._scene_number += 1
            else:
                self._run += 1
                self._scene_number = 0
            self._jpeg, self._about, self._drawn = b'', {}, -math.inf
            self._names = -math.inf, None
            self._looks.clear()
        self._owed = None
        self._photo_in.clear()

    def look(self, wanted: Dict[str, Any]) -> None:
        """Where the viewer stands. Raises ValueError or TypeError for anything that is not a number."""
        new = {}
        for name, (low, high) in VIEW_LIMITS.items():
            value = float(wanted.get(name, self._view[name]))
            if not math.isfinite(value):
                raise ValueError(name)
            new[name] = min(high, max(low, value))
        with self._changed:
            self._view, self._touched = new, time.monotonic()
            self._changed.notify_all()                  # whoever waits for the next slow turn draws now

    def names(self) -> Optional[Dict[str, Any]]:
        """What the server found last (read_names, and 'per_s': photos looked at in a second), or None: too old."""
        with self._changed:
            (taken, found), looks = self._names, list(self._looks)
        now = time.monotonic()
        if found is None or now - taken > self.NAMES_S or self._failure['photo']:
            return None                                 # the server is gone: the control PC looks itself at once
        looks = [t for t in looks if now - t < 4.0]
        return {**found, 'age_s': round(now - taken, 3),
                'per_s': round((len(looks) - 1) / (looks[-1] - looks[0]), 1) if len(looks) > 2 else None}

    def state(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._changed:
            about, watching, drawn = self._about, self._watching, self._drawn
        failure = (self._failure['picture'] if watching > 0 else '') or self._failure['photo']
        state = failure or ('ok' if now - self._answered < self.FRESH_S else 'waiting')
        drawing = watching > 0 and now - drawn < self.FRESH_S
        age = about.get('photo_age_s')
        # Pass through only timing samples from the active renderer.
        samples = about.get('ms') if drawing else None
        stages = ('depth', 'stand up', 'names', 'place names', 'hand over', 'draw', 'jpeg')
        timing = {k: samples[k] for k in stages if type(samples.get(k)) in (float, int)
                  and 0 <= samples[k] < 60000} if isinstance(samples, dict) else {}
        lidar_age = about.get('lidar_age_s')
        fusion: Dict[str, Any] = {k: about[k] for k in ('photos', 'lidar_points')
                                  if drawing and type(about.get(k)) is int}
        if drawing and type(lidar_age) in (float, int) and lidar_age >= 0:
            fusion['lidar_age_s'] = round(lidar_age + now - drawn, 3)
        return {**fusion, 'state': state, 'things': about.get('things', []) if drawing else [], 'ms': timing,
                'photo_age_s': round(age + now - drawn, 3) if drawing and isinstance(age, (int, float)) else None}

    @contextlib.contextmanager
    def watched(self) -> Iterator[bool]:
        """Pictures are drawn as long as somebody is in here. False: too many are."""
        with self._changed:
            welcome = self._watching < self.WATCHERS
            self._watching += welcome
            self._changed.notify_all()
        try:
            yield welcome
        finally:
            with self._changed:
                self._watching -= welcome

    def next_picture(self, after: int, timeout: float) -> Tuple[int, bytes]:
        """The newest picture once there is one newer than number `after`; (after, b'') when none came in time."""
        def there() -> bool:                            # not one that was drawn for a page that has gone since
            return self._seq > after and time.monotonic() - self._drawn < self.FRESH_S
        with self._changed:
            self._changed.wait_for(lambda: there() or self._stop.is_set(), timeout)
            return (self._seq, self._jpeg) if there() else (after, b'')

    # ---- work ----
    def _failed(self, what: str, exc: Exception) -> None:
        self._failure[what] = f'unreachable: {_short(exc)}'
        self._warn(f'drive view, {what}: {_short(exc)}')
        self._stop.wait(self.PAUSE_S)

    def _worked(self, what: str) -> None:
        self._failure[what], self._answered = '', time.monotonic()

    def _photo_loop(self) -> None:
        while not self._stop.is_set():
            came = self._new_photo.wait(None if self._owed is None else self.ASK_S)
            self._new_photo.clear()
            if self._stop.is_set():
                break
            try:
                if came:
                    self._send_photo(*self._photo_in.pop())
                else:
                    self._ask_names()
            except IndexError:
                continue                                # a new start threw it away
            except Exception as exc:                    # whatever it is: the next photo gets its chance
                self._photo_line.close()
                self._failed('photo', exc)
        self._photo_line.close()

    def _send_photo(self, jpeg: bytes, stamp: float, run: str, came: float) -> None:
        end = time.monotonic() + self.WAIT_POSE_S
        while (pose := self._pose_at(stamp)) is None and time.monotonic() < end and not self._stop.wait(0.01):
            pass
        if pose is None or run != self._name_of_run():
            return                                      # without the robot's place at that moment it cannot be placed
        # A missing laser or a gap in the poses during a sweep must never hold up a photo.
        scan = sweep = None
        try:
            if self._sweep_at is None:
                scan = self._scan_at(stamp, pose)
            else:
                sample = self._sweep_at(stamp, pose)
                if sample is not None:
                    when, hits, steady = sample
                    if abs(stamp - when) <= 0.15 and 0 < len(hits) <= 720 and np.isfinite(hits).all():
                        sweep = {'stamp': when, 'xy': np.round(hits, 3).tolist()}
                        if steady:
                            scan = hits
            if scan is not None:                        # only the front participates in the lean fit
                scan = scan[(scan[:, 0] > 0.0) & (np.abs(scan[:, 1]) < scan[:, 0] + 0.1)]
        except (ValueError, IndexError, TypeError, ArithmeticError, RuntimeError):
            scan = sweep = None
        about = json.dumps({'pose': [round(v, 5) for v in pose], 'camera': self._camera, 'run': run, 'stamp': stamp,
                            'sweep': sweep, 'scan': None if scan is None else np.round(scan, 3).tolist(),
                            'waited_s': round(time.monotonic() - came, 3)}, separators=(',', ':'))
        asked = time.monotonic()
        _, answer = self._photo_line.send('/photo', jpeg, {'Content-Type': 'image/jpeg', 'X-Photo': about}, (202,))
        self._worked('photo')
        self._owed, self._sent = stamp, asked
        self._came[stamp] = came
        while len(self._came) > 20:
            self._came.popitem(last=False)
        self._take_names(answer, asked, run)

    def _ask_names(self) -> None:
        """The answer to a photo tells of the ones before it. When the camera stops, the last one must be asked for."""
        run, asked = self._name_of_run(), time.monotonic()
        if asked - self._sent > self.NAMES_S:
            self._owed = None                           # they would be too old now
            return
        with contextlib.suppress(_Refused):             # an older server does not know the question
            _, answer = self._photo_line.send('/names', json.dumps({'run': run}).encode(),
                                              {'Content-Type': 'application/json'}, (200,))
            self._take_names(answer, asked, run)

    def _take_names(self, answer: bytes, asked: float, run: str) -> None:
        found, now = read_names(answer) if answer else None, time.monotonic()
        if found is None:
            if answer not in (b'', b'{}'):              # every detector has failed there: its last word is over
                with self._changed:
                    self._names = self._names[0], None
            return
        if found['stamp'] == self._owed:
            self._owed = None
        found['run'] = run
        taken = asked - found['age_s']                  # the way back of the answer counts as well
        taken = min(taken, self._came.get(found['stamp'], taken))    # the photo's own way there counts too
        with self._changed:
            if run != self._name_of_run() or taken < self._names[0]:
                return
            new = self._names[1] is None or self._names[1]['stamp'] != found['stamp']
            if new:
                self._looks.append(now)
            self._names = taken, found
        if new and now - taken < self.NAMES_S:          # what is older is no news: nobody is told of a person then
            self._looked_at(found)

    @property
    def run(self) -> str:
        """The start that counts now."""
        return self._name_of_run()

    def _name_of_run(self) -> str:
        suffix = f'.{self._scene_number}' if self._scene_number else ''
        return f'{self._born}-{self._run}{suffix}'

    def _my_turn(self) -> bool:
        """Waits until the next picture is due, evenly over all lines. False: the end."""
        with self._changed:
            while not self._stop.is_set():
                now = time.monotonic()
                # A stationary robot can still be watching a moving scene.
                # Render the latest scene on the display clock. Detection has its own cadence.
                active = now - self._touched < self.AFTER_HAND_S or now - self._sent < 0.35
                period = (self.HAND_S if active else
                          self.DRIVE_S if now - self._moved < self.AFTER_DRIVE_S else self.REST_S)
                left = self._asked + period - now
                if self._watching > 0 and left <= 0:
                    self._asked = now if left < -period else self._asked + period
                    return True
                self._changed.wait(left if self._watching > 0 else None)
        return False

    def _picture_loop(self, line: _Line) -> None:
        while self._my_turn():
            try:
                drawn = self._fetch_picture(line)
            except Exception as exc:
                line.close()
                self._failed('picture', exc)
                continue
            if not drawn:
                self._stop.wait(0.2)
        line.close()

    def _note_place(self, place: Pose2D) -> None:
        x, y, yaw = self._place
        if math.hypot(place[0] - x, place[1] - y) > 0.002 or abs(math.remainder(place[2] - yaw, 2 * math.pi)) > 0.005:
            self._place, self._moved = place, time.monotonic()

    def _fetch_picture(self, line: _Line) -> bool:
        """False: there is nothing to draw yet, because no place of the robot or no photo is known."""
        run, now, asked = self._name_of_run(), self._robot_now(), time.monotonic()
        if now is None:
            return False
        self._note_place(now['robot'])
        body = json.dumps({**now, **self._view, 'run': run}).encode()
        reply, jpeg = line.send('/picture', body, {'Content-Type': 'application/json'}, (200, 204))
        if reply.status == 204:
            self._worked('picture')
            with self._changed:                         # the server was started again: it has no photo yet
                if run == self._name_of_run() and asked >= self._order:     # else the other line has a newer picture
                    self._jpeg, self._about, self._drawn, self._order = b'', {}, -math.inf, asked
            return False
        about = json.loads(reply.getheader('X-View', '{}'))
        if not jpeg.startswith(b'\xff\xd8') or not isinstance(about, dict):
            raise _Refused('not a picture')
        json.dumps(about, allow_nan=False)              # it goes into the state for the page, which no NaN may break
        self._worked('picture')
        with self._changed:
            if run != self._name_of_run():
                return False                            # drawn before the wheels began to count anew
            if asked < self._order:
                return True                             # the other line was faster with a newer one
            self._jpeg, self._about, self._seq, self._drawn = jpeg, about, self._seq + 1, asked
            self._order = asked
            self._changed.notify_all()
        return True
