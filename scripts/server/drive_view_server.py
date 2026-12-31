#!/usr/bin/env python3
"""Draws the view from behind the robot on a computer with a GPU, for the web page (#129).

  POST /photo    X-Auth-Token   X-Photo: {"pose": [x, y, yaw], "camera": {...}, "run": "...", "waited_s": 0.1}
                 "stamp": any number, sent back with what was found in that photo;
                 "scan": [[x, y], ...], what the LiDAR sees ahead for the tilt fit (optional);
                 "sweep": {"stamp": t, "xy": [[x, y], ...]}, full scan in the photo robot frame (optional);
                 body: JPEG   -> 202 and {"boxes": [...], "things": [...], "pose", "stamp", "age_s"}: what was found
                 in the newest photo of this run that has been looked at; {} while there is none
  POST /names    X-Auth-Token   body: {"run"} -> 200 and the same: for when no more photos come
  POST /picture  X-Auth-Token   body: {"robot": [x, y, yaw], "ahead": [[x, y], ...], "turn", "tilt", "dist", "run"}
                 "wide": width / height of the window it is for: the picture is made narrower to fit into it
                 -> JPEG, X-View: {"photo_age_s", "photos", "things": [...], "ms": {...}}; 204 while there is no photo

Places are in the frame of the wheels (odom). A new `run` ("<web server>-<odom>[.<scene>]") starts an empty scene; what still
comes from an earlier one is left out. A picture is drawn only when somebody asks for one. The newest photo is used,
others are dropped. Nothing is written to disk. The token is read from DRIVE_VIEW_TOKEN (or DEPTH_TOKEN); without one
the program does not start.
"""
import argparse
import contextlib
import hmac
import io
import itertools
import json
import math
import os
import queue
import signal
import socket
import threading
import time
from collections import OrderedDict, deque
from concurrent.futures import Future, ThreadPoolExecutor
from concurrent.futures import wait as wait_for
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Deque, Dict, Hashable, List, NamedTuple, Optional, Tuple

import cv2
import numpy as np
from drive_names import Names, merge, overlap, where_people_are
from drive_types import Found, Lens, Pose
from PIL import Image

MAX_JPEG, MAX_PIXELS, MAX_STATE, MAX_CALLERS = 2 * 1024 * 1024, 2_000_000, 64 * 1024, 16
MODELS = {'wide': 'YOLO26x', 'sharp': 'H2-DETR-X', 'own': 'YOLO26n v3'}      # the detectors, as the page names them
FONTS = ('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', '/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf')


Sweep = Tuple[float, np.ndarray]


class Snap(NamedTuple):
    """One photo as it came in."""
    key: int
    jpeg: bytes
    pose: Pose
    lens: Lens
    run: str
    came: float
    stamp: float = 0.0                  # the control PC's own number for it
    scan: Optional[np.ndarray] = None   # frontal, for lean only
    sweep: Optional[Sweep] = None


def read_jpeg(body: bytes) -> Optional[np.ndarray]:
    """The picture, or None. The size is read before unpacking: a small file can hold a picture of many gigabytes."""
    try:
        with Image.open(io.BytesIO(body)) as head:
            if head.format != 'JPEG' or head.width * head.height > MAX_PIXELS:
                return None
    except (OSError, Image.DecompressionBombError):
        return None
    return cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)


def read_pose(value: Any) -> Pose:
    x, y, a = (float(v) for v in value)
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(a)) or max(abs(x), abs(y)) > 1e4:
        raise ValueError('not a place')
    return x, y, a


def read_state(body: bytes) -> Dict[str, Any]:
    d = json.loads(body)
    ahead = np.asarray(d.get('ahead', []), float).reshape(-1, 2)[:200]
    if not np.isfinite(ahead).all() or np.abs(ahead).max(initial=0) > 1e4:
        raise ValueError('not a way')
    view = {}
    for name, usual, low, high in (('turn', 0.0, -math.pi, math.pi), ('tilt', 0.36, 0.12, 1.5),
                                   ('dist', 1.5, 0.7, 8.0), ('wide', 9.0, 0.5, 9.0)):
        value = float(d.get(name, usual))
        if not math.isfinite(value):
            raise ValueError(name)
        view[name] = min(high, max(low, value))
    return {'robot': read_pose(d['robot']), 'ahead': ahead, 'run': read_run(d['run']), **view}


def read_run(value: Any) -> str:
    """Without a name it would count as a new start, and the scene of the others would be gone."""
    if not isinstance(value, str) or not value:
        raise ValueError('not a run')
    return value[:64]


def read_wait(value: Any) -> float:
    """How long the photo had already waited before it was sent."""
    seconds = float(value)
    if not 0 <= seconds <= 60:
        raise ValueError('not a time')
    return seconds


def read_scan(value: Any) -> Optional[np.ndarray]:
    if value is None:
        return None
    scan = np.asarray(value, float).reshape(-1, 2)[:720]
    if not np.isfinite(scan).all() or np.abs(scan).max(initial=0) > 100:
        raise ValueError('not a scan')
    return scan


def read_sweep(value: Any, stamp: float) -> Optional[Sweep]:
    """Ignore a malformed or mismatched optional scan while keeping the photo."""
    if not isinstance(value, dict):
        return None
    try:
        when = read_stamp(value['stamp'])
        pts = np.asarray(value['xy'], dtype=float)
        if (abs(when - stamp) <= 0.15 and pts.ndim == 2 and pts.shape[1] == 2
                and 0 < len(pts) <= 720 and np.isfinite(pts).all() and np.abs(pts).max() <= 4.0):
            return when, pts
    except (ValueError, KeyError, TypeError, OverflowError):
        pass
    return None


def read_stamp(value: Any) -> float:
    if not math.isfinite(number := float(value)):
        raise ValueError('not a number')
    return number


def narrowed(picture: np.ndarray, vp: np.ndarray, wide: float) -> Tuple[np.ndarray, np.ndarray]:
    """The middle of a picture, for a window of this width / height, and where a place lies in it."""
    rows, cols = picture.shape[:2]
    keep = min(cols, 2 * round(rows * wide / 2))
    if keep == cols:
        return picture, vp
    start = (cols - keep) // 2
    return np.ascontiguousarray(picture[:, start:start + keep]), np.diag([cols / keep, 1.0, 1.0, 1.0]) @ vp


def _epoch(run: str) -> Tuple[str, int, int]:
    who, _, number = run.rpartition('-')
    odom, _, scene = number.partition('.')
    if odom.isdecimal() and (not scene or scene.isdecimal()):
        return who, int(odom), int(scene or 0)
    return run, -1, 0


def came_before(run: str, other: str) -> bool:
    """Compare odometry epochs first, then manual scene resets in that epoch."""
    a, b = _epoch(run), _epoch(other)
    return a[0] == b[0] and a[1:] < b[1:]


class Jobs:
    """What the drawing thread still has to do, in order."""
    def __init__(self) -> None:
        self._jobs: 'OrderedDict[Hashable, Tuple[Callable[..., Any], tuple, Optional[Future]]]' = OrderedDict()
        self._changed, self._ended = threading.Condition(), False

    def put(self, work: Callable[..., Any], args: tuple, answer: Optional[Future] = None) -> None:
        with self._changed:
            if self._ended:
                if answer is not None:
                    answer.cancel()
                return
            self._jobs[object() if answer is None else answer] = work, args, answer
            self._changed.notify()

    def drop(self, answer: Future) -> None:
        """Nobody waits for it any more."""
        answer.cancel()
        with self._changed:
            self._jobs.pop(answer, None)

    def get(self) -> Optional[Tuple[Callable[..., Any], tuple, Optional[Future]]]:
        with self._changed:
            self._changed.wait_for(lambda: self._jobs or self._ended)
            return None if self._ended else self._jobs.popitem(last=False)[1]

    def end(self) -> None:
        """Whoever still waits for an answer is told that none comes."""
        with self._changed:
            self._ended, left = True, list(self._jobs.values())
            self._jobs.clear()
            self._changed.notify_all()
        for _, _, answer in left:
            if answer is not None:
                answer.cancel()


class Drawer:
    """Owns the scene. Pictures must come evenly, so the thread that draws does nothing else (the graphics context
    belongs to it). Detection and depth each take the latest photo. A photo selected for depth always gets its own
    masks, even when detection is slower. Only the placement thread waits for both results."""
    WIDE_EVERY = 1                      # the slowest finder may look at every n-th photo only
    TRAIL_S, YAW_S, EYE_S = 25.0, 0.35, 0.05
    FOV, WIDE_FOV = 0.95, 1.1           # rad: from top to bottom; from side to side at least, also in a narrow window

    def __init__(self, depth: Callable[[np.ndarray, float, str], np.ndarray],
                 finders: Dict[str, Callable[[np.ndarray], List[Found]]], font: str, width: int = 1536,
                 height: int = 896, smooth: int = 2, photos: int = 48, quality: int = 85,
                 say: Callable[[str], Any] = print):
        self._depth, self._finders, self._quality, self._say = depth, finders, quality, say
        self._size, self._names = (width, height, smooth, photos), Names(font)
        self._photos = threading.Condition()
        self._latest: Optional[Tuple[Snap, Future]] = None
        self._reserved: Deque[Tuple[Snap, Future]] = deque()
        self._detecting = 0
        self._preview = Names(font)
        self._live: Tuple[int, str, float, Dict[str, Any]] = 0, '', 0.0, {}
        self._to_name: 'queue.Queue[Tuple[Snap, Future, Future, Future]]' = queue.Queue(1)
        self._stop = threading.Event()
        self._jobs, self._count = Jobs(), itertools.count(1)
        self._run, self._looked = '', ''                      # of the pictures, of the photos
        self._anew = False                  # what is drawn does not fit what is remembered: the next photo begins anew
        self._working = threading.Lock()                      # changes of the scene are handed over in their order
        self._naming = threading.Lock()                       # no name of the last start is written into a new one
        self._background = None                            # only the drawing thread changes this
        self._packed: Optional[Tuple[np.ndarray, bytes]] = None
        self._shown: Optional[Snap] = None
        self._trail: Deque[Tuple[float, float, float]] = deque(maxlen=600)
        self._yaw: Optional[Tuple[float, float]] = None
        self._eye: Optional[Tuple[float, float, float]] = None
        self._found: Tuple[int, str, float, Dict[str, Any]] = 0, '', 0.0, {}
        self.ms: Dict[str, float] = {}
        ready: Future = Future()
        self._threads = [threading.Thread(target=self._draw_loop, args=(ready,), name='draw', daemon=True),
                         threading.Thread(target=self._look_loop, name='look', daemon=True),
                         threading.Thread(target=self._detect_loop, name='detect', daemon=True),
                         threading.Thread(target=self._name_loop, name='name', daemon=True)]
        self._threads[0].start()
        ready.result()
        for thread in self._threads[1:]:
            thread.start()

    def close(self) -> None:
        self._stop.set()
        with self._photos:
            self._photos.notify_all()
        self._jobs.end()
        for thread in self._threads:
            thread.join(timeout=5.0)

    # ---- called from the web server's threads ----
    def offer(self, jpeg: bytes, pose: Pose, lens: Lens, run: str, waited_s: float = 0.0, stamp: float = 0.0,
              scan: Optional[np.ndarray] = None, sweep: Optional[Sweep] = None) -> Dict[str, Any]:
        """Returns what was found in the newest photo of this run that has been looked at. stamp: only sent back."""
        now = time.monotonic()
        with self._photos:
            snap = Snap(next(self._count), jpeg, pose, lens, run, now - waited_s, stamp, scan, sweep)
            self._latest = snap, Future()
            self._photos.notify_all()
        return self.found(run)

    def found(self, run: str) -> Dict[str, Any]:
        key, of, taken, placed = self._found
        live, current, when, answer = self._live
        now = time.monotonic()
        if current != run or live <= key:
            return {**placed, 'age_s': round(now - taken, 3)} if of == run and placed else {}
        result = {**answer, 'age_s': round(now - when, 3)}
        # Never transfer a range across a reset or to an unrelated box. The 3D map updates at the depth rate.
        if of == run and placed and 0 <= when - taken <= 0.5 and now - taken <= 0.75:
            result['things'] = placed['things']
            if math.dist(placed['pose'], answer['pose']) < 0.02:
                result['boxes'] = self._measured(answer['boxes'], placed['boxes'])
        return result

    @staticmethod
    def _measured(boxes: List[dict], previous: List[dict]) -> List[dict]:
        out = []
        for box in boxes:
            matches = [b for b in previous if b['name'] == box['name'] and overlap(b['box'], box['box']) >= 0.8]
            if len(matches) == 1:
                box = {**box, **{k: matches[0][k] for k in ('distance_m', 'height_m', 'low')}}
            out.append(box)
        return out

    def picture(self, state: Dict[str, Any], timeout: float = 2.0) -> Optional[Tuple[bytes, Dict[str, Any]]]:
        """None: there is no photo yet."""
        answer: Future = Future()
        self._jobs.put(self._draw, (state,), answer)
        try:
            drawn = answer.result(timeout)
        finally:
            self._jobs.drop(answer)
        if drawn is None:
            return None
        picture, about = drawn
        t = time.perf_counter()
        # HTTP workers may finish out of order. Compare the complete labelled pixels
        # with one immutable pair, never reuse the age or detections of a previous answer.
        previous = self._packed
        if previous is not None and np.array_equal(picture, previous[0]):
            self._took('jpeg', t)
            return previous[1], about
        ok, jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if not ok:
            raise ValueError('the picture could not be packed')
        data = jpeg.tobytes()
        self._packed = picture, data
        self._took('jpeg', t)
        return data, about

    # ---- the networks ----
    def _took(self, name: str, since: float) -> None:
        now = 1000 * (time.perf_counter() - since)
        self.ms[name] = round(0.8 * self.ms.get(name, now) + 0.2 * now, 1)

    def _try(self, name: str, work: Callable[..., Any], *args: Any) -> None:
        try:
            work(*args)
        except Exception as exc:                              # a broken picture must not end the thread; it is reported
            if not self._stop.is_set():
                self._say(f'{name}: {type(exc).__name__}: {exc}')

    def _next_photo(self, last: int, depth: bool) -> Optional[Tuple[Snap, Future]]:
        with self._photos:
            while not self._stop.is_set():
                if not depth and self._reserved:
                    job = self._reserved.popleft()
                elif self._latest and self._latest[0].key > last:
                    job = self._latest
                else:
                    self._photos.wait()
                    continue
                if not depth:
                    self._detecting = job[0].key
                elif job[0].key > self._detecting:
                    # Bounded by the placement queue. Never drop the masks of a photo added to the scene.
                    self._reserved.append(job)
                    self._photos.notify_all()
                return job
        return None

    def _detect_loop(self) -> None:
        last, run = 0, ''
        with ThreadPoolExecutor(max_workers=3, thread_name_prefix='finder') as workers:
            for n in itertools.count():
                job = self._next_photo(last, False)
                if job is None:
                    return
                snap, result = job
                last = snap.key
                try:
                    picture = self._decode(snap)
                    t = time.perf_counter()
                    tasks = {name: workers.submit(find, picture) for name, find in self._finders.items()
                             if name != 'wide' or n % self.WIDE_EVERY == 0}
                    answers = {}
                    for name, task in tasks.items():
                        try:
                            answers[name] = task.result()
                        except Exception as exc:
                            self._say(f'{name}: {type(exc).__name__}: {exc}')
                    found = merge(answers.get('sharp'), answers.get('wide', []), answers.get('own', []))
                    self._took('names', t)
                    if run != snap.run:
                        self._preview.forget()
                        run = snap.run
                    self._preview.glance(found, snap.came)
                    header = {'pose': [round(v, 4) for v in snap.pose], 'stamp': snap.stamp,
                              'models': [word for name, word in MODELS.items() if name in answers]}
                    self._live = last, run, snap.came, {**header, **self._preview.report()}
                    result.set_result((header, found))
                except Exception as exc:
                    result.set_exception(exc)
                    self._say(f'detect: {type(exc).__name__}: {exc}')

    def _look_loop(self) -> None:
        last = 0
        while not self._stop.is_set():
            if self._to_name.full():
                self._stop.wait(0.002)
                continue
            job = self._next_photo(last, True)
            if job is None:
                return
            last = job[0].key
            self._try('photo', self._look, *job)

    def _decode(self, snap: Snap) -> np.ndarray:
        if came_before(snap.run, self._run) or came_before(snap.run, self._looked):
            raise ValueError('from before the last start')
        picture = read_jpeg(snap.jpeg)
        if picture is None or picture.shape[:2] != (snap.lens.height, snap.lens.width):
            raise ValueError('not the picture of this camera')
        return picture

    def _look(self, snap: Snap, detection: Future) -> None:
        picture = self._decode(snap)
        standing: Future = Future()
        drawn: Future = Future()
        self._to_name.put((snap, detection, standing, drawn))
        try:
            t = time.perf_counter()
            depth = self._depth(picture, snap.lens.fx, snap.run)
            self._took('depth', t)
            t = time.perf_counter()
            with self._working:
                if snap.run != self._looked or self._anew:
                    self._scene.forget_photos()
                    self._looked, self._anew = snap.run, False
                change = self._scene.take(snap.key, picture, depth, snap.pose, snap.lens, snap.scan)
                if change is None:
                    return
                self._jobs.put(self._apply, (snap, change), drawn)
                # Snapshot the plane fit with its points before the next photo changes it.
                points = self._scene.standing
                standing.set_result(None if points is None else (*points, self._scene.floor_confirmed))
            self._took('stand up', t)
        finally:
            if not standing.done():
                standing.set_result(None)
                drawn.cancel()
                drawn.set_running_or_notify_cancel()          # else whoever waits for it already is not told
        try:
            self._wait(drawn)                                 # else the changes would pile up behind a slow picture
        except Exception:
            self._anew = True
            raise

    def _wait(self, answer: Future) -> Any:
        """As long as it takes. A photo whose people are never marked would show them for ever."""
        while not answer.done():
            wait_for([answer], 0.5)
            if self._stop.is_set() and not answer.done():
                raise RuntimeError('the program ends')
        return answer.result()                                # or what went wrong there, once

    def _name_loop(self) -> None:
        while not self._stop.is_set():
            with contextlib.suppress(queue.Empty):
                job = self._to_name.get(timeout=0.2)
                self._try('names', self._name, *job)

    def _name(self, snap: Snap, detection: Future, waits: Future, drawn: Future) -> None:
        header, found = self._wait(detection)
        standing = self._wait(waits)
        if snap.run != self._run:                             # the first photo of a start: it is being handed over
            with contextlib.suppress(Exception):
                self._wait(drawn)
        t = time.perf_counter()
        shape = snap.lens.height, snap.lens.width
        tint, people = np.zeros((*shape, 4), np.uint8), where_people_are(found, shape)
        with self._naming:
            told: Optional[Dict[str, Any]] = None
            if snap.run == self._run:                         # else drawn is another start: only the people matter
                if standing is None:                          # the photo was left out: nobody can tell how far
                    self._names.glance(found, snap.came)
                else:
                    foot, stands, confirmed = standing
                    matrix = snap.lens.foot_from_cam
                    centre = (matrix[0][3], matrix[1][3], matrix[2][3])
                    tint, people = self._names.see(found, foot, stands, snap.pose, snap.came, centre, confirmed)
                told = self._names.report()
            elif standing is None and not came_before(snap.run, self._run):
                told = {'boxes': Names.boxes_of(found), 'things': []}       # not one photo of this start is drawn yet
            if told is not None:
                self._found = snap.key, snap.run, snap.came, {**header, **told}
        if standing is None:
            return
        with self._working:
            change = self._scene.mark(snap.key, tint, people) if snap.run == self._looked else None
            if change is not None:
                self._jobs.put(self._apply, (snap, change))
        self._took('place names', t)

    # ---- the drawing thread ----
    def _draw_loop(self, ready: Future) -> None:
        try:
            from drive_scene import DriveScene                # needs the GPU; the rest of this file does not
            self._scene = DriveScene(*self._size)
        except Exception as exc:
            ready.set_exception(exc)
            return
        ready.set_result(None)
        while (job := self._jobs.get()) is not None:
            work, args, answer = job
            if answer is not None and not answer.set_running_or_notify_cancel():
                continue
            try:
                result = work(*args)
                if answer is not None:
                    answer.set_result(result)
            except Exception as exc:
                if answer is not None:
                    answer.set_exception(exc)
                else:
                    self._anew = True
                    self._say(f'{work.__name__}: {type(exc).__name__}: {exc}')

    def _start(self, run: str) -> None:
        if came_before(run, self._run):
            raise ValueError('from before the last start')
        if run != self._run:
            with self._naming:
                self._background = self._packed = None
                self._scene.clear()
                self._names.forget()
                if _epoch(run)[:2] != _epoch(self._run)[:2]:
                    self._trail.clear()
                self._run, self._shown, self._yaw = run, None, None

    def _apply(self, snap: Snap, change: Any) -> None:
        self._start(snap.run)
        t = time.perf_counter()
        self._background = None                            # includes outlines and removals
        self._scene.apply(change)
        if change.corners is not None:
            self._shown = snap
            if snap.sweep is not None:
                when, xy = snap.sweep
                observed = snap.came - max(0., snap.stamp - when)
                self._scene.sweep.observe(xy, snap.pose, snap.lens.lidar, when, observed)
        self._took('hand over', t)

    def _eye_now(self, state: Dict[str, Any], passed: float) -> Tuple[float, float, float]:
        """The viewer glides to where the hand wants it: the hand's places come in uneven steps."""
        turn, tilt, dist = state['turn'], state['tilt'], state['dist']
        if self._eye is not None:
            was, left = self._eye, math.exp(-passed / self.EYE_S)
            turn = math.remainder(turn - math.remainder(turn - was[0], 2 * math.pi) * left, 2 * math.pi)
            tilt, dist = tilt + (was[1] - tilt) * left, dist + (was[2] - dist) * left
        self._eye = turn, tilt, dist
        return self._eye

    def _draw(self, state: Dict[str, Any]) -> Optional[Tuple[np.ndarray, Dict[str, Any]]]:
        self._start(state['run'])
        shown = self._shown
        if shown is None:
            return None
        t, now, robot = time.perf_counter(), time.monotonic(), state['robot']
        if not self._trail or math.dist(robot[:2], self._trail[-1][1:]) > 0.02:
            self._trail.append((now, robot[0], robot[1]))
        trail = [p[1:] for p in self._trail if now - p[0] < self.TRAIL_S] + [robot[:2]]
        yaw, then = self._yaw or (robot[2], now)              # the viewer turns a little later than the robot
        yaw += math.remainder(robot[2] - yaw, 2 * math.pi) * (1 - math.exp(-(now - then) / self.YAW_S))
        self._yaw = yaw, now
        eye, at = self._scene.viewer((robot[0], robot[1], yaw), *self._eye_now(state, now - then))
        fov = max(self.FOV, 2 * math.atan(math.tan(self.WIDE_FOV / 2) / state['wide']))
        # While waiting for inference the display may ask for the same view 10 times.
        # Compare with the last *render*, so encoder noise never accumulates as drift.
        low = self._names.low(now)
        scan_state = self._scene.prepare_sweep(now)
        key = (state['wide'], state['ahead'].tobytes(), tuple(trail[:-1]), tuple(low), scan_state)
        pose = (*robot, *eye, *at)
        cached = self._background
        if cached is None or cached[0] != key or math.dist(cached[1], pose) > 0.00005:
            base, vp = narrowed(*self._scene.draw(eye, at, robot, state['ahead'], trail, low, fov), state['wide'])
            self._background = key, pose, base, vp
        else:
            base, vp = cached[2:]
        picture = base.copy()                             # labels may move, fade, or expire between photos
        things = self._names.write(picture, vp, robot, now)
        self._took('draw', t)
        return picture, {'photo_age_s': round(now - shown.came, 3), 'things': things,
                         'lidar_points': scan_state[0], 'lidar_age_s': self._scene.sweep.age(now),
                         'photos': len(self._scene.drawn), 'lean_deg': round(math.degrees(self._scene.lean), 2),
                         'ms': dict(self.ms)}


class Server(ThreadingHTTPServer):
    daemon_threads = True
    READ_S = 10.0                       # a request must be in by then, also one that comes byte by byte

    def __init__(self, *args: Any):
        super().__init__(*args)
        self._places = threading.BoundedSemaphore(MAX_CALLERS)
        self.reading: Dict[Any, float] = {}                   # line -> since when its next request is awaited

    def service_actions(self) -> None:
        now = time.monotonic()
        for line, since in self.reading.copy().items():
            if now - since > self.READ_S:
                with contextlib.suppress(OSError):
                    line.shutdown(socket.SHUT_RDWR)

    def process_request(self, request: Any, client_address: Any) -> None:
        if not self._places.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:                                 # no thread was started that would give the place back
            self._places.release()
            raise

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._places.release()


class Rates:
    """Count distinct camera stamps in completed replies, independently of the display refresh rate."""

    def __init__(self) -> None:
        self.total = self._prior = self._received = 0
        self._since: Optional[float] = None
        self._recent: Deque[Tuple[str, float]] = deque(maxlen=64)
        self._lock = threading.Lock()

    def sample(self, now: float, run: str, result: Optional[dict]) -> None:
        with self._lock:
            if self._since is None:
                self._since = now
            self._received += 1
            if result and result.get('models') and 'stamp' in result:
                key = run, result['stamp']
                if key not in self._recent:
                    self._recent.append(key)
                    self.total += 1
            if now - self._since >= 10:
                print(f'photo replies: {self._received}, distinct detections: {self.total - self._prior}, '
                      f'elapsed: {now - self._since:.4f} s', flush=True)
                self._prior, self._received, self._since = self.total, 0, now


Reply = Tuple[int, Dict[str, str], bytes]


def make_server(address: str, port: int, token: str, drawer: Any, *, prefer_native: bool = False) -> Any:
    if not token:
        raise ValueError('DRIVE_VIEW_TOKEN is empty')

    rates = Rates()
    limits = {'/photo': MAX_JPEG, '/picture': MAX_STATE, '/names': MAX_STATE}
    secret = token.encode()

    def authorized(provided: str) -> bool:
        return hmac.compare_digest(provided.encode(), secret)

    def tell(status: int, what: Dict[str, Any]) -> Reply:
        return status, {'Content-Type': 'application/json'}, json.dumps(what).encode()

    def reply(path: str, photo: str, body: bytes, received: float) -> Reply:
        if not 0 < len(body) <= limits.get(path, 0):
            return 400, {}, b''
        try:
            if path == '/photo':
                about = json.loads(photo)
                run = read_run(about['run'])
                stamp = read_stamp(about.get('stamp', 0))
                sweep = read_sweep(about.get('sweep'), stamp)
                result = drawer.offer(
                    body, read_pose(about['pose']), Lens.read(about['camera']), run,
                    read_wait(about.get('waited_s', 0)) + time.monotonic() - received,
                    stamp, read_scan(about.get('scan')), **({'sweep': sweep} if sweep is not None else {}))
                response = tell(202, result)
                rates.sample(time.monotonic(), run, result)
                return response
            if path == '/names':
                return tell(200, drawer.found(read_run(json.loads(body)['run'])))
            asked = read_state(body)
        except (ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError):
            return 400, {}, b''
        try:
            drawn = drawer.picture(asked)
        except Exception as exc:
            print(f'picture: {type(exc).__name__}: {exc}', flush=True)
            return 503, {}, b''
        if drawn is None:
            return 204, {}, b''
        answer, view = drawn
        return 200, {'Content-Type': 'image/jpeg', 'X-View': json.dumps(view)}, answer

    def handle(method: str, path: str, headers: Dict[str, str], body: bytes, received: float) -> Reply:
        if method != 'POST':
            return 501, {}, b''
        if not authorized(headers.get('x-auth-token', '')):
            return 401, {}, b''
        return reply(path, headers.get('x-photo', ''), body, received)

    if prefer_native:
        try:
            from _tb3_http import Server as NativeServer
        except ImportError as exc:
            print(f'WARNING: _tb3_http unavailable ({exc}), using Python HTTP server', flush=True)
        else:
            native = NativeServer(address, port, handle, max_clients=MAX_CALLERS,
                                  read_timeout=Server.READ_S, body_limit=MAX_JPEG)
            print('drive view: using native HTTP server (_tb3_http)', flush=True)
            return native

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10                                          # a silent connection does not hold its thread for ever
        disable_nagle_algorithm = True

        def handle_one_request(self) -> None:
            http_server.reading[self.connection] = time.monotonic()
            try:
                super().handle_one_request()
            finally:
                http_server.reading.pop(self.connection, None)

        def refuse(self, status: int) -> None:
            self.send_response(status)
            self.send_header('Content-Length', '0')
            self.send_header('Connection', 'close')           # the body was not read, or not all of it
            self.end_headers()
            self.close_connection = True

        def body(self, most: int) -> Optional[bytes]:
            length = self.headers.get('Content-Length', '')
            if not (length.isascii() and length.isdigit()):
                return None
            try:
                size = int(length)
            except ValueError:
                return None
            if not 0 < size <= most:
                return None
            data = self.rfile.read(size)
            http_server.reading.pop(self.connection, None)
            return data if len(data) == size else None

        def do_POST(self) -> None:
            if not authorized(self.headers.get('X-Auth-Token', '')):
                return self.refuse(401)
            received = time.monotonic()
            data = self.body(limits.get(self.path, 0))
            if data is None:
                return self.refuse(400)
            status, headers, answer = reply(self.path, self.headers.get('X-Photo', ''), data, received)
            if status >= 400:
                return self.refuse(status)
            self.send_response(status)
            for name, value in headers.items():
                self.send_header(name, value)
            if status != 204:
                self.send_header('Content-Length', str(len(answer)))
            self.end_headers()
            if answer:
                self.wfile.write(answer)

        def log_message(self, *args: Any) -> None:            # thirty lines a second would only fill the disk
            pass

    http_server = Server((address, port), Handler)
    return http_server


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--address', default='127.0.0.1',
                        help='address to listen on, e.g. the Tailscale address of this computer')
    parser.add_argument('--port', type=int, default=8791)
    parser.add_argument('--depth', required=True, help='folder of Depth Pro 2 L')
    parser.add_argument('--own', help='weights of our YOLO26n (low things, people)')
    parser.add_argument('--wide', help='weights of YOLO26x-seg trained on Objects365')
    parser.add_argument('--h2', nargs=2, metavar=('CODE', 'WEIGHTS'), help='H2-DETR-X-seg: folder of its code, weights')
    parser.add_argument('--font', default=next((f for f in FONTS if os.path.exists(f)), ''),
                        help='font with Korean letters')
    parser.add_argument('--size', default='1536x896')
    parser.add_argument('--photos', type=int, default=48, help='how many photos stay')
    args = parser.parse_args()
    token: str = os.environ.get('DRIVE_VIEW_TOKEN', '') or os.environ.get('DEPTH_TOKEN', '')
    if not token:
        parser.error('set DRIVE_VIEW_TOKEN (or DEPTH_TOKEN): the same secret as on the control PC')
    if not args.font:
        parser.error('no font with Korean letters found: give one with --font')
    os.environ.setdefault('__GL_YIELD', 'USLEEP')             # who waits for a drawn picture sleeps too
    from drive_models import load_depth, load_h2, load_yolo, wait_asleep
    wait_asleep()
    finders: Dict[str, Callable[[np.ndarray], List[Found]]] = {}
    if args.h2:
        finders['sharp'] = load_h2(args.h2[0], args.h2[1], 0.5)
    if args.own:
        finders['own'] = load_yolo(args.own, 416, 0.3)
    if args.wide:
        finders['wide'] = load_yolo(args.wide, 640, 0.3)
    depth, blank = load_depth(args.depth), np.zeros((640, 480, 3), np.uint8)
    for _ in range(4):                                        # the first calls are slow
        depth(blank, 500.0, '')
        for find in finders.values():
            find(blank)
    width, height = map(int, args.size.split('x'))
    drawer = Drawer(depth, finders, args.font, width, height, photos=args.photos)
    server = make_server(args.address, args.port, token, drawer, prefer_native=True)
    for number in (signal.SIGINT, signal.SIGTERM):            # started in the background, SIGINT would be ignored
        signal.signal(number, signal.default_int_handler)
    print(f'drive view ready on http://{args.address}:{args.port}, names from: {sorted(finders)}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        drawer.close()


if __name__ == '__main__':
    main()
