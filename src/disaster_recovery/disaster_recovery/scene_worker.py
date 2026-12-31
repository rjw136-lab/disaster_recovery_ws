"""Prepares the map, the floor photo, the pins and the shapes for the web page, away from the driving commands (#127).

Drawing a map of 20 m x 20 m takes about a quarter of a second. The ROS callbacks and the 50 ms stop timer of
web_telemetry_node share one thread, so none of this may run there: two threads here always take the newest input only.
The ROS thread never waits for _lock, and nothing here keeps the interpreter to itself for long (json.dumps would).
"""
import http.client
import json
import math
import threading
import time
from collections import OrderedDict, deque
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

from disaster_recovery.camera_mount import CameraMount
from disaster_recovery.map_alignment import Pose2D, apply_pose
from disaster_recovery.map_picture import map_picture, wall_outlines
from disaster_recovery.relief_map import BLOCK_M, ReliefMap
from disaster_recovery.scan_points import Scan, points_on_the_way, seen_from
from disaster_recovery.scene_builder import DEPTH_SHAPE, TILE_M, FloorPhoto, PhotoPins, ShapeFitter, webp

Reply = Tuple[str, bytes]                           # content type, body


def _json_in_pieces(outlines: List[List[float]]) -> bytes:
    """[[numbers], ...] as JSON. No other thread runs during one json.dumps: 0.4 s for a large map in one piece."""
    size = 3000
    return ('[' + ','.join(
        '[' + ','.join(json.dumps(line[k:k + size], separators=(',', ':'))[1:-1] for k in range(0, len(line), size))
        + ']' for line in outlines) + ']').encode()


class DepthClient:
    """Asks the depth server (scripts/server/depth_server.py) for the depth of one picture."""
    TIMEOUT_S, PAUSE_S = 1.0, 5.0

    def __init__(self, url: str, token: str):
        parts = urlsplit(url)
        if parts.scheme != 'http' or not parts.hostname:
            raise ValueError(f'depth_url must look like http://<address>:<port>, not {url!r}')
        self._address, self._token = (parts.hostname, parts.port or 80), token
        self._conn: Optional[http.client.HTTPConnection] = None
        self._not_before = 0.0
        self._answered = -math.inf
        self._failure = ''

    @property
    def state(self) -> str:
        if self._failure:
            return self._failure
        return 'ok' if time.monotonic() - self._answered < self.PAUSE_S else 'waiting'

    def ask(self, jpeg: bytes) -> Optional[np.ndarray]:
        now = time.monotonic()
        if now < self._not_before:
            return None
        try:
            try:
                guess = self._exchange(jpeg)
            except (http.client.RemoteDisconnected, ConnectionResetError, BrokenPipeError):
                self.close()                        # the server ended a connection that was not used for a while
                guess = self._exchange(jpeg)
        except (OSError, http.client.HTTPException, ValueError) as exc:
            self._failure = f'unreachable: {exc}'
            self._not_before = now + self.PAUSE_S
            self.close()
            return None
        self._failure, self._answered = '', time.monotonic()
        return guess

    def _exchange(self, jpeg: bytes) -> np.ndarray:
        if self._conn is None:
            self._conn = http.client.HTTPConnection(*self._address, timeout=self.TIMEOUT_S)
        self._conn.request('POST', '/depth', jpeg, {'Content-Type': 'image/jpeg', 'X-Auth-Token': self._token})
        reply = self._conn.getresponse()
        if reply.status != 200:
            raise http.client.HTTPException(f'status {reply.status}')
        size = 2 * DEPTH_SHAPE[0] * DEPTH_SHAPE[1]
        if reply.getheader('X-Shape', '') != f'{DEPTH_SHAPE[0]}x{DEPTH_SHAPE[1]}' or reply.length != size:
            raise ValueError(f"not a depth picture: {reply.getheader('X-Shape')}, {reply.length} bytes")
        guess = np.frombuffer(reply.read(size), '<f2').reshape(DEPTH_SHAPE).astype(np.float32)
        if np.count_nonzero(guess > 0.0) < 0.9 * guess.size:
            raise ValueError('not a depth picture: no distances in it')
        return guess

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None


class SceneWorker:
    MAX_TURN, MAX_SPEED_CHANGE = 0.25, 0.04         # rad/s, m/s: above this the camera rocks and the floor is not used
    PIN_MAX_TURN = 0.3
    LIDAR_WITHIN_S = 0.15
    RELIEF_EVERY_S, PICTURE_EVERY_S = 0.2, 0.19     # more pictures of the same floor only cost time

    def __init__(self, mount: CameraMount, pose_at: Callable[[float], Optional[Pose2D]],
                 map_from_odom: Callable[[], Optional[Pose2D]], warn: Callable[[str], Any],
                 depth: Optional[DepthClient] = None):
        self._mount, self._pose_at, self._map_from_odom, self._warn = mount, pose_at, map_from_odom, warn
        self._depth = depth
        self._fitter = ShapeFitter(mount, DEPTH_SHAPE)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: List[threading.Thread] = []
        # Newest input
        self._new_map, self._new_picture = threading.Event(), threading.Event()
        self._map_in: Deque[Tuple[np.ndarray, float, Tuple[float, float]]] = deque(maxlen=1)
        self._picture_in: Deque[Tuple[bytes, float, float]] = deque(maxlen=1)
        self._scans: Deque[Tuple[float, Scan, Pose2D]] = deque(maxlen=12)
        self._detections: Deque[Tuple[float, List[Dict[str, Any]]]] = deque(maxlen=12)
        self._recent: Deque[Tuple[float, bytes]] = deque(maxlen=40)     # photos the GPU server may still answer for
        self._server_named = -math.inf                  # when it last said what is in a photo
        self._photos_cleared = -math.inf
        self._took = -math.inf
        # Raised by the ROS thread with every replaced map. What was placed in an older one is not kept.
        self._generation, self._settled = 0, 0
        self._new_place: Optional[Pose2D] = None
        # Results, guarded by _lock
        self._last_grid: Optional[Tuple[np.ndarray, float, Tuple[float, float]]] = None
        self._maps: 'OrderedDict[int, Tuple[bytes, bytes]]' = OrderedDict()
        self.map_meta: Dict[str, Any] = {'rev': 0, 'width': 0, 'height': 0, 'resolution': 0.05,
                                         'origin_x': 0.0, 'origin_y': 0.0}
        self._floor, self._pins = FloorPhoto(mount), PhotoPins()
        self._shape: Optional[Dict[str, Any]] = None
        self._shape_rev = 0
        # Written by the picture thread only. Its own lock, so that the ROS thread never waits for that work.
        self._relief, self._relief_lock, self._relief_at = ReliefMap(self._fitter), threading.Lock(), -math.inf
        self._relief_list: List[List[int]] = []

    def start(self) -> None:
        for work, name in ((self._map_loop, 'scene-map'), (self._picture_loop, 'scene-picture')):
            thread = threading.Thread(target=work, name=name, daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self) -> None:
        self._stop.set()
        self._new_map.set()
        self._new_picture.set()
        for thread in self._threads:
            thread.join(timeout=3.0)
        if self._depth is not None and not any(thread.is_alive() for thread in self._threads):
            self._depth.close()

    # ---- input, called from the ROS thread: only stores ----
    def offer_map(self, grid: np.ndarray, resolution: float, origin: Tuple[float, float]) -> None:
        self._map_in.append((grid, resolution, origin))
        self._new_map.set()

    def offer_picture(self, jpeg: bytes, stamp_s: float) -> None:
        self._recent.append((stamp_s, jpeg))
        now = time.monotonic()
        if now - self._took >= self.PICTURE_EVERY_S:
            self._took = now
            self._picture_in.append((jpeg, stamp_s, now))
            self._new_picture.set()

    def offer_scan(self, stamp_s: float, scan: Scan, lidar: Pose2D) -> None:
        self._scans.append((stamp_s, scan, lidar))

    def offer_detections(self, stamp_s: float, detections: List[Dict[str, Any]]) -> None:
        self._detections.append((stamp_s, detections))

    def offer_people(self, stamp_s: float, seen: bool) -> None:
        """From the GPU server, for every photo it has looked at: is there a person in it? As long as it answers, only
        its word makes a photo one that shows a person: the small network here takes jackets on chairs for people."""
        now = self._server_named = time.monotonic()
        jpeg = next((jpeg for t, jpeg in list(self._recent) if t == stamp_s), None) if seen else None
        pose = None if jpeg is None else self._pose_at(stamp_s)
        if jpeg is not None and pose is not None:
            with self._lock:
                if now > self._photos_cleared:
                    self._pins.add_if_new(jpeg, pose, self._map_from_odom(), now, True)

    def reset_photos(self) -> None:
        """Drop the photographed floor and pins only. Never reuse a cached pin URL."""
        with self._lock:
            self._photos_cleared = time.monotonic()
            self._recent.clear()
            self._floor.clear()
            self._pins.pins.clear()

    def map_replaced(self, map_from_odom: Optional[Pose2D]) -> None:
        """Cartographer drew a new map: the photos are carried over through odom, the floor starts again (settle)."""
        self._new_place = map_from_odom
        self._generation += 1
        self._new_picture.set()

    def settle(self) -> None:
        generation, place = self._generation, self._new_place
        if generation == self._settled:
            return
        with self._relief_lock:
            self._relief.clear()
        with self._lock:
            self._floor.clear()
            self._pins.place_again(place)
            self._shape = None
            self._relief_list = []
            self._settled = generation

    # ---- output ----
    def scan_at(self, stamp_s: float, pose: Pose2D) -> Optional[np.ndarray]:
        """The LiDAR's points at the moment of a photo, for the GPU server. Does not wait. None while the robot turns:
        the LiDAR needs 0.2 s for one round."""
        return None if self._motion(stamp_s, pose)[0] > self.MAX_TURN else self._lidar_at(stamp_s, pose, 0.0)

    def state(self, now_s: float) -> Dict[str, Any]:
        with self._lock:
            settled = self._settled == self._generation         # otherwise all of it still lies in the old map
            shape, tiles = (self._shape, self._floor.tiles) if settled else (None, {})
            return {
                'floor': {'tile_m': TILE_M, 'tiles': [[i, j, t['rev']] for (i, j), t in tiles.items()]},
                'pins': self._pins.listing(now_s) if settled else [],
                'shape': None if shape is None else {
                    'rev': shape['rev'], 'map': self._settled, 'pose': shape['pose'],
                    'age_s': round(now_s - shape['t'], 2)},
                'relief': {'block_m': BLOCK_M, 'blocks': self._relief_list if settled else []},
                'depth': 'off' if self._depth is None else self._depth.state,
            }

    def fetch(self, path: str) -> Optional[Reply]:
        """The body for one of the page's addresses, or None when there is nothing (any more)."""
        parts = urlsplit(path)
        try:
            rev = int(parse_qs(parts.query).get('rev', ['0'])[0])
            if parts.path.startswith('/api/relief/'):
                i, j = parts.path[len('/api/relief/'):].removesuffix('.bin').split('_')
                with self._relief_lock:
                    cells = self._relief.cells((int(i), int(j)))
                return None if cells is None else ('application/octet-stream', self._relief.mesh(cells))
            with self._lock:
                if parts.path in ('/api/map.png', '/api/walls.json'):
                    both = self._maps.get(rev or self.map_meta['rev'])
                    if both is None:
                        return None
                    return ('image/png', both[0]) if parts.path.endswith('.png') else ('application/json', both[1])
                if parts.path == '/api/camera.json':
                    return 'application/json', self._camera_json()
                if parts.path in ('/api/shape.bin', '/api/shape.jpg'):
                    if self._shape is None or rev not in (0, self._shape['rev']):
                        return None
                    if parts.path.endswith('.bin'):
                        return 'application/octet-stream', self._shape['depth']
                    return 'image/jpeg', self._shape['jpeg']
                if parts.path.startswith('/api/pins/'):
                    jpeg = self._pins.jpeg(int(parts.path[len('/api/pins/'):].removesuffix('.jpg')))
                    return None if jpeg is None else ('image/jpeg', jpeg)
                if not parts.path.startswith('/api/floor/'):
                    return None
                i, j = parts.path[len('/api/floor/'):].removesuffix('.webp').split('_')
                pixels = self._floor.tile_pixels((int(i), int(j)))
            return None if pixels is None else ('image/webp', webp(pixels))     # 10 ms and more: not under the lock
        except ValueError:
            return None

    def camera(self) -> Dict[str, Any]:
        k = self._mount.intrinsics
        return {'width': k.width, 'height': k.height, 'fx': k.fx, 'fy': k.fy, 'cx': k.cx, 'cy': k.cy,
                'foot_from_cam': np.round(self._mount.t_foot_cam[:3], 6).tolist(),
                'lidar': list(self._fitter.lidar_at)}

    def _camera_json(self) -> bytes:
        rows, cols = DEPTH_SHAPE
        return json.dumps({'rows': rows, 'cols': cols, **self.camera()}).encode()

    # ---- work ----
    def _map_loop(self) -> None:
        while not self._stop.is_set():
            self._new_map.wait()
            self._new_map.clear()
            if self._map_in and not self._stop.is_set():
                self._guarded(self.draw_map, *self._map_in.pop())

    def _picture_loop(self) -> None:
        while not self._stop.is_set():
            self._new_picture.wait()
            self._new_picture.clear()
            self._guarded(self.settle)
            if self._picture_in and not self._stop.is_set():
                self._guarded(self.use_picture, *self._picture_in.pop())

    def _guarded(self, work: Callable[..., Any], *args: Any) -> None:
        try:
            work(*args)
        except Exception as exc:                    # a broken picture must not end the thread; it is reported
            self._warn(f'{work.__name__}: {type(exc).__name__}: {exc}')

    def draw_map(self, grid: np.ndarray, resolution: float, origin: Tuple[float, float]) -> None:
        last = self._last_grid
        if last is not None and last[1:] == (resolution, origin) and np.array_equal(last[0], grid):
            return
        ok, png = cv2.imencode('.png', map_picture(grid), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        walls = _json_in_pieces(wall_outlines(grid, resolution, origin))
        if not ok:
            raise ValueError('the map could not be written as PNG')
        self._last_grid = (grid, resolution, origin)
        with self._lock:
            rev = self.map_meta['rev'] + 1
            self._maps[rev] = (png.tobytes(), walls)
            while len(self._maps) > 3:              # the page may still ask for the one it was told about before
                self._maps.popitem(last=False)
            self.map_meta = {'rev': rev, 'width': grid.shape[1], 'height': grid.shape[0], 'resolution': resolution,
                             'origin_x': origin[0], 'origin_y': origin[1]}

    def _wait_for(self, get: Callable[[], Any], seconds: float) -> Any:
        end = time.monotonic() + seconds
        while True:
            got = get()
            if got is not None or time.monotonic() > end or self._stop.wait(0.02):
                return got

    def use_picture(self, jpeg: bytes, stamp_s: float, received_s: Optional[float] = None) -> None:
        generation, now = self._generation, time.monotonic() if received_s is None else received_s
        pose = self._wait_for(lambda: self._pose_at(stamp_s), 0.4)
        if pose is None:
            return                                  # without the robot's place at that moment it cannot be placed
        picture = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if picture is None:
            raise ValueError('the picture could not be read')
        found = self._wait_for(lambda: self._detections_at(stamp_s), 0.15)
        # YOLO runs but has not answered for this picture: a person in it would be taken for a thing
        people_unknown = found is None and any(abs(t - stamp_s) < 2.0 for t, _ in list(self._detections))
        detections = found or []
        lidar = self._lidar_at(stamp_s, pose)
        map_from_odom = self._map_from_odom()
        x, y, yaw = pose
        if map_from_odom is not None:
            (x, y), yaw = apply_pose(map_from_odom, x, y), yaw + map_from_odom[2]
        turn, change = self._motion(stamp_s, pose)
        fitted = self._shape_of(jpeg, lidar, (x, y, yaw))
        relief = None
        if fitted is not None and now - self._relief_at >= self.RELIEF_EVERY_S and not people_unknown:
            self._relief_at = now
            with self._relief_lock:
                self._relief.add(fitted, (x, y, yaw), picture, [d['box'] for d in detections if d['person']],
                                 turn, lidar)
                relief = self._relief.listing()
        floor_seen = None
        if fitted is not None:
            # Not next to things either: the network draws their edges too wide or too narrow by a point or two
            clear = cv2.erode(fitted['floor'].astype(np.uint8), np.ones((5, 5), np.uint8), borderValue=1)
            floor_seen = cv2.resize(clear, picture.shape[1::-1], interpolation=cv2.INTER_NEAREST).astype(bool)
        with self._lock:
            if self._generation != generation or now <= self._photos_cleared:
                return                              # the map or photos changed while processing
            if turn < self.MAX_TURN and change < self.MAX_SPEED_CHANGE:
                self._floor.add(picture, (x, y, yaw), lidar, [d['box'] for d in detections], floor_seen)
            if turn < self.PIN_MAX_TURN:
                by_server = time.monotonic() - self._server_named < 2.0
                self._pins.add_if_new(jpeg, pose, map_from_odom, now,
                                      not by_server and any(d['person'] for d in detections))
            if relief is not None:
                self._relief_list = relief
            if fitted is not None:
                self._shape_rev += 1
                depth_mm = np.where(fitted['standing'], fitted['depth'] * 1000.0, 0.0)
                self._shape = {'rev': self._shape_rev, 't': now, 'jpeg': jpeg,
                               'pose': [round(v, 4) for v in (x, y, yaw)], 'depth': depth_mm.astype('<u2').tobytes()}

    def _motion(self, stamp_s: float, pose: Pose2D) -> Tuple[float, float]:
        """Turning (rad/s) and how much the speed changed (m/s) in the half second before; infinite when unknown."""
        before, earlier = self._pose_at(stamp_s - 0.25), self._pose_at(stamp_s - 0.5)
        if before is None or earlier is None:
            return math.inf, math.inf
        v1 = math.hypot(pose[0] - before[0], pose[1] - before[1]) / 0.25
        v0 = math.hypot(before[0] - earlier[0], before[1] - earlier[1]) / 0.25
        return abs(math.remainder(pose[2] - before[2], 2.0 * math.pi)) / 0.25, abs(v1 - v0)

    def _detections_at(self, stamp_s: float) -> Optional[List[Dict[str, Any]]]:
        return next((d for t, d in list(self._detections) if abs(t - stamp_s) < 1e-4), None)

    def _lidar_at(self, stamp_s: float, pose: Pose2D, wait_s: float = 0.3) -> Optional[np.ndarray]:
        pair = self._placed_scan(stamp_s, pose, wait_s)
        return None if pair is None else pair[1]

    def sweep_at(self, stamp_s: float, pose: Pose2D) -> Optional[Tuple[float, np.ndarray, bool]]:
        """Time, all deskewed hits and whether to also use them for the camera tilt fit."""
        pair = self._placed_scan(stamp_s, pose, 0.0, complete_pose=True)
        if pair is None:
            return None
        return pair[0], pair[1], self._motion(stamp_s, pose)[0] <= self.MAX_TURN

    def _placed_scan(self, stamp_s: float, pose: Pose2D, wait_s: float,
                     complete_pose: bool = False) -> Optional[Tuple[float, np.ndarray]]:
        """The scan nearest in time, as seen from the robot at the moment of the picture."""
        scans = [s for s in list(self._scans)
                 if abs(s[0] - stamp_s) <= self.LIDAR_WITHIN_S and np.isfinite(s[1].ranges).any()]
        if not scans:
            return None
        scan_stamp, scan, lidar = min(scans, key=lambda s: abs(s[0] - stamp_s))
        then = self._pose_at(scan_stamp) if not wait_s else self._wait_for(lambda: self._pose_at(scan_stamp), wait_s)
        if then is None:
            return None
        if complete_pose and (not len(scan.times) or self._pose_at(float(min(scan.times))) is None
                              or self._pose_at(float(max(scan.times))) is None):
            return None
        xy = points_on_the_way(scan.ranges, scan.angles, lidar, scan.times, self._pose_at, then)
        return scan_stamp, seen_from(pose, xy[np.isfinite(xy).all(1)])

    def _shape_of(self, jpeg: bytes, lidar: Optional[np.ndarray],
                  place: Pose2D) -> Optional[Dict[str, np.ndarray]]:
        guess = self._depth.ask(jpeg) if self._depth is not None else None
        return None if guess is None else self._fitter.fit(guess, lidar, self._relief.anchors(place))
