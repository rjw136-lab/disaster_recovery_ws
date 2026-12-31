"""What the camera saw, placed in the map for the web page: floor photo, photo pins and the shape of things (#127).

Everything here comes from a real picture. Where the robot has not looked nothing is drawn. Free of ROS: numpy and cv2.
Frames: base_footprint (x forward, y left, z = 0 on the floor) and the map. LiDAR points are given in base_footprint.
The middle of the first pixel is (0, 0), as in OpenCV and in the geometry of the robot (onboard_yolo_geometry).
"""
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from disaster_recovery.camera_mount import CameraMount
from disaster_recovery.map_alignment import Pose2D, apply_pose

TILE_M, TILE_PX = 4.0, 400
DEPTH_SHAPE = (160, 120)                            # rows, columns of a depth picture (scripts/server/depth_server.py)
LIDAR_HEIGHT_M = 0.182                              # base_scan above the floor (turtlebot3_burger.urdf)
URDF_LIDAR = (-0.032, 0.0)                          # and in base_footprint, unless it was measured (camera_mount.py)


class FloorPhoto:
    """The floor joined from the pictures, in tiles of 4 m x 4 m with 1 cm per point.

    The lens is only 11 cm high. A thing 5 cm high at 1 m would be smeared to 1.8 m, and one degree of rocking moves
    the floor at 2 m by almost a metre. So only the nearest 1.2 m of each picture is used, only up to the first LiDAR
    return, and a nearer look replaces a farther one.
    """
    RANGE_M, WALL_MARGIN_M, MAX_TILES = 1.2, 0.10, 64
    FADE_PX, FADE_M = 60.0, 0.25

    def __init__(self, mount: CameraMount):
        self._mount = mount
        k = mount.intrinsics
        self._cam = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])
        self._cam_from_foot = np.linalg.inv(mount.t_foot_cam)
        self.tiles: Dict[Tuple[int, int], Dict[str, Any]] = {}
        self.rev = 0

    def clear(self) -> None:
        self.tiles.clear()
        self.rev += 1

    def add(self, picture: np.ndarray, pose: Pose2D, lidar_xy: Optional[np.ndarray],
            boxes: Sequence[Sequence[float]] = (), floor_seen: Optional[np.ndarray] = None) -> int:
        """Put the floor of one upright picture into the map; returns how many points (1 cm x 1 cm) were set.

        Without LiDAR points and without a mask of the floor (floor_seen, the size of the picture) nothing is taken:
        there would be nothing to tell the floor from a wall.
        """
        if lidar_xy is None and floor_seen is None:
            return 0
        k, res = self._mount.intrinsics, TILE_M / TILE_PX
        if picture.shape[:2] != (k.height, k.width):
            raise ValueError(f'picture {picture.shape[:2]} does not fit the camera {(k.height, k.width)}')
        col0, row0 = (math.floor((c - self.RANGE_M - 0.15) / res) for c in pose[:2])
        n = int(2 * (self.RANGE_M + 0.15) / res) + 1
        gx, gy = np.meshgrid((np.arange(n) + col0 + 0.5) * res - pose[0], (np.arange(n) + row0 + 0.5) * res - pose[1])
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y = c * gx + s * gy, c * gy - s * gx                             # cells seen from the robot
        lens = self._mount.t_foot_cam[:3, 3]
        dist = np.hypot(x - lens[0], y - lens[1])
        rows, cols = np.nonzero((x > lens[0] + 0.05) & (dist < self.RANGE_M))
        x, y, dist = x[rows, cols], y[rows, cols], dist[rows, cols]
        uv = self._pixels(np.column_stack([x, y, np.zeros_like(x)]))
        ok = (uv[:, 0] > 2) & (uv[:, 0] < k.width - 3) & (uv[:, 1] > 2) & (uv[:, 1] < k.height - 3)
        if lidar_xy is not None:
            ok &= np.hypot(x, y) < _free_range(lidar_xy)[_degree(x, y)] - self.WALL_MARGIN_M
        for box in boxes:
            x1, y1, x2, y2 = (float(v) for v in box[:4])
            ok &= ~((uv[:, 0] > x1 - 8) & (uv[:, 0] < x2 + 8) & (uv[:, 1] > y1 - 8) & (uv[:, 1] < y2 + 8))
        rows, cols, dist, uv = rows[ok] + row0, cols[ok] + col0, dist[ok], uv[ok]
        if floor_seen is not None:
            seen = floor_seen[np.rint(uv[:, 1]).astype(int), np.rint(uv[:, 0]).astype(int)]
            rows, cols, dist, uv = rows[seen], cols[seen], dist[seen], uv[seen]
        if not len(uv):
            return 0
        colour = _sample(picture, uv).astype(np.float32)
        # The edge of a picture fades into what lies there already, so that no line shows where two pictures meet
        inside = np.minimum(np.minimum(uv[:, 0], k.width - 1 - uv[:, 0]) / self.FADE_PX,
                            (self.RANGE_M - dist) / self.FADE_M)
        share = np.clip(inside, 0.0, 1.0).astype(np.float32)[:, None]
        old, known = self._there(rows, cols)
        colour = np.clip(colour * same_light(old[known], colour[known]), 0.0, 255.0)
        colour = np.where(known[:, None], old + (colour - old) * share, colour)
        self.rev += 1
        count = 0
        tile_col, tile_row = cols // TILE_PX, rows // TILE_PX
        for i, j in {(int(a), int(b)) for a, b in np.unique(np.column_stack([tile_col, tile_row]), axis=0)}:
            here = (tile_col == i) & (tile_row == j)
            tile = self.tiles.setdefault((i, j), {
                'bgr': np.zeros((TILE_PX, TILE_PX, 3), np.uint8),
                'near': np.full((TILE_PX, TILE_PX), np.inf, np.float32), 'rev': 0})
            r, q = rows[here] - j * TILE_PX, cols[here] - i * TILE_PX
            better = dist[here] < tile['near'][r, q] + 0.12                 # nearly as near is newer: take it
            r, q = r[better], q[better]
            tile['bgr'][r, q], tile['near'][r, q] = colour[here][better], dist[here][better]
            if len(r):
                tile['rev'] = self.rev
            count += len(r)
        while len(self.tiles) > self.MAX_TILES:
            del self.tiles[min(self.tiles, key=lambda key: int(self.tiles[key]['rev']))]
        return count

    def _there(self, rows: np.ndarray, cols: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """The colours that lie at these cells already, and at which of them something does."""
        colour, known = np.zeros((len(rows), 3), np.float32), np.zeros(len(rows), bool)
        tile_col, tile_row = cols // TILE_PX, rows // TILE_PX
        for (i, j), tile in self.tiles.items():
            here = np.nonzero((tile_col == i) & (tile_row == j))[0]
            if len(here):
                r, q = rows[here] - j * TILE_PX, cols[here] - i * TILE_PX
                colour[here], known[here] = tile['bgr'][r, q], np.isfinite(tile['near'][r, q])
        return colour, known

    def _pixels(self, foot_xyz: np.ndarray) -> np.ndarray:
        points = foot_xyz @ self._cam_from_foot[:3, :3].T + self._cam_from_foot[:3, 3]
        if any(self._mount.dist):
            return cv2.projectPoints(points, np.zeros(3), np.zeros(3), self._cam,
                                     np.asarray(self._mount.dist))[0].reshape(-1, 2)
        return points[:, :2] / points[:, 2:] * (self._cam[0, 0], self._cam[1, 1]) + self._cam[:2, 2]

    def tile_pixels(self, key: Tuple[int, int]) -> Optional[np.ndarray]:
        """A copy of one tile (BGR and opacity), top row = largest y, transparent where nothing was seen."""
        tile = self.tiles.get(key)
        if tile is None:
            return None
        seen = np.isfinite(tile['near']).astype(np.float32)
        soft = np.clip(cv2.GaussianBlur(seen, (0, 0), 3.0, borderType=cv2.BORDER_REPLICATE) * 2.0 - 1.0, 0.0, seen)
        return np.flipud(np.dstack([tile['bgr'], (soft * 255.0).astype(np.uint8)]))


def same_light(old: np.ndarray, new: np.ndarray) -> np.ndarray:
    """By how much to multiply each colour of a picture so that it looks like the earlier ones of the same place.

    The camera sets its exposure and white anew for every view. Without enough common points nothing is changed.
    """
    bright = (new > 12.0).all(1) & (old > 12.0).all(1) & (new < 245.0).all(1)
    if np.count_nonzero(bright) < 150:
        return np.ones(3, np.float32)
    ratio = np.median(old[bright] / new[bright], axis=0)
    return np.clip(ratio ** 0.9, 0.7, 1.4).astype(np.float32)       # 0.9: errors do not add up over many pictures


def webp(pixels: np.ndarray) -> bytes:
    ok, buf = cv2.imencode('.webp', pixels, [cv2.IMWRITE_WEBP_QUALITY, 85])
    if not ok:
        raise ValueError('the tile could not be packed')
    return buf.tobytes()


def _degree(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    return np.floor(np.degrees(np.arctan2(y, x))).astype(int) % 360


def _free_range(lidar_xy: np.ndarray) -> np.ndarray:
    """For each degree around the robot the distance (m) of the nearest return in it or 2 degrees beside it."""
    free = np.full(360, np.inf)
    if len(lidar_xy):
        np.minimum.at(free, _degree(lidar_xy[:, 0], lidar_xy[:, 1]), np.hypot(lidar_xy[:, 0], lidar_xy[:, 1]))
    return np.min([np.roll(free, k) for k in range(-2, 3)], axis=0)


def _sample(picture: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Colours between the pixels. cv2.remap takes at most 32767 columns, so the list is folded into rows."""
    n, width = len(uv), 4096
    padded = np.zeros((-(-n // width) * width, 2), np.float32)
    padded[:n] = uv
    grid = padded.reshape(-1, width, 2)
    return cv2.remap(picture, grid[..., 0], grid[..., 1], cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE).reshape(-1, 3)[:n]


class PhotoPins:
    """Pictures with the place and direction they were taken from: one for each new view, and each new person."""
    APART_M, APART_RAD, MAX_PINS = 0.8, math.radians(50.0), 200

    def __init__(self) -> None:
        self.pins: List[Dict[str, Any]] = []
        self._next_id = 1

    def add_if_new(self, jpeg: bytes, odom_pose: Pose2D, map_from_odom: Optional[Pose2D], now_s: float,
                   person: bool) -> bool:
        for pin in self.pins:
            px, py, pyaw = pin['odom']
            if (person <= pin['person'] and math.hypot(px - odom_pose[0], py - odom_pose[1]) < self.APART_M
                    and abs(math.remainder(pyaw - odom_pose[2], 2.0 * math.pi)) < self.APART_RAD):
                return False
        pin = {'id': self._next_id, 'odom': odom_pose, 'person': bool(person), 't': now_s, 'jpeg': jpeg}
        self._next_id += 1
        self._place(pin, map_from_odom)
        self.pins.append(pin)
        if len(self.pins) > self.MAX_PINS:
            old = next((p for p in self.pins if not p['person']), self.pins[0])
            self.pins.remove(old)
        return True

    @staticmethod
    def _place(pin: Dict[str, Any], map_from_odom: Optional[Pose2D]) -> None:
        x, y, yaw = pin['odom']
        if map_from_odom is not None:
            (x, y), yaw = apply_pose(map_from_odom, x, y), yaw + map_from_odom[2]
        pin['x'], pin['y'], pin['yaw'] = x, y, yaw

    def place_again(self, map_from_odom: Optional[Pose2D]) -> None:
        for pin in self.pins:
            self._place(pin, map_from_odom)

    def jpeg(self, pin_id: int) -> Optional[bytes]:
        return next((p['jpeg'] for p in self.pins if p['id'] == pin_id), None)

    def listing(self, now_s: float) -> List[Dict[str, Any]]:
        return [{'id': p['id'], 'x': round(p['x'], 2), 'y': round(p['y'], 2), 'yaw': round(p['yaw'], 3),
                 'person': p['person'], 'age_s': round(now_s - p['t'])} for p in self.pins]


class ShapeFitter:
    """Turns the guessed depth of a picture into metres, using what was measured: the floor and the LiDAR.

    A depth network guesses from one picture, so its scale is not reliable. The floor (known lens height and tilt) and
    the LiDAR returns inside the picture give true distances for part of the pixels; 1/depth is fitted to them linearly.
    """
    MAX_RANGE_M, MAX_HEIGHT_M, FIT, BINS = 3.0, 1.2, 0.10, 24

    def __init__(self, mount: CameraMount, shape: Tuple[int, int]):
        self.shape = shape                              # rows, columns of the depth picture
        self.intrinsics = k = mount.intrinsics
        sy, sx = shape[0] / k.height, shape[1] / k.width
        self._fx, self._fy = k.fx * sx, k.fy * sy
        self._cx, self._cy = (k.cx + 0.5) * sx - 0.5, (k.cy + 0.5) * sy - 0.5
        u, v = np.meshgrid(np.arange(shape[1], dtype=float), np.arange(shape[0], dtype=float))
        optical = np.stack([(u - self._cx) / self._fx, (v - self._cy) / self._fy, np.ones_like(u)], -1)
        self.t_foot_cam = mount.t_foot_cam
        self.lidar_at = URDF_LIDAR if mount.lidar is None else mount.lidar[:2]
        self.rays = optical @ mount.t_foot_cam[:3, :3].T            # base_footprint, per metre of depth
        down = -self.rays[..., 2]
        self._floor_depth = np.where(down > 0.03, mount.t_foot_cam[2, 3] / np.maximum(down, 0.03), np.inf)
        self._cam_from_foot = np.linalg.inv(mount.t_foot_cam)

    def to_camera(self, foot: np.ndarray) -> np.ndarray:
        return foot @ self._cam_from_foot[:3, :3].T + self._cam_from_foot[:3, 3]

    def pixels(self, cam: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Row and column of points in front of the lens; they may lie outside the picture."""
        u, v = cam[:, 0] / cam[:, 2] * self._fx + self._cx, cam[:, 1] / cam[:, 2] * self._fy + self._cy
        return np.rint(v).astype(int), np.rint(u).astype(int)

    def lidar_pixels(self, lidar_xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Row, column and depth (m) of the LiDAR returns that lie inside the picture."""
        cam = self.to_camera(np.column_stack([lidar_xy, np.full(len(lidar_xy), LIDAR_HEIGHT_M)]))
        cam = cam[cam[:, 2] > 0.1]
        r, c = self.pixels(cam)
        ok = (c >= 0) & (c < self.shape[1]) & (r >= 0) & (r < self.shape[0])
        return r[ok], c[ok], cam[ok, 2]

    def fit(self, guess: np.ndarray, lidar_xy: Optional[np.ndarray],
            anchors: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None) -> Optional[Dict[str, np.ndarray]]:
        """Depth in metres, and which pixels are floor and which stand on it. None when too little fits.

        anchors: row, column and depth of things kept from earlier pictures (ReliefMap.anchors).
        'alone' is the depth without them (0 when floor and LiDAR were not enough): it decides what is gone.
        """
        if guess.shape != self.shape or not np.isfinite(guess).all():
            return None
        inv = 1.0 / np.maximum(guess.astype(np.float64), 0.05)
        near_floor = self._floor_depth < 1.5
        if np.ptp(inv[near_floor]) < 0.2 * inv[near_floor].max():
            return None                                 # as good as the same depth everywhere: nothing to fit a line to
        a, b = [inv[near_floor]], [1.0 / self._floor_depth[near_floor]]
        weight = [np.full(a[0].size, 1.0 / max(a[0].size, 1))]
        start = near_floor & (np.arange(self.shape[0])[:, None] > 0.8 * self.shape[0])
        first = [start[near_floor].astype(float)]
        if lidar_xy is not None and len(lidar_xy):
            r, c, depth = self.lidar_pixels(lidar_xy)
            if len(r) >= 5:
                a.append(inv[r, c])
                b.append(1.0 / depth)
                weight.append(np.full(len(r), 1.0 / len(r)))        # as much say as the whole floor
                first.append(np.ones(len(r)))
        measured = self._line(a, b, weight, first)
        found, n = measured, sum(v.size for v in a)
        if anchors is not None:
            r, c, depth = anchors
            count = np.count_nonzero(start)
            both = self._line([*a, inv[r, c]], [*b, 1.0 / depth], [*weight, np.full(len(r), 1.0 / len(r))],
                              [*first, np.full(len(r), count / len(r))])
            # A thing may have been taken away since. What is measured now (floor, LiDAR) has the last word.
            if both is not None and (measured is None or _share(both, n) > _share(measured, n) - 0.05):
                found = both
        if found is None:
            return None
        beams = None if lidar_xy is None or not len(lidar_xy) else self.lidar_pixels(lidar_xy)
        alone = np.zeros(self.shape) if measured is None else self._bent(measured[0], inv, beams, None)[0]
        if anchors is not None and measured is not None:
            r, c, depth = anchors
            true = np.abs(np.log(depth / alone[r, c])) < 0.15   # what is no longer there must not pull at the rest
            anchors = (r[true], c[true], depth[true])
        depth_m, floor = self._bent(found[0], inv, beams, anchors)
        points, reach = self._points(depth_m)
        standing = ~floor & (points[..., 2] > 0.0) & (points[..., 2] < self.MAX_HEIGHT_M) & (reach < self.MAX_RANGE_M)
        return {'depth': depth_m, 'floor': floor, 'standing': standing, 'fit': np.asarray(_share(found, n)),
                'alone': alone}

    def _bent(self, line: np.ndarray, inv: np.ndarray, beams: Optional[Tuple[np.ndarray, ...]],
              anchors: Optional[Tuple[np.ndarray, ...]]) -> Tuple[np.ndarray, np.ndarray]:
        """Depth in metres from the line and the known distances, and which pixels are floor."""
        depth_m = 1.0 / np.maximum(np.polyval(line, inv), 0.05)
        points, reach = self._points(depth_m)
        floor = np.abs(points[..., 2]) < 0.015 + 0.03 * reach
        return np.where(floor, depth_m, depth_m * self._local_scale(depth_m, floor, beams, anchors)), floor

    def _points(self, depth_m: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        points = self.rays * depth_m[..., None] + self.t_foot_cam[:3, 3]
        return points, np.hypot(points[..., 0], points[..., 1])

    def _local_scale(self, depth_m: np.ndarray, floor: np.ndarray, beams: Optional[Tuple[np.ndarray, ...]],
                     anchors: Optional[Tuple[np.ndarray, ...]]) -> np.ndarray:
        """One line for the whole picture leaves parts of it 10 to 30 % off: the network bends each part differently.

        Every LiDAR return and every kept point says how much longer the depth should be in its direction and at its
        distance. These answers are spread to neighbouring directions and distances (things stand upright, so the row
        does not matter). Where nobody answers the line stays.
        """
        say, answer = np.zeros((self.shape[1], self.BINS)), np.zeros((self.shape[1], self.BINS))
        level = (np.log(depth_m / 0.2) / math.log(20.0) * self.BINS).clip(0, self.BINS - 1)     # 0.2 m ... 4 m
        for known, total in ((beams, 3.0), (anchors, 1.0)):
            if known is None:
                continue
            row, col, z = known
            longer = np.log(z / depth_m[row, col])
            ok = (np.abs(longer) < 0.35) & ~floor[row, col]
            cell = (col[ok], level[row[ok], col[ok]].astype(int))
            n, value = np.zeros_like(say), np.zeros_like(say)
            np.add.at(n, cell, 1.0)
            np.add.at(value, cell, longer[ok])
            w = total * np.minimum(n, 1.0 if known is beams else 5.0) / (1.0 if known is beams else 5.0)
            say += w
            answer += w * value / np.maximum(n, 1.0)
        says, answers = (cv2.GaussianBlur(v, (0, 0), sigmaX=1.2, sigmaY=2.5, borderType=cv2.BORDER_CONSTANT)
                         for v in (say, answer))
        field = answers / (says + 0.02)
        return np.exp(field[np.arange(self.shape[1])[None, :], level.astype(int)])

    def _line(self, a: List[np.ndarray], b: List[np.ndarray], weight: List[np.ndarray],
              first: List[np.ndarray]) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """The line through most of the points, which points lie on it, and the weights. first: say in the first try."""
        x, y, w, w0 = (np.concatenate(v) for v in (a, b, weight, first))
        line = np.polyfit(x[w0 > 0], y[w0 > 0], 1, w=np.sqrt(w0[w0 > 0]))
        good = np.zeros(len(x), bool)
        for _ in range(12):
            good = np.abs(np.polyval(line, x) - y) < self.FIT * y
            if w[good].sum() < 0.15 * w.sum() or np.count_nonzero(good) < 50:
                return None
            line = np.polyfit(x[good], y[good], 1, w=np.sqrt(w[good]))
        # What the picture says must make the distances. Else the line is a flat one that fits a strip of the floor.
        return (line, good, w) if line[0] * x[good].mean() > 0.3 * y[good].mean() else None


def _share(found: Tuple[np.ndarray, np.ndarray, np.ndarray], n: int) -> float:
    """How much of the first n points, by weight, lies on the line."""
    _, good, w = found
    return float(w[:n][good[:n]].sum() / w[:n].sum())
