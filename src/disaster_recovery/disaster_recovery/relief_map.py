"""Everything standing that the camera has passed, as one coloured surface in the map (#127).

The lens sees 49 degrees. So that the page shows more than that, the depth pictures are averaged in a grid of 2.5 cm
cells around the driven way (a truncated signed distance, Curless and Levoy (1996), A Volumetric Method for Building
Complex Models from Range Images, SIGGRAPH). One surface is drawn through it, so the same wall seen in ten pictures
is one wall and not ten. Nothing is made up: a cell that no picture showed stays empty, and there is no surface there.
What is gone disappears again: the camera looks through its place, or the LiDAR does.

Free of ROS: numpy and cv2. Frames as in scene_builder. Not thread safe by itself: SceneWorker guards it with its lock.
"""
import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from disaster_recovery.map_alignment import Pose2D
from disaster_recovery.scene_builder import LIDAR_HEIGHT_M, ShapeFitter, same_light

CELL_M, SIDE, LAYERS = 0.025, 40, 24                    # a block is 1 m x 1 m and 0.6 m high
BLOCK_M = CELL_M * SIDE
PAD = 3                                                 # cells taken from the neighbours, so that no seam shows
JOIN_M = 0.1                                            # added to x and y in what is sent, so that they are never < 0
FOOT_LAYERS, ROOF_LAYER, CRUMB = 7, 9, 5                # 0.175 m; 0.225 m, the robot is 0.19 m high; columns
Key = Tuple[int, int]
Anchors = Tuple[np.ndarray, np.ndarray, np.ndarray]     # row, column, depth in metres
Block = Dict[str, Any]
Cells = Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]


class ReliefMap:
    RANGE_M, MIN_FIT, MAX_TURN = 2.2, 0.5, 0.5          # m; share of the fit; rad/s
    MAX_WEIGHT = 6.0                                    # so many looks count, then the oldest fade
    SEEN = 0.8                                          # weight from which a cell counts as seen
    MAX_BLOCKS = 400                                    # 400 m2 around the way, some 60 MB
    ROBOT_M = 0.09
    GONE_LIDAR = 5                                      # scans through a column before it is cleared
    BEAM = int(LIDAR_HEIGHT_M / CELL_M)                 # the layer the LiDAR looks through

    def __init__(self, fitter: ShapeFitter):
        self._fitter = fitter
        self._blocks: Dict[Key, Block] = {}
        self._count = 0
        self._light = np.ones(3, np.float32)                    # from the picture before, 0.2 s earlier
        self._height = (np.arange(LAYERS) + 0.5) * CELL_M

    def clear(self) -> None:
        self._blocks = {}

    # ---- output ----
    def listing(self) -> List[List[int]]:
        return [[i, j, b['rev']] for (i, j), b in self._blocks.items() if b['rev']]

    @staticmethod
    def mesh(cells: Cells) -> bytes:
        """Two uint32 (points, corners), then x, y, z, 0 (uint16), RGBA, corners.

        x and y are in mm from the corner of the block, plus JOIN_M; z in mm above the floor.
        """
        xyz, rgb, corners = _surface(*cells)
        place = np.zeros((len(xyz), 4), '<u2')
        place[:, :3] = np.round(xyz * 1000.0)
        colour = np.full((len(xyz), 4), 255, np.uint8)
        colour[:, :3] = rgb[:, ::-1]                            # cv2 pictures are BGR
        return np.array([len(xyz), corners.size], '<u4').tobytes() + place.tobytes() + colour.tobytes() + \
            corners.astype('<u2').tobytes()

    def anchors(self, pose: Pose2D) -> Optional[Anchors]:
        """What the camera should see from pose if nothing has changed: the nearest kept surface for some pixels."""
        f, r, points = self._fitter, self.RANGE_M + 0.8, []
        for (i, j), block in self._blocks.items():
            if math.hypot((i + 0.5) * BLOCK_M - pose[0], (j + 0.5) * BLOCK_M - pose[1]) < r + 0.7:
                points.append(self._points(block) + (i * BLOCK_M, j * BLOCK_M, 0.0))
        if not points:
            return None
        cam = f.to_camera(_to_foot(np.concatenate(points), pose))
        cam = cam[cam[:, 2] > 0.15]
        row, col = f.pixels(cam)
        ok = (row >= 0) & (row < f.shape[0]) & (col >= 0) & (col < f.shape[1])
        nearest = np.full(f.shape, np.inf, np.float32)
        np.minimum.at(nearest, (row[ok], col[ok]), cam[ok, 2])
        around = cv2.erode(np.where(np.isfinite(nearest), nearest, 1e6).astype(np.float32), np.ones((9, 9), np.uint8))
        row, col = np.nonzero(nearest < around * 1.08)          # the rest is hidden behind something nearer
        return (row, col, nearest[row, col].astype(float)) if len(row) >= 100 else None

    # ---- input ----
    def add(self, fitted: Dict[str, np.ndarray], pose: Pose2D, picture: np.ndarray, people: Sequence[Sequence[float]],
            turning: float, lidar_xy: Optional[np.ndarray]) -> None:
        """Average one fitted depth picture into the grid; people are left out, they walk on."""
        if turning > self.MAX_TURN:
            return
        if float(fitted['fit']) > self.MIN_FIT:
            look, pairs = self._look(fitted, picture, people), []
            for key in self._blocks_in_sight(pose):
                pairs.append(self._average(key, pose, look))
            old, new = (np.concatenate(side) for side in zip(*pairs))
            self._light = same_light(old, new)
        self._robot_stands_here(pose)
        if lidar_xy is not None and len(lidar_xy):
            self._clear_where_lidar_passes(pose, _beams(lidar_xy, self._fitter.lidar_at))
        while len(self._blocks) > self.MAX_BLOCKS:              # the one that was not seen for the longest time
            del self._blocks[min(self._blocks, key=lambda k: self._blocks[k]['last'])]

    def _robot_stands_here(self, pose: Pose2D) -> None:
        for key in {(math.floor((pose[0] + a) / BLOCK_M), math.floor((pose[1] + b) / BLOCK_M))
                    for a in (-self.ROBOT_M, self.ROBOT_M) for b in (-self.ROBOT_M, self.ROBOT_M)}:
            block = self._blocks.get(key)
            if block is not None:
                x, y = _columns(key)
                under = np.hypot(x - pose[0], y - pose[1]) < self.ROBOT_M
                if (block['d'][under, :self.BEAM + 1] < 0).any():
                    for name, empty in (('d', 1.0), ('w', self.MAX_WEIGHT), ('c', 0.0)):
                        block[name][under, :self.BEAM + 1] = empty
                    self._changed(key)

    def _look(self, fitted: Dict[str, np.ndarray], picture: np.ndarray,
              people: Sequence[Sequence[float]]) -> Dict[str, np.ndarray]:
        f, depth = self._fitter, fitted['depth'].astype(np.float32)
        points = f.rays * depth[..., None]
        normal = np.cross(_along(points, 1), _along(points, 0))
        facing = np.abs((normal * f.rays).sum(-1)) / np.maximum(
            np.linalg.norm(normal, axis=-1) * np.linalg.norm(f.rays, axis=-1), 1e-9)
        near = cv2.erode(np.maximum(depth, fitted['alone'].astype(np.float32) / 1.15 - 0.03), np.ones((3, 3), np.uint8))
        front = depth < cv2.erode(depth, np.ones((3, 3), np.uint8)) * 1.12      # not the slope from a thing to its back
        usable = np.ones(depth.shape, bool)
        k = f.intrinsics
        for x0, y0, x1, y1 in (b[:4] for b in people):
            sx, sy = depth.shape[1] / k.width, depth.shape[0] / k.height
            usable[max(0, int(y0 * sy)):int(y1 * sy) + 2, max(0, int(x0 * sx)):int(x1 * sx) + 2] = False
        colour = cv2.resize(picture, depth.shape[::-1], interpolation=cv2.INTER_AREA).astype(np.float32)
        return {'depth': depth, 'near': near, 'facing': facing.astype(np.float32), 'floor': fitted['floor'],
                'surface': front & fitted['standing'] & (facing > 0.12), 'usable': usable, 'colour': colour}

    def _blocks_in_sight(self, pose: Pose2D) -> List[Key]:
        i0, i1, j0, j1 = (math.floor((v + s * self.RANGE_M) / BLOCK_M) for v in pose[:2] for s in (-1, 1))
        return [(i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1)]

    def _average(self, key: Key, pose: Pose2D, look: Dict[str, np.ndarray]) -> Tuple[np.ndarray, np.ndarray]:
        """Returns the colours that both the block and the picture had for the same cells."""
        f, nothing = self._fitter, (np.zeros((0, 3), np.float32), np.zeros((0, 3), np.float32))
        foot = _to_foot(np.column_stack([*_columns(key), np.zeros(SIDE * SIDE)]), pose)
        sideways = f.intrinsics.width / 2.0 / f.intrinsics.fx * 1.1
        lens = f.t_foot_cam[:3, 3]
        columns = np.nonzero((foot[:, 0] - lens[0] > 0.12) & (np.hypot(foot[:, 0], foot[:, 1]) < self.RANGE_M) & (
            np.abs(foot[:, 1]) < sideways * (foot[:, 0] - lens[0]) + 0.05))[0]
        if not len(columns):
            return nothing
        at = np.repeat(foot[columns], LAYERS, axis=0)
        at[:, 2] = np.tile(self._height, len(columns))
        cam = f.to_camera(at)
        row, col = f.pixels(cam)
        z = cam[:, 2].astype(np.float32)
        ok = (z > 0.12) & (row >= 0) & (row < f.shape[0]) & (col >= 0) & (col < f.shape[1])
        n = np.nonzero(ok)[0]
        n = n[look['usable'][row[n], col[n]]]
        row, col, z = row[n], col[n], z[n]
        cut = 0.05 + 0.04 * z
        behind = look['depth'][row, col] - z                    # > 0: the cell lies in front of what the picture shows
        free = look['near'][row, col] - z > np.where(look['floor'][row, col], 0.5 * cut, cut)
        surface = look['surface'][row, col] & (np.abs(behind) <= cut) & ~free
        distance = np.where(free, 1.0, np.clip(behind * look['facing'][row, col] / cut, -1.0, 1.0))
        weight = 0.7 * np.where(free, 0.8, look['facing'][row, col]) / np.maximum(z, 1.0)      # two looks are needed
        use = free | surface
        if not use.any():
            return nothing
        block = self._blocks.get(key)
        if block is None:
            if not surface.any():
                return nothing
            shape = (SIDE * SIDE, LAYERS)
            block = self._blocks[key] = {
                'd': np.ones(shape, np.float32), 'w': np.zeros(shape, np.float32), 'c': np.zeros(shape, np.float32),
                'rgb': np.zeros((*shape, 3), np.float32), 'passed': np.zeros(shape[0], np.int8), 'rev': 0, 'last': 0,
                'moved': 1.0, 'next_door': set()}
        cell = columns[n // LAYERS] * LAYERS + n % LAYERS
        painted = cell[surface]
        d, w, c = (block[name].reshape(-1) for name in ('d', 'w', 'c'))
        rgb = block['rgb'].reshape(-1, 3)
        cell, weight, distance = cell[use], weight[use], distance[use]
        before = d[cell]
        d[cell] = (before * w[cell] + distance * weight) / (w[cell] + weight)
        w[cell] = np.minimum(w[cell] + weight, self.MAX_WEIGHT)
        share = (look['facing'][row, col] / z ** 2)[surface]
        total = c[painted] + share
        colour, known = look['colour'][row, col][surface], c[painted] > 0.0
        both = rgb[painted][known], colour[known]
        step = (np.minimum(colour * self._light, 255.0) - rgb[painted]) * (share / total)[:, None]
        rgb[painted] += step
        c[painted] = np.minimum(total, self.MAX_WEIGHT)
        self._count += 1
        block['last'] = self._count
        # A new number makes the page load the block again: only when there is something to see
        turned = cell[(before < 0) != (d[cell] < 0)] // LAYERS
        i, j = turned // SIDE, turned % SIDE
        for side, at_edge in (((-1, 0), i == 0), ((1, 0), i == SIDE - 1), ((0, -1), j == 0), ((0, 1), j == SIDE - 1)):
            if at_edge.any():
                block['next_door'].add(side)
        block['moved'] += (len(turned) + 0.3 * np.count_nonzero(np.abs(step).max(1) > 12.0)) / 80.0
        if block['moved'] > 1.0:
            self._changed(key, block['next_door'])
        return both

    def _changed(self, key: Key, next_door: Iterable[Key] = ((-1, 0), (1, 0), (0, -1), (0, 1))) -> None:
        for i, j in ((0, 0), *next_door):                       # a surface at the edge reaches into the neighbour
            block = self._blocks.get((key[0] + i, key[1] + j))
            if block is not None:
                block['rev'] += 1
        self._blocks[key].update(moved=0.0, next_door=set())

    def _clear_where_lidar_passes(self, pose: Pose2D, beams: np.ndarray) -> None:
        """What the LiDAR looks through again and again is gone.

        Only a piece that crosses the height of the beam is judged: the LiDAR passes above a low box and below a shelf.
        """
        for key in self._blocks_in_sight(pose):
            block = self._blocks.get(key)
            if block is None:
                continue
            inside = (block['d'] < 0) & (block['w'] > self.SEEN)
            columns = np.nonzero(inside[:, self.BEAM - 1:self.BEAM + 2].all(1))[0]
            if not len(columns):
                continue
            x, y = (v[columns] for v in _columns(key))
            foot = _to_foot(np.column_stack([x, y, np.zeros(len(x))]), pose)
            dx, dy = foot[:, 0] - self._fitter.lidar_at[0], foot[:, 1] - self._fitter.lidar_at[1]
            far, beam = np.hypot(dx, dy), np.rint(np.degrees(np.arctan2(dy, dx))).astype(int)
            around = beams[(beam[:, None] + np.arange(-2, 3)) % 360]        # nan where a beam had no return
            with np.errstate(invalid='ignore'):
                through = (around > (far + np.maximum(0.2, 0.15 * far))[:, None]).all(-1)
                hit = (np.abs(around - far[:, None]) < 0.12).any(-1)
            votes = block['passed']
            votes[columns] = np.clip(votes[columns] + through.astype(np.int8) - 2 * hit.astype(np.int8),
                                     -2, self.GONE_LIDAR)
            gone = columns[votes[columns] >= self.GONE_LIDAR]
            if len(gone):
                piece = np.concatenate([np.logical_and.accumulate(inside[gone, self.BEAM::-1], 1)[:, ::-1],
                                        np.logical_and.accumulate(inside[gone, self.BEAM:], 1)[:, 1:]], 1)
                at, layer = np.nonzero(piece)
                for name, empty in (('d', 1.0), ('w', 0.0), ('c', 0.0)):
                    block[name][gone[at], layer] = empty
                votes[gone] = 0
                self._changed(key)

    # ---- the surface ----
    def _points(self, block: Block) -> np.ndarray:
        """Where the surface crosses an edge along x, y or z inside one block; x, y from its corner."""
        d, out = block['d'].reshape(SIDE, SIDE, LAYERS), []
        seen = (block['w'] > self.SEEN).reshape(SIDE, SIDE, LAYERS)
        for axis in range(3):
            a, b = (tuple(slice(k, d.shape[axis] - 1 + k) if i == axis else slice(None) for i in range(3))
                    for k in (0, 1))
            cells = np.argwhere(seen[a] & seen[b] & ((d[a] < 0) != (d[b] < 0)))
            first = d[a][tuple(cells.T)]
            at = cells + 0.5
            at[:, axis] += first / (first - d[b][tuple(cells.T)])
            out.append(at * CELL_M)
        return np.concatenate(out)

    def cells(self, key: Key) -> Optional[Cells]:
        """A copy of one block with PAD more rows of cells from each neighbour, and in which columns around something is
        (the lowest layer of it, LAYERS where nothing is): what mesh() needs."""
        if key not in self._blocks:
            return None
        n = SIDE + 2 * PAD
        d, seen = np.ones((n, n, LAYERS), np.float32), np.zeros((n, n, LAYERS), bool)
        c, rgb = np.zeros((n, n, LAYERS), np.float32), np.zeros((n, n, LAYERS, 3), np.float32)
        lowest = np.full((3 * SIDE, 3 * SIDE), LAYERS, np.int32)
        for i, (to_i, from_i) in enumerate(_EDGE):
            for j, (to_j, from_j) in enumerate(_EDGE):
                b = self._blocks.get((key[0] + i - 1, key[1] + j - 1))
                if b is not None:
                    seen_b = b['w'].reshape(SIDE, SIDE, LAYERS) > self.SEEN
                    inside = seen_b & (b['d'].reshape(SIDE, SIDE, LAYERS) < 0)
                    lowest[i * SIDE:(i + 1) * SIDE, j * SIDE:(j + 1) * SIDE] = np.where(
                        inside.any(2), inside.argmax(2), LAYERS)
                    d[to_i, to_j] = b['d'].reshape(SIDE, SIDE, LAYERS)[from_i, from_j]
                    seen[to_i, to_j] = seen_b[from_i, from_j]
                    c[to_i, to_j] = b['c'].reshape(SIDE, SIDE, LAYERS)[from_i, from_j]
                    rgb[to_i, to_j] = b['rgb'].reshape(SIDE, SIDE, LAYERS, 3)[from_i, from_j]
        return d, seen, c, rgb, lowest


def _surface(d: np.ndarray, seen: np.ndarray, c: np.ndarray, rgb: np.ndarray,
             lowest: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Surface nets: one point in every cube of eight cells that the surface crosses, joined to its neighbours."""
    seen = _down_to_the_floor(d, seen, c, rgb)
    seen = _without_pinholes(d, seen, c, rgb)
    n, inside = d.shape[0], d < 0
    cubes = [tuple(slice(o, m - 1 + o) for o, m in zip(corner, d.shape)) for corner in _CORNERS]
    count = sum(inside[q].astype(np.int8) for q in cubes)
    cube = np.logical_and.reduce([seen[q] for q in cubes]) & (count > 0) & (count < 8)
    cube &= sum(c[q] for q in cubes) > 0                    # without a colour nothing was seen there from the front
    cube &= _worth_drawing(lowest)[:-1, :-1, None]
    at = np.argwhere(cube)
    corner = at[:, None] + _CORNERS[None]
    values = d[corner[..., 0], corner[..., 1], corner[..., 2]]
    a, b = values[:, _EDGES[:, 0]], values[:, _EDGES[:, 1]]
    crossed = (a < 0) != (b < 0)
    share = np.where(crossed, a / np.where(crossed, a - b, 1.0), 0.0)[..., None]
    crossing = _CORNERS[_EDGES[:, 0]] + share * (_CORNERS[_EDGES[:, 1]] - _CORNERS[_EDGES[:, 0]])
    place = at + (crossing * crossed[..., None]).sum(1) / np.maximum(crossed.sum(1), 1)[:, None]
    w = c[corner[..., 0], corner[..., 1], corner[..., 2]]
    colour = (rgb[corner[..., 0], corner[..., 1], corner[..., 2]] * w[..., None]).sum(1) / np.maximum(
        w.sum(1), 1e-6)[:, None]
    number = np.full(cube.shape, -1)
    number[tuple(at.T)] = np.arange(len(at))
    fours = []
    for axis in range(3):
        u, v = ((1, 2), (0, 2), (0, 1))[axis]
        low, high = [slice(1, -1)] * 3, [slice(1, -1)] * 3
        low[axis], high[axis] = slice(0, -1), slice(1, None)
        p = np.argwhere(inside[tuple(low)] != inside[tuple(high)]) + (np.arange(3) != axis)
        step_u, step_v = np.eye(3, dtype=int)[u], np.eye(3, dtype=int)[v]
        four = np.stack([number[tuple((p - e).T)] for e in (0 * step_u, step_u, step_u + step_v, step_v)], 1)
        fours.append(four[(four >= 0).all(1)])
    four = np.concatenate(fours)
    place, colour = _smoother(place, four), _smoother(colour, four)
    # Of the neighbours only what joins on: the first row of cubes that belongs to this block reaches back over its edge
    mine = ((at[four] >= PAD - 1).all(1) & (at[four] < n - PAD).all(1))[:, :2].all(1)
    four = four[mine]
    used, four = np.unique(four, return_inverse=True)
    corners = four.reshape(-1, 4)[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3)
    xyz = (place[used] + 0.5 - (PAD, PAD, 0)) * CELL_M + (JOIN_M, JOIN_M, 0.0)
    return np.maximum(xyz, 0.0), np.clip(colour[used], 0, 255).astype(np.uint8), corners


def _down_to_the_floor(d: np.ndarray, seen: np.ndarray, c: np.ndarray, rgb: np.ndarray) -> np.ndarray:
    """The lowest centimetres of a wall cannot be told from the floor in the picture. Where nothing is known below the
    lowest cell seen and that is no higher than FOOT_LAYERS, the wall goes on down to the floor."""
    lowest = np.where(seen.any(2), seen.argmax(2), LAYERS)
    below = (np.arange(LAYERS) < lowest[..., None]) & (lowest <= FOOT_LAYERS)[..., None]
    i, j, k = np.nonzero(below)
    from_k = lowest[i, j]
    d[i, j, k], c[i, j, k], rgb[i, j, k] = d[i, j, from_k], c[i, j, from_k], rgb[i, j, from_k]
    return seen | below


def _without_pinholes(d: np.ndarray, seen: np.ndarray, c: np.ndarray, rgb: np.ndarray) -> np.ndarray:
    """An unknown cell with at least 14 known ones among the 26 around it gets their mean."""
    around = _sum27(seen.astype(np.float32))
    i, j, k = np.nonzero(~seen & (around >= 14.0))
    if len(i):
        d[i, j, k] = (_sum27(np.where(seen, d, 0.0)) / np.maximum(around, 1.0))[i, j, k]
        painted = _sum27(c)[i, j, k]
        for channel in range(3):
            rgb[i, j, k, channel] = _sum27(rgb[..., channel] * c)[i, j, k] / np.maximum(painted, 1e-6)
        c[i, j, k] = painted / 27.0
    out = seen.copy()
    out[i, j, k] = True
    return out


def _worth_drawing(lowest: np.ndarray) -> np.ndarray:
    """In which columns (of the block with its PAD) something is drawn. Left out are pieces of a few columns, errors of
    the network, and what hangs wholly above the robot: it drives below, and seen from above it would hide the way."""
    _, piece = cv2.connectedComponents((lowest < LAYERS).astype(np.uint8), connectivity=8)
    beside = cv2.dilate((lowest <= ROOF_LAYER).astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
    good = (np.bincount(piece.ravel()) >= CRUMB)[piece] & (lowest < LAYERS) & beside
    near = cv2.dilate(good.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    return near[SIDE - PAD:2 * SIDE + PAD, SIDE - PAD:2 * SIDE + PAD]


def _smoother(value: np.ndarray, four: np.ndarray) -> np.ndarray:
    """Each point moves half the way to the middle of its neighbours."""
    total, count = np.zeros_like(value, dtype=float), np.zeros(len(value))
    for a, b in ((0, 1), (1, 2), (2, 3), (3, 0)):
        for p, q in ((a, b), (b, a)):
            np.add.at(total, four[:, p], value[four[:, q]])
            np.add.at(count, four[:, p], 1.0)
    return np.where((count > 0)[:, None], 0.5 * value + 0.5 * total / np.maximum(count, 1.0)[:, None], value)


def _sum27(v: np.ndarray) -> np.ndarray:
    for axis in range(3):
        v = np.moveaxis(v, axis, 0)
        total = v.copy()
        total[1:] += v[:-1]
        total[:-1] += v[1:]
        v = np.moveaxis(total, 0, axis)
    return v


_CORNERS = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
_EDGES = np.array([[a, b] for a in range(8) for b in range(a + 1, 8) if np.abs(_CORNERS[a] - _CORNERS[b]).sum() == 1])
_EDGE = ((slice(0, PAD), slice(SIDE - PAD, SIDE)), (slice(PAD, SIDE + PAD), slice(0, SIDE)),
         (slice(SIDE + PAD, SIDE + 2 * PAD), slice(0, PAD)))


def _columns(key: Key) -> Tuple[np.ndarray, np.ndarray]:
    """x and y (m, in the map) of the middle of each column of a block."""
    k = np.arange(SIDE * SIDE)
    return key[0] * BLOCK_M + (k // SIDE + 0.5) * CELL_M, key[1] * BLOCK_M + (k % SIDE + 0.5) * CELL_M


def _along(points: np.ndarray, axis: int) -> np.ndarray:
    """The step to the neighbour on the side where the surface goes on (the shorter one), so not across an edge."""
    step = np.diff(points, axis=axis)
    first, last = np.take(step, [0], axis), np.take(step, [-1], axis)
    before, after = np.concatenate([first, step], axis), np.concatenate([step, last], axis)
    return np.where((before ** 2).sum(-1, keepdims=True) < (after ** 2).sum(-1, keepdims=True), before, after)


def _to_foot(xyz: np.ndarray, pose: Pose2D) -> np.ndarray:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = xyz[:, 0] - pose[0], xyz[:, 1] - pose[1]
    return np.column_stack([c * dx + s * dy, c * dy - s * dx, xyz[:, 2]])


def _beams(lidar_xy: np.ndarray, lidar_at: Tuple[float, float]) -> np.ndarray:
    """Distance from the LiDAR for each whole degree, nan without a return."""
    dx, dy = lidar_xy[:, 0] - lidar_at[0], lidar_xy[:, 1] - lidar_at[1]
    out = np.full(360, np.inf)
    np.minimum.at(out, np.rint(np.degrees(np.arctan2(dy, dx))).astype(int) % 360, np.hypot(dx, dy))
    out[np.isinf(out)] = np.nan
    return out
