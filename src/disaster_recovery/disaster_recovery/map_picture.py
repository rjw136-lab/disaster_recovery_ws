"""The occupancy grid as a smooth picture and as wall outlines for the web page (#127).

Nothing is added to what Cartographer measured: every occupied cell stays, and an outline never leaves the cells next to
an occupied one. How sure Cartographer is stays visible: 50 to 64 is drawn dim, 80 and more bright.
"""
from typing import List, Tuple

import cv2
import numpy as np

OCCUPIED = 50
_UP = 4                                     # picture points per cell
_MAX_SIDE = 4096
# BGR
_FREE, _WALL_UNSURE, _WALL_SURE = (62, 52, 47), (128, 112, 100), (246, 242, 238)


def _sureness(grid: np.ndarray, occupied: np.ndarray) -> np.ndarray:
    """0 (just above even odds) to 1 for each cell, averaged over the occupied cells around it."""
    size = (5, 5)
    count = cv2.boxFilter(occupied.astype(np.float32), -1, size, normalize=False, borderType=cv2.BORDER_CONSTANT)
    total = cv2.boxFilter(np.where(occupied, grid, 0).astype(np.float32), -1, size, normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    return np.clip((total / np.maximum(count, 1.0) - 50.0) / 30.0, 0.0, 1.0)


def _enlarge(mask: np.ndarray, up: int) -> np.ndarray:
    big = np.repeat(np.repeat(mask.astype(np.float32), up, axis=0), up, axis=1)
    return cv2.GaussianBlur(big, (0, 0), 0.4 * up, borderType=cv2.BORDER_CONSTANT) if up > 1 else big


def map_picture(grid: np.ndarray) -> np.ndarray:
    """BGRA, top row = largest y. Where nothing was measured the picture is transparent."""
    up = max(1, min(_UP, _MAX_SIDE // max(grid.shape)))
    occupied = grid >= OCCUPIED
    known = np.clip(_enlarge(grid >= 0, up) * 2.0 - 0.5, 0.0, 1.0)
    wall = np.clip((_enlarge(occupied, up) - 0.45) * 5.0 + 0.5, 0.0, 1.0)[..., None]
    sure = cv2.resize(_sureness(grid, occupied), None, fx=up, fy=up, interpolation=cv2.INTER_LINEAR)[..., None]
    wall_bgr = np.asarray(_WALL_UNSURE, np.float32) * (1.0 - sure) + np.asarray(_WALL_SURE, np.float32) * sure
    out = np.empty((*known.shape, 4), np.uint8)
    out[..., :3] = np.asarray(_FREE, np.float32) * (1.0 - wall) + wall_bgr * wall
    out[..., 3] = np.maximum(known, wall[..., 0]) * 255.0
    return np.flipud(out)


def wall_outlines(grid: np.ndarray, resolution: float, origin: Tuple[float, float]) -> List[List[float]]:
    """Closed outlines of the occupied cells: for each one x, y (m, in the map) and sureness (0..1) in turn."""
    occupied = np.pad(grid >= OCCUPIED, 1)
    if not occupied.any():
        return []
    sure = _sureness(np.pad(grid, 1, constant_values=-1), occupied)
    outlines, _ = cv2.findContours((_enlarge(occupied, _UP) > 0.45).astype(np.uint8), cv2.RETR_CCOMP,
                                   cv2.CHAIN_APPROX_NONE)
    walls = []
    for outline in outlines:
        points = cv2.approxPolyDP(outline, 0.8, True)[:, 0, :]
        if len(points) < 3:
            continue
        cells = (points + 0.5) / _UP
        col, row = np.minimum(cells.astype(int), np.array(sure.shape[::-1]) - 1).T
        xy = (cells - 1.0) * resolution + np.asarray(origin)
        walls.append(np.column_stack([np.round(xy, 3), np.round(sure[row, col], 2)]).ravel().tolist())
    return walls
