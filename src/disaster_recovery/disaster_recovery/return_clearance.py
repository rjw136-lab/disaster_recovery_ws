"""Limit forward approach to close surfaces during physical return only."""
import math
from typing import Optional, Tuple

import numpy as np


class ReturnClearance:
    """Remember a nearby surface across missing returns and turns in raw odometry.

    The points limit forward motion only. They never enter the map, scan matching or
    localization. A single beam can brake for a tick but cannot establish a surface.
    """

    def __init__(self, front: float, radius: float, resolution: float):
        self.front = front
        self.radius = radius + resolution
        self.resolution = resolution
        self.retain = front + self.radius + 5 * resolution
        self.face: Optional[np.ndarray] = None
        self.reset()

    def reset(self) -> None:
        self.face = None
        self.blocked = False
        self.camera_best = math.inf
        self.camera_since = self.camera_last = -math.inf
        self.restart_progress()

    def restart_progress(self) -> None:
        self.best = math.inf
        self.since = self.last_update = -math.inf
        self.near_since = None

    def stalled(self, now: float, distance: float, points: Optional[np.ndarray], window: float) -> bool:
        """Wait for operator handover after repeated unsuccessful manoeuvres near home."""
        if self.blocked:
            return True
        # Only fresh, active attempts count. Retreating and seeing the same blockage
        # again is not progress. Require renewed evidence before holding after a retreat.
        if now < self.last_update or now - self.last_update > 2.0 or points is None:
            self.restart_progress()
        if points is None:
            return False
        self.last_update = now
        near = np.sum(points ** 2, axis=1) < (self.retain + 2 * self.resolution) ** 2
        if np.count_nonzero(near) < 3:
            self.near_since = None
            return False
        if self.near_since is None:
            self.near_since = now
        if distance <= self.best - 1.5 * self.resolution:
            self.best, self.since = distance, now
        self.blocked = now - self.since >= max(36., 8 * window) and now - self.near_since >= 2.
        return self.blocked

    def camera_stalled(self, now, distance, along_route, window):
        """Bound repeated escapes while a box blocks the direct return corridor."""
        if not along_route or now < self.camera_last or now - self.camera_last > 2.:
            self.camera_best = math.inf
        self.camera_last = now
        if not along_route:
            return False
        if distance <= self.camera_best - 1.5 * self.resolution:
            self.camera_best, self.camera_since = distance, now
        elapsed = now - self.camera_since
        # As for laser-only blockage, allow the planner the full detour window.
        # Stop earlier if escape keeps backing well beyond the previous approach.
        if elapsed >= max(36., 8 * window) or (elapsed >= window and distance - self.camera_best > .30):
            self.blocked = True
        return self.blocked

    def _ahead(self, points: np.ndarray) -> np.ndarray:
        return points[(points[:, 0] > self.front) & (np.abs(points[:, 1]) < self.radius)]

    def _seen_through(self, points, saved, lidar) -> bool:
        # Require actual, farther returns on both sides of the centre ray. Masked beams,
        # a side wall or a single stray endpoint give no evidence that the face has moved.
        ray = saved[len(saved) // 2] - lidar
        distance = math.hypot(*ray)
        if distance < self.resolution:
            return False
        unit = ray / distance
        relative = points - lidar
        along = relative @ unit
        cross = relative[:, 1] * unit[0] - relative[:, 0] * unit[1]
        through = cross[(along > distance + self.resolution) & (np.abs(cross) <= 0.05 * along)]
        return len(through) >= 3 and through.min() < 0 < through.max()

    def limit(self, points: Optional[np.ndarray], pose: Tuple[float, float, float], horizon: float,
              lidar: Tuple[float, float] = (0., 0.)) -> float:
        if points is None or not len(points) or not all(map(math.isfinite, pose)):
            return 0.0
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array(((c, -s), (s, c)))
        ahead = self._ahead(points)
        saved = None
        if self.face is not None:
            local = (self.face - (x, y)) @ rotation
            if (np.linalg.norm(local, axis=1).min() > self.retain + 2 * self.resolution
                    or self._seen_through(points, local, lidar)):
                self.face = None
            else:
                saved = self._ahead(local)
        close = ahead[ahead[:, 0] <= self.retain]
        if len(close) >= 3:
            order = close[np.argsort(close[:, 1])]
            edges = np.linalg.norm(np.diff(order, axis=0), axis=1) <= self.resolution
            patch = order[1:-1][edges[:-1] & edges[1:]]
            if len(patch) and (saved is None or not len(saved) or patch[:, 0].min() <= saved[:, 0].min()):
                self.face = patch @ rotation.T + (x, y)
        if saved is not None and len(saved):
            ahead = np.concatenate((ahead, saved))
        if not len(ahead):
            return math.inf
        # Gap to the expanded front circle along the instantaneous heading.
        gap = ahead[:, 0] - self.front - np.sqrt(np.maximum(0., self.radius**2 - ahead[:, 1]**2))
        return max(0.0, float(gap.min())) / horizon
