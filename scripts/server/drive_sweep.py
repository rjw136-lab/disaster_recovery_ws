"""Display-only laser history, in the same odometry frame as the textured depth meshes."""
import math
from typing import Any, Optional, Sequence, Tuple

import numpy as np


def eviction_index(photos: Sequence[Any]) -> int:
    """Protect recent views of the other sides locally when the texture budget fills up."""
    x, y, _ = photos[-1].pose
    occupied = set()
    # Keep one nearby representative of each heading, newest first. Prefer
    # throwing out a far or redundant view over the sole view behind us.
    victim = 0
    for i in range(len(photos) - 1, -1, -1):
        px, py, yaw = photos[i].pose
        sector = round(yaw * 12 / math.tau) % 12
        if math.hypot(px - x, py - y) > 3.5 or sector in occupied:
            if i < len(photos) - 2:
                victim = i
        else:
            occupied.add(sector)
    return victim


class SweepMap:
    """One measured endpoint per cell. Only the render thread owns these arrays."""
    LIMIT = 6144
    CELL = 0.035
    TTL = 90.0
    LIVE = 0.7

    def __init__(self) -> None:
        self.clear()

    def clear(self) -> None:
        self.stamp = self.last = -math.inf
        self.xy = np.empty((0, 2))
        self.times = np.empty(0)
        self.revision = 0

    def age(self, now: float) -> Optional[float]:
        return None if not math.isfinite(self.last) else round(max(0., now - self.last), 3)

    def expire(self, now: float) -> None:
        if len(self.times) and self.times[0] < now - self.TTL:
            live = self.times >= now - self.TTL
            self.xy, self.times = self.xy[live], self.times[live]
            self.revision += 1

    @staticmethod
    def _bins(xy: np.ndarray) -> np.ndarray:
        return np.rint(np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))).astype(int) % 360

    def observe(self, hits: np.ndarray, pose: Tuple[float, float, float], origin: Tuple[float, float],
                stamp: float, observed: float) -> None:
        # Multiple camera frames can carry the same 5 Hz scan. Its age must not restart.
        if stamp <= self.stamp or observed < self.last:
            return
        delta = hits - origin
        ranges = np.hypot(*delta.T)
        good = (ranges > .10) & (ranges < 3.55)
        if not good.any():
            return
        self.expire(observed)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, s], [-s, c]])
        world = hits[good] @ turn + (x, y)
        # A farther return on the same bearing clears a previous hit. An
        # occlusion, a blind sector or a missed scan does not erase a wall.
        beams = np.full(360, np.inf)
        np.minimum.at(beams, self._bins(delta[good]), ranges[good])
        old = (self.xy - (x, y)) @ turn.T - origin
        new_range = beams[self._bins(old)]
        keep = ~np.isfinite(new_range) | (np.hypot(*old.T) + .10 >= new_range)
        xy = np.concatenate((self.xy[keep], world))
        times = np.concatenate((self.times[keep], np.full(len(world), observed)))
        cells = np.rint(xy / self.CELL).astype(np.int64)
        # Last point in each grid cell wins, sorted in time order for expiry.
        keys = (cells[:, 0] << 32) | (cells[:, 1] & 0xffffffff)
        chosen = np.sort(len(keys) - 1 - np.unique(keys[::-1], return_index=True)[1])[-self.LIMIT:]
        self.xy, self.times = xy[chosen], times[chosen]
        self.stamp, self.last = stamp, observed
        self.revision += 1
