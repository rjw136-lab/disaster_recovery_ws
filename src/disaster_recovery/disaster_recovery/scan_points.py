"""The LiDAR's points for the web page and its 3D views (#130, #131, #134). The robot does not use this file."""
import math
from collections import deque
from typing import Any, Callable, Deque, List, NamedTuple, Optional

import numpy as np

from disaster_recovery.map_alignment import Pose2D
from disaster_recovery.recovery_math import scan_angles_finite_f32, scan_range_limits

WITHIN_M, RAYS, APART_M = 0.20, 3, 0.05


class Scan(NamedTuple):
    """One round of the LiDAR, ray by ray."""
    ranges: np.ndarray                  # m; nan where nothing came back
    angles: np.ndarray                  # rad, from the LiDAR's own front
    times: np.ndarray                   # s, by the robot's clock
    step: float                         # rad from ray to ray


def read_scan(msg: Any, most: float = 3.5) -> Optional[Scan]:
    """None: it cannot be used. An unset range_min and range_max count for nothing (#57), broken angles stop it (#58).

    The LDS-01 measures ray 359 first and ray 0 last, against the order of the message: its driver writes them backwards
    (ranges[359 - index]) and then sets the time. The definition of LaserScan says otherwise. In the live drives scans
    taken while the robot turned are 2.2 degrees off as recorded, 2.2 by the definition, 0.5 like this (#134)."""
    ranges = getattr(msg, 'ranges', None)
    count = 0 if ranges is None else len(ranges)
    start, step = (float(getattr(msg, name, math.nan)) for name in ('angle_min', 'angle_increment'))
    if count == 0 or not scan_angles_finite_f32(count, start, step):
        return None
    limits = scan_range_limits(msg)
    low, high = (0.0, most) if limits is None else (limits[0], min(most, limits[1]))
    values, ray = np.array(ranges, dtype=float), np.arange(count)
    with np.errstate(invalid='ignore'):
        values[~((values > low) & (values < high))] = np.nan
    stamp, each = getattr(msg, 'header', None), float(getattr(msg, 'time_increment', 0.0))
    end = 0.0 if stamp is None else stamp.stamp.sec + stamp.stamp.nanosec * 1e-9
    each = each if 0.0 < each * count < 1.0 else 0.0
    return Scan(values, start + step * ray, end - each * ray, step)


def lone_returns(ranges: np.ndarray, whole_round: bool = True) -> np.ndarray:
    """Which returns nearer than 0.20 m stand alone: none of the three rays on either side agrees within 5 cm (#131).

    There one ray is at most 3.5 mm beside the next: what is 1 cm thick is met by three or more. In the first live test
    one ray to the right of the robot said 0.13 m again and again while it stood at one place, in 149 of 1624 scans: a
    thread or a cord, or a mistake of the sensor. ranges: nan where there is none. whole_round: the last ray lies
    beside the first."""
    with np.errstate(invalid='ignore'):
        lone = ranges < WITHIN_M
        padded = np.pad(ranges, RAYS, mode='wrap') if whole_round else np.pad(ranges, RAYS, constant_values=np.nan)
        for shift in range(-RAYS, RAYS + 1):
            if shift:
                lone &= ~(np.abs(padded[RAYS + shift:len(padded) - RAYS + shift] - ranges) <= APART_M)
    return lone


class Ghosts:
    """Lone returns that flicker. One that comes scan after scan from the same place is a real thing, however thin: a
    wire, a table leg. The places are those in the room: the robot may drive past it or turn meanwhile.

    In that drive all 149 are left out."""
    SCANS, AGAIN = 5, 4                 # it must have been there in so many of the last ones
    SAME_M, NEAR_M = 0.05, 0.45         # as near as this is the same place; what is farther away is not remembered

    def __init__(self) -> None:
        self._last: Deque[np.ndarray] = deque(maxlen=self.SCANS)

    def find(self, ranges: np.ndarray, points: np.ndarray, step: float) -> np.ndarray:
        """Which returns are left out. ranges: nan where there is none; points: where the rays end, in the frame of the
        wheels; step: rad from ray to ray."""
        lone = lone_returns(ranges, abs(abs(step) * len(ranges) - 2 * math.pi) < 2 * abs(step))
        rays, there = np.flatnonzero(lone), np.zeros(len(ranges), int)
        for old in self._last if len(rays) else ():
            apart = np.linalg.norm(points[rays][:, None] - old[None], axis=2)
            there[rays] += (apart < self.SAME_M).any(1)
        with np.errstate(invalid='ignore'):
            self._last.append(points[ranges < self.NEAR_M])
        return lone & (there < self.AGAIN)


def nearest_of_each(ranges: np.ndarray, group: int) -> np.ndarray:
    """Which rays are drawn when only one of `group` neighbours is: the nearest, or a thin thing would be missed."""
    filled = np.where(np.isfinite(ranges), ranges, np.inf)
    rows = np.pad(filled, (0, -len(filled) % group), constant_values=np.inf).reshape(-1, group)
    best = rows.argmin(1)
    return (np.arange(len(rows)) * group + best)[np.isfinite(rows[np.arange(len(rows)), best])]


def seen_from(pose: Pose2D, points: np.ndarray) -> np.ndarray:
    """Places in the frame of the wheels, for a robot that stands there: x ahead, y to the left."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (points - pose[:2]) @ np.array([[c, -s], [s, c]])


def points_on_the_way(ranges: np.ndarray, angles: np.ndarray, lidar: Pose2D, times: np.ndarray,
                      pose_at: Callable[[float], Optional[Pose2D]], usual: Pose2D) -> np.ndarray:
    """Where the rays end, in the frame of the wheels (x, y; nan where there is no return). The LiDAR needs 0.2 s for
    one round, and the robot moves on meanwhile: each ray is placed from where the robot was at its moment (#134).
    usual: the pose for the moments of which none is known yet."""
    knots = np.linspace(0, len(ranges) - 1, 9).round().astype(int)
    poses: List[Pose2D] = [pose_at(float(times[k])) or usual for k in knots]
    x, y = (np.interp(np.arange(len(ranges)), knots, [p[i] for p in poses]) for i in (0, 1))
    yaw = np.interp(np.arange(len(ranges)), knots, np.unwrap([p[2] for p in poses]))
    ahead = lidar[0] + ranges * np.cos(angles + lidar[2])
    left = lidar[1] + ranges * np.sin(angles + lidar[2])
    return np.stack([x + np.cos(yaw) * ahead - np.sin(yaw) * left, y + np.sin(yaw) * ahead + np.cos(yaw) * left], 1)
