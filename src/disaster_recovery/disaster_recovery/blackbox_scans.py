"""The file with the LiDAR scans of the blackbox (#128): incident_scans.bin, one block after the other.

A block is a head and one number for each beam: the distance in millimetres, 0 for no return, 65535 for +inf (Gazebo's
no return). Nothing is judged here, distances beyond range_max stay as the driver sent them. Every block stands for
itself, so a file cut off by a power loss is good up to its last whole block. Used by the robot and by the PC, no ROS.
"""
import math
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Sequence, Tuple

import numpy as np

# mark; seconds: clock at arrival, stamp of the scan, stamp of the odometry; x m, y m, yaw rad of base_footprint in
# odom; angle_min rad, angle_increment rad, range_min m, range_max m; number of beams
HEAD = struct.Struct('<4s3d3d4fH')
MARK, NO_RETURN, INFINITE = b'SCAN', 0, 65535


@dataclass
class Scan:
    epoch: float
    stamp: float
    odom_stamp: float
    odom: Tuple[float, float, float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray

    @property
    def angles(self) -> np.ndarray:
        return self.angle_min + self.angle_increment * np.arange(len(self.ranges))


def pack_scan(epoch: float, stamp: float, odom_stamp: float, odom: Tuple[float, float, float], angle_min: float,
              angle_increment: float, range_min: float, range_max: float, ranges: Sequence[float]) -> bytes:
    mm = np.asarray(ranges, np.float32) * 1000.0
    kept = np.where(np.isfinite(mm) & (mm > 0), np.minimum(np.rint(mm), INFINITE - 1), NO_RETURN)
    kept[np.isposinf(mm)] = INFINITE
    return HEAD.pack(MARK, epoch, stamp, odom_stamp, *odom, angle_min, angle_increment, range_min, range_max,
                     len(kept)) + kept.astype('<u2').tobytes()


def read_scans(path: Path) -> Iterator[Scan]:
    with open(path, 'rb') as f:
        while True:
            head = f.read(HEAD.size)
            if len(head) < HEAD.size or head[:4] != MARK:
                return
            _, epoch, stamp, odom_stamp, x, y, yaw, angle_min, step, low, high, beams = HEAD.unpack(head)
            body = f.read(2 * beams)
            if len(body) < 2 * beams:
                return
            mm = np.frombuffer(body, '<u2')
            ranges = np.where(mm == INFINITE, math.inf, mm / 1000.0)
            yield Scan(epoch, stamp, odom_stamp, (x, y, yaw), angle_min, step, low, high, ranges)
