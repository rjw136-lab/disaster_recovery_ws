#!/usr/bin/env python3
"""blackbox_scans_to_map.py <session folder> [...]: incident_map.png from the robot's incident_scans.bin, on a PC.

White: what the LiDAR met, laid out with the wheel odometry alone (no map correction, so walls drift on a long drive).
Orange: the way of the robot, from the green to the red dot. The bar is one metre long.
"""
import sys
from pathlib import Path
from typing import List

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'disaster_recovery'))
from disaster_recovery.blackbox_scans import Scan, read_scans  # noqa: E402
from disaster_recovery.camera_mount import default_mount_path, load_camera_mount  # noqa: E402

LIDAR_X_M, LIDAR_Y_M, LIDAR_YAW = load_camera_mount(default_mount_path()).lidar or (-0.032, 0.0, 0.0)
PIXELS_PER_M, MARGIN_M, MAX_PIXELS = 100, 0.4, 6000


def poses(scans: List[Scan]) -> np.ndarray:
    """x, y, yaw in odom at the moment of each scan. The odometry kept with a scan is a little older or newer."""
    known = np.array([(s.odom_stamp, *s.odom) for s in scans])
    known = known[np.unique(known[:, 0], return_index=True)[1]]
    at = np.array([s.stamp for s in scans])
    return np.stack([np.interp(at, known[:, 0], v) for v in (known[:, 1], known[:, 2], np.unwrap(known[:, 3]))], 1)


def points_in_odom(scans: List[Scan]) -> np.ndarray:
    points = []
    for scan, (x, y, yaw) in zip(scans, poses(scans)):
        ok = (scan.ranges >= scan.range_min) & (scan.ranges <= scan.range_max)
        r, a, c, s = scan.ranges[ok], scan.angles[ok] + yaw + LIDAR_YAW, np.cos(yaw), np.sin(yaw)
        lidar_x, lidar_y = x + c * LIDAR_X_M - s * LIDAR_Y_M, y + s * LIDAR_X_M + c * LIDAR_Y_M
        points.append(np.stack([lidar_x + r * np.cos(a), lidar_y + r * np.sin(a)], 1))
    return np.concatenate(points)


def convert(session: Path) -> Path:
    scans = list(read_scans(session / 'incident_scans.bin'))
    if len(scans) < 2:
        raise ValueError(f'{session}: {len(scans)} scans, nothing to draw')
    points, way = points_in_odom(scans), poses(scans)[:, :2]
    both = np.concatenate([points, way])
    low, high = both.min(axis=0) - MARGIN_M, both.max(axis=0) + MARGIN_M
    scale = min(PIXELS_PER_M, MAX_PIXELS / float((high - low).max()))
    width, height = np.ceil((high - low) * scale).astype(int)

    def pixel(p: np.ndarray) -> np.ndarray:
        return np.stack([(p[:, 0] - low[0]) * scale, (high[1] - p[:, 1]) * scale], 1).astype(int)

    hits = np.zeros((height, width), np.float32)
    at = pixel(points)
    np.add.at(hits, (at[:, 1], at[:, 0]), 1.0)
    light = 60 + 195 * np.minimum(hits / max(1.0, float(np.percentile(hits[hits > 0], 90))), 1.0)
    picture = np.where(hits[..., None] > 0, light[..., None], np.float32(24)).repeat(3, axis=2).astype(np.uint8)
    path = pixel(way)
    cv2.polylines(picture, [path.reshape(-1, 1, 2).astype(np.int32)], False, (40, 150, 250), 2, cv2.LINE_AA)
    for (u, v), colour in ((path[0], (90, 200, 60)), (path[-1], (60, 60, 230))):
        cv2.circle(picture, (int(u), int(v)), 6, colour, -1, cv2.LINE_AA)
    cv2.line(picture, (15, height - 15), (15 + round(scale), height - 15), (220, 220, 220), 2)
    out = session / 'incident_map.png'
    if not cv2.imwrite(str(out), picture):
        raise OSError(f'{out} could not be written')
    return out


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for folder in sys.argv[1:]:
        print(convert(Path(folder)))
