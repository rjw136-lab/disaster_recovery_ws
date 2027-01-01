"""The measured positions of camera and LiDAR on the robot for the programs on the Host PC (#127, #134).

The robot sends no TF for its camera. The measured numbers are kept in config/onboard_yolo_params.yaml. This module
reads the same file, so there is one set of numbers for both. lidar_mount.yaml beside it tells where the LiDAR sits.
Frames: base_footprint (x forward, y left, z up, z = 0 is the floor) and the optical frame (x right, y down, z forward).
"""
import math
import os
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from disaster_recovery.onboard_yolo_geometry import _rotation, rotate_camera
from disaster_recovery.semantic_mapper_core import CameraIntrinsics

# Optical axes written in the x forward, y left, z up axes of the camera
_BODY_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


@dataclass(frozen=True)
class CameraMount:
    t_foot_cam: np.ndarray          # 4x4, optical frame of the upright picture -> base_footprint
    intrinsics: CameraIntrinsics    # of the upright picture
    dist: List[float]
    rotation_deg: int               # turn of the raw picture that makes it upright
    lidar: Optional[Tuple[float, float, float]] = None    # x, y (m), yaw (rad) in base_footprint, if it was measured

    def straight_box(self, box: Sequence[float]) -> Tuple[float, float, float, float]:
        """The box without lens distortion."""
        x1, y1, x2, y2 = (float(v) for v in box[:4])
        if not any(self.dist):
            return x1, y1, x2, y2
        k = self.intrinsics
        cam = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])
        (a, b), (c, d) = cv2.undistortPoints(
            np.array([[[x1, y1]], [[x2, y2]]]), cam, np.asarray(self.dist), P=cam).reshape(2, 2)
        return float(a), float(b), float(c), float(d)


def default_mount_path() -> str:
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'onboard_yolo_params.yaml')
    if os.path.isfile(here):
        return os.path.abspath(here)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('disaster_recovery'), 'config', 'onboard_yolo_params.yaml')


def load_camera_mount(path: str) -> CameraMount:
    """Read the measured position. A missing number raises KeyError, a height that was not measured ValueError."""
    with open(path, encoding='utf-8') as f:
        p = yaml.safe_load(f)['onboard_yolo_ncnn_node']['ros__parameters']
    height = float(p['camera_height_m'])
    if not height > 0.0:
        raise ValueError(f'camera_height_m in {path} is {height}: the camera position was not measured')
    raw = CameraIntrinsics(fx=float(p['fx']), fy=float(p['fy']), cx=float(p['cx']), cy=float(p['cy']),
                           width=int(p['image_width']), height=int(p['image_height']))
    rotation = int(p['rotation_angle']) % 360
    upright, dist = rotate_camera(raw, [float(c) for c in p['dist_coeffs']], rotation)
    t = np.eye(4)
    t[:3, :3] = _rotation(float(p['camera_pitch_deg']), float(p['camera_yaw_deg']),
                          float(p['camera_roll_deg'])) @ _BODY_FROM_OPTICAL
    t[:3, 3] = float(p['camera_offset_x_m']), float(p['camera_offset_y_m']), height
    return CameraMount(t_foot_cam=t, intrinsics=upright, dist=dist, rotation_deg=rotation,
                       lidar=_measured_lidar(os.path.join(os.path.dirname(path), 'lidar_mount.yaml')))


def _measured_lidar(path: str) -> Optional[Tuple[float, float, float]]:
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        p = yaml.safe_load(f)['lidar']
    return float(p['x_m']), float(p['y_m']), math.radians(float(p['yaw_deg']))
