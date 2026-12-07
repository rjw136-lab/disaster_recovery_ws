"""Ground back-projection for the onboard YOLO26n node (#56, design doc §6.4).

A detected box's bottom centre is taken to touch the floor. Its ray from the camera is intersected with the floor
plane z = 0 of base_footprint (x forward, y left, z up). Free of ROS: numpy, cv2 and the package's CameraIntrinsics.

The camera frame here is x forward, y left, z up; a pixel's normalised coordinates (x_n right, y_n down) give the
direction d0 = (1, -x_n, -y_n). Pitch tilts the camera down (R_y maps (1, 0, 0) to (cos, 0, -sin)), yaw turns it
left (R_z), and roll turns it clockwise looking along +x (R_x, so R = R_z @ R_y @ R_x). With the lens at
C = (offset_x, offset_y, height), the floor is reached at t = height / (-d_z).
At h = 0.14 m one pixel of the bottom row is about 1.4 cm at 1 m, 5.4 cm at 2 m and 12 cm at 3 m, so the range
guard stops at 3.0 m and a ray must point at least 1 degree below the horizon.
The robot's camera is mounted sideways (#18). Like the Host (host_ai_pipeline.rotate_image, rotation_angle 270), the
node turns each frame upright before detection; rotate_camera() gives the intrinsics and distortion of the turned
image, so the projection above works on upright pixels.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from disaster_recovery.semantic_mapper_core import CameraIntrinsics


@dataclass(frozen=True)
class CameraExtrinsics:
    """Lens pose in base_footprint: height above the floor, downward pitch, leftward yaw, offset and roll.

    Positive roll_deg rotates the camera clockwise looking forward along +x (R = R_z(yaw) @ R_y(pitch) @ R_x(roll)).
    """
    height_m: float
    pitch_deg: float
    yaw_deg: float = 0.0
    offset_x_m: float = 0.04
    offset_y_m: float = 0.0
    roll_deg: float = 0.0


@dataclass(frozen=True)
class GroundGuards:
    min_depression_deg: float = 1.0
    min_range_m: float = 0.20
    max_range_m: float = 3.0
    bottom_margin_px: int = 8


@dataclass(frozen=True)
class GroundPoint:
    """A floor point in base_footprint; truncated when the box's bottom edge touched the frame's bottom margin."""
    x: float
    y: float
    range_m: float
    truncated: bool


def _rotation(pitch_deg: float, yaw_deg: float, roll_deg: float = 0.0) -> np.ndarray:
    p, y = math.radians(pitch_deg), math.radians(yaw_deg)
    r_y = np.array([[math.cos(p), 0.0, math.sin(p)], [0.0, 1.0, 0.0], [-math.sin(p), 0.0, math.cos(p)]])
    r_z = np.array([[math.cos(y), -math.sin(y), 0.0], [math.sin(y), math.cos(y), 0.0], [0.0, 0.0, 1.0]])
    rot = r_z @ r_y
    if roll_deg == 0.0:
        return rot
    r = math.radians(roll_deg)
    r_x = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(r), -math.sin(r)], [0.0, math.sin(r), math.cos(r)]])
    return rot @ r_x


class GroundProjector:
    def __init__(self, intrinsics: CameraIntrinsics, dist_coeffs: Sequence[float], extrinsics: CameraExtrinsics,
                 guards: GroundGuards = GroundGuards(), rotation_deg: int = 0):
        self.rotation_deg = _check_rotation(rotation_deg)
        self._raw_intrinsics = intrinsics
        self._raw_dist = [float(c) for c in dist_coeffs]
        if self.rotation_deg != 0:
            k_rot, dist_rot = rotate_camera(intrinsics, self._raw_dist, self.rotation_deg)
            self.intrinsics = k_rot
            self.dist = np.asarray(dist_rot, dtype=np.float64).reshape(-1)
        else:
            self.intrinsics = intrinsics
            self.dist = np.asarray(self._raw_dist, dtype=np.float64).reshape(-1)
        self.has_distortion = bool(np.any(self.dist != 0.0))
        self.extrinsics = extrinsics
        self.guards = guards
        self._rot = _rotation(extrinsics.pitch_deg, extrinsics.yaw_deg, extrinsics.roll_deg)
        self._lens = np.array([extrinsics.offset_x_m, extrinsics.offset_y_m, extrinsics.height_m])

    def _intrinsics_for(self, image_w: int, image_h: int) -> CameraIntrinsics:
        w, h = int(image_w), int(image_h)
        if w == self.intrinsics.width and h == self.intrinsics.height:
            return self.intrinsics
        if self.rotation_deg == 0:
            return self.intrinsics.scaled(w, h)
        raw_w, raw_h = (h, w) if self.rotation_deg in (90, 270) else (w, h)
        return rotate_camera(self._raw_intrinsics.scaled(raw_w, raw_h), self._raw_dist, self.rotation_deg)[0]

    def _normalised(self, u: float, v: float, k: CameraIntrinsics) -> Tuple[float, float]:
        if not self.has_distortion:
            return (float(u) - k.cx) / k.fx, (float(v) - k.cy) / k.fy
        cam = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])
        pts = cv2.undistortPoints(np.array([[[float(u), float(v)]]], dtype=np.float64), cam, self.dist)
        return float(pts[0, 0, 0]), float(pts[0, 0, 1])

    def project_pixel(self, u: float, v: float, image_w: int, image_h: int) -> Tuple[Optional[GroundPoint], str]:
        """The floor point under pixel (u, v), or (None, 'horizon' | 'range')."""
        x_n, y_n = self._normalised(u, v, self._intrinsics_for(image_w, image_h))
        d = self._rot @ np.array([1.0, -x_n, -y_n])
        depression = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
        if not depression >= self.guards.min_depression_deg:
            return None, 'horizon'
        t = self._lens[2] / (-d[2])
        x = float(self._lens[0] + t * d[0])
        y = float(self._lens[1] + t * d[1])
        rng = math.hypot(x, y)
        if not self.guards.min_range_m <= rng <= self.guards.max_range_m:
            return None, 'range'
        return GroundPoint(x=x, y=y, range_m=rng, truncated=False), ''

    def project_box(self, box_xyxy: Sequence[float], image_w: int, image_h: int) -> Tuple[Optional[GroundPoint], str]:
        """The floor point under the box's bottom centre; truncated when y2 is within the bottom margin."""
        x1, _, x2, y2 = (float(c) for c in box_xyxy[:4])
        pt, reason = self.project_pixel(0.5 * (x1 + x2), y2, image_w, image_h)
        if pt is None:
            return None, reason
        truncated = y2 >= float(image_h) - float(self.guards.bottom_margin_px)
        return GroundPoint(x=pt.x, y=pt.y, range_m=pt.range_m, truncated=truncated), ''

    def pixel_of_ground_point(self, x: float, y: float, image_w: int, image_h: int) -> Tuple[float, float]:
        """Forward projection of a floor point (no distortion), for the tests and the extrinsics fit."""
        k = self._intrinsics_for(image_w, image_h)
        d = self._rot.T @ (np.array([float(x), float(y), 0.0]) - self._lens)
        if not d[0] > 1e-6:
            raise ValueError(f"ground point ({x}, {y}) is not in front of the camera (d_x={d[0]:.6g})")
        return k.fx * (-d[1] / d[0]) + k.cx, k.fy * (-d[2] / d[0]) + k.cy


def base_to_odom(x: float, y: float, pose: Tuple[float, float, float]) -> Tuple[float, float]:
    """A base_footprint point in odom, given the robot pose (x, y, yaw) in odom."""
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return px + c * x - s * y, py + s * x + c * y


ROTATIONS = (0, 90, 180, 270)
_CV2_ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def _check_rotation(rotation_deg: int) -> int:
    rot = int(rotation_deg) % 360
    if rot not in ROTATIONS:
        raise ValueError(f"rotation_angle {rotation_deg} is not one of 0, 90, 180, 270")
    return rot


def rotate_frame(img: np.ndarray, rotation_deg: int) -> np.ndarray:
    """The frame turned like the Host's rotate_image: 90 clockwise, 180, 270 (= 90 counter-clockwise)."""
    rot = _check_rotation(rotation_deg)
    return img if rot == 0 else cv2.rotate(img, _CV2_ROTATE[rot])


def rotate_pixel(u: float, v: float, width: int, height: int, rotation_deg: int) -> Tuple[float, float]:
    """Where raw pixel (u, v) of a width x height frame lands after rotate_frame (inverse of unrotate_point)."""
    rot = _check_rotation(rotation_deg)
    if rot == 90:
        return float(height - 1) - v, u
    if rot == 180:
        return float(width - 1) - u, float(height - 1) - v
    if rot == 270:
        return v, float(width - 1) - u
    return u, v


def rotate_camera(intrinsics: CameraIntrinsics, dist_coeffs: Sequence[float],
                  rotation_deg: int) -> Tuple[CameraIntrinsics, List[float]]:
    """Intrinsics and OpenCV distortion (k1, k2, p1, p2, k3, ...) of the turned image.

    Turning the image turns the camera about its optical axis: radial terms stay, the focal lengths swap for 90 and
    270, the principal point moves with rotate_pixel, and the tangential pair (p1, p2) maps to (p2, -p1) for 90,
    (-p1, -p2) for 180 and (-p2, p1) for 270.
    """
    rot = _check_rotation(rotation_deg)
    k = intrinsics
    dist = [float(c) for c in dist_coeffs]
    cx, cy = rotate_pixel(k.cx, k.cy, k.width, k.height, rot)
    if rot in (90, 270):
        k_rot = CameraIntrinsics(fx=k.fy, fy=k.fx, cx=cx, cy=cy, width=k.height, height=k.width)
    else:
        k_rot = CameraIntrinsics(fx=k.fx, fy=k.fy, cx=cx, cy=cy, width=k.width, height=k.height)
    if len(dist) >= 4 and rot != 0:
        p1, p2 = dist[2], dist[3]
        dist[2], dist[3] = {90: (p2, -p1), 180: (-p1, -p2), 270: (-p2, p1)}[rot]
    return k_rot, dist
