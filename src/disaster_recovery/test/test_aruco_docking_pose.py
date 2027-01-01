"""The marker angle of the docking node, from a picture of the marker to the wheel command (#115).

Pictures come from a pinhole camera with the node's fallback intrinsics (640x480, 530 px).
The marker hangs upright. `phi` is how far the camera is turned to the left of the marker normal; 0 is exactly head-on.
Units: m, rad unless noted.
"""

import math
from typing import Any, List, Optional, Tuple

import cv2
import numpy as np
import pytest
import rclpy
from std_msgs.msg import Bool

from disaster_recovery.aruco_docking import ArUcoDockingNode

FOCAL_PX, WIDTH, HEIGHT = 530.0, 640, 480
MARKER_M = 0.10
CAMERA_AHEAD_M = 0.10       # camera in front of the wheel axle, measured on the robot (#59)
HOME_TO_MARKER_M = 0.30     # axle to marker when docked: camera offset plus target_dock_dist_m


class _Out:
    def __init__(self) -> None:
        self.sent: List[Any] = []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg)


def _card() -> np.ndarray:
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or getattr(cv2.aruco, "drawMarker")
    return np.asarray(cv2.copyMakeBorder(draw(dictionary, 0, 240), 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=255))


def _picture(tx: float, tz: float, phi: float, rotation: int) -> np.ndarray:
    """The marker centre at (tx right, tz ahead) of the upright camera; the sensor may be mounted rolled."""
    card = _card()
    n, half = card.shape[0], MARKER_M / 6 * 10 / 2
    corners = np.array([[-half, -half], [half, -half], [half, half], [-half, half]])    # right, down on the wall
    cam = np.stack([tx + corners[:, 0] * math.cos(phi), corners[:, 1], tz - corners[:, 0] * math.sin(phi)], 1)
    w, h = (WIDTH, HEIGHT) if rotation in (0, 180) else (HEIGHT, WIDTH)
    uv = cam[:, :2] / cam[:, 2:] * FOCAL_PX + [w / 2, h / 2]
    card_corners = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32)
    to_image = cv2.getPerspectiveTransform(card_corners, uv.astype(np.float32))
    image = cv2.warpPerspective(card, to_image, (w, h), flags=cv2.INTER_AREA, borderValue=(128,))
    back = {90: cv2.ROTATE_90_COUNTERCLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_CLOCKWISE}
    raw = image if rotation == 0 else cv2.rotate(image, back[rotation])
    return np.asarray(cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR))


@pytest.fixture
def docking(request: pytest.FixtureRequest) -> Any:
    rotation = getattr(request, "param", 0)
    owned = not rclpy.ok()
    if owned:
        rclpy.init()
    node = ArUcoDockingNode()
    node.camera_rotation = rotation
    cos, sin = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[rotation]
    node.R_sensor_to_upright = np.array([[cos, -sin, 0], [sin, cos, 0], [0, 0, 1]], dtype=float)
    setattr(node, "pub_cmd_vel", _Out())
    setattr(node, "pub_complete", _Out())
    setattr(node, "pub_debug_img", _Out())
    node.cb_trigger(Bool(data=True))
    yield node
    node.destroy_node()
    if owned:
        rclpy.shutdown()


def _look(node: Any, image: np.ndarray) -> Tuple[Optional[Tuple[float, float, float]], Tuple[float, float]]:
    seen: List[Tuple[float, float, float]] = []
    control = ArUcoDockingNode.execute_docking_control

    def spy(tx: float, tz: float, yaw: float) -> None:
        seen.append((tx, tz, yaw))
        control(node, tx, tz, yaw)

    node.execute_docking_control = spy
    node.cb_image(node.bridge.cv2_to_imgmsg(image, encoding="bgr8"))
    cmd = node.pub_cmd_vel.sent[-1]
    return (seen[-1] if seen else None), (cmd.linear.x, cmd.angular.z)


@pytest.mark.parametrize("docking", [0, 90, 180, 270], indirect=True)
@pytest.mark.parametrize("phi_deg", [0.0, 10.0, -10.0, 20.0, -20.0])
def test_marker_angle_is_the_turn_of_the_camera(docking: Any, phi_deg: float) -> None:
    pose, _ = _look(docking, _picture(0.0, 0.5, math.radians(phi_deg), docking.camera_rotation))
    assert pose is not None
    assert pose[0] == pytest.approx(0.0, abs=0.01) and pose[1] == pytest.approx(0.5, abs=0.02)
    assert math.degrees(pose[2]) == pytest.approx(phi_deg, abs=4.0)     # whole-pixel corners allow a few degrees


@pytest.mark.parametrize("tz", [0.3, 0.4, 0.5, 0.6])
def test_head_on_marker_is_driven_to_and_not_turned_away_from(docking: Any, tz: float) -> None:
    pose, (v, w) = _look(docking, _picture(0.0, tz, 0.0, 0))
    assert pose is not None
    assert v > 0.03 and abs(w) < 0.06, (pose, v, w)


@pytest.mark.parametrize("ahead_m, left_m, turn_deg", [
    (0.45, 0.0, 0.0), (0.45, 0.05, 5.0), (0.40, -0.05, -10.0), (0.35, 0.08, 10.0)])
def test_docking_ends_at_the_start_pose(docking: Any, ahead_m: float, left_m: float, turn_deg: float) -> None:
    """Unicycle in marker coordinates: x = axle to home along the normal, y = to the left of it. Ten pictures a second.
    """
    x, y, phi = ahead_m, left_m, math.radians(turn_deg)
    for _ in range(120):                                                    # the controller's own limit is 12 s
        depth = x + HOME_TO_MARKER_M - CAMERA_AHEAD_M * math.cos(phi)       # camera to the plane of the marker
        side = y + CAMERA_AHEAD_M * math.sin(phi)
        tx = side * math.cos(phi) + depth * math.sin(phi)
        tz = depth * math.cos(phi) - side * math.sin(phi)
        _, (v, w) = _look(docking, _picture(tx, tz, phi, 0))
        if docking.docking_complete:
            break
        x, y, phi = x - 0.1 * v * math.cos(phi), y + 0.1 * v * math.sin(phi), phi + 0.1 * w
    assert math.hypot(x, y) < 0.10, (x, y, math.degrees(phi))
