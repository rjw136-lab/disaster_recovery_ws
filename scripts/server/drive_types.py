"""What the parts of the drive view server hand to each other (#129). Needs no GPU."""
import math
from typing import Any, Dict, NamedTuple, Optional, Tuple

import numpy as np

Pose = Tuple[float, float, float]             # x, y (m), yaw (rad)


class Lens(NamedTuple):
    """The upright camera picture and where the camera sits on the robot."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    foot_from_cam: Tuple[Tuple[float, ...], ...]              # 3 x 4
    lidar: Tuple[float, float] = (0.0, 0.0)                   # x, y (m) of the LiDAR on the robot

    @staticmethod
    def read(d: Dict[str, Any]) -> 'Lens':
        m = np.asarray(d['foot_from_cam'], float)[:3]
        lens = Lens(int(d['width']), int(d['height']), float(d['fx']), float(d['fy']), float(d['cx']), float(d['cy']),
                    tuple(tuple(row) for row in m.tolist()), (float(d.get('lidar', (0, 0))[0]),
                                                              float(d.get('lidar', (0, 0))[1])))
        if (m.shape != (3, 4) or not np.isfinite(m).all() or m[2, 3] <= 0 or np.abs(m[:, 3]).max() > 10
                or m[2, 1] > -0.5                             # its picture must be upright
                or not all(map(math.isfinite, (*lens[2:6], *lens.lidar)))
                or max(map(abs, lens[2:6])) > 1e5 or max(map(abs, lens.lidar)) > 10
                or np.abs(m[:, :3] @ m[:, :3].T - np.eye(3)).max() > 0.01 or np.linalg.det(m[:, :3]) < 0
                or not (64 <= lens.width <= 2000 and 64 <= lens.height <= 2000 and lens.fx > 1 and lens.fy > 1)):
            raise ValueError('not a camera')
        return lens


class Found(NamedTuple):
    """One answer of a detector, in points of the photo."""
    name: str
    score: float
    box: Tuple[float, float, float, float]
    shape: Optional[np.ndarray] = None  # rows x cols bool, when the detector knows more than the box
    agreed: bool = False                # another detector saw the same there
