"""Where odom lies in the map, for the programs that show both (#127).

The robot reports its place in odom. Cartographer draws the map and keeps correcting where odom lies in it.
"""
import math
from collections import deque
from typing import Deque, Optional, Tuple

Pose2D = Tuple[float, float, float]                 # x (m), y (m), yaw (rad)

JUMP_M, JUMP_RAD = 0.5, math.radians(20.0)
ROBOT_CLOCK_LUA = 'turtlebot3_lds_2d_robot_clock.lua'


def apply_pose(pose: Pose2D, x: float, y: float) -> Tuple[float, float]:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * x - s * y, pose[1] + s * x + c * y


def then(a: Pose2D, b: Pose2D) -> Pose2D:
    """The pose b, which is told in the frame of a, in the frame of a's parent."""
    return (*apply_pose(a, b[0], b[1]), a[2] + b[2])


def back(a: Pose2D) -> Pose2D:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def map_with_true_lidar(map_from_odom: Pose2D, robot: Pose2D, believed: Pose2D, true: Pose2D) -> Pose2D:
    """Where odom really lies in the map, when the LiDAR sits elsewhere on the robot than its URDF says (#134).

    Cartographer finds the place of the LiDAR in the map and takes the robot's from the URDF. robot: its pose in odom;
    believed, true: the LiDAR on the robot, by the URDF and as it was measured."""
    foot = then(then(then(map_from_odom, robot), believed), back(true))
    return then(foot, back(robot))


def map_was_replaced(old: Pose2D, new: Pose2D, robot_xy: Tuple[float, float]) -> bool:
    """True when the robot would jump in the map: Cartographer started again, or closed a loop with a big step.

    What was drawn in the old map is then only right after it has been carried over through odom. The step is measured
    where the robot is, because far from the start a small turn alone moves the origin of odom a long way.
    """
    a, b = apply_pose(old, *robot_xy), apply_pose(new, *robot_xy)
    turn = math.remainder(new[2] - old[2], 2.0 * math.pi)
    return math.hypot(b[0] - a[0], b[1] - a[1]) > JUMP_M or abs(turn) > JUMP_RAD


class PoseHistory:
    """The last odometry poses by the robot's own time stamps."""

    def __init__(self, seconds: float = 5.0, max_gap_s: float = 0.5):
        self._seconds, self._max_gap_s = seconds, max_gap_s
        self._poses: Deque[Tuple[float, Pose2D]] = deque(maxlen=1000)

    def add(self, stamp_s: float, pose: Pose2D) -> None:
        if self._poses and stamp_s <= self._poses[-1][0]:
            if stamp_s == self._poses[-1][0]:
                self._poses.pop()                   # a clock that stands still
            elif self._poses[-1][0] - stamp_s > 1.0:
                self._poses.clear()                 # the robot's clock was set back, or another recording started
            else:
                return                              # /odom may arrive out of order: a later pose is already here
        self._poses.append((stamp_s, pose))
        while stamp_s - self._poses[0][0] > self._seconds:
            self._poses.popleft()

    def at(self, stamp_s: float) -> Optional[Pose2D]:
        """The pose at this moment, or None when there was no odometry close to it on both sides."""
        after = next((i for i, (t, _) in enumerate(self._poses) if t >= stamp_s), None)
        if after is None:
            return None
        t1, p1 = self._poses[after]
        if t1 == stamp_s:
            return p1
        if after == 0:
            return None
        t0, p0 = self._poses[after - 1]
        if t1 - t0 > self._max_gap_s:
            return None
        k = (stamp_s - t0) / (t1 - t0)
        turn = math.remainder(p1[2] - p0[2], 2.0 * math.pi)
        return p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]), p0[2] + k * turn

    def newest(self) -> Optional[Tuple[float, Pose2D]]:
        return self._poses[-1] if self._poses else None

    def __len__(self) -> int:
        return len(self._poses)
