"""State names, the waypoint type and the pose limit shared by recovery_controller and its helpers."""
import math


class SystemState:
    INIT = 'INIT'
    NORMAL_TELEOP = 'NORMAL_TELEOP'
    EMERGENCY_STOP = 'EMERGENCY_STOP'
    BACKTRACKING_ROTATE = 'BACKTRACKING_ROTATE'
    BACKTRACKING_TRANSLATE = 'BACKTRACKING_TRANSLATE'
    BACKTRACKING_HYBRID = 'BACKTRACKING_HYBRID'
    LOCAL_TD3_AVOIDANCE = 'LOCAL_TD3_AVOIDANCE'
    OBSTACLE_HOLD = 'OBSTACLE_HOLD'
    HANDOVER_TO_ARUCO = 'HANDOVER_TO_ARUCO'
    ARUCO_DOCKING = 'ARUCO_DOCKING'
    MISSION_COMPLETE = 'MISSION_COMPLETE'


# Odometry farther than this from its origin is handled like a NaN pose. No TurtleBot run comes near it, but the
# tracker's and the rolling planner's float32/int32 grid indices went out of range from 1e9 m and 1e18 m (IndexError;
# OverflowError past 1e307 m), killing the node (#50 review 3).
_POSE_ABS_LIMIT_M = 1.0e5


class Waypoint:
    def __init__(self, x: float, y: float, theta: float, scan_pts=None, match_pts=None, scan_pose=None):
        self.x = x
        self.y = y
        self.theta = theta
        self.scan_pts = scan_pts  # Nx2 numpy array of Cartesian laser points in robot frame
        self.match_pts = match_pts  # every beam of the same scan in base_link, the reference of the scan matching
        # Pose the scan was taken at. A waypoint is logged up to one scan period later: 4 cm and 7 deg in a turn (#139).
        self.scan_pose = scan_pose

    def distance_to(self, other_x: float, other_y: float) -> float:
        return math.hypot(self.x - other_x, self.y - other_y)
