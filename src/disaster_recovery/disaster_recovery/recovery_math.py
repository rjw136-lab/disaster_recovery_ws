"""Angle wrapping, quaternion yaw, motor deadzone compensation and the RL blend gate of the recovery controller."""
import math
from typing import Optional


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]; NaN for a non-finite angle."""
    if -math.pi <= angle <= math.pi:
        return angle
    if not math.isfinite(angle):
        # The former while-loop never returned for +/-inf (N1).
        return math.nan
    # One wrap covers every call site (atan2 results, heading differences, scan angles) and keeps the
    # former loop's arithmetic bit for bit; larger angles reduce in O(1) instead of O(|angle|) steps.
    wrapped = angle - 2.0 * math.pi if angle > 0.0 else angle + 2.0 * math.pi
    if -math.pi <= wrapped <= math.pi:
        return wrapped
    return math.atan2(math.sin(angle), math.cos(angle))


def apply_motor_deadzone(
    v_cmd: float,
    w_cmd: float,
    min_v: float = 0.0,
    min_w: float = 0.0,
    v_max: float = 0.20,
    w_max: float = 0.65,
    min_v_reverse: float = -0.10,
    suppress_v_boost: bool = False,
    suppress_w_boost: bool = False,
) -> tuple[float, float]:
    """
    Compensate OpenCR/Dynamixel stiction deadzone while keeping explicit zero holds untouched.
    When suppress_v_boost / suppress_w_boost is True (e.g., CBF decelerated that axis for safety),
    sub-threshold commands clamp to 0.0 instead of boosting upward across the safety barrier.
    """
    v_out = float(v_cmd)
    w_out = float(w_cmd)

    if not (math.isfinite(v_out) and math.isfinite(w_out)):
        return 0.0, 0.0

    if abs(v_out) <= 1e-4 and abs(w_out) <= 1e-4:
        return 0.0, 0.0

    if min_v > 0.0:
        if abs(v_out) <= 0.005:
            v_out = 0.0
        elif abs(v_out) < min_v:
            v_out = 0.0 if suppress_v_boost else math.copysign(min_v, v_out)

    if min_w > 0.0:
        if abs(w_out) <= 0.02:
            w_out = 0.0
        elif abs(w_out) < min_w:
            w_out = 0.0 if suppress_w_boost else math.copysign(min_w, w_out)

    v_out = max(float(min_v_reverse), min(float(v_max), v_out))
    w_out = max(-float(w_max), min(float(w_max), w_out))
    return v_out, w_out


def compute_rl_blend_weight(
    front_min: float,
    side_clearance: float,
    used_tight_pass: bool,
    max_alpha: float = 0.70,
    min_side: Optional[float] = None,
    has_nearby_semantic: bool = False,
    semantic_proximity: Optional[float] = None,
    valve_deadband: float = 0.0,
    prev_alpha: float = 0.0,
) -> float:
    """Gate RL blend weight to 0 in narrow pinches/doorways while smoothly ramping authority near semantic hazards.

    `valve_deadband` shifts the zero-gates by +/-deadband depending on whether the
    blend valve was previously open (hysteresis against threshold chattering).
    """
    if semantic_proximity is None:
        sem_prox = 1.0 if has_nearby_semantic else 0.0
    else:
        sem_prox = max(0.0, min(1.0, float(semantic_proximity)))
    boost_cap = max(max_alpha, 0.82)
    eff_max_alpha = max_alpha + (boost_cap - max_alpha) * sem_prox
    off = float(valve_deadband) if prev_alpha <= 1e-6 else -float(valve_deadband)
    if used_tight_pass or front_min < 0.28 + off or side_clearance < 0.62 + off:
        return 0.0
    if min_side is not None and min_side < 0.19 + off:
        return 0.0
    front_gate = min(1.0, max(0.0, (front_min - 0.28) / (0.45 - 0.28)))
    side_gate = min(1.0, max(0.0, (side_clearance - 0.62) / (0.85 - 0.62)))
    alpha = float(eff_max_alpha * min(front_gate, side_gate))
    if min_side is not None and min_side < 0.32:
        alpha *= max(0.0, (min_side - 0.19) / (0.32 - 0.19))
    return float(alpha)


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract Euler yaw angle from quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)
