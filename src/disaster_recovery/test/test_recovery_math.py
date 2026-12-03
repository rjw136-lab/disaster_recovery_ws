"""recovery_math: the array form of the angle wrap gives the bits of the scalar form (#51)."""
import math

import numpy as np

from disaster_recovery.recovery_math import normalize_angle, normalize_angles


def test_normalize_angles_matches_normalize_angle_bit_for_bit():
    """cb_scan wraps the bearings of a whole scan with normalize_angles instead of one normalize_angle call per
    ray. Every element must keep the bits of normalize_angle, or a ray at the edge of the forward or TD3 window
    could change sides."""
    rng = np.random.default_rng(51)
    cases = [
        # 360-ray scans that start at 0 and at -pi.
        np.arange(360) * (2.0 * math.pi / 360),
        -math.pi + np.arange(360) * (2.0 * math.pi / 360),
        # Edges of the one-wrap branch, the atan2 fallback and non-finite input.
        np.array([math.pi, -math.pi, math.nextafter(math.pi, 4.0), math.nextafter(-math.pi, -4.0),
                  3.0 * math.pi, math.nextafter(3.0 * math.pi, 10.0), -3.0 * math.pi, 1.0e12, -1.0e12,
                  math.inf, -math.inf, math.nan, 0.0, -0.0]),
    ]
    cases += [rng.uniform(-scale, scale, 500) for scale in (4.0, 10.0, 1.0e6) for _ in range(10)]
    for angles in cases:
        got = normalize_angles(angles).view(np.uint64)
        want = np.array([normalize_angle(a) for a in angles], dtype=np.float64).view(np.uint64)
        assert np.array_equal(got, want), f"differs at {angles[got != want][:5]}"
