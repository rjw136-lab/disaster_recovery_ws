"""The LiDAR despike filter of cb_scan (Phase 2-B Layer 0), pinned on a hand-built scan (#51)."""
import numpy as np

from disaster_recovery.recovery_controller import RecoveryController


def test_despike_replaces_isolated_returns_and_keeps_the_rest():
    """A return closer than 2.2 m with fewer than 3 rays within 0.24 m in its 7-ray window becomes the window's
    75th percentile. Solid obstacles, ultra-close returns, far returns and dropouts stay, and the input is not
    changed, because cb_scan compares it with the output. The window wraps around the scan: index 0 sits in an
    obstacle that spans the seam, so only a circular window sees six rays at 1.0 m around it."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[[356, 357, 358, 359, 1, 2, 3]] = 1.0  # obstacle across the seam
    r[0] = 0.3  # spike inside it
    r[100] = 0.5  # 1-ray spike
    r[200:202] = 0.6  # 2-ray spike
    r[300:305] = 1.0  # solid 5-ray obstacle
    r[50] = 0.05  # ultra-close positive return
    r[10] = np.inf  # dropout
    r[150] = 2.5  # isolated, but beyond 2.2 m
    before = r.copy()
    want = r.copy()
    want[0] = 1.0
    want[100] = 3.0
    want[200:202] = 3.0

    got = RecoveryController._despike_lidar_ranges(r)

    assert got.dtype == np.float32
    np.testing.assert_array_equal(got, want)
    np.testing.assert_array_equal(r, before)
