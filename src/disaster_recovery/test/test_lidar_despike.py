"""The LiDAR despike filter of cb_scan (Phase 2-B Layer 0), pinned on a hand-built scan (#51)."""
import numpy as np

from disaster_recovery.recovery_controller import (
    DESPIKE_MAX_SCAN_DT_S,
    DESPIKE_PROTECT_RANGE_M,
    RecoveryController,
)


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


def test_explicit_none_prev_matches_the_single_argument_call():
    """The spatio-temporal extension must stay backward compatible: prev_ranges=None behaves like the old
    single-argument call, bit for bit."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[100] = 0.5
    r[200:202] = 0.6
    base = RecoveryController._despike_lidar_ranges(r)
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=None, dt_s=0.1)
    np.testing.assert_array_equal(got, base)
    assert got[100] == 3.0
    assert got[200:202].tolist() == [3.0, 3.0]


def test_thin_obstacles_survive_with_temporal_support():
    """A 1-ray and a 2-ray thin obstacle (chair-leg scale) seen on consecutive scans inside +-2 rays and
    +-0.05 m are preserved instead of being replaced by the background percentile."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[50] = 0.5  # 1-ray thin obstacle
    r[150] = 0.6
    r[151] = 1.0  # 2-ray slanted thin pair
    prev = np.full(360, 3.0, dtype=np.float32)
    prev[52] = 0.53  # +2-ray offset, 0.03 m from the current return
    prev[148] = 0.62  # -2-ray
    prev[154] = 0.97  # +3-ray, still inside the wrapped window
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=0.1)
    assert got[50] == np.float32(0.5)
    assert got[150] == np.float32(0.6)
    assert got[151] == np.float32(1.0)
    # Without the previous scan the same returns are despiked as isolated spikes.
    base = RecoveryController._despike_lidar_ranges(r)
    assert base[50] == 3.0
    assert base[150] == 3.0
    assert base[151] == 3.0


def test_single_frame_spike_is_still_despiked_with_prev_background():
    """A spike with no matching previous-scan return keeps the old background-percentile replacement."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[100] = 0.5
    prev = np.full(360, 3.0, dtype=np.float32)
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=0.1)
    assert got[100] == 3.0


def test_beyond_protect_range_is_not_temporally_protected():
    """Temporal protection stops at DESPIKE_PROTECT_RANGE_M: a 1-ray return beyond it follows the old rule
    even when the previous scan agrees, while one just below the limit is preserved."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[200] = DESPIKE_PROTECT_RANGE_M + 0.30
    r[201] = DESPIKE_PROTECT_RANGE_M - 0.05
    prev = r.copy()
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=0.1)
    assert got[200] == 3.0
    assert got[201] == r[201]


def test_seam_spanning_return_and_length_mismatch():
    """A thin return at index 0 is preserved through the wrap-around window when its support sits at index
    359; a prev_ranges of the wrong length falls back safely to the spatial-only result."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[0] = 0.5
    prev = np.full(360, 3.0, dtype=np.float32)
    prev[359] = 0.52  # wrap-around support across the index 0 seam
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=0.1)
    assert got[0] == 0.5
    base = RecoveryController._despike_lidar_ranges(r)
    assert base[0] == 3.0
    mismatch = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev[:-1], dt_s=0.1)
    np.testing.assert_array_equal(mismatch, base)


def test_invalid_dt_disables_temporal_support():
    """Temporal support needs 0 < dt <= DESPIKE_MAX_SCAN_DT_S; zero, negative, stale and missing stamps all
    fall back to the spatial-only filter, while the exact dt limit still protects."""
    r = np.full(360, 3.0, dtype=np.float32)
    r[100] = 0.5
    prev = r.copy()
    for dt in (0.0, -0.1, DESPIKE_MAX_SCAN_DT_S + 0.1, None):
        got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=dt)
        assert got[100] == 3.0, dt
    got = RecoveryController._despike_lidar_ranges(r, prev_ranges=prev, dt_s=DESPIKE_MAX_SCAN_DT_S)
    assert got[100] == 0.5