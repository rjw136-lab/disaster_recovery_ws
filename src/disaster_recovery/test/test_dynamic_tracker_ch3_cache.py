#!/usr/bin/env python3
"""Ch3 extrapolation cache of DynamicObstacleTracker.project_ch3 with explicit horizons (#52).

test_phase4_batch_regression_fixes.py checks the cache on the default-horizon path; this checks the explicit-horizon
path, whose cache-hit test no other test reached.
"""
import numpy as np

from disaster_recovery.dynamic_tracker import DynamicObstacleTracker, TrackedObstacle


def test_ch3_explicit_horizons_reuse_the_extrapolation_cache_at_the_same_stamp() -> None:
    """A second project_ch3 at the same now_sec reads the state the first one extrapolated.

    The second call does not extrapolate (cache hit), so it matches the first only through the cached state.
    """
    tracker = DynamicObstacleTracker()
    tracker.tracks[1] = TrackedObstacle(
        track_id=1,
        x=0.40,
        y=0.05,
        vx=0.30,
        vy=-0.10,
        radius=0.14,
        P_4x4=np.diag([0.02, 0.02, 0.05, 0.05]).astype(np.float64),
        last_update_stamp=1.0,
        age=4,
        hits=4,
        is_confirmed=True,
    )
    tracker._last_scan_stamp = 1.0
    first = tracker.project_ch3(rx=0.0, ry=0.0, rth=0.0, now_sec=1.15, horizons=(0.5, 1.0), weights=(1.0, 0.5))
    assert tracker._extrap_cache_stamp == 1.15
    s_cached, _ = tracker._extrap_cache_states[1]
    assert float(s_cached[0]) != 0.40, "the cached state must be the extrapolated one"
    second = tracker.project_ch3(rx=0.0, ry=0.0, rth=0.0, now_sec=1.15, horizons=(0.5, 1.0), weights=(1.0, 0.5))
    assert np.array_equal(first, second)
    assert float(first.max()) > 0.0
