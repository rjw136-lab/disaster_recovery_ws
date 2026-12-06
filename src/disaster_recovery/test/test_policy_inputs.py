#!/usr/bin/env python3
"""Characterisation of the policy inputs the closed-loop scenarios do not reach (#54).

ContextRLStudentPolicy._build_step_and_patch turns a scan into the 34 step features and the local patch the RL
student sees; td3_policy.extract_state_vector does the same for the 28-dim TD3 state. The S3 refactor splits the
first and may speed up both, and must not change a bit of what they return. The scenarios and the other tests never
fill an empty bin from its neighbours, hold a vanished close bin with the near latch, build 2- or 5-channel patches,
reject a dynamic Ch3 of the wrong shape, or feed TD3 a dead, bad or sparse scan; the tests below pin those paths as
the code at 12603b7 runs them.

Scans have 360 rays from angle 0 in 1 degree steps; RL bin s and TD3 sector s both cover rays 15s-7 .. 15s+7.
The robot is at the origin heading 0, the goal at (1, 0).
"""
import math
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import pytest

from disaster_recovery.rl_context_policy import ContextRLStudentPolicy
from disaster_recovery.td3_policy import extract_state_vector

N_RAYS = 360
INCREMENT = 2.0 * math.pi / N_RAYS


def _scan(bins: Optional[Dict[int, float]] = None, rays: Optional[Dict[int, float]] = None) -> np.ndarray:
    """2.0 m everywhere, then the given value on every ray of a bin, then on single rays."""
    scan = np.full(N_RAYS, 2.0, dtype=np.float32)
    for s, value in (bins or {}).items():
        for i in range(15 * s - 7, 15 * s + 8):
            scan[i % N_RAYS] = value
    for i, value in (rays or {}).items():
        scan[i] = value
    return scan


def _norm(metres: float) -> np.float32:
    """A range as the features hold it: float32 metres over float32 3.5."""
    return np.float32(np.float32(metres) / np.float32(3.5))


def _step(scan: Any, ttl: Optional[np.ndarray] = None, patch_channels: int = 1,
          **extra: Any) -> Tuple[np.ndarray, np.ndarray]:
    return ContextRLStudentPolicy._build_step_and_patch(
        scan, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, near_latch_ttl=ttl, patch_channels=patch_channels,
        angle_min=0.0, angle_increment=INCREMENT, **extra)


FILL_CASES: Dict[str, Tuple[Dict[int, float], List[Tuple[int, int]]]] = {
    # bins of the scan, (empty bin, the known bin it must equal)
    "one": ({5: 1.0, 6: math.nan, 7: 1.5}, [(6, 5)]),
    "three": ({4: 1.0, 5: math.nan, 6: math.nan, 7: math.nan, 8: 1.5}, [(5, 4), (6, 4), (7, 8)]),
}


@pytest.mark.parametrize("case", ["one", "three"])
def test_scan_bins_fill_an_empty_bin_from_its_nearest_known_neighbours(case: str) -> None:
    bins, same = FILL_CASES[case]
    ttl = np.zeros(24, dtype=np.int32)
    feat, _patch = _step(_scan(bins=bins), ttl)
    assert feat[min(bins)] == _norm(1.0)
    assert feat[max(bins)] == _norm(1.5)
    for empty, known in same:
        assert feat[empty] == feat[known], (empty, known)
    assert not ttl.any()  # no known bin closer than 0.18 m, and empty bins do not latch


def test_near_latch_holds_a_vanished_close_bin_for_15_ticks() -> None:
    ttl = np.zeros(24, dtype=np.int32)
    _step(_scan(bins={0: 0.15}), ttl)
    assert ttl[0] == 15 and not ttl[1:].any()
    vanished = _scan(bins={0: math.nan})
    for tick in range(2, 17):
        feat, patch = _step(vanished, ttl)
        assert feat[0] == _norm(0.12), tick
        # The latched bin's point (0.12 m, 0) is cell (6, 5): its y index is float32(0.9) / 0.15 = 5.9999995.
        assert patch[6, 5] == 1.0 and patch.sum() == 1.0, tick
        assert ttl[0] == 16 - tick, tick
    feat, patch = _step(vanished, ttl)  # tick 17: the latch has run out, the bin takes its neighbours' 2.0 m
    assert feat[0] == _norm(2.0)
    assert not patch.any()
    assert ttl[0] == 0


def test_two_channel_patch_stacks_ch0_and_ch1() -> None:
    scan = _scan(bins={0: 0.5})
    obstacles = [(0.6, 0.0, 0.1)]
    _feat, patch = _step(scan, patch_channels=2, semantic_obstacles=obstacles)
    _feat, ch0 = _step(scan)
    ch1, _ch2 = ContextRLStudentPolicy.project_semantic_channels(0.0, 0.0, 0.0, semantic_obstacles=obstacles)
    assert patch.shape == (2, 12, 12) and patch.dtype == np.float32
    assert patch[0].tobytes() == ch0.tobytes()
    assert patch[1].tobytes() == ch1.tobytes()
    assert patch[1].max() > 0.0


def test_phase4_patch_rejects_a_dynamic_ch3_of_the_wrong_shape() -> None:
    with pytest.raises(ValueError, match=r"^dynamic_ch3 shape must be \(12, 12\), got \(11, 12\)$"):
        _step(_scan(), patch_channels=4, dynamic_ch3=np.zeros((11, 12), dtype=np.float32))


def test_five_channel_patch_pads_with_zeros() -> None:
    ch3 = np.full((12, 12), 2.0)
    ch3[3, 4] = math.nan
    _feat, patch = _step(_scan(), patch_channels=5, dynamic_ch3=ch3)
    assert patch.shape == (5, 12, 12) and patch.dtype == np.float32
    expected_ch3 = np.ones((12, 12), dtype=np.float32)
    expected_ch3[3, 4] = 0.0
    assert patch[3].tobytes() == expected_ch3.tobytes()  # 2.0 clipped to 1.0, NaN to 0.0
    assert not patch[4].any()


DEAD_SCANS: Dict[str, Optional[np.ndarray]] = {
    "nan": np.full(N_RAYS, np.nan, dtype=np.float32),
    "empty": np.zeros(0, dtype=np.float32),
    "none": None,
}


@pytest.mark.parametrize("case", ["nan", "empty", "none"])
def test_state_vector_invalid_or_empty_scan_is_the_safe_floor(case: str) -> None:
    state = extract_state_vector(DEAD_SCANS[case], 0.0, 0.0, 0.0, 1.0, 0.0)
    assert state.shape == (28,) and state.dtype == np.float32
    assert (state[:24] == np.float32(0.10 / 3.5)).all()
    assert state[24] == 0.5 and state[25] == 0.0


def test_state_vector_bad_ray_takes_the_nearer_neighbour() -> None:
    state = extract_state_vector(_scan(rays={97: 1.0, 98: math.nan}), 0.0, 0.0, 0.0, 1.0, 0.0)
    assert state[6] == _norm(1.0)  # ray 97
    assert state[7] == state[6]  # ray 98, the first of sector 7, takes the nearer neighbour 1.0 m


def test_state_vector_wide_gap_of_bad_rays_takes_the_safe_floor() -> None:
    # 43 bad rays (98-140) are a wider gap than 2 * 360 // 24 = 30 rays: they take the 0.10 m floor instead.
    rays = {97: 1.0}
    rays.update({i: math.nan for i in range(98, 141)})
    state = extract_state_vector(_scan(rays=rays), 0.0, 0.0, 0.0, 1.0, 0.0)
    floor = np.float32(np.float32(0.1) / np.float32(3.5))
    assert state[7] == floor and state[8] == floor and state[9] == floor


def test_state_vector_unpopulated_sectors_take_the_neighbour_minimum() -> None:
    scan = np.full(12, 2.0, dtype=np.float32)  # one ray every 30 degrees: only the even sectors get a ray
    scan[0] = 1.0
    state = extract_state_vector(scan, 0.0, 0.0, 0.0, 1.0, 0.0)
    assert np.isfinite(state).all()
    assert state[0] == _norm(1.0)
    assert state[1] == state[0] and state[23] == state[0]  # beside sector 0
    assert state[3] == state[2] == _norm(2.0)
