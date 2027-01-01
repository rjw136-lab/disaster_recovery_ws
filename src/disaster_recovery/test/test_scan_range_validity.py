"""REP 117 range limits of /scan in the recovery controller and the blackbox recorder (#57).

The LDS-01 driver (hls_lfcd_lds_driver, humble) sets range_min 0.12 m and range_max 3.5 m, sends 0.0 for no return and
passes readings beyond range_max unclamped (up to 65.535 m). Gazebo's ray sensor sends +inf for no return and clamps
its noisy returns into [range_min, range_max]. The message definition says returns outside that interval are to be
discarded.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from disaster_recovery.blackbox_recorder import BlackboxRecorderNode
from disaster_recovery.recovery_controller import RecoveryController, SystemState

_SCAN_INC = 2.0 * math.pi / 360.0
_LDS01 = {"range_min": 0.12, "range_max": 3.5}


def _scan(ranges, **limits):
    """A LaserScan stand-in; leave out range_min/range_max for a message that does not carry them."""
    return SimpleNamespace(
        ranges=[float(r) for r in ranges],
        angle_min=0.0,
        angle_increment=_SCAN_INC,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=101, nanosec=0)),
        **limits,
    )


def _scan_ctrl(smoke_prob=0.0):
    """The attributes cb_scan() reads, with /odom not yet initialised so it stores no pose."""
    c = RecoveryController.__new__(RecoveryController)
    c.state = SystemState.BACKTRACKING_HYBRID
    c.smoke_lidar_noise_prob = smoke_prob
    c.enable_lidar_despike = False
    c._scan_tick_seq = 0
    c.odom_initialized = False
    c.lidar_min_dist = 0.12
    c.lidar_fov = 0.6
    c.lidar_danger_dist = 0.25
    c.td3_clearance_dist = 0.40
    c.enable_lidar_slip_residual = False
    c._prev_slip_scan_pts = None
    c._prev_slip_scan_stamp = None
    c.start_scan_pts = None
    c.latest_scan_pts = None
    c.latest_scan_stamp_sec = None
    return c


def _lds01_ranges():
    r = np.full(360, 1.0)
    r[2] = 0.08  # below range_min, 2 deg left of the heading: an ultra-close obstacle
    r[10] = 4.2  # beyond range_max
    r[20] = 65.535  # the largest reading the LDS-01 driver can send
    r[30] = 0.0  # LDS-01 no return
    r[50] = 3.5  # exactly range_max
    r[60] = math.inf
    r[70] = math.nan
    return r


def test_scan_range_limits_reads_usable_metadata_only():
    """A message that leaves the limits unset (0, 0), non-finite or reversed has no range to apply: None."""
    from disaster_recovery.recovery_math import scan_range_limits

    assert scan_range_limits(SimpleNamespace(**_LDS01)) == (0.12, 3.5)
    assert scan_range_limits(SimpleNamespace()) is None
    for r_min, r_max in [(0.0, 0.0), (math.nan, 3.5), (0.12, math.nan), (0.12, math.inf), (0.5, 0.3), (-0.1, 3.5)]:
        assert scan_range_limits(SimpleNamespace(range_min=r_min, range_max=r_max)) is None, (r_min, r_max)


def test_controller_scan_turns_returns_beyond_range_max_into_no_return():
    """A finite return beyond range_max becomes +inf, the no return Gazebo sends. 0.0 (LDS-01 no return), returns below
    range_min, range_max itself, +inf and NaN stay as they were, and the ultra-close return still stops the robot."""
    c = _scan_ctrl()
    r = _lds01_ranges()

    c.cb_scan(_scan(r, **_LDS01))

    got = np.array(c.latest_raw_ranges, dtype=np.float64)
    want = r.astype(np.float32).astype(np.float64)
    want[[10, 20]] = math.inf
    np.testing.assert_array_equal(got, want)
    assert c.obstacle_detected and c.td3_obstacle_detected


@pytest.mark.parametrize(
    "limits",
    [{}, {"range_min": 0.0, "range_max": 0.0}, {"range_min": 0.12, "range_max": math.nan}],
    ids=["missing", "unset", "nan"],
)
def test_controller_scan_without_usable_limits_keeps_every_return(limits):
    """Guard: limits a message does not carry must not turn every return into +inf, which would blind the robot."""
    c = _scan_ctrl()
    r = _lds01_ranges()

    c.cb_scan(_scan(r, **limits))

    np.testing.assert_array_equal(np.array(c.latest_raw_ranges), r.astype(np.float32))


def test_smoke_simulation_is_the_same_with_and_without_the_range_limit():
    """The smoke backscatter spikes (0.18-0.68 m) and dropouts (+inf) of an emergency return land on the same rays with
    the same values whether the scan carries its limits or not; the only difference is that returns beyond range_max
    which no spike or dropout touched read +inf instead of their raw value."""
    r = np.linspace(0.5, 3.0, 360)
    r[100:120] = 4.2
    r[[200, 250, 300]] = 7.7
    with_limits = _scan_ctrl(smoke_prob=0.1)
    without_limits = _scan_ctrl(smoke_prob=0.1)

    with_limits.cb_scan(_scan(r, **_LDS01))
    without_limits.cb_scan(_scan(r))

    got = np.array(with_limits.latest_raw_ranges, dtype=np.float32)
    plain = np.array(without_limits.latest_raw_ranges, dtype=np.float32)
    spiked = plain < r.astype(np.float32)
    assert spiked.sum() >= 4 and np.isinf(plain).sum() >= 4  # precondition: the smoke model ran
    assert np.all(plain[spiked] >= np.float32(0.18)) and np.all(plain[spiked] <= np.float32(0.68))
    np.testing.assert_array_equal(got, np.where(plain > np.float32(3.5), np.float32(np.inf), plain))


def _blackbox():
    node = BlackboxRecorderNode.__new__(BlackboxRecorderNode)
    node.curr_min_scan = 99.0
    node.scan_file = None                       # not recording
    return node


def test_blackbox_min_scan_ignores_returns_outside_the_sensor_range():
    """0.08 m sits below the LDS-01's 0.12 m range_min: not a distance the recorder may log as the closest return."""
    node = _blackbox()

    node.cb_scan(_scan([0.0, 0.08, 0.5, 4.2, math.inf, math.nan, 1.0], **_LDS01))

    assert node.curr_min_scan == 0.5


def test_blackbox_min_scan_reports_no_return_when_every_reading_is_beyond_range_max():
    node = _blackbox()

    node.cb_scan(_scan([0.0, 4.2, 65.535, math.inf], **_LDS01))

    assert node.curr_min_scan == 99.0


def test_blackbox_min_scan_keeps_the_range_limits_inclusive():
    """Guard: Gazebo clamps noisy returns to exactly range_min and range_max (as float32), and those are in range."""
    r_min = float(np.float32(0.12))
    node = _blackbox()

    node.cb_scan(_scan([r_min, 1.0], range_min=r_min, range_max=3.5))
    assert node.curr_min_scan == r_min

    node.cb_scan(_scan([3.5, 4.2], range_min=r_min, range_max=3.5))
    assert node.curr_min_scan == 3.5


def test_blackbox_min_scan_keeps_the_old_floor_for_unset_limits():
    """Guard: a message without usable limits still drops 0.0 dropouts and returns up to 0.05 m, and nothing else."""
    node = _blackbox()

    node.cb_scan(_scan([0.0, 0.03, 4.2], range_min=0.0, range_max=0.0))

    assert node.curr_min_scan == 4.2
