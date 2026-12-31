"""Thread switching may change only while startup motion tables are being built."""
import sys
from pathlib import Path
from threading import Event, Timer

import pytest

from disaster_recovery import safe_interval_planner as planner


@pytest.fixture
def interval():
    original = sys.getswitchinterval()
    try:
        sys.setswitchinterval(.005)
        yield sys.getswitchinterval()
    finally:
        sys.setswitchinterval(original)


def test_prepare_builds_the_same_six_tables_then_restores(monkeypatch, interval):
    calls = []

    def record(*values):
        calls.append((sys.getswitchinterval(), values))

    monkeypatch.setattr(planner, '_motions', record)
    driver = planner.SafeIntervalDriver(in_thread=True, back_max=.08)
    try:
        driver.prepare(.18, .55)
        for task in driver._warm:
            task.result(timeout=5)
        assert sys.getswitchinterval() == interval
        assert [args for _, args in calls] == [
            (.18 * p, .55, .21, (.020, .060), .08) for p in (1., .9, .85, .8, .75, .7)]
        assert all(0 < q <= .0001 for q, _ in calls)
    finally:
        driver._pool.shutdown()


def test_warmup_failure_or_a_shorter_interval(monkeypatch, interval):
    def fail(*args):
        assert 0 < sys.getswitchinterval() <= .0001
        raise RuntimeError('test')

    monkeypatch.setattr(planner, '_motions', fail)
    driver = planner.SafeIntervalDriver(in_thread=True)
    try:
        for length in (interval, .00005):
            sys.setswitchinterval(length)
            before = sys.getswitchinterval()
            driver.prepare(.18, .55)
            for task in driver._warm:
                with pytest.raises(RuntimeError, match='test'):
                    task.result(timeout=5)
            assert sys.getswitchinterval() == before
    finally:
        driver._pool.shutdown()


def test_overlapping_warmups_and_cancellation(monkeypatch, interval):
    started = {v: Event() for v in (.18, .19)}
    done = {v: Event() for v in started}

    def block(v, *args):
        started[v].set()
        assert done[v].wait(5)

    monkeypatch.setattr(planner, '_motions', block)
    drivers = {v: planner.SafeIntervalDriver(in_thread=True) for v in started}
    try:
        for v, driver in drivers.items():
            driver.prepare(v, .55)
            assert started[v].wait(5)
        for driver in drivers.values():
            driver.reset()
        done[.18].set()
        drivers[.18]._pool.shutdown()
        assert 0 < sys.getswitchinterval() <= .0001
    finally:
        for v, driver in drivers.items():
            done[v].set()
            driver._pool.shutdown()
    assert sys.getswitchinterval() == interval


def test_external_change_wins(monkeypatch, interval):
    def external(*args):
        sys.setswitchinterval(.002)

    monkeypatch.setattr(planner, '_motions', external)
    driver = planner.SafeIntervalDriver(in_thread=True)
    try:
        driver.prepare(.18, .55)
        for task in driver._warm:
            task.result(timeout=5)
        assert sys.getswitchinterval() == .002
    finally:
        driver._pool.shutdown()


def test_destroy_node_cancels_pending_preparation_before_next_node(monkeypatch, interval):
    ros = pytest.importorskip('rclpy')
    from disaster_recovery.recovery_controller import RecoveryController

    def hold(*args):
        started.set()
        assert release.wait(5)

    started, release = Event(), Event()
    monkeypatch.setattr(planner, '_motions', hold)
    config = Path(__file__).resolve().parents[1] / 'config' / 'recovery_params_real.yaml'
    ros.init(args=['--ros-args', '--params-file', str(config), '-r', '/cmd_vel:=/test_idle/controller'])
    node = RecoveryController()
    pool = node.crossing_scheduler._pool
    jobs = list(node.crossing_scheduler._warm)
    unlock = Timer(.2, release.set)
    try:
        assert len(jobs) == 6 and started.wait(3)
        unlock.start()
        node.destroy_node()
        assert all(f.cancelled() for f in jobs[1:])
        assert jobs[0].done()
        assert sys.getswitchinterval() == interval
    finally:
        release.set()
        unlock.cancel()
        pool.shutdown()
        ros.try_shutdown()
