"""Onboard YOLO26n stage 3, task 3: tracker (median, EMA, TTL, 3-hit publish), marker ids and the payload (#56)."""
import json
import os
import sys

import pytest

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from disaster_recovery.onboard_yolo_tracker import (  # noqa: E402
    Detection,
    OnboardTracker,
    TrackerConfig,
    TrackView,
    build_payload,
    run_index_from_time,
)

NAMES = {0: 'low_obstacle', 1: 'person'}
RADII = {0: 0.22, 1: 0.55}


def _det(x, y=0.0, cls=0, conf=0.9, truncated=False):
    return Detection(class_id=cls, x=x, y=y, conf=conf, truncated=truncated)


def test_median_then_ema_values():
    """Median of the last 5 positions, then EMA with alpha 0.7: 1.0, 0.7*1.1 + 0.3*1.0 = 1.07, 0.7*1.1 + 0.3*1.07."""
    tr = OnboardTracker(TrackerConfig())
    want = [1.0, 1.07, 1.091]
    for i, (x, t) in enumerate([(1.0, 0.0), (1.2, 0.4), (1.1, 0.8)]):
        assert tr.publishable(t) == []
        tr.update([_det(x)], t)
        (view,) = tr.views()
        assert view.x == pytest.approx(want[i], abs=1e-9)
    assert [v.hits for v in tr.publishable(0.8)] == [3]


def test_marker_id_layout():
    assert run_index_from_time(1_700_012_345.9) == 12345
    tr = OnboardTracker(TrackerConfig(run_index=12345))
    for t in (0.0, 0.4, 0.8):
        tr.update([_det(1.0), _det(2.5, cls=1)], t)
    assert [v.marker_id for v in tr.publishable(0.8)] == [123540001, 123540002]


def test_gates_differ_by_class():
    """0.7 m is inside the person gate (0.8 m) and outside the low-obstacle gate (0.5 m)."""
    for cls, tracks in ((1, 1), (0, 2)):
        tr = OnboardTracker(TrackerConfig())
        tr.update([_det(1.0, cls=cls)], 0.0)
        tr.update([_det(1.7, cls=cls)], 0.4)
        assert len(tr) == tracks, cls


def test_classes_never_merge():
    tr = OnboardTracker(TrackerConfig())
    tr.update([_det(1.0, cls=0), _det(1.0, cls=1)], 0.0)
    assert len(tr) == 2


def test_truncated_detection_keeps_position():
    """A box cut by the frame's bottom counts as a sighting but does not move the track."""
    tr = OnboardTracker(TrackerConfig())
    for t in (0.0, 0.4, 0.8):
        tr.update([_det(1.0)], t)
    tr.update([_det(1.3, truncated=True)], 1.2)
    (view,) = tr.publishable(1.2)
    assert view.x == pytest.approx(1.0) and view.hits == 4 and view.low_confidence is True
    tr.update([_det(1.0)], 1.6)
    (view,) = tr.publishable(1.6)
    assert view.low_confidence is False


def test_empty_frames_keep_tracks_until_ttl():
    tr = OnboardTracker(TrackerConfig())
    for t in (0.0, 0.4, 0.8):
        tr.update([_det(1.0)], t)
    for t in (1.2, 2.0, 3.5, 5.0, 5.7):
        tr.update([], t)
        (view,) = tr.publishable(t)
        assert view.hits == 3
    tr.update([], 5.81)
    assert len(tr) == 0 and tr.publishable(5.81) == []


def test_reset_keeps_marker_ids_unique():
    """After a reset (a failback) new tracks do not reuse the ids the controller may still cache."""
    tr = OnboardTracker(TrackerConfig(run_index=7))
    tr.update([_det(1.0)], 0.0)
    tr.reset()
    assert len(tr) == 0
    for t in (1.0, 1.4, 1.8):
        tr.update([_det(1.0)], t)
    assert [v.marker_id for v in tr.publishable(1.8)] == [90000 + 7 * 10000 + 2]


def test_payload_matches_host_schema():
    views = [
        TrackView(marker_id=123540001, class_id=0, x=1.23456, y=-0.5, conf=0.876543, hits=3, low_confidence=False),
        TrackView(marker_id=123540002, class_id=1, x=2.0, y=0.25, conf=0.5, hits=5, low_confidence=True),
    ]
    doc = json.loads(build_payload(views, NAMES, RADII))
    assert doc['frame_id'] == 'odom'
    keys = {'marker_id', 'class_id', 'class_name', 'x', 'y', 'z', 'radius', 'channel', 'conf', 'hits',
            'low_confidence'}
    assert [set(o) for o in doc['objects']] == [keys, keys]
    a, b = doc['objects']
    assert (a['channel'], a['radius'], a['class_name']) == (1, 0.22, 'low_obstacle')
    assert (b['channel'], b['radius'], b['class_name']) == (2, 0.55, 'person')
    assert a['x'] == 1.2346 and a['conf'] == 0.8765 and a['z'] == 0.0
    assert b['low_confidence'] is True and b['hits'] == 5 and b['marker_id'] == 123540002
