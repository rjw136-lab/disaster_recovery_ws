"""World registration and aging of display-only range hits, without ROS or a GPU."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
from drive_sweep import SweepMap, eviction_index  # noqa: E402


def test_rotated_translated_duplicate_stale_and_expired():
    m = SweepMap()
    points = np.array([[1., 0.], [0., -1.], [-1., 0.], [0., 1.], [1.001, 0.], [0., 55.]])
    m.observe(points, (1., 2., math.pi/2), (0., 0.), 1., 100.)
    assert len(m.xy) == 4
    for p in [[1., 3.], [2., 2.], [1., 1.], [0., 2.]]:
        assert np.linalg.norm(m.xy-p, axis=1).min() < .005
    m.observe(points, (3., 2., 0.), (0., 0.), 1., 101.)
    assert len(m.xy) == 4 and m.age(102.) == pytest.approx(2.)
    m.expire(102. + m.TTL)
    assert len(m.xy) == 0


def test_hits_behind_a_nearer_object_are_kept_but_clear_rays_erase_old_hits():
    m = SweepMap()
    def scan(points, t):
        m.observe(np.array(points), (0., 0., 0.), (-.032, 0.), t, t)
    scan([[1., 0.], [-1., 0.], [0., 1.]], 1.)
    scan([[2., 0.], [-.5, 0.]], 2.)
    assert [1., 0.] not in m.xy.tolist()
    assert [-1., 0.] in m.xy.tolist() and [0., 1.] in m.xy.tolist()
    m.LIMIT = 4
    scan([[1., 1.], [-1., -1.]], 3.)
    assert len(m.xy) == 4


def test_side_photo_survives_repeated_forward_motion_but_not_unbounded_history():
    photos = [SimpleNamespace(pose=(0., 0., yaw)) for yaw in [math.pi, 0., 0., 0., 0., 0., 0.]]
    assert eviction_index(photos) == 1
    photos[0].pose = (15., 0., math.pi)
    assert eviction_index(photos) == 0
