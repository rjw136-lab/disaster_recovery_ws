"""What the robot passed stays on the screen in its real place, once, and goes when it is no longer there (#127)."""
import math
import os

import numpy as np
import pytest

from disaster_recovery import relief_map
from disaster_recovery.camera_mount import load_camera_mount
from disaster_recovery.relief_map import BLOCK_M, JOIN_M, ReliefMap
from disaster_recovery.scene_builder import DEPTH_SHAPE, ShapeFitter, same_light

HERE = os.path.dirname(os.path.abspath(__file__))
MOUNT = load_camera_mount(os.path.join(HERE, '..', 'config', 'onboard_yolo_params.yaml'))
FITTER = ShapeFitter(MOUNT, DEPTH_SHAPE)
LENS = MOUNT.t_foot_cam[:3, 3]
GREY = np.full((640, 480, 3), 120, np.uint8)
BOX = (1.0, 1.4, -0.2, 0.2, 0.0, 0.5)               # x from, to, y from, to, z from, to (map, metres)
HERE_NOW, AWAY = (0.0, 0.0, 0.0), (0.0, 0.0, math.pi)
ROOM = [(2.4, 2.5, -4.0, 4.0, 0.0, 1.0), (-2.5, -2.4, -4.0, 4.0, 0.0, 1.0), (-4.0, 4.0, 2.4, 2.5, 0.0, 1.0),
        (-4.0, 4.0, -2.5, -2.4, 0.0, 1.0)]


def cast(origin, rays, boxes):
    """Length along each ray (as a multiple of the ray) to the floor or the first box."""
    with np.errstate(divide='ignore', invalid='ignore'):
        best = np.where(rays[..., 2] < -1e-6, -origin[2] / rays[..., 2], np.inf)
        for b in boxes:
            lo = (np.array(b[0::2]) - origin) / rays
            hi = (np.array(b[1::2]) - origin) / rays
            first, last = np.minimum(lo, hi).max(-1), np.maximum(lo, hi).min(-1)
            best = np.where((first < last) & (first > 0), np.minimum(best, first), best)
    return best


def turned(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])


def true_depth(pose, boxes):
    return cast(turned(LENS, pose) + [pose[0], pose[1], 0], turned(FITTER.rays, pose), boxes).clip(0.05, 8.0)


def lidar(pose, boxes):
    """Returns in base_footprint: 360 beams from the place of the LiDAR; beams without a return are missing."""
    a = np.radians(np.arange(360))
    rays = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], -1)
    origin = np.array([-0.032, 0.0, 0.182])
    far = cast(turned(origin, pose) + [pose[0], pose[1], 0], turned(rays, pose), boxes)
    return (origin + rays * far[:, None])[far < 3.5][:, :2]


class Drive:
    def __init__(self):
        self.relief = ReliefMap(FITTER)

    def look(self, pose, boxes, scan=None, people=(), turning=0.0, bend=lambda d: d, picture=GREY, times=1):
        for _ in range(times):
            fitted = FITTER.fit(bend(true_depth(pose, boxes)), scan, self.relief.anchors(pose))
            assert fitted is not None
            self.relief.add(fitted, pose, picture, list(people), turning, scan)
        return fitted

    def mesh(self, key):
        """Points (m, in the map), their colours and the triangles of one block, read as the page reads them."""
        cells = self.relief.cells(key)
        assert cells is not None
        body = self.relief.mesh(cells)
        n, m = np.frombuffer(body, '<u4', 2)
        xyz = np.frombuffer(body, '<u2', n * 4, 8).reshape(-1, 4)[:, :3] / 1000.0
        colour = np.frombuffer(body, np.uint8, n * 4, 8 + n * 8).reshape(-1, 4)
        corners = np.frombuffer(body, '<u2', m, 8 + n * 12).reshape(-1, 3)
        assert len(body) == 8 + n * 12 + m * 2 and (m == 0 or corners.max() < n)
        return xyz + [key[0] * BLOCK_M - JOIN_M, key[1] * BLOCK_M - JOIN_M, 0.0], colour, corners

    def points(self):
        return np.concatenate([np.zeros((0, 3)), *(self.mesh((i, j))[0] for i, j, _ in self.relief.listing())])


def on_box(points, box=BOX, slack=0.05):
    lo, hi = np.array(box[0::2]) - slack, np.array(box[1::2]) + slack
    return ((points > lo) & (points < hi)).all(-1)


def test_a_thing_stays_where_it_is_after_the_robot_has_turned_away():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], times=3)
    before = len(drive.points())
    drive.look(AWAY, [BOX], times=10)
    points = drive.points()
    front = points[(np.abs(points[:, 1]) < 0.15) & (points[:, 2] < 0.4)]
    assert before > 250 and len(points) == before and on_box(points).mean() > 0.99
    assert np.abs(front[:, 0] - 1.0).max() < 0.02


def test_one_picture_alone_is_not_believed():
    drive = Drive()
    drive.look(HERE_NOW, [BOX])
    assert len(drive.points()) == 0


def test_the_same_wall_in_many_pictures_is_one_wall():
    """The network is 10 % off in every picture, each time differently; ten pictures must not give ten walls."""
    drive, wall = Drive(), (1.4, 1.5, -2.0, 2.0, 0.0, 0.6)
    for k in range(12):
        pose = (0.05 * k, 0.01 * (k % 3), 0.02 * (k % 5 - 2))
        drive.look(pose, [wall], bend=lambda d, k=k: 1.0 / (1.0 / d + 0.07 * math.cos(2.3 * k)))
    points = drive.points()
    middle = points[(np.abs(points[:, 1]) < 0.3) & (points[:, 2] > 0.1) & (points[:, 2] < 0.4)]
    places = np.unique(np.round(middle[:, 1:] / 0.05).astype(int), axis=0)
    assert len(places) > 50 and len(middle) < 6 * len(places)           # 5 cm x 5 cm of one surface: about 4 points
    assert np.quantile(np.abs(middle[:, 0] - 1.4), 0.9) < 0.06


def test_a_surface_goes_on_over_the_edge_of_a_block():
    drive, box = Drive(), (1.2, 1.4, -0.3, 0.3, 0.0, 0.5)               # y = 0 is the edge between two blocks
    drive.look(HERE_NOW, [box], times=3)
    left, right = drive.mesh((1, -1))[0], drive.mesh((1, 0))[0]
    first, second = left[left[:, 1] > -0.013], right[right[:, 1] < 0.013]
    assert len(first) > 10 and len(second) > 10
    assert all(np.abs(second - p).sum(1).min() < 0.003 for p in first)


def test_a_thing_that_was_taken_away_disappears_when_the_camera_looks_again():
    drive, wall = Drive(), (1.7, 1.8, -2.0, 2.0, 0.0, 0.5)
    drive.look(HERE_NOW, [BOX, wall], times=4)
    before = on_box(drive.points()).sum()
    drive.look(HERE_NOW, [wall])
    assert on_box(drive.points()).sum() > 0.6 * before > 200            # one odd picture proves nothing
    drive.look(HERE_NOW, [wall], times=8)
    points = drive.points()
    assert on_box(points).sum() < 10 and on_box(points, wall, 0.1).sum() > 200


def test_a_thing_taken_away_close_to_a_wall_does_not_pull_the_wall_forward():
    """What was kept takes part in the fit of the next picture; it must not keep itself alive that way."""
    drive, box, wall = Drive(), (1.0, 1.05, -0.2, 0.2, 0.0, 0.5), (1.3, 1.4, -2.0, 2.0, 0.0, 0.5)
    drive.look(HERE_NOW, [box, wall], times=6)
    assert on_box(drive.points(), box).sum() > 200
    fitted = drive.look(HERE_NOW, [wall], times=10)
    points, truth = drive.points(), true_depth(HERE_NOW, [wall])
    there = fitted['standing'] & (truth < 1.4)
    assert on_box(points, box).sum() < 10
    assert np.median(np.abs(fitted['depth'][there] - truth[there])) < 0.05
    middle = points[(np.abs(points[:, 1]) < 0.15) & (points[:, 2] > 0.05)]
    assert len(middle) > 50 and np.abs(np.median(middle[:, 0]) - 1.3) < 0.05


def test_a_hidden_thing_is_not_taken_for_gone():
    drive, screen = Drive(), (0.5, 0.6, -0.6, 0.6, 0.0, 0.6)
    drive.look(HERE_NOW, [BOX], times=3)
    before = on_box(drive.points()).sum()
    drive.look(HERE_NOW, [BOX, screen], times=10)
    assert on_box(drive.points()).sum() > 0.97 * before > 200


def test_the_lidar_clears_a_thing_behind_the_robot():
    drive = Drive()
    drive.look(HERE_NOW, [BOX, *ROOM], lidar(HERE_NOW, [BOX, *ROOM]), times=3)
    before = on_box(drive.points()).sum()
    drive.look(AWAY, [BOX, *ROOM], lidar(AWAY, [BOX, *ROOM]), times=8)
    assert on_box(drive.points()).sum() > 0.95 * before > 200           # the LiDAR confirms it
    drive.look(AWAY, ROOM, lidar(AWAY, ROOM), times=8)
    assert on_box(drive.points()).sum() < 10


@pytest.mark.parametrize('thing', [(0.9, 1.3, -0.3, 0.3, 0.205, 0.26),
                                   (0.8, 1.1, -0.2, 0.2, 0.0, 0.10), (0.8, 1.1, -0.2, 0.2, 0.0, 0.15)],
                         ids=['shelf just above the beam', 'box 10 cm', 'box 15 cm'])
def test_the_lidar_judges_only_what_reaches_its_height(thing):
    """The beam runs 18 cm above the floor. A low box is what an operator must not lose from the screen."""
    drive = Drive()
    drive.look(HERE_NOW, [thing, *ROOM], lidar(HERE_NOW, [thing, *ROOM]), times=4)
    before = on_box(drive.points(), thing).sum()
    drive.look(AWAY, [thing, *ROOM], lidar(AWAY, [thing, *ROOM]), times=14)
    assert before > 40 and on_box(drive.points(), thing).sum() == before


def test_what_hangs_above_the_robot_does_not_hide_the_way():
    drive, table = Drive(), (0.9, 1.5, -0.4, 0.4, 0.40, 0.45)
    drive.look(HERE_NOW, [table, *ROOM], times=4)
    assert any((b['d'] < 0).any() for b in drive.relief._blocks.values()) and not on_box(drive.points(), table).any()


def test_missing_lidar_returns_prove_nothing():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], times=3)
    before = len(drive.points())
    drive.look(AWAY, [BOX], np.zeros((0, 2)), times=10)
    drive.look(AWAY, [BOX], np.array([[-3.0, 0.0]]), times=10)
    assert len(drive.points()) == before > 200


def test_a_table_leg_is_kept():
    drive, leg = Drive(), (0.8, 0.84, -0.02, 0.02, 0.0, 0.6)
    drive.look(HERE_NOW, [leg, *ROOM], times=4)
    points = drive.points()
    assert np.ptp(points[on_box(points, leg), 2]) > 0.25


def test_people_are_not_kept_and_what_they_hide_stays():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], people=[(0, 0, 480, 640)], times=4)
    assert len(drive.points()) == 0
    drive.look(HERE_NOW, [BOX], times=3)
    before = len(drive.points())
    somebody = (0.6, 0.7, -0.3, 0.3, 0.0, 0.9)
    drive.look(HERE_NOW, [BOX, somebody], people=[(0, 0, 480, 640)], times=10)
    assert len(drive.points()) == before > 200


def test_nothing_is_kept_while_the_robot_turns_fast():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], turning=1.2, times=4)
    assert drive.relief.listing() == []


def test_where_the_robot_stands_nothing_else_does():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], times=3)
    assert on_box(drive.points()).sum() > 200
    drive.look((1.02, 0.0, math.pi), ROOM)
    points = drive.points()
    assert not (np.hypot(points[:, 0] - 1.02, points[:, 1]) < 0.06)[points[:, 2] < 0.17].any()


def test_an_earlier_shape_corrects_the_scale_of_the_next_picture():
    """Depth networks bend far distances differently in every picture; the floor alone does not show it."""
    drive, pose = Drive(), (0.15, 0.0, 0.0)
    drive.look(HERE_NOW, [BOX], times=3)
    truth = true_depth(pose, [BOX])
    guess = np.where(truth < 0.95 * cast(LENS, FITTER.rays, []), truth * 1.10, truth)      # the box, not the floor
    alone, together = FITTER.fit(guess, None), FITTER.fit(guess, None, drive.relief.anchors(pose))
    assert alone is not None and together is not None
    np.testing.assert_allclose(together['alone'], alone['depth'])
    wrong = []
    for fitted in (alone, together):
        m = fitted['standing'] & (truth < 1.2)
        wrong.append(np.median(np.abs(fitted['depth'][m] / truth[m] - 1.0)))
    assert 0.03 < wrong[0] < 0.15 and wrong[1] < 0.6 * wrong[0]


def test_the_colours_are_those_of_the_picture():
    drive, orange_bgr = Drive(), np.full((640, 480, 3), (20, 120, 220), np.uint8)
    drive.look(HERE_NOW, [BOX], picture=orange_bgr, times=3)
    colour = drive.mesh((1, 0))[1]
    assert len(colour) > 100 and np.abs(colour[:, :3].astype(int) - (220, 120, 20)).max() <= 3


def test_a_darker_picture_does_not_leave_a_dark_patch():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], times=3)
    drive.look((0.05, 0.0, 0.0), [BOX], picture=(GREY * 0.75).astype(np.uint8), times=8)
    colour = drive.mesh((1, 0))[1][:, :3].astype(int)
    assert np.abs(colour - 120).max() < 18
    assert same_light(np.zeros((9, 3)), np.zeros((9, 3))).tolist() == [1.0, 1.0, 1.0]


def test_a_view_that_does_not_change_is_not_loaded_again_and_again():
    drive = Drive()
    drive.look(HERE_NOW, [BOX], times=12)
    before = {(i, j): rev for i, j, rev in drive.relief.listing()}
    drive.look(HERE_NOW, [BOX], times=20)
    assert all(rev <= before[(i, j)] + 1 for i, j, rev in drive.relief.listing())


def test_on_a_long_way_the_blocks_not_seen_for_longest_go_first(monkeypatch):
    monkeypatch.setattr(ReliefMap, 'MAX_BLOCKS', 6)
    drive = Drive()
    for k in range(5):
        x = 5.0 * k
        drive.look((x, 0.0, 0.0), [(x + 1.1, x + 1.4, -0.2, 0.2, 0.0, 0.5)], times=3)
    kept = drive.relief.listing()
    assert len(kept) <= 6 and {i for i, _, _ in kept} == {11, 16, 21}
    assert drive.relief.cells((1, 0)) is None


def test_the_size_of_a_block_fits_the_numbers_that_are_sent():
    assert relief_map.BLOCK_M * 1000 < 65536 and (relief_map.SIDE + 1) ** 2 * relief_map.LAYERS < 65536
