"""The 3D scene of the drive view server (#129) on made-up rooms. Needs a GPU, moderngl and torch: skipped elsewhere."""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
from drive_types import Lens  # noqa: E402

try:
    import torch
    from drive_scene import DriveScene, Ground, Lean, leaning
    USABLE = torch.cuda.is_available()
except ImportError:
    USABLE = False
# Not pytest.skip() for the whole file: with the pytest plugin of ROS 2 Humble that ends the collection of all files.
pytestmark = pytest.mark.skipif(not USABLE, reason='needs a GPU, moderngl and torch')

LENS = Lens(480, 640, 530.0, 530.0, 239.5, 319.5,
            ((0.0, 0.0, 1.0, 0.07), (-1.0, 0.0, 0.0, 0.0), (0.0, -1.0, 0.0, 0.11)))
GREY, RED, GREEN, BLUE = (120, 120, 120), (20, 20, 230), (20, 200, 20), (230, 40, 20)      # BGR
PERSON = (230, 20, 230)  # distinct from the blue shell trim when checking the entire image
WALL_X = 3.0


def room(pose, things=(), stretch=1.0):
    """The photo and depth of a floor, a wall at x = 3 m, and upright boards (x, y0, y1, height, colour)."""
    v, u = np.mgrid[0:LENS.height, 0:LENS.width].astype(float)
    ahead, left, up = np.ones_like(u), -(u - LENS.cx) / LENS.fx, -(v - LENS.cy) / LENS.fy
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = c * ahead - s * left, s * ahead + c * left
    ex, ey = pose[0] + 0.07 * c, pose[1] + 0.07 * s
    z = np.where(up < 0, 0.11 / np.maximum(-up, 1e-9), 1e9)
    picture = np.full((*z.shape, 3), GREY, np.uint8)
    for x, y0, y1, high, colour in [(WALL_X, -50, 50, 2.0, GREEN), *things]:
        d = (x - ex) / np.where(np.abs(dx) < 1e-9, 1e-9, dx)
        y, height = ey + d * dy, 0.11 + d * up
        hit = (d > 0.05) & (d < z) & (y > y0) & (y < y1) & (height < high) & (height >= 0)
        z = np.where(hit, d, z)
        picture[hit] = colour
    return picture, (np.minimum(z, 50.0) * stretch).astype(np.float32)


@pytest.fixture(scope='module')
def scene():
    return DriveScene(480, 280, smooth=2, photos=6)


@pytest.fixture(autouse=True)
def _empty(request):
    if 'scene' in request.fixturenames:
        request.getfixturevalue('scene').forget()


def drive(scene, poses, things=lambda k: ()):
    for k, pose in enumerate(poses):
        scene.add(k, *room(pose, things(k)), pose, LENS)
    return poses[-1]


def drawn(scene, robot, **viewer):
    return scene.draw(*scene.viewer(robot, **viewer), robot, [], [])


def colour_at(picture, vp, place):
    q = vp @ np.array([*place, 1.0])
    col, row = int((q[0] / q[3] / 2 + 0.5) * picture.shape[1]), int((0.5 - q[1] / q[3] / 2) * picture.shape[0])
    return picture[max(row - 1, 0):row + 2, max(col - 1, 0):col + 2].reshape(-1, 3).mean(0)


def like(colour, wanted):
    return np.abs(np.asarray(colour) - wanted).max() < 40


def test_the_floor_gives_the_metres_also_when_the_network_is_off_by_a_fifth():
    ground = Ground(LENS)
    _, depth = room((0, 0, 0), [(1.2, -0.3, 0.3, 0.4, RED)], stretch=0.8)
    z = ground.metres(torch.from_numpy(depth).cuda())
    floor, z = ground.split(z)
    assert float(z[300, 240]) == pytest.approx(1.2 - 0.07, rel=0.02)
    assert not bool(floor[300, 240])
    assert float(floor[560:, 60:420].float().mean()) > 0.98


def test_a_thing_two_centimetres_high_stands_up_and_a_painted_spot_does_not():
    ground = Ground(LENS)
    _, depth = room((0, 0, 0), [(0.9, -0.1, 0.1, 0.02, RED)])
    floor, _ = ground.split(ground.metres(torch.from_numpy(depth).cuda()))
    row = int(LENS.cy + LENS.fy * (0.11 - 0.012) / 0.83)
    assert not bool(floor[row, 240])
    assert bool(floor[row, 40])                              # the floor beside it


LIDAR = (0.025, -0.006)


def beams(x, y0=-9.0, y1=9.0, behind=None):
    """What a LiDAR sees ahead: a board from y0 to y1 at x, and the wall `behind` it; seen from the robot at (0, 0)."""
    points = []
    for a in np.radians(np.arange(-40, 41)):
        for far, low, high in [(x, y0, y1)] + ([] if behind is None else [(behind, -9.0, 9.0)]):
            y = LIDAR[1] + (far - LIDAR[0]) * math.tan(a)
            if low < y < high:
                points.append((far, y))
                break
    return np.array(points)


def told(degrees):
    """The camera of room() looks level. The program is told that it looks this much farther down."""
    return leaning(LENS, math.radians(degrees))._replace(lidar=LIDAR)


def wall_at(scene, y=0.0):
    points = scene.photos[-1].points.cpu().numpy()
    return float(np.median(points[(points[:, 2] > 0.1) & (points[:, 2] < 0.3) & (abs(points[:, 1] - y) < 0.15), 0]))


@pytest.mark.parametrize('far', (0.8, 1.2, 2.0, 2.6))
def test_a_wall_stands_where_it_is_and_its_foot_is_not_taken_for_floor(scene, far):
    """The lowest rows of a wall look like floor. They told how the network bends the floor: all walls were 3 % off."""
    scene.add(0, *room((0, 0, 0), [(far, -4.0, 4.0, 0.9, RED)]), (0, 0, 0), LENS)
    assert wall_at(scene) == pytest.approx(far, rel=0.006)


@pytest.mark.parametrize('wrong', (-1.0, -0.4, 0.8))
def test_the_lidar_shows_how_much_the_camera_has_given_way(scene, wrong):
    photo = room((0, 0, 0), [(2.2, -3.0, 3.0, 0.9, RED)])
    scene.add(0, *photo, (0, 0, 0), told(wrong))
    assert abs(wall_at(scene) / 2.2 - 1) > 0.09, 'this test would show nothing'
    for k in range(1, 9):
        scene.add(k, *photo, (0, 0, 0), told(wrong), beams(2.2))
    assert wall_at(scene) == pytest.approx(2.2, rel=0.015)
    assert math.degrees(scene.lean) == pytest.approx(-wrong, abs=0.1)


def test_a_photo_that_is_left_out_teaches_nothing(scene):
    photo, scan = room((0, 0, 0), [(2.2, -3.0, 3.0, 0.9, RED)]), beams(2.2)
    for k in range(3):
        assert scene.add(k, *photo, (0, 0, 0), told(0.4), scan)
    before = scene.lean, scene._lean.value, scene._lean._var, scene._ground, float(scene._ground.scale)
    bad = photo[1].copy()
    bad[:330] *= 0.6                                           # the wall at half its distance, the floor as it was
    assert not scene.add(3, photo[0], bad, (0, 0, 0), told(0.4), scan)
    assert (scene.lean, scene._lean.value, scene._lean._var, scene._ground, float(scene._ground.scale)) == before


def test_a_photo_in_which_a_thing_hides_the_floor_teaches_nothing(scene):
    """Its metres are those of an older photo. When the network says 20 % more now, that is not the camera's lean."""
    board = [(0.3, -1.0, 1.0, 0.09, GREY), (2.2, -3.0, 3.0, 0.9, RED)]
    for k in range(3):
        scene.add(k, *room((0, 0, 0), board, stretch=1.2), (0, 0, 0), told(0.0), beams(2.2))
        assert not scene._ground.sure and scene.lean == 0.0


def test_a_scan_that_is_far_off_does_not_make_the_lean_surer():
    lean, said = Lean(), np.stack([np.full(480, 2.2), np.linspace(-1.0, 1.0, 480)], 1)
    for _ in range(6):
        lean.learn(said, beams(2.2), told(0.0), lean.value, (0.0, 0.0, 0.0))
    sure = lean._var
    lean.learn(said, beams(1.9), told(0.0), lean.value, (0.0, 0.0, 0.0))
    assert abs(math.degrees(lean.value)) < 0.2 and lean._var >= sure


def test_a_black_chair_that_the_lidar_looks_through_does_not_bend_the_floor(scene):
    """It sees the wall behind the chair. Where both see the same, they agree."""
    chair = [(2.2, -0.9, 0.1, 0.9, RED)]
    for k in range(6):
        scene.add(k, *room((0, 0, 0), chair), (0, 0, 0), told(0.0), beams(WALL_X))
    assert abs(math.degrees(scene.lean)) < 0.15
    assert wall_at(scene, -0.4) == pytest.approx(2.2, rel=0.03)


def test_one_scan_that_says_something_else_does_not_carry_the_floor_away(scene):
    for k in range(8):
        scene.add(k, *room((0, 0, 0)), (0, 0, 0), told(0.0), beams(WALL_X))
    scene.add(8, *room((0, 0, 0)), (0, 0, 0), told(0.0), beams(2.2))            # somebody walks before the LiDAR
    assert abs(math.degrees(scene.lean)) < 0.25


def test_a_scan_with_hardly_a_point_in_view_changes_nothing(scene):
    for scan in (np.zeros((0, 2)), np.array([[1.0, 0.0]]), beams(WALL_X)[:7]):
        assert scene.add(0, *room((0, 0, 0)), (0, 0, 0), told(1.0), scan)
        assert scene.lean == 0.0


def board_at(scene, colour):
    """How far ahead (x) the newest photo has put the points of this colour."""
    photo = scene.photos[-1]
    points = photo.points[(photo.colour - torch.tensor(colour, device='cuda') / 255).abs().max(1).values < 0.02]
    return float(points[points[:, 2] > 0.05][:, 0].median())


@pytest.mark.parametrize('now, colour, fitted', (
    (1.7, RED, True),                   # the same board: the network says 7 % too much, and it is put right
    (2.1, RED, False),                  # it was carried away: it is shown where it is now, not where it was
    (1.7, BLUE, False)))                # another thing stands at its place: no kept photo knows it
def test_a_photo_is_fitted_to_the_last_ones_but_not_where_something_has_changed(scene, now, colour, fitted):
    for k, x in enumerate((0.0, 0.25)):
        scene.add(k, *room((x, 0.0, 0.0), [(1.7, -0.2, 0.2, 0.4, RED)]), (x, 0.0, 0.0), LENS)
    picture, depth = room((0.5, 0.0, 0.0), [(now, -0.2, 0.2, 0.4, colour)])
    depth[(picture == colour).all(-1)] *= 1.07
    assert scene.add(2, picture, depth, (0.5, 0.0, 0.0), LENS)
    true = now - 0.57                                          # from the camera
    assert (board_at(scene, colour) - 0.57) / true == pytest.approx(1.015 if fitted else 1.07, abs=0.015)
    foot, standing = scene.standing
    ahead = np.median(foot[(picture == colour).all(-1) & standing][:, 0])
    assert (ahead - 0.07) / true == pytest.approx(1.07, abs=0.015), 'the names get what was measured'


@pytest.mark.parametrize('when', ('at once', 'late'))
def test_nobody_is_moved_to_where_a_person_stood_before(scene, when):
    """Somebody walks towards the robot: in the next photo the same clothes are a little nearer."""
    for k, x in enumerate((0.0, 0.25, 0.5)):
        picture, depth = room((x, 0.0, 0.0), [(2.2, -0.2, 0.2, 0.4, RED)])
        scene.add(k, picture, depth, (x, 0.0, 0.0), LENS)
        if when == 'at once' or k == 2:
            scene.paint(k, np.zeros((640, 480, 4), np.uint8), (picture == RED).all(-1))
        if when == 'late' and k == 2:                          # the answer about the older photos comes only now
            for old in (0, 1):
                was, _ = room((0.25 * old, 0.0, 0.0), [(2.2, -0.2, 0.2, 0.4, RED)])
                scene.paint(old, np.zeros((640, 480, 4), np.uint8), (was == RED).all(-1))
    scene.add(3, *room((0.5, 0.0, 0.0), [(2.0, -0.2, 0.2, 0.4, RED)]), (0.5, 0.0, 0.0), LENS)
    assert board_at(scene, RED) == pytest.approx(2.0, abs=0.03)


def test_a_photo_that_ends_with_an_error_leaves_nothing_behind(scene, monkeypatch):
    for k in range(3):
        scene.add(k, *room((0, 0, 0)), (0, 0, 0), told(0.0), beams(WALL_X))
    before = scene.lean, scene._lean.value, scene._lean._var, scene._ground, float(scene._ground.scale)

    def broken(*_):
        raise RuntimeError('no memory left')
    monkeypatch.setattr(scene, '_joined', broken)
    with pytest.raises(RuntimeError):
        scene.add(3, *room((0, 0, 0), [(2.2, -3.0, 3.0, 0.9, RED)], stretch=1.2), (0, 0, 0), told(0.0), beams(WALL_X))
    assert (scene.lean, scene._lean.value, scene._lean._var, scene._ground, float(scene._ground.scale)) == before


def test_no_photo_is_fitted_to_one_in_which_nobody_has_looked_for_people_yet(scene):
    scene.add(0, *room((0, 0, 0), [(1.7, -0.2, 0.2, 0.4, RED)]), (0, 0, 0), LENS)
    scene.add(1, *room((0, 0, 0), [(1.5, -0.2, 0.2, 0.4, RED)]), (0, 0, 0), LENS)
    assert board_at(scene, RED) == pytest.approx(1.5, abs=0.02)


def test_a_new_start_does_not_keep_the_lean_of_the_last_one(scene):
    for k in range(6):
        scene.add(k, *room((0, 0, 0), [(2.2, -3.0, 3.0, 0.9, RED)]), (0, 0, 0), told(-1.0), beams(2.2))
    assert math.degrees(scene.lean) > 0.7
    scene.forget_photos()                                      # as the server does when a new run begins
    scene.add(9, *room((0, 0, 0)), (0, 0, 0), told(-1.0))
    assert scene.lean == 0.0


def test_a_thing_moves_out_with_the_floor_that_the_network_puts_too_near(scene):
    """At 2 to 3 m the network says up to a quarter too little, for the floor and for the things on it."""
    picture, depth = room((0, 0, 0), [(2.4, -0.3, 0.3, 0.5, RED)])
    scene.add(0, picture, 1 / (1 / depth + 0.086), (0, 0, 0), LENS)
    photo = scene.photos[-1]
    points = photo.points[torch.unique(photo.tri)].cpu().numpy()
    board = points[(abs(points[:, 2] - 0.2) < 0.188) & (abs(points[:, 1]) < 0.25) & (points[:, 0] < 2.7)]
    assert len(board) > 3000
    assert np.quantile(board[:, 0], (0.01, 0.99)) == pytest.approx((2.4, 2.4), abs=0.08), 'foot and body stay together'


def test_a_wall_right_ahead_that_hides_the_floor_is_shown_where_it_is():
    ground = Ground(LENS)
    _, depth = room((0, 0, 0), stretch=1.5)
    ground.metres(torch.from_numpy(depth).cuda())
    z = ground.metres(torch.full((640, 480), 0.15 * 1.5, device='cuda'))
    assert float(z.median()) == pytest.approx(0.15, rel=0.05)


def test_a_board_and_the_wall_stand_where_they_are(scene):
    robot = drive(scene, [(0.0, 0.0, 0.0)], lambda k: [(1.2, -0.5, -0.1, 0.35, RED)])
    picture, vp = drawn(scene, robot)
    assert like(colour_at(picture, vp, (1.2, -0.3, 0.2)), RED)
    assert like(colour_at(picture, vp, (WALL_X, 0.5, 0.4)), GREEN)
    assert like(colour_at(picture, vp, (1.6, 0.4, 0.0)), GREY)


def test_what_stood_beside_the_robot_stays_when_the_camera_no_longer_sees_it(scene):
    things = [(1.2, 0.35, 0.7, 0.30, RED)]
    robot = drive(scene, [(0.25 * k, 0.0, 0.0) for k in range(5)], lambda k: things)
    picture, vp = drawn(scene, robot)
    assert like(colour_at(picture, vp, (1.2, 0.5, 0.15)), RED)


@pytest.mark.parametrize('taken_away', (False, True))
def test_a_thing_that_was_taken_away_does_not_come_back_when_the_robot_turns(scene, taken_away):
    board = [(1.2, 0.2, 0.42, 0.30, RED)]
    for k in range(4):
        scene.add(k, *room((0.0, 0.0, 0.0), board if k == 0 or not taken_away else []), (0.0, 0.0, 0.0), LENS)
    robot = (0.0, 0.0, -0.6)
    scene.add(9, *room(robot, [] if taken_away else board), robot, LENS)
    picture, vp = drawn(scene, robot)
    assert like(colour_at(picture, vp, (1.2, 0.3, 0.15)), RED) != taken_away


def test_a_person_is_shown_only_where_the_newest_photo_saw_them(scene):
    """They walk from the left to the right: one person in the picture, not a row of them, and the wall is whole."""
    where = [0.6, 0.4, 0.15, -0.1, -0.35]              # always inside the photo: it sees 0.45 m to a side per metre
    for k, y in enumerate(where):
        pose = (0.25 * k, 0.0, 0.0)
        picture, depth = room(pose, [(2.2, y - 0.12, y + 0.12, 0.5, PERSON)])
        scene.add(k, picture, depth, pose, LENS)
        scene.paint(k, np.zeros((640, 480, 4), np.uint8), (picture == PERSON).all(-1))
    picture, vp = drawn(scene, (1.0, 0.0, 0.0))
    assert like(colour_at(picture, vp, (2.2, -0.35, 0.25)), PERSON)
    for y in where[:-2]:
        assert not like(colour_at(picture, vp, (2.2, y, 0.25)), PERSON), y
    person = np.abs(picture.astype(int) - PERSON).max(-1) < 60
    columns = np.flatnonzero(person.any(0))
    assert np.ptp(columns) < 90, 'one person, not several'
    assert like(colour_at(picture, vp, (WALL_X, 0.3, 0.3)), GREEN)


def test_a_person_whose_photo_is_already_old_is_taken_out_when_the_answer_comes(scene):
    first, second = (0.0, 0.0, 0.0), (0.0, 0.0, -0.5)          # the second photo does not see that place any more
    picture, depth = room(first, [(1.5, 0.05, 0.3, 0.5, PERSON)])
    scene.add('a', picture, depth, first, LENS)
    scene.add('b', *room(second), second, LENS)
    assert (np.abs(drawn(scene, first)[0].astype(int) - PERSON).max(-1) < 60).any()
    scene.paint('a', np.zeros((640, 480, 4), np.uint8), (picture == PERSON).all(-1))
    assert not (np.abs(drawn(scene, first)[0].astype(int) - PERSON).max(-1) < 60).any()


def test_the_rim_of_a_thing_leaves_no_shreds_between_it_and_the_wall(scene):
    """The network blurs the jump from the board to the wall over some points. None of them may hang in between."""
    picture, depth = room((0, 0, 0), [(1.2, -0.3, 0.3, 0.35, RED)])
    scene.add(0, picture, cv2.blur(depth, (5, 5)), (0, 0, 0), LENS)
    photo = scene.photos[-1]
    used = photo.points[torch.unique(photo.tri)].cpu().numpy()
    high = used[used[:, 2] > 0.05]
    between = (high[:, 0] > 1.30) & (high[:, 0] < 2.7)
    assert between.mean() < 0.002, f'{between.sum()} points of {len(high)}'
    board = high[high[:, 0] < 1.3]
    assert np.ptp(board[:, 1]) == pytest.approx(0.6, abs=0.03) and board[:, 2].max() == pytest.approx(0.35, abs=0.02)


def test_a_wall_seen_at_a_sharp_angle_stays_whole(scene):
    """Along a wall beside the robot the distance grows fast from point to point; that is no jump."""
    v, u = np.mgrid[0:640, 0:480].astype(float)
    left, down = -(u - LENS.cx) / LENS.fx, (v - LENS.cy) / LENS.fy
    floor, wall = 0.11 / np.maximum(down, 1e-9), 0.25 / np.maximum(-left, 1e-9)
    depth = np.minimum(np.minimum(floor, wall), 6.0).astype(np.float32)
    depth *= 1 + 0.004 * np.sin(u / 3) * np.sin(v / 3)        # networks wave a little
    picture = np.where((wall < floor)[..., None], GREEN, GREY).astype(np.uint8)
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    photo = scene.photos[-1]
    drawn_points = np.zeros(640 * 480, bool)
    drawn_points[photo.pixel[torch.unique(photo.tri)].cpu().numpy()] = True
    on_wall = (wall < floor * 0.95) & (wall < 5.0)
    assert drawn_points.reshape(640, 480)[on_wall].mean() > 0.99
    beside = photo.points[torch.unique(photo.tri)].cpu().numpy()
    beside = beside[(beside[:, 2] > 0.05) & (beside[:, 0] < 4.0)]
    assert abs(np.median(beside[:, 1]) + 0.25) < 0.01 and beside[:, 1].std() < 0.01, 'flat, not a staircase'


def drawers(waves, across, down_):
    """Photo, depth, and where the wall is: see-through drawers beside the robot, 0.35 m to the right."""
    v, u = np.mgrid[0:640, 0:480].astype(float)
    left, down = -(u - LENS.cx) / LENS.fx, (v - LENS.cy) / LENS.fy
    floor, wall = 0.11 / np.maximum(down, 1e-9), 0.35 / np.maximum(-left, 1e-9)
    on_wall = (wall < floor * 0.95) & (wall < 3.0)
    depth = np.minimum(np.minimum(floor, wall), 6.0)
    depth[on_wall] *= (1 + waves * np.sin(u / across) * np.sin(v / down_))[on_wall]  # it looks into some
    picture = np.where((wall < floor)[..., None], GREEN, GREY).astype(np.uint8)
    return picture, depth.astype(np.float32), on_wall


@pytest.mark.parametrize('waves', [(0.10, 10, 14), (0.12, 6, 6)])
def test_see_through_drawers_at_a_sharp_angle_are_a_flat_wall_without_holes(scene, waves):
    picture, depth, on_wall = drawers(*waves)
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    photo = scene.photos[-1]
    used = torch.unique(photo.tri)
    there = np.zeros(640 * 480, bool)
    there[photo.pixel[used].cpu().numpy()] = True
    assert there.reshape(640, 480)[on_wall].mean() > 0.995
    beside = photo.points[used].cpu().numpy()
    beside = beside[(beside[:, 2] > 0.10) & (beside[:, 0] < 2.5) & (beside[:, 1] < -0.2)]
    off = abs(beside[:, 1] + 0.35)
    assert np.median(off) < 0.003 and np.quantile(off, 0.9) < 0.006


def test_a_box_before_a_wavy_wall_is_not_painted_onto_it(scene):
    picture, depth, _ = drawers(0.04, 11, 15)
    v, u = np.mgrid[0:640, 0:480].astype(float)
    left, up = -1.4 * (u - LENS.cx) / LENS.fx, 0.11 - 1.4 * (v - LENS.cy) / LENS.fy
    box = (left > -0.33) & (left < -0.18) & (up > 0) & (up < 0.15)           # 1.4 m ahead, against the drawers
    depth[box], picture[box] = 1.4, RED
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    inner = cv2.erode(box.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    off = abs(scene._stand_up(1, picture, depth, (0, 0, 0), None)[0].seen.cpu().numpy() - 1.4)[inner & (left > -0.30)]
    assert np.quantile(off, 0.95) < 0.05


def test_a_photo_without_any_surface_leaves_the_scene_as_it_is(scene):
    noise = np.random.default_rng(1).uniform(0.05, 0.15, (640, 480)).astype(np.float32)       # a hand on the camera
    black = np.zeros((640, 480, 3), np.uint8)
    assert not scene.add(0, black, noise, (0, 0, 0), LENS) and not scene.photos
    drawn(scene, (0, 0, 0))
    drive(scene, [(0, 0, 0), (0.2, 0, 0)])
    before = scene.photos[-1].key, scene._seen.read()
    for k in range(3):
        assert not scene.add(10 + k, black, noise, (0.4 + 0.2 * k, 0, 0), LENS)
        drawn(scene, (0.4, 0, 0))
    assert (scene.photos[-1].key, scene._seen.read()) == before, 'and its age goes on'


def test_a_coat_that_hangs_above_the_floor_is_not_made_flat(scene):
    picture, depth, _ = drawers(0.10, 10, 14)
    ahead = room((0, 0, 0))                                   # below it one looks through to the wall 3 m ahead
    picture[300:], depth[300:] = ahead[0][300:], ahead[1][300:]
    standing = []
    for scene.FLATTEN in (False, True):
        scene.forget()
        scene.add(0, picture, depth, (0, 0, 0), LENS)
        standing.append(scene.photos[-1].seen.cpu().numpy())
    assert np.array_equal(*standing)


def test_what_stands_before_a_wavy_wall_is_not_pulled_into_it_and_the_names_get_what_was_measured(scene):
    picture, depth, _ = drawers(0.10, 10, 14)
    board = np.s_[60:360, 330:400]                            # 0.5 m ahead, in front of the drawers
    depth[board], picture[board] = 0.5, RED
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    photo = scene.photos[-1]
    points, pixel = photo.points.cpu().numpy(), photo.pixel.cpu().numpy()
    on_board = np.zeros((640, 480), bool)
    on_board[80:300, 340:390] = True
    assert abs(points[on_board.reshape(-1)[pixel], 0] - 0.57).max() < 0.02
    flat, scene.FLATTEN = scene.standing[0], False
    try:
        scene.forget()
        scene.add(0, picture, depth, (0, 0, 0), LENS)
    finally:
        scene.FLATTEN = True
    assert np.array_equal(flat, scene.standing[0]), 'only the drawing is smoothed, not the distances'


def test_a_ripple_in_the_depth_does_not_make_a_saw_of_a_surface(scene):
    """Two centimetres from point to point are invisible from the camera, but not for a viewer above it."""
    picture, depth = room((0, 0, 0), [(1.2, -0.3, 0.3, 0.35, RED)])
    board = (picture == RED).all(-1)
    depth[board] += 0.02 * np.where(np.indices(board.shape).sum(0) % 2, 1, -1)[board]
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    photo = scene.photos[-1]
    points = photo.points[torch.unique(photo.tri)].cpu().numpy()
    inner = points[(abs(points[:, 0] - 1.2) < 0.06) & (abs(points[:, 1]) < 0.25) & (abs(points[:, 2] - 0.18) < 0.1)]
    assert len(inner) > 5000
    assert inner[:, 0].std() < 0.004


def test_crumbs_are_not_drawn(scene):
    picture, depth = room((0, 0, 0))
    depth[200:208, 200:208] = 1.0                             # 64 points that hang in the air
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    points = scene.photos[-1].points[torch.unique(scene.photos[-1].tri)]
    assert not bool(((points[:, 0] < 1.5) & (points[:, 2] > 0.05)).any())


def test_a_piece_that_hangs_in_the_air_is_not_drawn(scene):
    """A detector that misses a person leaves a head without a body."""
    picture, depth = room((0, 0, 0))
    depth[200:226, 200:226] = 1.0
    scene.add(0, picture, depth, (0, 0, 0), LENS)
    points = scene.photos[-1].points[torch.unique(scene.photos[-1].tri)]
    assert not bool(((points[:, 0] < 1.5) & (points[:, 2] > 0.05)).any())


def test_another_camera_starts_an_empty_scene(scene):
    drive(scene, [(0.0, 0.0, 0.0), (0.3, 0.0, 0.0)])
    scene.add(5, *room((0.6, 0.0, 0.0)), (0.6, 0.0, 0.0), LENS._replace(cx=230.0))
    assert len(scene.photos) == 1


def test_old_photos_go_and_the_work_does_not_grow(scene):
    robot = drive(scene, [(0.23 * k, 0.0, 0.0) for k in range(10)])
    assert len(scene.photos) == 6
    fresh = len(scene.photos[-1].tri)
    assert len(scene.photos[1].tri) < 0.8 * fresh, 'what a newer photo saw is thrown away'
    scene.forget()
    assert scene.photos == []
    picture, _ = drawn(scene, robot)
    assert not (np.abs(picture.astype(int) - GREEN).max(-1) < 60).any()


def test_one_photo_with_wrong_distances_is_left_out_but_a_changed_room_is_not(scene):
    """The network now and then says half of every distance beyond the floor just ahead, for one photo."""
    things = [(1.6, -0.5, 0.5, 0.35, RED)]
    robot = drive(scene, [(0.1 * k, 0.0, 0.0) for k in range(3)], lambda k: things)
    picture, depth = room((0.3, 0.0, 0.0), things)
    wrong = np.where(depth > 1.0, depth * 0.55, depth).astype(np.float32)
    before = drawn(scene, robot)[0]
    assert not scene.add('odd', picture, wrong, (0.3, 0.0, 0.0), LENS)
    assert (drawn(scene, robot)[0] == before).all(), 'nothing of it is seen'
    assert scene.add('next', picture, depth, (0.3, 0.0, 0.0), LENS)
    nearer = room((0.3, 0.0, 0.0), [(1.0, -0.5, 0.5, 0.6, BLUE)])
    assert [scene.add(k, *nearer, (0.3, 0.0, 0.0), LENS) for k in range(3)][1:] == [True, True]
    shown, vp = drawn(scene, (0.3, 0.0, 0.0))
    assert like(colour_at(shown, vp, (1.0, 0.0, 0.3)), BLUE)


def test_standing_still_keeps_one_photo(scene):
    drive(scene, [(0.0, 0.0, 0.0)] * 5)
    assert len(scene.photos) <= 2


def test_the_viewer_can_go_around_the_robot(scene):
    robot = drive(scene, [(0.0, 0.0, 0.0)], lambda k: [(1.2, -0.5, -0.1, 0.35, RED)])
    picture, vp = drawn(scene, robot, turn=0.4, tilt=0.8, dist=2.5)
    assert like(colour_at(picture, vp, (1.2, -0.3, 0.25)), RED)


def test_a_low_thing_gets_a_yellow_frame_of_its_size_and_the_robot_hides_what_lies_behind_it(scene):
    drive(scene, [(0.0, 0.0, 0.0)])
    robot, yellow = (0.0, 0.0, 0.0), (41, 204, 255)
    eye, at = scene.viewer(robot)

    def frame(*box):
        plain, vp = scene.draw(eye, at, robot, [], [])
        framed, _ = scene.draw(eye, at, robot, [], [], [box])
        return framed, vp, np.abs(framed.astype(int) - plain).max(-1) > 30
    picture, vp, changed = frame(1.0, 0.3, 0.0, 0.1, 0.3, 0.05)
    for corner in ((1.0, 0.15, 0.0), (1.0, 0.45, 0.05), (1.1, 0.45, 0.05)):     # both ends of the near side, the back
        assert np.abs(colour_at(picture, vp, corner) - yellow).max() < 110, corner
    rows, cols = np.nonzero(changed)
    ends = [vp @ np.array([1.0, y, 0.0, 1.0]) for y in (0.15, 0.45)]
    wide = abs(ends[0][0] / ends[0][3] - ends[1][0] / ends[1][3]) / 2 * picture.shape[1]
    assert np.ptp(cols) == pytest.approx(wide, rel=0.12) and np.ptp(rows) < 40
    behind = frame(0.3, 0.0, 0.0, 0.05, 0.05, 0.03)[2]
    assert behind.sum() < 0.35 * frame(0.3, 0.4, 0.0, 0.05, 0.05, 0.03)[2].sum(), 'the robot stands before it'


def test_a_frame_behind_a_wall_is_only_hinted_at(scene):
    robot = drive(scene, [(0.0, 0.0, 0.0)], lambda k: [(1.6, 0.2, 1.4, 0.9, RED)])
    eye, at = scene.viewer(robot)
    plain = scene.draw(eye, at, robot, [], [])[0].astype(int)

    def shows(y):
        framed = scene.draw(eye, at, robot, [], [], [(2.4, y, 0.0, 0.1, 0.3, 0.10)])[0]
        return np.abs(framed - plain).max(-1)
    free, hidden = shows(-0.5), shows(0.45)
    assert free.max() > 100 and 8 < hidden.max() < 0.45 * free.max()


def test_a_photo_that_does_not_fit_the_camera_is_refused(scene):
    with pytest.raises(ValueError):
        scene.add(0, np.zeros((480, 640, 3), np.uint8), np.ones((480, 640), np.float32), (0, 0, 0), LENS)


def test_distance_check_compacts_visible_points_only_once(scene):
    drive(scene, [(0.0, 0.0, 0.0)] * 2)
    latest = scene.photos[-1]
    from types import SimpleNamespace
    same = SimpleNamespace(to_cam=latest.to_cam, seen=torch.full((640, 480), 2.93, device='cuda'))
    with torch.inference_mode(), torch.autograd.profiler.profile(use_cuda=False) as stats:
        assert not scene._is_odd(same)
    # A boolean gather has to wait for the device to return the number of entries.
    assert sum(e.count for e in stats.key_averages() if e.key == 'aten::nonzero') <= 1
    same.seen.fill_(0.1)
    assert scene._is_odd(same)


def test_distant_floor_ramp_has_no_missing_strip_but_a_wall_edge_stays_open(scene):
    # Depth changes quickly across the last few rows below the horizon with a low camera.
    # The mesh should follow the shallow ramp, never stretch sideways to a nearer wall.
    scene.add('start', *room((0, 0, 0)), (0, 0, 0), LENS)
    depth = torch.full((640, 480), 9., device='cuda')
    for j, d in enumerate([9., 7., 5.9, 5.4, 5.2, 4.9, 4.6, 4.4, 4.2, 4.1, 4.0]):
        depth[326+j] = d
    depth[337:] = 3.25
    depth[:, :80] = 3.1
    floor = torch.zeros_like(depth, dtype=torch.bool)
    with torch.inference_mode():
        joined = scene._joined(depth, floor)
        visible = scene._sound(depth, floor, joined).reshape(2, 639, 479)
    assert not visible[:, 326:335, 79].any()
    assert visible[:, 326:335, 90:400].all()


def test_floor_replay_uses_this_frames_scale_and_confidence_and_tracks_lens(scene):
    picture, depth = room((0, 0, 0))
    pose = (0, 0, 0)
    scene.add('start', picture, depth, pose, LENS)
    with torch.inference_mode(), torch.cuda.stream(scene._lane):
        for lens in (LENS, leaning(LENS, 0.015)):
            reference = Ground(lens)
            scene._ground = Ground(lens)
            clear = torch.from_numpy(depth).cuda()
            blind = torch.full_like(clear, 0.15)
            for guess in [clear] * 5 + [blind, clear * 1.2, blind, clear * 0.8]:
                usual, expected = reference.split(reference.metres(guess))
                actual, measured = scene._find_floor(guess, pose, None)
                assert torch.equal(actual, usual)
                assert torch.equal(measured, expected)
                assert scene._ground.sure == reference.sure
            assert scene._ground._floor_fit is not None


def test_new_lean_does_not_synchronize_all_networks_or_release_their_caches(scene, monkeypatch):
    photo, depth = room((0, 0, 0))
    scene.add('first', photo, depth, (0., 0., 0.), LENS)
    calls = []
    with torch.inference_mode(), torch.cuda.stream(scene._lane):
        guess = torch.from_numpy(depth).cuda()
        for name in ('synchronize', 'empty_cache'):
            monkeypatch.setattr(torch.cuda, name, lambda *args, method=name: calls.append(method))
        for angle in (.01, .02):
            scene._ground = Ground(leaning(LENS, angle))
            for _ in range(6):
                scene._find_floor(guess, (0., 0., 0.), None)
    assert not calls


def test_surround_view_keeps_all_sides_and_reset_drops_the_scan(scene):
    pose = (0., 0., 0.)
    scene.add(0, *room(pose), pose, LENS)
    eye, target = scene.viewer(pose, 0, 1.5, 7.8)
    empty, vp = scene.draw(eye, target, pose, [], [])
    points = np.array([[0., 2.], [0., -2.], [1., 0.], [-3.45, 0.]])
    import time
    scene.sweep.observe(points, pose, LENS.lidar, 1., time.monotonic())
    scene.prepare_sweep(time.monotonic())
    marked, _ = scene.draw(eye, target, pose, [], [])
    for x, y in points:
        v = vp @ [x, y, .182, 1.]
        col, row = np.rint((v[:2] / v[3] * [.5, -.5] + .5) * [480, 280]).astype(int)
        assert 4 < col < 476 and 4 < row < 276
        sl = np.s_[row-4:row+5, col-4:col+5]
        assert np.max(np.abs(marked[sl].astype(float) - empty[sl])) > 25
    scene.add(1, *room(pose), pose, LENS, scan=None)
    assert scene.drawn[-1].key == 1 and len(scene.sweep.xy) == 4
    scene.clear()
    assert len(scene.sweep.xy) == 0


def test_front_axle_with_trailing_caster_camera_and_lidar():
    from drive_scene import robot_body
    pts = robot_body()[:, :3]
    tread = pts[np.abs(pts[:, 1]) >= .071]
    assert tread[:, 0].min() == pytest.approx(-.033, abs=.002)
    assert tread[:, 0].max() == pytest.approx(.033, abs=.002)
    assert pts[pts[:, 2] < .002, 0].min() < -.078
    assert pts[pts[:, 2] > .17, 0].mean() == pytest.approx(-.032, abs=.005)
    assert np.min(np.linalg.norm(pts - [.029, .009, .117], axis=1)) < .004


def test_pi_is_behind_camera_on_the_deck_below_lidar():
    from drive_scene import robot_body
    mesh = robot_body()
    # PCB outline, rear sockets, and their clearance under the lidar deck.
    pcb = mesh[np.all(np.isclose(mesh[:, 6:9], [.045, .51, .31]), axis=1), :3]
    assert len(pcb) and pcb[:, 0].max() < .014
    np.testing.assert_allclose(np.ptp(pcb, axis=0), [.085, .056, .0016], atol=1e-6)
    assert .102 < pcb[:, 2].min() < .117
    ports = mesh[(mesh[:, 0] < -.087) & (mesh[:, 2] > .11) & (mesh[:, 2] < .134)]
    assert np.ptp(ports[:, 1]) > .045


def test_driving_view_keeps_front_wheels_and_caster_above_web_controls():
    from drive_scene import look, robot_body
    body = robot_body()
    points = np.c_[body[:, :3], np.ones(len(body))]
    for turn in (0, 1.1, math.pi, -1.1):
        for dist in (.7, 1.5):
            eye, target = DriveScene.viewer(None, (0., 0., 0.), turn, .36, dist)
            vp, _, _ = look(eye, target, .95, 1536 / 896)
            p = points @ vp.T
            # 16:9 and wider pages crop vertically, and the controls occupy the lower centre.
            y = .5 - .5 * p[:, 1] / p[:, 3]
            assert y.min() > .10 and y.max() < .84, (turn, dist, y.min(), y.max())


def test_shell_surrounds_electronics_with_continuous_blue_seam():
    from drive_scene import robot_body
    mesh = robot_body()
    xyz, normals, rgb = mesh[:, :3], mesh[:, 3:6], mesh[:, 6:]
    assert np.isfinite(mesh).all()
    white = xyz[(rgb.min(axis=1) > .70) & (xyz[:, 2] > .07)]
    assert len(white) and white[:, 0].min() < -.09 and white[:, 0].max() < .023
    assert np.min(white[:, 1]) < -.067 and np.max(white[:, 1]) > .067
    seam = (rgb[:, 2] > .79) & (rgb[:, 0] < .1) & (xyz[:, 2] > .08) & (xyz[:, 2] < .1)
    assert np.ptp(xyz[seam, 0]) > .11 and np.ptp(xyz[seam, 1]) > .13
    np.testing.assert_allclose(np.linalg.norm(normals[seam], axis=1), 1, atol=1e-6)
    # The bumper spans the front. The lens remains clear of the fascia.
    assert len(white[white[:, 2] > .135])
    assert np.ptp(xyz[(xyz[:, 0] > .034) & (rgb.min(axis=1) > .70), 1]) > .1
