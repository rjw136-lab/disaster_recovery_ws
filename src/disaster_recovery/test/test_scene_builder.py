"""The floor photo, the pins and the shapes must show real things in their real place, or nothing (#127)."""
import math
import os

import cv2
import numpy as np
import pytest

from disaster_recovery.camera_mount import load_camera_mount
from disaster_recovery.onboard_yolo_geometry import rotate_frame
from disaster_recovery.scene_builder import (
    LIDAR_HEIGHT_M, TILE_M, TILE_PX, FloorPhoto, PhotoPins, ShapeFitter, _sample, webp)

HERE = os.path.dirname(os.path.abspath(__file__))
MOUNT = load_camera_mount(os.path.join(HERE, '..', 'config', 'onboard_yolo_params.yaml'))
K = MOUNT.intrinsics
FAR = np.array([[3.4 * math.cos(a), 3.4 * math.sin(a)] for a in np.radians(np.arange(360))])


def rays():
    u, v = np.meshgrid(np.arange(K.width, dtype=float), np.arange(K.height, dtype=float))  # pixel 0: middle at 0
    return np.stack([(u - K.cx) / K.fx, (v - K.cy) / K.fy, np.ones_like(u)], -1) @ MOUNT.t_foot_cam[:3, :3].T


RAYS, LENS = rays(), MOUNT.t_foot_cam[:3, 3]


def checker(x, y):
    """A floor of 20 cm squares with a colour of its own for each: B from x, G from y."""
    i, j = np.floor(x / 0.2), np.floor(y / 0.2)
    return np.stack([(i * 37) % 200 + 30, (j * 53) % 200 + 30, ((i + j) % 2) * 120 + 60], -1)


def picture(pose, wall_x=None):
    """What the camera sees on that floor from this pose; a red wall stands wall_x in front of the robot."""
    with np.errstate(divide='ignore'):
        t = np.where(RAYS[..., 2] < -1e-3, LENS[2] / -RAYS[..., 2], np.inf)
    depth = t.copy()
    img = np.full((K.height, K.width, 3), 90.0)
    hit = np.isfinite(t)
    bx, by = LENS[0] + np.where(hit, t, 0) * RAYS[..., 0], LENS[1] + np.where(hit, t, 0) * RAYS[..., 1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    img[hit] = checker(pose[0] + c * bx - s * by, pose[1] + s * bx + c * by)[hit]
    if wall_x is not None:
        tw = (wall_x - LENS[0]) / RAYS[..., 0]
        img[tw < t] = (0, 0, 255)
        depth = np.minimum(t, tw)
    return img.astype(np.uint8), depth


def floor_cells(floor):
    for (i, j), tile in floor.tiles.items():
        r, c = np.nonzero(np.isfinite(tile['near']))
        yield (i * TILE_M + (c + 0.5) * TILE_M / TILE_PX, j * TILE_M + (r + 0.5) * TILE_M / TILE_PX, tile['bgr'][r, c])


@pytest.mark.parametrize('pose', [(0.0, 0.0, 0.0), (3.7, -0.2, 1.1), (-4.3, 7.9, -2.6)])
def test_the_floor_lies_where_it_really_is(pose):
    floor = FloorPhoto(MOUNT)
    assert floor.add(picture(pose)[0], pose, FAR) > 2000
    x, y, bgr = (np.concatenate(v) for v in zip(*floor_cells(floor)))
    inside = (np.abs((x / 0.2) % 1 - 0.5) < 0.42) & (np.abs((y / 0.2) % 1 - 0.5) < 0.42)         # 1.6 cm from an edge
    wrong = np.abs(bgr[inside].astype(float) - checker(x[inside], y[inside])).max(axis=1) > 25
    assert inside.sum() > 1000 and wrong.mean() < 0.01


def test_the_middle_of_a_pixel_is_a_whole_number_as_for_the_robot():
    """rotate_pixel turns the raw middle (320, 240) into (240, 319): there the turned picture has the same point."""
    raw = np.zeros((480, 640, 3), np.uint8)
    raw[240, 320] = 200
    assert (K.cx, K.cy) == (240.0, 319.0)
    assert _sample(rotate_frame(raw, 270), np.array([[K.cx, K.cy]]))[0].tolist() == [200, 200, 200]


def test_a_wall_is_not_painted_on_the_floor():
    pose, wall = (0.0, 0.0, 0.0), 0.7
    lidar = np.array([[wall, wall * math.tan(a)] for a in np.radians(np.arange(-60, 61))])
    floor = FloorPhoto(MOUNT)
    floor.add(picture(pose, wall)[0], pose, lidar)
    for x, y, bgr in floor_cells(floor):
        assert x.max() < wall
        assert not (bgr[:, 2] > 230).any()
    blind = FloorPhoto(MOUNT)
    assert blind.add(picture(pose, wall)[0], pose, None) == 0 and not blind.tiles


def test_a_detected_thing_is_left_out_of_the_floor():
    img = picture((0.0, 0.0, 0.0))[0]
    img[420:640, 200:280] = (255, 0, 255)
    floor = FloorPhoto(MOUNT)
    floor.add(img, (0.0, 0.0, 0.0), FAR, boxes=[(200, 420, 280, 640)])
    for _, _, bgr in floor_cells(floor):
        assert not ((bgr[:, 0] > 240) & (bgr[:, 2] > 240)).any()


def test_a_nearer_look_replaces_a_farther_one_and_not_the_other_way():
    floor, near_pose, far_pose = FloorPhoto(MOUNT), (0.6, 0.0, 0.0), (0.0, 0.0, 0.0)
    blue, green = np.full((640, 480, 3), (255, 0, 0), np.uint8), np.full((640, 480, 3), (0, 255, 0), np.uint8)
    floor.add(blue, far_pose, FAR)
    floor.add(green, near_pose, FAR)
    floor.add(blue, far_pose, FAR)
    r, c = int(0.005 // 0.01), int(1.0 // 0.01)
    assert tuple(floor.tiles[(0, 0)]['bgr'][r, c]) == (0, 255, 0)


def test_a_tile_picture_is_transparent_where_nothing_was_seen():
    floor = FloorPhoto(MOUNT)
    floor.add(picture((2.0, 2.0, 0.0))[0], (2.0, 2.0, 0.0), FAR)
    pixels = floor.tile_pixels((0, 0))
    assert pixels is not None
    img = np.asarray(cv2.imdecode(np.frombuffer(webp(pixels), np.uint8), cv2.IMREAD_UNCHANGED))
    assert img.shape == (400, 400, 4)
    assert img[400 - 201, 260, 3] == 255 and img[10, 10, 3] == 0           # row 0 is the largest y
    assert floor.tile_pixels((9, 9)) is None


def test_one_pin_for_each_new_view():
    pins = PhotoPins()
    assert pins.add_if_new(b'a', (0.0, 0.0, 0.0), None, 1.0, False)
    assert not pins.add_if_new(b'b', (0.3, 0.0, 0.2), None, 2.0, False)
    assert pins.add_if_new(b'c', (0.3, 0.0, 1.5), None, 3.0, False)         # another direction
    assert pins.add_if_new(b'd', (0.3, 0.0, 0.2), None, 4.0, True)          # a person is always worth a picture
    assert not pins.add_if_new(b'e', (0.4, 0.0, 0.2), None, 5.0, True)
    assert pins.add_if_new(b'f', (1.5, 0.0, 0.0), (1.0, 2.0, math.pi / 2), 6.0, False)
    last = pins.listing(10.0)[-1]
    assert (last['x'], last['y'], last['age_s']) == (1.0, 3.5, 4) and pins.jpeg(last['id']) == b'f'
    pins.place_again((0.0, 0.0, 0.0))
    assert pins.listing(10.0)[-1]['x'] == 1.5
    for k in range(400):
        pins.add_if_new(b'x', (float(k + 5), 0.0, 0.0), None, 7.0, False)
    assert len(pins.pins) == PhotoPins.MAX_PINS and any(p['person'] for p in pins.pins)


@pytest.mark.parametrize('scale,shift,use_lidar', [(1.0, 0.0, True), (1.6, 0.25, True), (0.6, -0.05, False)])
def test_a_wrongly_scaled_guess_is_corrected_with_the_floor_and_the_lidar(scale, shift, use_lidar):
    wall, shape = 1.1, (160, 120)
    true = picture((0.0, 0.0, 0.0), wall)[1][2::4, 2::4]
    rng = np.random.default_rng(3)
    guess = 1.0 / ((1.0 / true) * scale + shift) * rng.normal(1.0, 0.01, true.shape)
    lidar = np.array([[wall, wall * math.tan(a)] for a in np.radians(np.arange(-40, 41))]) if use_lidar else None
    got = ShapeFitter(MOUNT, shape).fit(guess, lidar)
    assert got is not None
    standing = got['standing']
    assert standing.sum() > 1000
    assert np.abs(got['depth'][standing] / true[standing] - 1).max() < 0.10
    points = ShapeFitter(MOUNT, shape).rays * got['depth'][..., None] + LENS
    assert np.median(np.abs(points[standing][:, 0] - wall)) < 0.03


def test_a_guess_that_fits_nothing_is_refused():
    fitter = ShapeFitter(MOUNT, (160, 120))
    for seed in range(20):                                       # one in three was taken for a wall at 0.17 m
        assert fitter.fit(np.random.default_rng(seed).uniform(0.3, 6.0, (160, 120)), None) is None, seed
    assert fitter.fit(np.full((160, 120), np.nan), None) is None


def test_lidar_returns_meet_the_wall_in_the_picture():
    fitter, wall = ShapeFitter(MOUNT, (160, 120)), 1.5
    r, c, depth = fitter.lidar_pixels(np.array([[wall, 0.0], [wall, 0.2], [-1.0, 0.0]]))
    assert len(r) == 2
    height = (fitter.rays[r, c] * depth[:, None] + LENS)[:, 2]
    assert height == pytest.approx([LIDAR_HEIGHT_M] * 2, abs=0.02)
