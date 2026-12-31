"""The smooth map must show what was measured: no wall lost, none invented (#127)."""
import cv2
import numpy as np
import pytest

from disaster_recovery.map_picture import map_picture, wall_outlines

RES, ORIGIN = 0.05, (-1.3, 0.4)


def rooms(seed):
    rng = np.random.default_rng(seed)
    grid = np.where(rng.random((60, 80)) < 0.15, -1, rng.integers(0, 50, (60, 80))).astype(np.int16)
    grid[10, 5:70] = rng.integers(50, 101, 65)                      # a wall one cell thick
    for k in range(25):
        grid[20 + k, 30 + k] = 70                                   # a slanted wall that only touches at the corners
    for _ in range(12):                                             # chair legs: single cells
        grid[rng.integers(0, 60), rng.integers(0, 80)] = rng.integers(50, 101)
    return grid


def filled(walls, shape):
    """The outlines filled again at 5 points per cell, holes included."""
    img = np.zeros((shape[0] * 5, shape[1] * 5), np.uint8)
    polygons = [np.round((np.array(w).reshape(-1, 3)[:, :2] - ORIGIN) / RES * 5 * 16 - 8).astype(np.int32)
                for w in walls]
    cv2.fillPoly(img, polygons, 1, shift=4)
    return img[2::5, 2::5].astype(bool)


@pytest.mark.parametrize('seed', range(6))
def test_no_wall_is_lost_or_invented(seed):
    grid = rooms(seed)
    drawn, occupied = filled(wall_outlines(grid, RES, ORIGIN), grid.shape), grid >= 50
    assert drawn[occupied].all()
    beside = cv2.dilate(occupied.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    assert not drawn[~beside].any()


@pytest.mark.parametrize('seed', range(3))
def test_the_picture_keeps_unknown_free_and_occupied_apart(seed):
    grid = rooms(seed)
    pic = np.flipud(map_picture(grid))[2::4, 2::4].astype(int)
    occupied, free, unknown = grid >= 50, (grid >= 0) & (grid < 50), grid < 0
    lone = cv2.filter2D((~free).astype(np.uint8), -1, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT)
    assert pic[occupied][:, 0].min() > 90 and (pic[occupied][:, 3] == 255).all()
    assert pic[free & (lone == 0)][:, 0].max() < 80
    island = cv2.filter2D(unknown.astype(np.uint8), -1, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT) == 9
    assert not island.any() or pic[island][:, 3].max() < 30


def test_a_sure_wall_is_brighter_than_an_unsure_one():
    grid = np.zeros((20, 40), np.int16)
    grid[10, 2:15], grid[10, 25:38] = 52, 95
    pic = np.flipud(map_picture(grid))
    assert pic[42, 8 * 4, 0] + 80 < pic[42, 31 * 4, 0]
    sure = {round(w[0], 0): np.array(w).reshape(-1, 3)[:, 2] for w in wall_outlines(grid, RES, (0.0, 0.0))}
    assert len(sure) == 2
    assert min(v.max() for v in sure.values()) < 0.1 and max(v.min() for v in sure.values()) > 0.95


def test_a_map_without_walls_and_a_large_map():
    assert wall_outlines(np.zeros((10, 10), np.int16), RES, ORIGIN) == []
    assert map_picture(np.full((2000, 1500), -1, np.int16)).shape == (4000, 3000, 4)
