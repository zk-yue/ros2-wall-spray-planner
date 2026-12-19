import hashlib

import numpy as np
import pytest

from wall_point_cloud.cli import DATA, PROJECTED
from wall_point_cloud.extraction import read_cloud
from wall_point_cloud.planning import Step, build_map, classify, coverage, project
from wall_point_cloud.render import pixel


def test_projection_orientation_and_invalid_depth():
    p = [[1, 0, 0], [2, 0.1, 0.2], [-1, 0, 0], [0, 1, 0], [1, 10, 0], [np.nan, 0, 0]]
    image = project(np.array(p))
    assert np.argwhere(image).tolist() == [[190, 295], [240, 320]]


def test_empty_projection():
    with pytest.raises(ValueError, match="field of view"):
        build_map(np.zeros((3, 3)))


def test_classification_thresholds_and_partial_tiles():
    tiles = np.array(
        [[0] * 4 + [255] * 5, [0] * 3 + [127] * 5 + [255], [127] * 7 + [255] * 2], np.uint8
    )
    mask = np.hstack(tiles.reshape(3, 3, 3))
    assert classify(np.pad(mask, ((0, 1), (0, 2))), 3).tolist() == [[0, 127, 255]]
    with pytest.raises(ValueError, match="cell size"):
        classify(mask, 0)


def test_no_targets_and_single_target():
    assert coverage(np.array([[0, 127]])) == []
    assert coverage(np.array([[0, 0, 255]])) == [Step((0, 2))]


def test_ties_and_boundaries():
    grid = np.array([[0, 255, 0], [255, 0, 255], [0, 0, 0]], np.uint8)
    assert coverage(grid) == [Step((0, 1)), Step((1, 0)), Step((1, 2), transfer=True)]
    grid = np.full((2, 3), 255)
    assert coverage(grid)[1].cell == (1, 0)
    assert coverage(grid, "horizontal")[1].cell == (0, 1)


@pytest.mark.parametrize("direction", ["vertical", "horizontal"])
def test_random_maps_visit_only_targets_once(direction):
    rng = np.random.default_rng(491)
    for _ in range(25):
        grid = rng.choice([0, 127, 255], size=(9, 14))
        path = coverage(grid, direction)
        assert sorted(s.cell for s in path) == list(map(tuple, np.argwhere(grid == 255)))
        for i, step in enumerate(path[1:], 1):
            delta = np.subtract(step.cell, path[i - 1].cell)
            assert step.transfer == (max(abs(delta)) > 1)


def test_original_sample_regression():
    # Reference: d29ce8d traj_plan.py, excluding four zero-length line draws.
    cloud = read_cloud(DATA / PROJECTED)
    wall = build_map(np.asarray(cloud.points))
    path = coverage(wall.grid)
    assert len(path) == 352
    assert [s.cell for s in path if s.transfer] == [(11, 32), (19, 31), (22, 22)]
    pixels = np.array([pixel(step, 15) for step in path], dtype="<i4")
    for array, digest in [
        (wall.mask, "ed388993f0fdffc7a4178f8b86acb353f69adfe3bb0905d072ed9cadfecdfa50"),
        (wall.grid, "6a3b464a8656026179e1cac25255405d16af2d2d652ace67a0a92885b64eee64"),
        (pixels, "9aa6daacf6229f07cb5a87c4b3155707d188598dbbba8f210f93221243c2b8d1"),
    ]:
        assert hashlib.sha256(array.tobytes()).hexdigest() == digest
