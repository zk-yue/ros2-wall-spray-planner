import csv
import json

import cv2
import numpy as np
import pytest
from PIL import Image

from wall_point_cloud.cli import PROJECTED, main
from wall_point_cloud.extraction import (
    boundary_indices,
    read_cloud,
    rotation_matrix,
    target_plane_select,
)
from wall_point_cloud.Target_wall_extraction import planePointSet


@pytest.mark.parametrize("target", [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, 0, 1]])
def test_rotation(target):
    matrix = rotation_matrix([3, 0, 0], target)
    np.testing.assert_allclose(matrix @ [1, 0, 0], target, atol=1e-12)
    assert np.linalg.det(matrix) == pytest.approx(1)


def test_wall_selection_and_projection():
    wall = planePointSet(planes_model_params=np.array([-2, 0, 0, 6]))
    side = planePointSet(planes_model_params=np.array([0, 1, 0, 0]))
    assert target_plane_select([1, 0, 0], [side, wall]) is wall
    wall.inlier_cloud.points.extend(np.array([[1, 2, 3], [5, 4, 3]], dtype=float))
    wall.pointProjectToPlane()
    np.testing.assert_allclose(np.asarray(wall.inlier_cloudToPlane.points), [[3, 2, 3], [3, 4, 3]])
    with pytest.raises(ValueError, match="no large plane"):
        target_plane_select([1, 0, 0], [])


def test_sparse_point_does_not_abort_edge_detection():
    pts = np.array([[0, 7, 7]] + [[0, i, j] for i in range(3) for j in range(3)])
    assert set(boundary_indices(pts, radius=1.5)) == set(range(1, 10)) - {5}


def test_missing_input(tmp_path, capsys):
    with pytest.raises(SystemExit) as error:
        main(["run", "--input", str(tmp_path / "missing.pcd")])
    assert error.value.code == 2
    assert "missing point cloud" in capsys.readouterr().err


def test_full_run_and_standalone_plan(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    main(["run", "--gif"])
    out = tmp_path / "outputs/run"
    stats = json.loads((out / "summary.json").read_text())
    assert stats["input_points"] == 677006
    assert stats["filtered_points"] == 619284
    assert stats["wall_points"] > 10000
    assert stats["plane_model"][0] > 0.95
    assert stats["edge_points"] > 100
    for name in [PROJECTED, "cloudPointEdge.pcd", "cloudPointEdge_zhitong.pcd"]:
        assert not read_cloud(out / name).is_empty()
    grid = cv2.imread(str(out / "grid.png"), cv2.IMREAD_GRAYSCALE)
    with (out / "path.csv").open() as stream:
        path = list(csv.DictReader(stream))
    assert 300 < len(path) == stats["targets"] == np.count_nonzero(grid == 255)
    assert len({(row["row"], row["col"]) for row in path}) == len(path)
    with Image.open(out / "coverage.gif") as animation:
        assert animation.n_frames > 10
        animation.seek(animation.n_frames - 1)
        animation.load()
    main(["plan", "--input", str(out / PROJECTED), "-o", "replay"])
    assert (tmp_path / "replay/path.csv").read_bytes() == (out / "path.csv").read_bytes()


def test_legacy_entry_points(tmp_path):
    import subprocess
    import sys

    from wall_point_cloud.cli import DATA

    for script in ("Target_wall_extraction.py", "traj_plan.py"):
        subprocess.run(
            [sys.executable, str(DATA / script), "--output", "."],
            cwd=tmp_path,
            check=True,
        )
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert summary["input_points"] == len(read_cloud(tmp_path / PROJECTED).points)
    assert (tmp_path / "coverage.png").is_file()


def test_headless_show_reports_error(monkeypatch, capsys):
    import sys

    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.delenv("DISPLAY", raising=False)
    with pytest.raises(SystemExit):
        main(["plan", "--show"])
    assert "omit --show" in capsys.readouterr().err
