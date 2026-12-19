"""Compatibility entry point for the original interactive extraction script."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from wall_point_cloud.extraction import Plane as planePointSet
from wall_point_cloud.extraction import (
    create_arrow_normal_plane,
    plane_segment,
    rotation_matrix,
    target_plane_select,
    unit,
)

__all__ = [
    "planePointSet",
    "create_arrow_normal_plane",
    "plane_segment",
    "calRotationMatrix",
    "target_plane_select",
    "calCosine",
    "calTheta_rad",
    "bubble_sort",
    "pointCloudFrameTrans",
]


def calRotationMatrix(initial_direction, target_direction):
    return rotation_matrix(initial_direction, target_direction)


def calCosine(vec1, vec2):
    return unit(vec1) @ unit(vec2)


def calTheta_rad(vec1, vec2):
    return np.arccos(np.clip(calCosine(vec1, vec2), -1, 1))


def bubble_sort(lst):
    lst.sort(key=lambda plane: plane.pointNum, reverse=True)
    return lst


def pointCloudFrameTrans(pointCloud_input, initial_position, initial_direction, target_direction):
    return pointCloud_input.rotate(
        calRotationMatrix(initial_direction, target_direction), center=initial_position
    )


if __name__ == "__main__":
    from wall_point_cloud.cli import legacy

    legacy("extract")
