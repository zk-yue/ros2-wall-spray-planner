"""Projection, classification and coverage in image coordinates (row, column)."""

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial import ConvexHull, QhullError

BLOCKED, TRANSIT, TARGET = 0, 127, 255
Cell = tuple[int, int]


@dataclass(frozen=True)
class Step:
    cell: Cell
    # Transfer to this cell starts a new stroke. The destination still needs paint.
    transfer: bool = False


@dataclass(frozen=True)
class WallMap:
    projection: np.ndarray
    dilated: np.ndarray
    mask: np.ndarray
    hull: np.ndarray
    grid: np.ndarray
    cell_size: int


def project(points: np.ndarray, width=640, height=480, fx=500.0, fy=500.0) -> np.ndarray:
    """The sensor looks along +X. Preserve the original truncation before flipping axes."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("expected an N x 3 array of XYZ points")
    depth, left, up = points[(points[:, 0] > 0) & np.isfinite(points).all(axis=1)].T
    u = width - np.trunc(fx * left / depth + width / 2)
    v = height - np.trunc(fy * up / depth + height / 2)
    valid = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    image = np.zeros((height, width), dtype=np.uint8)
    image[v[valid].astype(int), u[valid].astype(int)] = TARGET
    return image


def classify(mask: np.ndarray, cell_size: int) -> np.ndarray:
    """Classify complete tiles only. Blocked area takes precedence over paint."""
    if not 1 <= cell_size <= min(mask.shape):
        raise ValueError(f"cell size must be between 1 and {min(mask.shape)}")
    h, w = mask.shape
    rows, cols = h // cell_size, w // cell_size
    tiles = mask[: rows * cell_size, : cols * cell_size].reshape(rows, cell_size, cols, cell_size)
    area = cell_size**2
    blocked = np.count_nonzero(tiles == BLOCKED, axis=(1, 3)) > area / 3
    paint = np.count_nonzero(tiles == TARGET, axis=(1, 3)) > area / 9
    return np.select([blocked, paint], [BLOCKED, TARGET], default=TRANSIT).astype(np.uint8)


def build_map(points: np.ndarray, cell_size: int = 15) -> WallMap:
    image = project(points)
    kernel = np.ones((3, 3), dtype=np.uint8)
    dilated = cv2.dilate(image, kernel, iterations=2)
    eroded = cv2.erode(dilated, kernel)
    pixels = np.argwhere(eroded == TARGET)
    if len(pixels) < 3:
        raise ValueError("no usable wall in the field of view (depth must be positive X)")
    try:
        vertices = ConvexHull(pixels).vertices
    except QhullError as exc:
        raise ValueError("wall projection is degenerate") from exc
    hull = np.ascontiguousarray(pixels[vertices, ::-1], dtype=np.int32)
    mask = np.zeros_like(image)
    cv2.fillConvexPoly(mask, hull, TRANSIT)
    mask[eroded == TARGET] = TARGET
    return WallMap(image, dilated, mask, hull, classify(mask, cell_size), cell_size)


def coverage(grid: np.ndarray, direction: str = "vertical") -> list[Step]:
    """Visit each target once. Break ties in row-major order, including transfers."""
    down, up, right, left = (1, 0), (-1, 0), (0, 1), (0, -1)
    priorities = {"vertical": [down, up, right, left], "horizontal": [right, left, down, up]}
    if direction not in priorities:
        raise ValueError("direction must be vertical or horizontal")
    # Equivalent to the original energy corrections 90, 70, 50, 30, then 0.
    offsets = priorities[direction] + [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    pending = {(int(r), int(c)) for r, c in np.argwhere(grid == TARGET)}
    if not pending:
        return []
    cell = min(pending)
    steps = [Step(cell)]
    pending.remove(cell)
    while pending:
        r, c = cell
        for dr, dc in offsets:
            candidate = (r + dr, c + dc)
            if candidate in pending:
                cell = candidate
                steps.append(Step(cell))
                break
        else:

            def distance(p: Cell, r=r, c=c):
                return (p[0] - r) ** 2 + (p[1] - c) ** 2, p

            cell = min(pending, key=distance)
            steps.append(Step(cell, transfer=True))
        pending.remove(cell)
    return steps
