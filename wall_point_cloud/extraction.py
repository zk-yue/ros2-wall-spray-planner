"""Open3D wall extraction. Distances and radii are in metres."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

Cloud = o3d.geometry.PointCloud
FORWARD = np.array([1.0, 0.0, 0.0])


def read_cloud(path: Path) -> Cloud:
    if not path.is_file():
        raise FileNotFoundError(f"missing point cloud: {path}")
    cloud = o3d.io.read_point_cloud(str(path), remove_nan_points=True, remove_infinite_points=True)
    if cloud.is_empty():
        raise ValueError(f"empty or unsupported point cloud: {path}")
    return cloud


def write_cloud(path: Path, cloud: Cloud):
    if not o3d.io.write_point_cloud(str(path), cloud):
        raise OSError(f"cannot write point cloud: {path}")


def unit(vector):
    v = np.asarray(vector, dtype=float)
    length = np.linalg.norm(v, axis=-1, keepdims=True)
    if not np.isfinite(length).all() or np.any(length == 0):
        raise ValueError("expected a finite, nonzero direction")
    return v / length


def rotation_matrix(source, target):
    a, b = unit(source), unit(target)
    axis = np.cross(a, b)
    sine = np.linalg.norm(axis)
    if sine < 1e-12:
        if a @ b > 0:
            return np.eye(3)
        axis = np.cross(a, np.eye(3)[np.argmin(abs(a))])
    return Rotation.from_rotvec(unit(axis) * np.arctan2(sine, a @ b)).as_matrix()


def boundary_indices(points: np.ndarray, radius=0.1, gap=np.pi / 3):
    """Find angular gaps in the YZ plane of an X-aligned wall, including wraparound."""
    yz = points[:, 1:]
    tree = cKDTree(yz)
    result = []
    # Query lazily so memory stays bounded on dense scans.
    for i, point in enumerate(yz):
        ids = tree.query_ball_point(point, radius)
        vectors = yz[ids] - point
        vectors = vectors[np.any(vectors != 0, axis=1)]
        if len(vectors) < 2:
            continue
        angles = np.sort(np.arctan2(vectors[:, 1], vectors[:, 0]))
        if np.diff(angles, append=angles[0] + 2 * np.pi).max() > gap:
            result.append(i)
    return result


@dataclass
class Plane:
    inlier_cloud: Cloud = field(default_factory=Cloud)
    planes_model_params: np.ndarray = field(default_factory=lambda: np.zeros(4))
    inlier_cloudToPlane: Cloud = field(default_factory=Cloud)
    cloudPointEdge: Cloud = field(default_factory=Cloud)
    pointNum: int = 0
    cosWithTargetVec: float = 0.0

    def pointCnt(self):
        self.pointNum = len(self.inlier_cloud.points)
        return self.pointNum

    def pointProjectToPlane(self):
        xyz = np.asarray(self.inlier_cloud.points)
        normal = unit(self.planes_model_params[:3])
        offset = self.planes_model_params[3] / np.linalg.norm(self.planes_model_params[:3])
        scale = xyz @ normal + offset
        self.inlier_cloudToPlane.points = o3d.utility.Vector3dVector(xyz - scale[:, None] * normal)

    def getEdgeCloudPoint(self, radius=0.1):
        points = np.asarray(self.inlier_cloudToPlane.points)
        self.cloudPointEdge = self.inlier_cloudToPlane.select_by_index(
            boundary_indices(points, radius)
        )


def plane_segment(point_cloud: Cloud, threshold=0.045, min_points=2000):
    planes = []
    while len(point_cloud.points) > max(2, min_points):
        model, indices = point_cloud.segment_plane(threshold, 3, 500)
        if not indices:
            break
        if len(indices) > min_points:
            planes.append(Plane(point_cloud.select_by_index(indices), model, pointNum=len(indices)))
        point_cloud = point_cloud.select_by_index(indices, invert=True)
    return sorted(planes, key=lambda plane: plane.pointNum, reverse=True)


def target_plane_select(reference_vec, plane_list):
    if not plane_list:
        raise ValueError("no large plane found; check X cutoff, voxel size and minimum inliers")
    for plane in plane_list:
        plane.cosWithTargetVec = float(unit(reference_vec) @ unit(plane.planes_model_params[:3]))
    return max(plane_list, key=lambda plane: abs(plane.cosWithTargetVec))


def create_arrow_normal_plane(plane_model, inlier_cloud):
    arrow = o3d.geometry.TriangleMesh.create_arrow(0.05, 0.07, 0.5, 0.4)
    arrow.compute_vertex_normals()
    arrow.paint_uniform_color([1, 0, 0])
    arrow.rotate(rotation_matrix([0, 0, 1], plane_model[:3]), center=np.zeros(3))
    return arrow.translate(inlier_cloud.get_center())


@dataclass
class Extraction:
    raw: Cloud
    filtered: Cloud
    sampled: Cloud
    planes: list[Plane]
    wall: Plane
    projected: Cloud


def extract(
    raw: Cloud, *, max_x=6.0, voxel=0.025, threshold=0.045, min_points=2000, radius=0.1, seed=42
) -> Extraction:
    if (
        not np.isfinite([max_x, voxel, threshold, radius]).all()
        or min(voxel, threshold, radius) <= 0
    ):
        raise ValueError("use finite parameters and positive voxel, threshold and radius")
    if min_points < 2:
        raise ValueError("minimum inlier threshold must be at least 2")
    if not 0 <= seed < 2**31:
        raise ValueError("seed must be between 0 and 2147483647")
    o3d.utility.random.seed(seed)
    filtered = raw.select_by_index(np.flatnonzero(np.asarray(raw.points)[:, 0] < max_x))
    sampled = filtered.voxel_down_sample(voxel)
    planes = plane_segment(sampled, threshold, min_points)
    wall = target_plane_select(FORWARD, planes)
    wall.pointProjectToPlane()
    # The historical planner consumes the projected cloud BEFORE rotation.
    projected = Cloud(wall.inlier_cloudToPlane)
    aligned = wall.inlier_cloudToPlane
    aligned.rotate(
        rotation_matrix(wall.planes_model_params[:3], FORWARD), center=aligned.get_center()
    )
    wall.getEdgeCloudPoint(radius)
    if wall.cloudPointEdge.is_empty():
        raise ValueError("no boundary points found; check neighbor radius and voxel size")
    return Extraction(raw, filtered, sampled, planes, wall, projected)


def show_extraction(result: Extraction):
    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.3)
    normals = [
        create_arrow_normal_plane(p.planes_model_params, p.inlier_cloud) for p in result.planes
    ]
    for name, geometries in [
        ("Raw", [result.raw, frame]),
        ("X filter", [result.filtered, frame]),
        ("Voxel sampling", [result.sampled, frame]),
        ("Planes", [p.inlier_cloud for p in result.planes] + normals + [frame]),
        ("Target", [result.wall.inlier_cloud]),
        ("Projection", [result.projected]),
        ("Alignment", [result.projected, result.wall.inlier_cloudToPlane, frame]),
        ("Edges", [result.wall.cloudPointEdge]),
    ]:
        o3d.visualization.draw_geometries(geometries, window_name=name)
