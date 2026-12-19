"""Rebuild README animations from the repository's PCD samples (no display required)."""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from wall_point_cloud.cli import DATA, PROJECTED, RAW
from wall_point_cloud.extraction import FORWARD, extract, read_cloud, rotation_matrix
from wall_point_cloud.planning import build_map, coverage
from wall_point_cloud.render import CYAN, MUTED, NAVY, label, preview, save_animation

MEDIA = Path(__file__).resolve().parents[1] / "docs/media"


def cloud_frames(result):
    room = np.asarray(result.sampled.points)
    wall = np.asarray(result.projected.points)
    # Undo alignment to show the edges in sensor coordinates with the raw scan.
    pivot = wall.mean(axis=0)
    rotation = rotation_matrix(result.wall.planes_model_params[:3], FORWARD)
    edges = (np.asarray(result.wall.cloudPointEdge.points) - pivot) @ rotation + pivot
    for t in np.linspace(0, 1, 60):
        blend = (1 - np.cos(np.pi * t)) / 2
        angle, elevation = np.deg2rad([36, 22]) * (1 - blend)
        side = [-np.sin(angle), -np.cos(angle), 0]
        up = [
            np.cos(angle) * np.sin(elevation),
            -np.sin(angle) * np.sin(elevation),
            np.cos(elevation),
        ]
        camera = np.array([side, up]).T
        room_view = room @ camera
        wall_view = wall @ camera
        center = (1 - blend) * (room_view.min(0) + room_view.max(0)) / 2 + blend * (
            wall_view.min(0) + wall_view.max(0)
        ) / 2
        scale = 92 + 61 * blend
        background = Image.new("RGB", (960, 540), NAVY)
        rgb = np.array(background)
        for points, color, radius in [
            (room, np.array([76, 117, 161]), 0),
            (wall, [84, 234, 211], 1),
            (edges, [255, 182, 99], 1),
        ]:
            if points is room:
                fade = np.clip((blend - 0.18) * 1.65, 0, 1)
                color = color * (1 - fade) + rgb[0, 0] * fade
            elif points is edges and t < 0.55:
                continue
            u, v = np.rint((points @ camera - center) * [scale, -scale] + [480, 274]).astype(int).T
            valid = (u > 1) & (u < 958) & (v > 74) & (v < 469)
            u, v = u[valid], v[valid]
            for dx, dy in [(0, 0), (radius, 0), (0, radius), (radius, radius)]:
                rgb[v + dy, u + dx] = color
        frame = Image.fromarray(rgb)
        draw = ImageDraw.Draw(frame)
        label(draw, (34, 40), "WALL EXTRACTION", 24)
        label(draw, (926, 40), f"{len(room):,}   /   {len(result.planes)} planes", 22, CYAN, "rm")
        draw.line((34, 70, 926, 70), "#294055", 2)
        for x, color, text in [
            (34, "#4c75a1", "Room"),
            (165, CYAN, "Target wall"),
            (330, "#ffb663", "Boundary"),
        ]:
            draw.rectangle((x, 494, x + 13, 507), fill=color)
            label(draw, (x + 23, 501), text, 17, MUTED)
        label(draw, (926, 501), f"{len(wall):,} wall points", 17, MUTED, "rm")
        yield frame


def main():
    MEDIA.mkdir(exist_ok=True, parents=True)
    result = extract(read_cloud(DATA / RAW))
    save_animation(list(cloud_frames(result)), MEDIA / "extraction.gif", delay=90)
    wall = build_map(np.asarray(read_cloud(DATA / PROJECTED).points))
    out = MEDIA.parents[1] / "outputs/demo"
    out.mkdir(parents=True, exist_ok=True)
    preview(wall, coverage(wall.grid), out, animate=True)
    (out / "coverage.gif").replace(MEDIA / "coverage.gif")


if __name__ == "__main__":
    main()
