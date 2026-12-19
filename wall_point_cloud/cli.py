"""Command-line entry points for offline extraction and planning."""

import argparse
import csv
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

from .extraction import extract, read_cloud, show_extraction, write_cloud
from .planning import build_map, coverage
from .render import pixel, preview, show_plan

DATA = Path(__file__).resolve().parent
RAW = "accumulated_cloud.pcd"
PROJECTED = "inlier_cloudToPlane.pcd"


def parser():
    root = argparse.ArgumentParser(description="LiDAR wall extraction and grid coverage")
    commands = root.add_subparsers(dest="command", required=True)
    for mode, help_text in [
        ("run", "extract a wall and plan coverage"),
        ("extract", "extract wall and edges from a room scan"),
        ("plan", "plan directly from projected wall points"),
    ]:
        cmd = commands.add_parser(mode, help=help_text)
        cmd.add_argument(
            "--input", type=Path, default=DATA / (PROJECTED if mode == "plan" else RAW)
        )
        cmd.add_argument("--output", "-o", type=Path, default=Path("outputs") / mode)
        cmd.add_argument("--show", action="store_true", help="open interactive diagnostic windows")
        if mode != "plan":
            cmd.add_argument("--max-x", type=float, default=6.0)
            cmd.add_argument("--voxel", type=float, default=0.025)
            cmd.add_argument("--threshold", type=float, default=0.045, help="RANSAC distance (m)")
            cmd.add_argument("--min-points", type=int, default=2000, help="exclusive lower bound")
            cmd.add_argument("--radius", type=float, default=0.1, help="edge search radius (m)")
            cmd.add_argument("--seed", type=int, default=42)
        if mode != "extract":
            cmd.add_argument("--cell-size", type=int, default=15, help="cell width in pixels")
            cmd.add_argument("--direction", choices=["vertical", "horizontal"], default="vertical")
            cmd.add_argument("--gif", action="store_true", help="export coverage.gif")
    return root


def execute(args):
    out = args.output
    if args.show and sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        raise ValueError("no X display available; omit --show to run headlessly")
    cloud = read_cloud(args.input)
    out.mkdir(parents=True, exist_ok=True)
    summary = {"input": args.input.name, "input_points": len(cloud.points)}
    if args.command != "plan":
        settings = {
            k: getattr(args, k)
            for k in ("max_x", "voxel", "threshold", "min_points", "radius", "seed")
        }
        result = extract(cloud, **settings)
        artifacts = {
            "cloudPointEdge_zhitong.pcd": result.filtered,
            PROJECTED: result.projected,
            "cloudPointEdge.pcd": result.wall.cloudPointEdge,
        }
        if args.input.resolve() in {(out / name).resolve() for name in artifacts}:
            raise ValueError("choose a separate output directory to avoid overwriting the input")
        for name, data in artifacts.items():
            write_cloud(out / name, data)
        summary.update(
            parameters=settings,
            filtered_points=len(result.filtered.points),
            sampled_points=len(result.sampled.points),
            planes=[p.pointNum for p in result.planes],
            plane_model=result.wall.planes_model_params.tolist(),
            wall_points=result.wall.pointNum,
            edge_points=len(result.wall.cloudPointEdge.points),
        )
        if args.show:
            show_extraction(result)
        # Use exactly the same PCD precision as separate extract + plan invocations.
        if args.command == "run":
            cloud = read_cloud(out / PROJECTED)
    if args.command != "extract":
        wall = build_map(np.asarray(cloud.points), args.cell_size)
        steps = coverage(wall.grid, args.direction)
        if not steps:
            raise ValueError("no target cells; check cell size or projection")
        for name, image in [
            ("projection", wall.projection),
            ("mask", wall.mask),
            ("grid", wall.grid),
        ]:
            if not cv2.imwrite(str(out / f"{name}.png"), image):
                raise OSError(f"cannot write {name}.png")
        with (out / "path.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["index", "row", "col", "u", "v", "transfer"])
            for i, step in enumerate(steps):
                writer.writerow([i, *step.cell, *pixel(step, wall.cell_size), int(step.transfer)])
        preview(wall, steps, out, args.gif)
        summary.update(
            grid_shape=wall.grid.shape,
            cell_size=wall.cell_size,
            direction=args.direction,
            targets=len(steps),
            transfers=sum(s.transfer for s in steps),
        )
        if args.show:
            show_plan(wall, steps)
    report = json.dumps(summary, indent=2, ensure_ascii=False)
    (out / "summary.json").write_text(report + "\n", encoding="utf-8")
    print(report, f"\nSaved to {out}")


def main(argv=None):
    root = parser()
    args = root.parse_args(argv)
    try:
        execute(args)
    except (ValueError, OSError, RuntimeError, cv2.error) as exc:
        root.error(str(exc))


def legacy(mode):
    name = PROJECTED if mode == "plan" else RAW
    source = Path(name) if Path(name).is_file() else DATA / name
    extra = sys.argv[1:] or ["--show", "--output", "."]
    main([mode, "--input", str(source), *extra])
