"""Static and animated previews based solely on the computed wall map and steps."""

from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .planning import TARGET, Step, WallMap

NAVY = "#091829"
CYAN = "#54ead3"
AMBER = "#ffb663"
WHITE = "#ebf6ff"
MUTED = "#9ab5ce"


def label(draw, xy, text, size=18, color=WHITE, anchor="lm"):
    draw.text(xy, text, font=ImageFont.load_default(size=size), fill=color, anchor=anchor)


def save_animation(frames, dest: Path, delay=85):
    durations = [delay] * len(frames)
    durations[-1] += 1600
    frames[0].save(dest, save_all=True, append_images=frames[1:], loop=0, duration=durations)


def pixel(step: Step, size: int):
    r, c = step.cell
    return c * size + size // 2, r * size + size // 2


def preview(wall: WallMap, steps: list[Step], dest: Path, animate=False):
    """Fit nonempty cells into a fixed viewport, keeping square cells."""
    rows, cols = np.where(wall.grid != 0)
    left, top = cols.min(), rows.min()
    width, height = np.ptp(cols) + 1, np.ptp(rows) + 1
    size = min(892 / width, 436 / height, 40)
    h = int(height * size) + 180
    canvas = Image.new("RGB", (960, h), NAVY)
    draw = ImageDraw.Draw(canvas)

    def center(row, col):
        return (
            round(480 + (col - left + 0.5 - width / 2) * size),
            round(92 + (row - top + 0.5) * size),
        )

    def tile(row, col, color):
        x, y = center(row, col)
        half = max(0, int((size - 2) / 2))
        draw.rectangle((x - half, y - half, x + half, y + half), fill=color)

    label(draw, (34, 40), "GRID COVERAGE", 24)
    for x, color, text in [
        (34, "#577697", "Target"),
        (167, "#283e58", "Transit"),
        (304, CYAN, "Stroke"),
        (423, AMBER, "Transfer"),
    ]:
        draw.rectangle((x, h - 45, x + 13, h - 32), fill=color)
        label(draw, (x + 23, h - 39), text, 17, MUTED)
    for r, c in zip(rows, cols, strict=True):
        tile(r, c, "#577697" if wall.grid[r, c] == TARGET else "#1b3049")
    frames = []
    stride = max(1, int(np.ceil(len(steps) / 90)))
    thickness = max(1, round(size / 6))
    for i, step in enumerate(steps):
        tile(*step.cell, "#146364")
        x, y = center(*step.cell)
        if i:
            prev = center(*steps[i - 1].cell)
            if step.transfer:
                # Broken lines indicate repositioning, not continuous spraying.
                length = np.hypot(x - prev[0], y - prev[1])
                for d in range(0, int(length), 11):
                    segment = [
                        (prev[0] + (x - prev[0]) * t / length, prev[1] + (y - prev[1]) * t / length)
                        for t in (d, min(d + 6, length))
                    ]
                    draw.line(segment, AMBER, max(2, thickness - 1))
            else:
                draw.line((prev, (x, y)), CYAN, thickness)
        if i == 0 or step.transfer:
            draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill=AMBER if i else WHITE)
        if i == len(steps) - 1 or (animate and i % stride == 0):
            frame = canvas.copy()
            overlay = ImageDraw.Draw(frame)
            overlay.ellipse((x - 7, y - 7, x + 7, y + 7), fill=WHITE, outline=NAVY, width=2)
            progress = (i + 1) / len(steps)
            label(
                overlay, (926, 40), f"{i + 1}  /  {len(steps)}     {progress:.0%}", 22, CYAN, "rm"
            )
            label(overlay, (926, h - 39), f"{wall.cell_size} px   /   cell", 17, MUTED, "rm")
            overlay.line((34, 71, 926, 71), "#294055", 3)
            overlay.line((34, 71, 34 + 892 * progress, 71), CYAN, 3)
            frames.append(frame)
    frames[-1].save(dest / "coverage.png")
    if animate:
        save_animation(frames, dest / "coverage.gif")


def show_plan(wall: WallMap, steps: list[Step]):
    """Interactive OpenCV diagnostics. Any key advances, Esc exits."""
    eroded = (wall.mask == TARGET).astype(np.uint8) * 255
    hull = cv2.cvtColor(eroded, cv2.COLOR_GRAY2BGR)
    for u, v in wall.hull:
        cv2.circle(hull, (u, v), 2, (0, 0, 255), -1)
    filled = cv2.fillConvexPoly(hull.copy(), wall.hull, (255, 0, 0))
    regions = np.zeros_like(hull)
    regions[wall.mask == 0] = (0, 255, 0)
    regions[wall.mask == TARGET] = (0, 0, 255)
    s = wall.cell_size
    grid = cv2.resize(wall.grid, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
    grid = cv2.cvtColor(grid, cv2.COLOR_GRAY2BGR)
    grid[::s] = grid[:, ::s] = 100
    try:
        for name, image in [
            ("Projection", wall.projection),
            ("Dilation", wall.dilated),
            ("Erosion", eroded),
            ("Hull vertices", hull),
            ("Hull", filled),
            ("Regions", regions),
            ("Mask", wall.mask),
            ("Grid", grid),
        ]:
            cv2.imshow(name, image)
            if cv2.waitKey(0) == 27:
                return
            cv2.destroyWindow(name)
        prev = pixel(steps[0], s)
        for step in steps:
            pos = pixel(step, s)
            cv2.line(grid, prev, pos, (0, 0, 255) if step.transfer else (0, 255, 0), 3)
            cv2.imshow("Coverage", grid)
            if cv2.waitKey(0) == 27:
                return
            prev = pos
    finally:
        cv2.destroyAllWindows()
