"""2.5D indoor worlds for the virtual robot.

A world is a set of vertical wall segments, each with a height and a colour.
Walls of the room are tall; boxes/cylinders are short and can be seen over.
That is enough for a ray-cast camera, an ultrasonic sensor, a 3D lidar and
collision checks, and it is fast in numpy.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

PALETTE = [
    (196, 120, 90),
    (90, 140, 190),
    (120, 170, 110),
    (200, 170, 90),
    (150, 110, 170),
    (90, 170, 170),
    (180, 90, 110),
]


@dataclass
class World:
    name: str
    width: float
    depth: float
    segs: np.ndarray  # (S, 4) x1, y1, x2, y2
    heights: np.ndarray  # (S,)
    colors: np.ndarray  # (S, 3) uint8
    spawn: tuple[float, float, float] = (0.0, 0.0, 0.0)
    obstacles: list[dict] = field(default_factory=list)

    def describe(self) -> dict:
        return {
            "name": self.name,
            "width": self.width,
            "depth": self.depth,
            "obstacles": self.obstacles,
            "segments": self.segs.round(3).tolist(),
            "heights": self.heights.round(3).tolist(),
        }

    # ------------------------------------------------------------------ geometry

    def raycast(self, ox: float, oy: float, angles: np.ndarray) -> np.ndarray:
        """Distance along each ray to every segment: (R, S) array, inf where no hit."""
        dx = np.cos(angles)[:, None]
        dy = np.sin(angles)[:, None]
        x1, y1, x2, y2 = (self.segs[:, i][None, :] for i in range(4))
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        ax, ay = x1 - ox, y1 - oy
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (ax * ey - ay * ex) / denom
            u = (ax * dy - ay * dx) / denom
        hit = (np.abs(denom) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
        return np.where(hit, t, np.inf)

    def ray_u(self, ox: float, oy: float, angles: np.ndarray, seg_idx: np.ndarray) -> np.ndarray:
        """Position (metres) along the hit segment, for texturing. seg_idx: (R, K)."""
        dx = np.cos(angles)[:, None]
        dy = np.sin(angles)[:, None]
        s = self.segs[seg_idx]
        x1, y1, x2, y2 = s[..., 0], s[..., 1], s[..., 2], s[..., 3]
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        ax, ay = x1 - ox, y1 - oy
        with np.errstate(divide="ignore", invalid="ignore"):
            u = (ax * dy - ay * dx) / denom
        return np.nan_to_num(u * np.hypot(ex, ey))

    def clearance(self, x: float, y: float) -> float:
        """Distance from a point to the nearest segment."""
        x1, y1, x2, y2 = self.segs.T
        ex, ey = x2 - x1, y2 - y1
        l2 = ex * ex + ey * ey
        t = np.clip(((x - x1) * ex + (y - y1) * ey) / np.where(l2 > 0, l2, 1), 0, 1)
        px, py = x1 + t * ex, y1 + t * ey
        return float(np.min(np.hypot(x - px, y - py)))


def _box(cx: float, cy: float, w: float, d: float, yaw: float) -> list[tuple[float, float, float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for lx, ly in ((w / 2, d / 2), (-w / 2, d / 2), (-w / 2, -d / 2), (w / 2, -d / 2)):
        pts.append((cx + c * lx - s * ly, cy + s * lx + c * ly))
    return [(*pts[i], *pts[(i + 1) % 4]) for i in range(4)]


def _cylinder(cx: float, cy: float, r: float, n: int = 10) -> list[tuple[float, float, float, float]]:
    pts = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    return [(*pts[i], *pts[(i + 1) % n]) for i in range(n)]


def make_room(seed: int = 0, width: float = 6.0, depth: float = 5.0, n_obstacles: int = 7) -> World:
    """Procedural room: four walls plus random boxes and cylinders, with a clear spawn point."""
    rng = np.random.default_rng(seed)
    segs: list[tuple[float, float, float, float]] = []
    heights: list[float] = []
    colors: list[tuple[int, int, int]] = []
    hw, hd = width / 2, depth / 2
    wall_colors = [(215, 212, 205), (205, 208, 212), (212, 206, 200), (200, 205, 200)]
    corners = [(-hw, -hd), (hw, -hd), (hw, hd), (-hw, hd)]
    for i in range(4):
        segs.append((*corners[i], *corners[(i + 1) % 4]))
        heights.append(1.2)
        colors.append(wall_colors[i])

    obstacles = []
    spawn = (-hw + 0.8, 0.0, 0.0)
    tries = 0
    while len(obstacles) < n_obstacles and tries < 200:
        tries += 1
        cx = rng.uniform(-hw + 0.5, hw - 0.5)
        cy = rng.uniform(-hd + 0.5, hd - 0.5)
        if math.hypot(cx - spawn[0], cy - spawn[1]) < 1.0:
            continue
        if any(math.hypot(cx - o["x"], cy - o["y"]) < 0.9 for o in obstacles):
            continue
        color = PALETTE[len(obstacles) % len(PALETTE)]
        h = float(rng.uniform(0.15, 0.7))
        if rng.random() < 0.65:
            w, d, yaw = float(rng.uniform(0.25, 0.7)), float(rng.uniform(0.25, 0.7)), float(rng.uniform(0, math.pi))
            parts = _box(cx, cy, w, d, yaw)
            obstacles.append({"type": "box", "x": cx, "y": cy, "w": w, "d": d, "yaw": yaw, "h": h})
        else:
            r = float(rng.uniform(0.1, 0.25))
            parts = _cylinder(cx, cy, r)
            obstacles.append({"type": "cylinder", "x": cx, "y": cy, "r": r, "h": h})
        segs.extend(parts)
        heights.extend([h] * len(parts))
        colors.extend([color] * len(parts))

    return World(
        name=f"room-{seed}",
        width=width,
        depth=depth,
        segs=np.array(segs, dtype=np.float64),
        heights=np.array(heights, dtype=np.float64),
        colors=np.array(colors, dtype=np.uint8),
        spawn=spawn,
        obstacles=obstacles,
    )
