"""Synthetic sensors for the virtual robot: camera, ultrasonic range, 3D lidar."""

from __future__ import annotations

import io
import math

import numpy as np
from PIL import Image

from ward_protocol.pcd import POINT_DTYPE

from .world import World

FLOOR_A = np.array([168, 156, 140], dtype=np.float32)
FLOOR_B = np.array([150, 138, 122], dtype=np.float32)
CEIL = np.array([236, 236, 232], dtype=np.float32)


def render_camera(
    world: World,
    x: float,
    y: float,
    yaw: float,
    *,
    width: int,
    height: int,
    hfov_deg: float = 66.0,
    cam_h: float = 0.22,
    pitch: float = 0.0,
    max_layers: int = 3,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Ray-cast first-person view, (H, W, 3) uint8. Painter's algorithm over the nearest K hits per column."""
    W, H = width, height
    f = (W / 2) / math.tan(math.radians(hfov_deg) / 2)
    cx = W / 2
    horizon = H / 2 + f * math.tan(pitch)  # pitch > 0 = camera tilted up, so the horizon moves down the image
    cols = np.arange(W) + 0.5
    rel = np.arctan((cx - cols) / f)  # + = left
    angles = yaw + rel
    cos_rel = np.cos(rel)

    img = np.empty((H, W, 3), dtype=np.float32)
    rows = (np.arange(H) + 0.5)[:, None]

    # ceiling / background gradient
    img[:] = CEIL
    # floor: project each pixel below the horizon to the ground plane
    below = rows[:, 0] > horizon + 0.5
    if below.any():
        r = rows[below]  # (Hb, 1)
        dist = cam_h * f / (r - horizon)  # forward distance
        ray_d = dist / cos_rel[None, :]
        fx = x + ray_d * np.cos(angles)[None, :]
        fy = y + ray_d * np.sin(angles)[None, :]
        checker = ((np.floor(fx / 0.5) + np.floor(fy / 0.5)) % 2).astype(np.float32)[..., None]
        floor = FLOOR_A * (1 - checker) + FLOOR_B * checker
        fade = np.clip(1.0 - dist / 12.0, 0.35, 1.0)[..., None]
        img[below] = floor * fade + 190.0 * (1 - fade)

    # walls / objects
    t = world.raycast(x, y, angles)  # (W, S)
    k = min(max_layers, t.shape[1])
    idx = np.argsort(t, axis=1)[:, :k]  # nearest first
    td = np.take_along_axis(t, idx, axis=1)
    u = world.ray_u(x, y, angles, idx)
    for layer in range(k - 1, -1, -1):  # far to near
        d = td[:, layer]
        valid = np.isfinite(d)
        if not valid.any():
            continue
        si = idx[:, layer]
        perp = np.maximum(d * cos_rel, 1e-3)
        h_obj = world.heights[si]
        top = horizon - f * (h_obj - cam_h) / perp
        bot = horizon + f * cam_h / perp
        mask = (rows >= top[None, :]) & (rows <= bot[None, :]) & valid[None, :]
        base = world.colors[si].astype(np.float32)
        shade = np.clip(1.15 - perp / 9.0, 0.35, 1.0)
        stripe = 0.93 + 0.07 * (np.floor(u[:, layer] / 0.25) % 2)
        # slightly darker near the top edge of short objects to read as a lid
        col = base * (shade * stripe)[:, None]
        col_img = np.broadcast_to(col[None, :, :], (H, W, 3))
        img = np.where(mask[..., None], col_img, img)
        # top face of short objects (visible when the camera is above them)
        lid = valid & (h_obj < cam_h)
        if lid.any():
            lid_mask = mask & (rows <= (top + 2)[None, :]) & lid[None, :]
            img = np.where(lid_mask[..., None], np.broadcast_to((base * 1.1)[None, :, :], (H, W, 3)), img)

    if rng is not None:
        img += rng.normal(0, 3.0, size=(H, W, 1)).astype(np.float32)
    return np.clip(img, 0, 255).astype(np.uint8)


def encode_jpeg(img: np.ndarray, quality: int = 80) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="JPEG", quality=int(quality))
    return buf.getvalue()


def ultrasonic(world: World, x: float, y: float, yaw: float, *, cone_deg: float = 15.0, max_m: float = 4.0, rng=None) -> float:
    angles = yaw + np.radians(np.linspace(-cone_deg / 2, cone_deg / 2, 7))
    t = world.raycast(x, y, angles)
    # ultrasonic only sees objects tall enough to reach the sensor height
    t = np.where(world.heights[None, :] >= 0.05, t, np.inf)
    d = float(np.min(t))
    if rng is not None and math.isfinite(d):
        d += float(rng.normal(0, 0.01))
    return round(min(d, max_m), 3) if math.isfinite(d) else max_m


def lidar_scan(
    world: World,
    x: float,
    y: float,
    yaw: float,
    *,
    sensor_h: float = 0.3,
    rings: int = 16,
    vfov_deg: tuple[float, float] = (-15.0, 15.0),
    h_res_deg: float = 1.0,
    max_range: float = 20.0,
    second_return_prob: float = 0.04,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Synthetic 3D dual-return lidar scan in the sensor frame (x fwd, y left, z up)."""
    rng = rng or np.random.default_rng()
    az = np.radians(np.arange(-180.0, 180.0, h_res_deg))
    el = np.radians(np.linspace(vfov_deg[0], vfov_deg[1], rings))
    t2d = world.raycast(x, y, yaw + az)  # (A, S) horizontal distance

    pts = []
    for ri, e in enumerate(el):
        tan_e = math.tan(e)
        z_hit = sensor_h + t2d * tan_e  # height at which the beam meets each wall
        ok = np.isfinite(t2d) & (z_hit >= 0) & (z_hit <= world.heights[None, :])
        cand = np.where(ok, t2d, np.inf)
        # floor
        if tan_e < 0:
            floor_t = sensor_h / -tan_e
            cand = np.concatenate([cand, np.full((len(az), 1), floor_t)], axis=1)
        order = np.sort(cand, axis=1)
        for ret in (0, 1):
            h = order[:, ret] if order.shape[1] > ret else np.full(len(az), np.inf)
            keep = np.isfinite(h) & (h * math.sqrt(1 + tan_e**2) <= max_range)
            if ret == 1:
                keep &= rng.random(len(az)) < second_return_prob
            if not keep.any():
                continue
            hh = h[keep] + rng.normal(0, 0.01, size=keep.sum())
            a = az[keep]
            p = np.zeros(keep.sum(), dtype=POINT_DTYPE)
            p["x"] = hh * np.cos(a)
            p["y"] = hh * np.sin(a)
            p["z"] = hh * tan_e
            p["depth"] = hh * math.sqrt(1 + tan_e**2)
            p["intensity"] = np.clip(1.0 - p["depth"] / max_range + rng.normal(0, 0.03, keep.sum()), 0, 1) * (0.5 if ret else 1.0)
            p["return_id"] = ret
            p["ring"] = ri
            p["t_offset_ns"] = ((a + math.pi) / (2 * math.pi) * 1e8).astype(np.uint32)
            pts.append(p)
    return np.concatenate(pts) if pts else np.zeros(0, dtype=POINT_DTYPE)
