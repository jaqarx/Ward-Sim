"""Camera drivers. Each runs its own capture thread and keeps the latest JPEG.

  Picamera2Camera  Camera Module 3 on the Pi (apt: python3-picamera2)
  MockCamera       synthetic test card; the view pans and tilts with the head
                   so head commands are visible without hardware
"""

from __future__ import annotations

import io
import math
import threading
import time
from typing import Any, Callable

from PIL import Image, ImageDraw

HeadFn = Callable[[], dict[str, float]]


class CameraBase:
    model = "unknown"

    def __init__(self, cfg: dict[str, Any], head: HeadFn | None = None) -> None:
        self.cfg = dict(cfg)
        self.head = head or (lambda: {"pan_deg": 90.0, "tilt_deg": 130.0})
        self._latest: tuple[int, bytes, dict[str, Any]] | None = None
        self._seq = 0
        self._taken = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.error: str | None = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name=f"camera-{self.model}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)

    def reconfigure(self, cfg: dict[str, Any]) -> None:
        self.stop()
        self.cfg = dict(cfg)
        if cfg.get("enabled", True):
            self.start()

    def take(self) -> tuple[bytes, dict[str, Any]] | None:
        """Newest frame not handed out yet, or None."""
        with self._lock:
            if self._latest is None or self._latest[0] == self._taken:
                return None
            self._taken = self._latest[0]
            return self._latest[1], self._latest[2]

    def _publish(self, jpg: bytes, meta: dict[str, Any]) -> None:
        with self._lock:
            self._seq += 1
            self._latest = (self._seq, jpg, meta)

    def _loop(self) -> None:
        raise NotImplementedError


def _jpeg(img: Image.Image, quality: int) -> bytes:
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=int(quality))
    return buf.getvalue()


class MockCamera(CameraBase):
    model = "mock-test-card"

    def _loop(self) -> None:
        period = 1.0 / float(self.cfg.get("fps", 15))
        next_t = time.monotonic()
        while not self._stop.is_set():
            w, h = int(self.cfg["width"]), int(self.cfg["height"])
            head = self.head()
            img = self.render(w, h, head["pan_deg"], head["tilt_deg"], time.time())
            self._publish(_jpeg(img, self.cfg.get("quality", 80)), {"exposure_us": 10000, "mock": True})
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 1:
                next_t = time.monotonic()

    @staticmethod
    def render(w: int, h: int, pan_deg: float, tilt_deg: float, t: float) -> Image.Image:
        """A 360-degree striped panorama; head pan shifts it, tilt moves the horizon."""
        img = Image.new("RGB", (w, h), (226, 228, 232))
        d = ImageDraw.Draw(img)
        horizon = int(h * 0.5 + (tilt_deg - 130.0) / 60.0 * h * 0.5)
        d.rectangle([0, max(0, horizon), w, h], fill=(150, 146, 138))
        px_per_deg = w / 66.0
        x0 = -(pan_deg - 90.0) * px_per_deg  # pan right (180) -> scene slides left
        colors = [(214, 88, 72), (72, 132, 214), (96, 168, 108), (224, 176, 64), (150, 96, 190), (70, 70, 78)]
        for k in range(-8, 9):
            for i, c in enumerate(colors):
                deg = k * 360 + i * 60
                cx = w / 2 + x0 + deg * px_per_deg
                if -80 < cx < w + 80:
                    top = horizon - int(h * (0.25 + 0.08 * (i % 3)))
                    d.rectangle([cx - 30, top, cx + 30, horizon], fill=c)
                    d.text((cx - 12, top + 6), f"{(i * 60) % 360:03d}", fill=(255, 255, 255))
        sweep = (t * 0.5) % 1.0
        d.rectangle([0, h - 6, int(w * sweep), h], fill=(30, 30, 34))
        d.text((8, 8), f"MOCK CAMERA  pan {pan_deg:5.1f}  tilt {tilt_deg:5.1f}", fill=(20, 20, 24))
        d.text((8, 22), time.strftime("%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}", fill=(20, 20, 24))
        d.line([w / 2 - 10, h / 2, w / 2 + 10, h / 2], fill=(20, 20, 24))
        d.line([w / 2, h / 2 - 10, w / 2, h / 2 + 10], fill=(20, 20, 24))
        return img


class Picamera2Camera(CameraBase):
    """Camera Module 3. Needs the apt package python3-picamera2 (use a venv with --system-site-packages)."""

    model = "rpi-camera-module-3"

    def start(self) -> None:
        from picamera2 import Picamera2  # noqa: F401  (import here so the laptop never needs it)

        super().start()

    def _loop(self) -> None:
        from picamera2 import Picamera2

        cam = None
        try:
            cam = Picamera2()
            w, h = int(self.cfg["width"]), int(self.cfg["height"])
            fps = float(self.cfg.get("fps", 15))
            config = cam.create_video_configuration(
                main={"format": "RGB888", "size": (w, h)},
                controls={"FrameDurationLimits": (int(1e6 / fps), int(1e6 / fps))},
            )
            cam.configure(config)
            cam.start()
            while not self._stop.is_set():
                req = cam.capture_request()
                try:
                    arr = req.make_array("main")
                    md = req.get_metadata()
                finally:
                    req.release()
                # RGB888 in picamera2 is BGR byte order
                img = Image.fromarray(arr[:, :, ::-1])
                self._publish(_jpeg(img, self.cfg.get("quality", 80)), {
                    "exposure_us": md.get("ExposureTime"),
                    "analogue_gain": round(float(md.get("AnalogueGain", 0.0)), 3),
                    "lens_position": md.get("LensPosition"),
                    "sensor_ts_ns": md.get("SensorTimestamp"),
                })
        except Exception as e:  # report, don't kill the agent
            self.error = f"camera: {e}"
        finally:
            if cam is not None:
                try:
                    cam.stop()
                    cam.close()
                except Exception:
                    pass


def make_camera(driver: str, cfg: dict[str, Any], head: HeadFn | None = None) -> CameraBase | None:
    if driver == "none":
        return None
    if driver == "mock":
        return MockCamera(cfg, head)
    if driver == "picamera2":
        return Picamera2Camera(cfg, head)
    raise ValueError(f"unknown camera driver {driver!r}")


_ = math  # keep import for future lens models
