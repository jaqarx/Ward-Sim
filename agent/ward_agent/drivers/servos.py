"""Head and ear servos on the PCA9685 (channels and angles from jaqarx/Ward).

  ServoKitServos  adafruit-circuitpython-servokit on the Pi's I2C bus
  MockServos      keeps the angles; slews like an SG90 so timing looks real
"""

from __future__ import annotations

import time
from typing import Any

DEFAULT_CHANNELS = {"pan": 0, "tilt": 1, "ear_left": 2, "ear_right": 3}


class MockServos:
    model = "mock-pca9685"

    def __init__(self, channels: dict[str, int] | None = None, slew_dps: float = 400.0) -> None:
        self.channels = dict(channels or DEFAULT_CHANNELS)
        self.slew_dps = slew_dps  # SG90 is ~0.1 s per 60 degrees
        self.target: dict[str, float] = {}
        self.angle: dict[str, float] = {}
        self._t = time.monotonic()

    def set(self, name: str, deg: float) -> None:
        if name not in self.channels:
            raise KeyError(name)
        deg = max(0.0, min(180.0, float(deg)))
        self.target[name] = deg
        self.angle.setdefault(name, deg)

    def update(self) -> dict[str, float]:
        now = time.monotonic()
        step = self.slew_dps * (now - self._t)
        self._t = now
        for k, tgt in self.target.items():
            cur = self.angle.get(k, tgt)
            self.angle[k] = cur + max(-step, min(step, tgt - cur))
        return dict(self.angle)

    def release(self) -> None:
        pass


class ServoKitServos(MockServos):
    model = "pca9685"

    def __init__(self, channels: dict[str, int] | None = None, address: int = 0x40, pulse_us: tuple[int, int] | None = None) -> None:
        super().__init__(channels)
        from adafruit_servokit import ServoKit  # Pi only

        self.kit = ServoKit(channels=16, address=address)
        if pulse_us:
            for ch in self.channels.values():
                self.kit.servo[ch].set_pulse_width_range(*pulse_us)

    def set(self, name: str, deg: float) -> None:
        super().set(name, deg)
        self.kit.servo[self.channels[name]].angle = self.target[name]

    def release(self) -> None:
        for ch in self.channels.values():  # stop holding torque so they don't buzz when idle
            self.kit.servo[ch].angle = None


def make_servos(driver: str, cfg: dict[str, Any]) -> MockServos | None:
    channels = {**DEFAULT_CHANNELS, **cfg.get("channels", {})}
    if driver == "none":
        return None
    if driver == "mock":
        return MockServos(channels)
    if driver == "servokit":
        return ServoKitServos(channels, int(cfg.get("address", 0x40)), tuple(cfg["pulse_us"]) if cfg.get("pulse_us") else None)
    raise ValueError(f"unknown servo driver {driver!r}")
