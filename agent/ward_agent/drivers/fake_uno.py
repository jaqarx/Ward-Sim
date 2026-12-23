"""A fake ELEGOO UNO that speaks the real serial protocol over a pseudo-terminal.

`FakeUno().start()` returns a device path (e.g. /dev/pts/7) that the real
UnoBase driver opens with pyserial, so mock mode exercises the same driver
code that talks to the board. It mirrors firmware/uno/ward_base/ward_base.ino:

  * 300 ms motor watchdog, `S` stop, `?` hello
  * TT motors with a PWM dead-band and first-order lag, skid-steer scrub
  * MPU6050-style accel/gyro with noise and a small gyro bias
  * HC-SR04 range to the walls of a 4 m x 3 m box room
  * battery sag under load
"""

from __future__ import annotations

import math
import os
import random
import threading
import time
import tty

from .. import uno_protocol as up

ROOM = (-2.0, 2.0, -1.5, 1.5)  # xmin, xmax, ymin, ymax


class FakeUno:
    def __init__(
        self,
        *,
        pwm_per_mps: float = 400.0,
        min_pwm: int = 60,
        track_m: float = 0.16,
        encoders: bool = False,
        imu: str = "mpu6050",
        seed: int = 0,
        hz: float = 50.0,
    ) -> None:
        self.pwm_per_mps = pwm_per_mps
        self.min_pwm = min_pwm
        self.track_m = track_m
        self.encoders = encoders
        self.imu = imu
        self.rng = random.Random(seed)
        self.dt = 1.0 / hz
        self.pwm = [0, 0]
        self.wheel_v = [0.0, 0.0]
        self.x = self.y = self.yaw = 0.0
        self.ticks = [0.0, 0.0]
        self.batt_mv = 8200.0
        self.last_cmd = 0.0
        self.flags = up.FLAG_WATCHDOG
        self.gyro_bias = self.rng.gauss(0, 0.3)  # deg/s
        self.lines_in = 0
        self.bad_lines = 0
        self._master: int | None = None
        self._slave: int | None = None
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.path = ""

    # ------------------------------------------------------------------ lifecycle

    def start(self) -> str:
        self._master, self._slave = os.openpty()
        tty.setraw(self._master)
        tty.setraw(self._slave)
        self.path = os.ttyname(self._slave)
        self._stop.clear()
        for fn, name in ((self._rx, "fake-uno-rx"), (self._tx, "fake-uno-tx")):
            t = threading.Thread(target=fn, name=name, daemon=True)
            t.start()
            self._threads.append(t)
        self._send(f"I ward-base {up.PROTOCOL_VERSION} {self.imu}")
        return self.path

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1)
        for fd in (self._master, self._slave):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self._master = self._slave = None

    # ------------------------------------------------------------------ io

    def _send(self, body: str) -> None:
        if self._master is not None:
            try:
                os.write(self._master, up.encode(body))
            except OSError:
                pass

    def _rx(self) -> None:
        import select

        buf = b""
        while not self._stop.is_set() and self._master is not None:
            r, _, _ = select.select([self._master], [], [], 0.05)
            if not r:
                continue
            try:
                chunk = os.read(self._master, 256)
            except OSError:
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._on_line(line)

    def _on_line(self, line: bytes) -> None:
        try:
            body = up.decode(line)
        except up.ProtocolError:
            self.bad_lines += 1
            return
        self.lines_in += 1
        parts = body.split()
        if parts[0] == "M" and len(parts) == 3:
            self.pwm = [max(-255, min(255, int(parts[1]))), max(-255, min(255, int(parts[2])))]
            self.last_cmd = time.monotonic()
            self.flags = 0
        elif parts[0] == "S":
            self.pwm = [0, 0]
            self.flags |= up.FLAG_STOPPED
        elif parts[0] == "?":
            self._send(f"I ward-base {up.PROTOCOL_VERSION} {self.imu}")

    def _tx(self) -> None:
        t0 = time.monotonic()
        next_t = t0
        while not self._stop.is_set():
            now = time.monotonic()
            if now - self.last_cmd > up.WATCHDOG_MS / 1000 and self.pwm != [0, 0]:
                self.pwm = [0, 0]
                self.flags |= up.FLAG_WATCHDOG
            self._physics(self.dt)
            self._send(self._telemetry(int((now - t0) * 1000)).body())
            next_t += self.dt
            time.sleep(max(0.0, next_t - time.monotonic()))

    # ------------------------------------------------------------------ physics

    def _physics(self, dt: float) -> None:
        prev = list(self.wheel_v)
        for i in (0, 1):
            p = self.pwm[i]
            target = 0.0 if abs(p) < self.min_pwm else p / self.pwm_per_mps
            self.wheel_v[i] += (target - self.wheel_v[i]) * min(1.0, dt / 0.12)  # ~120 ms motor lag
            self.ticks[i] += self.wheel_v[i] * dt * 1200.0
        vl, vr = self.wheel_v
        v = (vl + vr) / 2
        w = (vr - vl) / self.track_m * 0.85  # skid-steer scrub
        nx = self.x + v * math.cos(self.yaw) * dt
        ny = self.y + v * math.sin(self.yaw) * dt
        xmin, xmax, ymin, ymax = ROOM
        if xmin + 0.13 < nx < xmax - 0.13 and ymin + 0.13 < ny < ymax - 0.13:
            self.x, self.y = nx, ny
        self.yaw = (self.yaw + w * dt + math.pi) % (2 * math.pi) - math.pi
        self._v, self._w = v, w
        self._ax = ((vl + vr) / 2 - (prev[0] + prev[1]) / 2) / dt
        load = (abs(self.pwm[0]) + abs(self.pwm[1])) / 510
        self.batt_mv = max(6600.0, self.batt_mv - dt * (0.04 + 0.6 * load))

    def range_m(self) -> float:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        xmin, xmax, ymin, ymax = ROOM
        ts = []
        if c > 1e-6:
            ts.append((xmax - self.x) / c)
        if c < -1e-6:
            ts.append((xmin - self.x) / c)
        if s > 1e-6:
            ts.append((ymax - self.y) / s)
        if s < -1e-6:
            ts.append((ymin - self.y) / s)
        return max(0.02, min(ts) - 0.08) if ts else 4.0  # sensor sits 8 cm behind the bumper edge

    def _telemetry(self, ms: int) -> up.Telemetry:
        g = self.rng.gauss
        have_imu = self.imu != "none"
        ax = int((getattr(self, "_ax", 0.0) / 9.81) * 1000 + g(0, 15)) if have_imu else 0
        ay = int((getattr(self, "_v", 0.0) * getattr(self, "_w", 0.0) / 9.81) * 1000 + g(0, 15)) if have_imu else 0
        az = int(1000 + g(0, 15)) if have_imu else 0
        gz = int((math.degrees(getattr(self, "_w", 0.0)) + self.gyro_bias + g(0, 0.5)) * 100) if have_imu else 0
        r = self.range_m()
        us_mm = 0 if r > 4.0 else int(r * 1000 + g(0, 5))
        enc = (int(self.ticks[0]), int(self.ticks[1])) if self.encoders else (0, 0)
        return up.Telemetry(
            ms, (ax, ay, az), (int(g(0, 30)), int(g(0, 30)), gz), enc, us_mm, 0,
            int(self.batt_mv), self.flags,
        )
