"""Drive base driver: the ELEGOO UNO running firmware/uno/ward_base over USB serial.

Converts Twist (linear m/s, angular rad/s) into left/right PWM with a
calibrated gain (open loop until encoders are fitted), sends `M` lines at
the agent's step rate (which also feeds the UNO's 300 ms watchdog), and
keeps the latest telemetry line from a reader thread.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

import serial

from .. import uno_protocol as up


@dataclass
class BaseCalibration:
    pwm_per_mps: float = 400.0  # PWM per m/s of wheel speed; measure with tools later
    min_pwm: int = 60  # below this the TT motors don't turn
    track_m: float = 0.16  # effective track width (skid-steer scrub folds into this)
    invert_left: bool = False
    invert_right: bool = False


class UnoBase:
    def __init__(self, port: str, baud: int = up.BAUD, cal: BaseCalibration | None = None) -> None:
        self.port = port
        self.baud = baud
        self.cal = cal or BaseCalibration()
        self.hello: up.Hello | None = None
        self.latest: up.Telemetry | None = None
        self.latest_at = 0.0
        self.bad_lines = 0
        self.lines = 0
        self.last_pwm = (0, 0)
        self.error: str | None = None
        self._ser: serial.Serial | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ------------------------------------------------------------------ lifecycle

    def start(self, hello_timeout_s: float = 2.5) -> None:
        # opening the port resets a real UNO; it says hello once its sketch boots (~1.5 s)
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self._stop.clear()
        self._thread = threading.Thread(target=self._read, name="uno-rx", daemon=True)
        self._thread.start()
        deadline = time.monotonic() + hello_timeout_s
        asked = False
        while self.hello is None and time.monotonic() < deadline:
            if not asked and time.monotonic() > deadline - hello_timeout_s / 2:
                self._write(b"?")
                asked = True
            time.sleep(0.02)
        if self.hello is None:
            self.error = f"no hello from motor board on {self.port}"

    def close(self) -> None:
        try:
            self.stop_motors()
        finally:
            self._stop.set()
            if self._thread:
                self._thread.join(timeout=1)
            if self._ser:
                self._ser.close()

    @property
    def online(self) -> bool:
        return self.hello is not None and time.monotonic() - self.latest_at < 0.5

    # ------------------------------------------------------------------ out

    def _write(self, body: bytes) -> None:
        if not self._ser:
            return
        line = body if body.endswith(b"\n") else up.encode(body.decode())
        try:
            with self._lock:
                self._ser.write(line)
        except (serial.SerialException, OSError) as e:
            self.error = f"serial write failed: {e}"

    def twist_to_pwm(self, linear: float, angular: float) -> tuple[int, int]:
        c = self.cal
        vl = linear - angular * c.track_m / 2
        vr = linear + angular * c.track_m / 2

        def pwm(v: float, invert: bool) -> int:
            p = v * c.pwm_per_mps
            if abs(p) < 1:
                return 0
            p = max(c.min_pwm, min(255, abs(p))) * (1 if p > 0 else -1)  # lift over the dead-band
            return int(round(-p if invert else p))

        return pwm(vl, c.invert_left), pwm(vr, c.invert_right)

    def drive(self, linear: float, angular: float) -> tuple[int, int]:
        left, right = self.twist_to_pwm(linear, angular)
        self.last_pwm = (left, right)
        self._write(up.motor(left, right))
        return left, right

    def stop_motors(self) -> None:
        self.last_pwm = (0, 0)
        self._write(up.encode("S"))

    # ------------------------------------------------------------------ in

    def _read(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(256) if self._ser else b""
            except (serial.SerialException, OSError) as e:
                self.error = f"serial read failed: {e}"
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    msg = up.parse(up.decode(line))
                except up.ProtocolError:
                    self.bad_lines += 1
                    continue
                self.lines += 1
                if isinstance(msg, up.Hello):
                    self.hello = msg
                    self.error = None
                elif isinstance(msg, up.Telemetry):
                    self.latest = msg
                    self.latest_at = time.monotonic()
