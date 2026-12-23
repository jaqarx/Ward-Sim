"""Line protocol between the Pi and the ELEGOO UNO (SPEC.md section 14.1).

ASCII lines, 115200 baud, each ending in `*XX` where XX is the XOR of every
byte before the `*` (upper-case hex), then `\\n`.

Pi -> UNO:   M <left> <right>    motor PWM -255..255 (feeds the 300 ms watchdog)
             S                   stop now
             ?                   ask for hello
UNO -> Pi:   I ward-base <proto> <imu>
             T <ms> <ax> <ay> <az> <gx> <gy> <gz> <encL> <encR> <us_mm> <line> <batt_mv> <flags>
                accel in mg, gyro in 0.01 deg/s, us_mm 0 = no echo
"""

from __future__ import annotations

from dataclasses import dataclass

PROTOCOL_VERSION = 1
BAUD = 115200
WATCHDOG_MS = 300
FLAG_WATCHDOG = 1
FLAG_STOPPED = 2


class ProtocolError(ValueError):
    pass


def checksum(body: str) -> str:
    x = 0
    for b in body.encode("ascii"):
        x ^= b
    return f"{x:02X}"


def encode(body: str) -> bytes:
    return f"{body}*{checksum(body)}\n".encode("ascii")


def decode(line: bytes | str) -> str:
    """Return the body of a line, or raise ProtocolError if it is torn or corrupt."""
    s = line.decode("ascii", errors="replace") if isinstance(line, bytes) else line
    s = s.strip()
    if "*" not in s:
        raise ProtocolError(f"no checksum: {s!r}")
    body, _, cs = s.rpartition("*")
    if checksum(body) != cs.upper():
        raise ProtocolError(f"bad checksum: {s!r}")
    return body


def motor(left: int, right: int) -> bytes:
    return encode(f"M {int(left)} {int(right)}")


@dataclass
class Hello:
    firmware: str
    protocol: int
    imu: str


@dataclass
class Telemetry:
    ms: int
    accel_mg: tuple[int, int, int]
    gyro_cdps: tuple[int, int, int]  # 0.01 deg/s
    enc: tuple[int, int]
    us_mm: int
    line: int
    batt_mv: int
    flags: int

    @property
    def watchdog_tripped(self) -> bool:
        return bool(self.flags & FLAG_WATCHDOG)

    def body(self) -> str:
        return "T " + " ".join(str(v) for v in (
            self.ms, *self.accel_mg, *self.gyro_cdps, *self.enc, self.us_mm, self.line, self.batt_mv, self.flags,
        ))


def parse(body: str) -> Hello | Telemetry | tuple[str, list[int]]:
    parts = body.split()
    if not parts:
        raise ProtocolError("empty line")
    kind = parts[0]
    try:
        if kind == "I":
            return Hello(parts[1], int(parts[2]), parts[3] if len(parts) > 3 else "none")
        if kind == "T":
            v = [int(p) for p in parts[1:]]
            if len(v) != 13:
                raise ProtocolError(f"T needs 13 fields, got {len(v)}")
            return Telemetry(v[0], (v[1], v[2], v[3]), (v[4], v[5], v[6]), (v[7], v[8]), v[9], v[10], v[11], v[12])
        return kind, [int(p) for p in parts[1:]]
    except (IndexError, ValueError) as e:
        raise ProtocolError(f"bad {kind} line: {body!r}") from e
