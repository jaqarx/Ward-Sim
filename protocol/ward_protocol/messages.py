"""Robot Protocol message envelope and binary framing (SPEC.md section 6).

Control messages are JSON. Bulky payloads (JPEG frames, PCD scans, audio)
travel as binary frames: magic + header length + JSON header + raw bytes,
so nothing is ever base64 encoded.
"""

from __future__ import annotations

import itertools
import json
import struct
import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict

PROTOCOL_VERSION = 1
FRAME_MAGIC = b"WRD1"

Kind = Literal[
    "hello",
    "subscribe",
    "command",
    "ack",
    "progress",
    "result",
    "cancel",
    "telemetry",
    "event",
    "heartbeat",
    "error",
]

_ids = itertools.count(1)


def now_ns() -> int:
    return time.time_ns()


def next_command_id(prefix: str = "c") -> str:
    return f"{prefix}-{next(_ids):06d}"


class Message(BaseModel):
    model_config = ConfigDict(extra="allow")

    v: int = PROTOCOL_VERSION
    kind: Kind
    t_ns: int = 0
    id: str | None = None
    # command / cancel
    name: str | None = None
    params: dict[str, Any] | None = None
    # telemetry / event
    topic: str | None = None
    data: dict[str, Any] | None = None
    # ack / result / progress
    command_id: str | None = None
    status: str | None = None
    detail: str | None = None

    def to_json(self) -> str:
        return self.model_dump_json(exclude_none=True)


def encode_frame(header: dict[str, Any], payload: bytes) -> bytes:
    h = json.dumps(header, separators=(",", ":")).encode()
    return FRAME_MAGIC + struct.pack(">I", len(h)) + h + payload


def decode_frame(buf: bytes) -> tuple[dict[str, Any], bytes]:
    if buf[:4] != FRAME_MAGIC:
        raise ValueError("bad frame magic")
    (n,) = struct.unpack(">I", buf[4:8])
    header = json.loads(buf[8 : 8 + n])
    return header, buf[8 + n :]
