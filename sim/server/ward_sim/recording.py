"""Maps protocol messages onto segment topics, shared by live recording and sample generation."""

from __future__ import annotations

from typing import Any, Protocol

from ward_protocol.messages import Message


class _Writer(Protocol):
    def write(self, topic: str, dir: str, data: dict[str, Any] | None, t_ns: int, payload: bytes | None = None) -> None: ...


def record_message(w: _Writer, msg: Message, payload: bytes | None, t_ns: int | None = None) -> None:
    t = t_ns if t_ns is not None else msg.t_ns
    k = msg.kind
    if k in ("telemetry", "event") and msg.topic:
        w.write(msg.topic, "rx", msg.data or {}, t, payload)
    elif k == "command":
        w.write("command", "tx", {"id": msg.id, "name": msg.name, "params": msg.params or {}}, t)
    elif k in ("ack", "result", "progress"):
        d: dict[str, Any] = {"command_id": msg.command_id, "status": msg.status}
        if msg.detail:
            d["detail"] = msg.detail
        if msg.data:
            d["data"] = msg.data
        w.write(k, "rx", d, t)
    elif k == "error":
        w.write("log", "rx", {"level": "error", "msg": msg.detail or "", "source": "robot"}, t)
    # hello / heartbeat / subscribe are link housekeeping: not recorded
