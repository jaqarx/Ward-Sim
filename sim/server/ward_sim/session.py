"""Live session: one connected robot, any number of browser clients, optional recording."""

from __future__ import annotations

import asyncio
import json
import time
from pathlib import Path
from typing import Any

from pydantic import ValidationError

from ward_protocol import commands as cmdreg
from ward_protocol.messages import Message, encode_frame, next_command_id, now_ns
from ward_protocol.writer import SessionRecorder

from .links import Link, LoopbackLink
from .recording import record_message

# what is forwarded to the browser, and at most how often (Hz); None = always
UI_RATE = {
    "camera": 30.0,
    "lidar": 10.0,
    "odometry": 20.0,
    "range": 10.0,
    "imu": 0.0,  # not shown live
    "controls": 10.0,
}


class UIClient:
    def __init__(self, ws: Any) -> None:
        self.ws = ws
        self.queue: asyncio.Queue[str | bytes] = asyncio.Queue(maxsize=256)
        self.last_sent: dict[str, float] = {}

    def offer(self, item: str | bytes, droppable: bool) -> None:
        if droppable and self.queue.qsize() > 8:
            return  # slow client: drop frames rather than building latency
        try:
            self.queue.put_nowait(item)
        except asyncio.QueueFull:
            pass


class LiveSession:
    def __init__(self, library: Path) -> None:
        self.library = library
        self.link: Link | None = None
        self.manifest: dict[str, Any] = {}
        self.clients: set[UIClient] = set()
        self.recorder: SessionRecorder | None = None
        self.record_segment_s = 30.0
        self.pending: dict[str, dict[str, Any]] = {}
        self.last_state: dict[str, Any] = {}
        self.latency_ms: float | None = None
        self.connected_at: int | None = None
        self.last_error: str | None = None
        self._closing_recorders: set[asyncio.Task] = set()

    # ------------------------------------------------------------------ connection

    async def connect(self, link: Link) -> dict[str, Any]:
        await self.disconnect()
        link.on_message = self._on_message
        link.on_disconnect = self._on_link_lost
        self.manifest = await link.connect()
        self.link = link
        self.connected_at = now_ns()
        self.last_error = None
        self.broadcast_status()
        return self.status()

    async def disconnect(self) -> None:
        await self.stop_recording()
        if self.link:
            try:
                await self.link.close()
            finally:
                self.link = None
                self.manifest = {}
                self.last_state = {}
                self.pending.clear()
        self.broadcast_status()

    def _on_link_lost(self, reason: str) -> None:
        self.last_error = f"link lost: {reason}"
        self._log_ui("error", self.last_error)
        asyncio.get_running_loop().create_task(self.disconnect())

    # ------------------------------------------------------------------ recording

    def start_recording(self, segment_s: float | None = None) -> dict[str, Any]:
        if not self.link:
            raise RuntimeError("no robot connected")
        if self.recorder:
            return self.status()
        self.record_segment_s = segment_s or self.record_segment_s
        robot = self.manifest.get("robot", {})
        self.recorder = SessionRecorder(
            self.library,
            robot_id=robot.get("id", "unknown"),
            recorded_by="virtual" if isinstance(self.link, LoopbackLink) else "sim",
            link=self.link.kind,
            kinematics=self.manifest.get("kinematics", {}).get("type"),
            world=self.manifest.get("world"),
            robot_manifest=self.manifest,
            segment_s=self.record_segment_s,
        )
        self.recorder.write("log", "internal", {"level": "info", "msg": "recording started", "source": "sim"}, now_ns())
        self.broadcast_status()
        return self.status()

    async def stop_recording(self) -> list[str]:
        rec, self.recorder = self.recorder, None
        if not rec:
            return []
        rec.write("log", "internal", {"level": "info", "msg": "recording stopped", "source": "sim"}, now_ns())
        paths = await asyncio.to_thread(rec.close)  # checksums can take a moment
        self.broadcast_status()
        self.broadcast({"type": "library_changed"})
        return [p.name for p in paths]

    # ------------------------------------------------------------------ commands

    async def send_command(self, name: str, params: dict[str, Any] | None) -> dict[str, Any]:
        if not self.link:
            raise RuntimeError("no robot connected")
        if name in cmdreg.REGISTRY:
            try:
                params = cmdreg.validate_params(name, params).model_dump(exclude_none=True)
            except ValidationError as e:
                err = e.errors()[0]
                raise ValueError(f"{'.'.join(map(str, err['loc']))}: {err['msg']}") from e
        elif not any(c.get("name") == name for c in self.manifest.get("commands", [])):
            raise ValueError(f"robot does not support command {name!r}")
        msg = Message(kind="command", id=next_command_id(), name=name, params=params or {}, t_ns=now_ns())
        if name != "teleop":
            self.pending[msg.id] = {"name": name, "sent_ns": msg.t_ns}  # type: ignore[index]
        if self.recorder:
            record_message(self.recorder, msg, None)
        await self.link.send(msg)
        return {"id": msg.id, "name": name, "params": msg.params}

    async def heartbeat(self) -> None:
        if self.link and self.link.connected:
            await self.link.send(Message(kind="heartbeat", t_ns=now_ns()))

    # ------------------------------------------------------------------ messages from robot

    def _on_message(self, msg: Message, payload: bytes | None) -> None:
        if self.recorder:
            try:
                record_message(self.recorder, msg, payload)
            except Exception as e:  # noqa: BLE001 - never let a disk error kill the live link
                self._log_ui("error", f"recording failed: {e}")
                self.recorder = None
        if msg.kind == "ack" and msg.command_id in self.pending:
            p = self.pending.pop(msg.command_id)  # type: ignore[arg-type]
            rtt = (now_ns() - p["sent_ns"]) / 1e6
            self.latency_ms = rtt if self.latency_ms is None else 0.8 * self.latency_ms + 0.2 * rtt
        if msg.topic == "state":
            self.last_state = msg.data or {}
        if msg.kind == "event" and msg.topic == "event/config" and isinstance(self.link, LoopbackLink):
            self.manifest = self.link.robot.manifest().model_dump(mode="json")
            self.broadcast({"type": "manifest", "manifest": self.manifest})
        self._fanout(msg, payload)

    def _fanout(self, msg: Message, payload: bytes | None) -> None:
        if not self.clients:
            return
        group = (msg.topic or "").split("/", 1)[0]
        rate = UI_RATE.get(group)
        if rate == 0.0:
            return
        now = time.monotonic()
        header = msg.model_dump(exclude_none=True)
        header["type"] = "robot"
        item: str | bytes = encode_frame(header, payload) if payload is not None else json.dumps(header)
        for c in list(self.clients):
            if rate is not None:
                last = c.last_sent.get(msg.topic or "", 0.0)
                if now - last < 1.0 / rate:
                    continue
                c.last_sent[msg.topic or ""] = now
            c.offer(item, droppable=payload is not None)

    # ------------------------------------------------------------------ UI plumbing

    def add_client(self, c: UIClient) -> None:
        self.clients.add(c)
        c.offer(json.dumps({"type": "status", "status": self.status()}), droppable=False)
        if self.manifest:
            c.offer(json.dumps({"type": "manifest", "manifest": self.manifest}), droppable=False)

    def remove_client(self, c: UIClient) -> None:
        self.clients.discard(c)

    def broadcast(self, obj: dict[str, Any]) -> None:
        s = json.dumps(obj)
        for c in list(self.clients):
            c.offer(s, droppable=False)

    def broadcast_status(self) -> None:
        self.broadcast({"type": "status", "status": self.status()})

    def _log_ui(self, level: str, msg: str) -> None:
        self.broadcast({"type": "robot", "kind": "event", "topic": "log", "t_ns": now_ns(), "data": {"level": level, "msg": msg, "source": "sim"}})

    def status(self) -> dict[str, Any]:
        rec = self.recorder
        return {
            "connected": bool(self.link and self.link.connected),
            "link": self.link.describe() if self.link else None,
            "robot": self.manifest.get("robot"),
            "manifest_hash": None,
            "recording": bool(rec),
            "recording_segment": rec.current_segment_id if rec else None,
            "recording_session": rec.session_id if rec else None,
            "segment_s": self.record_segment_s,
            "latency_ms": round(self.latency_ms, 1) if self.latency_ms is not None else None,
            "connected_at": self.connected_at,
            "last_error": self.last_error,
            "clients": len(self.clients),
        }
