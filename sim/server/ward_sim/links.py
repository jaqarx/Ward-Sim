"""Link layer (SPEC.md section 6.4).

Everything above this layer only sees `Link`: connect, send, close, and an
`on_message(msg, payload)` callback that is always invoked on the asyncio loop.

    loopback  in-process VirtualWard
    usb_net   REST + WebSocket to ward-agent over the USB Ethernet gadget
    wifi      the same API over the LAN
    ble       not implemented yet (commands/state only, see spec)
"""

from __future__ import annotations

import asyncio
import json
from abc import ABC, abstractmethod
from typing import Any, Callable

import httpx

from ward_protocol.messages import Message, decode_frame

from .virtual.robot import VirtualWard, VirtualWardConfig
from .virtual.runner import RobotRunner

OnMessage = Callable[[Message, bytes | None], None]

CAPABILITIES = {
    "loopback": {"camera": True, "lidar": True, "audio": True, "log_sync": False},
    "usb_net": {"camera": True, "lidar": True, "audio": True, "log_sync": True},
    "wifi": {"camera": True, "lidar": True, "audio": True, "log_sync": True},
    "ble": {"camera": False, "lidar": False, "audio": False, "log_sync": False},
}


class LinkError(Exception):
    pass


class Link(ABC):
    kind: str = "none"

    def __init__(self) -> None:
        self.on_message: OnMessage = lambda m, p: None
        self.on_disconnect: Callable[[str], None] = lambda reason: None
        self.manifest: dict[str, Any] = {}
        self.connected = False

    @property
    def capabilities(self) -> dict[str, bool]:
        return CAPABILITIES.get(self.kind, {})

    @abstractmethod
    async def connect(self) -> dict[str, Any]: ...

    @abstractmethod
    async def send(self, msg: Message) -> None: ...

    @abstractmethod
    async def close(self) -> None: ...

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "connected": self.connected, "capabilities": self.capabilities}


class LoopbackLink(Link):
    kind = "loopback"

    def __init__(self, config: VirtualWardConfig | None = None) -> None:
        super().__init__()
        self.robot = VirtualWard(config)
        self.runner = RobotRunner(self.robot)
        self._loop: asyncio.AbstractEventLoop | None = None

    async def connect(self) -> dict[str, Any]:
        self._loop = asyncio.get_running_loop()
        loop = self._loop

        def forward(m: Message, p: bytes | None) -> None:
            loop.call_soon_threadsafe(self.on_message, m, p)

        self.runner.add_listener(forward)
        self.runner.start()
        self.manifest = self.robot.manifest().model_dump(mode="json")
        self.connected = True
        return self.manifest

    async def send(self, msg: Message) -> None:
        self.runner.send(msg)

    async def close(self) -> None:
        self.runner.stop()
        self.connected = False

    def world(self) -> dict[str, Any]:
        return self.robot.world.describe()


class WebSocketLink(Link):
    """Talks to anything serving the ward-agent API: the real robot or `ward-sim virtual-robot`."""

    def __init__(self, base_url: str, kind: str = "wifi") -> None:
        super().__init__()
        self.kind = kind
        self.base_url = base_url.rstrip("/")
        if "://" not in self.base_url:
            self.base_url = "http://" + self.base_url
        self.ws_url = self.base_url.replace("http://", "ws://").replace("https://", "wss://") + "/v1/stream"
        self._ws: Any = None
        self._reader: asyncio.Task | None = None

    async def connect(self) -> dict[str, Any]:
        import websockets

        try:
            async with httpx.AsyncClient(timeout=3.0) as c:
                r = await c.get(self.base_url + "/v1/robot")
                r.raise_for_status()
                self.manifest = r.json()
            self._ws = await websockets.connect(self.ws_url, max_size=32 * 1024 * 1024, open_timeout=3)
        except Exception as e:  # noqa: BLE001
            raise LinkError(f"could not reach robot at {self.base_url}: {e}") from e
        self.connected = True
        self._reader = asyncio.create_task(self._read())
        await self.send(Message(kind="hello", data={"client": "ward-sim"}))
        return self.manifest

    async def _read(self) -> None:
        reason = "closed"
        try:
            async for raw in self._ws:
                if isinstance(raw, bytes):
                    header, payload = decode_frame(raw)
                    self.on_message(Message.model_validate(header), payload)
                else:
                    self.on_message(Message.model_validate(json.loads(raw)), None)
        except Exception as e:  # noqa: BLE001
            reason = str(e)
        finally:
            was = self.connected
            self.connected = False
            if was:
                self.on_disconnect(reason)

    async def send(self, msg: Message) -> None:
        if not self._ws or not self.connected:
            raise LinkError("not connected")
        await self._ws.send(msg.to_json())

    async def close(self) -> None:
        self.connected = False
        if self._ws:
            await self._ws.close()
        if self._reader:
            self._reader.cancel()


def make_link(kind: str, url: str | None = None, **virtual: Any) -> Link:
    if kind == "loopback":
        return LoopbackLink(VirtualWardConfig(**virtual))
    if kind in ("usb_net", "wifi"):
        default = "http://10.55.0.1:8765" if kind == "usb_net" else "http://ward.local:8765"
        return WebSocketLink(url or default, kind=kind)
    if kind == "ble":
        raise LinkError("Bluetooth (BLE) link is not implemented yet (milestone M5)")
    raise LinkError(f"unknown link kind {kind!r}")
