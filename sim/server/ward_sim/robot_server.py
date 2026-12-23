"""Serve a robot over the ward-agent API (SPEC.md section 6.2).

`ward-sim virtual-robot` runs the virtual Ward behind this API, so the sim's
network link can be tested exactly as it will talk to the real robot.
ward-agent on the Pi will expose the same endpoints.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

from ward_protocol.messages import Message, encode_frame

from .virtual.robot import VirtualWard, VirtualWardConfig
from .virtual.runner import RobotRunner


def create_robot_app(config: VirtualWardConfig | None = None) -> FastAPI:
    robot = VirtualWard(config)
    runner = RobotRunner(robot)
    started = time.time()

    @contextlib.asynccontextmanager
    async def lifespan(_: FastAPI):
        runner.start()
        yield
        runner.stop()

    app = FastAPI(title="Ward robot API (virtual)", lifespan=lifespan)

    @app.get("/v1/robot")
    def get_robot() -> dict:
        return robot.manifest().model_dump(mode="json")

    @app.get("/v1/health")
    def health() -> dict:
        return {
            "battery_v": round(robot.battery_v, 2),
            "cpu_temp_c": 48.0,
            "uptime_s": round(time.time() - started, 1),
            "mode": robot.mode,
            "estop": robot.estop,
        }

    @app.get("/v1/segments")
    def segments() -> list:
        return []  # the virtual robot does not log on board

    @app.websocket("/v1/stream")
    async def stream(ws: WebSocket) -> None:
        await ws.accept()
        loop = asyncio.get_running_loop()
        q: asyncio.Queue = asyncio.Queue(maxsize=512)

        def listener(m: Message, p: bytes | None) -> None:
            item = encode_frame(m.model_dump(exclude_none=True), p) if p is not None else m.to_json()

            def put() -> None:
                if p is not None and q.qsize() > 32:
                    return  # drop frames for slow clients
                if not q.full():
                    q.put_nowait(item)

            loop.call_soon_threadsafe(put)

        runner.add_listener(listener)

        async def sender() -> None:
            while True:
                item = await q.get()
                if isinstance(item, bytes):
                    await ws.send_bytes(item)
                else:
                    await ws.send_text(item)

        task = asyncio.create_task(sender())
        try:
            while True:
                raw = await ws.receive_text()
                runner.send(Message.model_validate(json.loads(raw)))
        except WebSocketDisconnect:
            pass
        finally:
            runner.remove_listener(listener)
            task.cancel()

    return app
