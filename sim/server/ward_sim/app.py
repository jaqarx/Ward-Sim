"""Ward Sim server: REST + WebSocket API for the web UI, and the static UI itself."""

from __future__ import annotations

import asyncio
import contextlib
import itertools
import json
import shutil
import time
from pathlib import Path
from typing import Any

from fastapi import Body, FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from ward_protocol.reader import SegmentError, SegmentReader, scan_library, validate_segment

from .links import LinkError, LoopbackLink, make_link
from .samples import generate_session
from .session import LiveSession, UIClient

WEB_DIST = Path(__file__).resolve().parents[2] / "web" / "dist"


class ConnectRequest(BaseModel):
    link: str = "loopback"
    url: str | None = None
    seed: int = 0
    kinematics: str = "skid_steer"
    lidar: bool = False


class CommandRequest(BaseModel):
    name: str
    params: dict[str, Any] = Field(default_factory=dict)


class RecordRequest(BaseModel):
    enabled: bool
    segment_s: float | None = Field(None, ge=5, le=300)


class CurationRequest(BaseModel):
    tags: list[str] | None = None
    quality: str | None = Field(None, pattern="^(unreviewed|good|bad)$")
    notes: str | None = None


class SampleRequest(BaseModel):
    duration_s: float = Field(60.0, ge=5, le=600)
    seed: int = 0
    lidar: bool = False
    segment_s: float = Field(30.0, ge=5, le=300)
    kinematics: str = Field("skid_steer", pattern="^(skid_steer|ackermann)$")


def _summary(r: SegmentReader) -> dict[str, Any]:
    m = r.manifest
    return {
        "segment_id": m.segment_id,
        "session_id": m.session_id,
        "sequence": m.sequence,
        "robot_id": m.robot_id,
        "recorded_by": m.recorded_by,
        "link": m.link,
        "kinematics": m.kinematics,
        "world": m.world,
        "start_time_ns": m.start_time_ns,
        "duration_s": m.duration_s,
        "complete": m.complete,
        "partial": r.is_partial,
        "counts": m.counts,
        "collisions": m.collisions,
        "interventions": m.interventions,
        "mode_summary": m.mode_summary,
        "tags": m.tags,
        "quality": m.quality,
        "notes": m.notes,
        "previous_segment": m.previous_segment,
        "next_segment": m.next_segment,
        "bytes": sum(a.bytes or 0 for a in m.assets),
    }


def _downsample(rows: list[dict[str, Any]], hz: float) -> list[dict[str, Any]]:
    out, last = [], None
    step = int(1e9 / hz)
    for r in rows:
        t = r.get("t_ns", 0)
        if last is None or t - last >= step:
            out.append(r)
            last = t
    return out


def create_app(library: Path | str = "library", web_dist: Path | None = None) -> FastAPI:
    library = Path(library).resolve()
    library.mkdir(parents=True, exist_ok=True)
    live = LiveSession(library)
    jobs: dict[str, dict[str, Any]] = {}
    job_ids = itertools.count(1)

    @contextlib.asynccontextmanager
    async def lifespan(_: FastAPI):
        yield
        await live.disconnect()

    app = FastAPI(title="Ward Sim", lifespan=lifespan)
    app.state.live = live
    app.state.library = library

    def find(segment_id: str) -> SegmentReader:
        if "/" in segment_id or ".." in segment_id:
            raise HTTPException(400, "bad segment id")
        for p in library.rglob(segment_id):
            if p.is_dir() and (p / "segment.json").exists():
                return SegmentReader(p)
        for p in library.rglob(segment_id + ".partial"):
            if (p / "segment.json").exists():
                return SegmentReader(p)
        raise HTTPException(404, f"segment {segment_id} not found")

    # ------------------------------------------------------------------ live

    @app.get("/api/status")
    def status() -> dict:
        return live.status()

    @app.post("/api/connect")
    async def connect(req: ConnectRequest) -> dict:
        try:
            link = make_link(req.link, req.url, seed=req.seed, kinematics=req.kinematics, lidar_enabled=req.lidar) if req.link == "loopback" else make_link(req.link, req.url)
            return await live.connect(link)
        except LinkError as e:
            raise HTTPException(502, str(e)) from e

    @app.post("/api/disconnect")
    async def disconnect() -> dict:
        await live.disconnect()
        return live.status()

    @app.get("/api/robot")
    def robot() -> dict:
        if not live.manifest:
            raise HTTPException(404, "no robot connected")
        return live.manifest

    @app.get("/api/robot/world")
    def world() -> dict:
        if isinstance(live.link, LoopbackLink):
            return live.link.world()
        raise HTTPException(404, "ground-truth world is only available for the virtual robot")

    @app.post("/api/command")
    async def command(req: CommandRequest) -> dict:
        try:
            return await live.send_command(req.name, req.params)
        except ValueError as e:
            raise HTTPException(422, str(e)) from e
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e

    @app.post("/api/record")
    async def record(req: RecordRequest) -> dict:
        if req.enabled:
            try:
                return live.start_recording(req.segment_s)
            except RuntimeError as e:
                raise HTTPException(409, str(e)) from e
        closed = await live.stop_recording()
        return {**live.status(), "closed_segments": closed}

    @app.websocket("/api/live")
    async def live_ws(ws: WebSocket) -> None:
        await ws.accept()
        client = UIClient(ws)
        live.add_client(client)

        async def sender() -> None:
            while True:
                item = await client.queue.get()
                if isinstance(item, bytes):
                    await ws.send_bytes(item)
                else:
                    await ws.send_text(item)

        task = asyncio.create_task(sender())
        try:
            while True:
                msg = json.loads(await ws.receive_text())
                t = msg.get("type")
                if t == "heartbeat":
                    await live.heartbeat()
                elif t == "command":
                    try:
                        res = await live.send_command(msg["name"], msg.get("params") or {})
                        if msg.get("name") != "teleop":
                            client.offer(json.dumps({"type": "sent", **res}), droppable=False)
                    except (ValueError, RuntimeError) as e:
                        client.offer(json.dumps({"type": "command_error", "name": msg.get("name"), "detail": str(e)}), droppable=False)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            live.remove_client(client)
            task.cancel()

    # ------------------------------------------------------------------ library

    @app.get("/api/library")
    def list_library(
        robot: str | None = None,
        source: str | None = None,
        quality: str | None = None,
        tag: str | None = None,
    ) -> dict:
        items = []
        for r in scan_library(library):
            s = _summary(r)
            if robot and s["robot_id"] != robot:
                continue
            if source and s["recorded_by"] != source:
                continue
            if quality and s["quality"] != quality:
                continue
            if tag and tag not in s["tags"]:
                continue
            items.append(s)
        items.reverse()  # newest first
        return {"library": str(library), "segments": items}

    @app.get("/api/segments/{segment_id}")
    def get_segment(segment_id: str) -> dict:
        r = find(segment_id)
        return {**_summary(r), "manifest": r.manifest.model_dump(mode="json"), "metrics": r.metrics()}

    @app.patch("/api/segments/{segment_id}")
    def curate(segment_id: str, req: CurationRequest) -> dict:
        r = find(segment_id)
        r.update_curation(tags=req.tags, quality=req.quality, notes=req.notes)
        return _summary(r)

    @app.delete("/api/segments/{segment_id}")
    def delete_segment(segment_id: str) -> dict:
        r = find(segment_id)
        if live.recorder and live.recorder.current_segment_id == segment_id:
            raise HTTPException(409, "segment is being recorded")
        shutil.rmtree(r.path)
        return {"deleted": segment_id}

    @app.get("/api/segments/{segment_id}/validate")
    def validate(segment_id: str) -> dict:
        return validate_segment(find(segment_id).path).as_dict()

    @app.get("/api/segments/{segment_id}/timeline")
    def timeline(segment_id: str, odom_hz: float = Query(25.0, gt=0, le=200)) -> dict:
        r = find(segment_id)
        events = list(r.events())
        return {
            **_summary(r),
            "manifest": r.manifest.model_dump(mode="json"),
            "metrics": r.metrics(),
            "events": events,
            "odometry": _downsample(r.stream("odometry", "odom"), odom_hz),
            "controls": _downsample(r.stream("controls", "controls"), 20.0),
        }

    @app.get("/api/segments/{segment_id}/assets/{rel:path}")
    def asset(segment_id: str, rel: str) -> FileResponse:
        r = find(segment_id)
        try:
            p = r.asset_path(rel)
        except SegmentError as e:
            raise HTTPException(400, str(e)) from e
        if not p.is_file():
            raise HTTPException(404, "asset not found")
        return FileResponse(p, headers={"Cache-Control": "public, max-age=31536000, immutable"} if r.manifest.complete else None)

    # ------------------------------------------------------------------ sample generation (background jobs)

    @app.post("/api/samples")
    async def samples(req: SampleRequest) -> dict:
        jid = f"job-{next(job_ids)}"
        jobs[jid] = {"id": jid, "kind": "samples", "status": "running", "started": time.time(), "request": req.model_dump()}

        async def run() -> None:
            try:
                paths = await asyncio.to_thread(
                    generate_session, library, duration_s=req.duration_s, seed=req.seed,
                    lidar=req.lidar, segment_s=req.segment_s, kinematics=req.kinematics,
                )
                jobs[jid].update(status="done", segments=[p.name for p in paths])
            except Exception as e:  # noqa: BLE001
                jobs[jid].update(status="error", error=str(e))
            jobs[jid]["finished"] = time.time()
            live.broadcast({"type": "library_changed"})

        asyncio.create_task(run())
        return jobs[jid]

    @app.get("/api/jobs/{job_id}")
    def job(job_id: str) -> dict:
        if job_id not in jobs:
            raise HTTPException(404, "no such job")
        return jobs[job_id]

    # ------------------------------------------------------------------ UI

    dist = web_dist or WEB_DIST
    if (dist / "index.html").exists():
        app.mount("/assets", StaticFiles(directory=dist / "assets"), name="ui-assets")

        @app.get("/{path:path}", include_in_schema=False)
        def spa(path: str) -> FileResponse:
            f = (dist / path).resolve()
            if path and f.is_file() and f.is_relative_to(dist.resolve()):
                return FileResponse(f)
            return FileResponse(dist / "index.html")
    else:

        @app.get("/", include_in_schema=False)
        def no_ui() -> HTMLResponse:
            return HTMLResponse(
                "<h1>Ward Sim</h1><p>The web UI is not built yet. Run <code>scripts/build-web.sh</code>, "
                "or use the dev server (<code>scripts/dev-web.sh</code>) on port 5173.</p>"
            )

    return app
