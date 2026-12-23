"""Segment writer and session recorder (SPEC.md section 8).

Everything goes through one call, `write(topic, dir, data, t_ns, payload)`,
and is routed by topic:

    camera/<id>  + payload (JPEG)  -> assets/camera/<id>/NNNNNN.jpg + index.jsonl + event ref
    lidar/<id>   + payload (PCD)   -> assets/lidar/<id>/NNNNNN.pcd  + index.jsonl + event ref
    imu/*, odometry/*, controls/*  -> assets/<group>/<name>.jsonl  (high-rate streams)
    log                            -> events.jsonl + assets/logs/<source>.log
    anything else                  -> events.jsonl

While open, the folder is named `<segment_id>.partial` and segment.json has
complete=false, so a crash leaves a readable partial segment.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import time
from collections import Counter
from pathlib import Path
from typing import Any

from .segment import (
    AssetEntry,
    SegmentManifest,
    make_segment_id,
    make_session_id,
    utc_date,
)

STREAM_GROUPS = ("imu", "odometry", "controls")
FRAME_GROUPS = {"camera": ".jpg", "lidar": ".pcd"}
FLUSH_INTERVAL_S = 1.0


def _dump(obj: Any) -> str:
    return json.dumps(obj, separators=(",", ":"), allow_nan=False)


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2))
    os.replace(tmp, path)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class _Metrics:
    """Running summary that ends up in assets/metrics/metrics.json and the manifest."""

    def __init__(self) -> None:
        self.counts: Counter[str] = Counter()
        self.distance_m = 0.0
        self.max_speed = 0.0
        self.speed_sum = 0.0
        self.speed_n = 0
        self._last_xy: tuple[float, float] | None = None
        self.mode_s: Counter[str] = Counter()
        self._last_state: tuple[int, str] | None = None
        self.collisions = 0
        self.interventions = 0
        self.frame_times: dict[str, list[int]] = {}
        self.warnings = 0
        self.errors = 0

    def observe(self, topic: str, t_ns: int, data: dict[str, Any]) -> None:
        group = topic.split("/", 1)[0]
        self.counts[group] += 1
        if group == "odometry":
            x, y = data.get("x"), data.get("y")
            if x is not None and y is not None:
                if self._last_xy is not None:
                    self.distance_m += math.hypot(x - self._last_xy[0], y - self._last_xy[1])
                self._last_xy = (x, y)
            v = abs(float(data.get("v", 0.0)))
            self.max_speed = max(self.max_speed, v)
            self.speed_sum += v
            self.speed_n += 1
        elif topic == "state":
            mode = data.get("mode")
            if self._last_state is not None:
                last_t, last_mode = self._last_state
                self.mode_s[last_mode] += max(0, t_ns - last_t) / 1e9
            if mode:
                self._last_state = (t_ns, mode)
        elif topic == "event/collision":
            self.collisions += 1
        elif topic == "event/intervention":
            self.interventions += 1
        elif topic == "log":
            level = data.get("level")
            if level == "warn":
                self.warnings += 1
            elif level == "error":
                self.errors += 1
        if group in FRAME_GROUPS:
            self.frame_times.setdefault(topic, []).append(t_ns)

    def summary(self, duration_s: float) -> dict[str, Any]:
        sensors = {}
        for topic, ts in self.frame_times.items():
            gaps = [(b - a) / 1e9 for a, b in zip(ts, ts[1:])]
            med = sorted(gaps)[len(gaps) // 2] if gaps else 0.0
            sensors[topic] = {
                "frames": len(ts),
                "fps": round(len(ts) / duration_s, 2) if duration_s > 0 else 0.0,
                "max_gap_s": round(max(gaps), 3) if gaps else 0.0,
                "dropped_estimate": sum(int(g / med) - 1 for g in gaps if med > 0 and g > 1.5 * med),
            }
        return {
            "duration_s": round(duration_s, 3),
            "counts": dict(self.counts),
            "distance_m": round(self.distance_m, 3),
            "max_speed_mps": round(self.max_speed, 3),
            "avg_speed_mps": round(self.speed_sum / self.speed_n, 3) if self.speed_n else 0.0,
            "mode_s": {k: round(v, 2) for k, v in self.mode_s.items()},
            "collisions": self.collisions,
            "interventions": self.interventions,
            "warnings": self.warnings,
            "errors": self.errors,
            "sensors": sensors,
        }


class SegmentWriter:
    def __init__(
        self,
        library: Path | str,
        *,
        robot_id: str,
        session_id: str,
        sequence: int,
        start_time_ns: int,
        recorded_by: str,
        link: str = "none",
        kinematics: str | None = None,
        world: str | None = None,
        robot_manifest: dict[str, Any] | None = None,
        previous_segment: str | None = None,
        log_source: str = "sim",
    ) -> None:
        self.segment_id = make_segment_id(start_time_ns, sequence)
        self.final_dir = Path(library) / robot_id / utc_date(start_time_ns) / self.segment_id
        self.dir = self.final_dir.with_name(self.segment_id + ".partial")
        self.dir.mkdir(parents=True, exist_ok=False)
        (self.dir / "assets").mkdir()
        self.robot_manifest = robot_manifest or {}
        self.log_source = log_source
        self.manifest = SegmentManifest(
            segment_id=self.segment_id,
            session_id=session_id,
            sequence=sequence,
            robot_id=robot_id,
            recorded_by=recorded_by,  # type: ignore[arg-type]
            link=link,
            kinematics=kinematics,
            world=world,
            start_time_ns=start_time_ns,
            previous_segment=previous_segment,
            complete=False,
        )
        self.start_time_ns = start_time_ns
        self.last_t_ns = start_time_ns
        self._seq = 0
        self._events = (self.dir / "events.jsonl").open("w")
        self._streams: dict[str, Any] = {}
        self._indexes: dict[str, Any] = {}
        self._frame_counters: Counter[str] = Counter()
        self._logs: dict[str, Any] = {}
        self._metrics = _Metrics()
        self._last_flush = time.monotonic()
        self.closed = False
        self._write_manifest()

    # ------------------------------------------------------------------ writing

    def write(
        self,
        topic: str,
        dir: str,
        data: dict[str, Any] | None,
        t_ns: int,
        payload: bytes | None = None,
    ) -> None:
        if self.closed:
            raise RuntimeError("segment is closed")
        data = dict(data or {})
        self.last_t_ns = max(self.last_t_ns, t_ns)
        self._metrics.observe(topic, t_ns, data)
        group, _, name = topic.partition("/")

        if group in FRAME_GROUPS and payload is not None:
            sensor_id = name or group
            rel = self._write_frame(group, sensor_id, t_ns, payload, data)
            self._event(t_ns, topic, dir, {**data, "ref": rel})
        elif group in STREAM_GROUPS:
            f = self._stream(group, name or group)
            f.write(_dump({"t_ns": t_ns, **data}) + "\n")
        else:
            if topic == "log":
                src = data.get("source", self.log_source)
                lf = self._log_file(src)
                lf.write(f"{t_ns} {data.get('level', 'info').upper():5s} {data.get('msg', '')}\n")
            self._event(t_ns, topic, dir, data)
        self._maybe_flush()

    def _event(self, t_ns: int, topic: str, dir: str, data: dict[str, Any]) -> None:
        self._events.write(_dump({"t_ns": t_ns, "seq": self._seq, "topic": topic, "dir": dir, "data": data}) + "\n")
        self._seq += 1

    def _write_frame(self, group: str, sensor_id: str, t_ns: int, payload: bytes, meta: dict[str, Any]) -> str:
        key = f"{group}/{sensor_id}"
        folder = self.dir / "assets" / group / sensor_id
        if key not in self._indexes:
            folder.mkdir(parents=True, exist_ok=True)
            self._indexes[key] = (folder / "index.jsonl").open("w")
        n = self._frame_counters[key]
        self._frame_counters[key] += 1
        fname = f"{n:06d}{FRAME_GROUPS[group]}"
        (folder / fname).write_bytes(payload)
        self._indexes[key].write(_dump({"t_ns": t_ns, "file": fname, "bytes": len(payload), **meta}) + "\n")
        return f"assets/{group}/{sensor_id}/{fname}"

    def _stream(self, group: str, name: str):
        key = f"{group}/{name}"
        if key not in self._streams:
            folder = self.dir / "assets" / group
            folder.mkdir(parents=True, exist_ok=True)
            self._streams[key] = (folder / f"{name}.jsonl").open("w")
        return self._streams[key]

    def _log_file(self, source: str):
        if source not in self._logs:
            folder = self.dir / "assets" / "logs"
            folder.mkdir(parents=True, exist_ok=True)
            self._logs[source] = (folder / f"{source}.log").open("a")
        return self._logs[source]

    def _maybe_flush(self) -> None:
        now = time.monotonic()
        if now - self._last_flush >= FLUSH_INTERVAL_S:
            self.flush()
            self._last_flush = now

    def flush(self) -> None:
        for f in [self._events, *self._streams.values(), *self._indexes.values(), *self._logs.values()]:
            f.flush()

    def _write_manifest(self) -> None:
        _atomic_write_json(self.dir / "segment.json", self.manifest.model_dump(mode="json"))

    # ------------------------------------------------------------------ closing

    def close(self, end_time_ns: int | None = None, next_segment: str | None = None) -> Path:
        if self.closed:
            return self.final_dir
        self.closed = True
        for f in [self._events, *self._streams.values(), *self._indexes.values(), *self._logs.values()]:
            f.close()

        end = end_time_ns if end_time_ns is not None else self.last_t_ns
        duration_s = max(0.0, (end - self.start_time_ns) / 1e9)
        metrics = self._metrics.summary(duration_s)

        cfg = self.dir / "assets" / "config"
        cfg.mkdir(parents=True, exist_ok=True)
        (cfg / "robot_manifest.json").write_text(json.dumps(self.robot_manifest, indent=2))
        sensors = {s.get("id"): s.get("config", {}) for s in self.robot_manifest.get("sensors", [])}
        (cfg / "sensors.json").write_text(json.dumps(sensors, indent=2))
        met = self.dir / "assets" / "metrics"
        met.mkdir(parents=True, exist_ok=True)
        (met / "metrics.json").write_text(json.dumps(metrics, indent=2))

        m = self.manifest
        m.end_time_ns = end
        m.duration_s = round(duration_s, 3)
        m.next_segment = next_segment
        m.counts = dict(metrics["counts"])
        m.mode_summary = metrics["mode_s"]
        m.collisions = metrics["collisions"]
        m.interventions = metrics["interventions"]
        m.assets = self._asset_entries()
        m.complete = True

        self._write_checksums()
        self._write_manifest()
        os.replace(self.dir, self.final_dir)
        self.dir = self.final_dir
        return self.final_dir

    def _asset_entries(self) -> list[AssetEntry]:
        out: list[AssetEntry] = []
        assets = self.dir / "assets"
        for key in sorted(self._indexes):
            group, sensor_id = key.split("/", 1)
            folder = assets / group / sensor_id
            files = [p for p in folder.iterdir() if p.name != "index.jsonl"]
            out.append(
                AssetEntry(
                    id=sensor_id,
                    kind="camera" if group == "camera" else "lidar3d",
                    path=f"assets/{group}/{sensor_id}/",
                    index="index.jsonl",
                    count=len(files),
                    bytes=sum(p.stat().st_size for p in files),
                )
            )
        for key in sorted(self._streams):
            group, name = key.split("/", 1)
            p = assets / group / f"{name}.jsonl"
            out.append(AssetEntry(id=key, kind="stream", path=f"assets/{group}/{name}.jsonl", bytes=p.stat().st_size))
        for src in sorted(self._logs):
            out.append(AssetEntry(id=f"log_{src}", kind="log", path=f"assets/logs/{src}.log"))
        out.append(AssetEntry(id="config", kind="config", path="assets/config/"))
        out.append(AssetEntry(id="metrics", kind="metrics", path="assets/metrics/metrics.json"))
        return out

    def _write_checksums(self) -> None:
        lines = []
        for p in sorted(self.dir.rglob("*")):
            if p.is_file() and p.name not in ("segment.json", "checksums.txt"):
                lines.append(f"{sha256_file(p)}  {p.relative_to(self.dir).as_posix()}")
        (self.dir / "assets" / "checksums.txt").write_text("\n".join(lines) + "\n")


class SessionRecorder:
    """Splits a continuous recording into ~segment_s long, linked segments.

    Rollover happens at the next camera frame after the limit (so a segment
    starts on a frame), or at any message once the limit is exceeded by more
    than `grace_s` (for robots without a camera).
    """

    def __init__(
        self,
        library: Path | str,
        *,
        robot_id: str,
        recorded_by: str,
        link: str = "none",
        kinematics: str | None = None,
        world: str | None = None,
        robot_manifest: dict[str, Any] | None = None,
        segment_s: float = 30.0,
        grace_s: float = 1.0,
        start_time_ns: int | None = None,
        log_source: str = "sim",
    ) -> None:
        self.library = Path(library)
        self.kw = dict(
            robot_id=robot_id,
            recorded_by=recorded_by,
            link=link,
            kinematics=kinematics,
            world=world,
            robot_manifest=robot_manifest,
            log_source=log_source,
        )
        self.segment_s = segment_s
        self.grace_s = grace_s
        self.start_time_ns = start_time_ns
        self.session_id: str | None = None
        self.writer: SegmentWriter | None = None
        self.sequence = 0
        self.closed_segments: list[Path] = []

    @property
    def current_segment_id(self) -> str | None:
        return self.writer.segment_id if self.writer else None

    def _open(self, t_ns: int, previous: str | None) -> None:
        if self.session_id is None:
            self.session_id = make_session_id(self.start_time_ns or t_ns)
        self.writer = SegmentWriter(
            self.library,
            session_id=self.session_id,
            sequence=self.sequence,
            start_time_ns=t_ns,
            previous_segment=previous,
            **self.kw,  # type: ignore[arg-type]
        )
        self.sequence += 1

    def write(self, topic: str, dir: str, data: dict[str, Any] | None, t_ns: int, payload: bytes | None = None) -> None:
        if self.writer is None:
            self._open(t_ns, None)
        assert self.writer is not None
        elapsed = (t_ns - self.writer.start_time_ns) / 1e9
        is_frame = topic.startswith("camera/") and payload is not None
        if (elapsed >= self.segment_s and is_frame) or elapsed >= self.segment_s + self.grace_s:
            prev = self.writer
            next_id = make_segment_id(t_ns, self.sequence)
            self.closed_segments.append(prev.close(end_time_ns=t_ns, next_segment=next_id))
            self._open(t_ns, prev.segment_id)
        self.writer.write(topic, dir, data, t_ns, payload)

    def close(self, end_time_ns: int | None = None) -> list[Path]:
        if self.writer is not None and not self.writer.closed:
            self.closed_segments.append(self.writer.close(end_time_ns=end_time_ns))
        return self.closed_segments
