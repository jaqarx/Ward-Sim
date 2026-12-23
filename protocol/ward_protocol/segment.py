"""Log segment schema (format_version 1).

A segment is a folder:

    seg_<UTC start>_<sequence>/
      segment.json      SegmentManifest
      events.jsonl      one Event per line, time ordered
      assets/...        camera frames, point clouds, high-rate streams, logs, config, metrics

See SPEC.md section 8.
"""

from __future__ import annotations

from datetime import datetime, timezone
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

FORMAT = "ward-log"
FORMAT_VERSION = 1

RecordedBy = Literal["robot", "sim", "virtual"]
Quality = Literal["unreviewed", "good", "bad"]
Direction = Literal["rx", "tx", "internal"]


class AssetEntry(BaseModel):
    """One asset (or asset folder) inside a segment."""

    model_config = ConfigDict(extra="allow")

    id: str
    kind: str  # camera | lidar3d | stream | log | config | metrics | outputs | ...
    path: str  # relative to the segment folder; folders end with "/"
    index: str | None = None  # index file inside `path` (for frame-like assets)
    count: int | None = None
    bytes: int | None = None


class SegmentManifest(BaseModel):
    model_config = ConfigDict(extra="allow")

    format: str = FORMAT
    format_version: int = FORMAT_VERSION
    segment_id: str
    session_id: str
    sequence: int
    robot_id: str
    recorded_by: RecordedBy
    link: str = "none"
    kinematics: str | None = None
    world: str | None = None
    start_time_ns: int
    end_time_ns: int | None = None
    duration_s: float | None = None
    previous_segment: str | None = None
    next_segment: str | None = None
    complete: bool = False
    assets: list[AssetEntry] = Field(default_factory=list)
    counts: dict[str, int] = Field(default_factory=dict)
    mode_summary: dict[str, float] = Field(default_factory=dict)
    interventions: int = 0
    collisions: int = 0
    model: dict[str, Any] | None = None
    tags: list[str] = Field(default_factory=list)
    quality: Quality = "unreviewed"
    notes: str = ""
    writer: str = "ward-sim/0.1.0"


class Event(BaseModel):
    """One line of events.jsonl."""

    model_config = ConfigDict(extra="allow")

    t_ns: int
    seq: int
    topic: str
    dir: Direction
    data: dict[str, Any] = Field(default_factory=dict)


def utc_stamp(t_ns: int) -> str:
    """Compact UTC timestamp used in segment/session ids, e.g. 20261222T165700Z."""
    return datetime.fromtimestamp(t_ns / 1e9, tz=timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def utc_date(t_ns: int) -> str:
    return datetime.fromtimestamp(t_ns / 1e9, tz=timezone.utc).strftime("%Y-%m-%d")


def make_segment_id(start_time_ns: int, sequence: int) -> str:
    return f"seg_{utc_stamp(start_time_ns)}_{sequence:04d}"


def make_session_id(start_time_ns: int) -> str:
    return f"ses_{utc_stamp(start_time_ns)}"
