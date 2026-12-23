"""Segment reader, library scanning and validation."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterator

from pydantic import ValidationError

from .segment import FORMAT, FORMAT_VERSION, Event, SegmentManifest
from .writer import sha256_file


class SegmentError(Exception):
    pass


def _iter_jsonl(path: Path) -> Iterator[dict[str, Any]]:
    """Yield JSON objects; tolerate a truncated last line (crash while writing)."""
    if not path.exists():
        return
    with path.open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue


class SegmentReader:
    def __init__(self, path: Path | str) -> None:
        self.path = Path(path)
        mpath = self.path / "segment.json"
        if not mpath.exists():
            raise SegmentError(f"no segment.json in {self.path}")
        try:
            self.manifest = SegmentManifest.model_validate_json(mpath.read_text())
        except ValidationError as e:
            raise SegmentError(f"invalid segment.json: {e}") from e

    @property
    def is_partial(self) -> bool:
        return self.path.name.endswith(".partial") or not self.manifest.complete

    def events(self) -> Iterator[dict[str, Any]]:
        return _iter_jsonl(self.path / "events.jsonl")

    def stream(self, group: str, name: str | None = None) -> list[dict[str, Any]]:
        return list(_iter_jsonl(self.path / "assets" / group / f"{name or group}.jsonl"))

    def frame_index(self, group: str, sensor_id: str) -> list[dict[str, Any]]:
        return list(_iter_jsonl(self.path / "assets" / group / sensor_id / "index.jsonl"))

    def metrics(self) -> dict[str, Any]:
        p = self.path / "assets" / "metrics" / "metrics.json"
        return json.loads(p.read_text()) if p.exists() else {}

    def asset_path(self, rel: str) -> Path:
        """Resolve a path inside the segment; refuses anything that escapes it."""
        root = self.path.resolve()
        p = (root / rel).resolve()
        if not p.is_relative_to(root):
            raise SegmentError("path escapes segment")
        return p

    def update_curation(self, *, tags: list[str] | None = None, quality: str | None = None, notes: str | None = None) -> SegmentManifest:
        m = self.manifest
        if tags is not None:
            m.tags = sorted(set(t.strip() for t in tags if t.strip()))
        if quality is not None:
            m.quality = quality  # type: ignore[assignment]
        if notes is not None:
            m.notes = notes
        self.manifest = SegmentManifest.model_validate(m.model_dump())
        tmp = self.path / "segment.json.tmp"
        tmp.write_text(json.dumps(self.manifest.model_dump(mode="json"), indent=2))
        tmp.replace(self.path / "segment.json")
        return self.manifest


def scan_library(root: Path | str) -> list[SegmentReader]:
    """Find all segments (complete and partial) under a library root, oldest first."""
    root = Path(root)
    out: list[SegmentReader] = []
    if not root.exists():
        return out
    for mpath in root.rglob("segment.json"):
        try:
            out.append(SegmentReader(mpath.parent))
        except SegmentError:
            continue
    out.sort(key=lambda r: (r.manifest.start_time_ns, r.manifest.sequence))
    return out


# --------------------------------------------------------------------------- validation


@dataclass
class Issue:
    level: str  # error | warn
    message: str


@dataclass
class ValidationReport:
    path: str
    issues: list[Issue] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not any(i.level == "error" for i in self.issues)

    def add(self, level: str, msg: str) -> None:
        self.issues.append(Issue(level, msg))

    def as_dict(self) -> dict[str, Any]:
        return {"path": self.path, "ok": self.ok, "issues": [i.__dict__ for i in self.issues]}


def validate_segment(path: Path | str, *, checksums: bool = True) -> ValidationReport:
    path = Path(path)
    rep = ValidationReport(str(path))
    try:
        r = SegmentReader(path)
    except SegmentError as e:
        rep.add("error", str(e))
        return rep
    m = r.manifest
    if m.format != FORMAT:
        rep.add("error", f"format is {m.format!r}, expected {FORMAT!r}")
    if m.format_version > FORMAT_VERSION:
        rep.add("error", f"format_version {m.format_version} is newer than supported {FORMAT_VERSION}")
    if not m.complete:
        rep.add("warn", "segment is not complete (recording was interrupted or is in progress)")
    if m.end_time_ns is not None and m.end_time_ns < m.start_time_ns:
        rep.add("error", "end_time_ns is before start_time_ns")

    # events: valid envelope, seq contiguous, time non-decreasing, refs exist
    last_t = None
    expected_seq = 0
    n = 0
    for raw in r.events():
        n += 1
        try:
            ev = Event.model_validate(raw)
        except ValidationError as e:
            rep.add("error", f"event #{n}: invalid envelope ({e.errors()[0]['msg']})")
            continue
        if ev.seq != expected_seq:
            rep.add("error", f"event seq {ev.seq} where {expected_seq} expected")
            expected_seq = ev.seq
        expected_seq += 1
        if last_t is not None and ev.t_ns < last_t:
            rep.add("warn", f"event seq {ev.seq} goes back in time")
        last_t = ev.t_ns
        ref = ev.data.get("ref")
        if ref:
            try:
                if not r.asset_path(ref).exists():
                    rep.add("error", f"event seq {ev.seq} references missing file {ref}")
            except SegmentError:
                rep.add("error", f"event seq {ev.seq} has unsafe ref {ref}")
    if n == 0:
        rep.add("warn", "events.jsonl is empty or missing")

    # assets
    for a in m.assets:
        try:
            p = r.asset_path(a.path)
        except SegmentError:
            rep.add("error", f"asset {a.id} has unsafe path")
            continue
        if not p.exists():
            rep.add("error", f"asset {a.id} missing: {a.path}")
            continue
        if a.index:
            idx = list(_iter_jsonl(p / a.index))
            if a.count is not None and len(idx) != a.count:
                rep.add("error", f"asset {a.id}: index has {len(idx)} entries, manifest says {a.count}")
            for e in idx:
                if not (p / e.get("file", "")).exists():
                    rep.add("error", f"asset {a.id}: missing frame {e.get('file')}")
                    break

    if checksums and m.complete:
        cpath = path / "assets" / "checksums.txt"
        if not cpath.exists():
            rep.add("warn", "no checksums.txt")
        else:
            for line in cpath.read_text().splitlines():
                if not line.strip():
                    continue
                digest, rel = line.split("  ", 1)
                fp = path / rel
                if not fp.exists():
                    rep.add("error", f"checksummed file missing: {rel}")
                elif sha256_file(fp) != digest:
                    rep.add("error", f"checksum mismatch: {rel}")
    return rep
