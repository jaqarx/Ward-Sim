import json
import os

import numpy as np
import pytest

from ward_protocol.pcd import POINT_DTYPE, decode_pcd, encode_pcd
from ward_protocol.reader import SegmentError, SegmentReader, scan_library, validate_segment
from ward_protocol.writer import SegmentWriter, SessionRecorder

T0 = 1_800_000_000_000_000_000
S = 1_000_000_000


def test_pcd_roundtrip_keeps_both_returns():
    p = np.zeros(5, dtype=POINT_DTYPE)
    p["x"] = [1, 2, 3, 4, 5]
    p["depth"] = [1.5, 2, 3, 4, 5]
    p["return_id"] = [0, 1, 0, 1, 0]
    p["ring"] = [0, 1, 2, 3, 15]
    p["t_offset_ns"] = [0, 10, 20, 30, 4_000_000_000]
    q = decode_pcd(encode_pcd(p))
    assert q.dtype.names == POINT_DTYPE.names
    for n in POINT_DTYPE.names:
        np.testing.assert_array_equal(p[n], q[n])


def test_pcd_ascii_decoding():
    text = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 3\n4 5 6\n"
    q = decode_pcd(text)
    assert q["z"].tolist() == [3.0, 6.0]


def _writer(tmp_path, **kw):
    return SegmentWriter(tmp_path, robot_id="ward-test", session_id="ses_x", sequence=0, start_time_ns=T0, recorded_by="virtual", robot_manifest={"sensors": [{"id": "cam_front", "config": {"fps": 15}}]}, **kw)


def test_write_read_validate(tmp_path):
    w = _writer(tmp_path)
    assert w.dir.name.endswith(".partial")
    for i in range(3):
        w.write("camera/cam_front", "rx", {"width": 4}, T0 + i * S // 15, b"\xff\xd8jpeg")
    w.write("odometry/odom", "rx", {"x": 0.0, "y": 0.0, "v": 0.1}, T0)
    w.write("odometry/odom", "rx", {"x": 3.0, "y": 4.0, "v": 0.2}, T0 + S)
    w.write("state", "rx", {"mode": "manual"}, T0)
    w.write("state", "rx", {"mode": "manual"}, T0 + 2 * S)
    w.write("command", "tx", {"name": "ping"}, T0 + S)
    w.write("event/collision", "rx", {}, T0 + S)
    w.write("log", "rx", {"level": "warn", "msg": "hello", "source": "ward-agent"}, T0 + S)
    final = w.close(T0 + 2 * S)

    assert not final.name.endswith(".partial") and final.exists()
    r = SegmentReader(final)
    m = r.manifest
    assert m.complete and m.duration_s == 2.0 and m.collisions == 1
    assert m.counts["camera"] == 3 and m.mode_summary["manual"] == 2.0
    assert r.metrics()["distance_m"] == 5.0
    cams = [e for e in r.events() if e["topic"] == "camera/cam_front"]
    assert cams[0]["data"]["ref"] == "assets/camera/cam_front/000000.jpg"
    assert len(r.frame_index("camera", "cam_front")) == 3
    assert (final / "assets/logs/ward-agent.log").read_text().count("hello") == 1
    rep = validate_segment(final)
    assert rep.ok, rep.as_dict()


def test_validation_catches_tampering(tmp_path):
    w = _writer(tmp_path)
    w.write("camera/cam_front", "rx", {}, T0, b"abc")
    final = w.close(T0 + S)
    (final / "assets/camera/cam_front/000000.jpg").write_bytes(b"xyz")
    rep = validate_segment(final)
    assert not rep.ok and any("checksum mismatch" in i.message for i in rep.issues)


def test_partial_segment_is_readable_after_crash(tmp_path):
    w = _writer(tmp_path)
    w.write("state", "rx", {"mode": "idle"}, T0)
    w.flush()
    with open(w.dir / "events.jsonl", "a") as f:
        f.write('{"t_ns": 12, "seq"')  # torn write
    r = SegmentReader(w.dir)
    assert r.is_partial and len(list(r.events())) == 1
    rep = validate_segment(w.dir)
    assert rep.ok and any("not complete" in i.message for i in rep.issues)
    assert len(scan_library(tmp_path)) == 1


def test_asset_path_cannot_escape(tmp_path):
    w = _writer(tmp_path)
    final = w.close(T0)
    with pytest.raises(SegmentError):
        SegmentReader(final).asset_path("../../../../etc/passwd")


def test_session_rollover_links_segments(tmp_path):
    rec = SessionRecorder(tmp_path, robot_id="ward-test", recorded_by="virtual", segment_s=1.0)
    for i in range(int(3.2 * 15)):
        t = T0 + i * S // 15
        rec.write("camera/cam_front", "rx", {}, t, b"jpg")
        rec.write("state", "rx", {"mode": "manual"}, t)
    paths = rec.close(T0 + int(3.2 * S))
    ms = [SegmentReader(p).manifest for p in paths]
    assert len(ms) == 4
    assert [m.sequence for m in ms] == [0, 1, 2, 3]
    assert ms[0].previous_segment is None and ms[-1].next_segment is None
    for a, b in zip(ms, ms[1:]):
        assert a.next_segment == b.segment_id and b.previous_segment == a.segment_id
        assert a.session_id == b.session_id
    # each new segment starts on a camera frame
    for p in paths[1:]:
        first = next(SegmentReader(p).events())
        assert first["topic"] == "camera/cam_front"
    assert all(validate_segment(p).ok for p in paths)


def test_curation_does_not_break_checksums(tmp_path):
    w = _writer(tmp_path)
    final = w.close(T0)
    r = SegmentReader(final)
    r.update_curation(tags=["hallway", " ", "hallway"], quality="good", notes="nice")
    r2 = SegmentReader(final)
    assert r2.manifest.tags == ["hallway"] and r2.manifest.quality == "good"
    assert validate_segment(final).ok
