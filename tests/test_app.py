import json
import socket
import threading
import time

import pytest
import uvicorn
from fastapi.testclient import TestClient

from ward_protocol.messages import decode_frame
from ward_protocol.reader import validate_segment
from ward_sim.app import create_app
from ward_sim.robot_server import create_robot_app
from ward_sim.virtual.robot import VirtualWardConfig


@pytest.fixture
def client(tmp_path):
    app = create_app(tmp_path / "library", web_dist=tmp_path / "no-ui")
    with TestClient(app) as c:
        yield c


def _recv_until(ws, pred, limit=500):
    for _ in range(limit):
        msg = ws.receive()
        if msg.get("bytes") is not None:
            header, payload = decode_frame(msg["bytes"])
            item = {**header, "_payload": payload}
        else:
            item = json.loads(msg["text"])
        if pred(item):
            return item
    raise AssertionError("message not received")


def test_live_loopback_command_record_and_replay(client):
    assert client.get("/api/status").json()["connected"] is False
    r = client.post("/api/connect", json={"link": "loopback", "seed": 2})
    assert r.status_code == 200 and r.json()["connected"]
    man = client.get("/api/robot").json()
    assert {c["name"] for c in man["commands"]} >= {"drive", "teleop", "estop", "eyes"}

    with client.websocket_connect("/api/live") as ws:
        _recv_until(ws, lambda m: m.get("type") == "status")
        assert client.post("/api/record", json={"enabled": True, "segment_s": 5}).json()["recording"]
        ws.send_text(json.dumps({"type": "heartbeat"}))
        ws.send_text(json.dumps({"type": "command", "name": "set_mode", "params": {"mode": "manual"}}))
        sent = _recv_until(ws, lambda m: m.get("type") == "sent")
        ack = _recv_until(ws, lambda m: m.get("kind") == "ack" and m.get("command_id") == sent["id"])
        assert ack["status"] == "ok"
        frame = _recv_until(ws, lambda m: m.get("topic") == "camera/cam_front")
        assert frame["_payload"][:2] == b"\xff\xd8"
        ws.send_text(json.dumps({"type": "command", "name": "drive", "params": {"linear": 99}}))
        err = _recv_until(ws, lambda m: m.get("type") == "command_error")
        assert "linear" in err["detail"]
        time.sleep(0.5)
        closed = client.post("/api/record", json={"enabled": False}).json()["closed_segments"]
    assert len(closed) == 1

    lib = client.get("/api/library").json()["segments"]
    assert len(lib) == 1 and lib[0]["recorded_by"] == "virtual" and lib[0]["counts"]["camera"] > 0
    seg = lib[0]["segment_id"]
    tl = client.get(f"/api/segments/{seg}/timeline").json()
    topics = {e["topic"] for e in tl["events"]}
    assert {"command", "ack", "camera/cam_front", "state"} <= topics
    ref = next(e["data"]["ref"] for e in tl["events"] if e["topic"] == "camera/cam_front")
    img = client.get(f"/api/segments/{seg}/assets/{ref}")
    assert img.status_code == 200 and img.content[:2] == b"\xff\xd8"
    assert client.get(f"/api/segments/{seg}/validate").json()["ok"]
    assert client.get(f"/api/segments/{seg}/assets/..%2F..%2F..%2Fetc%2Fpasswd").status_code in (400, 404)

    up = client.patch(f"/api/segments/{seg}", json={"tags": ["test"], "quality": "good"}).json()
    assert up["tags"] == ["test"] and up["quality"] == "good"
    client.post("/api/disconnect")
    assert client.get("/api/status").json()["connected"] is False


def test_sample_job(client):
    job = client.post("/api/samples", json={"duration_s": 6, "segment_s": 5, "seed": 1}).json()
    for _ in range(200):
        j = client.get(f"/api/jobs/{job['id']}").json()
        if j["status"] != "running":
            break
        time.sleep(0.1)
    assert j["status"] == "done", j
    assert len(j["segments"]) == 2
    segs = client.get("/api/library").json()["segments"]
    assert all(s["complete"] for s in segs)


def test_ble_not_implemented_and_bad_url(client):
    assert client.post("/api/connect", json={"link": "ble"}).status_code == 502
    assert client.post("/api/connect", json={"link": "wifi", "url": "http://127.0.0.1:1"}).status_code == 502


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def test_websocket_link_to_robot_api(client, tmp_path):
    port = _free_port()
    robot_app = create_robot_app(VirtualWardConfig(seed=4, camera={"width": 64, "height": 48, "fps": 5, "quality": 50, "enabled": True}))
    server = uvicorn.Server(uvicorn.Config(robot_app, host="127.0.0.1", port=port, log_level="warning"))
    th = threading.Thread(target=server.run, daemon=True)
    th.start()
    for _ in range(100):
        if server.started:
            break
        time.sleep(0.05)
    try:
        r = client.post("/api/connect", json={"link": "wifi", "url": f"http://127.0.0.1:{port}"})
        assert r.status_code == 200, r.text
        assert r.json()["link"]["kind"] == "wifi"
        with client.websocket_connect("/api/live") as ws:
            ws.send_text(json.dumps({"type": "command", "name": "ping", "params": {}}))
            sent = _recv_until(ws, lambda m: m.get("type") == "sent")
            res = _recv_until(ws, lambda m: m.get("kind") == "result" and m.get("command_id") == sent["id"])
            assert "robot_t_ns" in res["data"]
            cam = _recv_until(ws, lambda m: m.get("topic") == "camera/cam_front")
            assert cam["_payload"][:2] == b"\xff\xd8"
        client.post("/api/disconnect")
    finally:
        server.should_exit = True
        th.join(timeout=5)
