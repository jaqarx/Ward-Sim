import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from ward_sim.app import create_app
from ward_sim.auth import PasswordAuth

PW = "correct horse battery"


@pytest.fixture
def client(tmp_path):
    app = PasswordAuth(create_app(tmp_path / "lib"), PW, b"k" * 32)
    with TestClient(app, base_url="https://ward.example") as c:
        yield c


def login(c, pw=PW):
    return c.post("/login", data={"password": pw}, follow_redirects=False)


def test_locked_until_login(client):
    assert client.get("/api/status").status_code == 401
    r = client.get("/", follow_redirects=False)
    assert r.status_code == 303 and r.headers["location"] == "/login"
    assert "Sign in" in client.get("/login").text
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("wss://ward.example/api/live") as ws:
            ws.receive_text()


def test_wrong_then_right_password(client):
    assert login(client, "nope-nope").status_code == 401
    r = login(client)
    assert r.status_code == 303
    assert "Secure" in r.headers["set-cookie"] and "HttpOnly" in r.headers["set-cookie"]
    assert client.get("/api/status").status_code == 200
    with client.websocket_connect("wss://ward.example/api/live", headers={"origin": "https://ward.example"}) as ws:
        assert ws.receive_json()["type"] in ("status", "manifest")


def test_cross_origin_refused(client):
    login(client)
    r = client.post("/api/disconnect", headers={"origin": "https://evil.example"})
    assert r.status_code == 403
    assert client.post("/api/disconnect", headers={"origin": "https://ward.example"}).status_code == 200
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("wss://ward.example/api/live", headers={"origin": "https://evil.example"}) as ws:
            ws.receive_text()


def test_forged_and_expired_tokens(client):
    auth: PasswordAuth = client.app  # type: ignore[assignment]
    assert not auth.valid("123.abc")
    assert not auth.valid("garbage")
    assert auth.valid(auth.make_token())
    old = 1_000_000
    assert not auth.valid(f"{old}.{auth._sign(old)}")


def test_logout(client):
    login(client)
    client.get("/logout")
    assert client.get("/api/status").status_code == 401
