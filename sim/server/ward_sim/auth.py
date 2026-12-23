"""Optional password login for the sim server, for when it is reachable from the internet.

Enabled by `ward-sim serve --password-file PATH` (or WARD_SIM_PASSWORD).
Without a password the server behaves exactly as before (localhost use).

  * one shared password; a signed session cookie (HttpOnly, SameSite=Lax,
    Secure behind https), valid 30 days
  * pure ASGI middleware, so WebSockets (/api/live) are covered too
  * requests that change state, and WebSocket upgrades, must come from the
    same origin (blocks cross-site requests riding on the cookie)
  * failed logins are slowed down and limited per client address
"""

from __future__ import annotations

import hashlib
import hmac
import html
import secrets
import time
from pathlib import Path
from urllib.parse import parse_qs

COOKIE = "ward_session"
MAX_AGE_S = 30 * 24 * 3600
OPEN_PATHS = {"/login", "/logout", "/favicon.ico"}
MAX_FAILS = 10  # per address per 15 minutes


def load_secret(path: Path) -> bytes:
    """Cookie signing key, kept on disk so sessions survive restarts."""
    if path.exists():
        return bytes.fromhex(path.read_text().strip())
    path.parent.mkdir(parents=True, exist_ok=True)
    key = secrets.token_bytes(32)
    path.write_text(key.hex())
    path.chmod(0o600)
    return key


class PasswordAuth:
    def __init__(self, app, password: str, secret: bytes) -> None:
        if len(password) < 8:
            raise ValueError("password must be at least 8 characters")
        self.app = app
        self.pw_digest = hashlib.sha256(password.encode()).digest()
        self.secret = secret
        self.fails: dict[str, list[float]] = {}

    # ------------------------------------------------------------------ tokens

    def _sign(self, issued: int) -> str:
        return hmac.new(self.secret, f"ward-session:{issued}".encode(), hashlib.sha256).hexdigest()

    def make_token(self) -> str:
        issued = int(time.time())
        return f"{issued}.{self._sign(issued)}"

    def valid(self, token: str | None) -> bool:
        if not token or "." not in token:
            return False
        issued_s, sig = token.split(".", 1)
        try:
            issued = int(issued_s)
        except ValueError:
            return False
        if time.time() - issued > MAX_AGE_S:
            return False
        return hmac.compare_digest(sig, self._sign(issued))

    def check_password(self, pw: str) -> bool:
        return hmac.compare_digest(hashlib.sha256(pw.encode()).digest(), self.pw_digest)

    # ------------------------------------------------------------------ ASGI

    async def __call__(self, scope, receive, send) -> None:
        if scope["type"] not in ("http", "websocket"):
            return await self.app(scope, receive, send)
        headers = {k.decode("latin-1"): v.decode("latin-1") for k, v in scope.get("headers", [])}
        path = scope.get("path", "/")
        authed = self.valid(_cookie(headers.get("cookie", ""), COOKIE))

        if scope["type"] == "websocket":
            if not authed or not _same_origin(headers):
                await receive()  # websocket.connect
                await send({"type": "websocket.close", "code": 4401})
                return
            return await self.app(scope, receive, send)

        method = scope.get("method", "GET")
        if path == "/login":
            if method == "POST":
                return await self._login(scope, receive, send, headers)
            return await _html(send, 200, _login_page())
        if path == "/logout":
            return await _redirect(send, "/login", clear=True)
        if not authed:
            if path.startswith("/api/"):
                return await _json(send, 401, b'{"detail":"login required"}')
            return await _redirect(send, "/login")
        if method not in ("GET", "HEAD", "OPTIONS") and not _same_origin(headers):
            return await _json(send, 403, b'{"detail":"cross-origin request refused"}')
        return await self.app(scope, receive, send)

    async def _login(self, scope, receive, send, headers) -> None:
        body = b""
        while True:
            msg = await receive()
            body += msg.get("body", b"")
            if not msg.get("more_body") or len(body) > 4096:
                break
        ip = headers.get("cf-connecting-ip") or (scope.get("client") or ("?",))[0]
        now = time.time()
        recent = [t for t in self.fails.get(ip, []) if now - t < 900]
        self.fails[ip] = recent
        if len(recent) >= MAX_FAILS:
            return await _html(send, 429, _login_page("Too many attempts. Try again in 15 minutes."))
        pw = parse_qs(body.decode("utf-8", "replace")).get("password", [""])[0]
        if not self.check_password(pw):
            recent.append(now)
            import asyncio

            await asyncio.sleep(1.0)
            return await _html(send, 401, _login_page("Wrong password."))
        secure = headers.get("x-forwarded-proto") == "https" or scope.get("scheme") == "https"
        cookie = f"{COOKIE}={self.make_token()}; Path=/; Max-Age={MAX_AGE_S}; HttpOnly; SameSite=Lax" + ("; Secure" if secure else "")
        await send({"type": "http.response.start", "status": 303, "headers": [(b"location", b"/"), (b"set-cookie", cookie.encode())]})
        await send({"type": "http.response.body", "body": b""})


# ---------------------------------------------------------------------- helpers


def _cookie(header: str, name: str) -> str | None:
    for part in header.split(";"):
        k, _, v = part.strip().partition("=")
        if k == name:
            return v
    return None


def _same_origin(headers: dict[str, str]) -> bool:
    origin = headers.get("origin")
    if not origin:
        return True  # non-browser clients (curl, scripts) send no Origin
    host = headers.get("x-forwarded-host") or headers.get("host", "")
    return origin.split("://", 1)[-1] == host


async def _json(send, status: int, body: bytes) -> None:
    await send({"type": "http.response.start", "status": status, "headers": [(b"content-type", b"application/json")]})
    await send({"type": "http.response.body", "body": body})


async def _html(send, status: int, page: str) -> None:
    await send({"type": "http.response.start", "status": status, "headers": [
        (b"content-type", b"text/html; charset=utf-8"), (b"cache-control", b"no-store"),
    ]})
    await send({"type": "http.response.body", "body": page.encode()})


async def _redirect(send, to: str, clear: bool = False) -> None:
    headers = [(b"location", to.encode())]
    if clear:
        headers.append((b"set-cookie", f"{COOKIE}=; Path=/; Max-Age=0; HttpOnly; SameSite=Lax".encode()))
    await send({"type": "http.response.start", "status": 303, "headers": headers})
    await send({"type": "http.response.body", "body": b""})


def _login_page(error: str = "") -> str:
    err = f'<p class="err">{html.escape(error)}</p>' if error else ""
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Ward Sim · Sign in</title>
<style>
:root{{color-scheme:light dark;--bg:#fafafa;--card:#fff;--fg:#111;--muted:#6b6b6b;--line:#e6e6e6}}
@media (prefers-color-scheme:dark){{:root{{--bg:#0e0e0f;--card:#161618;--fg:#f2f2f2;--muted:#9a9a9a;--line:#2a2a2d}}}}
*{{box-sizing:border-box}}body{{margin:0;min-height:100vh;display:grid;place-items:center;background:var(--bg);color:var(--fg);
font:15px/1.5 Inter,system-ui,-apple-system,sans-serif}}
form{{width:320px;padding:32px;background:var(--card);border:1px solid var(--line);border-radius:16px}}
h1{{font-size:20px;font-weight:600;margin:0 0 4px}}p{{margin:0 0 20px;color:var(--muted)}}
input{{width:100%;padding:10px 12px;border:1px solid var(--line);border-radius:10px;background:transparent;color:inherit;font:inherit}}
button{{width:100%;margin-top:12px;padding:10px;border:0;border-radius:999px;background:var(--fg);color:var(--bg);font:inherit;font-weight:500;cursor:pointer}}
.err{{color:#d14343;margin:12px 0 0}}
</style></head><body><form method="post" action="/login">
<h1>Ward Sim</h1><p>Sign in to continue.</p>
<input type="password" name="password" placeholder="Password" autocomplete="current-password" autofocus required>
<button type="submit">Sign in</button>{err}</form></body></html>"""
