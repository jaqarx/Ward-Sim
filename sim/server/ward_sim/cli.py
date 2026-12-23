"""ward-sim command line.

    ward-sim serve            run the sim server + web UI (http://127.0.0.1:8000)
    ward-sim virtual-robot    run a virtual Ward behind the ward-agent API (for testing network links)
    ward-sim gen-samples      write sample sessions recorded from the virtual Ward
    ward-sim validate PATH    check one segment folder, or every segment under a library
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="ward-sim")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("serve", help="run the sim server and web UI")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8000)
    s.add_argument("--library", default="library", help="segment library folder")
    s.add_argument("--password-file", help="require this password to sign in (also: WARD_SIM_PASSWORD). Use when exposing the server")
    s.add_argument("--proxy", action="store_true", help="behind a reverse proxy/tunnel: trust X-Forwarded-* headers")

    v = sub.add_parser("virtual-robot", help="serve a virtual Ward over the robot API")
    v.add_argument("--host", default="127.0.0.1")
    v.add_argument("--port", type=int, default=8765)
    v.add_argument("--seed", type=int, default=0)
    v.add_argument("--kinematics", default="skid_steer", choices=["skid_steer", "ackermann"])
    v.add_argument("--lidar", action="store_true")

    g = sub.add_parser("gen-samples", help="generate sample sessions with the virtual Ward")
    g.add_argument("--library", default="library")
    g.add_argument("--duration", type=float, default=60.0, help="seconds per session")
    g.add_argument("--sessions", type=int, default=1)
    g.add_argument("--seed", type=int, default=0)
    g.add_argument("--segment-s", type=float, default=30.0)
    g.add_argument("--lidar", action="store_true")
    g.add_argument("--kinematics", default="skid_steer", choices=["skid_steer", "ackermann"])

    c = sub.add_parser("validate", help="validate segment folders")
    c.add_argument("path")
    c.add_argument("--no-checksums", action="store_true")
    c.add_argument("--json", action="store_true")

    a = ap.parse_args(argv)

    if a.cmd == "serve":
        import uvicorn

        from .app import create_app

        import os

        app = create_app(a.library)
        password = os.environ.get("WARD_SIM_PASSWORD") or (Path(a.password_file).expanduser().read_text().strip() if a.password_file else "")
        if password:
            from .auth import PasswordAuth, load_secret

            app = PasswordAuth(app, password, load_secret(Path("~/.config/ward-sim/session.key").expanduser()))
            print("sign-in required (password set)", file=sys.stderr)
        elif a.host not in ("127.0.0.1", "localhost", "::1") or a.proxy:
            print("warning: reachable beyond this machine with no password; anyone who can reach it can drive the robot", file=sys.stderr)
        uvicorn.run(app, host=a.host, port=a.port, log_level="info", proxy_headers=a.proxy, forwarded_allow_ips="127.0.0.1" if a.proxy else None)
        return 0

    if a.cmd == "virtual-robot":
        import uvicorn

        from .robot_server import create_robot_app
        from .virtual.robot import VirtualWardConfig

        cfg = VirtualWardConfig(seed=a.seed, kinematics=a.kinematics, lidar_enabled=a.lidar)
        uvicorn.run(create_robot_app(cfg), host=a.host, port=a.port, log_level="info")
        return 0

    if a.cmd == "gen-samples":
        from .samples import generate_session

        for i in range(a.sessions):
            paths = generate_session(
                a.library, duration_s=a.duration, seed=a.seed + i, lidar=a.lidar,
                segment_s=a.segment_s, kinematics=a.kinematics,
            )
            for p in paths:
                print(p)
        return 0

    if a.cmd == "validate":
        from ward_protocol.reader import validate_segment

        root = Path(a.path)
        targets = [root] if (root / "segment.json").exists() else sorted(p.parent for p in root.rglob("segment.json"))
        if not targets:
            print(f"no segments under {root}", file=sys.stderr)
            return 2
        bad = 0
        reports = []
        for t in targets:
            rep = validate_segment(t, checksums=not a.no_checksums)
            reports.append(rep.as_dict())
            bad += not rep.ok
            if not a.json:
                mark = "ok  " if rep.ok else "FAIL"
                print(f"{mark} {t}")
                for i in rep.issues:
                    print(f"     {i.level}: {i.message}")
        if a.json:
            print(json.dumps(reports, indent=2))
        return 1 if bad else 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
