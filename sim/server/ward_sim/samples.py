"""Generate sample log sessions with the virtual Ward, faster than real time.

A simple "wander" driver stands in for a human with a remote: it cruises,
turns away when the ultrasonic range gets short, and backs up after a bump.
Its teleop commands are recorded exactly like a human's would be, so the
output looks like a real manual-driving session.
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from ward_protocol.messages import Message, next_command_id
from ward_protocol.writer import SessionRecorder

from .recording import record_message
from .virtual.robot import VirtualWard, VirtualWardConfig


class WanderDriver:
    def __init__(self, rng: np.random.Generator) -> None:
        self.rng = rng
        self.state = "cruise"
        self.turn_dir = 1.0
        self.until = 0.0
        self.curve = 0.0

    def __call__(self, t: float, range_m: float, bump: bool) -> tuple[float, float]:
        if bump and self.state != "backup":
            self.state, self.until = "backup", t + 0.8
            self.turn_dir = float(self.rng.choice([-1.0, 1.0]))
        if self.state == "backup":
            if t < self.until:
                return -0.15, 0.6 * self.turn_dir
            self.state, self.until = "turn", t + float(self.rng.uniform(0.6, 1.4))
        if self.state == "turn":
            if t < self.until or range_m < 1.0:
                return 0.05, 1.6 * self.turn_dir
            self.state = "cruise"
        if range_m < 0.7:
            self.state, self.turn_dir = "turn", float(self.rng.choice([-1.0, 1.0]))
            self.until = t + float(self.rng.uniform(0.5, 1.2))
            return 0.05, 1.6 * self.turn_dir
        self.curve = float(np.clip(self.curve + self.rng.normal(0, 0.08), -0.6, 0.6))
        speed = 0.35 if range_m > 1.5 else 0.22
        return speed, self.curve


def generate_session(
    library: Path | str,
    *,
    duration_s: float = 60.0,
    seed: int = 0,
    lidar: bool = False,
    segment_s: float = 30.0,
    kinematics: str = "skid_steer",
    camera: dict | None = None,
) -> list[Path]:
    cfg = VirtualWardConfig(seed=seed, kinematics=kinematics, lidar_enabled=lidar)
    if camera:
        cfg.camera.update(camera)
    robot = VirtualWard(cfg)
    manifest = robot.manifest().model_dump(mode="json")
    t0 = time.time_ns() - int(duration_s * 1e9)
    rec = SessionRecorder(
        library,
        robot_id=cfg.robot_id,
        recorded_by="virtual",
        link="loopback",
        kinematics=kinematics,
        world=robot.world.name,
        robot_manifest=manifest,
        segment_s=segment_s,
        start_time_ns=t0,
    )
    robot.sink = lambda m, p: record_message(rec, m, p)

    def send(name: str | None, t_ns: int, kind: str = "command", **params) -> None:
        m = Message(kind=kind, id=next_command_id("gen") if kind == "command" else None, name=name, params=params or None, t_ns=t_ns)  # type: ignore[arg-type]
        if kind == "command":
            record_message(rec, m, None)
        robot.handle(m, t_ns)

    rng = np.random.default_rng(seed + 1000)
    driver = WanderDriver(rng)
    dt = 0.02
    steps = int(duration_s / dt)
    send(None, t0, kind="heartbeat")
    send("set_mode", t0, mode="manual")
    send("eyes", t0, color="#7FD4FF", brightness=0.8, pattern="solid", which="both")
    for i in range(steps):
        t_ns = t0 + int(i * dt * 1e9)
        t = i * dt
        if i % 10 == 0:
            send(None, t_ns, kind="heartbeat")
        if i % 3 == 0:  # ~17 Hz teleop stream
            lin, ang = driver(t, robot.range_m, robot.bump)
            send("teleop", t_ns, linear=round(lin, 3), angular=round(ang, 3))
        if i and i % int(12 / dt) == 0:
            send("ears", t_ns, pose=str(rng.choice(["happy", "neutral", "sad"])))
        robot.step(dt, t_ns)
    end = t0 + int(steps * dt * 1e9)
    # finish on the last step's clock: one more step would land exactly on a
    # segment boundary and leave a near-empty trailing segment
    send("set_mode", end, mode="idle")
    return rec.close(end)
