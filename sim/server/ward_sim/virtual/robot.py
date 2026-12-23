"""Virtual Ward: speaks the same Robot Protocol as the real ward-agent.

The core is synchronous and step-driven: `step(dt, t_ns)` advances physics
and emits telemetry through `sink`. A real-time runner (links/loopback.py,
robot_server.py) calls it on a timer; the sample generator calls it as fast
as possible with simulated timestamps.

Safety behaviour mirrors what ward-agent must do (SPEC.md section 10.4):
  * no heartbeat for 500 ms  -> motion target forced to zero
  * estop latches until reset_estop, rejects motion
  * idle mode rejects motion
  * teleop during autonomous mode = intervention -> back to manual
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
from pydantic import ValidationError

from ward_protocol import commands as cmdreg
from ward_protocol.messages import Message
from ward_protocol.pcd import encode_pcd
from ward_protocol.robot_manifest import (
    ActuatorSpec,
    Kinematics,
    RobotInfo,
    RobotManifest,
    SensorSpec,
)

from .sensors import encode_jpeg, lidar_scan, render_camera, ultrasonic
from .world import World, make_room

Sink = Callable[[Message, bytes | None], None]

HEARTBEAT_TIMEOUT_NS = 500_000_000
TELEOP_HOLD_NS = 300_000_000
ROBOT_RADIUS = 0.13
EARS = {"happy": (0, 180), "neutral": (50, 130), "sad": (180, 0)}  # (left, right) deg, from jaqarx/Ward
MOTION_COMMANDS = {"drive", "teleop"}


@dataclass
class _Action:
    command_id: str
    name: str
    done_ns: int


@dataclass
class _Rate:
    hz: float
    next_ns: int = 0

    def due(self, t_ns: int) -> bool:
        if self.hz <= 0:
            return False
        if t_ns >= self.next_ns:
            period = int(1e9 / self.hz)
            # stay on the grid; don't burst after a stall
            self.next_ns = max(self.next_ns + period, t_ns - period + 1) if self.next_ns else t_ns + period
            return True
        return False


@dataclass
class VirtualWardConfig:
    robot_id: str = "ward-virtual"
    seed: int = 0
    kinematics: str = "skid_steer"  # or "ackermann"
    camera: dict[str, Any] = field(
        default_factory=lambda: {"width": 640, "height": 360, "fps": 15, "quality": 80, "hfov_deg": 66.0, "enabled": True}
    )
    lidar_enabled: bool = False
    lidar_hz: float = 10.0


class VirtualWard:
    def __init__(self, config: VirtualWardConfig | None = None, world: World | None = None) -> None:
        self.cfg = config or VirtualWardConfig()
        self.world = world or make_room(self.cfg.seed)
        self.rng = np.random.default_rng(self.cfg.seed)
        self.sink: Sink = lambda m, p: None

        sx, sy, syaw = self.world.spawn
        self.x, self.y, self.yaw = sx, sy, syaw
        self.v = 0.0
        self.w = 0.0
        self.target = (0.0, 0.0)
        self.target_until_ns = 0
        self.mode = "idle"
        self.estop = False
        self.head = {"pan_deg": 90.0, "tilt_deg": 130.0}
        self.ears = "neutral"
        self.eyes = {"color": "#FFFFFF", "brightness": 1.0, "pattern": "solid", "which": "both"}
        self.battery_v = 8.2
        self.bump = False
        self._in_contact = False
        self.last_hb_ns = 0
        self._hb_lost_reported = True
        self.range_m = 4.0
        self.actions: list[_Action] = []
        # odometry estimate (encoders + gyro), drifts from ground truth
        self.ox, self.oy, self.oyaw = sx, sy, syaw
        self.gyro_bias = float(self.rng.normal(0, 0.004))
        self.ticks = [0, 0]
        self.ticks_per_m = 1200.0
        self.track_m = 0.16
        self.wheelbase_m = 0.17

        self.kin = Kinematics(
            type=self.cfg.kinematics,  # type: ignore[arg-type]
            wheelbase_m=self.wheelbase_m,
            track_m=self.track_m,
            max_speed_mps=0.5,
            max_yaw_rate_rps=2.5,
            max_steer_rad=0.45 if self.cfg.kinematics == "ackermann" else None,
        )
        self.camera_cfg = dict(self.cfg.camera)
        self.lidar_cfg = {"enabled": self.cfg.lidar_enabled, "rate_hz": self.cfg.lidar_hz, "rings": 16, "returns": 2}
        self.rates = {
            "camera": _Rate(self.camera_cfg["fps"] if self.camera_cfg.get("enabled", True) else 0),
            "lidar": _Rate(self.lidar_cfg["rate_hz"] if self.lidar_cfg["enabled"] else 0),
            "imu": _Rate(50),
            "odometry": _Rate(50),
            "controls": _Rate(50),
            "range": _Rate(20),
            "state": _Rate(10),
        }

    # ------------------------------------------------------------------ manifest

    def manifest(self) -> RobotManifest:
        return RobotManifest(
            robot=RobotInfo(
                id=self.cfg.robot_id,
                name="Ward (virtual)",
                kind="rabbit",
                agent_version="virtual-0.1.0",
                hardware="sim",
            ),
            kinematics=self.kin,
            sensors=[
                SensorSpec(id="cam_front", type="camera", model="virtual-rpi-camera-module-3", mount="head", config=self.camera_cfg),
                SensorSpec(id="us_front", type="range", model="virtual-hc-sr04", mount="base", config={"rate_hz": 20, "max_m": 4.0}),
                SensorSpec(id="imu", type="imu", model="virtual-mpu6050", config={"rate_hz": 50}),
                SensorSpec(id="wheel_enc", type="encoder", config={"ticks_per_m": self.ticks_per_m}),
                SensorSpec(id="lidar_top", type="lidar3d", model="virtual-16ring", enabled=self.lidar_cfg["enabled"], config=self.lidar_cfg),
            ],
            actuators=[
                ActuatorSpec(id="drive", type=self.cfg.kinematics),
                ActuatorSpec(id="head", type="pan_tilt", neutral_deg={"pan": 90, "tilt": 130}),
                ActuatorSpec(id="ears", type="servo_pair", poses=list(EARS)),
                ActuatorSpec(id="eyes", type="lights", count=2, color="rgb"),
                ActuatorSpec(id="speaker", type="speaker", sounds=["chirp", "purr", "alert"]),
            ],
            behaviors=[],
            commands=cmdreg.specs(cmdreg.WARD_COMMANDS),
            telemetry=["state", "camera/cam_front", "range/us_front", "imu/imu", "odometry/odom", "controls/controls", "lidar/lidar_top"],
            links=["loopback", "usb_net", "wifi"],
            world=self.world.name,
        )

    # ------------------------------------------------------------------ messages in

    def handle(self, msg: Message, t_ns: int) -> None:
        if msg.kind == "heartbeat":
            self.last_hb_ns = t_ns
            if self._hb_lost_reported:
                self._hb_lost_reported = False
            return
        if msg.kind == "hello":
            self.sink(Message(kind="hello", t_ns=t_ns, data={"manifest_hash": self.manifest().hash(), "robot_t_ns": t_ns}), None)
            return
        if msg.kind == "cancel":
            self.actions = [a for a in self.actions if a.command_id != msg.command_id]
            self._result(msg.command_id or "", "cancelled", t_ns)
            return
        if msg.kind != "command" or not msg.name:
            return
        cid = msg.id or "?"
        try:
            p = cmdreg.validate_params(msg.name, msg.params)
        except cmdreg.UnknownCommand:
            return self._ack(cid, "rejected", t_ns, f"unknown command {msg.name!r}")
        except ValidationError as e:
            err = e.errors()[0]
            return self._ack(cid, "rejected", t_ns, f"{'.'.join(map(str, err['loc']))}: {err['msg']}")

        name = msg.name
        if name == "estop":
            self.estop = True
            self.target = (0.0, 0.0)
            self.actions.clear()
            self._set_mode("idle", t_ns, reason="estop")
            self._event("event/estop", {"active": True}, t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "reset_estop":
            self.estop = False
            self._event("event/estop", {"active": False}, t_ns)
            return self._ack(cid, "ok", t_ns)
        if self.estop and name not in ("ping", "configure", "eyes", "ears"):
            return self._ack(cid, "rejected", t_ns, "estop active: send reset_estop first")

        if name == "ping":
            self._ack(cid, "ok", t_ns)
            return self._result(cid, "done", t_ns, {"robot_t_ns": t_ns})
        if name == "stop":
            self.target = (0.0, 0.0)
            self.target_until_ns = 0
            self.actions.clear()
            return self._ack(cid, "ok", t_ns)
        if name == "set_mode":
            self._set_mode(p.mode, t_ns, reason="command")  # type: ignore[attr-defined]
            if p.mode in ("shadow", "autonomous"):  # type: ignore[attr-defined]
                self.head = {"pan_deg": 90.0, "tilt_deg": 130.0}
            return self._ack(cid, "ok", t_ns)
        if name in MOTION_COMMANDS:
            if self.mode == "idle":
                return self._ack(cid, "rejected", t_ns, "robot is idle: set_mode manual first")
            if t_ns - self.last_hb_ns > HEARTBEAT_TIMEOUT_NS:
                return self._ack(cid, "rejected", t_ns, "no heartbeat from controller")
            if self.mode == "autonomous":
                self._event("event/intervention", {"by": name, "previous_mode": "autonomous"}, t_ns)
                self._set_mode("manual", t_ns, reason="intervention")
            self.target = (float(p.linear), float(p.angular))  # type: ignore[attr-defined]
            hold = TELEOP_HOLD_NS if name == "teleop" else int(p.duration_ms) * 1_000_000  # type: ignore[attr-defined]
            self.target_until_ns = t_ns + hold
            if name == "teleop":
                return  # streams are not acked individually (too chatty); errors still are
            return self._ack(cid, "ok", t_ns)
        if name == "head":
            if self.mode in ("shadow", "autonomous"):
                return self._ack(cid, "rejected", t_ns, f"head is locked forward in {self.mode} mode")
            if p.preset:  # type: ignore[attr-defined]
                self.head = {"pan_deg": 90.0, "tilt_deg": 130.0}
            if p.pan_deg is not None:  # type: ignore[attr-defined]
                self.head["pan_deg"] = float(p.pan_deg)  # type: ignore[attr-defined]
            if p.tilt_deg is not None:  # type: ignore[attr-defined]
                self.head["tilt_deg"] = float(p.tilt_deg)  # type: ignore[attr-defined]
            return self._ack(cid, "ok", t_ns)
        if name == "ears":
            self.ears = p.pose  # type: ignore[attr-defined]
            return self._ack(cid, "ok", t_ns)
        if name == "eyes":
            self.eyes = p.model_dump()
            return self._ack(cid, "ok", t_ns)
        if name == "play_sound":
            self._ack(cid, "ok", t_ns)
            self.actions.append(_Action(cid, name, t_ns + 800_000_000))
            return self._log("info", f"playing sound {p.asset!r} at volume {p.volume:.2f}", t_ns)  # type: ignore[attr-defined]
        if name == "configure":
            return self._configure(cid, p.target, p.config, t_ns)  # type: ignore[attr-defined]
        if name == "record":
            return self._ack(cid, "ok", t_ns, "virtual robot does not log on board; use sim recording")
        return self._ack(cid, "rejected", t_ns, f"{name} not supported by this robot")

    def _configure(self, cid: str, target: str, cfg: dict[str, Any], t_ns: int) -> None:
        if target == "cam_front":
            allowed = {"width", "height", "fps", "quality", "hfov_deg", "enabled"}
            bad = set(cfg) - allowed
            if bad:
                return self._ack(cid, "rejected", t_ns, f"unknown camera settings: {sorted(bad)}")
            new = {**self.camera_cfg, **cfg}
            if not (64 <= int(new["width"]) <= 1920 and 48 <= int(new["height"]) <= 1080 and 0 < float(new["fps"]) <= 30):
                return self._ack(cid, "rejected", t_ns, "camera width 64-1920, height 48-1080, fps 1-30")
            new["width"], new["height"] = int(new["width"]), int(new["height"])
            self.camera_cfg = new
            self.rates["camera"] = _Rate(float(new["fps"]) if new.get("enabled", True) else 0)
        elif target == "lidar_top":
            bad = set(cfg) - {"enabled", "rate_hz"}
            if bad:
                return self._ack(cid, "rejected", t_ns, f"unknown lidar settings: {sorted(bad)}")
            self.lidar_cfg = {**self.lidar_cfg, **cfg}
            self.rates["lidar"] = _Rate(float(self.lidar_cfg["rate_hz"]) if self.lidar_cfg["enabled"] else 0)
        else:
            return self._ack(cid, "rejected", t_ns, f"unknown target {target!r}")
        self._event("event/config", {"target": target, "config": cfg, "manifest_hash": self.manifest().hash()}, t_ns)
        return self._ack(cid, "ok", t_ns)

    # ------------------------------------------------------------------ physics + sensors

    def step(self, dt: float, t_ns: int) -> None:
        # --- safety gates
        hb_ok = t_ns - self.last_hb_ns <= HEARTBEAT_TIMEOUT_NS
        if not hb_ok and not self._hb_lost_reported:
            self._hb_lost_reported = True
            if abs(self.v) > 0.01 or self.mode != "idle":
                self._log("warn", "heartbeat lost: stopping motors", t_ns)
        lin, ang = self.target
        if t_ns > self.target_until_ns or self.estop or self.mode == "idle" or not hb_ok:
            lin, ang = 0.0, 0.0
        lin = float(np.clip(lin, -self.kin.max_speed_mps, self.kin.max_speed_mps))
        ang = float(np.clip(ang, -self.kin.max_yaw_rate_rps, self.kin.max_yaw_rate_rps))
        if self.kin.type == "ackermann":
            if abs(lin) < 0.02:
                ang = 0.0
            else:
                max_w = abs(lin) * math.tan(self.kin.max_steer_rad or 0.45) / self.wheelbase_m
                ang = float(np.clip(ang, -max_w, max_w))

        # --- first-order actuator response
        a_max, alpha_max = 1.2, 10.0
        v_prev = self.v
        self.v += float(np.clip(lin - self.v, -a_max * dt, a_max * dt))
        self.w += float(np.clip(ang - self.w, -alpha_max * dt, alpha_max * dt))
        slip = 0.85 if self.kin.type == "skid_steer" else 0.98  # skid-steer scrubs when turning
        w_true = self.w * slip

        # --- integrate + collide
        nyaw = self.yaw + w_true * dt
        nx = self.x + self.v * math.cos(self.yaw + w_true * dt / 2) * dt
        ny = self.y + self.v * math.sin(self.yaw + w_true * dt / 2) * dt
        if self.world.clearance(nx, ny) < ROBOT_RADIUS:
            if not self._in_contact:  # one event per contact, not one per step
                self._event("event/collision", {"x": round(self.x, 3), "y": round(self.y, 3), "speed": round(self.v, 3), "source": "bump"}, t_ns)
                self._log("warn", f"collision at {self.v:.2f} m/s", t_ns)
            self._in_contact = True
            self.bump = True
            self.v = 0.0
            nx, ny = self.x, self.y
        else:
            clearance = self.world.clearance(nx, ny)
            self.bump = clearance < ROBOT_RADIUS + 0.01
            if clearance > ROBOT_RADIUS + 0.03:
                self._in_contact = False
        moved = math.hypot(nx - self.x, ny - self.y) * (1 if self.v >= 0 else -1)
        self.x, self.y, self.yaw = nx, ny, (nyaw + math.pi) % (2 * math.pi) - math.pi

        # --- encoders + gyro -> odometry estimate
        vl = self.v - self.w * self.track_m / 2
        vr = self.v + self.w * self.track_m / 2
        self.ticks[0] += int(round(vl * dt * self.ticks_per_m * (1 + self.rng.normal(0, 0.01))))
        self.ticks[1] += int(round(vr * dt * self.ticks_per_m * (1 + self.rng.normal(0, 0.01))))
        gyro_z = w_true + self.gyro_bias + float(self.rng.normal(0, 0.01))
        v_enc = (vl + vr) / 2 if moved != 0 or abs(self.v) > 0 else 0.0
        if self.bump and self.v == 0:
            v_enc = 0.0
        self.oyaw += gyro_z * dt
        self.ox += v_enc * math.cos(self.oyaw) * dt
        self.oy += v_enc * math.sin(self.oyaw) * dt

        self.battery_v = max(6.6, self.battery_v - dt * (0.00004 + 0.0004 * abs(self.v)))
        self.actions_done(t_ns)

        # --- telemetry
        r = self.rates
        accel_x = (self.v - v_prev) / dt if dt > 0 else 0.0
        if r["imu"].due(t_ns):
            self._tel("imu/imu", {
                "gyro": [round(float(self.rng.normal(0, 0.01)), 5), round(float(self.rng.normal(0, 0.01)), 5), round(gyro_z, 5)],
                "accel": [round(accel_x + float(self.rng.normal(0, 0.05)), 4), round(self.v * w_true + float(self.rng.normal(0, 0.05)), 4), round(9.81 + float(self.rng.normal(0, 0.05)), 4)],
            }, t_ns)
        if r["odometry"].due(t_ns):
            self._tel("odometry/odom", {
                "x": round(self.ox, 4), "y": round(self.oy, 4), "yaw": round(self.oyaw, 4),
                "v": round(v_enc, 4), "w": round(gyro_z, 4), "source": "encoder+imu",
                "ticks": list(self.ticks),
                "gt": {"x": round(self.x, 4), "y": round(self.y, 4), "yaw": round(self.yaw, 4), "v": round(self.v, 4), "w": round(w_true, 4)},
            }, t_ns)
        if r["controls"].due(t_ns):
            self._tel("controls/controls", {
                "cmd_linear": round(lin, 4), "cmd_angular": round(ang, 4),
                "left": round(float(np.clip(vl / self.kin.max_speed_mps, -1, 1)), 3),
                "right": round(float(np.clip(vr / self.kin.max_speed_mps, -1, 1)), 3),
            }, t_ns)
        cam_yaw = self.yaw + math.radians(90.0 - self.head["pan_deg"])
        if r["range"].due(t_ns):
            self.range_m = ultrasonic(self.world, self.x, self.y, self.yaw, rng=self.rng)
            self._tel("range/us_front", {"range_m": self.range_m, "max_m": 4.0}, t_ns)
        if r["state"].due(t_ns):
            self._tel("state", self.state_dict(lin, ang, hb_ok), t_ns)
        if r["camera"].due(t_ns):
            c = self.camera_cfg
            img = render_camera(
                self.world, self.x, self.y, cam_yaw,
                width=c["width"], height=c["height"], hfov_deg=c.get("hfov_deg", 66.0),
                pitch=math.radians(self.head["tilt_deg"] - 130.0) * 0.5, rng=self.rng,
            )
            jpg = encode_jpeg(img, c.get("quality", 80))
            self._tel("camera/cam_front", {
                "width": c["width"], "height": c["height"], "encoding": "jpeg",
                "head_pan_deg": self.head["pan_deg"], "head_tilt_deg": self.head["tilt_deg"],
                "exposure_us": 8000,
            }, t_ns, jpg)
        if r["lidar"].due(t_ns):
            pts = lidar_scan(self.world, self.x, self.y, self.yaw, rings=int(self.lidar_cfg.get("rings", 16)), rng=self.rng)
            self._tel("lidar/lidar_top", {
                "points": int(len(pts)),
                "returns": {"0": int((pts["return_id"] == 0).sum()), "1": int((pts["return_id"] == 1).sum())},
                "frame": "lidar", "encoding": "pcd",
            }, t_ns, encode_pcd(pts))

    def state_dict(self, lin: float = 0.0, ang: float = 0.0, hb_ok: bool = True) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "estop": self.estop,
            "pose": {"x": round(self.ox, 3), "y": round(self.oy, 3), "yaw": round(self.oyaw, 4)},
            "velocity": {"linear": round(self.v, 3), "angular": round(self.w, 3)},
            "cmd": {"linear": round(lin, 3), "angular": round(ang, 3)},
            "head": dict(self.head),
            "ears": self.ears,
            "ear_angles": EARS[self.ears],
            "eyes": dict(self.eyes),
            "battery_v": round(self.battery_v, 2),
            "cpu_temp_c": round(48.0 + 4 * abs(self.v), 1),
            "range_m": self.range_m,
            "bump": self.bump,
            "heartbeat_ok": hb_ok,
            "kinematics": self.kin.type,
        }

    def actions_done(self, t_ns: int) -> None:
        if not self.actions:
            return
        keep = []
        for a in self.actions:
            if t_ns >= a.done_ns:
                self._result(a.command_id, "done", t_ns)
            else:
                keep.append(a)
        self.actions = keep

    # ------------------------------------------------------------------ emit helpers

    def _set_mode(self, mode: str, t_ns: int, reason: str) -> None:
        if mode == self.mode:
            return
        prev, self.mode = self.mode, mode
        if mode == "idle":
            self.target = (0.0, 0.0)
        self._event("event/mode", {"mode": mode, "previous": prev, "reason": reason}, t_ns)

    def _tel(self, topic: str, data: dict[str, Any], t_ns: int, payload: bytes | None = None) -> None:
        self.sink(Message(kind="telemetry", topic=topic, data=data, t_ns=t_ns), payload)

    def _event(self, topic: str, data: dict[str, Any], t_ns: int) -> None:
        self.sink(Message(kind="event", topic=topic, data=data, t_ns=t_ns), None)

    def _log(self, level: str, msg: str, t_ns: int) -> None:
        self.sink(Message(kind="event", topic="log", data={"level": level, "msg": msg, "source": "ward-agent"}, t_ns=t_ns), None)

    def _ack(self, cid: str, status: str, t_ns: int, detail: str | None = None) -> None:
        self.sink(Message(kind="ack", command_id=cid, status=status, detail=detail, t_ns=t_ns), None)

    def _result(self, cid: str, status: str, t_ns: int, data: dict[str, Any] | None = None) -> None:
        self.sink(Message(kind="result", command_id=cid, status=status, data=data, t_ns=t_ns), None)
