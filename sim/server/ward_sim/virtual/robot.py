"""Virtual Ward: a simulated body on the shared RobotCore.

Commands, modes and safety come from ward_agent.core.RobotCore, the same code
the real ward-agent runs. This class only adds the simulated body: a
kinematic base with motor lag and skid-steer slip, collisions against the
World, and ray-cast sensors (camera, ultrasonic, lidar, IMU, encoders).

`step(dt, t_ns)` advances physics and emits telemetry through `sink`. A
real-time runner calls it on a timer; the sample generator calls it as fast
as possible with simulated timestamps.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from ward_agent.core import EARS, HEAD_NEUTRAL, Rate, RobotCore
from ward_protocol import commands as cmdreg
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

ROBOT_RADIUS = 0.13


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


class VirtualWard(RobotCore):
    def __init__(self, config: VirtualWardConfig | None = None, world: World | None = None) -> None:
        super().__init__()
        self.cfg = config or VirtualWardConfig()
        self.world = world or make_room(self.cfg.seed)
        self.rng = np.random.default_rng(self.cfg.seed)

        sx, sy, syaw = self.world.spawn
        self.x, self.y, self.yaw = sx, sy, syaw
        self.v = 0.0
        self.w = 0.0
        self.battery_v = 8.2
        self.bump = False
        self._in_contact = False
        self.range_m = 4.0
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
            "camera": Rate(self.camera_cfg["fps"] if self.camera_cfg.get("enabled", True) else 0),
            "lidar": Rate(self.lidar_cfg["rate_hz"] if self.lidar_cfg["enabled"] else 0),
            "imu": Rate(50),
            "odometry": Rate(50),
            "controls": Rate(50),
            "range": Rate(20),
            "state": Rate(10),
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
                ActuatorSpec(id="head", type="pan_tilt", neutral_deg={"pan": HEAD_NEUTRAL["pan_deg"], "tilt": HEAD_NEUTRAL["tilt_deg"]}),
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

    def configure_target(self, target: str, cfg: dict[str, Any], t_ns: int) -> str | None:
        if target == "cam_front":
            allowed = {"width", "height", "fps", "quality", "hfov_deg", "enabled"}
            bad = set(cfg) - allowed
            if bad:
                return f"unknown camera settings: {sorted(bad)}"
            new = {**self.camera_cfg, **cfg}
            if not (64 <= int(new["width"]) <= 1920 and 48 <= int(new["height"]) <= 1080 and 0 < float(new["fps"]) <= 30):
                return "camera width 64-1920, height 48-1080, fps 1-30"
            new["width"], new["height"] = int(new["width"]), int(new["height"])
            self.camera_cfg = new
            self.rates["camera"] = Rate(float(new["fps"]) if new.get("enabled", True) else 0)
            return None
        if target == "lidar_top":
            bad = set(cfg) - {"enabled", "rate_hz"}
            if bad:
                return f"unknown lidar settings: {sorted(bad)}"
            self.lidar_cfg = {**self.lidar_cfg, **cfg}
            self.rates["lidar"] = Rate(float(self.lidar_cfg["rate_hz"]) if self.lidar_cfg["enabled"] else 0)
            return None
        return f"unknown target {target!r}"

    # ------------------------------------------------------------------ physics + sensors

    def step(self, dt: float, t_ns: int) -> None:
        lin, ang, hb_ok = self.gated_target(t_ns)  # every safety rule lives in RobotCore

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
