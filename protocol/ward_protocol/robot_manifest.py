"""Robot manifest: how a robot describes itself to the sim (SPEC.md section 5)."""

from __future__ import annotations

import hashlib
import json
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field


class _Open(BaseModel):
    model_config = ConfigDict(extra="allow")


class RobotInfo(_Open):
    id: str
    name: str
    kind: str = "robot"
    agent_version: str = "0.0.0"
    hardware: str = "unknown"


class Kinematics(_Open):
    type: Literal["skid_steer", "diff_drive", "ackermann", "none"] = "skid_steer"
    wheelbase_m: float | None = None
    track_m: float | None = None
    max_speed_mps: float = 0.5
    max_yaw_rate_rps: float = 2.0
    max_steer_rad: float | None = None


class SensorSpec(_Open):
    id: str
    type: str  # camera | lidar3d | imu | encoder | range | microphone | ...
    model: str | None = None
    mount: str | None = None
    enabled: bool = True
    config: dict[str, Any] = Field(default_factory=dict)


class ActuatorSpec(_Open):
    id: str
    type: str


class CommandSpec(_Open):
    name: str
    description: str = ""
    kind: Literal["single", "stream", "action"] = "single"
    generic: bool = False
    params_schema: dict[str, Any] = Field(default_factory=dict)


class RobotManifest(_Open):
    protocol: str = "robot-protocol/1"
    robot: RobotInfo
    kinematics: Kinematics = Field(default_factory=Kinematics)
    sensors: list[SensorSpec] = Field(default_factory=list)
    actuators: list[ActuatorSpec] = Field(default_factory=list)
    behaviors: list[dict[str, Any]] = Field(default_factory=list)
    modes: list[str] = Field(default_factory=lambda: ["idle", "manual", "shadow", "autonomous"])
    commands: list[CommandSpec] = Field(default_factory=list)
    telemetry: list[str] = Field(default_factory=list)
    links: list[str] = Field(default_factory=list)

    def hash(self) -> str:
        blob = json.dumps(self.model_dump(mode="json"), sort_keys=True).encode()
        return hashlib.sha256(blob).hexdigest()[:16]
