"""Command registry (SPEC.md section 7).

A command is one pydantic class. Its JSON Schema is published in the robot
manifest, and the web UI builds a form from it, so adding a command never
needs UI changes.

Motion uses a Twist-style interface (linear m/s, angular rad/s) for every
kinematics type. Robots convert it: an Ackermann robot turns `angular` into
a steering angle (delta = atan(angular * wheelbase / linear)) and cannot
turn in place.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

from .robot_manifest import CommandSpec


class CommandParams(BaseModel):
    model_config = ConfigDict(extra="forbid")


@dataclass(frozen=True)
class CommandDef:
    name: str
    params: type[CommandParams]
    kind: str
    generic: bool
    description: str

    def spec(self) -> CommandSpec:
        schema = self.params.model_json_schema()
        schema.pop("title", None)
        return CommandSpec(
            name=self.name,
            description=self.description,
            kind=self.kind,  # type: ignore[arg-type]
            generic=self.generic,
            params_schema=schema,
        )


REGISTRY: dict[str, CommandDef] = {}


def command(name: str, *, kind: str = "single", generic: bool = False):
    def deco(cls: type[CommandParams]) -> type[CommandParams]:
        REGISTRY[name] = CommandDef(
            name=name,
            params=cls,
            kind=kind,
            generic=generic,
            description=(cls.__doc__ or "").strip(),
        )
        return cls

    return deco


class UnknownCommand(KeyError):
    pass


def validate_params(name: str, params: dict | None) -> CommandParams:
    """Validate params against the registered model. Raises UnknownCommand or pydantic ValidationError."""
    if name not in REGISTRY:
        raise UnknownCommand(name)
    return REGISTRY[name].params.model_validate(params or {})


def specs(names: list[str] | None = None) -> list[CommandSpec]:
    defs = REGISTRY.values() if names is None else [REGISTRY[n] for n in names]
    return [d.spec() for d in defs]


# --------------------------------------------------------------------------- generic


@command("ping", generic=True)
class Ping(CommandParams):
    """Round-trip latency check."""


@command("stop", generic=True)
class Stop(CommandParams):
    """Stop all motion and running actions."""


@command("estop", generic=True)
class Estop(CommandParams):
    """Emergency stop. Latches until reset_estop. Always allowed."""


@command("reset_estop", generic=True)
class ResetEstop(CommandParams):
    """Clear a latched emergency stop. The robot returns to idle."""


@command("set_mode", generic=True)
class SetMode(CommandParams):
    """Change the driving mode."""

    mode: Literal["idle", "manual", "shadow", "autonomous"] = "manual"


@command("configure", generic=True)
class Configure(CommandParams):
    """Change settings of a sensor or actuator, e.g. target=cam_front, config={"fps": 10}."""

    target: str
    config: dict = Field(default_factory=dict)


@command("record", generic=True)
class Record(CommandParams):
    """Start or stop on-robot logging."""

    enabled: bool = True
    segment_s: float = Field(30.0, ge=5.0, le=300.0)


# --------------------------------------------------------------------------- motion


@command("drive")
class Drive(CommandParams):
    """Drive at a linear and angular velocity for a fixed time, then stop."""

    linear: float = Field(0.0, ge=-1.0, le=1.0, description="m/s, + forward")
    angular: float = Field(0.0, ge=-4.0, le=4.0, description="rad/s, + left")
    duration_ms: int = Field(500, ge=0, le=10000)


@command("teleop", kind="stream")
class Teleop(CommandParams):
    """Continuous remote control (10-20 Hz). Motion stops ~300 ms after the stream stops."""

    linear: float = Field(0.0, ge=-1.0, le=1.0, description="m/s, + forward")
    angular: float = Field(0.0, ge=-4.0, le=4.0, description="rad/s, + left")


# --------------------------------------------------------------------------- Ward body


@command("head")
class Head(CommandParams):
    """Move the pan/tilt head. Locked to forward in shadow and autonomous modes."""

    pan_deg: float | None = Field(None, ge=0, le=180, description="90 = forward, 180 = right")
    tilt_deg: float | None = Field(None, ge=0, le=180, description="130 = neutral")
    preset: Literal["forward", "neutral"] | None = None


@command("ears")
class Ears(CommandParams):
    """Set the ear pose."""

    pose: Literal["happy", "neutral", "sad"] = "neutral"


@command("eyes")
class Eyes(CommandParams):
    """Set the eye lights."""

    color: str = Field("#FFFFFF", pattern=r"^#[0-9A-Fa-f]{6}$")
    brightness: float = Field(1.0, ge=0.0, le=1.0)
    pattern: Literal["solid", "blink", "pulse", "off"] = "solid"
    which: Literal["left", "right", "both"] = "both"


@command("play_sound", kind="action")
class PlaySound(CommandParams):
    """Play a sound stored on the robot."""

    asset: str = "chirp"
    volume: float = Field(0.7, ge=0.0, le=1.0)


@command("behavior")
class Behavior(CommandParams):
    """Turn an on-robot behaviour on or off. face_track: follow a face with the head (idle/manual only)."""

    name: Literal["face_track"] = "face_track"
    enabled: bool = True


GENERIC_COMMANDS = [n for n, d in REGISTRY.items() if d.generic]
WARD_COMMANDS = GENERIC_COMMANDS + ["drive", "teleop", "head", "ears", "eyes", "play_sound"]
WARD_AGENT_COMMANDS = WARD_COMMANDS + ["behavior"]
