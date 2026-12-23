"""RobotCore: the command handling, modes and safety rules every Ward body shares.

The virtual Ward (ward_sim.virtual.robot) and the real agent (ward_agent.agent)
both subclass this, so the safety behaviour is identical by construction
(SPEC.md sections 10.4 and 14.1):

  * no heartbeat for 500 ms      -> motion target forced to zero
  * estop latches until reset_estop, rejects motion
  * idle mode rejects motion
  * teleop during autonomous mode = intervention -> back to manual
  * head is locked forward in shadow/autonomous

The core is synchronous: `handle(msg, t_ns)` for messages in, and subclasses
call `gated_target(t_ns)` from their `step()` to get the motion they are
allowed to apply. Everything out goes through `sink`.

Subclasses implement the body hooks (`manifest`, `apply_head`, `apply_ears`,
`apply_eyes`, `configure_target`, ...). The defaults are no-ops that only keep
state, which is what a mock needs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable

from pydantic import BaseModel, ValidationError

from ward_protocol import commands as cmdreg
from ward_protocol.messages import Message
from ward_protocol.robot_manifest import Kinematics, RobotManifest

Sink = Callable[[Message, bytes | None], None]

HEARTBEAT_TIMEOUT_NS = 500_000_000
TELEOP_HOLD_NS = 300_000_000
EARS = {"happy": (0, 180), "neutral": (50, 130), "sad": (180, 0)}  # (left, right) deg, from jaqarx/Ward
HEAD_NEUTRAL = {"pan_deg": 90.0, "tilt_deg": 130.0}
MOTION_COMMANDS = {"drive", "teleop"}
ALLOWED_DURING_ESTOP = {"ping", "configure", "eyes", "ears", "record", "behavior"}


@dataclass
class Action:
    command_id: str
    name: str
    done_ns: int


@dataclass
class Rate:
    """Fires at most `hz` times per second on a fixed grid (no bursts after a stall)."""

    hz: float
    next_ns: int = 0

    def due(self, t_ns: int) -> bool:
        if self.hz <= 0:
            return False
        if t_ns >= self.next_ns:
            period = int(1e9 / self.hz)
            self.next_ns = max(self.next_ns + period, t_ns - period + 1) if self.next_ns else t_ns + period
            return True
        return False


class RobotCore:
    kin: Kinematics
    wheelbase_m: float = 0.17

    def __init__(self) -> None:
        self.sink: Sink = lambda m, p: None
        self.target = (0.0, 0.0)
        self.target_until_ns = 0
        self.mode = "idle"
        self.estop = False
        self.head = dict(HEAD_NEUTRAL)
        self.ears = "neutral"
        self.eyes = {"color": "#FFFFFF", "brightness": 1.0, "pattern": "solid", "which": "both"}
        self.last_hb_ns = 0
        self._hb_lost_reported = True
        self.actions: list[Action] = []

    # ------------------------------------------------------------------ body hooks

    def manifest(self) -> RobotManifest:
        raise NotImplementedError

    def apply_head(self, t_ns: int) -> None:
        """self.head changed."""

    def apply_ears(self, t_ns: int) -> None:
        """self.ears changed."""

    def apply_eyes(self, t_ns: int) -> None:
        """self.eyes changed."""

    def apply_stop(self, t_ns: int) -> None:
        """Called on estop/stop/idle: cut motors now, don't wait for the next step."""

    def play_sound(self, cid: str, p: Any, t_ns: int) -> None:
        self._ack(cid, "ok", t_ns)
        self.actions.append(Action(cid, "play_sound", t_ns + 800_000_000))
        self._log("info", f"playing sound {p.asset!r} at volume {p.volume:.2f}", t_ns)

    def configure_target(self, target: str, cfg: dict[str, Any], t_ns: int) -> str | None:
        """Apply settings to a sensor/actuator. Return an error string to reject."""
        return f"unknown target {target!r}"

    def record(self, cid: str, p: Any, t_ns: int) -> None:
        self._ack(cid, "ok", t_ns, "this robot does not log on board; use sim recording")

    def behavior(self, cid: str, p: Any, t_ns: int) -> None:
        self._ack(cid, "rejected", t_ns, "this robot has no behaviours")

    def motion_blocked(self) -> str | None:
        """Body-specific reason to refuse motion (e.g. motor controller offline)."""
        return None

    # ------------------------------------------------------------------ safety

    def heartbeat_ok(self, t_ns: int) -> bool:
        return t_ns - self.last_hb_ns <= HEARTBEAT_TIMEOUT_NS

    def gated_target(self, t_ns: int) -> tuple[float, float, bool]:
        """The (linear, angular) the body may apply now, after every safety rule."""
        hb_ok = self.heartbeat_ok(t_ns)
        if not hb_ok and not self._hb_lost_reported:
            self._hb_lost_reported = True
            if self.target != (0.0, 0.0) or self.mode != "idle":
                self._log("warn", "heartbeat lost: stopping motors", t_ns)
        lin, ang = self.target
        if t_ns > self.target_until_ns or self.estop or self.mode == "idle" or not hb_ok or self.motion_blocked():
            lin, ang = 0.0, 0.0
        lin = max(-self.kin.max_speed_mps, min(self.kin.max_speed_mps, lin))
        ang = max(-self.kin.max_yaw_rate_rps, min(self.kin.max_yaw_rate_rps, ang))
        if self.kin.type == "ackermann":
            if abs(lin) < 0.02:
                ang = 0.0  # a car can't turn in place
            else:
                max_w = abs(lin) * math.tan(self.kin.max_steer_rad or 0.45) / self.wheelbase_m
                ang = max(-max_w, min(max_w, ang))
        return lin, ang, hb_ok

    # ------------------------------------------------------------------ messages in

    def handle(self, msg: Message, t_ns: int) -> None:
        if msg.kind == "heartbeat":
            self.last_hb_ns = t_ns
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
        self._dispatch(msg.name, cid, p, t_ns)

    def _dispatch(self, name: str, cid: str, p: BaseModel, t_ns: int) -> None:
        a: Any = p
        if name == "estop":
            self.estop = True
            self.target = (0.0, 0.0)
            self.actions.clear()
            self.apply_stop(t_ns)
            self._set_mode("idle", t_ns, reason="estop")
            self._event("event/estop", {"active": True}, t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "reset_estop":
            self.estop = False
            self._event("event/estop", {"active": False}, t_ns)
            return self._ack(cid, "ok", t_ns)
        if self.estop and name not in ALLOWED_DURING_ESTOP:
            return self._ack(cid, "rejected", t_ns, "estop active: send reset_estop first")

        if name == "ping":
            self._ack(cid, "ok", t_ns)
            return self._result(cid, "done", t_ns, {"robot_t_ns": t_ns})
        if name == "stop":
            self.target = (0.0, 0.0)
            self.target_until_ns = 0
            self.actions.clear()
            self.apply_stop(t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "set_mode":
            self._set_mode(a.mode, t_ns, reason="command")
            if a.mode in ("shadow", "autonomous"):
                self.head = dict(HEAD_NEUTRAL)
                self.apply_head(t_ns)
            return self._ack(cid, "ok", t_ns)
        if name in MOTION_COMMANDS:
            if self.mode == "idle":
                return self._ack(cid, "rejected", t_ns, "robot is idle: set_mode manual first")
            if not self.heartbeat_ok(t_ns):
                return self._ack(cid, "rejected", t_ns, "no heartbeat from controller")
            blocked = self.motion_blocked()
            if blocked:
                return self._ack(cid, "rejected", t_ns, blocked)
            if self.mode == "autonomous":
                self._event("event/intervention", {"by": name, "previous_mode": "autonomous"}, t_ns)
                self._set_mode("manual", t_ns, reason="intervention")
            self.target = (float(a.linear), float(a.angular))
            hold = TELEOP_HOLD_NS if name == "teleop" else int(a.duration_ms) * 1_000_000
            self.target_until_ns = t_ns + hold
            if name == "teleop":
                return  # streams are not acked individually (too chatty); errors still are
            return self._ack(cid, "ok", t_ns)
        if name == "head":
            if self.mode in ("shadow", "autonomous"):
                return self._ack(cid, "rejected", t_ns, f"head is locked forward in {self.mode} mode")
            if a.preset:
                self.head = dict(HEAD_NEUTRAL)
            if a.pan_deg is not None:
                self.head["pan_deg"] = float(a.pan_deg)
            if a.tilt_deg is not None:
                self.head["tilt_deg"] = float(a.tilt_deg)
            self.apply_head(t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "ears":
            self.ears = a.pose
            self.apply_ears(t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "eyes":
            self.eyes = a.model_dump()
            self.apply_eyes(t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "play_sound":
            return self.play_sound(cid, a, t_ns)
        if name == "configure":
            err = self.configure_target(a.target, a.config, t_ns)
            if err:
                return self._ack(cid, "rejected", t_ns, err)
            self._event("event/config", {"target": a.target, "config": a.config, "manifest_hash": self.manifest().hash()}, t_ns)
            return self._ack(cid, "ok", t_ns)
        if name == "record":
            return self.record(cid, a, t_ns)
        if name == "behavior":
            return self.behavior(cid, a, t_ns)
        return self._ack(cid, "rejected", t_ns, f"{name} not supported by this robot")

    # ------------------------------------------------------------------ actions

    def actions_done(self, t_ns: int) -> None:
        if not self.actions:
            return
        keep = []
        for act in self.actions:
            if t_ns >= act.done_ns:
                self._result(act.command_id, "done", t_ns)
            else:
                keep.append(act)
        self.actions = keep

    # ------------------------------------------------------------------ emit helpers

    def _set_mode(self, mode: str, t_ns: int, reason: str) -> None:
        if mode == self.mode:
            return
        prev, self.mode = self.mode, mode
        if mode == "idle":
            self.target = (0.0, 0.0)
            self.apply_stop(t_ns)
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
