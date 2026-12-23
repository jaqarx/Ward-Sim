import math

from ward_protocol.messages import Message
from ward_sim.virtual.robot import VirtualWard, VirtualWardConfig
from ward_sim.virtual.world import make_room

T0 = 1_800_000_000_000_000_000
DT_NS = 20_000_000


class Rig:
    def __init__(self, **cfg):
        self.robot = VirtualWard(VirtualWardConfig(camera={"width": 64, "height": 48, "fps": 5, "quality": 50, "enabled": True}, **cfg))
        self.out = []
        self.robot.sink = lambda m, p: self.out.append(m)
        self.t = T0

    def cmd(self, name, cid="x", **params):
        self.robot.handle(Message(kind="command", id=cid, name=name, params=params), self.t)
        acks = [m for m in self.out if m.kind == "ack" and m.command_id == cid]
        return acks[-1] if acks else None

    def hb(self):
        self.robot.handle(Message(kind="heartbeat"), self.t)

    def run(self, seconds, heartbeat=True, every=None):
        for i in range(int(seconds / 0.02)):
            self.t += DT_NS
            if heartbeat and i % 10 == 0:
                self.hb()
            if every:
                every(i)
            self.robot.step(0.02, self.t)

    def topics(self, topic):
        return [m for m in self.out if m.topic == topic]


def test_idle_rejects_motion_and_manual_moves():
    r = Rig()
    r.hb()
    assert r.cmd("drive", "a", linear=0.3, duration_ms=1000).status == "rejected"
    assert r.cmd("set_mode", "b", mode="manual").status == "ok"
    x0 = r.robot.x
    assert r.cmd("drive", "c", linear=0.3, duration_ms=1000).status == "ok"
    r.run(1.0)
    assert r.robot.x - x0 > 0.15


def test_heartbeat_loss_stops_robot():
    r = Rig()
    r.hb()
    r.cmd("set_mode", mode="manual")
    r.cmd("drive", linear=0.3, duration_ms=5000)
    r.run(0.5)
    assert r.robot.v > 0.2
    r.run(1.0, heartbeat=False)
    assert abs(r.robot.v) < 1e-6
    assert any("heartbeat lost" in m.data["msg"] for m in r.topics("log"))


def test_estop_latches_until_reset():
    r = Rig()
    r.hb()
    r.cmd("set_mode", mode="manual")
    assert r.cmd("estop", "e").status == "ok"
    assert r.robot.mode == "idle"
    assert r.cmd("set_mode", "m", mode="manual").status == "rejected"
    assert r.cmd("reset_estop", "r").status == "ok"
    assert r.cmd("set_mode", "m2", mode="manual").status == "ok"


def test_teleop_in_autonomous_is_an_intervention():
    r = Rig()
    r.hb()
    r.cmd("set_mode", mode="autonomous")
    r.robot.handle(Message(kind="command", id="t", name="teleop", params={"linear": 0.1, "angular": 0}), r.t)
    assert r.robot.mode == "manual"
    assert len(r.topics("event/intervention")) == 1


def test_head_locked_in_autonomous_and_bad_params_rejected():
    r = Rig()
    r.cmd("set_mode", mode="autonomous")
    assert r.cmd("head", "h", pan_deg=120).status == "rejected"
    a = r.cmd("drive", "d", linear=9.0)
    assert a.status == "rejected" and "linear" in a.detail


def test_driving_into_a_wall_collides_and_stops():
    r = Rig()
    r.hb()
    r.cmd("set_mode", mode="manual")
    r.robot.yaw = math.pi  # spawn faces +x; turn to face the nearby -x wall
    r.robot.oyaw = math.pi
    r.run(4.0, every=lambda i: r.robot.handle(Message(kind="command", id="t", name="teleop", params={"linear": 0.4, "angular": 0.0}), r.t))
    assert len(r.topics("event/collision")) == 1
    assert r.robot.bump and r.robot.world.clearance(r.robot.x, r.robot.y) >= 0.12


def test_ackermann_cannot_turn_in_place():
    r = Rig(kinematics="ackermann")
    r.hb()
    r.cmd("set_mode", mode="manual")
    yaw0 = r.robot.yaw
    r.cmd("drive", linear=0.0, angular=2.0, duration_ms=1000)
    r.run(1.0)
    assert abs(r.robot.yaw - yaw0) < 1e-6


def test_configure_camera_changes_resolution():
    r = Rig()
    assert r.cmd("configure", "c", target="cam_front", config={"width": 96, "height": 64}).status == "ok"
    assert r.cmd("configure", "d", target="cam_front", config={"iso": 100}).status == "rejected"
    r.run(0.5)
    cams = r.topics("camera/cam_front")
    assert cams and cams[-1].data["width"] == 96


def test_room_spawn_is_clear():
    for seed in range(10):
        w = make_room(seed)
        assert w.clearance(w.spawn[0], w.spawn[1]) > 0.3
