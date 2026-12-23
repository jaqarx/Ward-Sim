import { useEffect, useMemo, useState } from "react";
import { api } from "../lib/api";
import { live, useLive } from "../lib/live";
import { toast } from "../lib/ui";
import { deg, fmtTime } from "../lib/format";
import { Bev } from "../components/Bev";
import { CommandForm } from "../components/SchemaForm";
import { Teleop } from "../components/Teleop";

type LinkKind = "loopback" | "usb_net" | "wifi" | "ble";

const LINKS: { kind: LinkKind; title: string; desc: string; url?: string; disabled?: boolean }[] = [
  { kind: "loopback", title: "Virtual Ward", desc: "Simulated robot in a generated room. No hardware needed." },
  { kind: "usb_net", title: "USB", desc: "Pi 5 as a USB Ethernet gadget, plugged into this computer.", url: "http://10.55.0.1:8765" },
  { kind: "wifi", title: "Wi-Fi", desc: "ward-agent on the local network.", url: "http://ward.local:8765" },
  { kind: "ble", title: "Bluetooth", desc: "Commands and state only. Planned for milestone M5.", disabled: true },
];

function ConnectPanel() {
  const [kind, setKind] = useState<LinkKind>("loopback");
  const [url, setUrl] = useState("");
  const [seed, setSeed] = useState(0);
  const [kin, setKin] = useState("skid_steer");
  const [lidar, setLidar] = useState(false);
  const [busy, setBusy] = useState(false);
  const socket = useLive((s) => s.socket);
  const choice = LINKS.find((l) => l.kind === kind)!;

  const connect = async () => {
    setBusy(true);
    try {
      await api.connect(kind === "loopback" ? { link: kind, seed, kinematics: kin, lidar } : { link: kind, url: url || choice.url });
    } catch (e) {
      toast((e as Error).message, "error");
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="stack" style={{ maxWidth: 920 }}>
      <div className="page-head">
        <div>
          <h1>Connect to a robot</h1>
          <p>Choose how to reach Ward. Everything you send and receive can be recorded to the library.</p>
        </div>
      </div>
      <div className="connect-grid">
        {LINKS.map((l) => (
          <button key={l.kind} className={`choice ${kind === l.kind ? "on" : ""}`} disabled={l.disabled} onClick={() => setKind(l.kind)}>
            <span className="t">{l.title}</span>
            <span className="d">{l.desc}</span>
          </button>
        ))}
      </div>
      <div className="card">
        <div className="card-body stack" style={{ gap: 14 }}>
          {kind === "loopback" ? (
            <div className="form-grid">
              <div className="field">
                <label>Room seed</label>
                <input className="input mono" type="number" value={seed} onChange={(e) => setSeed(Number(e.target.value))} />
                <span className="hint">Each seed generates a different room layout.</span>
              </div>
              <div className="field">
                <label>Drive</label>
                <div className="seg">
                  {[
                    ["skid_steer", "Skid-steer (kit)"],
                    ["ackermann", "Car steering"],
                  ].map(([k, label]) => (
                    <button key={k} className={kin === k ? "on" : ""} onClick={() => setKin(k)}>
                      {label}
                    </button>
                  ))}
                </div>
              </div>
              <div className="field">
                <label>Virtual 3D lidar</label>
                <div className="row">
                  <button className={`switch ${lidar ? "on" : ""}`} onClick={() => setLidar(!lidar)} aria-pressed={lidar} />
                  <span className="hint">16 rings, dual return, 10 Hz</span>
                </div>
              </div>
            </div>
          ) : (
            <div className="field">
              <label>Robot address</label>
              <input className="input mono" placeholder={choice.url} value={url} onChange={(e) => setUrl(e.target.value)} />
              <span className="hint">
                No robot yet? Run <code>uv run ward-sim virtual-robot</code> and connect over Wi-Fi to <code>http://127.0.0.1:8765</code> to test the network path.
              </span>
            </div>
          )}
          <div className="row">
            <button className="btn primary" disabled={busy || socket !== "open"} onClick={connect}>
              {busy ? "Connecting…" : `Connect via ${choice.title}`}
            </button>
            {socket !== "open" && <span className="faint">Waiting for the sim server…</span>}
          </div>
        </div>
      </div>
    </div>
  );
}

function CameraCard() {
  const url = useLive((s) => s.cameraUrl);
  const meta = useLive((s) => s.cameraMeta);
  const fps = useLive((s) => s.cameraFps);
  return (
    <div className="card">
      <div className="card-head">
        <span className="card-title">Camera</span>
        <span className="card-sub">cam_front</span>
        <div className="spacer" />
        {meta && (
          <span className="mono faint">
            {meta.width}×{meta.height} · {fps.toFixed(1)} fps
          </span>
        )}
      </div>
      <div className="card-body" style={{ paddingTop: 10 }}>
        <div className="card-media" style={{ borderRadius: 10, overflow: "hidden" }}>
          {url ? <img src={url} alt="Live camera" /> : <div className="empty" style={{ color: "#71717a" }}>Waiting for frames…</div>}
          {meta && <div className="overlay">head pan {meta.head_pan_deg}° · tilt {meta.head_tilt_deg}°</div>}
        </div>
      </div>
    </div>
  );
}

function BevCard() {
  const trail = useLive((s) => s.trail);
  const gt = useLive((s) => s.gtTrail);
  const lidar = useLive((s) => s.lidar);
  const range = useLive((s) => s.range);
  const status = useLive((s) => s.status);
  const [returns, setReturns] = useState<"both" | "0" | "1">("both");
  const [showGt, setShowGt] = useState(false);
  const [world, setWorld] = useState<{ segments: number[][] } | null>(null);
  const virtual = status?.link?.kind === "loopback";
  useEffect(() => {
    if (!showGt || !virtual) return setWorld(null);
    fetch("/api/robot/world")
      .then((r) => (r.ok ? r.json() : null))
      .then(setWorld)
      .catch(() => setWorld(null));
  }, [showGt, virtual]);
  const pose = trail.length ? trail[trail.length - 1] : null;
  return (
    <div className="card">
      <div className="card-head">
        <span className="card-title">Bird's-eye view</span>
        <span className="card-sub">odometry · ultrasonic{lidar ? " · lidar" : ""}</span>
        <div className="spacer" />
        {lidar && (
          <div className="seg">
            {(["both", "0", "1"] as const).map((r) => (
              <button key={r} className={returns === r ? "on" : ""} onClick={() => setReturns(r)}>
                {r === "both" ? "both" : `return ${r}`}
              </button>
            ))}
          </div>
        )}
        {virtual && (
          <button className={`btn sm ${showGt ? "primary" : ""}`} onClick={() => setShowGt(!showGt)} title="Show the simulator's ground truth (true walls and path)">
            Ground truth
          </button>
        )}
        <button className="btn sm ghost" onClick={() => live.clearTrail()}>
          Clear trail
        </button>
      </div>
      <div className="card-body" style={{ paddingTop: 10 }}>
        <Bev trail={trail} gtTrail={showGt ? gt : undefined} pose={pose} range={range} lidar={lidar} returns={returns} world={world} height={340} />
      </div>
    </div>
  );
}

function StateCard() {
  const r = useLive((s) => s.robot);
  if (!r) return null;
  const items: [string, React.ReactNode][] = [
    ["Mode", r.mode],
    ["Speed", <>{r.velocity?.linear?.toFixed(2)}<small>m/s</small></>],
    ["Yaw rate", <>{r.velocity?.angular?.toFixed(2)}<small>rad/s</small></>],
    ["Heading", <>{deg(r.pose?.yaw ?? 0).toFixed(0)}<small>°</small></>],
    ["Position", <span className="mono" style={{ fontSize: 13 }}>{r.pose?.x?.toFixed(2)}, {r.pose?.y?.toFixed(2)}</span>],
    ["Front range", <>{r.range_m?.toFixed(2)}<small>m</small></>],
    ["Bumper", r.bump ? <span style={{ color: "var(--danger)" }}>contact</span> : "clear"],
    ["Battery", <>{r.battery_v?.toFixed(2)}<small>V</small></>],
    ["Head", <span className="mono" style={{ fontSize: 13 }}>{r.head?.pan_deg?.toFixed(0)}° / {r.head?.tilt_deg?.toFixed(0)}°</span>],
    ["Ears", r.ears],
    [
      "Eyes",
      <span className="row tight">
        <span className="eye" style={{ background: r.eyes?.pattern === "off" ? "transparent" : r.eyes?.color, opacity: r.eyes?.brightness }} />
        <span style={{ fontSize: 13 }}>{r.eyes?.pattern}</span>
      </span>,
    ],
    ["Drive", <span style={{ fontSize: 13 }}>{r.kinematics}</span>],
  ];
  return (
    <div className="card">
      <div className="card-head" style={{ paddingBottom: 12 }}>
        <span className="card-title">Robot state</span>
        <div className="spacer" />
        {r.estop && <span className="tag danger">E-stop latched</span>}
        {r.heartbeat_ok === false && <span className="tag warn">no heartbeat</span>}
      </div>
      <div className="kv">
        {items.map(([k, v]) => (
          <div key={k}>
            <div className="k">{k}</div>
            <div className="v">{v}</div>
          </div>
        ))}
      </div>
    </div>
  );
}

function DriveCard() {
  const manifest = useLive((s) => s.manifest);
  const mode = useLive((s) => s.robot?.mode);
  const estop = useLive((s) => s.robot?.estop);
  const kin = manifest?.kinematics;
  const canDrive = !estop && (mode === "manual" || mode === "shadow" || mode === "autonomous");
  return (
    <div className="card">
      <div className="card-head">
        <span className="card-title">Drive</span>
        <span className="card-sub">
          <span className="kbd">W</span> <span className="kbd">A</span> <span className="kbd">S</span> <span className="kbd">D</span> or arrows · <span className="kbd">Space</span> e-stop
        </span>
      </div>
      <div className="card-body stack" style={{ gap: 14 }}>
        <Teleop maxSpeed={kin?.max_speed_mps ?? 0.5} maxYaw={kin?.max_yaw_rate_rps ?? 2} enabled={canDrive} />
        <div className="divider" />
        <div className="row">
          <button className="btn sm" onClick={() => live.command("stop")}>
            Stop
          </button>
          <span className="label" style={{ marginLeft: 6 }}>Ears</span>
          <div className="seg">
            {["happy", "neutral", "sad"].map((p) => (
              <button key={p} onClick={() => live.command("ears", { pose: p })}>
                {p}
              </button>
            ))}
          </div>
          <button className="btn sm ghost" onClick={() => live.command("head", { preset: "forward" })}>
            Head forward
          </button>
        </div>
      </div>
    </div>
  );
}

function CommandCard() {
  const manifest = useLive((s) => s.manifest);
  const commands = useMemo(() => (manifest?.commands ?? []).filter((c) => c.name !== "teleop"), [manifest]);
  const [name, setName] = useState("eyes");
  const spec = commands.find((c) => c.name === name) ?? commands[0];
  if (!spec) return null;
  return (
    <div className="card">
      <div className="card-head">
        <span className="card-title">Commands</span>
        <span className="card-sub">from the robot's manifest</span>
        <div className="spacer" />
        <select className="input" style={{ width: 160, height: 30 }} value={spec.name} onChange={(e) => setName(e.target.value)}>
          {commands.map((c) => (
            <option key={c.name} value={c.name}>
              {c.name}
            </option>
          ))}
        </select>
      </div>
      <div className="card-body">
        <CommandForm key={spec.name} spec={spec} onSend={(p) => live.command(spec.name, p)} />
      </div>
    </div>
  );
}

function LogCard() {
  const log = useLive((s) => s.log);
  const rows = [...log].reverse().slice(0, 120);
  return (
    <div className="card">
      <div className="card-head" style={{ paddingBottom: 10 }}>
        <span className="card-title">Activity</span>
        <span className="card-sub">commands, results, events and robot logs</span>
      </div>
      <div className="log" style={{ borderTop: "1px solid var(--line)" }}>
        {rows.length === 0 && <div className="empty">Nothing yet. Try switching to manual mode and driving.</div>}
        {rows.map((e) => (
          <div key={e.key} className={`log-row ${e.level}`}>
            <span className="t">{fmtTime(e.t_ns)}</span>
            <span className="faint">{e.kind}</span>
            <span className="m">{e.text}</span>
          </div>
        ))}
      </div>
    </div>
  );
}

export function LiveView() {
  const status = useLive((s) => s.status);
  if (!status?.connected) return <ConnectPanel />;
  return (
    <div className="stack">
      <div className="page-head">
        <div>
          <h1>{status.robot?.name ?? "Live"}</h1>
          <p>
            Connected over <b>{status.link?.kind}</b>
            {status.recording && <> · recording <span className="mono">{status.recording_segment}</span></>}
          </p>
        </div>
        <div className="spacer" />
        <button className="btn" onClick={() => api.disconnect().catch((e) => toast(e.message, "error"))}>
          Disconnect
        </button>
      </div>
      <div className="live-grid">
        <div className="stack">
          <CameraCard />
          <BevCard />
          <StateCard />
        </div>
        <div className="stack">
          <DriveCard />
          <CommandCard />
          <LogCard />
        </div>
      </div>
    </div>
  );
}
