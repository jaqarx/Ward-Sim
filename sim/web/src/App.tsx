import { useEffect, useState } from "react";
import { api } from "./lib/api";
import { live, useLive } from "./lib/live";
import { go, toast, useRoute, useTheme, useToasts } from "./lib/ui";
import { isTyping } from "./components/Teleop";
import { LiveView } from "./views/LiveView";
import { LibraryView } from "./views/LibraryView";
import { ReplayView } from "./views/ReplayView";

const MODES = ["idle", "manual", "shadow", "autonomous"] as const;

async function estop() {
  live.command("estop");
  try {
    await api.command("estop");
  } catch (e) {
    toast(`E-stop failed: ${(e as Error).message}`, "error");
  }
}

function RecordButton() {
  const status = useLive((s) => s.status);
  const [since, setSince] = useState<number | null>(null);
  const [, tick] = useState(0);
  useEffect(() => {
    if (status?.recording && since === null) setSince(Date.now());
    if (!status?.recording) setSince(null);
  }, [status?.recording, since]);
  useEffect(() => {
    if (!status?.recording) return;
    const id = window.setInterval(() => tick((x) => x + 1), 500);
    return () => window.clearInterval(id);
  }, [status?.recording]);
  if (!status?.connected) return null;
  const toggle = async () => {
    try {
      const r = await api.record(!status.recording);
      if (r.closed_segments?.length) toast(`Saved ${r.closed_segments.length} segment${r.closed_segments.length > 1 ? "s" : ""} to the library`);
    } catch (e) {
      toast((e as Error).message, "error");
    }
  };
  const secs = since ? Math.floor((Date.now() - since) / 1000) : 0;
  return (
    <button className={`pill ${status.recording ? "danger" : ""}`} style={{ cursor: "pointer" }} onClick={toggle} title={status.recording_segment ?? "Record to the library"}>
      <span className={`dot ${status.recording ? "rec" : ""}`} style={status.recording ? undefined : { background: "var(--text-3)" }} />
      {status.recording ? `Rec ${Math.floor(secs / 60)}:${String(secs % 60).padStart(2, "0")}` : "Record"}
    </button>
  );
}

function ModeControl() {
  const robot = useLive((s) => s.robot);
  const status = useLive((s) => s.status);
  if (!status?.connected) return null;
  const mode = robot?.mode ?? "idle";
  const set = (m: string) => {
    if (m === mode) return;
    if (m === "autonomous" && !confirm("Enter autonomous mode? Any teleop input will take over.")) return;
    live.command("set_mode", { mode: m });
  };
  return (
    <div className="seg" role="radiogroup" aria-label="Driving mode">
      {MODES.map((m) => (
        <button key={m} className={mode === m ? "on" : ""} disabled={!!robot?.estop} onClick={() => set(m)}>
          {m}
        </button>
      ))}
    </div>
  );
}

function LinkPill() {
  const socket = useLive((s) => s.socket);
  const status = useLive((s) => s.status);
  const robot = useLive((s) => s.robot);
  if (socket !== "open") {
    return (
      <span className="pill danger">
        <span className="dot" /> Server offline
      </span>
    );
  }
  if (!status?.connected) {
    return (
      <span className="pill">
        <span className="dot" style={{ background: "var(--text-3)" }} /> No robot
      </span>
    );
  }
  const hbBad = robot && robot.heartbeat_ok === false;
  return (
    <span className={`pill ${hbBad ? "warn" : "ok"}`} title={hbBad ? "Robot is not receiving heartbeats" : "Connected"}>
      <span className="dot" />
      {status.robot?.name ?? "Robot"}
      <span style={{ opacity: 0.7 }}>· {status.link?.kind}</span>
      {status.latency_ms != null && <span className="mono" style={{ opacity: 0.7 }}>· {status.latency_ms.toFixed(0)} ms</span>}
    </span>
  );
}

export function App() {
  const route = useRoute();
  const toasts = useToasts();
  const [theme, toggleTheme] = useTheme();
  const status = useLive((s) => s.status);
  const robot = useLive((s) => s.robot);

  useEffect(() => live.start(), []);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (isTyping(e)) return;
      if (e.code === "Space" && live.state.status?.connected) {
        e.preventDefault();
        estop();
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);

  const nav = (page: string, label: string, href: string, kbd?: string) => (
    <a className={`nav-item ${route.page === page ? "active" : ""}`} href={href}>
      <NavIcon page={page} />
      <span>{label}</span>
      {kbd && <span className="kbd">{kbd}</span>}
    </a>
  );

  return (
    <div className="shell">
      <aside className="rail">
        <div className="brand">
          <div className="brand-mark" />
          <span>Ward Sim</span>
        </div>
        {nav("live", "Live", "#/live")}
        {nav("replay", "Replay", "#/replay")}
        {nav("library", "Library", "#/library")}
        <div className="nav-section">Coming next</div>
        {["Datasets", "Training", "Evaluation", "Simulator"].map((n) => (
          <div key={n} className="nav-item" style={{ opacity: 0.4, cursor: "default" }} title="Planned in a later milestone (see SPEC.md)">
            <NavIcon page="soon" />
            <span>{n}</span>
          </div>
        ))}
        <div className="rail-foot">
          <button className="nav-item" onClick={toggleTheme}>
            <NavIcon page="theme" />
            <span>{theme === "dark" ? "Light mode" : "Dark mode"}</span>
          </button>
        </div>
      </aside>
      <header className="topbar">
        <LinkPill />
        <ModeControl />
        <RecordButton />
        <div className="spacer" />
        {robot?.estop && (
          <button className="btn sm" onClick={() => live.command("reset_estop")}>
            Reset e-stop
          </button>
        )}
        <button className={`estop ${robot?.estop ? "latched" : ""}`} onClick={estop} disabled={!status?.connected} title="Emergency stop (Space)">
          E-STOP
        </button>
      </header>
      <main className="page">
        {route.page === "live" && <LiveView />}
        {route.page === "library" && <LibraryView onOpen={(id) => go(`/replay/${encodeURIComponent(id)}`)} />}
        {route.page === "replay" && <ReplayView id={route.id} />}
      </main>
      <div className="toast-wrap">
        {toasts.map((t) => (
          <div key={t.id} className={`toast ${t.kind === "error" ? "error" : ""}`}>
            {t.text}
          </div>
        ))}
      </div>
    </div>
  );
}

function NavIcon({ page }: { page: string }) {
  const p = { width: 16, height: 16, viewBox: "0 0 16 16", fill: "none", stroke: "currentColor", strokeWidth: 1.4, strokeLinecap: "round" as const, strokeLinejoin: "round" as const };
  switch (page) {
    case "live":
      return (
        <svg {...p}>
          <circle cx="8" cy="8" r="2.2" />
          <path d="M3.5 3.5a6.4 6.4 0 0 0 0 9M12.5 3.5a6.4 6.4 0 0 1 0 9" />
        </svg>
      );
    case "replay":
      return (
        <svg {...p}>
          <path d="M5.5 4.2v7.6L12 8z" />
        </svg>
      );
    case "library":
      return (
        <svg {...p}>
          <rect x="2.5" y="3" width="11" height="3" rx="1" />
          <rect x="2.5" y="7.5" width="11" height="3" rx="1" />
          <path d="M2.5 13h11" />
        </svg>
      );
    case "theme":
      return (
        <svg {...p}>
          <path d="M8 2.5a5.5 5.5 0 1 0 5.5 5.5A4.3 4.3 0 0 1 8 2.5z" />
        </svg>
      );
    default:
      return (
        <svg {...p}>
          <circle cx="8" cy="8" r="5" strokeDasharray="2 2" />
        </svg>
      );
  }
}
