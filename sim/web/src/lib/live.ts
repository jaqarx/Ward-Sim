// Live connection to the sim server (/api/live) and a tiny external store for React.

import { useSyncExternalStore } from "react";
import type { LiveStatus, RobotManifest } from "./api";
import { decodeFrame, parsePcd, type PointCloud, type RobotMessage } from "./protocol";

export interface LogEntry {
  key: number;
  t_ns: number;
  kind: string; // command | ack | result | log | event | error
  level: "info" | "warn" | "error" | "ok";
  text: string;
}

export interface Pose {
  x: number;
  y: number;
  yaw: number;
}

export interface LiveState {
  socket: "connecting" | "open" | "closed";
  status: LiveStatus | null;
  manifest: RobotManifest | null;
  robot: Record<string, any> | null; // last "state" telemetry
  cameraUrl: string | null;
  cameraMeta: Record<string, any> | null;
  cameraFps: number;
  lidar: PointCloud | null;
  range: number | null;
  trail: Pose[];
  gtTrail: Pose[];
  log: LogEntry[];
  libraryVersion: number;
}

const TRAIL_MAX = 1500;
const LOG_MAX = 300;

class LiveStore {
  state: LiveState = {
    socket: "closed",
    status: null,
    manifest: null,
    robot: null,
    cameraUrl: null,
    cameraMeta: null,
    cameraFps: 0,
    lidar: null,
    range: null,
    trail: [],
    gtTrail: [],
    log: [],
    libraryVersion: 0,
  };
  private ws: WebSocket | null = null;
  private listeners = new Set<() => void>();
  private hb: number | null = null;
  private retry = 0;
  private logKey = 0;
  private sent = new Map<string, string>();
  private frameTimes: number[] = [];
  private lastRejected = "";

  start() {
    if (this.ws) return;
    this.open();
  }

  private open() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${location.host}/api/live`);
    ws.binaryType = "arraybuffer";
    this.ws = ws;
    this.set({ socket: "connecting" });
    ws.onopen = () => {
      this.retry = 0;
      this.set({ socket: "open" });
      // Heartbeat: if this tab closes or stalls, the robot stops within 500 ms.
      this.hb = window.setInterval(() => this.send({ type: "heartbeat" }), 200);
    };
    ws.onclose = (ev) => {
      if (ev.code === 4401) {
        location.href = "/login";
        return;
      }
      if (this.hb) window.clearInterval(this.hb);
      this.hb = null;
      this.ws = null;
      this.set({ socket: "closed" });
      const delay = Math.min(5000, 300 * 2 ** this.retry++);
      window.setTimeout(() => this.open(), delay);
    };
    ws.onmessage = (ev) => {
      if (typeof ev.data === "string") this.onJson(JSON.parse(ev.data));
      else this.onBinary(ev.data as ArrayBuffer);
    };
  }

  send(obj: unknown) {
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(obj));
  }

  command(name: string, params: Record<string, unknown> = {}) {
    this.send({ type: "command", name, params });
  }

  subscribe = (fn: () => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };

  getSnapshot = () => this.state;

  private set(patch: Partial<LiveState>) {
    this.state = { ...this.state, ...patch };
    this.listeners.forEach((l) => l());
  }

  clearTrail() {
    this.set({ trail: [], gtTrail: [] });
  }

  private pushLog(kind: string, level: LogEntry["level"], text: string, t_ns = Date.now() * 1e6) {
    const log = [...this.state.log, { key: this.logKey++, t_ns, kind, level, text }];
    if (log.length > LOG_MAX) log.splice(0, log.length - LOG_MAX);
    this.set({ log });
  }

  private onJson(msg: RobotMessage & Record<string, any>) {
    const m = msg as Record<string, any>;
    switch (m.type) {
      case "status": {
        const was = this.state.status?.connected;
        this.set({ status: m.status as LiveStatus });
        if (!m.status.connected) this.set({ manifest: null, robot: null, cameraUrl: null, lidar: null, range: null });
        if (was && !m.status.connected && m.status.last_error) this.pushLog("link", "error", m.status.last_error);
        if (!was && m.status.connected) this.clearTrail();
        return;
      }
      case "manifest":
        this.set({ manifest: m.manifest });
        return;
      case "library_changed":
        this.set({ libraryVersion: this.state.libraryVersion + 1 });
        return;
      case "sent":
        this.sent.set(m.id, m.name);
        if (this.sent.size > 200) this.sent.delete(this.sent.keys().next().value as string);
        this.pushLog("command", "info", `→ ${m.name} ${fmtParams(m.params)}`);
        return;
      case "command_error":
        this.pushLog("command", "error", `${m.name}: ${m.detail}`);
        return;
      case "robot":
        this.onRobot(msg);
        return;
    }
  }

  private onRobot(m: RobotMessage) {
    const t = m.t_ns ?? Date.now() * 1e6;
    if (m.kind === "ack" || m.kind === "result") {
      const name = this.sent.get(m.command_id ?? "") ?? (m.command_id?.startsWith("c-") ? "teleop" : m.command_id ?? "?");
      if (m.kind === "ack" && m.status === "ok") return; // keep the log quiet; failures and results are what matter
      if (m.status === "rejected") {
        const text = `${name} rejected: ${m.detail ?? ""}`;
        if (text === this.lastRejected) return; // teleop streams repeat the same rejection
        this.lastRejected = text;
        window.setTimeout(() => (this.lastRejected = ""), 1500);
        this.pushLog("ack", "error", text, t);
        return;
      }
      this.pushLog(m.kind, m.status === "done" || m.status === "ok" ? "ok" : "warn", `${name} ${m.status}${m.detail ? `: ${m.detail}` : ""}${m.data ? " " + fmtParams(m.data) : ""}`, t);
      return;
    }
    const topic = m.topic ?? "";
    const d = m.data ?? {};
    if (topic === "state") {
      this.set({ robot: d, range: d.range_m ?? this.state.range });
    } else if (topic.startsWith("odometry/")) {
      const trail = [...this.state.trail, { x: d.x, y: d.y, yaw: d.yaw }];
      if (trail.length > TRAIL_MAX) trail.splice(0, trail.length - TRAIL_MAX);
      const patch: Partial<LiveState> = { trail };
      if (d.gt) {
        const gt = [...this.state.gtTrail, { x: d.gt.x, y: d.gt.y, yaw: d.gt.yaw }];
        if (gt.length > TRAIL_MAX) gt.splice(0, gt.length - TRAIL_MAX);
        patch.gtTrail = gt;
      }
      this.set(patch);
    } else if (topic.startsWith("range/")) {
      this.set({ range: d.range_m });
    } else if (topic === "log") {
      this.pushLog("log", (d.level === "warn" ? "warn" : d.level === "error" ? "error" : "info"), `${d.source ? d.source + ": " : ""}${d.msg}`, t);
    } else if (topic.startsWith("event/")) {
      const level = topic === "event/collision" || topic === "event/estop" ? (d.active === false ? "ok" : "error") : topic === "event/intervention" ? "warn" : "info";
      this.pushLog("event", level, `${topic.slice(6)} ${fmtParams(d)}`, t);
    }
  }

  private onBinary(buf: ArrayBuffer) {
    const { header, payload } = decodeFrame(buf);
    const topic = header.topic ?? "";
    if (topic.startsWith("camera/")) {
      const blob = new Blob([payload as BlobPart], { type: "image/jpeg" });
      const url = URL.createObjectURL(blob);
      const old = this.state.cameraUrl;
      const now = performance.now();
      this.frameTimes.push(now);
      while (this.frameTimes.length && now - this.frameTimes[0] > 2000) this.frameTimes.shift();
      this.set({ cameraUrl: url, cameraMeta: header.data ?? null, cameraFps: this.frameTimes.length / 2 });
      if (old) window.setTimeout(() => URL.revokeObjectURL(old), 1000);
    } else if (topic.startsWith("lidar/")) {
      try {
        this.set({ lidar: parsePcd(payload) });
      } catch {
        /* ignore malformed scans */
      }
    }
  }
}

export function fmtParams(p: unknown): string {
  if (!p || typeof p !== "object") return "";
  const entries = Object.entries(p as Record<string, unknown>).filter(([, v]) => v !== null && v !== undefined);
  if (!entries.length) return "";
  return entries
    .map(([k, v]) => `${k}=${typeof v === "number" ? +v.toFixed(3) : typeof v === "object" ? JSON.stringify(v) : v}`)
    .join(" ");
}

export const live = new LiveStore();

export function useLive<T>(select: (s: LiveState) => T): T {
  const s = useSyncExternalStore(live.subscribe, live.getSnapshot);
  return select(s);
}
