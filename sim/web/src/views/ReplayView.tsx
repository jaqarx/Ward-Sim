import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api, assetUrl, type SegmentEvent, type SegmentSummary, type Timeline } from "../lib/api";
import { parsePcd, type PointCloud } from "../lib/protocol";
import { fmtParams } from "../lib/live";
import { go, toast } from "../lib/ui";
import { deg, fmtBytes, fmtClock, fmtDate, fmtDuration } from "../lib/format";
import { Bev } from "../components/Bev";
import { isTyping } from "../components/Teleop";

const SPEEDS = [0.25, 0.5, 1, 2, 4];

/** Index of the last element <= x in a sorted array, or -1. */
export function lastLE(arr: ArrayLike<number>, x: number): number {
  let lo = 0;
  let hi = arr.length - 1;
  let ans = -1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (arr[mid] <= x) {
      ans = mid;
      lo = mid + 1;
    } else hi = mid - 1;
  }
  return ans;
}

const LISTED = (e: SegmentEvent) =>
  (e.topic === "command" && e.data.name !== "teleop") ||
  (e.topic === "ack" && e.data.status !== "ok") ||
  e.topic === "result" ||
  e.topic.startsWith("event/") ||
  e.topic === "log";

function describe(e: SegmentEvent): { kind: string; text: string; level: string } {
  const d = e.data;
  if (e.topic === "command") return { kind: "command", text: `→ ${d.name} ${fmtParams(d.params)}`, level: "info" };
  if (e.topic === "ack") return { kind: "ack", text: `${d.command_id} ${d.status}${d.detail ? `: ${d.detail}` : ""}`, level: d.status === "rejected" ? "rejected" : "warn" };
  if (e.topic === "result") return { kind: "result", text: `${d.command_id} ${d.status} ${fmtParams(d.data)}`, level: "info" };
  if (e.topic === "log") return { kind: "log", text: `${d.source ? d.source + ": " : ""}${d.msg}`, level: d.level ?? "info" };
  const level = e.topic === "event/collision" ? "error" : e.topic === "event/intervention" ? "warn" : "info";
  return { kind: "event", text: `${e.topic.slice(6)} ${fmtParams(d)}`, level };
}

// ---------------------------------------------------------------- timeline canvas

interface Lane {
  label: string;
  draw: (g: CanvasRenderingContext2D, x: (t: number) => number, y0: number, h: number, colors: Record<string, string>) => void;
}

function TimelineCanvas({ dur, t, lanes, onSeek }: { dur: number; t: number; lanes: Lane[]; onSeek: (t: number) => void }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const LABEL = 84;
  const LANE_H = 22;
  const height = lanes.length * LANE_H + 18;
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = devicePixelRatio || 1;
    const w = c.clientWidth;
    c.width = w * dpr;
    c.height = height * dpr;
    const g = c.getContext("2d")!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const css = getComputedStyle(document.documentElement);
    const colors = {
      text: css.getPropertyValue("--text").trim(),
      faint: css.getPropertyValue("--text-3").trim(),
      line: css.getPropertyValue("--line").trim(),
      danger: css.getPropertyValue("--danger").trim(),
      warn: css.getPropertyValue("--warn").trim(),
      ok: css.getPropertyValue("--ok").trim(),
      info: css.getPropertyValue("--info").trim(),
      surface2: css.getPropertyValue("--surface-2").trim(),
    };
    g.clearRect(0, 0, w, height);
    const x = (tt: number) => LABEL + (tt / Math.max(dur, 1e-6)) * (w - LABEL - 8);
    g.font = "11px Inter, system-ui, sans-serif";
    lanes.forEach((lane, i) => {
      const y0 = 4 + i * LANE_H;
      g.fillStyle = colors.faint;
      g.fillText(lane.label, 8, y0 + 14);
      g.fillStyle = colors.surface2;
      g.fillRect(LABEL, y0 + 3, w - LABEL - 8, LANE_H - 6);
      lane.draw(g, x, y0 + 3, LANE_H - 6, colors);
    });
    // time axis
    g.fillStyle = colors.faint;
    const yAxis = height - 3;
    const step = dur > 120 ? 30 : dur > 40 ? 10 : 5;
    for (let s = 0; s <= dur; s += step) g.fillText(`${s}s`, x(s) - 6, yAxis);
    // playhead
    g.strokeStyle = colors.text;
    g.lineWidth = 1.5;
    g.beginPath();
    g.moveTo(x(t), 0);
    g.lineTo(x(t), height - 14);
    g.stroke();
  });
  const seek = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const r = e.currentTarget.getBoundingClientRect();
    const frac = (e.clientX - r.left - LABEL) / (r.width - LABEL - 8);
    onSeek(Math.max(0, Math.min(dur, frac * dur)));
  };
  return (
    <canvas
      ref={ref}
      className="timeline"
      style={{ height }}
      onPointerDown={(e) => {
        e.currentTarget.setPointerCapture(e.pointerId);
        seek(e);
      }}
      onPointerMove={(e) => e.buttons && seek(e)}
    />
  );
}

// ---------------------------------------------------------------- picker

function Picker() {
  const [segs, setSegs] = useState<SegmentSummary[] | null>(null);
  useEffect(() => {
    api.library().then((r) => setSegs(r.segments)).catch((e) => toast(e.message, "error"));
  }, []);
  return (
    <div className="stack">
      <div className="page-head">
        <div>
          <h1>Replay</h1>
          <p>Pick a segment to play back camera, motion, sensors and every command on one timeline.</p>
        </div>
      </div>
      <div className="card">
        {segs === null ? (
          <div className="empty">Loading…</div>
        ) : segs.length === 0 ? (
          <div className="empty">
            No segments yet. <a href="#/library">Generate a sample</a> or record a live session.
          </div>
        ) : (
          <table className="table">
            <tbody>
              {segs.slice(0, 40).map((s) => (
                <tr key={s.segment_id} className="clickable" onClick={() => go(`/replay/${encodeURIComponent(s.segment_id)}`)}>
                  <td className="num">{fmtDate(s.start_time_ns)}</td>
                  <td className="mono">{s.segment_id}</td>
                  <td>{fmtDuration(s.duration_s)}</td>
                  <td className="faint">{s.recorded_by}</td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
      </div>
    </div>
  );
}

// ---------------------------------------------------------------- curation

function Curation({ tl, onSaved }: { tl: Timeline; onSaved: (s: SegmentSummary) => void }) {
  const [quality, setQuality] = useState(tl.quality);
  const [tags, setTags] = useState(tl.tags.join(", "));
  const [notes, setNotes] = useState(tl.notes);
  const dirty = quality !== tl.quality || tags !== tl.tags.join(", ") || notes !== tl.notes;
  const save = async () => {
    try {
      const s = await api.curate(tl.segment_id, { quality, tags: tags.split(",").map((t) => t.trim()).filter(Boolean), notes });
      onSaved(s);
      toast("Saved");
    } catch (e) {
      toast((e as Error).message, "error");
    }
  };
  return (
    <div className="card">
      <div className="card-head">
        <span className="card-title">Review</span>
        <span className="card-sub">quality and tags are used to build datasets later</span>
      </div>
      <div className="card-body stack" style={{ gap: 12 }}>
        <div className="seg">
          {(["unreviewed", "good", "bad"] as const).map((q) => (
            <button key={q} className={quality === q ? "on" : ""} onClick={() => setQuality(q)}>
              {q}
            </button>
          ))}
        </div>
        <div className="field">
          <label>Tags</label>
          <input className="input" placeholder="hallway, turn_left, obstacle" value={tags} onChange={(e) => setTags(e.target.value)} />
        </div>
        <div className="field">
          <label>Notes</label>
          <textarea className="input" style={{ fontFamily: "var(--font)", fontSize: 13 }} value={notes} onChange={(e) => setNotes(e.target.value)} />
        </div>
        <div className="row">
          <button className="btn primary sm" disabled={!dirty} onClick={save}>
            Save review
          </button>
        </div>
      </div>
    </div>
  );
}

// ---------------------------------------------------------------- player

function Player({ id }: { id: string }) {
  const [tl, setTl] = useState<Timeline | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [t, setT] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  const [autoNext, setAutoNext] = useState(true);
  const [showGt, setShowGt] = useState(false);
  const [returns, setReturns] = useState<"both" | "0" | "1">("both");
  const [lidar, setLidar] = useState<PointCloud | null>(null);
  const tRef = useRef(0);
  const pcdCache = useRef(new Map<string, PointCloud>());
  const listRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    api
      .timeline(id)
      .then((x) => {
        setTl(x);
        if (sessionStorage.getItem("ward-autoplay") === "1") {
          sessionStorage.removeItem("ward-autoplay");
          setPlaying(true);
        }
      })
      .catch((e) => setError(e.message));
  }, [id]);

  const d = useMemo(() => {
    if (!tl) return null;
    const start = tl.start_time_ns;
    const rel = (ns: number) => (ns - start) / 1e9;
    const cams = tl.events.filter((e) => e.topic.startsWith("camera/") && e.data.ref);
    const lidars = tl.events.filter((e) => e.topic.startsWith("lidar/") && e.data.ref);
    const states = tl.events.filter((e) => e.topic === "state");
    const ranges = tl.events.filter((e) => e.topic.startsWith("range/"));
    const listed = tl.events.filter(LISTED);
    const teleop = tl.events.filter((e) => e.topic === "command" && e.data.name === "teleop");
    const odom = tl.odometry;
    const dur = Math.max(tl.duration_s ?? 0, tl.events.length ? rel(tl.events[tl.events.length - 1].t_ns) : 0);
    return {
      dur,
      cams,
      camT: cams.map((e) => rel(e.t_ns)),
      lidars,
      lidarT: lidars.map((e) => rel(e.t_ns)),
      states,
      stateT: states.map((e) => rel(e.t_ns)),
      ranges,
      rangeT: ranges.map((e) => rel(e.t_ns)),
      listed,
      listedT: listed.map((e) => rel(e.t_ns)),
      teleopT: teleop.map((e) => rel(e.t_ns)),
      odom,
      odomT: odom.map((o) => rel(o.t_ns)),
      trail: odom.map((o) => ({ x: o.x, y: o.y, yaw: o.yaw })),
      gt: odom.filter((o) => o.gt).map((o) => ({ x: o.gt!.x, y: o.gt!.y, yaw: o.gt!.yaw })),
      ctrlT: tl.controls.map((c) => rel(c.t_ns)),
      rel,
    };
  }, [tl]);

  const seek = useCallback(
    (x: number) => {
      if (!d) return;
      const v = Math.max(0, Math.min(d.dur, x));
      tRef.current = v;
      setT(v);
    },
    [d],
  );

  // playback clock
  useEffect(() => {
    if (!playing || !d) return;
    let raf = 0;
    let last = performance.now();
    const loop = (now: number) => {
      const next = tRef.current + ((now - last) / 1000) * speed;
      last = now;
      if (next >= d.dur) {
        seek(d.dur);
        setPlaying(false);
        if (autoNext && tl?.next_segment) {
          sessionStorage.setItem("ward-autoplay", "1");
          go(`/replay/${encodeURIComponent(tl.next_segment)}`);
        }
        return;
      }
      seek(next);
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => cancelAnimationFrame(raf);
  }, [playing, speed, d, seek, autoNext, tl]);

  const camIdx = d ? lastLE(d.camT, t) : -1;
  const camRef = d && camIdx >= 0 ? d.cams[camIdx].data.ref : null;
  const camMeta = d && camIdx >= 0 ? d.cams[camIdx].data : null;

  // prefetch upcoming frames so playback doesn't flicker
  useEffect(() => {
    if (!d || camIdx < 0) return;
    for (let k = 1; k <= 10; k++) {
      const e = d.cams[camIdx + k];
      if (e) new Image().src = assetUrl(id, e.data.ref);
    }
  }, [d, camIdx, id]);

  const lidarIdx = d ? lastLE(d.lidarT, t) : -1;
  const lidarRef = d && lidarIdx >= 0 ? d.lidars[lidarIdx].data.ref : null;
  useEffect(() => {
    if (!lidarRef) return setLidar(null);
    const cached = pcdCache.current.get(lidarRef);
    if (cached) return setLidar(cached);
    let cancelled = false;
    fetch(assetUrl(id, lidarRef))
      .then((r) => r.arrayBuffer())
      .then((b) => {
        const pc = parsePcd(new Uint8Array(b));
        const cache = pcdCache.current;
        cache.set(lidarRef, pc);
        if (cache.size > 60) cache.delete(cache.keys().next().value as string);
        if (!cancelled) setLidar(pc);
      })
      .catch(() => undefined);
    return () => {
      cancelled = true;
    };
  }, [lidarRef, id]);

  const odomIdx = d ? lastLE(d.odomT, t) : -1;
  const pose = d && odomIdx >= 0 ? d.trail[odomIdx] : null;
  const trail = useMemo(() => (d && odomIdx >= 0 ? d.trail.slice(0, odomIdx + 1) : []), [d, odomIdx]);
  const ahead = useMemo(() => (d && odomIdx >= 0 ? d.trail.slice(odomIdx) : []), [d, odomIdx]);
  const gtTrail = useMemo(() => (d && showGt ? d.gt.slice(0, odomIdx + 1) : undefined), [d, showGt, odomIdx]);
  const state = d ? d.states[lastLE(d.stateT, t)]?.data : null;
  const range = d ? d.ranges[lastLE(d.rangeT, t)]?.data?.range_m : null;
  const listIdx = d ? lastLE(d.listedT, t) : -1;

  useEffect(() => {
    if (!playing || listIdx < 0) return;
    const el = listRef.current?.querySelector<HTMLElement>(`[data-i="${listIdx}"]`);
    el?.scrollIntoView({ block: "nearest" });
  }, [listIdx, playing]);

  // keyboard: K play/pause, J/L -/+5 s, , . step a frame
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (isTyping(e) || !d) return;
      if (e.key === "k" || e.key === "K") setPlaying((p) => !p);
      else if (e.key === "j" || e.key === "J") seek(tRef.current - 5);
      else if (e.key === "l" || e.key === "L") seek(tRef.current + 5);
      else if (e.key === "," || e.key === ".") {
        setPlaying(false);
        const i = lastLE(d.camT, tRef.current + 1e-6);
        const j = e.key === "," ? Math.max(0, i - 1) : Math.min(d.camT.length - 1, i + 1);
        if (j >= 0 && d.camT.length) seek(d.camT[j]);
      } else return;
      e.preventDefault();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [d, seek]);

  const lanes: Lane[] = useMemo(() => {
    if (!d || !tl) return [];
    const ticks = (ts: number[], color: string) => (g: CanvasRenderingContext2D, x: (t: number) => number, y0: number, h: number, c: Record<string, string>) => {
      g.fillStyle = c[color] ?? color;
      let lastX = -10;
      for (const tt of ts) {
        const px = x(tt);
        if (px - lastX < 1) continue;
        g.fillRect(px, y0 + 3, 1, h - 6);
        lastX = px;
      }
    };
    const out: Lane[] = [{ label: "Camera", draw: ticks(d.camT, "faint") }];
    if (d.lidarT.length) out.push({ label: "Lidar", draw: ticks(d.lidarT, "faint") });
    out.push({
      label: "Speed",
      draw: (g, x, y0, h, c) => {
        const vmax = Math.max(0.3, ...d.odom.map((o) => Math.abs(o.v)));
        const line = (vals: number[], ts: number[], color: string, dash: number[] = []) => {
          g.strokeStyle = color;
          g.lineWidth = 1.2;
          g.setLineDash(dash);
          g.beginPath();
          vals.forEach((v, i) => {
            const px = x(ts[i]);
            const py = y0 + h / 2 - (v / vmax) * (h / 2 - 1);
            if (i) g.lineTo(px, py);
            else g.moveTo(px, py);
          });
          g.stroke();
          g.setLineDash([]);
        };
        line(tl.controls.map((r) => r.cmd_linear), d.ctrlT, c.faint, [2, 2]);
        line(d.odom.map((o) => o.v), d.odomT, c.text);
      },
    });
    out.push({
      label: "Teleop",
      draw: (g, x, y0, h, c) => {
        g.fillStyle = c.text;
        g.globalAlpha = 0.18;
        for (let i = 0; i < d.teleopT.length; i++) {
          const a = d.teleopT[i];
          const b = d.teleopT[i + 1] !== undefined && d.teleopT[i + 1] - a < 0.3 ? d.teleopT[i + 1] : a + 0.05;
          g.fillRect(x(a), y0 + 3, Math.max(1, x(b) - x(a)), h - 6);
        }
        g.globalAlpha = 1;
      },
    });
    const evs = d.listed.map((e, i) => ({ e, t: d.listedT[i] }));
    out.push({
      label: "Commands",
      draw: (g, x, y0, h, c) => {
        for (const { e, t: tt } of evs) {
          if (e.topic !== "command" && e.topic !== "ack" && e.topic !== "result") continue;
          g.fillStyle = e.topic === "ack" ? c.danger : c.info;
          g.fillRect(x(tt) - 1, y0 + 2, 2, h - 4);
        }
      },
    });
    out.push({
      label: "Events",
      draw: (g, x, y0, h, c) => {
        for (const { e, t: tt } of evs) {
          if (!e.topic.startsWith("event/") && e.topic !== "log") continue;
          const lvl = describe(e).level;
          if (e.topic === "log" && lvl === "info") continue;
          g.fillStyle = lvl === "error" ? c.danger : lvl === "warn" ? c.warn : c.ok;
          g.beginPath();
          g.arc(x(tt), y0 + h / 2, 4, 0, Math.PI * 2);
          g.fill();
        }
      },
    });
    return out;
  }, [d, tl]);

  if (error) return <div className="empty">Could not load {id}: {error}</div>;
  if (!tl || !d) return <div className="empty">Loading {id}…</div>;
  const m = tl.metrics ?? {};
  const camSensor = Object.entries<any>(m.sensors ?? {}).find(([k]) => k.startsWith("camera/"))?.[1];

  return (
    <div className="stack">
      <div className="page-head">
        <div>
          <h1>Replay</h1>
          <p>
            <span className="mono">{tl.segment_id}</span>
            <span className="faint">
              {" "}
              · {tl.robot_id} · {tl.recorded_by} · {fmtDate(tl.start_time_ns)}
              {tl.partial && " · partial"}
            </span>
          </p>
        </div>
        <div className="spacer" />
        <button className="btn" disabled={!tl.previous_segment} onClick={() => go(`/replay/${encodeURIComponent(tl.previous_segment!)}`)}>
          ← Previous
        </button>
        <button className="btn" disabled={!tl.next_segment} onClick={() => go(`/replay/${encodeURIComponent(tl.next_segment!)}`)}>
          Next →
        </button>
      </div>

      <div className="live-grid">
        <div className="stack">
          <div className="card">
            <div className="card-body" style={{ paddingBottom: 0 }}>
              <div className="card-media" style={{ borderRadius: 10, overflow: "hidden" }}>
                {camRef ? <img src={assetUrl(id, camRef)} alt="Camera frame" /> : <div className="empty">No camera frame yet</div>}
                {camMeta && (
                  <div className="overlay">
                    frame {camIdx + 1}/{d.cams.length} · head {camMeta.head_pan_deg}°/{camMeta.head_tilt_deg}°
                  </div>
                )}
              </div>
            </div>
            <div style={{ padding: "12px 8px 4px" }}>
              <TimelineCanvas dur={d.dur} t={t} lanes={lanes} onSeek={seek} />
            </div>
            <div className="transport">
              <button className="btn primary icon" onClick={() => (t >= d.dur - 1e-3 ? (seek(0), setPlaying(true)) : setPlaying(!playing))} title="Play / pause (K)">
                {playing ? "❚❚" : "▶"}
              </button>
              <button className="btn icon ghost" title="Previous frame (,)" onClick={() => window.dispatchEvent(new KeyboardEvent("keydown", { key: "," }))}>
                ‹
              </button>
              <button className="btn icon ghost" title="Next frame (.)" onClick={() => window.dispatchEvent(new KeyboardEvent("keydown", { key: "." }))}>
                ›
              </button>
              <span className="mono">
                {fmtClock(t)} <span className="faint">/ {fmtClock(d.dur)}</span>
              </span>
              <div className="spacer" style={{ flex: 1 }} />
              <div className="seg">
                {SPEEDS.map((s) => (
                  <button key={s} className={speed === s ? "on" : ""} onClick={() => setSpeed(s)}>
                    {s}×
                  </button>
                ))}
              </div>
              <label className="row tight faint" style={{ fontSize: 12 }} title="Continue into the next segment of the session">
                <button className={`switch ${autoNext ? "on" : ""}`} onClick={() => setAutoNext(!autoNext)} aria-pressed={autoNext} />
                auto-next
              </label>
            </div>
          </div>

          <div className="card">
            <div className="card-head">
              <span className="card-title">Bird's-eye view</span>
              <span className="card-sub">solid: driven so far · dotted: still to come</span>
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
              {d.gt.length > 0 && (
                <button className={`btn sm ${showGt ? "primary" : ""}`} onClick={() => setShowGt(!showGt)} title="Simulator ground truth vs. the robot's own odometry estimate">
                  Ground truth
                </button>
              )}
            </div>
            <div className="card-body" style={{ paddingTop: 10 }}>
              <Bev trail={trail} ahead={ahead} gtTrail={gtTrail} pose={pose} range={range} lidar={lidar} returns={returns} height={320} />
            </div>
          </div>
        </div>

        <div className="stack">
          <div className="card">
            <div className="card-head" style={{ paddingBottom: 12 }}>
              <span className="card-title">State at playhead</span>
            </div>
            <div className="kv">
              <div>
                <div className="k">Mode</div>
                <div className="v">{state?.mode ?? "—"}</div>
              </div>
              <div>
                <div className="k">Speed</div>
                <div className="v">
                  {state?.velocity?.linear?.toFixed(2) ?? "—"}
                  <small>m/s</small>
                </div>
              </div>
              <div>
                <div className="k">Yaw rate</div>
                <div className="v">
                  {state?.velocity?.angular?.toFixed(2) ?? "—"}
                  <small>rad/s</small>
                </div>
              </div>
              <div>
                <div className="k">Heading</div>
                <div className="v">
                  {pose ? deg(pose.yaw).toFixed(0) : "—"}
                  <small>°</small>
                </div>
              </div>
              <div>
                <div className="k">Front range</div>
                <div className="v">
                  {range?.toFixed(2) ?? "—"}
                  <small>m</small>
                </div>
              </div>
              <div>
                <div className="k">Bumper</div>
                <div className="v">{state?.bump ? <span style={{ color: "var(--danger)" }}>contact</span> : "clear"}</div>
              </div>
            </div>
          </div>

          <div className="card">
            <div className="card-head" style={{ paddingBottom: 10 }}>
              <span className="card-title">Events</span>
              <span className="card-sub">{d.listed.length} · click to jump</span>
            </div>
            <div className="log" ref={listRef} style={{ maxHeight: 300, borderTop: "1px solid var(--line)" }}>
              {d.listed.length === 0 && <div className="empty">No commands or events in this segment.</div>}
              {d.listed.map((e, i) => {
                const x = describe(e);
                return (
                  <div key={e.seq} data-i={i} className={`log-row clickable ${x.level} ${i === listIdx ? "current" : ""}`} onClick={() => seek(d.listedT[i])}>
                    <span className="t">{fmtClock(d.listedT[i])}</span>
                    <span className="faint">{x.kind}</span>
                    <span className="m">{x.text}</span>
                  </div>
                );
              })}
            </div>
          </div>

          <div className="card">
            <div className="card-head" style={{ paddingBottom: 12 }}>
              <span className="card-title">Segment metrics</span>
            </div>
            <div className="kv">
              <div>
                <div className="k">Length</div>
                <div className="v">{fmtDuration(tl.duration_s)}</div>
              </div>
              <div>
                <div className="k">Distance</div>
                <div className="v">
                  {m.distance_m?.toFixed(1) ?? "—"}
                  <small>m</small>
                </div>
              </div>
              <div>
                <div className="k">Avg speed</div>
                <div className="v">
                  {m.avg_speed_mps?.toFixed(2) ?? "—"}
                  <small>m/s</small>
                </div>
              </div>
              <div>
                <div className="k">Collisions</div>
                <div className="v" style={{ color: tl.collisions ? "var(--danger)" : undefined }}>{tl.collisions}</div>
              </div>
              <div>
                <div className="k">Camera</div>
                <div className="v">
                  {camSensor?.fps ?? "—"}
                  <small>fps</small>
                </div>
              </div>
              <div>
                <div className="k">Dropped</div>
                <div className="v">{camSensor?.dropped_estimate ?? "—"}</div>
              </div>
              <div>
                <div className="k">Size</div>
                <div className="v" style={{ fontSize: 14 }}>{fmtBytes(tl.bytes)}</div>
              </div>
              <div>
                <div className="k">Sequence</div>
                <div className="v">#{tl.sequence}</div>
              </div>
            </div>
          </div>

          <Curation key={tl.segment_id} tl={tl} onSaved={(s) => setTl({ ...tl, ...s })} />
        </div>
      </div>
    </div>
  );
}

export function ReplayView({ id }: { id: string | null }) {
  if (!id) return <Picker />;
  return <Player key={id} id={id} />;
}
