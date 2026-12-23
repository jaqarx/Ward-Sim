import { useCallback, useEffect, useMemo, useState } from "react";
import { api, type SegmentSummary } from "../lib/api";
import { useLive } from "../lib/live";
import { toast } from "../lib/ui";
import { fmtBytes, fmtDate, fmtDuration } from "../lib/format";

function SourceTag({ s }: { s: SegmentSummary["recorded_by"] }) {
  return <span className="tag">{s === "robot" ? "on robot" : s === "sim" ? "live" : "virtual"}</span>;
}

function QualityTag({ q }: { q: SegmentSummary["quality"] }) {
  if (q === "unreviewed") return <span className="faint">unreviewed</span>;
  return <span className={`tag ${q === "good" ? "ok" : "danger"}`}>{q}</span>;
}

function SampleModal({ onClose, onDone }: { onClose: () => void; onDone: () => void }) {
  const [duration, setDuration] = useState(60);
  const [segment, setSegment] = useState(30);
  const [seed, setSeed] = useState(Math.floor(Math.random() * 1000));
  const [kin, setKin] = useState("skid_steer");
  const [lidar, setLidar] = useState(false);
  const [busy, setBusy] = useState(false);
  const run = async () => {
    setBusy(true);
    try {
      const job = await api.samples({ duration_s: duration, seed, lidar, segment_s: segment, kinematics: kin });
      for (;;) {
        await new Promise((r) => setTimeout(r, 700));
        const j = await api.job(job.id);
        if (j.status === "done") {
          toast(`Generated ${j.segments?.length ?? 0} segments`);
          break;
        }
        if (j.status === "error") throw new Error(j.error);
      }
      onDone();
      onClose();
    } catch (e) {
      toast((e as Error).message, "error");
      setBusy(false);
    }
  };
  return (
    <div className="modal-back" onClick={busy ? undefined : onClose}>
      <div className="modal" onClick={(e) => e.stopPropagation()}>
        <h2>Generate a sample session</h2>
        <p className="muted" style={{ margin: 0 }}>
          The virtual Ward wanders a generated room under a scripted "remote control" driver, and everything is recorded exactly like a real session.
        </p>
        <div className="form-grid">
          <div className="field">
            <label>Length (s)</label>
            <input className="input mono" type="number" min={5} max={600} value={duration} onChange={(e) => setDuration(Number(e.target.value))} />
          </div>
          <div className="field">
            <label>Segment length (s)</label>
            <input className="input mono" type="number" min={5} max={300} value={segment} onChange={(e) => setSegment(Number(e.target.value))} />
          </div>
          <div className="field">
            <label>Room seed</label>
            <input className="input mono" type="number" value={seed} onChange={(e) => setSeed(Number(e.target.value))} />
          </div>
          <div className="field">
            <label>Drive</label>
            <select className="input" value={kin} onChange={(e) => setKin(e.target.value)}>
              <option value="skid_steer">Skid-steer (kit)</option>
              <option value="ackermann">Car steering</option>
            </select>
          </div>
        </div>
        <div className="row">
          <button className={`switch ${lidar ? "on" : ""}`} onClick={() => setLidar(!lidar)} aria-pressed={lidar} />
          <span>Include virtual 3D lidar</span>
          <span className="faint">(about 3× larger)</span>
        </div>
        <div className="row" style={{ justifyContent: "flex-end" }}>
          <button className="btn ghost" disabled={busy} onClick={onClose}>
            Cancel
          </button>
          <button className="btn primary" disabled={busy} onClick={run}>
            {busy ? "Generating…" : "Generate"}
          </button>
        </div>
      </div>
    </div>
  );
}

export function LibraryView({ onOpen }: { onOpen: (id: string) => void }) {
  const [segments, setSegments] = useState<SegmentSummary[] | null>(null);
  const [path, setPath] = useState("");
  const [source, setSource] = useState("all");
  const [quality, setQuality] = useState("all");
  const [q, setQ] = useState("");
  const [modal, setModal] = useState(false);
  const libraryVersion = useLive((s) => s.libraryVersion);

  const load = useCallback(() => {
    api
      .library()
      .then((r) => {
        setSegments(r.segments);
        setPath(r.library);
      })
      .catch((e) => toast(e.message, "error"));
  }, []);
  useEffect(load, [load, libraryVersion]);

  const filtered = useMemo(
    () =>
      (segments ?? []).filter(
        (s) =>
          (source === "all" || s.recorded_by === source) &&
          (quality === "all" || s.quality === quality) &&
          (!q || s.segment_id.includes(q) || s.session_id.includes(q) || s.tags.some((t) => t.includes(q)) || (s.world ?? "").includes(q)),
      ),
    [segments, source, quality, q],
  );

  const sessions = useMemo(() => {
    const m = new Map<string, SegmentSummary[]>();
    for (const s of filtered) m.set(s.session_id, [...(m.get(s.session_id) ?? []), s]);
    for (const v of m.values()) v.sort((a, b) => a.sequence - b.sequence);
    return [...m.entries()];
  }, [filtered]);

  const totals = useMemo(() => {
    const all = segments ?? [];
    return {
      n: all.length,
      dur: all.reduce((a, s) => a + (s.duration_s ?? 0), 0),
      bytes: all.reduce((a, s) => a + s.bytes, 0),
    };
  }, [segments]);

  const validate = async (id: string) => {
    try {
      const r = await api.validate(id);
      toast(r.ok ? `${id}: valid${r.issues.length ? ` (${r.issues.length} warnings)` : ""}` : `${id}: ${r.issues.filter((i) => i.level === "error").map((i) => i.message).slice(0, 2).join("; ")}`, r.ok ? "info" : "error");
    } catch (e) {
      toast((e as Error).message, "error");
    }
  };

  const remove = async (id: string) => {
    if (!confirm(`Delete ${id} from the library? This removes its folder from disk.`)) return;
    try {
      await api.remove(id);
      load();
    } catch (e) {
      toast((e as Error).message, "error");
    }
  };

  return (
    <div className="stack">
      <div className="page-head">
        <div>
          <h1>Library</h1>
          <p>
            {totals.n} segments · {fmtDuration(totals.dur)} · {fmtBytes(totals.bytes)} <span className="faint mono">· {path}</span>
          </p>
        </div>
        <div className="spacer" />
        <button className="btn" onClick={load}>
          Refresh
        </button>
        <button className="btn primary" onClick={() => setModal(true)}>
          Generate sample
        </button>
      </div>

      <div className="row">
        <div className="seg">
          {[
            ["all", "All"],
            ["robot", "On robot"],
            ["sim", "Live"],
            ["virtual", "Virtual"],
          ].map(([k, l]) => (
            <button key={k} className={source === k ? "on" : ""} onClick={() => setSource(k)}>
              {l}
            </button>
          ))}
        </div>
        <div className="seg">
          {["all", "unreviewed", "good", "bad"].map((k) => (
            <button key={k} className={quality === k ? "on" : ""} onClick={() => setQuality(k)}>
              {k === "all" ? "Any quality" : k}
            </button>
          ))}
        </div>
        <input className="input" style={{ maxWidth: 260 }} placeholder="Search id, tag, world…" value={q} onChange={(e) => setQ(e.target.value)} />
      </div>

      <div className="card">
        {segments === null ? (
          <div className="empty">Loading…</div>
        ) : sessions.length === 0 ? (
          <div className="empty">
            {totals.n ? "No segments match these filters." : "The library is empty. Record a live session, or generate a sample to try replay."}
          </div>
        ) : (
          <table className="table">
            <thead>
              <tr>
                <th>Started</th>
                <th>Segment</th>
                <th>Source</th>
                <th>Length</th>
                <th>Camera</th>
                <th>Lidar</th>
                <th>Collisions</th>
                <th>Size</th>
                <th>Quality</th>
                <th>Tags</th>
                <th />
              </tr>
            </thead>
            <tbody>
              {sessions.map(([sid, segs]) => [
                <tr key={sid}>
                  <td colSpan={11} style={{ background: "var(--surface-2)", fontSize: 12 }}>
                    <span className="mono">{sid}</span>
                    <span className="faint">
                      {" "}
                      · {segs[0].robot_id} · {segs.length} segment{segs.length > 1 ? "s" : ""} · {fmtDuration(segs.reduce((a, s) => a + (s.duration_s ?? 0), 0))}
                      {segs[0].world && ` · ${segs[0].world}`}
                      {segs[0].kinematics && ` · ${segs[0].kinematics}`}
                    </span>
                  </td>
                </tr>,
                ...segs.map((s) => (
                  <tr key={s.segment_id} className="clickable" onClick={() => onOpen(s.segment_id)}>
                    <td className="num">{fmtDate(s.start_time_ns)}</td>
                    <td>
                      <span className="mono">#{s.sequence}</span> {s.partial && <span className="tag warn">partial</span>}
                    </td>
                    <td>
                      <SourceTag s={s.recorded_by} />
                    </td>
                    <td className="num">{fmtDuration(s.duration_s)}</td>
                    <td className="num">{s.counts.camera ?? 0}</td>
                    <td className="num">{s.counts.lidar ?? "—"}</td>
                    <td className="num" style={{ color: s.collisions ? "var(--danger)" : undefined }}>{s.collisions}</td>
                    <td className="num">{fmtBytes(s.bytes)}</td>
                    <td>
                      <QualityTag q={s.quality} />
                    </td>
                    <td>
                      <span className="row tight">{s.tags.map((t) => <span key={t} className="tag">{t}</span>)}</span>
                    </td>
                    <td onClick={(e) => e.stopPropagation()} style={{ whiteSpace: "nowrap" }}>
                      <button className="btn sm ghost" onClick={() => validate(s.segment_id)}>
                        Validate
                      </button>
                      <button className="btn sm ghost" onClick={() => remove(s.segment_id)}>
                        Delete
                      </button>
                    </td>
                  </tr>
                )),
              ])}
            </tbody>
          </table>
        )}
      </div>
      {modal && <SampleModal onClose={() => setModal(false)} onDone={load} />}
    </div>
  );
}
