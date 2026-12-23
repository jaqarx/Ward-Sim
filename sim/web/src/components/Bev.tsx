import { useEffect, useRef, useState } from "react";
import type { PointCloud } from "../lib/protocol";
import type { Pose } from "../lib/live";

export interface BevProps {
  trail: Pose[];
  gtTrail?: Pose[];
  pose: Pose | null;
  /** future path to draw, e.g. the rest of the recorded trajectory in replay */
  ahead?: Pose[];
  range?: number | null;
  lidar?: PointCloud | null;
  returns?: "both" | "0" | "1";
  world?: { segments: number[][] } | null;
  height?: number;
}

function cssVar(name: string) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

/** Bird's-eye view: odometry trail, robot pose, ultrasonic cone and lidar points (x forward, y left). */
export function Bev({ trail, gtTrail, pose, ahead, range, lidar, returns = "both", world, height = 320 }: BevProps) {
  const ref = useRef<HTMLCanvasElement>(null);
  const [zoom, setZoom] = useState(70); // px per metre

  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth;
    const h = c.clientHeight;
    if (c.width !== w * dpr || c.height !== h * dpr) {
      c.width = w * dpr;
      c.height = h * dpr;
    }
    const g = c.getContext("2d")!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const text = cssVar("--text");
    const line = cssVar("--line");
    const faint = cssVar("--text-3");
    g.fillStyle = cssVar("--surface");
    g.fillRect(0, 0, w, h);

    const cx = pose?.x ?? 0;
    const cy = pose?.y ?? 0;
    // world (x fwd, y left) -> screen: x up, y left
    const sx = (_x: number, y: number) => w / 2 - (y - cy) * zoom;
    const sy = (x: number, _y: number) => h / 2 - (x - cx) * zoom;
    const P = (x: number, y: number): [number, number] => [sx(x, y), sy(x, y)];

    // grid
    g.lineWidth = 1;
    g.strokeStyle = line;
    const step = zoom > 40 ? 0.5 : 1;
    const span = Math.max(w, h) / zoom / 2 + step;
    for (let gx = Math.floor((cx - span) / step) * step; gx <= cx + span; gx += step) {
      const [, y0] = P(gx, 0);
      g.beginPath();
      g.moveTo(0, y0);
      g.lineTo(w, y0);
      g.stroke();
    }
    for (let gy = Math.floor((cy - span) / step) * step; gy <= cy + span; gy += step) {
      const [x0] = P(0, gy);
      g.beginPath();
      g.moveTo(x0, 0);
      g.lineTo(x0, h);
      g.stroke();
    }

    // ground-truth world (virtual robot only)
    if (world) {
      g.strokeStyle = faint;
      g.lineWidth = 1.5;
      g.beginPath();
      for (const [x1, y1, x2, y2] of world.segments) {
        const a = P(x1, y1);
        const b = P(x2, y2);
        g.moveTo(a[0], a[1]);
        g.lineTo(b[0], b[1]);
      }
      g.stroke();
    }

    const drawPath = (pts: Pose[], color: string, width: number, dash: number[] = []) => {
      if (pts.length < 2) return;
      g.strokeStyle = color;
      g.lineWidth = width;
      g.setLineDash(dash);
      g.beginPath();
      pts.forEach((p, i) => {
        const [a, b] = P(p.x, p.y);
        if (i === 0) g.moveTo(a, b);
        else g.lineTo(a, b);
      });
      g.stroke();
      g.setLineDash([]);
    };
    if (gtTrail?.length) drawPath(gtTrail, faint, 1, [3, 4]);
    if (ahead?.length) drawPath(ahead, faint, 1.5, [2, 3]);
    drawPath(trail, text, 2);

    // lidar (sensor frame -> world using pose)
    if (lidar && pose) {
      const c0 = Math.cos(pose.yaw);
      const s0 = Math.sin(pose.yaw);
      for (let i = 0; i < lidar.count; i++) {
        const r = lidar.returnId[i];
        if (returns !== "both" && String(r) !== returns) continue;
        const lx = lidar.x[i];
        const ly = lidar.y[i];
        const wx = pose.x + c0 * lx - s0 * ly;
        const wy = pose.y + s0 * lx + c0 * ly;
        const z = lidar.z[i];
        const t = Math.max(0, Math.min(1, (z + 0.3) / 1.2));
        g.fillStyle = r === 1 ? "rgba(217,119,6,0.85)" : `hsla(${215 - 180 * t}, 70%, ${45 + 10 * t}%, 0.8)`;
        const [a, b] = P(wx, wy);
        g.fillRect(a - 1, b - 1, 2, 2);
      }
    }

    if (pose) {
      // ultrasonic cone
      if (range != null && range < 3.99) {
        const half = (7.5 * Math.PI) / 180;
        g.fillStyle = "rgba(37,99,235,0.10)";
        g.strokeStyle = "rgba(37,99,235,0.55)";
        g.beginPath();
        const [ox, oy] = P(pose.x, pose.y);
        g.moveTo(ox, oy);
        for (let k = -6; k <= 6; k++) {
          const a = pose.yaw + (half * k) / 6;
          const [px, py] = P(pose.x + Math.cos(a) * range, pose.y + Math.sin(a) * range);
          g.lineTo(px, py);
        }
        g.closePath();
        g.fill();
        g.stroke();
      }
      // robot body
      const L = 0.26;
      const W = 0.19;
      const c0 = Math.cos(pose.yaw);
      const s0 = Math.sin(pose.yaw);
      const corner = (fx: number, fy: number) => P(pose.x + c0 * fx - s0 * fy, pose.y + s0 * fx + c0 * fy);
      const pts = [corner(L / 2, W / 2), corner(-L / 2, W / 2), corner(-L / 2, -W / 2), corner(L / 2, -W / 2)];
      g.fillStyle = text;
      g.beginPath();
      pts.forEach(([a, b], i) => (i ? g.lineTo(a, b) : g.moveTo(a, b)));
      g.closePath();
      g.fill();
      const nose = corner(L / 2 + 0.06, 0);
      const [ox, oy] = P(pose.x, pose.y);
      g.strokeStyle = cssVar("--surface");
      g.lineWidth = 2;
      g.beginPath();
      g.moveTo(ox, oy);
      g.lineTo(nose[0], nose[1]);
      g.stroke();
    }

    // scale bar
    g.fillStyle = faint;
    g.font = "11px ui-monospace, monospace";
    g.fillRect(12, h - 14, zoom, 2);
    g.fillText("1 m", 12, h - 20);
  });

  return (
    <canvas
      ref={ref}
      style={{ width: "100%", height, display: "block", cursor: "zoom-in" }}
      onWheel={(e) => setZoom((z) => Math.max(10, Math.min(400, z * (e.deltaY < 0 ? 1.15 : 1 / 1.15))))}
      title="Scroll to zoom"
    />
  );
}
