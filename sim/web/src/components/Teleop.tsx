import { useEffect, useRef, useState } from "react";
import { live } from "../lib/live";

type Key = "up" | "down" | "left" | "right";
const KEYMAP: Record<string, Key> = {
  KeyW: "up",
  ArrowUp: "up",
  KeyS: "down",
  ArrowDown: "down",
  KeyA: "left",
  ArrowLeft: "left",
  KeyD: "right",
  ArrowRight: "right",
};

export function isTyping(e: KeyboardEvent) {
  const t = e.target as HTMLElement | null;
  return !!t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA" || t.tagName === "SELECT" || t.isContentEditable);
}

/** Keyboard (WASD / arrows) and on-screen pad teleop, streamed at 20 Hz while held. */
export function Teleop({ maxSpeed, maxYaw, enabled }: { maxSpeed: number; maxYaw: number; enabled: boolean }) {
  const [held, setHeld] = useState<Record<Key, boolean>>({ up: false, down: false, left: false, right: false });
  const [speed, setSpeed] = useState(Math.min(0.3, maxSpeed));
  const [turn, setTurn] = useState(Math.min(1.5, maxYaw));
  const heldRef = useRef(held);
  heldRef.current = held;
  const wasMoving = useRef(false);

  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      const k = KEYMAP[e.code];
      if (!k || isTyping(e)) return;
      e.preventDefault();
      setHeld((h) => (h[k] ? h : { ...h, [k]: true }));
    };
    const up = (e: KeyboardEvent) => {
      const k = KEYMAP[e.code];
      if (!k) return;
      setHeld((h) => ({ ...h, [k]: false }));
    };
    const blur = () => setHeld({ up: false, down: false, left: false, right: false });
    window.addEventListener("keydown", down);
    window.addEventListener("keyup", up);
    window.addEventListener("blur", blur);
    return () => {
      window.removeEventListener("keydown", down);
      window.removeEventListener("keyup", up);
      window.removeEventListener("blur", blur);
    };
  }, []);

  useEffect(() => {
    const id = window.setInterval(() => {
      if (!enabled) return;
      const h = heldRef.current;
      const lin = (h.up ? 1 : 0) - (h.down ? 1 : 0);
      const ang = (h.left ? 1 : 0) - (h.right ? 1 : 0);
      const moving = lin !== 0 || ang !== 0;
      if (moving || wasMoving.current) {
        live.command("teleop", { linear: +(lin * speed).toFixed(3), angular: +(ang * turn).toFixed(3) });
      }
      wasMoving.current = moving;
    }, 50);
    return () => window.clearInterval(id);
  }, [enabled, speed, turn]);

  const press = (k: Key, on: boolean) => setHeld((h) => ({ ...h, [k]: on }));
  const btn = (k: Key, label: string) => (
    <button
      className={`${k} ${held[k] ? "on" : ""}`}
      disabled={!enabled}
      onPointerDown={(e) => {
        (e.target as HTMLElement).setPointerCapture(e.pointerId);
        press(k, true);
      }}
      onPointerUp={() => press(k, false)}
      onPointerCancel={() => press(k, false)}
    >
      {label}
    </button>
  );

  return (
    <div className="row" style={{ alignItems: "stretch", gap: 20 }}>
      <div className="pad">
        {btn("up", "W")}
        {btn("left", "A")}
        {btn("down", "S")}
        {btn("right", "D")}
      </div>
      <div className="stack" style={{ flex: 1, gap: 10, minWidth: 160 }}>
        <div className="field">
          <label>
            Speed <span className="mono faint">{speed.toFixed(2)} m/s</span>
          </label>
          <input type="range" min={0.05} max={maxSpeed} step={0.01} value={speed} onChange={(e) => setSpeed(Number(e.target.value))} />
        </div>
        <div className="field">
          <label>
            Turn rate <span className="mono faint">{turn.toFixed(2)} rad/s</span>
          </label>
          <input type="range" min={0.2} max={maxYaw} step={0.05} value={turn} onChange={(e) => setTurn(Number(e.target.value))} />
        </div>
        {!enabled && <div className="faint" style={{ fontSize: 12 }}>Switch to manual mode to drive.</div>}
      </div>
    </div>
  );
}
