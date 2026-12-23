import { useEffect, useMemo, useState } from "react";
import type { CommandSpec, JsonSchema } from "../lib/api";

/** Unwrap `anyOf: [X, {type: "null"}]` (pydantic Optional) into X plus a nullable flag. */
export function unwrap(s: JsonSchema): { schema: JsonSchema; nullable: boolean } {
  if (s.anyOf) {
    const nonNull = s.anyOf.filter((x) => x.type !== "null");
    if (nonNull.length === 1) return { schema: { ...nonNull[0], default: s.default, description: s.description ?? nonNull[0].description }, nullable: true };
  }
  return { schema: s, nullable: false };
}

export function defaults(schema: JsonSchema): Record<string, unknown> {
  const out: Record<string, unknown> = {};
  for (const [k, raw] of Object.entries(schema.properties ?? {})) {
    const { schema: s, nullable } = unwrap(raw);
    if (raw.default !== undefined) out[k] = raw.default;
    else if (nullable) out[k] = null;
    else if (s.enum) out[k] = s.enum[0];
    else if (s.type === "number" || s.type === "integer") out[k] = s.minimum ?? 0;
    else if (s.type === "boolean") out[k] = false;
    else if (s.type === "object") out[k] = {};
    else out[k] = "";
  }
  return out;
}

function Field({ name, raw, value, onChange, required }: { name: string; raw: JsonSchema; value: unknown; onChange: (v: unknown) => void; required: boolean }) {
  const { schema: s, nullable } = unwrap(raw);
  const [jsonText, setJsonText] = useState(() => JSON.stringify(value ?? {}, null, 0));
  const [jsonErr, setJsonErr] = useState(false);
  const off = nullable && value === null;
  const label = (
    <label className="label" title={s.description} style={{ display: "flex", alignItems: "center", gap: 6 }}>
      {nullable && (
        <input type="checkbox" checked={!off} onChange={(e) => onChange(e.target.checked ? (s.default ?? s.minimum ?? (s.enum ? s.enum[0] : 0)) : null)} />
      )}
      {name}
      {required && <span className="faint">*</span>}
    </label>
  );

  let control: React.ReactNode;
  let side: React.ReactNode = null;
  if (s.enum) {
    control = (
      <select className="input" disabled={off} value={String(value ?? "")} onChange={(e) => onChange(e.target.value)}>
        {s.enum.map((o) => (
          <option key={String(o)} value={String(o)}>
            {String(o)}
          </option>
        ))}
      </select>
    );
  } else if (s.type === "number" || s.type === "integer") {
    const step = s.type === "integer" ? 1 : Math.max(0.001, ((s.maximum ?? 1) - (s.minimum ?? 0)) / 200);
    const v = typeof value === "number" ? value : Number(value ?? 0);
    if (s.minimum !== undefined && s.maximum !== undefined) {
      control = <input type="range" disabled={off} min={s.minimum} max={s.maximum} step={step} value={v} onChange={(e) => onChange(Number(e.target.value))} />;
      side = (
        <input className="input mono" disabled={off} type="number" step={step} value={v} onChange={(e) => onChange(s.type === "integer" ? parseInt(e.target.value || "0") : Number(e.target.value))} />
      );
    } else {
      control = <input className="input mono" disabled={off} type="number" step={step} value={v} onChange={(e) => onChange(Number(e.target.value))} />;
    }
  } else if (s.type === "boolean") {
    control = <button type="button" className={`switch ${value ? "on" : ""}`} onClick={() => onChange(!value)} aria-pressed={!!value} />;
  } else if (s.type === "string" && s.pattern?.includes("[0-9A-Fa-f]{6}")) {
    control = <input type="color" className="input" disabled={off} value={String(value ?? "#ffffff")} onChange={(e) => onChange(e.target.value.toUpperCase())} />;
    side = <span className="mono faint">{String(value)}</span>;
  } else if (s.type === "object") {
    control = (
      <textarea
        className="input"
        style={{ borderColor: jsonErr ? "var(--danger)" : undefined, minHeight: 34 }}
        value={jsonText}
        onChange={(e) => {
          setJsonText(e.target.value);
          try {
            onChange(JSON.parse(e.target.value || "{}"));
            setJsonErr(false);
          } catch {
            setJsonErr(true);
          }
        }}
      />
    );
  } else {
    control = <input className="input" disabled={off} value={String(value ?? "")} onChange={(e) => onChange(e.target.value)} />;
  }
  return (
    <div className="schema-row">
      {label}
      <div>{control}</div>
      <div>{side}</div>
    </div>
  );
}

/** Form generated from a command's JSON Schema, so new robot commands need no UI code. */
export function CommandForm({ spec, onSend, disabled }: { spec: CommandSpec; onSend: (params: Record<string, unknown>) => void; disabled?: boolean }) {
  const schema = spec.params_schema;
  const initial = useMemo(() => defaults(schema), [schema]);
  const [values, setValues] = useState<Record<string, unknown>>(initial);
  useEffect(() => setValues(initial), [initial]);
  const props = Object.entries(schema.properties ?? {});
  const send = () => {
    const params: Record<string, unknown> = {};
    for (const [k, v] of Object.entries(values)) if (v !== null && v !== "") params[k] = v;
    onSend(params);
  };
  return (
    <div className="stack" style={{ gap: 10 }}>
      {spec.description && <div className="muted" style={{ fontSize: 12.5 }}>{spec.description}</div>}
      {props.length === 0 && <div className="faint" style={{ fontSize: 12.5 }}>No parameters.</div>}
      {props.map(([k, s]) => (
        <Field key={`${spec.name}.${k}`} name={k} raw={s} value={values[k]} required={schema.required?.includes(k) ?? false} onChange={(v) => setValues((old) => ({ ...old, [k]: v }))} />
      ))}
      <div className="row">
        <button className="btn primary sm" disabled={disabled} onClick={send}>
          Send {spec.name}
        </button>
        <button className="btn ghost sm" onClick={() => setValues(initial)}>
          Reset
        </button>
        <span className="faint" style={{ fontSize: 12 }}>{spec.kind}</span>
      </div>
    </div>
  );
}
