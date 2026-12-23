// REST client and shared types for the Ward Sim server.

export interface CommandSpec {
  name: string;
  description: string;
  kind: "single" | "stream" | "action";
  generic: boolean;
  params_schema: JsonSchema;
}

export interface JsonSchema {
  type?: string;
  properties?: Record<string, JsonSchema>;
  required?: string[];
  enum?: unknown[];
  anyOf?: JsonSchema[];
  default?: unknown;
  minimum?: number;
  maximum?: number;
  pattern?: string;
  description?: string;
  title?: string;
  const?: unknown;
  $defs?: Record<string, JsonSchema>;
  $ref?: string;
}

export interface RobotManifest {
  robot: { id: string; name: string; kind: string; agent_version: string; hardware: string };
  kinematics: { type: string; max_speed_mps: number; max_yaw_rate_rps: number; wheelbase_m?: number };
  sensors: { id: string; type: string; model?: string; enabled?: boolean; config: Record<string, any> }[];
  actuators: { id: string; type: string }[];
  commands: CommandSpec[];
  world?: string;
}

export interface LiveStatus {
  connected: boolean;
  link: { kind: string; connected: boolean; capabilities: Record<string, boolean> } | null;
  robot: RobotManifest["robot"] | null;
  recording: boolean;
  recording_segment: string | null;
  recording_session: string | null;
  segment_s: number;
  latency_ms: number | null;
  last_error: string | null;
}

export interface SegmentSummary {
  segment_id: string;
  session_id: string;
  sequence: number;
  robot_id: string;
  recorded_by: "robot" | "sim" | "virtual";
  link: string;
  kinematics: string | null;
  world: string | null;
  start_time_ns: number;
  duration_s: number | null;
  complete: boolean;
  partial: boolean;
  counts: Record<string, number>;
  collisions: number;
  interventions: number;
  mode_summary: Record<string, number>;
  tags: string[];
  quality: "unreviewed" | "good" | "bad";
  notes: string;
  previous_segment: string | null;
  next_segment: string | null;
  bytes: number;
}

export interface SegmentEvent {
  t_ns: number;
  seq: number;
  topic: string;
  dir: "rx" | "tx" | "internal";
  data: Record<string, any>;
}

export interface OdomRow {
  t_ns: number;
  x: number;
  y: number;
  yaw: number;
  v: number;
  w: number;
  gt?: { x: number; y: number; yaw: number };
}

export interface Timeline extends SegmentSummary {
  manifest: Record<string, any>;
  metrics: Record<string, any>;
  events: SegmentEvent[];
  odometry: OdomRow[];
  controls: { t_ns: number; cmd_linear: number; cmd_angular: number }[];
}

async function req<T>(method: string, url: string, body?: unknown): Promise<T> {
  const r = await fetch(url, {
    method,
    headers: body !== undefined ? { "Content-Type": "application/json" } : undefined,
    body: body !== undefined ? JSON.stringify(body) : undefined,
  });
  if (r.status === 401) {
    location.href = "/login"; // session expired (only when the server has a password)
  }
  if (!r.ok) {
    let detail = r.statusText;
    try {
      const j = await r.json();
      detail = typeof j.detail === "string" ? j.detail : JSON.stringify(j.detail);
    } catch {
      /* not json */
    }
    throw new Error(detail || `HTTP ${r.status}`);
  }
  return r.json() as Promise<T>;
}

export const api = {
  status: () => req<LiveStatus>("GET", "/api/status"),
  connect: (body: { link: string; url?: string; seed?: number; kinematics?: string; lidar?: boolean }) =>
    req<LiveStatus>("POST", "/api/connect", body),
  disconnect: () => req<LiveStatus>("POST", "/api/disconnect"),
  command: (name: string, params: Record<string, unknown> = {}) =>
    req<{ id: string }>("POST", "/api/command", { name, params }),
  record: (enabled: boolean, segment_s?: number) =>
    req<LiveStatus & { closed_segments?: string[] }>("POST", "/api/record", { enabled, segment_s }),
  library: () => req<{ library: string; segments: SegmentSummary[] }>("GET", "/api/library"),
  timeline: (id: string) => req<Timeline>("GET", `/api/segments/${encodeURIComponent(id)}/timeline`),
  validate: (id: string) =>
    req<{ ok: boolean; issues: { level: string; message: string }[] }>("GET", `/api/segments/${encodeURIComponent(id)}/validate`),
  curate: (id: string, body: { tags?: string[]; quality?: string; notes?: string }) =>
    req<SegmentSummary>("PATCH", `/api/segments/${encodeURIComponent(id)}`, body),
  remove: (id: string) => req<{ deleted: string }>("DELETE", `/api/segments/${encodeURIComponent(id)}`),
  samples: (body: { duration_s: number; seed: number; lidar: boolean; segment_s: number; kinematics: string }) =>
    req<{ id: string; status: string }>("POST", "/api/samples", body),
  job: (id: string) => req<{ id: string; status: string; error?: string; segments?: string[] }>("GET", `/api/jobs/${id}`),
};

export const assetUrl = (segmentId: string, rel: string) =>
  `/api/segments/${encodeURIComponent(segmentId)}/assets/${rel.split("/").map(encodeURIComponent).join("/")}`;
