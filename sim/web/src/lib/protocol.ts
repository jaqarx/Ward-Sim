// Wire helpers shared with the Python `ward_protocol` package.

export const FRAME_MAGIC = "WRD1";

export interface RobotMessage {
  type?: string;
  kind?: string;
  t_ns?: number;
  id?: string;
  name?: string;
  params?: Record<string, unknown>;
  topic?: string;
  data?: Record<string, any>;
  command_id?: string;
  status?: string;
  detail?: string;
}

/** Decode a binary frame: "WRD1" + uint32 BE header length + JSON header + payload. */
export function decodeFrame(buf: ArrayBuffer): { header: RobotMessage; payload: Uint8Array } {
  const bytes = new Uint8Array(buf);
  const magic = String.fromCharCode(bytes[0], bytes[1], bytes[2], bytes[3]);
  if (magic !== FRAME_MAGIC) throw new Error("bad frame magic");
  const n = new DataView(buf).getUint32(4, false);
  const header = JSON.parse(new TextDecoder().decode(bytes.subarray(8, 8 + n)));
  return { header, payload: bytes.subarray(8 + n) };
}

export interface PointCloud {
  count: number;
  x: Float32Array;
  y: Float32Array;
  z: Float32Array;
  intensity: Float32Array;
  depth: Float32Array;
  returnId: Uint8Array;
}

/** Parse a PCD v0.7 binary file (COUNT 1 fields). */
export function parsePcd(input: Uint8Array): PointCloud {
  let off = 0;
  const header: Record<string, string[]> = {};
  const dec = new TextDecoder();
  for (;;) {
    let end = input.indexOf(10, off);
    if (end < 0) throw new Error("truncated PCD header");
    const line = dec.decode(input.subarray(off, end)).trim();
    off = end + 1;
    if (!line || line.startsWith("#")) continue;
    const [key, ...vals] = line.split(/\s+/);
    header[key.toUpperCase()] = vals;
    if (key.toUpperCase() === "DATA") break;
  }
  if (header.DATA?.[0] !== "binary") throw new Error("only binary PCD is supported in the viewer");
  const names = header.FIELDS;
  const sizes = header.SIZE.map(Number);
  const types = header.TYPE;
  const n = Number(header.POINTS[0]);
  const stride = sizes.reduce((a, b) => a + b, 0);
  const offsets: Record<string, [number, number, string]> = {};
  let o = 0;
  names.forEach((name, i) => {
    offsets[name] = [o, sizes[i], types[i]];
    o += sizes[i];
  });
  const view = new DataView(input.buffer, input.byteOffset + off, n * stride);
  const read = (name: string, i: number): number => {
    const f = offsets[name];
    if (!f) return 0;
    const [fo, size, type] = f;
    const p = i * stride + fo;
    if (type === "F") return size === 8 ? view.getFloat64(p, true) : view.getFloat32(p, true);
    if (type === "U") return size === 1 ? view.getUint8(p) : size === 2 ? view.getUint16(p, true) : view.getUint32(p, true);
    return size === 1 ? view.getInt8(p) : size === 2 ? view.getInt16(p, true) : view.getInt32(p, true);
  };
  const pc: PointCloud = {
    count: n,
    x: new Float32Array(n),
    y: new Float32Array(n),
    z: new Float32Array(n),
    intensity: new Float32Array(n),
    depth: new Float32Array(n),
    returnId: new Uint8Array(n),
  };
  for (let i = 0; i < n; i++) {
    pc.x[i] = read("x", i);
    pc.y[i] = read("y", i);
    pc.z[i] = read("z", i);
    pc.intensity[i] = read("intensity", i);
    pc.depth[i] = read("depth", i);
    pc.returnId[i] = read("return_id", i);
  }
  return pc;
}
