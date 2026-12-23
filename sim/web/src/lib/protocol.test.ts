import { describe, expect, it } from "vitest";
import { decodeFrame, parsePcd } from "./protocol";
import { lastLE } from "../views/ReplayView";
import { defaults, unwrap } from "../components/SchemaForm";

function frame(header: object, payload: Uint8Array): ArrayBuffer {
  const h = new TextEncoder().encode(JSON.stringify(header));
  const out = new Uint8Array(8 + h.length + payload.length);
  out.set(new TextEncoder().encode("WRD1"), 0);
  new DataView(out.buffer).setUint32(4, h.length, false);
  out.set(h, 8);
  out.set(payload, 8 + h.length);
  return out.buffer;
}

describe("decodeFrame", () => {
  it("splits header and payload", () => {
    const { header, payload } = decodeFrame(frame({ topic: "camera/cam_front", t_ns: 5 }, new Uint8Array([0xff, 0xd8, 1])));
    expect(header.topic).toBe("camera/cam_front");
    expect(Array.from(payload)).toEqual([0xff, 0xd8, 1]);
  });
  it("rejects bad magic", () => {
    expect(() => decodeFrame(new Uint8Array(12).buffer)).toThrow();
  });
});

describe("parsePcd", () => {
  it("reads the Ward point layout including return ids", () => {
    const header =
      "VERSION 0.7\nFIELDS x y z intensity depth return_id ring t_offset_ns\nSIZE 4 4 4 4 4 1 2 4\nTYPE F F F F F U U U\nCOUNT 1 1 1 1 1 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n";
    const stride = 27;
    const body = new Uint8Array(stride * 2);
    const dv = new DataView(body.buffer);
    const put = (i: number, x: number, ret: number) => {
      dv.setFloat32(i * stride, x, true);
      dv.setFloat32(i * stride + 16, x * 2, true);
      dv.setUint8(i * stride + 20, ret);
    };
    put(0, 1.5, 0);
    put(1, -2, 1);
    const h = new TextEncoder().encode(header);
    const all = new Uint8Array(h.length + body.length);
    all.set(h);
    all.set(body, h.length);
    const pc = parsePcd(all);
    expect(pc.count).toBe(2);
    expect(Array.from(pc.x)).toEqual([1.5, -2]);
    expect(Array.from(pc.depth)).toEqual([3, -4]);
    expect(Array.from(pc.returnId)).toEqual([0, 1]);
  });
});

describe("lastLE", () => {
  it("binary searches", () => {
    const a = [0, 1, 2, 5];
    expect(lastLE(a, -1)).toBe(-1);
    expect(lastLE(a, 0)).toBe(0);
    expect(lastLE(a, 4.9)).toBe(2);
    expect(lastLE(a, 99)).toBe(3);
  });
});

describe("schema helpers", () => {
  it("unwraps Optional and builds defaults", () => {
    const schema = {
      properties: {
        pan_deg: { anyOf: [{ type: "number", minimum: 0, maximum: 180 }, { type: "null" }], default: null },
        mode: { type: "string", enum: ["idle", "manual"], default: "manual" },
        linear: { type: "number", minimum: -1, maximum: 1, default: 0 },
      },
    };
    expect(unwrap(schema.properties.pan_deg).nullable).toBe(true);
    expect(defaults(schema)).toEqual({ pan_deg: null, mode: "manual", linear: 0 });
  });
});
