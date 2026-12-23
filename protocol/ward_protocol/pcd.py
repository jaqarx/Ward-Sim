"""PCD v0.7 (binary) reader/writer for Ward lidar scans.

Point fields (SPEC.md section 8.1):

    x, y, z       float32  metres, sensor frame (x forward, y left, z up)
    intensity     float32  return strength
    depth         float32  range along the beam, metres
    return_id     uint8    0 = first/strongest return, 1 = second return
    ring          uint16   laser channel
    t_offset_ns   uint32   offset from scan start
"""

from __future__ import annotations

import numpy as np

POINT_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
        ("depth", "<f4"),
        ("return_id", "u1"),
        ("ring", "<u2"),
        ("t_offset_ns", "<u4"),
    ]
)

_TYPE_CODES = {"f": "F", "u": "U", "i": "I"}


def empty_points(n: int) -> np.ndarray:
    return np.zeros(n, dtype=POINT_DTYPE)


def encode_pcd(points: np.ndarray) -> bytes:
    """Encode a structured array (any subset/order of fields) as binary PCD."""
    if points.dtype.names is None:
        raise ValueError("points must be a numpy structured array")
    names = list(points.dtype.names)
    sizes, types = [], []
    for n in names:
        dt = points.dtype.fields[n][0]
        sizes.append(str(dt.itemsize))
        types.append(_TYPE_CODES[dt.kind])
    packed = np.ascontiguousarray(points)
    # PCD binary is tightly packed, little endian
    packed = packed.astype(np.dtype([(n, points.dtype.fields[n][0].newbyteorder("<")) for n in names]))
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        f"FIELDS {' '.join(names)}\n"
        f"SIZE {' '.join(sizes)}\n"
        f"TYPE {' '.join(types)}\n"
        f"COUNT {' '.join('1' for _ in names)}\n"
        f"WIDTH {len(points)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\n"
        "DATA binary\n"
    )
    return header.encode("ascii") + packed.tobytes()


def decode_pcd(data: bytes) -> np.ndarray:
    """Decode a PCD file (ascii or binary, COUNT 1 fields) into a structured array."""
    header: dict[str, list[str]] = {}
    offset = 0
    while True:
        end = data.index(b"\n", offset)
        line = data[offset:end].decode("ascii").strip()
        offset = end + 1
        if not line or line.startswith("#"):
            continue
        key, *vals = line.split()
        header[key.upper()] = vals
        if key.upper() == "DATA":
            break
    names = header["FIELDS"]
    sizes = [int(s) for s in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(names))]
    if any(c != 1 for c in counts):
        raise ValueError("only COUNT 1 fields are supported")
    kind = {"F": "f", "U": "u", "I": "i"}
    dtype = np.dtype([(n, f"<{kind[t]}{s}") for n, s, t in zip(names, sizes, types)])
    n_points = int(header["POINTS"][0])
    mode = header["DATA"][0]
    if mode == "binary":
        return np.frombuffer(data, dtype=dtype, count=n_points, offset=offset).copy()
    if mode == "ascii":
        rows = data[offset:].decode("ascii").split()
        arr = np.array(rows, dtype=np.float64).reshape(n_points, len(names))
        out = np.zeros(n_points, dtype=dtype)
        for i, n in enumerate(names):
            out[n] = arr[:, i]
        return out
    raise ValueError(f"unsupported PCD DATA mode: {mode}")
