"""Minimal PCD v0.7 reader/writer (x y z float32, metres) — no PCL/Open3D needed.

Files written here open in the old tools (lidar_camera_fusion, massage_path_tool)
and in CloudCompare/RViz. Inside smm_pijat everything is in mm.
"""

import numpy as np

_SIZES = {("F", 4): np.float32, ("F", 8): np.float64, ("U", 4): np.uint32, ("I", 4): np.int32,
          ("U", 1): np.uint8, ("I", 1): np.int8, ("U", 2): np.uint16, ("I", 2): np.int16}


def read_pcd_mm(path: str) -> np.ndarray:
    """Return (N, 3) xyz in mm."""
    with open(path, "rb") as f:
        raw = f.read()
    header = {}
    pos = 0
    while True:
        end = raw.index(b"\n", pos)
        line = raw[pos:end].decode("ascii", errors="replace").strip()
        pos = end + 1
        if not line or line.startswith("#"):
            continue
        key, *vals = line.split()
        header[key.upper()] = vals
        if key.upper() == "DATA":
            break
    fields = header["FIELDS"]
    sizes = [int(v) for v in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
    n = int(header["POINTS"][0])
    mode = header["DATA"][0].lower()
    idx = [fields.index(k) for k in ("x", "y", "z")]
    if mode == "ascii":
        rows = raw[pos:].decode("ascii").split("\n")
        arr = np.array([[float(v) for v in r.split()] for r in rows if r.strip()][:n])
        col = np.cumsum([0] + counts)[:-1]
        xyz = arr[:, [col[i] for i in idx]]
    elif mode == "binary":
        dtype = np.dtype([(f"{name}_{k}", _SIZES[(t, s)]) for name, s, t, c in
                          zip(fields, sizes, types, counts) for k in range(c)])
        rec = np.frombuffer(raw[pos:pos + n * dtype.itemsize], dtype=dtype, count=n)
        xyz = np.stack([rec[f"{fields[i]}_0"].astype(float) for i in idx], axis=1)
    else:
        raise ValueError(f"{path}: PCD DATA {mode} not supported (use ascii or binary)")
    xyz = xyz[np.all(np.isfinite(xyz), axis=1)]
    return xyz * 1000.0


def write_pcd_mm(path: str, points_mm: np.ndarray) -> None:
    pts = (np.asarray(points_mm, float) / 1000.0).astype(np.float32)
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\n"
              "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\n"
              "DATA binary\n")
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(pts.tobytes())
