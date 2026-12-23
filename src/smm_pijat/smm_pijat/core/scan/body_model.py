"""Body model of a person lying prone (tengkurap), built from the scan cloud.

Steps
  1. Fit the bed plane (RANSAC, near-horizontal). If the cloud has no bed
     (e.g. an old body_*.pcd that is already segmented) z = bed_z_mm is used.
  2. Height map on an X-Y grid: highest point above the bed per cell, small
     holes between LiDAR slices filled.
  3. Body mask = cells higher than min_height_mm, largest connected blob.
  4. Per X slice: torso width, height-weighted midline (spine line).
  5. Landmarks along the body (head top, neck, shoulder, waist, hip, knee,
     ankle, feet end) from the width profile (hip: height profile, the top of
     the buttocks) inside anthropometric windows
     (fractions of body length from the head, Drillis & Contini). Landmarks that
     cannot be found keep the ratio position. Every landmark can be moved by
     the operator afterwards (method = "manual").

Units: mm, base_link. X = along the body (gantry travel), Y = across.
"""

import json
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

LANDMARK_ORDER = ["head_top", "neck", "shoulder", "waist", "hip", "knee", "ankle", "feet_end"]
LANDMARK_LABELS = {
    "head_top": "ujung kepala", "neck": "leher", "shoulder": "bahu", "waist": "pinggang",
    "hip": "pinggul", "knee": "lutut", "ankle": "pergelangan kaki", "feet_end": "ujung kaki",
}
# fraction of body length from the head top: (default, window lo, window hi, profile extremum)
LANDMARK_RATIOS = {
    "head_top": (0.0, None, None, None),
    "neck": (0.13, 0.09, 0.17, "min"),
    "shoulder": (0.19, 0.15, 0.26, "max"),
    "waist": (0.38, 0.31, 0.45, "min"),
    "hip": (0.50, 0.44, 0.57, "hmax"),     # prone: top of the buttocks is the highest point
    "knee": (0.72, 0.66, 0.79, "min"),
    "ankle": (0.95, 0.90, 0.985, "min"),
    "feet_end": (1.0, None, None, None),
}
FULL_BODY_MIN_MM = 1200.0   # shorter scans are treated as a partial (back only) scan


class BodyModelError(RuntimeError):
    pass


@dataclass
class BodyParams:
    grid_mm: float = 5.0
    min_height_mm: float = 15.0
    plane_threshold_mm: float = 6.0
    plane_max_tilt_deg: float = 10.0
    plane_iterations: int = 300
    bed_z_mm: float = 0.0
    detect_bed: bool = True          # false for clouds that are already segmented (no bed)
    default_stature_mm: float = 1650.0   # used when one end of the body is outside the scan
    edge_margin_mm: float = 20.0     # body this close to the cloud's X end = cut by the scan range
    head_at: str = "auto"
    max_neighbor_mm: float = 30.0
    min_body_points: int = 300

    @classmethod
    def from_config(cls, body_cfg: Dict) -> "BodyParams":
        keys = cls.__dataclass_fields__.keys()
        return cls(**{k: v for k, v in (body_cfg or {}).items() if k in keys})


def fit_bed_plane(points: np.ndarray, threshold_mm: float, max_tilt_deg: float,
                  iterations: int, seed: int = 0) -> Optional[np.ndarray]:
    """RANSAC plane (a, b, c, d) with c > 0, or None if no dominant horizontal plane."""
    pts = np.asarray(points, float)
    if len(pts) < 50:
        return None
    rng = np.random.default_rng(seed)
    sample = pts if len(pts) <= 60000 else pts[rng.choice(len(pts), 60000, replace=False)]
    cos_tilt = np.cos(np.radians(max_tilt_deg))
    best, best_n = None, 0
    for _ in range(iterations):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-6:
            continue
        n = n / norm
        if n[2] < 0:
            n = -n
        if n[2] < cos_tilt:
            continue
        d = -n @ a
        count = int(np.count_nonzero(np.abs(sample @ n + d) < threshold_mm))
        if count > best_n:
            best, best_n = np.append(n, d), count
    if best is None or best_n < 0.2 * len(sample):
        return None
    # the bed is the lowest large plane; a plane fitted on the back of an already
    # segmented body cloud has many points below it
    below = np.count_nonzero(sample @ best[:3] + best[3] < -3.0 * threshold_mm)
    if below > 0.1 * len(sample):
        return None
    # least-squares refinement z = p0 x + p1 y + p2 on the inliers
    inl = pts[np.abs(pts @ best[:3] + best[3]) < threshold_mm]
    A = np.c_[inl[:, 0], inl[:, 1], np.ones(len(inl))]
    p, *_ = np.linalg.lstsq(A, inl[:, 2], rcond=None)
    n = np.array([-p[0], -p[1], 1.0])
    s = np.linalg.norm(n)
    return np.append(n / s, -p[2] / s)


def plane_z(plane: np.ndarray, x, y):
    a, b, c, d = plane
    return -(a * np.asarray(x) + b * np.asarray(y) + d) / c


@dataclass
class BodyModel:
    plane: np.ndarray                    # a, b, c, d
    x0: float                            # grid origin (mm)
    y0: float
    res: float
    height: np.ndarray                   # (nx, ny) height above bed, filled, 0 outside body
    mask: np.ndarray                     # (nx, ny) bool
    head_at: str                         # x_min | x_max
    landmarks: Dict[str, float]          # name -> x (mm)
    landmark_method: Dict[str, str]
    profile_x: np.ndarray                # x of every grid row (mm)
    spine_y: np.ndarray                  # midline y per row (nan outside body)
    half_width: np.ndarray               # torso half width per row (nan outside body)
    body_points: np.ndarray              # (N, 3) points above the bed (mm)
    partial: bool = False
    warnings: List[str] = field(default_factory=list)
    _tree: Optional[cKDTree] = field(default=None, repr=False)
    _grad: Optional[Tuple[np.ndarray, np.ndarray]] = field(default=None, repr=False)

    # ------------------------------------------------------------- geometry
    @property
    def head_dir(self) -> float:
        """+1 when walking from head to feet increases X."""
        return 1.0 if self.head_at == "x_min" else -1.0

    @property
    def left_sign(self) -> float:
        """World +Y or -Y is the patient's LEFT side (prone, back up).

        Head toward +X, face down (-Z): left = head x anterior = (+X) x (-Z) = +Y."""
        return 1.0 if self.head_at == "x_max" else -1.0

    @property
    def length_mm(self) -> float:
        return abs(self.landmarks["feet_end"] - self.landmarks["head_top"])

    @property
    def x_range(self) -> Tuple[float, float]:
        xs = self.profile_x[np.isfinite(self.spine_y)]
        return float(xs.min()), float(xs.max())

    def _row(self, x: float) -> int:
        return int(np.clip(np.floor((x - self.x0) / self.res), 0, self.height.shape[0] - 1))

    def _interp_profile(self, arr: np.ndarray, x: float) -> Optional[float]:
        ok = np.isfinite(arr)
        if not ok.any():
            return None
        xs, vs = self.profile_x[ok], arr[ok]
        if x < xs.min() - self.res or x > xs.max() + self.res:
            return None
        return float(np.interp(x, xs, vs))

    def spine_y_at(self, x: float) -> Optional[float]:
        return self._interp_profile(self.spine_y, x)

    def half_width_at(self, x: float) -> Optional[float]:
        return self._interp_profile(self.half_width, x)

    def _tree_xy(self) -> cKDTree:
        if self._tree is None:
            self._tree = cKDTree(self.body_points[:, :2])
        return self._tree

    def surface_point(self, x: float, y: float, max_neighbor_mm: float = 30.0) -> Optional[np.ndarray]:
        """World point on the scanned body surface at (x, y), or None outside the body."""
        gx = (x - self.x0) / self.res - 0.5
        gy = (y - self.y0) / self.res - 0.5
        nx, ny = self.height.shape
        if not (0 <= gx <= nx - 1 and 0 <= gy <= ny - 1):
            return None
        if not self.mask[int(round(gx)), int(round(gy))]:
            return None
        if len(self.body_points) and self._tree_xy().query([x, y])[0] > max_neighbor_mm:
            return None
        h = float(ndimage.map_coordinates(self.height, [[gx], [gy]], order=1)[0])
        return np.array([x, y, float(plane_z(self.plane, x, y)) + h])

    def surface_normal(self, x: float, y: float) -> np.ndarray:
        if self._grad is None:
            smooth = ndimage.gaussian_filter(self.height, 2.0)
            self._grad = tuple(np.gradient(smooth, self.res))
        i = self._row(x)
        j = int(np.clip(np.floor((y - self.y0) / self.res), 0, self.height.shape[1] - 1))
        n = np.array([-self._grad[0][i, j], -self._grad[1][i, j], 1.0])
        return n / np.linalg.norm(n)

    def max_z(self) -> float:
        return float(np.max(self.body_points[:, 2])) if len(self.body_points) else 0.0

    # ------------------------------------------------------------- edits
    def set_landmark(self, name: str, x: float) -> None:
        if name not in self.landmarks:
            raise KeyError(name)
        self.landmarks[name] = float(x)
        self.landmark_method[name] = "manual"

    def flip_head(self) -> None:
        """Operator says the head is at the other end: mirror every landmark."""
        lo, hi = self.x_range
        self.head_at = "x_min" if self.head_at == "x_max" else "x_max"
        for k, v in self.landmarks.items():
            self.landmarks[k] = lo + hi - v

    def landmark_order_ok(self) -> bool:
        d = [self.head_dir * (self.landmarks[k] - self.landmarks["head_top"]) for k in LANDMARK_ORDER]
        return all(b > a for a, b in zip(d, d[1:]))

    # ------------------------------------------------------------- files
    def save(self, folder: str) -> None:
        os.makedirs(folder, exist_ok=True)
        meta = {
            "version": 1, "plane": self.plane.tolist(), "x0": float(self.x0), "y0": float(self.y0),
            "res": float(self.res), "head_at": self.head_at, "partial": bool(self.partial),
            "landmarks": {k: float(v) for k, v in self.landmarks.items()},
            "landmark_method": self.landmark_method,
            "warnings": self.warnings, "length_mm": float(self.length_mm),
        }
        with open(os.path.join(folder, "body.json"), "w") as f:
            json.dump(meta, f, indent=2)
        np.savez_compressed(os.path.join(folder, "body_model.npz"), height=self.height,
                            mask=self.mask, profile_x=self.profile_x, spine_y=self.spine_y,
                            half_width=self.half_width, body_points=self.body_points)

    @classmethod
    def load(cls, folder: str) -> "BodyModel":
        with open(os.path.join(folder, "body.json")) as f:
            meta = json.load(f)
        arr = np.load(os.path.join(folder, "body_model.npz"))
        return cls(plane=np.array(meta["plane"]), x0=meta["x0"], y0=meta["y0"], res=meta["res"],
                   height=arr["height"], mask=arr["mask"].astype(bool), head_at=meta["head_at"],
                   landmarks={k: float(v) for k, v in meta["landmarks"].items()},
                   landmark_method=dict(meta["landmark_method"]), profile_x=arr["profile_x"],
                   spine_y=arr["spine_y"], half_width=arr["half_width"],
                   body_points=arr["body_points"], partial=meta.get("partial", False),
                   warnings=list(meta.get("warnings", [])))


# ----------------------------------------------------------------- building
def _height_map(pts: np.ndarray, h: np.ndarray, res: float):
    x0 = float(np.floor(pts[:, 0].min() / res) * res) - 2 * res
    y0 = float(np.floor(pts[:, 1].min() / res) * res) - 2 * res
    ix = ((pts[:, 0] - x0) / res).astype(int)
    iy = ((pts[:, 1] - y0) / res).astype(int)
    nx, ny = ix.max() + 3, iy.max() + 3
    hm = np.full((nx, ny), -np.inf)
    np.maximum.at(hm, (ix, iy), h)
    # fill gaps between LiDAR slices / missing beams with the local maximum
    for _ in range(2):
        filled = ndimage.maximum_filter(hm, size=3)
        hm = np.where(np.isinf(hm), filled, hm)
    hm[np.isinf(hm)] = 0.0
    hm = ndimage.median_filter(hm, size=3)
    return x0, y0, hm


def _largest_blob(mask: np.ndarray) -> np.ndarray:
    mask = ndimage.binary_opening(mask, iterations=1)
    lab, n = ndimage.label(mask)
    if n == 0:
        return mask
    sizes = ndimage.sum(mask, lab, index=np.arange(1, n + 1))
    blob = lab == (int(np.argmax(sizes)) + 1)
    return ndimage.binary_fill_holes(blob)


def _smooth(v: np.ndarray, size: int) -> np.ndarray:
    ok = np.isfinite(v)
    if not ok.any():
        return v
    filled = np.interp(np.arange(len(v)), np.flatnonzero(ok), v[ok])
    out = ndimage.uniform_filter1d(filled, max(1, size), mode="nearest")
    out[~ok] = np.nan
    return out


def _profiles(hm: np.ndarray, mask: np.ndarray, y0: float, res: float, min_rows_w: float):
    nx, ny = hm.shape
    ys = y0 + (np.arange(ny) + 0.5) * res
    spine = np.full(nx, np.nan)
    half = np.full(nx, np.nan)
    width_full = np.full(nx, np.nan)
    for i in range(nx):
        row = mask[i]
        if row.sum() * res < min_rows_w:
            continue
        hrow = np.where(row, hm[i], 0.0)
        top = hrow.max()
        core = hrow >= 0.5 * top          # torso, not the lower arms beside it
        w = hrow ** 2
        spine[i] = float((w * ys).sum() / w.sum())
        yc = ys[core]
        half[i] = (yc.max() - yc.min() + res) / 2.0   # extent: both legs count as one width
        width_full[i] = row.sum() * res
    return spine, half, width_full


def _detect_head(profile_x, width, heights, head_at_cfg: str, partial: bool,
                 warnings: List[str]) -> str:
    if head_at_cfg in ("x_min", "x_max"):
        return head_at_cfg
    ok = np.isfinite(width)
    xs = profile_x[ok]
    lo, hi = xs.min(), xs.max()
    if partial:
        warnings.append("scan tidak mencakup seluruh tubuh: arah kepala diasumsikan x_max, "
                        "cek di GUI (tombol 'Balik arah kepala')")
        return "x_max"
    # widest slice (shoulders + arms) lies in the upper third of the body
    x_wide = xs[int(np.nanargmax(width[ok]))]
    frac = (x_wide - lo) / (hi - lo)
    if frac < 0.4:
        return "x_min"
    if frac > 0.6:
        return "x_max"
    # otherwise: the torso (high and wide) puts the mass centre on the head side
    mass = np.nan_to_num(width * heights)
    com = float((mass * profile_x).sum() / max(mass.sum(), 1e-9))
    warnings.append("arah kepala ditentukan dari pusat massa profil (kurang pasti), cek di GUI")
    return "x_min" if com < (lo + hi) / 2 else "x_max"


def _landmarks(profile_x, width, head_at: str, partial: bool, trunc_head: bool = False,
               trunc_feet: bool = False, default_stature_mm: float = 1650.0,
               warnings: Optional[List[str]] = None, heights: Optional[np.ndarray] = None):
    ok = np.isfinite(width)
    xs = profile_x[ok]
    lo, hi = float(xs.min()), float(xs.max())
    sign = 1.0 if head_at == "x_min" else -1.0
    head_end = lo if head_at == "x_min" else hi
    feet_end = hi if head_at == "x_min" else lo
    warnings = warnings if warnings is not None else []
    lm: Dict[str, float] = {}
    method: Dict[str, str] = {}
    if partial:
        # back-only scan: shoulder near the head-side edge, hip near the other edge,
        # every other landmark from the same anthropometric scale
        span = hi - lo
        shoulder = head_end + sign * 0.05 * span
        hip = head_end + sign * 0.95 * span
        stature = abs(hip - shoulder) / (LANDMARK_RATIOS["hip"][0] - LANDMARK_RATIOS["shoulder"][0])
        for name in LANDMARK_ORDER:
            r = LANDMARK_RATIOS[name][0]
            lm[name] = shoulder + sign * (r - LANDMARK_RATIOS["shoulder"][0]) * stature
            method[name] = "partial"
        return lm, method
    length = hi - lo
    stature = length
    head = head_end
    if trunc_head and trunc_feet:   # both ends at the scan limits: anchor on the head end
        stature = max(length, default_stature_mm)
        warnings.append("kepala dan kaki menyentuh batas scan: ujung kepala diasumsikan di batas "
                        f"scan, tinggi badan {stature:.0f} mm; cek landmark di GUI")
    elif trunc_feet:          # feet beyond the scan range: the head top is real
        stature = max(length, default_stature_mm)
        warnings.append("kaki terpotong di batas scan: tinggi badan diasumsikan "
                        f"{stature:.0f} mm dari ujung kepala")
    elif trunc_head:          # head beyond the scan range: measure from the feet
        stature = max(length, default_stature_mm)
        head = feet_end - sign * stature
        warnings.append("kepala terpotong di batas scan: tinggi badan diasumsikan "
                        f"{stature:.0f} mm dari ujung kaki")
    d = sign * (profile_x - head)                 # distance from the head top
    for name in LANDMARK_ORDER:
        r, wlo, whi, kind = LANDMARK_RATIOS[name]
        lm[name], method[name] = head + sign * r * stature, "ratio"
        if kind is None:
            if (name == "head_top" and not trunc_head) or (name == "feet_end" and not trunc_feet):
                lm[name] = head_end if name == "head_top" else feet_end
                method[name] = "profile"
            continue
        sel = ok & (d >= wlo * stature) & (d <= whi * stature)
        if sel.sum() < 3:
            continue
        idx = np.flatnonzero(sel)
        if kind == "hmax" and heights is not None:
            k = idx[np.nanargmax(heights[idx])]
        elif kind == "min":
            k = idx[np.argmin(width[idx])]
        else:
            k = idx[np.argmax(width[idx])]
        # reject an extremum stuck on the window edge (no real narrowing/widening)
        if k in (idx[0], idx[-1]):
            continue
        lm[name], method[name] = float(profile_x[k]), "profile"
    # keep head -> feet order; fall back to ratios where the profile broke it
    prev = -np.inf
    for name in LANDMARK_ORDER:
        dn = sign * (lm[name] - head)
        if dn <= prev:
            lm[name] = head + sign * LANDMARK_RATIOS[name][0] * stature
            method[name] = "ratio"
            dn = sign * (lm[name] - head)
        prev = dn
    for name in LANDMARK_ORDER:
        if not (lo - 1.0 <= lm[name] <= hi + 1.0):
            method[name] = "luar scan"
    return lm, method


def build_body_model(points_mm: np.ndarray, params: Optional[BodyParams] = None) -> BodyModel:
    p = params or BodyParams()
    pts = np.asarray(points_mm, float)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    warnings: List[str] = []
    plane = (fit_bed_plane(pts, p.plane_threshold_mm, p.plane_max_tilt_deg, p.plane_iterations)
             if p.detect_bed else None)
    if plane is None:
        plane = np.array([0.0, 0.0, 1.0, -p.bed_z_mm])
        warnings.append(f"bidang kasur tidak terdeteksi: dipakai z = {p.bed_z_mm:.0f} mm")
    h = pts[:, 2] - plane_z(plane, pts[:, 0], pts[:, 1])
    body = pts[h > p.min_height_mm]
    if len(body) < p.min_body_points:
        raise BodyModelError(f"tubuh tidak terdeteksi: hanya {len(body)} titik di atas kasur "
                             f"(> {p.min_height_mm:.0f} mm)")
    hb = body[:, 2] - plane_z(plane, body[:, 0], body[:, 1])
    x0, y0, hm = _height_map(body, hb, p.grid_mm)
    mask = _largest_blob(hm > p.min_height_mm)
    if mask.sum() * p.grid_mm ** 2 < 100 * 100:
        raise BodyModelError("area tubuh terlalu kecil (< 10 x 10 cm)")
    hm = np.where(mask, hm, 0.0)
    nx = hm.shape[0]
    profile_x = x0 + (np.arange(nx) + 0.5) * p.grid_mm
    spine, half, width = _profiles(hm, mask, y0, p.grid_mm, min_rows_w=40.0)
    rows = max(3, int(round(40.0 / p.grid_mm)))
    spine_s = _smooth(spine, max(3, int(round(150.0 / p.grid_mm))))
    half_s = _smooth(half, rows)
    core_w = 2.0 * half_s          # torso/legs width without the lower arms beside them
    row_h = np.where(np.isfinite(width), hm.max(axis=1), np.nan)
    xs = profile_x[np.isfinite(width)]
    partial = bool((xs.max() - xs.min()) < FULL_BODY_MIN_MM)
    head_at = _detect_head(profile_x, core_w, row_h, p.head_at, partial, warnings)
    # an end of the body at the end of the scanned area is cut off, not a real end
    cut_lo = xs.min() - pts[:, 0].min() < p.edge_margin_mm
    cut_hi = pts[:, 0].max() - xs.max() < p.edge_margin_mm
    trunc_head, trunc_feet = (cut_lo, cut_hi) if head_at == "x_min" else (cut_hi, cut_lo)
    if p.detect_bed is False:
        trunc_head = trunc_feet = False   # segmented cloud: no bed around to tell
    lm, method = _landmarks(profile_x, core_w, head_at, partial, trunc_head, trunc_feet,
                            p.default_stature_mm, warnings, _smooth(row_h, rows))
    # keep only points over the body blob
    ix = np.clip(((body[:, 0] - x0) / p.grid_mm).astype(int), 0, hm.shape[0] - 1)
    iy = np.clip(((body[:, 1] - y0) / p.grid_mm).astype(int), 0, hm.shape[1] - 1)
    body = body[mask[ix, iy]]
    return BodyModel(plane=plane, x0=x0, y0=y0, res=p.grid_mm, height=hm, mask=mask,
                     head_at=head_at, landmarks=lm, landmark_method=method,
                     profile_x=profile_x, spine_y=spine_s, half_width=half_s,
                     body_points=body.astype(np.float32), partial=partial, warnings=warnings)


def body_params_from(cfg_body: Dict, overrides: Optional[Dict] = None) -> BodyParams:
    d = dict(cfg_body or {})
    d.update(overrides or {})
    return BodyParams.from_config(d)


def describe(model: BodyModel) -> List[str]:
    lines = [f"panjang tubuh {model.length_mm:.0f} mm, kepala di {model.head_at}"
             + (" (scan sebagian)" if model.partial else "")]
    for name in LANDMARK_ORDER:
        lines.append(f"  {LANDMARK_LABELS[name]:<17} x = {model.landmarks[name]:7.1f} mm "
                     f"({model.landmark_method[name]})")
    return lines + [f"  ! {w}" for w in model.warnings]


def landmarks_list(model: BodyModel) -> Sequence[Tuple[str, float]]:
    return [(n, model.landmarks[n]) for n in LANDMARK_ORDER]
