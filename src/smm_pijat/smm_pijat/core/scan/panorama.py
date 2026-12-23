"""Panorama of the body from camera frames taken while the gantry moves.

The camera looks straight down from the gantry carriage, so at a known
distance one pixel covers 1/ppm mm (ppm = focal length / distance). Each frame
is placed by the gantry position it was taken at; between two frames the
canvas takes the pixels of the nearer frame (no feature matching, so a bare
back without texture still stitches correctly).

The canvas is aligned with the world: row r <-> X = x0 + (r + 0.5) / ppm,
column c <-> Y = y0 + (c + 0.5) / ppm. Overlays (landmarks, massage paths) are
drawn with the same mapping. Pure numpy/scipy (OpenCV is not required).
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml
from scipy import ndimage


@dataclass
class CameraModel:
    width: int
    height: int
    K: np.ndarray            # 3x3 camera matrix (distorted image)
    dist: np.ndarray         # k1, k2, p1, p2, k3
    P: np.ndarray            # 3x3 rectified camera matrix

    @classmethod
    def from_yaml(cls, path: str) -> "CameraModel":
        with open(path) as f:
            d = yaml.safe_load(f)
        K = np.array(d["camera_matrix"]["data"], float).reshape(3, 3)
        dist = np.array(d["distortion_coefficients"]["data"], float)
        P = np.array(d.get("projection_matrix", {}).get("data", []), float)
        P = P.reshape(3, 4)[:, :3] if P.size == 12 else K.copy()
        return cls(int(d["image_width"]), int(d["image_height"]), K, np.pad(dist, (0, 5))[:5], P)

    @classmethod
    def pinhole(cls, width=640, height=480, f=650.0) -> "CameraModel":
        K = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])
        return cls(width, height, K, np.zeros(5), K.copy())

    @property
    def fx(self) -> float:
        return float(self.P[0, 0])

    @property
    def fy(self) -> float:
        return float(self.P[1, 1])

    @property
    def cx(self) -> float:
        return float(self.P[0, 2])

    @property
    def cy(self) -> float:
        return float(self.P[1, 2])


class Undistorter:
    """Remap a distorted frame onto the rectified camera P (plumb_bob model)."""

    def __init__(self, cam: CameraModel):
        self.cam = cam
        h, w = cam.height, cam.width
        v, u = np.mgrid[0:h, 0:w].astype(float)
        x = (u - cam.cx) / cam.fx
        y = (v - cam.cy) / cam.fy
        k1, k2, p1, p2, k3 = cam.dist
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        self._coords = np.array([yd * cam.K[1, 1] + cam.K[1, 2], xd * cam.K[0, 0] + cam.K[0, 2]])
        self.identity = not np.any(cam.dist)

    def __call__(self, img: np.ndarray) -> np.ndarray:
        if self.identity or img.shape[:2] != (self.cam.height, self.cam.width):
            return img
        chans = img[..., None] if img.ndim == 2 else img
        out = np.stack([ndimage.map_coordinates(chans[..., c], self._coords, order=1, mode="nearest")
                        for c in range(chans.shape[2])], axis=-1)
        return out[..., 0] if img.ndim == 2 else out


def _axis(spec: str) -> Tuple[int, float]:
    spec = spec.strip().lower()
    sign = -1.0 if spec.startswith("-") else 1.0
    name = spec.lstrip("+-")
    if name not in ("x", "y"):
        raise ValueError(f"camera axis must be +x/-x/+y/-y, got {spec!r}")
    return (0 if name == "x" else 1), sign


@dataclass
class Panorama:
    image: np.ndarray        # (rows, cols, 3) uint8, rows along world X
    x0: float
    y0: float
    ppm: float               # canvas pixels per mm
    distance_mm: float

    def world_to_px(self, x, y):
        return (np.asarray(x) - self.x0) * self.ppm - 0.5, (np.asarray(y) - self.y0) * self.ppm - 0.5

    def px_to_world(self, row, col):
        return self.x0 + (np.asarray(row) + 0.5) / self.ppm, self.y0 + (np.asarray(col) + 0.5) / self.ppm

    def meta(self) -> Dict:
        return {"x0": self.x0, "y0": self.y0, "ppm": self.ppm, "distance_mm": self.distance_mm,
                "rows": int(self.image.shape[0]), "cols": int(self.image.shape[1]),
                "mapping": "row -> X = x0 + (row + 0.5) / ppm; col -> Y = y0 + (col + 0.5) / ppm"}


class PanoramaBuilder:
    def __init__(self, cam: CameraModel, mount_xyz_mm: Sequence[float], u_axis: str = "+y",
                 v_axis: str = "+x", follows_gantry_y: bool = False, undistort: bool = True):
        self.cam = cam
        self.mount = np.asarray(mount_xyz_mm, float)
        self.u_axis, self.u_sign = _axis(u_axis)
        self.v_axis, self.v_sign = _axis(v_axis)
        if self.u_axis == self.v_axis:
            raise ValueError("u_axis and v_axis must be different world axes")
        self.follows_y = follows_gantry_y
        self._undistort = Undistorter(cam) if undistort else None
        self.frames: List[Tuple[np.ndarray, np.ndarray]] = []   # (image, camera xyz world)

    def camera_position(self, gantry_xy: Sequence[float]) -> np.ndarray:
        gx, gy = gantry_xy
        return self.mount + np.array([gx, gy if self.follows_y else 0.0, 0.0])

    def add_frame(self, img: np.ndarray, gantry_xy: Sequence[float]) -> None:
        """Cheap: only stores the frame (undistortion runs in build(), off the ROS callbacks)."""
        if img.ndim == 2:
            img = np.repeat(img[..., None], 3, axis=2)
        self.frames.append((np.ascontiguousarray(img[..., :3]), self.camera_position(gantry_xy)))

    def clear(self) -> None:
        self.frames = []

    def build(self, surface_z_mm: float, ppm: Optional[float] = None) -> Panorama:
        """surface_z_mm: typical height of the body surface (sets the scale)."""
        if not self.frames:
            raise ValueError("tidak ada frame kamera")
        cam = self.cam
        cams = np.array([c for _, c in self.frames])
        distance = float(np.median(cams[:, 2]) - surface_z_mm)
        if distance < 50.0:
            raise ValueError(f"jarak kamera ke permukaan tidak masuk akal ({distance:.0f} mm)")
        f_u = cam.fx / distance          # source px per mm along the image u axis
        f_v = cam.fy / distance
        out_ppm = ppm or (f_u + f_v) / 2.0
        # world extent covered by the frames
        half = {self.u_axis: cam.width / 2 / f_u, self.v_axis: cam.height / 2 / f_v}
        lo = cams[:, :2].min(axis=0) - [half[0], half[1]]
        hi = cams[:, :2].max(axis=0) + [half[0], half[1]]
        rows = int(np.ceil((hi[0] - lo[0]) * out_ppm))
        cols = int(np.ceil((hi[1] - lo[1]) * out_ppm))
        canvas = np.zeros((rows, cols, 3), np.uint8)
        X = lo[0] + (np.arange(rows) + 0.5) / out_ppm
        Y = lo[1] + (np.arange(cols) + 0.5) / out_ppm
        order = np.argsort(cams[:, 0])
        xs = cams[order, 0]
        # each canvas row takes the frame whose camera X is nearest
        bounds = np.concatenate([[-np.inf], (xs[1:] + xs[:-1]) / 2.0, [np.inf]])
        for k, idx in enumerate(order):
            img, c = self.frames[idx]
            rsel = np.flatnonzero((X >= bounds[k]) & (X < bounds[k + 1]))
            if len(rsel) == 0:
                continue
            if self._undistort is not None:
                img = self._undistort(img)
            world = {0: X[rsel], 1: Y}
            # pixel coordinates in the frame for the world rows/cols
            src_v = cam.cy + (world[self.v_axis] - c[self.v_axis]) * f_v * self.v_sign
            src_u = cam.cx + (world[self.u_axis] - c[self.u_axis]) * f_u * self.u_sign
            if self.v_axis == 0:       # image rows run along world X
                rv, cu = np.round(src_v).astype(int), np.round(src_u).astype(int)
                ok_r = (rv >= 0) & (rv < cam.height)
                ok_c = (cu >= 0) & (cu < cam.width)
                canvas[np.ix_(rsel[ok_r], np.flatnonzero(ok_c))] = img[np.ix_(rv[ok_r], cu[ok_c])]
            else:                      # image columns run along world X
                cu, rv = np.round(src_u).astype(int), np.round(src_v).astype(int)
                ok_r = (cu >= 0) & (cu < cam.width)
                ok_c = (rv >= 0) & (rv < cam.height)
                canvas[np.ix_(rsel[ok_r], np.flatnonzero(ok_c))] = \
                    img[np.ix_(rv[ok_c], cu[ok_r])].transpose(1, 0, 2)
        return Panorama(canvas, float(lo[0]), float(lo[1]), float(out_ppm), distance)


def heightmap_image(height: np.ndarray, mask: np.ndarray) -> np.ndarray:
    """Grey-shaded height map (rows = X) as RGB uint8, for display without a camera."""
    h = np.where(mask, height, 0.0)
    top = max(float(h.max()), 1.0)
    gx, gy = np.gradient(ndimage.gaussian_filter(h, 1.0))
    shade = np.clip(0.6 + 0.08 * (-gx - gy), 0, 1)
    val = np.where(mask, 0.25 + 0.75 * h / top, 0.0) * shade
    rgb = np.stack([val * 0.95, val * 0.85, val * 0.75], axis=-1)
    rgb[~mask] = (0.12, 0.12, 0.14)
    return (rgb * 255).astype(np.uint8)
