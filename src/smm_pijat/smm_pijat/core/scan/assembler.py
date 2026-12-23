"""LaserScan + gantry position -> 3D points in base_link (mm), without ROS.

The RPLiDAR on the gantry carriage scans a plane across the bed (Y-Z) at the
current gantry X. Stacking the slices while the gantry travels gives the body
surface. The mount comes from the old URDF (lidar_link: z = 888 mm,
pitch -90 deg), so a beam at angle a points along R @ (cos a, sin a, 0).
"""

import bisect
import threading
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ..frames import RigidMount


class PositionHistory:
    """Recent gantry positions, interpolated at an arbitrary time (seconds)."""

    def __init__(self, keep_s: float = 10.0):
        self.keep_s = keep_s
        self._t: List[float] = []
        self._xy: List[Tuple[float, float]] = []
        self._lock = threading.Lock()

    def add(self, t: float, x: float, y: float) -> None:
        with self._lock:
            if self._t and t < self._t[-1]:
                return
            self._t.append(t)
            self._xy.append((x, y))
            while self._t and self._t[0] < t - self.keep_s:
                self._t.pop(0)
                self._xy.pop(0)

    def at(self, t: float, max_extrapolate_s: float = 0.3) -> Optional[Tuple[float, float]]:
        with self._lock:
            if not self._t:
                return None
            if t <= self._t[0]:
                return self._xy[0] if self._t[0] - t <= max_extrapolate_s else None
            if t >= self._t[-1]:
                return self._xy[-1] if t - self._t[-1] <= max_extrapolate_s else None
            i = bisect.bisect_right(self._t, t)
            t0, t1 = self._t[i - 1], self._t[i]
            a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            (x0, y0), (x1, y1) = self._xy[i - 1], self._xy[i]
            return x0 + a * (x1 - x0), y0 + a * (y1 - y0)


def scan_to_sensor_points(ranges_m: Sequence[float], angle_min: float, angle_increment: float,
                          range_min_mm: float, range_max_mm: float) -> np.ndarray:
    """Polar LaserScan -> (N, 3) points in the lidar frame (mm); invalid beams dropped."""
    r = np.asarray(ranges_m, float) * 1000.0
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min_mm) & (r <= range_max_mm)
    r, a = r[ok], a[ok]
    return np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1)


class ScanAssembler:
    def __init__(self, mount: RigidMount, range_min_mm: float = 150.0,
                 range_max_mm: float = 1500.0, max_angle_from_down_deg: float = 70.0,
                 crop_x_mm: Sequence[float] = (-1e9, 1e9), crop_y_mm: Sequence[float] = (-1e9, 1e9),
                 crop_z_mm: Sequence[float] = (-1e9, 1e9)):
        self.mount = mount
        self.range_min_mm = range_min_mm
        self.range_max_mm = range_max_mm
        self.cos_max = np.cos(np.radians(max_angle_from_down_deg))
        self.crop = np.array([crop_x_mm, crop_y_mm, crop_z_mm], float)
        self._chunks: List[np.ndarray] = []
        self._lock = threading.Lock()
        self.n_scans = 0

    def clear(self) -> None:
        with self._lock:
            self._chunks = []
            self.n_scans = 0

    def scan_to_world(self, ranges_m, angle_min, angle_increment,
                      gantry_xy: Sequence[float]) -> np.ndarray:
        p = scan_to_sensor_points(ranges_m, angle_min, angle_increment,
                                  self.range_min_mm, self.range_max_mm)
        if len(p) == 0:
            return p
        dirs = p / np.linalg.norm(p, axis=1, keepdims=True)
        down = -(dirs @ self.mount.R.T)[:, 2]          # cos(angle between beam and -Z)
        p = p[down >= self.cos_max]
        w = self.mount.to_world(p, gantry_xy)
        lo, hi = self.crop[:, 0], self.crop[:, 1]
        return w[np.all((w >= lo) & (w <= hi), axis=1)]

    def add_scan(self, ranges_m, angle_min, angle_increment, gantry_xy) -> int:
        w = self.scan_to_world(ranges_m, angle_min, angle_increment, gantry_xy)
        with self._lock:
            if len(w):
                self._chunks.append(w.astype(np.float32))
            self.n_scans += 1
        return len(w)

    def points(self) -> np.ndarray:
        with self._lock:
            if not self._chunks:
                return np.zeros((0, 3), np.float32)
            return np.concatenate(self._chunks, axis=0)

    @property
    def n_points(self) -> int:
        with self._lock:
            return int(sum(len(c) for c in self._chunks))
