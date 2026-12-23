"""Synthetic prone human on the bed, for tests and the sensor simulator.

The body is a smooth union of ellipsoid caps (head, neck, shoulders,
chest, waist, buttocks, arms, legs, feet) placed with anthropometric ratios of
the stature. Heights are above the bed (z = bed_z_mm). Units mm.
"""

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

_P = 8.0

# (d_center/H, rx/H along body, ry mm across, y offset mm, height mm)
_PARTS: List[Tuple[float, float, float, float, float]] = [
    (0.065, 0.065, 85.0, 0.0, 190.0),     # head
    (0.135, 0.030, 55.0, 0.0, 120.0),     # neck
    (0.205, 0.045, 215.0, 0.0, 200.0),    # shoulders
    (0.270, 0.085, 185.0, 0.0, 225.0),    # chest / upper back
    (0.335, 0.050, 160.0, 0.0, 205.0),    # lower ribs (bridges chest -> waist)
    (0.385, 0.060, 140.0, 0.0, 195.0),    # waist
    (0.440, 0.050, 155.0, 0.0, 205.0),    # lower back (bridges waist -> buttocks)
    (0.495, 0.065, 180.0, 0.0, 235.0),    # buttocks
    (0.610, 0.090, 85.0, -95.0, 165.0),   # thigh R/L
    (0.610, 0.090, 85.0, 95.0, 165.0),
    (0.820, 0.110, 60.0, -95.0, 125.0),   # calf
    (0.820, 0.110, 60.0, 95.0, 125.0),
    (0.960, 0.040, 45.0, -95.0, 100.0),   # foot
    (0.960, 0.040, 45.0, 95.0, 100.0),
]
_ARMS: List[Tuple[float, float, float, float, float]] = [
    (0.330, 0.150, 45.0, -265.0, 85.0),
    (0.330, 0.150, 45.0, 265.0, 85.0),
]


@dataclass
class SimBody:
    stature_mm: float = 1700.0
    head_x_mm: float = 1600.0       # head top position on X
    head_toward: str = "x_max"      # body extends from the head toward -X when head is at x_max
    center_y_mm: float = 0.0
    bed_z_mm: float = 0.0
    arms: bool = True

    def _parts(self):
        return _PARTS + (_ARMS if self.arms else [])

    def height(self, x, y) -> np.ndarray:
        """Height above the bed at (x, y); 0 outside the body."""
        x = np.asarray(x, float)
        y = np.asarray(y, float)
        sign = -1.0 if self.head_toward == "x_max" else 1.0
        d = sign * (x - self.head_x_mm)          # distance from the head top toward the feet
        acc = np.zeros(np.broadcast(x, y).shape)
        H = self.stature_mm
        for dc, rx, ry, yo, hz in self._parts():
            u = (d - dc * H) / (rx * H)
            v = (y - self.center_y_mm - yo) / ry
            q = 1.0 - u * u - v * v
            acc += np.where(q > 0, (hz * np.sqrt(np.clip(q, 0, None)) / 100.0) ** _P, 0.0)
        # smooth union (p-norm) instead of max: no sharp creases between parts, like skin
        return 100.0 * acc ** (1.0 / _P)

    def surface_z(self, x, y) -> np.ndarray:
        return self.bed_z_mm + self.height(x, y)

    def landmark_x(self, ratio: float) -> float:
        sign = -1.0 if self.head_toward == "x_max" else 1.0
        return self.head_x_mm + sign * ratio * self.stature_mm

    def point_cloud(self, x_range=(0.0, 1800.0), y_range=(-450.0, 450.0), step_x=4.0,
                    step_y=4.0, noise_mm=1.0, seed=0) -> np.ndarray:
        """Bed + body as seen from above (what the LiDAR sweep would give)."""
        rng = np.random.default_rng(seed)
        xs = np.arange(x_range[0], x_range[1], step_x)
        ys = np.arange(y_range[0], y_range[1], step_y)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        Z = self.surface_z(X, Y) + rng.normal(0, noise_mm, X.shape)
        return np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)

    def raycast_scan(self, origin_mm, R, angles, range_max_mm=1500.0, step_mm=4.0) -> np.ndarray:
        """Ranges (m) for beams in the lidar plane (direction R @ (cos a, sin a, 0)).

        March each beam until it goes below the body/bed surface."""
        o = np.asarray(origin_mm, float)
        dirs = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=1) @ R.T
        ranges = np.full(len(angles), np.inf)
        t = np.arange(step_mm, range_max_mm, step_mm)
        for i, dvec in enumerate(dirs):
            if dvec[2] > -0.05:              # not pointing down: nothing to hit
                continue
            p = o[None, :] + t[:, None] * dvec[None, :]
            below = p[:, 2] <= self.surface_z(p[:, 0], p[:, 1])
            k = np.argmax(below)
            if below[k]:
                ranges[i] = t[k] / 1000.0
        return ranges
