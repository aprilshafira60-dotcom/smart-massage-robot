"""Coordinate frames (diadaptasi dari massage_arm/frames.py).

world  = base_link of the scanner URDF (bed frame, metres in files, mm here).
         +Z points up away from the bed.
gantry = /current_position x, y in mm. The scanner maps gantry x (mm) onto
         base_link X; gantry y is the second carriage axis.
arm    = frame of the AR4 firmware kinematics (mm, deg). For the hanging
         mount its Z axis points down toward the bed (thesis: larger Z = the
         arm reaches further down).

    p_world = arm_origin(gantry) + R_mount @ p_arm
    arm_origin(gantry) = mount_xyz + [sx * gx, sy * gy, 0]
"""

from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix for fixed-axis roll (X), pitch (Y), yaw (Z), radians."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


@dataclass
class GantryLimits:
    x_min: float = 0.0
    x_max: float = 1650.0
    y_min: float = 0.0
    y_max: float = 590.0

    def clamp(self, x: float, y: float) -> Tuple[float, float]:
        return (min(max(x, self.x_min), self.x_max),
                min(max(y, self.y_min), self.y_max))


@dataclass
class Workspace:
    """Axis-aligned box in the arm frame (mm) the planner may command."""

    x: Tuple[float, float] = (180.0, 480.0)
    y: Tuple[float, float] = (-200.0, 100.0)
    z: Tuple[float, float] = (200.0, 620.0)

    def contains(self, p: Sequence[float], margin: float = 0.0) -> bool:
        return all(lo + margin <= v <= hi - margin
                   for v, (lo, hi) in zip(p, (self.x, self.y, self.z)))

    def violation(self, p: Sequence[float]) -> str:
        out = []
        for name, v, (lo, hi) in zip("xyz", p, (self.x, self.y, self.z)):
            if v < lo or v > hi:
                out.append(f"{name}={v:.1f} not in [{lo:.0f}, {hi:.0f}]")
        return ", ".join(out)


class ArmMount:
    def __init__(self, xyz_mm: Sequence[float], rpy_deg: Sequence[float],
                 follows_gantry_x: bool = True, follows_gantry_y: bool = True,
                 gantry_x_sign: float = 1.0, gantry_y_sign: float = 1.0):
        self.xyz = np.asarray(xyz_mm, dtype=float)
        self.R = rpy_to_matrix(*np.radians(rpy_deg))
        self.follows_x = follows_gantry_x
        self.follows_y = follows_gantry_y
        self.sx = gantry_x_sign
        self.sy = gantry_y_sign

    def origin(self, gantry_xy: Sequence[float]) -> np.ndarray:
        gx, gy = gantry_xy
        return self.xyz + np.array([self.sx * gx if self.follows_x else 0.0,
                                    self.sy * gy if self.follows_y else 0.0, 0.0])

    def world_to_arm(self, p_world: Sequence[float], gantry_xy: Sequence[float]) -> np.ndarray:
        return self.R.T @ (np.asarray(p_world, float) - self.origin(gantry_xy))

    def arm_to_world(self, p_arm: Sequence[float], gantry_xy: Sequence[float]) -> np.ndarray:
        return self.origin(gantry_xy) + self.R @ np.asarray(p_arm, float)

    def gantry_for(self, p_world: Sequence[float], arm_xy: Sequence[float],
                   current_gantry: Sequence[float], limits: GantryLimits) -> Tuple[float, float]:
        """Gantry position that puts world point p_world at arm-frame (x, y) = arm_xy.

        Axes the arm does not follow keep their current gantry value."""
        p = np.asarray(p_world, float)
        g = np.array(current_gantry, float)
        for _ in range(3):  # arm z is free; iterate in case the mount is tilted
            p_arm = self.world_to_arm(p, g)
            want = np.array([arm_xy[0], arm_xy[1], p_arm[2]])
            origin = p - self.R @ want
            if self.follows_x:
                g[0] = (origin[0] - self.xyz[0]) / self.sx
            if self.follows_y:
                g[1] = (origin[1] - self.xyz[1]) / self.sy
        return limits.clamp(float(g[0]), float(g[1]))


class RigidMount:
    """Sensor fixed on the gantry carriage: p_world = origin(gantry) + R @ p_sensor (mm)."""

    def __init__(self, xyz_mm: Sequence[float], rpy_deg: Sequence[float],
                 follows_gantry_y: bool = False):
        self.xyz = np.asarray(xyz_mm, dtype=float)
        self.R = rpy_to_matrix(*np.radians(rpy_deg))
        self.follows_y = follows_gantry_y

    def origin(self, gantry_xy: Sequence[float]) -> np.ndarray:
        gx, gy = gantry_xy
        return self.xyz + np.array([gx, gy if self.follows_y else 0.0, 0.0])

    def to_world(self, pts_sensor: np.ndarray, gantry_xy: Sequence[float]) -> np.ndarray:
        """pts_sensor: (N, 3) in mm -> (N, 3) in base_link mm."""
        return np.asarray(pts_sensor, float) @ self.R.T + self.origin(gantry_xy)
