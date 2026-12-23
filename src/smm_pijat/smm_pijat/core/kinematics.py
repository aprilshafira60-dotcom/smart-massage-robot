"""AR4 kinematics, a Python replica of the Teensy firmware (main_67.2_massage.cpp).

On the real robot BOTH directions run on the Teensy, not on the PC:
  * ML (Cartesian target)  -> SolveInverseKinematics -> joint angles -> motor steps
  * motor steps / encoders -> joint angles -> SolveFowardKinematics -> reported pose
The PC only converts between the bed frame and the arm base frame (gantry offset).
This module reproduces the firmware so the simulator moves J1..J6 like the real arm,
rejects unreachable targets ("ER") and joint-limit violations, and the GUI can draw
the arm.

Firmware conventions (copied, not invented):
  * Modified DH (Craig), DHM_2_pose: T_i = RotX(alpha) . TransX(a) . RotZ(theta + q_i) . TransZ(d)
    with the UP / ar4_robot_params.yaml rows [theta_offset, alpha, d, a] (deg, mm).
  * pose = Base(identity) . T_1 ... T_6 . Tool, tool = xyzwpr_2_pose(TFx..TFrx).
  * Orientation travels as a rotation vector (u, v, w) in degrees (pose_2_xyzuvw /
    xyzuvw_2_pose). The protocol labels the three numbers "Rz Ry Rx" but the
    firmware treats them as rotation-vector components x, y, z.
  * Joint q valid when -limit_neg <= q <= limit_pos (robot_joints_valid).
  * IK keeps the solution closest to the current joints; wrist config "F" keeps J5 >= 0.

The firmware IK is analytic; here it is numeric (bounded least squares) seeded like
the firmware (current joints, then J5 = -90..90 in 30 degree steps). For the same
reachable target both pick the solution nearest to the current joints.
"""

from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class IKError(ValueError):
    """No joint solution inside the limits (the firmware answers "ER")."""


def dhm(alpha: float, a: float, theta: float, d: float) -> np.ndarray:
    """Firmware DHM_2_pose (angles in radians)."""
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [ca * st, ca * ct, -sa, -d * sa],
                     [sa * st, ct * sa, ca, d * ca],
                     [0.0, 0.0, 0.0, 1.0]])


def xyzwpr_to_pose(xyz: Sequence[float], rpy_rad: Sequence[float]) -> np.ndarray:
    """Firmware xyzwpr_2_pose: R = Rx(w) . Ry(p) . Rz(r)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("XYZ", rpy_rad).as_matrix()
    T[:3, 3] = xyz
    return T


def pose_to_xyzuvw(T: np.ndarray) -> np.ndarray:
    """4x4 -> [x, y, z, u, v, w] with the rotation vector in degrees (as reported)."""
    rv = Rotation.from_matrix(T[:3, :3]).as_rotvec()
    return np.concatenate([T[:3, 3], np.degrees(rv)])


def xyzuvw_to_pose(p: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.radians(p[3:6])).as_matrix()
    T[:3, 3] = p[:3]
    return T


@dataclass
class AR4Kinematics:
    dh: np.ndarray                 # (6, 4): theta_offset, alpha (deg), d, a (mm)
    tool: np.ndarray               # x, y, z (mm), rz, ry, rx (deg) as in the UP command
    limits_pos: np.ndarray         # (6,) deg
    limits_neg: np.ndarray         # (6,) deg, magnitude of the negative limit

    @classmethod
    def from_params(cls, params) -> "AR4Kinematics":
        """From hardware.ar4_protocol.RobotParams (= what UP sends)."""
        return cls(np.asarray(params.dh, float), np.asarray(params.tool_frame, float),
                   np.asarray(params.limits_pos, float), np.asarray(params.limits_neg, float))

    # ------------------------------------------------------------ forward
    def _tool_pose(self) -> np.ndarray:
        # UP puts TFrz, TFry, TFrx into Robot_Kin_Tool[3..5], used as (rx, ry, rz)
        return xyzwpr_to_pose(self.tool[:3], np.radians(self.tool[3:6]))

    def frames(self, q_deg: Sequence[float]) -> List[np.ndarray]:
        """Base, after J1..J6, and the tool tip: 8 poses in the arm base frame."""
        T = np.eye(4)
        out = [T.copy()]
        for (theta, alpha, d, a), q in zip(self.dh, q_deg):
            T = T @ dhm(np.radians(alpha), a, np.radians(theta + q), d)
            out.append(T.copy())
        out.append(T @ self._tool_pose())
        return out

    def fk(self, q_deg: Sequence[float]) -> np.ndarray:
        return self.frames(q_deg)[-1]

    def fk_xyzuvw(self, q_deg: Sequence[float]) -> np.ndarray:
        return pose_to_xyzuvw(self.fk(q_deg))

    def joint_positions(self, q_deg: Sequence[float]) -> np.ndarray:
        """(8, 3) origins for drawing the arm."""
        return np.array([T[:3, 3] for T in self.frames(q_deg)])

    # ------------------------------------------------------------ limits
    def within_limits(self, q_deg: Sequence[float], tol: float = 1e-6) -> bool:
        q = np.asarray(q_deg, float)
        return bool(np.all(q >= -self.limits_neg - tol) and np.all(q <= self.limits_pos + tol))

    def limit_violations(self, q_deg: Sequence[float]) -> List[int]:
        q = np.asarray(q_deg, float)
        return [i + 1 for i in range(6) if q[i] < -self.limits_neg[i] - 1e-6 or q[i] > self.limits_pos[i] + 1e-6]

    # ------------------------------------------------------------ inverse
    def _solve(self, target: np.ndarray, seed: np.ndarray) -> Optional[np.ndarray]:
        lo, hi = -self.limits_neg, self.limits_pos
        seed = np.clip(seed, lo + 1e-6, hi - 1e-6)
        Rt = target[:3, :3]

        def residual(q):
            T = self.fk(q)
            rot_err = Rotation.from_matrix(Rt.T @ T[:3, :3]).as_rotvec()
            return np.concatenate([T[:3, 3] - target[:3, 3], 200.0 * rot_err])  # 1 rad ~ 200 mm

        sol = least_squares(residual, seed, bounds=(lo, hi), xtol=1e-10, ftol=1e-10,
                            gtol=1e-10, max_nfev=200)
        r = residual(sol.x)
        if np.linalg.norm(r[:3]) < 0.05 and np.linalg.norm(r[3:]) / 200.0 < np.radians(0.05):
            return sol.x
        return None

    def ik(self, target_xyzuvw: Sequence[float], q_current: Sequence[float],
           wrist: str = "F") -> np.ndarray:
        """Joint angles (deg) for a target pose, nearest to q_current, inside the limits."""
        target = xyzuvw_to_pose(target_xyzuvw)
        cur = np.asarray(q_current, float)
        seeds = [cur] + [np.r_[cur[:4], j5, cur[5]] for j5 in range(-90, 91, 30)]
        best, best_cost = None, np.inf
        for k, seed in enumerate(seeds):
            q = self._solve(target, np.asarray(seed, float))
            if q is None:
                continue
            if wrist == "F" and q[4] < -0.5 and abs(q[4]) > 2.0:
                continue
            if wrist == "N" and q[4] > 0.5 and abs(q[4]) > 2.0:
                continue
            cost = float(np.abs(q - cur).sum())
            if cost < best_cost:
                best, best_cost = q, cost
            if k == 0 and cost < 30.0:
                break          # the continuous solution from the current joints is good
        if best is None:
            raise IKError(f"tidak ada solusi IK dalam batas joint untuk "
                          f"xyz=({target_xyzuvw[0]:.1f}, {target_xyzuvw[1]:.1f}, {target_xyzuvw[2]:.1f})")
        return best
