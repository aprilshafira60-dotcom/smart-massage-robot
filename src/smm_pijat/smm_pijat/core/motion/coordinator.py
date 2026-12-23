"""Execute a massage plan by coordinating the XY gantry and the AR4 arm.

Diadaptasi dari massage_arm/executor.py: titik/jalur sekarang langsung berupa
geometri dunia di MassageTask (hasil template + body model), bukan id dari file.

Techniques
  pressing       at points: hover -> press down (in small steps) -> hold -> release, N cycles
  kneading       at points: press, then circles of radius r while in contact
  sweeping       along a path, in contact (mengurut)
  kneading_path  along a path, small circles while travelling (kneading + sweeping)

Gantry/arm coordination
  * Points, and paths that fit in the arm workspace: the gantry first carries
    the arm over the area (arm lifted to transit height), stops, then the arm
    massages ("arm_only").
  * Paths longer than the arm workspace: the gantry travels along the path at a
    slow constant speed while the arm keeps the tool on the path and in contact,
    re-targeting from the live /current_position before every arm move
    ("simultaneous").

Safety rules enforced here
  * dry_run raises every target by dry_run_clearance_mm, so nothing touches the
    body. It is the default.
  * Depth into the body is limited (plan validation) and pressing descends in
    press_step_mm increments so force/abort/E-stop are checked between steps.
  * Force >= force_limit_n, an operator abort, or the gantry E-stop flag abort
    the session; the arm is lifted (unless the E-stop is active) and the gantry
    holds position.
  * The gantry only repositions with the arm lifted to transit height
    (highest scanned point of the body + transit_clearance_mm; plans made
    before body_max_z existed fall back to their own highest point).
  * A running AR4 move cannot be interrupted from the PC: the physical E-stop
    remains the primary emergency stop.
"""

import csv
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ...hardware.ar4_client import Ar4Alarm, Ar4Client, Ar4EStop, Ar4Error, Ar4ForceStop
from ...hardware.ar4_protocol import MotionProfile
from ...hardware.gantry import GantryInterface
from ..frames import ArmMount, GantryLimits, Workspace
from ..geometry import path_length, point_at_fraction, resample_path
from .tasks import MassagePlan, MassageTask


class Aborted(Exception):
    """Stop the whole session."""


class ForceLimitExceeded(Aborted):
    pass


class TargetSkipped(Exception):
    """Skip the current target/path, continue with the next one."""


@dataclass
class ExecutorConfig:
    dry_run: bool = True
    dry_run_clearance_mm: float = 50.0
    max_depth_mm: float = 20.0
    force_limit_n: float = 15.0
    force_required: bool = False
    force_max_age_s: float = 0.5
    tool_orientation_deg: Optional[Sequence[float]] = None   # rz, ry, rx; None = keep current
    workspace: Workspace = field(default_factory=Workspace)
    work_center_xy_mm: Tuple[float, float] = (330.0, -50.0)
    reposition_margin_mm: float = 30.0
    gantry_limits: GantryLimits = field(default_factory=GantryLimits)
    gantry_tolerance_mm: float = 1.5
    gantry_timeout_s: float = 180.0
    gantry_lead_s: float = 0.15
    transit_clearance_mm: float = 80.0
    min_arm_step_mm: float = 1.0
    tare_at_start: bool = True             # zero the load cell at transit height
    tare_max_preload_n: float = 5.0        # refuse to tare if the tool already feels this much
    accel_pct: float = 10.0
    decel_pct: float = 10.0
    ramp_pct: float = 50.0
    wrist_config: str = "F"


def _now() -> float:
    return time.monotonic()


class MassageCoordinator:
    def __init__(self, arm: Ar4Client, gantry: GantryInterface, mount: ArmMount,
                 cfg: ExecutorConfig,
                 force_fn: Optional[Callable[[], Tuple[Optional[float], float]]] = None,
                 log: Callable[[str], None] = print,
                 status_fn: Optional[Callable[[Dict], None]] = None,
                 record_dir: Optional[str] = None):
        self.arm = arm
        self.gantry = gantry
        self.mount = mount
        self.cfg = cfg
        if force_fn is None and getattr(arm, "force_enabled", False):
            force_fn = arm.force_age
        self.force_fn = force_fn
        self.log = log
        self.status_fn = status_fn
        self.record_dir = record_dir
        self.stop_event = threading.Event()
        self.pause_event = threading.Event()

        self._orient: List[float] = [0.0, 0.0, 0.0]
        self._tool_world: Optional[np.ndarray] = None   # last commanded tool point (mm)
        self._surface_z: Optional[float] = None         # surface height at current target
        self._transit_z = 0.0
        self._in_contact = False
        self._retracting = False
        self._status: Dict = {}
        self._csv = None
        self._csv_file = None
        self._t0 = _now()
        self.skipped: List[str] = []
        self.record_path: Optional[str] = None

    # ------------------------------------------------------------------ status
    def _set_status(self, **kw) -> None:
        self._status.update(kw)
        if self.status_fn:
            self.status_fn(dict(self._status))

    def _open_record(self) -> None:
        if not self.record_dir:
            return
        os.makedirs(self.record_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.record_path = os.path.join(self.record_dir, f"massage_{stamp}.csv")
        self._csv_file = open(self.record_path, "w", newline="")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(["t_s", "step", "technique", "phase", "target", "in_contact",
                            "world_x", "world_y", "world_z", "arm_x", "arm_y", "arm_z",
                            "gantry_x", "gantry_y", "reported_x", "reported_y", "reported_z",
                            "force_n", "dry_run"])

    def _record(self, p_world, p_arm, g, status) -> None:
        if not self._csv:
            return
        force = self._force()
        rep = status.pose[:3] if status else [float("nan")] * 3
        self._csv.writerow([f"{_now() - self._t0:.3f}", self._status.get("step", ""),
                            self._status.get("technique", ""), self._status.get("phase", ""),
                            self._status.get("target", ""), int(self._in_contact),
                            *[f"{v:.2f}" for v in p_world], *[f"{v:.2f}" for v in p_arm],
                            f"{g[0]:.2f}", f"{g[1]:.2f}", *[f"{v:.2f}" for v in rep],
                            "" if force is None else f"{force:.3f}", int(self.cfg.dry_run)])

    def _close_record(self) -> None:
        if self._csv_file:
            self._csv_file.close()
            self._csv_file = None
            self._csv = None

    # ------------------------------------------------------------------ safety
    def _force(self) -> Optional[float]:
        if not self.force_fn:
            return None
        if getattr(self.arm, "force_enabled", False):
            _, arm_age = self.arm.force_age()
            if arm_age > 0.2:
                try:
                    self.arm.try_read_force()   # fresh sample between moves / while holding
                except Ar4Error as e:
                    self.log(f"[massage] gagal membaca load cell: {e}")
        value, age = self.force_fn()
        if value is None or age > self.cfg.force_max_age_s:
            return None
        return value

    def _check_force(self) -> None:
        f = self._force()
        if f is None:
            if self.cfg.force_required and not self.cfg.dry_run and self._in_contact:
                raise Aborted("tidak ada data sensor gaya (/arm/force) saat kontak")
            return
        if f >= self.cfg.force_limit_n:
            raise ForceLimitExceeded(f"gaya {f:.1f} N melebihi batas {self.cfg.force_limit_n:.1f} N")

    def _check(self, allow_pause: bool = False) -> None:
        if self._retracting:
            return
        if self.stop_event.is_set():
            raise Aborted("dihentikan operator")
        if self.gantry.estop_active():
            raise Aborted("E-stop gantry aktif")
        self._check_force()
        if allow_pause and self.pause_event.is_set():
            self._set_status(state="paused")
            self.log("[massage] dijeda")
            while self.pause_event.is_set():
                if self.stop_event.is_set():
                    raise Aborted("dihentikan operator")
                if self.gantry.estop_active():
                    raise Aborted("E-stop gantry aktif")
                time.sleep(0.05)
            self._set_status(state="running")
            self.log("[massage] dilanjutkan")

    # ------------------------------------------------------------------ motion
    def _profile(self, speed: float) -> MotionProfile:
        return MotionProfile(speed=speed, speed_type="m", accel=self.cfg.accel_pct,
                             decel=self.cfg.decel_pct, ramp=self.cfg.ramp_pct,
                             wrist_config=self.cfg.wrist_config)

    def _gantry_xy(self) -> np.ndarray:
        pos = self.gantry.position()
        if pos is None:
            raise Aborted("posisi gantry belum diterima (/current_position)")
        return np.array(pos, float)

    def _clearance(self) -> np.ndarray:
        return np.array([0.0, 0.0, self.cfg.dry_run_clearance_mm if self.cfg.dry_run else 0.0])

    def _move_world(self, p_world, speed: float, contact: bool,
                    gantry_xy: Optional[np.ndarray] = None, check: bool = True):
        if check:
            self._check()
        g = self._gantry_xy() if gantry_xy is None else np.asarray(gantry_xy, float)
        p_world = np.asarray(p_world, float)
        p_arm = self.mount.world_to_arm(p_world, g)
        if not self.cfg.workspace.contains(p_arm):
            raise TargetSkipped("di luar ruang kerja lengan: " + self.cfg.workspace.violation(p_arm))
        dist = (float(np.linalg.norm(p_world - self._tool_world))
                if self._tool_world is not None else 200.0)
        timeout = dist / max(speed, 0.1) * 2.5 + 8.0
        try:
            status = self.arm.move_linear([*p_arm, *self._orient], self._profile(speed), timeout)
        except Ar4Alarm as e:
            raise TargetSkipped(str(e))
        except Ar4ForceStop as e:
            # the firmware stopped mid-move; continue from where the tool really is
            self._tool_world = self.mount.arm_to_world(e.status.pose[:3], g)
            self._in_contact = True
            self._record(self._tool_world, e.status.pose[:3], g, e.status)
            raise ForceLimitExceeded(str(e))
        self._tool_world = p_world
        self._in_contact = contact
        self._record(p_world, p_arm, g, status)
        if check:
            self._check()
        return status

    def _go_transit(self) -> None:
        """Lift straight up to transit height (free-space speed)."""
        if self._tool_world is None or self._tool_world[2] >= self._transit_z - 0.5:
            return
        up = self._tool_world.copy()
        up[2] = self._transit_z
        self._set_status(phase="transit")
        self._move_world(up, self._travel_speed, contact=False)

    def _move_gantry(self, target: Tuple[float, float], speed: float) -> None:
        g0 = self._gantry_xy()
        target = np.array(self.cfg.gantry_limits.clamp(*target))
        if np.linalg.norm(target - g0) <= self.cfg.gantry_tolerance_mm:
            return
        self._go_transit()
        self._set_status(phase="gantry", gantry_target=[round(float(v), 1) for v in target])
        self.log(f"[massage] gantry -> x={target[0]:.1f} y={target[1]:.1f} mm")
        origin0 = self.mount.origin(g0)
        self.gantry.set_speed(speed)
        self.gantry.move_to(float(target[0]), float(target[1]))
        deadline = _now() + self.cfg.gantry_timeout_s
        settled = 0
        while True:
            self._check()
            g = self._gantry_xy()
            if np.linalg.norm(g - target) <= self.cfg.gantry_tolerance_mm:
                settled += 1
                if settled >= 3:
                    break
            else:
                settled = 0
            if _now() > deadline:
                self.gantry.hold()
                raise Aborted("gantry tidak mencapai target (cek limit switch / clamp firmware)")
            time.sleep(0.05)
        if self._tool_world is not None:
            self._tool_world = self._tool_world + (self.mount.origin(self._gantry_xy()) - origin0)

    def _fits(self, points: Sequence[np.ndarray], g: np.ndarray, margin: float = 0.0) -> bool:
        return all(self.cfg.workspace.contains(self.mount.world_to_arm(p, g), margin)
                   for p in points)

    def _bring_into_reach(self, points: Sequence[np.ndarray], gantry_speed: float) -> np.ndarray:
        """Move the gantry (if needed) so all points are inside the arm workspace."""
        g = self._gantry_xy()
        if self._fits(points, g, self.cfg.reposition_margin_mm):
            return g
        pts = np.asarray(points)
        center = (pts.min(axis=0) + pts.max(axis=0)) / 2.0
        g_new = np.array(self.mount.gantry_for(center, self.cfg.work_center_xy_mm, g,
                                               self.cfg.gantry_limits))
        if not self._fits(points, g_new):
            raise TargetSkipped("tidak terjangkau walau gantry dipindah "
                                "(cek batas gantry / workspace lengan / arm_mount)")
        self._move_gantry(tuple(g_new), gantry_speed)
        return self._gantry_xy()

    def _hover(self, above: np.ndarray) -> None:
        """Arrive at a hover point coming from transit height."""
        if self._tool_world is not None and np.linalg.norm(self._tool_world - above) < 0.5:
            return
        self._go_transit()
        self._set_status(phase="approach")
        over = above.copy()
        over[2] = max(self._transit_z, above[2])
        self._move_world(over, self._travel_speed, contact=False)
        self._move_world(above, self._travel_speed, contact=False)

    def _press_down(self, surface: np.ndarray, bottom_z: float, step: MassageTask) -> None:
        """Descend vertically onto `surface` (xy) down to bottom_z, in steps."""
        self._set_status(phase="press")
        x, y, sz = surface
        start_z = sz + min(2.0, step.approach_height_mm)
        if self._tool_world is None or self._tool_world[2] > start_z:
            self._move_world([x, y, start_z], step.contact_speed_mm_s, contact=False)
        use_force = step.force_target_n is not None and not self.cfg.dry_run
        if use_force and self._force() is None:
            if self.cfg.force_required:
                raise Aborted("force_target_n dipakai tetapi /arm/force tidak ada")
            self.log("[massage] PERINGATAN: force_target_n diabaikan, data /arm/force tidak ada")
            use_force = False
        z = self._tool_world[2]
        while z > bottom_z + 1e-6:
            z = max(bottom_z, z - step.press_step_mm)
            self._move_world([x, y, z], step.contact_speed_mm_s, contact=z < sz + 0.5)
            if use_force:
                f = self._force()
                if f is not None and f >= step.force_target_n:
                    self.log(f"[massage] gaya target {f:.1f} N tercapai pada "
                             f"kedalaman {sz - z:.1f} mm")
                    break

    def _hold(self, seconds: float) -> None:
        self._set_status(phase="hold")
        end = _now() + seconds
        while _now() < end:
            self._check()
            time.sleep(0.05)

    def _lift_to(self, p: np.ndarray, speed: float) -> None:
        self._set_status(phase="release")
        self._move_world(p, speed, contact=False)

    def _retract_after_failure(self) -> None:
        """Best effort: lift the tool straight up out of contact."""
        if self._tool_world is None:
            return
        near_surface = (self._surface_z is not None
                        and self._tool_world[2] < self._surface_z + 5.0)
        if not (self._in_contact or near_surface):
            return
        base_z = self._surface_z if self._surface_z is not None else self._tool_world[2]
        target = self._tool_world.copy()
        target[2] = max(self._tool_world[2], base_z + 30.0)
        if target[2] - self._tool_world[2] < 0.5:
            return
        self._retracting = True
        try:
            self.log("[massage] mengangkat lengan dari permukaan...")
            self._move_world(target, 8.0, contact=False, check=False)
        except Exception as e:  # noqa: BLE001 - report and keep going with shutdown
            self.log(f"[massage] GAGAL mengangkat lengan: {e} -- periksa robot secara manual!")
        finally:
            self._retracting = False

    # ------------------------------------------------------------------ run
    def run(self, plan: MassagePlan) -> Dict:
        self.stop_event.clear()
        self.skipped = []
        self._t0 = _now()
        self._open_record()
        self._status = {"state": "running", "dry_run": self.cfg.dry_run,
                        "total_steps": len(plan.active), "skipped": []}
        try:
            status = self.arm.request_position()
            g = self._gantry_xy()
            self._orient = (list(self.cfg.tool_orientation_deg)
                            if self.cfg.tool_orientation_deg else list(status.pose[3:6]))
            self._tool_world = self.mount.arm_to_world(status.pose[:3], g)
            if plan.body_max_z is None:
                self.log("[massage] PERINGATAN: rencana tanpa body_max_z (dibuat versi lama): tinggi "
                         "transit hanya dari titik rencana; buat ulang rencana dari sesi scan")
            # above every (dry-run shifted) target AND above the whole scanned body, which
            # the tool crosses while the gantry moves between steps
            top = plan.max_z() + self._clearance()[2]
            if plan.body_max_z is not None:
                top = max(top, float(plan.body_max_z))
            self._transit_z = top + self.cfg.transit_clearance_mm
            # transit height at the XY where the ready pose will put the tool (the work
            # centre when the tool is outside the workspace, e.g. right after calibration)
            p_check = self._ready_target(g)[1]
            if not self.cfg.workspace.contains(p_check):
                raise Aborted("ketinggian transit tidak terjangkau lengan: "
                              + self.cfg.workspace.violation(p_check)
                              + " -- cek arm_mount_xyz_mm / transit_clearance_mm")
            self._ready_pose(status)
            if getattr(self.arm, "force_enabled", False) and self.cfg.tare_at_start:
                self._go_transit()
                self._tare()
            self.log(f"[massage] mulai {'DRY-RUN (di udara, +%.0f mm)' % self.cfg.dry_run_clearance_mm if self.cfg.dry_run else 'KONTAK NYATA'}; "
                     f"orientasi tool rz/ry/rx={self._orient}; transit z={self._transit_z:.0f} mm")
            for k, step in enumerate(plan.active):
                self._check(allow_pause=True)
                self._set_status(step=step.title, step_index=k,
                                 technique=step.technique, target="", phase="")
                self.log(f"[massage] === {step.title} ===")
                self._travel_speed = step.travel_speed_mm_s
                getattr(self, f"_do_{step.technique}")(step)
            self._go_transit()
            self._set_status(state="complete", phase="", target="")
            self.log("[massage] selesai" + (f"; dilewati: {self.skipped}" if self.skipped else ""))
        except Aborted as e:
            self.log(f"[massage] DIHENTIKAN: {e}")
            self._set_status(state="aborted", message=str(e))
            self.gantry.hold()
            if "E-stop" not in str(e):
                self._retract_after_failure()
            raise
        except Ar4EStop as e:
            self._set_status(state="aborted", message=str(e))
            self.gantry.hold()
            raise Aborted(str(e))
        except Ar4Error as e:
            # Communication / collision problem: arm state is uncertain, do not move it.
            self._set_status(state="aborted", message=str(e))
            self.gantry.hold()
            raise Aborted(f"kesalahan lengan: {e}")
        finally:
            self._close_record()
        return dict(self._status)

    _travel_speed = 40.0

    def _ready_pose(self, status) -> None:
        """Joint move (MJ) to transit height with the massage tool orientation.

        ML interpolates the pose numbers linearly (firmware), so changing the
        orientation with ML can pass through unreachable poses ("ER"); the
        previous researcher's HMI programs also start with Move J."""
        g = self._gantry_xy()
        inside = self.cfg.workspace.contains(np.asarray(status.pose[:3], float))
        if inside and np.allclose(status.pose[3:6], self._orient, atol=0.5):
            return
        here, p_arm = self._ready_target(g)
        self._set_status(phase="ready")
        self.log(f"[massage] ke pose siap (Move J): arm xyz={np.round(p_arm, 1).tolist()} "
                 f"orientasi {self._orient}")
        prof = MotionProfile(speed=15.0, speed_type="p", accel=self.cfg.accel_pct,
                             decel=self.cfg.decel_pct, ramp=self.cfg.ramp_pct,
                             wrist_config=self.cfg.wrist_config)
        try:
            st = self.arm.move_joint_to_pose([*p_arm, *self._orient], prof)
        except Ar4Alarm as e:
            raise Aborted(f"pose siap tidak terjangkau ({e}); cek tool_orientation_deg / arm_mount")
        self._tool_world = here
        self._in_contact = False
        self._record(here, p_arm, g, st)

    def _ready_target(self, g: np.ndarray):
        """(world, arm) point of the ready pose: tool XY kept if it is inside the arm
        workspace, otherwise the work centre; Z = transit height."""
        here = self._tool_world.copy()
        here[2] = self._transit_z
        p_arm = self.mount.world_to_arm(here, g)
        if not self.cfg.workspace.contains(p_arm):
            p_arm = np.array([*self.cfg.work_center_xy_mm, p_arm[2]])
            here = self.mount.arm_to_world(p_arm, g)
        return here, p_arm

    def _tare(self) -> None:
        before = self.arm.read_force()
        if before is not None and before.valid and abs(before.newton) > self.cfg.tare_max_preload_n:
            raise Aborted(f"load cell membaca {before.newton:.1f} N sebelum tare: tool menyentuh "
                          "sesuatu atau kalibrasi load cell salah")
        offset = self.arm.tare_force()
        self.log(f"[massage] load cell di-tare (offset {offset})")

    def _skip(self, what: str, reason: Exception) -> None:
        self.log(f"[massage] LEWATI {what}: {reason}")
        self.skipped.append(what)
        self._set_status(skipped=list(self.skipped))
        self._retract_after_failure()

    # ------------------------------------------------------------------ techniques
    def _do_pressing(self, step: MassageTask) -> None:
        for tid, point in step.points:
            self._check(allow_pause=True)
            self._set_status(target=tid)
            try:
                surface = point + self._clearance()
                self._surface_z = surface[2]
                bottom = surface - [0.0, 0.0, step.depth_mm]
                above = surface + [0.0, 0.0, step.approach_height_mm]
                self._bring_into_reach([bottom, above], step.gantry_speed_mm_s)
                self._hover(above)
                for c in range(step.cycles):
                    self._set_status(cycle=f"{c + 1}/{step.cycles}")
                    self._press_down(surface, bottom[2], step)
                    self._hold(step.hold_s)
                    last = c == step.cycles - 1
                    lift = above if last else surface + [0.0, 0.0, step.release_height_mm]
                    self._lift_to(lift, step.contact_speed_mm_s)
            except (TargetSkipped, KeyError) as e:
                self._skip(f"{step.title}/{tid}", e)

    def _circle_point(self, center: np.ndarray, radius: float, theta: float,
                      depth_wave: float) -> np.ndarray:
        dz = depth_wave * 0.5 * (1.0 - math.cos(theta))
        return center + [radius * math.cos(theta), radius * math.sin(theta), -dz]

    def _do_kneading(self, step: MassageTask) -> None:
        for tid, point in step.points:
            self._check(allow_pause=True)
            self._set_status(target=tid)
            try:
                surface = point + self._clearance()
                self._surface_z = surface[2]
                bottom = surface - [0.0, 0.0, step.depth_mm]
                r = step.radius_mm
                ring = [self._circle_point(bottom, r, t, step.depth_wave_mm)
                        for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
                start_surface = surface + [r, 0.0, 0.0]
                above = start_surface + [0.0, 0.0, step.approach_height_mm]
                self._bring_into_reach(ring + [above], step.gantry_speed_mm_s)
                self._hover(above)
                self._press_down(start_surface, bottom[2], step)
                n = step.segments_per_circle * step.circles
                self._set_status(phase="knead")
                for k in range(1, n + 1):
                    theta = 2 * math.pi * k / step.segments_per_circle
                    self._set_status(cycle=f"{(k - 1) // step.segments_per_circle + 1}/{step.circles}")
                    self._move_world(self._circle_point(bottom, r, theta, step.depth_wave_mm),
                                     step.contact_speed_mm_s, contact=True)
                self._lift_to(above, step.contact_speed_mm_s)
            except (TargetSkipped, KeyError) as e:
                self._skip(f"{step.title}/{tid}", e)

    def _do_sweeping(self, step: MassageTask) -> None:
        self._follow_path(step, knead=False)

    def _do_kneading_path(self, step: MassageTask) -> None:
        self._follow_path(step, knead=True)

    def _follow_path(self, step: MassageTask, knead: bool) -> None:
        self._check(allow_pause=True)
        self._set_status(target=step.title)
        try:
            raw = np.asarray(step.path, float) + self._clearance()
            spacing = (step.circle_spacing_mm / step.segments_per_circle if knead
                       else step.spacing_mm)
            surface = resample_path(raw, max(spacing, 1.0))
            contact = surface - [0.0, 0.0, step.depth_mm]
            r = step.radius_mm if knead else 0.0
            margin_pts = [c + [dx, dy, 0.0] for c in contact
                          for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r))] if knead else list(contact)
            above_pts = [s + [0.0, 0.0, step.approach_height_mm] for s in surface[[0, -1]]]
            mode = self._choose_mode(step, margin_pts + above_pts)
            self.log(f"[massage] jalur {step.title}: {path_length(surface):.0f} mm, mode={mode}")
            passes = getattr(step, "passes", 1) or 1
            for p in range(passes):
                self._set_status(cycle=f"{p + 1}/{passes}", mode=mode)
                if mode == "arm_only":
                    self._path_arm_only(step, surface, contact, knead)
                else:
                    self._path_simultaneous(step, surface, contact, knead)
        except (TargetSkipped, KeyError) as e:
            self.gantry.hold()
            self._skip(step.title, e)

    def _choose_mode(self, step: MassageTask, points: List[np.ndarray]) -> str:
        if step.mode == "simultaneous":
            return "simultaneous"
        g = self._gantry_xy()
        pts = np.asarray(points)
        center = (pts.min(axis=0) + pts.max(axis=0)) / 2.0
        g_fit = np.array(self.mount.gantry_for(center, self.cfg.work_center_xy_mm, g,
                                               self.cfg.gantry_limits))
        fits = self._fits(points, g) or self._fits(points, g_fit)
        if step.mode == "arm_only":
            if not fits:
                raise TargetSkipped("jalur terlalu panjang untuk mode arm_only")
            return "arm_only"
        return "arm_only" if fits else "simultaneous"

    def _knead_offset(self, step: MassageTask, k: int) -> np.ndarray:
        theta = 2 * math.pi * k / step.segments_per_circle
        dz = step.depth_wave_mm * 0.5 * (1.0 - math.cos(theta))
        return np.array([step.radius_mm * math.cos(theta), step.radius_mm * math.sin(theta), -dz])

    def _path_arm_only(self, step: MassageTask, surface: np.ndarray, contact: np.ndarray,
                       knead: bool) -> None:
        r = step.radius_mm if knead else 0.0
        pts = list(contact) + [s + [0.0, 0.0, step.approach_height_mm] for s in surface]
        if knead:
            pts += [c + [dx, dy, 0.0] for c in contact for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r))]
        self._bring_into_reach(pts, step.gantry_speed_mm_s)
        first_surface = surface[0] + [r, 0.0, 0.0]
        self._surface_z = surface[0][2]
        self._hover(first_surface + [0.0, 0.0, step.approach_height_mm])
        offset_z = self._knead_offset(step, 0)[2] if knead else 0.0
        self._press_down(first_surface, contact[0][2] + offset_z, step)
        self._set_status(phase="knead" if knead else "sweep")
        if knead:
            n_circles = max(1, int(math.ceil(path_length(surface) / step.circle_spacing_mm)))
            total = n_circles * step.segments_per_circle
            for k in range(1, total + 1):
                base = point_at_fraction(contact, k / total)
                self._surface_z = point_at_fraction(surface, k / total)[2]
                self._move_world(base + self._knead_offset(step, k),
                                 step.contact_speed_mm_s, contact=True)
        else:
            for i in range(1, len(contact)):
                self._surface_z = surface[i][2]
                self._move_world(contact[i], step.contact_speed_mm_s, contact=True)
        end = self._tool_world.copy()
        end[2] = self._surface_z + step.approach_height_mm
        self._lift_to(end, step.contact_speed_mm_s)

    def _path_simultaneous(self, step: MassageTask, surface: np.ndarray, contact: np.ndarray,
                           knead: bool) -> None:
        g = self._gantry_xy()
        lim = self.cfg.gantry_limits
        g_start = np.array(self.mount.gantry_for(contact[0], self.cfg.work_center_xy_mm, g, lim))
        g_end = np.array(self.mount.gantry_for(contact[-1], self.cfg.work_center_xy_mm, g, lim))
        travel = g_end - g_start
        length = float(np.linalg.norm(travel))
        if length < 5.0:
            raise TargetSkipped("gantry tidak bisa mengikuti jalur ini (perpindahan < 5 mm); "
                                "pakai mode arm_only")
        self._move_gantry(tuple(g_start), step.gantry_speed_mm_s)
        offset0 = self._knead_offset(step, 0) if knead else np.zeros(3)
        self._surface_z = surface[0][2]
        self._hover(surface[0] + offset0 * [1, 1, 0] + [0.0, 0.0, step.approach_height_mm])
        self._press_down(surface[0] + offset0 * [1, 1, 0], contact[0][2] + offset0[2], step)

        v = step.sweep_gantry_speed_mm_s
        direction = travel / length
        self._set_status(phase="knead+gantry" if knead else "sweep+gantry")
        self.log(f"[massage] gantry berjalan {length:.0f} mm @ {v:.1f} mm/s, lengan mengikuti")
        self.gantry.set_speed(v)
        self.gantry.move_to(float(g_end[0]), float(g_end[1]))
        deadline = _now() + length / max(v, 0.1) * 3.0 + 30.0
        last_cmd: Optional[np.ndarray] = None
        k = 0
        try:
            while True:
                self._check()
                gm = self._gantry_xy()
                arrived = np.linalg.norm(gm - g_end) <= self.cfg.gantry_tolerance_mm
                g_pred = gm if arrived else gm + direction * v * self.cfg.gantry_lead_s
                frac = float(np.clip(np.dot(g_pred - g_start, travel) / length ** 2, 0.0, 1.0))
                if arrived:
                    # within tolerance of the end: the measured position gives frac 0.99x,
                    # which would never satisfy frac >= 1 below (bug in massage_arm/executor.py)
                    frac = 1.0
                target = point_at_fraction(contact, frac)
                self._surface_z = point_at_fraction(surface, frac)[2]
                if knead:
                    k += 1
                    target = target + self._knead_offset(step, k)
                elif (last_cmd is not None and not arrived
                      and np.linalg.norm(target - last_cmd) < self.cfg.min_arm_step_mm):
                    time.sleep(0.03)
                    continue
                self._move_world(target, step.contact_speed_mm_s, contact=True, gantry_xy=g_pred)
                last_cmd = target
                if arrived and frac >= 1.0 and (not knead or k % step.segments_per_circle == 0):
                    break
                if _now() > deadline:
                    raise Aborted("jalur simultan melebihi batas waktu")
        finally:
            self.gantry.hold()
        end = self._tool_world.copy()
        end[2] = self._surface_z + step.approach_height_mm
        self._lift_to(end, step.contact_speed_mm_s)


def coordinator_config(cfg, dry_run: Optional[bool] = None) -> ExecutorConfig:
    """ExecutorConfig from config/hardware.yaml (core.config.Config)."""
    a, s, g = cfg["arm"], cfg["safety"], cfg["gantry"]
    return ExecutorConfig(
        dry_run=bool(s["dry_run"]) if dry_run is None else bool(dry_run),
        dry_run_clearance_mm=float(s.get("dry_run_clearance_mm", 50.0)),
        max_depth_mm=float(s["max_depth_mm"]),
        force_limit_n=float(s["force_limit_n"]),
        force_required=bool(s.get("force_required", False)),
        tool_orientation_deg=(None if a.get("use_current_tool_orientation", True)
                              else list(a["tool_orientation_deg"])),
        workspace=cfg.workspace(),
        work_center_xy_mm=tuple(a["work_center_xy_mm"]),
        gantry_limits=cfg.gantry_limits(),
        gantry_tolerance_mm=float(g.get("tolerance_mm", 1.5)),
        transit_clearance_mm=float(s.get("transit_clearance_mm", 80.0)),
        wrist_config=str(a.get("wrist_config", "F")))
