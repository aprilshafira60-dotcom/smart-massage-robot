"""Gantry XY interface used by the motion coordinator and the scanner.

The real gantry is the ESP32 "Program Gantry XY Fix" firmware (micro-ROS):
  pub current_position  geometry_msgs/Point  x, y (mm); z = status bits (GantryStatus.decode),
                        original firmware (firmware/gantry_esp32): z = 1 when the E-stop is
                        pressed, homing state not reported -> HomingTracker watches it
  sub target_position   geometry_msgs/Point  absolute target (mm), clamped by the firmware
  sub speed / acceleration  std_msgs/Float32
  sub calibrate         std_msgs/Bool        homing on limit switches
The ROS implementation lives in nodes/ros_gantry.py; SimGantry below is a
time-based stand-in (adapted from massage_arm/sim_gantry.py) for tests.
"""

import math
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

from ..core.frames import GantryLimits


@dataclass
class GantryStatus:
    """Status bits the gantry firmware packs into /current_position.z.

    Firmware without these bits (z = 0 or 1, E-stop only) gives valid = False:
    the homing state is then unknown and not enforced."""
    valid: bool = False
    estop: bool = False
    homed: bool = False
    homing: bool = False
    homing_failed: bool = False
    x1_switch: bool = False
    x2_switch: bool = False
    y_switch: bool = False
    inferred: bool = False      # homing state watched by the PC (HomingTracker), not from bits
    note: str = ""              # why, for the GUI (HomingTracker)

    ESTOP, HOMED, HOMING, FAILED, X1, X2, Y, VALID = 1, 2, 4, 8, 16, 32, 64, 128

    @classmethod
    def decode(cls, z: float) -> "GantryStatus":
        bits = int(round(z)) if z == z else 0       # NaN -> 0
        if not bits & cls.VALID:
            return cls(valid=False, estop=z > 0.5)
        return cls(True, bool(bits & cls.ESTOP), bool(bits & cls.HOMED), bool(bits & cls.HOMING),
                   bool(bits & cls.FAILED), bool(bits & cls.X1), bool(bits & cls.X2), bool(bits & cls.Y))

    def encode(self) -> float:
        bits = self.VALID if self.valid else 0
        for flag, on in ((self.ESTOP, self.estop), (self.HOMED, self.homed), (self.HOMING, self.homing),
                         (self.FAILED, self.homing_failed), (self.X1, self.x1_switch),
                         (self.X2, self.x2_switch), (self.Y, self.y_switch)):
            bits |= flag if on else 0
        return float(bits)

    def not_ready(self) -> str:
        """Why the gantry must not be used for scan/massage yet ('' = ready or unknown)."""
        if not self.valid:
            return ""
        if self.homing:
            return "homing gantry sedang berjalan"
        if self.homing_failed:
            return ("homing gantry GAGAL (limit switch tidak ditemukan): cek arah gerak dan limit switch, "
                    "lalu Homing lagi")
        if not self.homed:
            return "gantry belum homing: klik Homing gantry dulu (posisi belum mengacu limit switch)"
        return ""


class HomingTracker:
    """Homing state for the original firmware, which reports only the E-stop in z.

    That firmware homes on /calibrate: X then Y fast towards the switches, backs off
    calibration_backoff_mm, approaches again slowly, then sets the position to
    (min + calibration offset) = home. It never rests mid-homing, so: after /calibrate
    the carriage moves, and homing is over when it rests. At home = done; resting
    anywhere else = a switch was not reached (or the E-stop stopped it). The PC cannot
    see the switches themselves."""

    SETTLE_S = 1.5        # at rest this long after moving = homing over
    START_S = 5.0         # no motion at all this long after /calibrate = homing did not run
    GAP_S = 2.0           # /current_position gap (ESP32 restart / agent reconnect)
    REST_MM = 0.05        # less than this from the rest anchor = not moving

    def __init__(self, home=(0.0, 0.0), tol_mm: float = 0.5):
        self.home = (float(home[0]), float(home[1]))
        self.tol = float(tol_mm)
        self.state = "unknown"           # unknown | homing | homed | failed | lost
        self.note = "belum ada homing sejak GUI dibuka"
        self._last: Optional[Tuple[float, float, float]] = None    # t, x, y
        self._anchor: Optional[Tuple[float, float]] = None
        self._rest_since = 0.0
        self._moved = False

    def start(self, t: float) -> None:
        """/calibrate true was published."""
        self.state, self.note = "homing", "homing berjalan (X lalu Y menuju limit switch)"
        self._moved = False
        self._anchor = self._last[1:] if self._last else None
        self._rest_since = t

    def _at_home(self, x: float, y: float) -> bool:
        return abs(x - self.home[0]) <= self.tol and abs(y - self.home[1]) <= self.tol

    def update(self, t: float, x: float, y: float, estop: bool = False) -> None:
        last = self._last
        self._last = (t, x, y)
        if last is not None and t - last[0] > self.GAP_S and self.state != "unknown":
            # a restarted ESP32 counts from 0 again: the position jumps
            if abs(x - last[1]) > self.tol or abs(y - last[2]) > self.tol:
                self.state = "lost"
                self.note = (f"ESP32 terputus {t - last[0]:.0f} s lalu posisi melompat ke ({x:.0f}, {y:.0f}): "
                             "kemungkinan restart, posisi tidak lagi mengacu limit switch. Homing lagi.")
                return
        if self.state != "homing":
            return
        if self._anchor is None or math.hypot(x - self._anchor[0], y - self._anchor[1]) > self.REST_MM:
            if self._anchor is not None:
                self._moved = True
            self._anchor, self._rest_since = (x, y), t
            return
        rest = t - self._rest_since
        if self._moved and rest >= self.SETTLE_S:
            if self._at_home(x, y):
                self.state, self.note = "homed", f"homing selesai di ({x:.1f}, {y:.1f}) mm"
            else:
                self.state = "failed"
                self.note = (f"gantry berhenti di ({x:.1f}, {y:.1f}) mm, bukan di home "
                             f"({self.home[0]:g}, {self.home[1]:g})"
                             + (": E-stop ditekan" if estop else
                                ": limit switch tidak ditemukan atau homing berhenti di tengah"))
        elif not self._moved and t - self._rest_since >= self.START_S:
            self.state = "failed"
            self.note = ("gantry tidak bergerak setelah perintah homing"
                         + (": E-stop aktif" if estop else ": cek micro-ROS agent / topik /calibrate"))

    def status(self, estop: bool = False) -> GantryStatus:
        if self.state == "unknown":
            return GantryStatus(valid=False, estop=estop, note=self.note)
        return GantryStatus(valid=True, estop=estop, homed=self.state == "homed",
                            homing=self.state == "homing", homing_failed=self.state == "failed",
                            inferred=True, note=self.note)


class GantryInterface:
    """What the coordinator and scanner need from the gantry (ROS or simulated)."""

    def position(self) -> Optional[Tuple[float, float]]:
        raise NotImplementedError

    def estop_active(self) -> bool:
        return False

    def status(self) -> GantryStatus:
        return GantryStatus(estop=self.estop_active())

    def set_speed(self, mm_s: float) -> None:
        raise NotImplementedError

    def move_to(self, x: float, y: float) -> None:
        raise NotImplementedError

    def home(self) -> None:
        raise NotImplementedError

    def hold(self) -> None:
        """Stop where it is."""
        pos = self.position()
        if pos is not None:
            self.move_to(*pos)


class SimGantry(GantryInterface):
    """Each axis moves independently towards its clamped target at the commanded
    speed, like the firmware (acceleration is ignored).

    time_scale < 1 makes simulated time run faster than wall time (tests)."""

    def __init__(self, start: Tuple[float, float] = (0.0, 0.0),
                 limits: Optional[GantryLimits] = None, speed_mm_s: float = 30.0,
                 time_scale: float = 1.0):
        self.limits = limits or GantryLimits()
        self.speed = speed_mm_s
        self.max_speed_y = float("inf")   # firmware max_speed_y_mm_s: Y never runs faster
        self.time_scale = time_scale
        self.estop = False
        self.homed = True               # tests start from a referenced position
        self._lock = threading.Lock()
        self._from = tuple(map(float, start))
        self._to = self._from
        self._t0 = time.monotonic()
        self.moves: List[Tuple[float, float]] = []

    def _now(self) -> float:
        return (time.monotonic() - self._t0) / self.time_scale if self.time_scale > 0 else 1e9

    def _pos_at(self, t: float) -> Tuple[float, float]:
        out = []
        for a, b, v in zip(self._from, self._to, (self.speed, min(self.speed, self.max_speed_y))):
            d = b - a
            step = v * t
            out.append(b if abs(d) <= step else a + (step if d > 0 else -step))
        return out[0], out[1]

    def _restart(self, cur: Tuple[float, float]) -> None:
        self._from = cur
        self._t0 = time.monotonic()

    def position(self) -> Optional[Tuple[float, float]]:
        with self._lock:
            return self._pos_at(self._now())

    def estop_active(self) -> bool:
        return self.estop

    def set_speed(self, mm_s: float) -> None:
        with self._lock:
            self._restart(self._pos_at(self._now()))
            self.speed = min(max(float(mm_s), 0.1), 500.0)

    def move_to(self, x: float, y: float) -> None:
        with self._lock:
            if self.estop:
                return  # firmware ignores targets while the E-stop is open
            self._restart(self._pos_at(self._now()))
            self._to = self.limits.clamp(float(x), float(y))
            self.moves.append(self._to)

    def home(self) -> None:
        self.move_to(self.limits.x_min, self.limits.y_min)
        self.homed = True

    def status(self) -> GantryStatus:
        return GantryStatus(valid=True, estop=self.estop, homed=self.homed)

    def hold(self) -> None:
        with self._lock:
            cur = self._pos_at(self._now())
            self._restart(cur)
            self._to = cur


# ---------------------------------------------------------------- calibration (ESP32 parameters)
FIRMWARE_NODE = "gantry_controller"
SCALE_PARAMS = {"x": "full_steps_per_mm_x", "y": "full_steps_per_mm_y"}
LIMIT_PARAMS = ("min_x_mm", "max_x_mm", "min_y_mm", "max_y_mm")


def corrected_steps_per_mm(current: float, commanded_mm: float, measured_mm: float) -> float:
    """New full_steps_per_mm after a test move: the firmware made commanded_mm * current
    steps and the carriage really moved measured_mm, so steps per real mm = that / measured."""
    if commanded_mm <= 0 or measured_mm <= 0 or current <= 0:
        raise ValueError("jarak perintah, jarak terukur, dan nilai lama harus > 0")
    ratio = commanded_mm / measured_mm
    if not 0.1 <= ratio <= 10.0:
        raise ValueError(f"jarak terukur {measured_mm:.0f} mm terlalu jauh dari {commanded_mm:.0f} mm "
                         "(rasio > 10x): ukur ulang, atau sumbu tidak bergerak sama sekali")
    return current * ratio


def limits_mismatch(firmware: dict, limits: GantryLimits, tol_mm: float = 0.5) -> List[str]:
    """Differences between the ESP32 travel limits and config/hardware.yaml."""
    want = dict(zip(LIMIT_PARAMS, (limits.x_min, limits.x_max, limits.y_min, limits.y_max)))
    out = []
    for name, value in want.items():
        if name in firmware and abs(float(firmware[name]) - value) > tol_mm:
            out.append(f"{name}: ESP32 {float(firmware[name]):g} mm, hardware.yaml {value:g} mm")
    return out
