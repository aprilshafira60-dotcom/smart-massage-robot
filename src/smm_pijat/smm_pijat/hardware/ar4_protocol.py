"""Build and parse serial commands for the AR4 firmware (v6.7.x, Teensy 4.1).

Diadaptasi dari massage_arm/ar4_protocol.py (sudah teruji dengan firmware 6.7.2-massage).

Command layouts mirror the parsers in Robot-ARM-Firmware-main/src/main_67.1.cpp:
every command is a two-letter code followed by single-letter (or short) field
keys, terminated by a newline. The firmware finds fields with String.indexOf(),
so numbers must never use exponent notation ("1e-5" contains the key "e").
"""

import re
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

JOINT_KEYS = "ABCDEF"


def num(value: float, decimals: int = 3) -> str:
    """Fixed-point formatting that can never produce an exponent or 'nan'."""
    v = float(value)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError(f"non-finite value cannot be sent to AR4: {value!r}")
    text = f"{v:.{decimals}f}"
    return "0" + text[2:] if text.startswith("-0") and float(text) == 0 else text


@dataclass
class MotionProfile:
    """Speed/accel fields shared by RJ, ML and MC.

    speed_type: "m" = mm/s (linear moves), "p" = percent, "s" = seconds.
    accel/decel/ramp are percentages as used by the AR4 HMI.
    """

    speed: float = 20.0
    speed_type: str = "m"
    accel: float = 10.0
    decel: float = 10.0
    ramp: float = 50.0
    wrist_config: str = "F"
    loop_mode: str = "000000"

    def fields(self) -> str:
        if self.speed_type not in ("m", "p", "s"):
            raise ValueError(f"invalid speed_type {self.speed_type!r}")
        if self.speed <= 0:
            raise ValueError("speed must be positive")
        return (f"S{self.speed_type}{num(self.speed, 2)}"
                f"Ac{num(self.accel, 1)}Dc{num(self.decel, 1)}Rm{num(self.ramp, 1)}")


def cmd_hello() -> str:
    return "HO"


def cmd_request_position() -> str:
    return "RP"


def cmd_wait(seconds: float) -> str:
    return f"WTS{num(seconds, 2)}"


def cmd_move_joints(joints_deg: Sequence[float], profile: MotionProfile,
                    ext_axes: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
    """RJ: absolute joint move (degrees)."""
    if len(joints_deg) != 6:
        raise ValueError("expected 6 joint angles")
    joints = "".join(f"{k}{num(v)}" for k, v in zip(JOINT_KEYS, joints_deg))
    ext = f"J7{num(ext_axes[0])}J8{num(ext_axes[1])}J9{num(ext_axes[2])}"
    return (f"RJ{joints}{ext}{profile.fields()}"
            f"W{profile.wrist_config}Lm{profile.loop_mode}")


def cmd_move_linear(pose: Sequence[float], profile: MotionProfile,
                    ext_axes: Sequence[float] = (0.0, 0.0, 0.0),
                    rounding_mm: float = 0.0) -> str:
    """ML: straight-line Cartesian move. pose = (x, y, z, rz, ry, rx) in mm/deg,
    expressed in the arm base frame used by the firmware kinematics."""
    if len(pose) != 6:
        raise ValueError("expected pose (x, y, z, rz, ry, rx)")
    x, y, z, rz, ry, rx = pose
    ext = f"J7{num(ext_axes[0])}J8{num(ext_axes[1])}J9{num(ext_axes[2])}"
    return (f"MLX{num(x)}Y{num(y)}Z{num(z)}Rz{num(rz)}Ry{num(ry)}Rx{num(rx)}"
            f"{ext}{profile.fields()}Rnd{num(rounding_mm, 1)}"
            f"W{profile.wrist_config}Lm{profile.loop_mode}Q0")


def cmd_move_joint_to_pose(pose: Sequence[float], profile: MotionProfile,
                           ext_axes: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
    """MJ: joint-interpolated move to a Cartesian pose (firmware moveJ; IK only at the
    end point). Use it when the orientation changes: ML interpolates the pose numbers
    linearly and can pass through unreachable orientations. Same layout as the HMI."""
    if len(pose) != 6:
        raise ValueError("expected pose (x, y, z, rz, ry, rx)")
    x, y, z, rz, ry, rx = pose
    ext = f"J7{num(ext_axes[0])}J8{num(ext_axes[1])}J9{num(ext_axes[2])}"
    return (f"MJX{num(x)}Y{num(y)}Z{num(z)}Rz{num(rz)}Ry{num(ry)}Rx{num(rx)}"
            f"{ext}{profile.fields()}W{profile.wrist_config}Lm{profile.loop_mode}")


def cmd_calibrate(joints: Sequence[int], offsets_deg: Sequence[float]) -> str:
    """LL: drive the requested joints (1-based numbers) to their limit switches.

    offsets_deg holds the six per-joint calibration offsets (HMI "cal offset")."""
    request = ["1" if j in joints else "0" for j in range(1, 10)]
    if len(offsets_deg) != 6:
        raise ValueError("expected 6 calibration offsets")
    offsets = list(offsets_deg) + [0.0, 0.0, 0.0]
    req = "".join(f"{k}{r}" for k, r in zip("ABCDEFGHI", request))
    off = "".join(f"{k}{num(v)}" for k, v in zip("JKLMNOPQR", offsets))
    return f"LL{req}{off}"


@dataclass
class RobotParams:
    """Everything the HMI pushes with the UP command on connect."""

    tool_frame: Sequence[float]          # x, y, z (mm), rz, ry, rx (deg)
    motor_dir: Sequence[int]             # 9 values
    cal_dir: Sequence[int]               # 9 values
    limits_pos: Sequence[float]          # J1..J6 (deg)
    limits_neg: Sequence[float]          # J1..J6 (deg)
    steps_per_deg: Sequence[float]       # J1..J6
    enc_mult: Sequence[float]            # J1..J6
    dh: Sequence[Sequence[float]]        # 6 rows of (theta_offset, alpha, d, a)

    def validate(self) -> None:
        checks = [("tool_frame", 6), ("motor_dir", 9), ("cal_dir", 9),
                  ("limits_pos", 6), ("limits_neg", 6), ("steps_per_deg", 6),
                  ("enc_mult", 6), ("dh", 6)]
        for name, n in checks:
            if len(getattr(self, name)) != n:
                raise ValueError(f"robot params: {name} needs {n} values")
        if any(len(row) != 4 for row in self.dh):
            raise ValueError("robot params: each dh row needs 4 values")
        if any(v <= 0 for v in self.steps_per_deg):
            raise ValueError("robot params: steps_per_deg must be positive")


# Field keys of the UP command, in the exact order the firmware slices them.
_UP_TOOL = "ABCDEF"
_UP_MOTDIR = "GHIJKLMNO"
_UP_CALDIR = "PQRSTUVWX"
_UP_LIMITS = "YZabcdefghij"      # J1 pos, J1 neg, J2 pos, ... J6 neg
_UP_STEPDEG = "klmnop"
_UP_ENCMULT = "qrstuv"
_UP_DH_THETA = "wxyz!@"
_UP_DH_ALPHA = "#$%^&*"
_UP_DH_D = "()+=,_"
_UP_DH_A = "<>?{}~"


def cmd_update_params(p: RobotParams) -> str:
    """UP: push tool frame, directions, limits, steps/deg, encoder multipliers
    and DH table. The firmware answers with "Done" and *no* newline."""
    p.validate()
    parts = ["UP"]
    parts += [f"{k}{num(v)}" for k, v in zip(_UP_TOOL, p.tool_frame)]
    parts += [f"{k}{int(v)}" for k, v in zip(_UP_MOTDIR, p.motor_dir)]
    parts += [f"{k}{int(v)}" for k, v in zip(_UP_CALDIR, p.cal_dir)]
    limits = []
    for pos, neg in zip(p.limits_pos, p.limits_neg):
        limits += [pos, neg]
    parts += [f"{k}{num(v)}" for k, v in zip(_UP_LIMITS, limits)]
    parts += [f"{k}{num(v)}" for k, v in zip(_UP_STEPDEG, p.steps_per_deg)]
    parts += [f"{k}{num(v)}" for k, v in zip(_UP_ENCMULT, p.enc_mult)]
    for keys, col in ((_UP_DH_THETA, 0), (_UP_DH_ALPHA, 1), (_UP_DH_D, 2), (_UP_DH_A, 3)):
        parts += [f"{k}{num(row[col])}" for k, row in zip(keys, p.dh)]
    return "".join(parts)


# --------------------------------------------------------------------------
# Replies
# --------------------------------------------------------------------------

_POS_RE = re.compile(
    r"^A(?P<j1>[^B]*)B(?P<j2>[^C]*)C(?P<j3>[^D]*)D(?P<j4>[^E]*)E(?P<j5>[^F]*)"
    r"F(?P<j6>[^G]*)G(?P<x>[^H]*)H(?P<y>[^I]*)I(?P<z>[^J]*)J(?P<rz>[^K]*)"
    r"K(?P<ry>[^L]*)L(?P<rx>[^M]*)M(?P<sv>.*?)N(?P<dbg>.*?)O(?P<flag>.*?)"
    r"P(?P<j7>[^Q]*)Q(?P<j8>[^R]*)R(?P<j9>.*)$")


@dataclass
class ArmStatus:
    joints: List[float]                  # J1..J6 (deg)
    pose: List[float]                    # x, y, z (mm), rz, ry, rx (deg)
    ext_axes: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    speed_violation: bool = False
    flag: str = ""
    debug: str = ""

    @property
    def collision(self) -> bool:
        return self.flag.startswith("EC")

    @property
    def estop(self) -> bool:
        return self.flag.startswith("EB")

    @property
    def force_stop(self) -> bool:
        """Firmware 6.7.2-massage stopped the move because the load cell limit was hit."""
        return self.flag.startswith("EF")

    def collision_joints(self) -> List[int]:
        if not self.collision:
            return []
        return [i + 1 for i, c in enumerate(self.flag[2:8]) if c == "1"]


def _float(text: str) -> float:
    try:
        return float(text)
    except ValueError:
        return float("nan")


def parse_position(line: str) -> Optional[ArmStatus]:
    """Parse a sendRobotPos() line; returns None if the line is something else."""
    m = _POS_RE.match(line.strip())
    if not m:
        return None
    g = m.groupdict()
    return ArmStatus(
        joints=[_float(g[k]) for k in ("j1", "j2", "j3", "j4", "j5", "j6")],
        pose=[_float(g[k]) for k in ("x", "y", "z", "rz", "ry", "rx")],
        ext_axes=[_float(g[k]) for k in ("j7", "j8", "j9")],
        speed_violation=g["sv"].strip() == "1",
        flag=g["flag"].strip(),
        debug=g["dbg"].strip(),
    )


def format_position(status: ArmStatus) -> str:
    """Inverse of parse_position (used by the simulator)."""
    j, p, e = status.joints, status.pose, status.ext_axes
    return ("A{:.3f}B{:.3f}C{:.3f}D{:.3f}E{:.3f}F{:.3f}".format(*j)
            + "G{:.3f}H{:.3f}I{:.3f}J{:.3f}K{:.3f}L{:.3f}".format(*p)
            + f"M{'1' if status.speed_violation else '0'}N{status.debug}O{status.flag}"
            + "P{:.2f}Q{:.2f}R{:.2f}".format(*e))


def classify_alarm(line: str) -> Optional[str]:
    """Return a human readable alarm for firmware error lines, else None."""
    s = line.strip()
    if s == "ER":
        return "kinematic error: target pose unreachable (IK failed)"
    if s.startswith("EL") and len(s) >= 11 and set(s[2:11]) <= {"0", "1"}:
        bad = [str(i + 1) for i, c in enumerate(s[2:11]) if c == "1"]
        return "axis limit exceeded on joint(s) " + ", ".join(bad)
    return None


# --------------------------------------------------------------------------
# Load cell (firmware 6.7.2-massage: HX711 on the Teensy)
# --------------------------------------------------------------------------

def cmd_force_query() -> str:
    return "FQ"


def cmd_force_tare() -> str:
    return "FT"


def cmd_force_scale(counts_per_gram: float) -> str:
    return f"FK{num(counts_per_gram, 4)}"


def cmd_force_calibrate(grams: float) -> str:
    return f"FW{num(grams, 1)}"


def cmd_force_limit(newton: float) -> str:
    return f"FL{num(newton, 2)}"


@dataclass
class ForceReading:
    newton: float
    grams: float
    raw: int
    valid: bool


_FORCE_RE = re.compile(r"^FN(?P<n>[-0-9.naif]+)G(?P<g>[-0-9.naif]+)R(?P<r>-?\d+)V(?P<v>[01])$")


def parse_force(line: str) -> Optional[ForceReading]:
    m = _FORCE_RE.match(line.strip())
    if not m:
        return None
    return ForceReading(newton=_float(m["n"]), grams=_float(m["g"]),
                        raw=int(m["r"]), valid=m["v"] == "1")


def format_force(reading: ForceReading) -> str:
    return (f"FN{reading.newton:.3f}G{reading.grams:.1f}R{reading.raw}"
            f"V{1 if reading.valid else 0}")


def parse_update_params(cmd: str) -> RobotParams:
    """Decode an UP command the way the firmware does (indexOf of every key).

    Used by the simulator so it is configured exactly by what the node sends."""
    if not cmd.startswith("UP"):
        raise ValueError("not an UP command")
    body = cmd[2:].strip()
    keys = (_UP_TOOL + _UP_MOTDIR + _UP_CALDIR + _UP_LIMITS + _UP_STEPDEG + _UP_ENCMULT
            + _UP_DH_THETA + _UP_DH_ALPHA + _UP_DH_D + _UP_DH_A)
    pos = [body.index(k) for k in keys] + [len(body)]
    vals = {k: float(body[pos[i] + 1:pos[i + 1]]) for i, k in enumerate(keys)}
    lim = [vals[k] for k in _UP_LIMITS]
    dh = [[vals[t], vals[a], vals[d], vals[aa]]
          for t, a, d, aa in zip(_UP_DH_THETA, _UP_DH_ALPHA, _UP_DH_D, _UP_DH_A)]
    return RobotParams(tool_frame=[vals[k] for k in _UP_TOOL],
                       motor_dir=[int(vals[k]) for k in _UP_MOTDIR],
                       cal_dir=[int(vals[k]) for k in _UP_CALDIR],
                       limits_pos=lim[0::2], limits_neg=lim[1::2],
                       steps_per_deg=[vals[k] for k in _UP_STEPDEG],
                       enc_mult=[vals[k] for k in _UP_ENCMULT], dh=dh)


def format_limit_alarm(joints: Sequence[int]) -> str:
    """"EL" + 9 flags, as the firmware reports a joint limit violation."""
    return "EL" + "".join("1" if j in joints else "0" for j in range(1, 10))
