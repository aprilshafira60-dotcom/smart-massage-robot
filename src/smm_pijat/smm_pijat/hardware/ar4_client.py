"""Talk to the AR4 Teensy firmware over USB serial (or simulate it).

Diadaptasi dari massage_arm/ar4_client.py.

Important firmware behaviour this client accounts for:
  * The Teensy does not read serial while a move is running, so a move cannot
    be interrupted from the PC. Only the hardware E-stop, and (firmware
    6.7.2-massage) the load cell force stop, end a running move early.
  * Every move answers with one position line (see ar4_protocol.parse_position)
    or an alarm line ("ER", "EL...").
  * UP answers "Done" without a newline.
  * ML is silently ignored while a collision flag is pending; the flag is
    cleared by the next position report, so a timed-out ML is followed by RP.
"""

import math
import threading
import time
from typing import Callable, List, Optional, Sequence, Tuple

from . import ar4_protocol as proto
from .ar4_protocol import ArmStatus, ForceReading, MotionProfile, RobotParams


class Ar4Error(RuntimeError):
    pass


class Ar4Timeout(Ar4Error):
    pass


class Ar4Alarm(Ar4Error):
    """Firmware rejected a move (kinematic error or joint limit)."""


class Ar4Collision(Ar4Error):
    def __init__(self, status: ArmStatus):
        super().__init__(f"collision / encoder mismatch on joint(s) {status.collision_joints()}")
        self.status = status


ESTOP_HINT = ("E-stop lengan aktif: lepaskan tombol E-stop (pastikan tidak terjepit) dan cek kabel "
              "E-stop ke pin 39 Teensy, lalu klik Hubungkan lagi")


class Ar4EStop(Ar4Error):
    def __init__(self, status: Optional[ArmStatus] = None):
        super().__init__(ESTOP_HINT)
        self.status = status


def is_estop_reply(line: str) -> bool:
    """Bare "EB" (Robot-ARM-Firmware-program_v2 answers every command with it while the
    E-stop is active) or a status line flagged EB (firmware 6.7.x)."""
    text = (line or "").strip()
    if text == "EB":
        return True
    status = proto.parse_position(text)
    return status is not None and status.estop


class Ar4Cancelled(Ar4Error):
    """The PC stopped waiting for a reply (Abort/E-stop pressed while a job waited)."""


class Ar4ForceStop(Ar4Error):
    def __init__(self, status: ArmStatus, force: Optional[ForceReading] = None):
        txt = f" ({force.newton:.1f} N)" if force else ""
        super().__init__("firmware stopped the move: load cell force limit" + txt)
        self.status = status


def _check_status(status: ArmStatus) -> ArmStatus:
    if status.estop:
        raise Ar4EStop(status)
    if status.collision:
        raise Ar4Collision(status)
    return status


def _is_status_reply(line: str) -> bool:
    return proto.parse_position(line) is not None or proto.classify_alarm(line) is not None


_ACCEPT = {
    "HO": lambda line: True,
    "WT": lambda line: line.startswith("WTdone"),
    "FQ": lambda line: proto.parse_force(line) is not None,
    "FT": lambda line: line.startswith("FTdone"),
    "FK": lambda line: line.startswith("FKdone"),
    "FW": lambda line: line.startswith("FW"),
    "FL": lambda line: line.startswith("FLdone"),
}


class Ar4Client:
    """Common high-level API. Subclasses implement _transact()."""

    def __init__(self, log: Callable[[str], None] = print):
        self._log = log
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self.last_status: Optional[ArmStatus] = None
        # load cell (firmware 6.7.2-massage)
        self.force_enabled = False
        self.last_force: Optional[ForceReading] = None
        self.last_force_stamp = 0.0

    # -- transport (subclass) ------------------------------------------------
    def _transact(self, cmd: str, timeout: float, until_token: Optional[str] = None,
                  accept: Callable[[str], bool] = _is_status_reply) -> str:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def cancel(self) -> None:
        """Stop waiting for the current reply. The Teensy does not read serial during a
        move, so this frees the PC side only: the hardware E-stop stops the arm."""
        self._cancel.set()

    def clear_cancel(self) -> None:
        self._cancel.clear()

    # -- helpers -------------------------------------------------------------
    def _query_force_locked(self) -> Optional[ForceReading]:
        reply = self._transact(proto.cmd_force_query(), 2.0, accept=_ACCEPT["FQ"])
        reading = proto.parse_force(reply)
        if reading is not None:
            self.last_force = reading
            self.last_force_stamp = time.monotonic()
        return reading

    def _status_command(self, cmd: str, timeout: float) -> ArmStatus:
        with self._lock:
            reply = self._transact(cmd, timeout)
            force = None
            if self.force_enabled and cmd[:2] in ("RJ", "ML", "MJ", "RP", "LL"):
                try:
                    force = self._query_force_locked()
                except Ar4Error as e:
                    self._log(f"[ar4] force query failed: {e}")
        alarm = proto.classify_alarm(reply)
        if alarm:
            raise Ar4Alarm(alarm)
        status = proto.parse_position(reply)
        if status is None:
            raise Ar4Error(f"unexpected reply to {cmd[:2]}: {reply!r}")
        self.last_status = status
        if status.force_stop:
            raise Ar4ForceStop(status, force)
        return _check_status(status)

    def _simple(self, cmd: str, timeout: float = 3.0) -> str:
        with self._lock:
            return self._transact(cmd, timeout, accept=_ACCEPT[cmd[:2]])

    # -- API -----------------------------------------------------------------
    def hello(self, timeout: float = 3.0) -> str:
        with self._lock:
            reply = self._transact(proto.cmd_hello(), timeout, accept=_ACCEPT["HO"])
        if is_estop_reply(reply):
            raise Ar4EStop(proto.parse_position(reply))
        return reply

    def request_position(self, timeout: float = 3.0) -> ArmStatus:
        return self._status_command(proto.cmd_request_position(), timeout)

    def send_robot_params(self, params: RobotParams, timeout: float = 5.0) -> None:
        cmd = proto.cmd_update_params(params)
        with self._lock:
            reply = self._transact(cmd, timeout, until_token="Done")
        if "Done" not in reply:
            if any(is_estop_reply(line) for line in reply.splitlines()):
                raise Ar4EStop()
            raise Ar4Error(f"UP not acknowledged: {reply!r}")

    def calibrate(self, joints: Sequence[int], offsets_deg: Sequence[float],
                  timeout: float = 180.0) -> ArmStatus:
        return self._status_command(proto.cmd_calibrate(joints, offsets_deg), timeout)

    def move_joints(self, joints_deg: Sequence[float], profile: MotionProfile,
                    timeout: float = 60.0) -> ArmStatus:
        return self._status_command(proto.cmd_move_joints(joints_deg, profile), timeout)

    def move_linear(self, pose: Sequence[float], profile: MotionProfile,
                    timeout: float = 30.0) -> ArmStatus:
        try:
            return self._status_command(proto.cmd_move_linear(pose, profile), timeout)
        except Ar4Timeout:
            # ML is dropped by the firmware while a collision flag is pending.
            status = self.request_position()
            raise Ar4Error(f"ML not executed (firmware flag {status.flag!r}); "
                           "check for collision / encoder mismatch")

    def move_joint_to_pose(self, pose: Sequence[float], profile: MotionProfile,
                           timeout: float = 60.0) -> ArmStatus:
        return self._status_command(proto.cmd_move_joint_to_pose(pose, profile), timeout)

    # -- load cell -----------------------------------------------------------
    def read_force(self) -> Optional[ForceReading]:
        with self._lock:
            return self._query_force_locked()

    def try_read_force(self, wait_s: float = 0.0) -> Optional[ForceReading]:
        """Poll the force without delaying motion commands (skips if busy)."""
        acquired = (self._lock.acquire(timeout=wait_s) if wait_s > 0
                    else self._lock.acquire(blocking=False))
        if not acquired:
            return None
        try:
            return self._query_force_locked()
        finally:
            self._lock.release()

    def tare_force(self) -> int:
        reply = self._simple(proto.cmd_force_tare(), timeout=5.0)
        return int(float(reply[len("FTdone"):] or 0))

    def set_force_scale(self, counts_per_gram: float) -> None:
        self._simple(proto.cmd_force_scale(counts_per_gram))

    def calibrate_force(self, grams: float) -> float:
        reply = self._simple(proto.cmd_force_calibrate(grams), timeout=5.0)
        if not reply.startswith("FWdone"):
            raise Ar4Error(f"load cell calibration failed: {reply!r}")
        return float(reply[len("FWdone"):])

    def set_force_limit(self, newton: float) -> None:
        self._simple(proto.cmd_force_limit(newton))

    def force_age(self) -> Tuple[Optional[float], float]:
        """(newton or None, age in s) of the last valid reading."""
        f = self.last_force
        if f is None or not f.valid:
            return None, float("inf")
        return f.newton, time.monotonic() - self.last_force_stamp


class Ar4SerialClient(Ar4Client):
    def __init__(self, port: str, baud: int = 9600, log: Callable[[str], None] = print):
        super().__init__(log)
        import serial  # pyserial; imported here so the simulator works without it
        self._ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(0.3)
        self._ser.reset_input_buffer()

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass

    def _transact(self, cmd: str, timeout: float, until_token: Optional[str] = None,
                  accept: Callable[[str], bool] = _is_status_reply) -> str:
        stale = self._ser.read(self._ser.in_waiting or 0)
        if stale:
            self._log(f"[ar4] discarded stale serial data: {stale!r}")
        self._ser.write((cmd + "\n").encode("ascii"))
        self._ser.flush()
        deadline = time.monotonic() + timeout
        buf = b""
        while time.monotonic() < deadline:
            if self._cancel.is_set():
                raise Ar4Cancelled(f"menunggu balasan {cmd[:2]} dibatalkan")
            chunk = self._ser.read(256)
            if chunk:
                buf += chunk
            if until_token:
                if until_token.encode() in buf:
                    return buf.decode(errors="replace")
                if any(is_estop_reply(t) for t in buf.decode(errors="replace").split("\n")[:-1]):
                    raise Ar4EStop()
                continue
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").strip()
                if not text:
                    continue
                if accept(text):
                    return text
                self._log(f"[ar4] firmware says: {text}")
        raise Ar4Timeout(f"no reply to {cmd[:2]} within {timeout:.1f}s (partial: {buf!r})")


class Ar4Simulator(Ar4Client):
    """Stand-in for the Teensy used without hardware.

    With kinematics (core.kinematics.AR4Kinematics, or set by the UP command the
    node sends, exactly like the firmware) the simulator behaves like the arm:
      * ML: inverse kinematics from the current joints, checked every ~10 mm along
        the straight line; no solution inside the joint limits -> "ER" (no motion)
      * RJ: joints outside the limits -> "EL......" (no motion)
      * every reply reports the joints and the forward-kinematics pose
      * LL: requested joints end where firmware 6.7.x drives them after the limit
        switches: 0 deg, except J5 at 45 deg (driveMotorsJ(..., J5step45, ...))
    Without kinematics (unit tests) Cartesian moves just copy the target and
    targets farther than reach_mm from the base are rejected with "ER".

    Moves take distance/speed seconds (scaled by time_scale). force_model(pose) -> N
    simulates the load cell; with a force limit (FL) a move is cut short where the
    force first exceeds it while rising, like firmware 6.7.2-massage (flag "EF").
    """

    def __init__(self, start_pose: Sequence[float] = (300.0, 0.0, 400.0, 0.0, 90.0, 0.0),
                 time_scale: float = 1.0, reach_mm: float = 750.0,
                 force_model: Optional[Callable[[Sequence[float]], float]] = None,
                 log: Callable[[str], None] = print, kinematics=None,
                 start_joints: Optional[Sequence[float]] = None, use_up_params: bool = False,
                 firmware: str = "6.7.2-massage-sim"):
        super().__init__(log)
        self.firmware = firmware                # HO answer, e.g. "6.7.1" to imitate another build
        self.estop = False                      # physical E-stop pressed (firmware 6.7.2 behaviour)
        self.time_scale = time_scale
        self.reach_mm = reach_mm
        self.force_model = force_model
        self.force_limit = 0.0
        self.commands: List[str] = []
        self.kin = kinematics
        self.use_up_params = use_up_params      # build the kinematics from the UP command
        self.ik_step_mm = 10.0
        joints = list(start_joints) if start_joints is not None else [0.0] * 6
        self._status = ArmStatus(joints=joints, pose=list(start_pose))
        if self.kin is not None:
            self._set_joints(joints)

    # ------------------------------------------------------------ kinematics
    def _set_joints(self, joints: Sequence[float]) -> None:
        self._status.joints = [float(v) for v in joints]
        if self.kin is not None:
            self._status.pose = [float(v) for v in self.kin.fk_xyzuvw(joints)]

    def _ik_line(self, start: Sequence[float], target: Sequence[float], wrist: str):
        """Joint solutions along the straight line (firmware moves ML linearly)."""
        from ..core.kinematics import IKError  # local: keeps the module importable alone
        dist = math.dist(start[:3], target[:3])
        n = max(1, int(math.ceil(dist / self.ik_step_mm)))
        q = list(self._status.joints)
        path = []
        try:
            for i in range(1, n + 1):
                pose = [a + (b - a) * i / n for a, b in zip(start, target)]
                q = list(self.kin.ik(pose, q, wrist))
                path.append((pose, q))
        except IKError:
            return None
        return path

    def _sleep(self, seconds: float) -> None:
        if self.time_scale > 0:
            time.sleep(seconds * self.time_scale)

    def _force_now(self) -> float:
        return float(self.force_model(self._status.pose)) if self.force_model else 0.0

    def _reply(self, flag: str = "") -> str:
        self._status.flag = flag
        line = proto.format_position(self._status)
        self._status.flag = ""
        return line

    def _transact(self, cmd: str, timeout: float, until_token: Optional[str] = None,
                  accept: Callable[[str], bool] = _is_status_reply) -> str:
        self.commands.append(cmd)
        code = cmd[:2]
        if self.estop and code not in ("HO", "UP", "FQ", "FT", "FK", "FW", "FL", "DB"):
            return self._reply("EB")            # RP reports it, every motion is refused
        if code == "HO":
            return '{"DriverModel":"SIM","FirmwareVersion":"%s","RobotModel":"AR4"}' % self.firmware
        if code == "UP":
            if self.use_up_params:
                from ..core.kinematics import AR4Kinematics
                self.kin = AR4Kinematics.from_params(proto.parse_update_params(cmd))
                self._set_joints(self._status.joints)
            return "Done"
        if code == "RP":
            return self._reply()
        if code == "LL":
            req = [int(v) for v in _between_keys(cmd[2:], "ABCDEFGHI", "J")]
            self._sleep(2.0)
            rest = [0.0, 0.0, 0.0, 0.0, 45.0, 0.0]
            joints = [rest[i] if i < 6 and req[i] else q for i, q in enumerate(self._status.joints)]
            self._set_joints(joints)
            return self._reply()
        if code == "RJ":
            joints = [float(v) for v in _between_keys(cmd[2:], "ABCDEF", "J7")]
            if self.kin is not None and not self.kin.within_limits(joints):
                return proto.format_limit_alarm(self.kin.limit_violations(joints))
            self._sleep(1.0)
            self._set_joints(joints)
            return self._reply()
        if code == "MJ":
            target = _parse_ml_pose(cmd)
            if self.kin is not None:
                from ..core.kinematics import IKError
                wrist = cmd[cmd.index("W", cmd.index("Rm")) + 1]
                try:
                    q = self.kin.ik(target, self._status.joints, wrist)
                except IKError:
                    return "ER"
                dq = max(abs(a - b) for a, b in zip(q, self._status.joints))
                self._sleep(0.5 + dq / 30.0)          # ~30 deg/s
                self._set_joints(q)
            else:
                if math.dist(target[:3], (0.0, 0.0, 0.0)) > self.reach_mm:
                    return "ER"
                self._sleep(1.0)
                self._status.pose = target
            return self._reply()
        if code == "ML":
            target = _parse_ml_pose(cmd)
            speed = float(cmd[cmd.index("S") + 2:cmd.index("Ac")])
            start = list(self._status.pose)
            if self.kin is not None:
                wrist = cmd[cmd.index("W", cmd.index("Rm")) + 1] if "W" in cmd else "F"
                path = self._ik_line(start, target, wrist)
                if path is None:
                    return "ER"
            elif math.dist(target[:3], (0.0, 0.0, 0.0)) > self.reach_mm:
                return "ER"
            else:
                path = None
            dist = math.dist(target[:3], start[:3])
            f_start = self._force_now()
            n = max(1, int(math.ceil(dist)))           # 1 mm resolution for the load cell
            for i in range(1, n + 1):
                self._status.pose = [a + (b - a) * i / n for a, b in zip(start, target)]
                f = self._force_now()
                if self.force_limit > 0 and f > self.force_limit and f > f_start + 0.5:
                    if path is not None:
                        k = min(len(path) - 1, int(len(path) * i / n))
                        self._status.joints = list(path[k][1])
                    self._sleep(dist * i / n / max(speed, 1e-3))
                    return self._reply("EF")
            self._sleep(dist / max(speed, 1e-3))
            if path is not None:
                self._set_joints(path[-1][1])
            else:
                self._status.pose = target
            return self._reply()
        if code == "WT":
            self._sleep(float(cmd[cmd.index("S") + 1:]))
            return "WTdone"
        if code == "FQ":
            f = self._force_now()
            return proto.format_force(ForceReading(newton=f, grams=f / 0.00980665,
                                                   raw=int(f * 1000), valid=True))
        if code == "FT":
            return "FTdone0"
        if code == "FK":
            return "FKdone"
        if code == "FW":
            return "FWdone420.0000"
        if code == "FL":
            self.force_limit = float(cmd[2:])
            return "FLdone"
        raise Ar4Error(f"simulator does not support {code}")


def _between_keys(body: str, keys: str, end_key: str) -> List[str]:
    idx = [body.index(k) for k in keys] + [body.index(end_key)]
    return [body[idx[i] + 1:idx[i + 1]] for i in range(len(keys))]


def _parse_ml_pose(cmd: str) -> List[float]:
    body = cmd[2:]
    marks = ["X", "Y", "Z", "Rz", "Ry", "Rx", "J7"]
    pos = [body.index(m) for m in marks]
    out = []
    for i in range(6):
        out.append(float(body[pos[i] + len(marks[i]):pos[i + 1]]))
    return out
