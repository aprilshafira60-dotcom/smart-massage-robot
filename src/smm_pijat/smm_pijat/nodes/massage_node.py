"""ROS 2 node: execute a massage plan with the AR4 arm and the XY gantry together.

Adapted from massage_arm/massage_controller_node.py; plans are plan_*.json files
made from a scan session + templates (GUI or `ros2 run smm_pijat plan_cli`).

Topics
  sub  /current_position       geometry_msgs/Point  gantry x, y (mm); z = 1 while E-stop
  pub  /target_position /speed                       gantry commands during a session
  sub  /safety/estop           std_msgs/Bool        true = stop the session now
  sub  /smm/massage/plan_file  std_msgs/String      plan to load (also parameter plan_file)
  pub  /arm/force              std_msgs/Float32     load cell (HX711 on the Teensy), N
  pub  /smm/massage/status     std_msgs/String      JSON status (1 Hz + on every change)
  pub  /smm/massage/markers    visualization_msgs/MarkerArray   loaded plan (base_link)
  pub  /arm/tool_position      geometry_msgs/PointStamped       tool in arm_base_link
  pub  /smm/arm/joint_states    sensor_msgs/JointState           J1..J6 (reported by the arm)
  pub  /smm/arm/model           visualization_msgs/MarkerArray   stick model (forward kinematics)
  tf   base_link -> arm_base_link (moves with the gantry)
Services (std_srvs/Trigger)
  /smm/massage/load /start /pause /resume /abort
  /smm/arm/connect /calibrate /tare /park
    /smm/arm/calibrate uses parameter calibrate_joint: 1..6 = only that joint (to verify
    its direction), 0 = all stages of ar4_robot_params.yaml, refused until
    calibration.verified is true.
Parameters
  dry_run (default from safety.dry_run), simulate_arm, plan_file, sim_time_scale
"""

import json
import os
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from ..core.kinematics import AR4Kinematics
from ..core.motion.coordinator import Aborted, MassageCoordinator, coordinator_config
from ..core.motion.tasks import MassagePlan
from ..core.motion.techniques import PlanError
from ..hardware.ar4_client import Ar4Client, Ar4EStop, Ar4Error, Ar4SerialClient, Ar4Simulator
from ..hardware.ar4_protocol import MotionProfile
from ..hardware.firmware import REQUIRED_FIRMWARE, UPLOAD_HINT, contact_allowed, firmware_version, is_massage_firmware
from ..hardware.robot_params import (calibration_verified, limit_search_dir,
                                     load_load_cell_config, load_robot_params)
from .ros_common import LATCHED, EventLog, RosGantry, declare_config, quat_from_rpy

TECH_COLORS = {"pressing": (1.0, 0.35, 0.1), "kneading": (1.0, 0.8, 0.1),
               "sweeping": (0.1, 0.75, 1.0), "kneading_path": (0.6, 0.4, 1.0)}


class MassageNode(Node):
    def __init__(self):
        super().__init__("smm_massage")
        self.ev = EventLog(self, "pijat")
        self.cfg = declare_config(self)
        os.makedirs(os.path.join(self.cfg.data_dir, "log"), exist_ok=True)
        a, s = self.cfg["arm"], self.cfg["safety"]
        P = self.declare_parameter
        P("dry_run", bool(s["dry_run"]))
        P("simulate_arm", bool(a.get("simulate", False)))
        P("plan_file", "")
        P("sim_time_scale", 1.0)
        P("sim_firmware", "6.7.2-massage-sim")  # HO answer of the simulator (e.g. 6.7.1 to test the guard)
        P("calibrate_joint", 0)          # 0 = all stages (needs calibration.verified), 1..6 = one joint
        self.add_on_set_parameters_callback(self._on_params)

        self.gantry = RosGantry(self, self.cfg)
        self.arm: Optional[Ar4Client] = None
        self.plan: Optional[MassagePlan] = None
        self.coord: Optional[MassageCoordinator] = None
        self._busy = threading.Lock()
        self._job = ""            # label of the background job holding _busy
        self._worker: Optional[threading.Thread] = None
        self._force = (None, 0.0)
        self._status = {"state": "idle"}
        self._plan_path = self.p("plan_file")

        self._pub_force = self.create_publisher(Float32, "/arm/force", 10)
        self._force_pub_stamp = 0.0
        if a.get("force_source", "teensy") == "topic":
            self.create_subscription(Float32, "/arm/force", self._on_force, 10)
        self.create_subscription(Bool, "/safety/estop", self._on_estop, 10)
        # volatile on purpose: accepts the GUI's latched publisher and `ros2 topic pub` alike
        self.create_subscription(String, "/smm/massage/plan_file", self._on_plan_file, 10)
        self._pub_status = self.create_publisher(String, "/smm/massage/status", 10)
        self._pub_markers = self.create_publisher(MarkerArray, "/smm/massage/markers", LATCHED)
        self._pub_tool = self.create_publisher(PointStamped, "/arm/tool_position", 10)
        self._pub_joints = self.create_publisher(JointState, "/smm/arm/joint_states", 10)
        self._pub_model = self.create_publisher(MarkerArray, "/smm/arm/model", 10)
        self._kin: Optional[AR4Kinematics] = None
        self._fw_version = ""
        self._arm_estop = False
        self._force_scale = 0.0
        self._tf = TransformBroadcaster(self)
        for name, cb in (("/smm/massage/load", self._srv_load), ("/smm/massage/start", self._srv_start),
                         ("/smm/massage/pause", self._srv_pause), ("/smm/massage/resume", self._srv_resume),
                         ("/smm/massage/abort", self._srv_abort), ("/smm/arm/connect", self._srv_connect),
                         ("/smm/arm/calibrate", self._srv_calibrate), ("/smm/arm/tare", self._srv_tare),
                         ("/smm/arm/park", self._srv_park)):
            self.create_service(Trigger, name, cb)
        self.create_timer(0.1, self._publish_tf)
        self.create_timer(1.0, self._publish_heartbeat)
        # serial polling stays off the executor thread so it can never delay /current_position
        threading.Thread(target=self._force_loop, daemon=True).start()
        if not self.p("dry_run"):
            self.ev.warn("dry_run=false: lengan AKAN menyentuh tubuh. Pastikan E-stop fisik terjangkau.")
        self._background("koneksi lengan", self._connect_arm)

    # ------------------------------------------------------------ helpers
    def p(self, name):
        return self.get_parameter(name).value

    def _log(self, text: str) -> None:
        self.ev.info(text)

    def _running(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def _on_params(self, params) -> SetParametersResult:
        if self._running():
            return SetParametersResult(successful=False, reason="sesi pijat sedang berjalan")
        for prm in params:
            if prm.name == "dry_run" and prm.value is False:
                ok, reason = self._contact_check()
                if not ok:
                    self.ev.error(f"mode kontak ditolak: {reason}")
                    return SetParametersResult(successful=False, reason=f"mode kontak ditolak: {reason}")
                self.ev.warn("dry_run dimatikan: sesi berikutnya MENYENTUH tubuh")
            if prm.name == "plan_file":
                self._plan_path = prm.value
        return SetParametersResult(successful=True)

    def _set_status(self, status: dict) -> None:
        self._status = status
        if rclpy.ok():
            self._pub_status.publish(String(data=json.dumps(self._full_status())))

    def _full_status(self) -> dict:
        st = dict(self._status)
        st["arm_connected"] = self.arm is not None
        st["arm_simulated"] = isinstance(self.arm, Ar4Simulator)
        st["firmware"] = self._fw_version
        last = self.arm.last_status if self.arm is not None else None
        st["arm_estop"] = self._arm_estop or bool(last is not None and last.estop)
        st["firmware_ok"] = is_massage_firmware(self._fw_version, self._required_firmware())
        st["gantry_position"] = self.gantry.position()
        st["gantry_estop"] = self.gantry.estop_active()
        st["gantry_status"] = self.gantry.status().__dict__
        if self.cfg["arm"].get("force_source", "teensy") == "teensy" and self.arm is not None:
            force, age = self.arm.force_age()
        else:
            force, age = self._force_reading()
        st["force_n"] = force if age < 1.0 else None
        st["dry_run"] = self.p("dry_run")
        st["plan_file"] = self._plan_path
        if self.arm is not None and self.arm.last_status is not None:
            st["arm_pose"] = [round(v, 1) for v in self.arm.last_status.pose]
            st["arm_joints"] = [round(v, 2) for v in self.arm.last_status.joints]
        return st

    def _on_force(self, msg: Float32) -> None:
        self._force = (float(msg.data), time.monotonic())

    def _force_reading(self):
        value, stamp = self._force
        return value, (time.monotonic() - stamp) if value is not None else float("inf")

    def _on_estop(self, msg: Bool) -> None:
        if msg.data:
            self.ev.error("/safety/estop diterima: menghentikan sesi")
            self._cancel_job()
            if self.coord:
                self.coord.stop_event.set()
                self.coord.pause_event.clear()
            self.gantry.hold()

    def _on_plan_file(self, msg: String) -> None:
        if self._running():
            self.ev.warn("rencana baru diabaikan: sesi sedang berjalan")
            return
        self._plan_path = msg.data
        try:
            self._log(self._load())
        except (PlanError, KeyError, ValueError, OSError) as e:
            self.ev.error(f"rencana {msg.data} tidak valid: {e}")
            self._set_status({"state": "idle", "message": f"rencana tidak valid: {e}"})

    # ------------------------------------------------------------ arm
    def _robot_params_file(self) -> str:
        return self.cfg.resolve(self.cfg["arm"].get("robot_params_file", "ar4_robot_params.yaml"))

    def _close_arm(self) -> None:
        if self.arm is not None:
            try:
                self.arm.close()
            except Exception:  # noqa: BLE001
                pass
        self.arm = None

    def _connect_arm(self) -> bool:
        a = self.cfg["arm"]
        self._fw_version = ""
        try:
            if self.arm:
                self.arm.close()
            params, _, _ = load_robot_params(self._robot_params_file())
            self._kin = AR4Kinematics.from_params(params)
            if self.p("simulate_arm"):
                # firmware replica: IK for ML, FK for the reported pose, joint limits;
                # configured by the UP command below exactly like the Teensy
                self.arm = Ar4Simulator(time_scale=self.p("sim_time_scale"), log=self._log,
                                        kinematics=self._kin, use_up_params=True,
                                        start_joints=a.get("sim_start_joints_deg", [0, 0, 0, 0, 45, 0]),
                                        firmware=str(self.p("sim_firmware")))
                self._log("lengan: SIMULATOR dengan kinematika firmware (simulate_arm=true)")
            else:
                self.arm = Ar4SerialClient(a["port"], int(a["baud"]), log=self._log)
                self._log(f"lengan: terhubung ke {a['port']}")
            hello = self.arm.hello()
            self._fw_version = firmware_version(hello)
            self._log(f"firmware: {hello}")
            if not is_massage_firmware(self._fw_version, self._required_firmware()):
                self.ev.error(
                    f"firmware lengan '{self._fw_version}' bukan {self._required_firmware()} "
                    "(mis. main_67.1 atau Robot-ARM-Firmware-program_v2): hanya dry-run yang diizinkan; "
                    + UPLOAD_HINT)
            if a.get("send_robot_params", True):
                self.arm.send_robot_params(params)
                self._log(f"parameter robot dikirim (UP): DH d={[r[2] for r in params.dh]}")
            self._setup_load_cell(hello)
            st = self.arm.request_position()
            self._log(f"posisi lengan: J1..J6={[round(v, 1) for v in st.joints]} "
                      f"xyz={[round(v, 1) for v in st.pose[:3]]}")
            self._arm_estop = False
            self._set_status({"state": "idle", "message": "lengan terhubung"})
            return True
        except Ar4EStop as e:
            # the Teensy answers, but its E-stop input is active: nothing else is sent
            self.ev.error(f"gagal terhubung ke lengan: {e}")
            self._close_arm()
            self._arm_estop = True
            self._set_status({"state": "idle", "message": str(e)})
            return False
        except Exception as e:  # noqa: BLE001
            self.ev.error(f"gagal terhubung ke lengan: {e}")
            self._close_arm()
            self._set_status({"state": "idle", "message": f"lengan tidak terhubung: {e}"})
            return False

    def _setup_load_cell(self, hello: str) -> None:
        self.arm.force_enabled = False
        if self.cfg["arm"].get("force_source", "teensy") != "teensy":
            return
        lc = load_load_cell_config(self._robot_params_file())
        if not lc["enabled"]:
            self.ev.warn("load cell dimatikan (load_cell.enabled di ar4_robot_params.yaml)")
            return
        if not is_massage_firmware(self._fw_version, self._required_firmware()):
            self.ev.warn("load cell & force stop TIDAK aktif: protokol FQ/FT/FK/FW/FL hanya ada di "
                                   f"{self._required_firmware()}")
            return
        self.arm.force_enabled = True
        scale = lc["scale_counts_per_gram"]
        self._force_scale = scale
        if scale == 0.0:
            self.ev.warn("load cell belum dikalibrasi (scale_counts_per_gram = 0): gaya tidak valid")
        else:
            self.arm.set_force_scale(scale)
        limit = float(self.cfg["safety"]["force_limit_n"])
        self.arm.set_force_limit(limit)
        self._log(f"load cell aktif: skala {scale}/gram, force stop firmware {limit} N")

    def _required_firmware(self) -> str:
        return str(self.cfg["arm"].get("required_firmware", REQUIRED_FIRMWARE))

    def _contact_check(self):
        """(allowed, reason) for dry_run = false. The simulated load cell needs no calibration."""
        if self.arm is None:
            return False, "lengan belum terhubung"
        simulated = isinstance(self.arm, Ar4Simulator)
        scale = 1.0 if simulated else self._force_scale
        return contact_allowed(self._fw_version, self.arm.force_enabled, scale, self._required_firmware())

    def _force_loop(self) -> None:
        while rclpy.ok():
            try:
                arm = self.arm
                if arm is not None and arm.force_enabled:
                    if time.monotonic() - arm.last_force_stamp > 0.3:
                        try:
                            arm.try_read_force()   # skipped while a move holds the port
                        except Ar4Error:
                            pass
                    f = arm.last_force
                    if f is not None and f.valid and arm.last_force_stamp != self._force_pub_stamp:
                        self._force_pub_stamp = arm.last_force_stamp
                        self._pub_force.publish(Float32(data=float(f.newton)))
            except Exception as e:  # noqa: BLE001
                self.ev.warn(f"polling load cell: {e}", throttle_duration_sec=10.0)
            time.sleep(0.1)

    # ------------------------------------------------------------ publishing
    def _publish_tf(self) -> None:
        pos = self.gantry.position()
        if pos is None:
            return
        mount = self.cfg.arm_mount()
        origin = mount.origin(pos) / 1000.0
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.child_frame_id = "arm_base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = origin
        q = quat_from_rpy(*np.radians(self.cfg["arm"]["mount_rpy_deg"]))
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self._tf.sendTransform(t)
        if self.arm and self.arm.last_status:
            ps = PointStamped()
            ps.header.stamp = t.header.stamp
            ps.header.frame_id = "arm_base_link"
            ps.point.x, ps.point.y, ps.point.z = (v / 1000.0 for v in self.arm.last_status.pose[:3])
            self._pub_tool.publish(ps)
            self._publish_arm(t.header.stamp, self.arm.last_status.joints)

    def _publish_arm(self, stamp, joints) -> None:
        """Joint angles + a stick model of the arm (FK of the reported joints)."""
        js = JointState()
        js.header.stamp = stamp
        js.name = [f"J{i}" for i in range(1, 7)]
        js.position = [float(np.radians(v)) for v in joints[:6]]
        self._pub_joints.publish(js)
        if self._kin is None:
            return
        pts = self._kin.joint_positions(joints[:6]) / 1000.0
        arr = MarkerArray()
        for mid, (kind, scale, color) in enumerate(((Marker.LINE_STRIP, 0.025, (0.9, 0.9, 0.95)),
                                                    (Marker.SPHERE_LIST, 0.04, (1.0, 0.55, 0.1)))):
            m = Marker()
            m.header.frame_id, m.header.stamp = "arm_base_link", stamp
            m.ns, m.id, m.type = "arm", mid, kind
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
            m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in pts]
            arr.markers.append(m)
        self._pub_model.publish(arr)

    def _publish_heartbeat(self) -> None:
        self._pub_status.publish(String(data=json.dumps(self._full_status())))

    def _publish_markers(self) -> None:
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        mid = 0
        for task in self.plan.active:
            r, g, b = TECH_COLORS.get(task.technique, (1.0, 1.0, 1.0))
            m = Marker()
            m.header.frame_id, m.header.stamp = "base_link", now
            m.ns, m.id = task.technique, mid
            mid += 1
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
            pts = task.geometry() / 1000.0
            if task.is_path:
                m.type, m.scale.x = Marker.LINE_STRIP, 0.006
            else:
                m.type = Marker.SPHERE_LIST
                m.scale.x = m.scale.y = m.scale.z = 0.016
            m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in pts]
            arr.markers.append(m)
        self._pub_markers.publish(arr)

    # ------------------------------------------------------------ services
    def _load(self) -> str:
        if not self._plan_path:
            raise PlanError("belum ada rencana (parameter plan_file / topik /smm/massage/plan_file)")
        plan = MassagePlan.load(self._plan_path)
        s = self.cfg["safety"]
        plan.validate(float(s["max_depth_mm"]), float(s["force_limit_n"]))
        self.plan = plan
        self._publish_markers()
        n_pts = sum(len(t.geometry()) for t in plan.active)
        msg = f"rencana {os.path.basename(self._plan_path)}: {len(plan.active)} langkah, {n_pts} titik"
        self._set_status({"state": "idle", "message": msg, "total_steps": len(plan.active)})
        return msg

    def _srv_load(self, req, res):
        if self._running():
            res.success, res.message = False, "sesi sedang berjalan"
            return res
        try:
            res.message, res.success = self._load(), True
        except (PlanError, KeyError, ValueError, OSError) as e:
            res.success, res.message = False, f"gagal memuat: {e}"
        return res

    def _srv_start(self, req, res):
        if self._running():
            res.success, res.message = False, "sesi sudah berjalan"
            return res
        if self.arm is None:
            res.success, res.message = False, "lengan belum terhubung (/smm/arm/connect)"
            return res
        if self._busy.locked():
            res.success, res.message = False, self._busy_msg()
            return res
        if self.gantry.position() is None:
            res.success, res.message = False, "belum ada /current_position dari gantry"
            return res
        if self.gantry.estop_active():
            res.success, res.message = False, "E-stop gantry aktif"
            return res
        not_ready = self.gantry.status().not_ready()
        if not_ready:
            res.success, res.message = False, not_ready
            return res
        if not self.p("dry_run"):
            ok, reason = self._contact_check()
            if not ok:
                res.success, res.message = False, f"mode kontak ditolak: {reason}"
                return res
        try:
            self._load()
        except (PlanError, KeyError, ValueError, OSError) as e:
            res.success, res.message = False, f"gagal memuat: {e}"
            return res
        self.arm.clear_cancel()   # a late Abort must not cancel the new session's first move
        ecfg = coordinator_config(self.cfg, dry_run=bool(self.p("dry_run")))
        topic_force = self.cfg["arm"].get("force_source", "teensy") == "topic"
        self.coord = MassageCoordinator(
            self.arm, self.gantry, self.cfg.arm_mount(), ecfg,
            force_fn=self._force_reading if topic_force else None, log=self._log,
            status_fn=self._set_status, record_dir=os.path.join(self.cfg.data_dir, "log"))
        plan = self.plan

        def work():
            try:
                self.coord.run(plan)
                if self.coord.record_path:
                    self._log(f"log sesi: {self.coord.record_path}")
            except Aborted as e:
                self.ev.error(f"sesi dihentikan: {e}")
            except Exception as e:  # noqa: BLE001
                self.ev.error(f"sesi gagal: {e}")
                self._set_status({"state": "error", "message": str(e)})
                self.gantry.hold()

        self._worker = threading.Thread(target=work, daemon=True)
        self._worker.start()
        res.success = True
        res.message = f"sesi dimulai ({'DRY-RUN di udara' if self.p('dry_run') else 'KONTAK NYATA'})"
        return res

    def _srv_pause(self, req, res):
        if not self._running():
            res.success, res.message = False, "tidak ada sesi"
            return res
        self.coord.pause_event.set()
        res.success, res.message = True, "dijeda di titik aman berikutnya"
        return res

    def _srv_resume(self, req, res):
        if not self._running():
            res.success, res.message = False, "tidak ada sesi"
            return res
        self.coord.pause_event.clear()
        res.success, res.message = True, "dilanjutkan"
        return res

    def _srv_abort(self, req, res):
        self._cancel_job()
        if self.coord:
            self.coord.stop_event.set()
            self.coord.pause_event.clear()
        self.gantry.hold()
        res.success, res.message = True, "abort dikirim; lengan diangkat setelah gerakan saat ini"
        return res

    def _background(self, label: str, fn) -> bool:
        """Run a slow arm job (connect, calibrate) off the executor thread."""
        if not self._busy.acquire(blocking=False):
            return False
        self._job = label
        if self.arm is not None:
            self.arm.clear_cancel()

        def job():
            try:
                fn()
            except Exception as e:  # noqa: BLE001
                self.ev.error(f"{label} gagal: {e}")
                self._set_status({"state": "idle", "message": f"{label} gagal: {e}"})
            finally:
                if self.arm is not None:
                    self.arm.clear_cancel()
                self._job = ""
                self._busy.release()
        threading.Thread(target=job, daemon=True).start()
        return True

    def _busy_msg(self) -> str:
        return (f"lengan sedang sibuk ({self._job or 'pekerjaan latar'}); tekan Abort untuk "
                "membatalkan, lalu Hubungkan lengan")

    def _cancel_job(self) -> bool:
        """Abort/E-stop: stop waiting on the Teensy reply so _busy is released."""
        if not self._busy.locked() or self.arm is None:
            return False
        self.ev.warn(f"membatalkan '{self._job}': PC berhenti menunggu balasan lengan")
        self.arm.cancel()
        return True

    def _srv_connect(self, req, res):
        if self._running():
            res.success, res.message = False, "sesi sedang berjalan"
            return res
        if self._cancel_job():
            # the serial read loop polls every 50 ms; wait briefly for the job to let go
            deadline = time.monotonic() + 0.5
            while self._busy.locked() and time.monotonic() < deadline:
                time.sleep(0.02)
        res.success = self._background("koneksi lengan", self._connect_arm)
        res.message = "menghubungkan..." if res.success else self._busy_msg()
        return res

    def _calibrate(self, stages) -> None:
        params, _, offsets = load_robot_params(self._robot_params_file())
        self._set_status({"state": "calibrating"})
        st = None
        for joints in stages:
            dirs = ", ".join(f"J{j} DIR={limit_search_dir(params, j)}" for j in joints)
            self._log(f"kalibrasi joint {joints} ({dirs}) ...")
            st = self.arm.calibrate(joints, offsets)
        self._log(f"kalibrasi selesai, sudut joint: {st.joints if st else '-'}")
        self._set_status({"state": "idle", "message": f"kalibrasi {stages} selesai"})

    def _srv_calibrate(self, req, res):
        if self._running() or self.arm is None:
            res.success, res.message = False, "lengan belum terhubung atau sesi berjalan"
            return res
        path = self._robot_params_file()
        try:
            _, stages, _ = load_robot_params(path)
        except (OSError, ValueError, KeyError) as e:
            res.success, res.message = False, f"ar4_robot_params.yaml tidak valid: {e}"
            return res
        joint = int(self.p("calibrate_joint"))
        if joint in range(1, 7):
            stages = [[joint]]
        elif joint != 0:
            res.success, res.message = False, f"calibrate_joint harus 0..6 (didapat {joint})"
            return res
        elif isinstance(self.arm, Ar4Simulator):
            self._log("SIMULASI: kalibrasi semua joint diizinkan tanpa calibration.verified "
                      "(lengan sungguhan tetap dikunci sampai tiap joint diverifikasi)")
        elif not calibration_verified(path):
            res.success = False
            res.message = ("kalibrasi semua joint DITOLAK: calibration.verified masih false di "
                           f"{path}. Kalibrasi tiap joint sendiri dulu (calibrate_joint=1..6) dan "
                           "pastikan bergerak MENUJU limit switch-nya.")
            return res
        res.success = self._background("kalibrasi", lambda: self._calibrate(stages))
        res.message = (f"kalibrasi {stages} dimulai (lengan ke limit switch); tangan di E-stop"
                       if res.success else self._busy_msg())
        return res

    def _srv_tare(self, req, res):
        if self._running() or self.arm is None or not self.arm.force_enabled:
            res.success, res.message = False, "load cell tidak aktif atau sesi berjalan"
            return res
        res.success = self._background(
            "tare load cell", lambda: self._log(f"tare load cell selesai: titik nol baru = {self.arm.tare_force()} "
                                                "(hitungan HX711); gaya sekarang dihitung dari posisi ini"))
        res.message = "tare dimulai (tool tidak boleh menyentuh apa pun)" if res.success else self._busy_msg()
        return res

    def _srv_park(self, req, res):
        joints = self.cfg["arm"].get("park_joints_deg")
        if not joints or len(joints) != 6:
            res.success, res.message = False, "arm.park_joints_deg belum diisi di hardware.yaml"
            return res
        if self._running() or self.arm is None:
            res.success, res.message = False, "lengan belum terhubung atau sesi berjalan"
            return res
        prof = MotionProfile(speed=15.0, speed_type="p")
        res.success = self._background("parkir lengan", lambda: self.arm.move_joints(joints, prof))
        res.message = "lengan ke posisi parkir" if res.success else self._busy_msg()
        return res

    def shutdown(self) -> None:
        if self.coord:
            self.coord.stop_event.set()
        if self._worker:
            self._worker.join(timeout=5.0)
        if self.arm:
            self.arm.close()


def main(args=None):
    rclpy.init(args=args)
    node = MassageNode()
    # SingleThreadedExecutor on purpose: rclpy's MultiThreadedExecutor (Jazzy) delays
    # subscription callbacks by up to ~1 s, which would make /current_position look stale.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
