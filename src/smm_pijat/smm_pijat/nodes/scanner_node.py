"""ROS 2 node: sweep the gantry over the patient and save a scan session.

The LiDAR and camera ride on the gantry carriage. One sweep (scan.start_mm ->
scan.end_mm at scan.speed_mm_s) gives the 3D body surface and a panorama;
both are saved as the reference for planning the massage (core/scan/session.py).

Topics
  sub  /current_position   geometry_msgs/Point   gantry x, y (mm); z = 1 while E-stop
  sub  /scan               sensor_msgs/LaserScan RPLiDAR A1
  sub  /image_raw          sensor_msgs/Image     USB camera (v4l2_camera)
  pub  /target_position, /speed                  gantry commands (only during a scan)
  pub  /smm/scan/status    std_msgs/String       JSON: state, progress, points, frames
  pub  /smm/scan/session   std_msgs/String       folder of the last saved session (latched)
  pub  /smm/scan/cloud     sensor_msgs/PointCloud2  live cloud while scanning, body after (latched)
Services (std_srvs/Trigger)
  /smm/scan/start   /smm/scan/stop (finish early, save)   /smm/scan/cancel (discard)
  /smm/gantry/home  (homing on the limit switches)
TF (from hardware.yaml, so RViz shows the sensors where the software assumes they are)
  base_link -> gantry_link (moves with X) -> lidar_link, camera_optical_frame
Parameters (can be changed from the GUI before a scan)
  scan_start_mm, scan_end_mm, scan_speed_mm_s, scan_gantry_y_mm (-1 = keep)
"""

import json
import os
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ..core.frames import RigidMount, rpy_to_matrix
from ..core.scan.assembler import PositionHistory, ScanAssembler
from ..core.scan.body_model import BodyModelError, body_params_from, build_body_model, describe
from ..core.scan.panorama import CameraModel, PanoramaBuilder
from ..core.scan.pcd import write_pcd_mm
from ..core.scan.session import new_session_dir, save_session, sessions_root
from .ros_common import (CAMERA_QOS, LATCHED, EventLog, RosGantry, camera_rotation, cloud_msg, declare_config,
                         image_to_rgb, quat_from_matrix, transform)


LIDAR_MAX_AGE_S = 2.0


def lidar_problem(age_s: Optional[float]) -> str:
    """Why a scan cannot start without LiDAR data ('' = LiDAR is sending)."""
    if age_s is None:
        return ("LiDAR belum mengirim data /scan: cek kabel USB LiDAR, lidar_port "
                "(ls -l /dev/serial/by-id) dan node rplidar")
    if age_s > LIDAR_MAX_AGE_S:
        return f"LiDAR berhenti mengirim data ({age_s:.0f} s): cek kabel USB LiDAR dan node rplidar"
    return ""


class ScanAborted(Exception):
    pass


class ScannerNode(Node):
    def __init__(self):
        super().__init__("smm_scanner")
        self.ev = EventLog(self, "scan")
        self.cfg = declare_config(self)
        os.makedirs(sessions_root(self.cfg.data_dir), exist_ok=True)
        sc = self.cfg["scan"]
        P = self.declare_parameter
        P("scan_start_mm", float(sc["start_mm"]))
        P("scan_end_mm", float(sc["end_mm"]))
        P("scan_speed_mm_s", float(sc["speed_mm_s"]))
        P("scan_gantry_y_mm", -1.0 if sc.get("gantry_y_mm") is None else float(sc["gantry_y_mm"]))
        self.add_on_set_parameters_callback(self._on_params)

        lid = self.cfg["lidar"]
        self.assembler = ScanAssembler(
            RigidMount(lid["mount_xyz_mm"], lid["mount_rpy_deg"], lid.get("follows_gantry_y", False)),
            lid.get("range_min_mm", 150.0), lid.get("range_max_mm", 1500.0),
            lid.get("max_angle_from_down_deg", 70.0),
            sc.get("crop_x_mm", (-1e9, 1e9)), sc.get("crop_y_mm", (-1e9, 1e9)),
            sc.get("crop_z_mm", (-1e9, 1e9)))
        cam = self.cfg["camera"]
        cal = self.cfg.resolve(cam.get("calibration_file"))
        try:
            cam_model = CameraModel.from_yaml(cal)
        except (OSError, KeyError, TypeError) as e:
            self.ev.warn(f"kalibrasi kamera {cal} tidak terbaca ({e}); dipakai pinhole default")
            cam_model = CameraModel.pinhole()
        self.panorama = PanoramaBuilder(cam_model, cam["mount_xyz_mm"], cam["u_axis"], cam["v_axis"],
                                        cam.get("follows_gantry_y", False), cam.get("undistort", True))
        self.capture_spacing = float(sc["capture_spacing_mm"])

        self.gantry = RosGantry(self, self.cfg)
        self.history = PositionHistory()
        self.gantry.listeners.append(self.history.add)

        self.create_subscription(LaserScan, lid["topic"], self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, cam["topic"], self._on_image, CAMERA_QOS)
        self._pub_status = self.create_publisher(String, "/smm/scan/status", 10)
        self._pub_session = self.create_publisher(String, "/smm/scan/session", LATCHED)
        self._pub_cloud = self.create_publisher(PointCloud2, "/smm/scan/cloud", LATCHED)
        for name, cb in (("/smm/scan/start", self._srv_start), ("/smm/scan/stop", self._srv_stop),
                         ("/smm/scan/cancel", self._srv_cancel), ("/smm/gantry/home", self._srv_home)):
            self.create_service(Trigger, name, cb)
        self._tf = TransformBroadcaster(self)
        self._static_tf = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        self._static_tf.sendTransform([
            transform("gantry_link", "lidar_link", lid["mount_xyz_mm"],
                      quat_from_matrix(rpy_to_matrix(*np.radians(lid["mount_rpy_deg"]))), now),
            transform("gantry_link", "camera_optical_frame", cam["mount_xyz_mm"],
                      quat_from_matrix(camera_rotation(cam["u_axis"], cam["v_axis"])), now)])
        self.create_timer(0.1, self._publish_tf)
        self.create_timer(0.5, self._publish_status)
        self.create_timer(1.0, self._publish_live_cloud)

        self._recording = False
        self._last_capture_x: Optional[float] = None
        self._stop = threading.Event()
        self._cancel = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._status = {"state": "idle"}
        self._scans_without_pos = 0
        self._last_lidar: Optional[float] = None
        self.ev.info(f"scanner siap; sesi disimpan di {sessions_root(self.cfg.data_dir)}")

    # ------------------------------------------------------------ helpers
    def p(self, name):
        return self.get_parameter(name).value

    def _running(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def _on_params(self, params) -> SetParametersResult:
        if self._running():
            return SetParametersResult(successful=False, reason="scan sedang berjalan")
        lim = self.cfg.gantry_limits()
        for prm in params:
            v = prm.value
            if prm.name in ("scan_start_mm", "scan_end_mm") and not (lim.x_min <= v <= lim.x_max):
                return SetParametersResult(successful=False,
                                           reason=f"{prm.name} di luar batas gantry [{lim.x_min}, {lim.x_max}]")
            if prm.name == "scan_speed_mm_s" and not (1.0 <= v <= 60.0):
                return SetParametersResult(successful=False, reason="kecepatan scan 1..60 mm/s")
        return SetParametersResult(successful=True)

    def _set_status(self, **kw) -> None:
        self._status.update(kw)
        self._publish_status()

    def _publish_status(self) -> None:
        st = dict(self._status)
        st["points"] = self.assembler.n_points
        st["scans"] = self.assembler.n_scans
        st["frames"] = len(self.panorama.frames)
        st["gantry_position"] = self.gantry.position()
        st["gantry_estop"] = self.gantry.estop_active()
        st["gantry_status"] = self.gantry.status().__dict__
        age = self._lidar_age()
        st["lidar_ok"] = not lidar_problem(age)
        self._pub_status.publish(String(data=json.dumps(st)))

    def _publish_tf(self) -> None:
        pos = self.gantry.position()
        if pos is not None:
            self._tf.sendTransform(transform("base_link", "gantry_link", (pos[0], 0.0, 0.0),
                                             (0.0, 0.0, 0.0, 1.0), self.get_clock().now().to_msg()))

    def _publish_live_cloud(self) -> None:
        if self._recording and self.assembler.n_points:
            self._pub_cloud.publish(cloud_msg(self.assembler.points(), "base_link",
                                              self.get_clock().now().to_msg(), 60000))

    # ------------------------------------------------------------ sensors
    def _lidar_age(self) -> Optional[float]:
        return None if self._last_lidar is None else time.monotonic() - self._last_lidar

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_lidar = time.monotonic()
        if not self._recording:
            return
        pos = self.history.at(time.monotonic())
        if pos is None:
            self._scans_without_pos += 1
            return
        self.assembler.add_scan(msg.ranges, msg.angle_min, msg.angle_increment, pos)

    def _on_image(self, msg: Image) -> None:
        if not self._recording:
            return
        pos = self.history.at(time.monotonic())
        if pos is None:
            return
        if self._last_capture_x is not None and abs(pos[0] - self._last_capture_x) < self.capture_spacing:
            return
        img = image_to_rgb(msg)
        if img is None:
            self.ev.warn(f"encoding kamera {msg.encoding} tidak didukung",
                                   throttle_duration_sec=10.0)
            return
        self.panorama.add_frame(img, pos)
        self._last_capture_x = pos[0]

    # ------------------------------------------------------------ scan sequence
    def _check(self) -> None:
        if self._cancel.is_set():
            raise ScanAborted("dibatalkan operator")
        if self.gantry.estop_active():
            raise ScanAborted("E-stop gantry aktif")

    def _wait_gantry(self, target, timeout_s: float, stop_early: bool = False) -> None:
        deadline = time.monotonic() + timeout_s
        tol = float(self.cfg["gantry"].get("tolerance_mm", 1.5))
        start = self.gantry.position()
        while True:
            self._check()
            if stop_early and self._stop.is_set():
                return
            pos = self.gantry.position()
            if pos is None:
                raise ScanAborted("posisi gantry hilang (/current_position)")
            if abs(pos[0] - target[0]) <= tol and abs(pos[1] - target[1]) <= tol:
                return
            if start is not None and self._recording:
                total = abs(target[0] - start[0]) or 1.0
                self._status["progress"] = round(min(1.0, abs(pos[0] - start[0]) / total), 3)
            if time.monotonic() > deadline:
                raise ScanAborted("gantry tidak mencapai target (cek limit switch / clamp firmware)")
            time.sleep(0.05)

    def _run_scan(self) -> None:
        g = self.cfg["gantry"]
        lim = self.cfg.gantry_limits()
        start_x, end_x = float(self.p("scan_start_mm")), float(self.p("scan_end_mm"))
        speed = float(self.p("scan_speed_mm_s"))
        y_cfg = float(self.p("scan_gantry_y_mm"))
        try:
            pos = self.gantry.position()
            if pos is None:
                raise ScanAborted("belum ada /current_position dari gantry (micro-ROS agent jalan?)")
            y = pos[1] if y_cfg < 0 else y_cfg
            start = lim.clamp(start_x, y)
            end = lim.clamp(end_x, y)
            self.assembler.clear()
            self.panorama.clear()
            self._last_capture_x = None
            self._scans_without_pos = 0
            self._set_status(state="moving_to_start", progress=0.0, message="")
            self.gantry.set_acceleration(float(g.get("acceleration_mm_s2", 150.0)))
            self.gantry.set_speed(float(g["travel_speed_mm_s"]))
            self.gantry.move_to(*start)
            v = float(g["travel_speed_mm_s"])
            vy = min(v, float(g.get("max_speed_y_mm_s", v)))     # firmware caps Y (lead screw)
            travel_s = max(abs(pos[0] - start[0]) / v, abs(pos[1] - start[1]) / vy)
            self._wait_gantry(start, travel_s * 2 + 20)
            time.sleep(0.5)                       # let the carriage settle
            self._set_status(state="scanning")
            self._recording = True
            self.gantry.set_speed(speed)
            self.gantry.move_to(*end)
            self._wait_gantry(end, abs(end[0] - start[0]) / speed * 1.5 + 20, stop_early=True)
            self._recording = False
            self.gantry.hold()
            if self._scans_without_pos:
                self.ev.warn(f"{self._scans_without_pos} scan LiDAR dibuang (tanpa posisi gantry)")
            self._set_status(state="processing", progress=1.0)
            self._finish(start, end, speed)
        except ScanAborted as e:
            self._recording = False
            self.gantry.hold()
            self.ev.error(f"scan dihentikan: {e}")
            self._set_status(state="aborted", message=str(e))
        except Exception as e:  # noqa: BLE001
            self._recording = False
            self.gantry.hold()
            self.ev.error(f"scan gagal: {e}")
            self._set_status(state="error", message=str(e))

    def _finish(self, start, end, speed) -> None:
        pts = self.assembler.points()
        if len(pts) < 1000:
            raise ScanAborted(f"terlalu sedikit titik LiDAR ({len(pts)}); cek /scan dan mount LiDAR")
        try:
            model = build_body_model(pts, body_params_from(self.cfg["body"]))
        except BodyModelError as e:
            folder = sessions_root(self.cfg.data_dir)
            path = os.path.join(folder, f"gagal_{time.strftime('%Y%m%d_%H%M%S')}.pcd")
            os.makedirs(folder, exist_ok=True)
            write_pcd_mm(path, pts)
            raise ScanAborted(f"{e}; cloud disimpan di {path}")
        pano = None
        if self.panorama.frames:
            try:
                pano = self.panorama.build(float(np.median(model.body_points[:, 2])))
            except ValueError as e:
                self.ev.warn(f"panorama gagal: {e}")
        folder = new_session_dir(self.cfg.data_dir)
        meta = {"source": "scan", "start_mm": list(start), "end_mm": list(end),
                "speed_mm_s": speed, "n_scans": self.assembler.n_scans,
                "n_frames": len(self.panorama.frames), "config": self.cfg.path}
        session = save_session(folder, pts, model, pano, meta)
        for line in describe(model):
            self.ev.info(line)
        self._pub_session.publish(String(data=session.folder))
        self._pub_cloud.publish(cloud_msg(model.body_points, "base_link", self.get_clock().now().to_msg()))
        self._set_status(state="done", session=session.folder,
                         message=f"tersimpan: {session.name}", warnings=model.warnings)
        self.ev.info(f"sesi scan disimpan: {session.folder}")

    # ------------------------------------------------------------ services
    def _srv_start(self, req, res):
        if self._running():
            res.success, res.message = False, "scan sedang berjalan"
            return res
        if self.gantry.position() is None:
            res.success, res.message = False, "belum ada /current_position dari gantry"
            return res
        if self.gantry.estop_active():
            res.success, res.message = False, "E-stop gantry aktif"
            return res
        problem = self.gantry.status().not_ready() or lidar_problem(self._lidar_age())
        if problem:
            res.success, res.message = False, problem
            return res
        self._stop.clear()
        self._cancel.clear()
        self._worker = threading.Thread(target=self._run_scan, daemon=True)
        self._worker.start()
        res.success = True
        res.message = (f"scan {self.p('scan_start_mm'):.0f} -> {self.p('scan_end_mm'):.0f} mm "
                       f"@ {self.p('scan_speed_mm_s'):.0f} mm/s. Pastikan lengan di posisi parkir.")
        return res

    def _srv_stop(self, req, res):
        if not self._running():
            res.success, res.message = False, "tidak ada scan"
            return res
        self._stop.set()
        res.success, res.message = True, "scan diakhiri, data yang ada diproses"
        return res

    def _srv_cancel(self, req, res):
        self._cancel.set()
        self.gantry.hold()
        res.success, res.message = True, "scan dibatalkan"
        return res

    def _srv_home(self, req, res):
        if self._running():
            res.success, res.message = False, "scan sedang berjalan"
            return res
        if self.gantry.position() is None:
            res.success, res.message = False, "belum ada /current_position dari gantry"
            return res
        if self.gantry.estop_active():
            res.success, res.message = False, "E-stop gantry aktif"
            return res
        if self.gantry.status().homing:
            res.success, res.message = False, "homing gantry sedang berjalan"
            return res
        self.gantry.home()
        res.success, res.message = True, ("homing gantry dimulai: X lalu Y menuju limit switch, "
                                          "mundur, lalu pelan lagi; posisi home = 0, 0")
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ScannerNode()
    # SingleThreadedExecutor: rclpy's MultiThreadedExecutor (Jazzy) can delay
    # subscription callbacks; every callback here is short.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._cancel.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
