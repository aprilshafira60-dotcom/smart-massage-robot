"""Qt <-> ROS bridge for the GUI.

Pattern from medical_scanner_pkg/scanner_gui_node.py: the rclpy executor spins
in a background thread; callbacks only emit pyqtSignals, which Qt queues onto
the GUI thread, so widgets are never touched from the ROS thread.
"""

import json
import threading
import time
from collections import deque
from typing import Dict, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from PyQt5.QtCore import QObject, pyqtSignal
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from ..core.config import Config
from ..core.frames import RigidMount
from ..hardware.gantry import GantryStatus, HomingTracker
from ..core.scan.assembler import scan_to_sensor_points
from ..nodes.ros_common import CAMERA_QOS, LATCHED, image_to_rgb

SERVICES = [
    "/smm/scan/start", "/smm/scan/stop", "/smm/scan/cancel", "/smm/gantry/home",
    "/smm/massage/load", "/smm/massage/start", "/smm/massage/pause", "/smm/massage/resume",
    "/smm/massage/abort", "/smm/arm/connect", "/smm/arm/calibrate", "/smm/arm/tare", "/smm/arm/park",
]


def _param(name: str, value) -> Parameter:
    v = ParameterValue()
    if isinstance(value, bool):
        v.type, v.bool_value = ParameterType.PARAMETER_BOOL, value
    elif isinstance(value, int):
        v.type, v.integer_value = ParameterType.PARAMETER_INTEGER, value
    elif isinstance(value, float):
        v.type, v.double_value = ParameterType.PARAMETER_DOUBLE, value
    else:
        v.type, v.string_value = ParameterType.PARAMETER_STRING, str(value)
    return Parameter(name=name, value=v)


class RosBridge(QObject):
    gantry_position = pyqtSignal(float, float, bool)
    gantry_status = pyqtSignal(object)        # GantryStatus
    params_received = pyqtSignal(str, object)  # node name, {name: value} (None = failed)
    scan_status = pyqtSignal(dict)
    massage_status = pyqtSignal(dict)
    session_saved = pyqtSignal(str)
    force = pyqtSignal(float)
    camera_image = pyqtSignal(object)
    lidar_scan = pyqtSignal(object, float)  # (N, 2) [y, z] mm in base_link at gantry x=0, rate (Hz)
    service_result = pyqtSignal(str, bool, str)
    log = pyqtSignal(str)

    def __init__(self, cfg: Config):
        super().__init__()
        self.cfg = cfg
        if not rclpy.ok():
            # no rclpy signal handlers: Ctrl+C is handled by the GUI (closes the window)
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("smm_gui")
        t = cfg["gantry"]["topics"]
        n = self.node
        n.create_subscription(Point, t["position"], self._on_position, 10)
        # original firmware reports no homing state: watch /calibrate + the position instead
        lim = cfg.gantry_limits()
        self._homing = HomingTracker(home=(lim.x_min, lim.y_min),
                                     tol_mm=float(cfg["gantry"].get("tolerance_mm", 1.5)))
        n.create_subscription(Bool, t["calibrate"], self._on_calibrate, 10)
        n.create_subscription(String, "/smm/scan/status", lambda m: self._json(m, self.scan_status), 10)
        n.create_subscription(String, "/smm/massage/status", lambda m: self._json(m, self.massage_status), 10)
        n.create_subscription(String, "/smm/scan/session", lambda m: self.session_saved.emit(m.data), LATCHED)
        n.create_subscription(Float32, "/arm/force", lambda m: self.force.emit(float(m.data)), 10)
        n.create_subscription(String, "/smm/log", lambda m: self.log.emit(m.data), 50)
        n.create_subscription(Image, cfg["camera"]["topic"], self._on_image, CAMERA_QOS)
        lid = cfg["lidar"]
        self._lidar_mount = RigidMount(lid["mount_xyz_mm"], lid["mount_rpy_deg"])
        self._lidar_range = (float(lid.get("range_min_mm", 150.0)), float(lid.get("range_max_mm", 1500.0)))
        self._lidar_stamps = deque(maxlen=50)
        self._last_lidar = 0.0
        n.create_subscription(LaserScan, lid["topic"], self._on_lidar, qos_profile_sensor_data)
        self._pub_plan = n.create_publisher(String, "/smm/massage/plan_file", LATCHED)
        self._pub_estop = n.create_publisher(Bool, "/safety/estop", 10)
        self._pub_target = n.create_publisher(Point, t["target"], 10)
        self._pub_speed = n.create_publisher(Float32, t["speed"], 10)
        self._clients = {name: n.create_client(Trigger, name) for name in SERVICES}
        self._param_clients: Dict[str, object] = {}
        self._last_image = 0.0
        self._closed = False
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(n)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception:  # noqa: BLE001 - shutdown while spinning
            pass

    def shutdown(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self._thread.join(timeout=2.0)

    # ------------------------------------------------------------ callbacks
    def _json(self, msg: String, signal) -> None:
        try:
            signal.emit(json.loads(msg.data))
        except ValueError:
            pass

    def _on_calibrate(self, msg: Bool) -> None:
        if msg.data:
            self._homing.start(time.monotonic())

    def _on_position(self, msg: Point) -> None:
        st = GantryStatus.decode(msg.z)
        if not st.valid:
            self._homing.update(time.monotonic(), float(msg.x), float(msg.y), st.estop)
            st = self._homing.status(st.estop)
        self.gantry_position.emit(float(msg.x), float(msg.y), st.estop)
        self.gantry_status.emit(st)

    def _on_lidar(self, msg: LaserScan) -> None:
        now = time.monotonic()
        self._lidar_stamps.append(now)
        if now - self._last_lidar < 0.2:       # 5 Hz preview
            return
        self._last_lidar = now
        st = self._lidar_stamps
        hz = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 1 and st[-1] > st[0] else 0.0
        p = scan_to_sensor_points(msg.ranges, msg.angle_min, msg.angle_increment, *self._lidar_range)
        w = self._lidar_mount.to_world(p, (0.0, 0.0)) if len(p) else np.zeros((0, 3))
        self.lidar_scan.emit(np.ascontiguousarray(w[:, 1:3]), float(hz))

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_image < 0.2:       # 5 Hz is plenty for the preview
            return
        self._last_image = now
        img = image_to_rgb(msg)
        if img is not None:
            self.camera_image.emit(np.ascontiguousarray(img[::2, ::2]))

    # ------------------------------------------------------------ actions
    def call(self, name: str) -> None:
        """Call a Trigger service without blocking the GUI.

        Right after start-up DDS discovery can take a few seconds, so wait for the
        service instead of reporting the node as missing on the first click."""
        client = self._clients[name]

        def run():
            if not client.wait_for_service(timeout_sec=5.0):
                node = "pijat (smm_massage)" if name.startswith(("/smm/arm", "/smm/massage")) else "scanner (smm_scanner)"
                self.service_result.emit(name, False, f"node {node} tidak berjalan. Jalankan GUI lewat "
                                         "'ros2 launch smm_pijat sim.launch.py' (simulasi) atau hardware.launch.py")
                return
            fut = client.call_async(Trigger.Request())

            def done(f):
                try:
                    r = f.result()
                    self.service_result.emit(name, bool(r.success), r.message)
                except Exception as e:  # noqa: BLE001
                    self.service_result.emit(name, False, str(e))
            fut.add_done_callback(done)
        threading.Thread(target=run, daemon=True).start()

    def set_params(self, node_name: str, values: Dict) -> None:
        if node_name not in self._param_clients:
            self._param_clients[node_name] = self.node.create_client(
                SetParameters, f"/{node_name}/set_parameters")
        client = self._param_clients[node_name]
        if not client.service_is_ready():
            self.service_result.emit(f"/{node_name}/set_parameters", False, "node belum jalan")
            return
        req = SetParameters.Request(parameters=[_param(k, v) for k, v in values.items()])
        fut = client.call_async(req)

        def done(f):
            try:
                res = f.result().results
                bad = [r.reason for r in res if not r.successful]
                self.service_result.emit(f"/{node_name}/set_parameters", not bad,
                                         "; ".join(bad) or f"parameter {list(values)} diset")
            except Exception as e:  # noqa: BLE001
                self.service_result.emit(f"/{node_name}/set_parameters", False, str(e))
        fut.add_done_callback(done)

    def get_params(self, node_name: str, names) -> None:
        """Read parameters of any node (e.g. the ESP32 gantry_controller) without blocking."""
        key = node_name + "/get"
        if key not in self._param_clients:
            self._param_clients[key] = self.node.create_client(GetParameters, f"/{node_name}/get_parameters")
        client = self._param_clients[key]
        if not client.service_is_ready():
            self.params_received.emit(node_name, None)
            return
        names = list(names)
        fut = client.call_async(GetParameters.Request(names=names))

        def done(f):
            try:
                vals = f.result().values
                out = {}
                for n, v in zip(names, vals):
                    out[n] = {ParameterType.PARAMETER_BOOL: v.bool_value,
                              ParameterType.PARAMETER_INTEGER: v.integer_value,
                              ParameterType.PARAMETER_DOUBLE: v.double_value}.get(v.type, v.string_value)
                self.params_received.emit(node_name, out)
            except Exception:  # noqa: BLE001
                self.params_received.emit(node_name, None)
        fut.add_done_callback(done)

    def publish_plan(self, path: str) -> None:
        self._pub_plan.publish(String(data=path))

    def estop(self) -> None:
        self._pub_estop.publish(Bool(data=True))
        self.call("/smm/massage/abort")
        self.call("/smm/scan/cancel")

    def move_gantry(self, x: float, y: float, speed: Optional[float] = None) -> None:
        if speed:
            self._pub_speed.publish(Float32(data=float(speed)))
            time.sleep(0.05)
        self._pub_target.publish(Point(x=float(x), y=float(y), z=0.0))
