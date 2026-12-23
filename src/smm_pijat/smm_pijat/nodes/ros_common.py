"""Small ROS helpers shared by the nodes (rclpy only, no OpenCV / cv_bridge)."""

import math
import threading
import time
from typing import Optional, Tuple

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Header, String

from ..core.config import Config, load_config
from ..hardware.gantry import GantryInterface, GantryStatus

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
# Camera images (~900 kB): v4l2_camera publishes RELIABLE. A best-effort reader
# in another process loses most frames (fragments dropped), so read them reliably.
CAMERA_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)


def declare_config(node: Node) -> Config:
    """Every node takes the same config_file parameter (default: installed hardware.yaml)."""
    node.declare_parameter("config_file", "")
    path = node.get_parameter("config_file").value or None
    cfg = load_config(path)
    node.get_logger().info(f"konfigurasi: {cfg.path}")
    return cfg


class RosGantry(GantryInterface):
    """ESP32 'Program Gantry XY Fix' over micro-ROS (adapted from massage_arm)."""

    def __init__(self, node: Node, cfg: Config):
        t = cfg["gantry"]["topics"]
        self._pub_target = node.create_publisher(Point, t["target"], 10)
        self._pub_speed = node.create_publisher(Float32, t["speed"], 10)
        self._pub_accel = node.create_publisher(Float32, t["acceleration"], 10)
        self._pub_cal = node.create_publisher(Bool, t["calibrate"], 10)
        node.create_subscription(Point, t["position"], self._on_position, 10)
        self._logger = node.get_logger()
        self._lock = threading.Lock()
        self._pos: Optional[Tuple[float, float]] = None
        self._status = GantryStatus()
        self._stamp = 0.0
        self._stale_s = float(cfg["gantry"].get("stale_s", 1.0))
        self.listeners = []          # callables(t, x, y) for every position message

    def _on_position(self, msg: Point) -> None:
        now = time.monotonic()
        with self._lock:
            gap = now - self._stamp if self._pos is not None else 0.0
            self._pos = (float(msg.x), float(msg.y))
            self._status = GantryStatus.decode(msg.z)
            self._stamp = now
        if gap > self._stale_s / 2:
            self._logger.warn(f"/current_position terlambat {gap:.2f} s", throttle_duration_sec=5.0)
        for fn in self.listeners:
            fn(now, float(msg.x), float(msg.y))

    def position(self):
        with self._lock:
            if self._pos is None or time.monotonic() - self._stamp > self._stale_s:
                return None
            return self._pos

    def estop_active(self) -> bool:
        with self._lock:
            return self._status.estop

    def status(self) -> GantryStatus:
        with self._lock:
            return self._status

    def set_speed(self, mm_s: float) -> None:
        self._pub_speed.publish(Float32(data=float(mm_s)))
        time.sleep(0.05)  # let the speed arrive before the target

    def set_acceleration(self, mm_s2: float) -> None:
        self._pub_accel.publish(Float32(data=float(mm_s2)))

    def move_to(self, x: float, y: float) -> None:
        self._pub_target.publish(Point(x=float(x), y=float(y), z=0.0))

    def home(self) -> None:
        self._pub_cal.publish(Bool(data=True))


def image_to_rgb(msg: Image) -> Optional[np.ndarray]:
    """sensor_msgs/Image -> (H, W, 3) uint8 RGB for the encodings v4l2_camera publishes."""
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, np.uint8)
    h, w = msg.height, msg.width
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        return img[..., ::-1].copy() if enc == "bgr8" else img.copy()
    if enc in ("rgba8", "bgra8"):
        img = buf.reshape(h, msg.step)[:, :w * 4].reshape(h, w, 4)[..., :3]
        return img[..., ::-1].copy() if enc == "bgra8" else img.copy()
    if enc in ("mono8", "8uc1"):
        g = buf.reshape(h, msg.step)[:, :w]
        return np.repeat(g[..., None], 3, axis=2)
    if enc in ("yuv422_yuy2", "yuyv", "yuv422"):
        yuyv = buf.reshape(h, msg.step)[:, :w * 2].reshape(h, w // 2, 4).astype(float)
        y = np.empty((h, w))
        y[:, 0::2], y[:, 1::2] = yuyv[..., 0], yuyv[..., 2]
        u = np.repeat(yuyv[..., 1], 2, axis=1) - 128.0
        v = np.repeat(yuyv[..., 3], 2, axis=1) - 128.0
        rgb = np.stack([y + 1.402 * v, y - 0.344 * u - 0.714 * v, y + 1.772 * u], axis=-1)
        return np.clip(rgb, 0, 255).astype(np.uint8)
    return None


def rgb_to_image(img: np.ndarray, frame_id: str, stamp) -> Image:
    msg = Image()
    msg.header = Header(frame_id=frame_id, stamp=stamp)
    msg.height, msg.width = int(img.shape[0]), int(img.shape[1])
    msg.encoding = "rgb8"
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(img, np.uint8).tobytes()
    return msg


def cloud_msg(points_mm: np.ndarray, frame_id: str, stamp, max_points: int = 200000) -> PointCloud2:
    pts = np.asarray(points_mm, np.float32)
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(int)]
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate("xyz")]
    return PointCloud2(header=Header(frame_id=frame_id, stamp=stamp), height=1, width=len(pts),
                       fields=fields, is_bigendian=False, point_step=12, row_step=12 * len(pts),
                       is_dense=True, data=(pts / 1000.0).astype(np.float32).tobytes())


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def quat_from_matrix(R) -> tuple:
    """Rotation matrix -> quaternion (x, y, z, w)."""
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def camera_rotation(u_axis: str, v_axis: str) -> np.ndarray:
    """Optical frame (x = image right, y = image down, z = view) in base_link."""
    def vec(spec):
        v = np.zeros(3)
        v[0 if spec.strip("+-") == "x" else 1] = -1.0 if spec.startswith("-") else 1.0
        return v
    x, y = vec(u_axis), vec(v_axis)
    return np.column_stack([x, y, np.cross(x, y)])


def transform(parent: str, child: str, xyz_mm, quat, stamp) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
        (float(v) / 1000.0 for v in xyz_mm)
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = quat
    return t


class EventLog:
    """Node logger that also publishes every line on /smm/log, so the operator sees
    the result of slow actions (connect, calibrate, tare, scan) in the GUI log."""

    TOPIC = "/smm/log"
    _TAG = {"info": "", "warn": "PERINGATAN: ", "error": "GAGAL: "}

    def __init__(self, node: Node, source: str):
        self._logger = node.get_logger()
        self._pub = node.create_publisher(String, self.TOPIC, 50)
        self._source = source

    def _emit(self, level: str, text: str, **kw) -> None:
        # rclpy ties severity AND filters (throttle) to each calling line: one line per
        # combination, never shared, or it raises "... cannot be changed between calls"
        if "throttle_duration_sec" in kw:
            if level == "info":
                self._logger.info(text, **kw)
            elif level == "warn":
                self._logger.warning(text, **kw)
            else:
                self._logger.error(text, **kw)
            return              # repeated warnings stay in the terminal only
        if level == "info":
            self._logger.info(text)
        elif level == "warn":
            self._logger.warning(text)
        else:
            self._logger.error(text)
        try:
            self._pub.publish(String(data=f"{self._source}: {self._TAG[level]}{text}"))
        except Exception:  # noqa: BLE001 - context already shut down
            pass

    def info(self, text: str, **kw) -> None:
        self._emit("info", text, **kw)

    def warn(self, text: str, **kw) -> None:
        self._emit("warn", text, **kw)

    def error(self, text: str, **kw) -> None:
        self._emit("error", text, **kw)
