"""Simulated RPLiDAR + top-down camera on the gantry, looking at a synthetic
prone body (core/sim_body.py). Lets the whole scan -> template -> massage chain
run without hardware:

    ros2 launch smm_pijat sim.launch.py
"""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

from ..core.frames import RigidMount
from ..core.scan.panorama import CameraModel
from ..core.sim_body import SimBody
from .ros_common import CAMERA_QOS, declare_config, rgb_to_image


class SimSensorsNode(Node):
    def __init__(self):
        super().__init__("smm_sim_sensors")
        cfg = declare_config(self)
        P = self.declare_parameter
        P("stature_mm", 1700.0)
        P("head_x_mm", 1800.0)
        P("head_toward", "x_max")
        P("beams", 360)
        P("scan_rate_hz", 8.0)
        P("image_rate_hz", 5.0)
        g = self.get_parameter
        self.body = SimBody(stature_mm=g("stature_mm").value, head_x_mm=g("head_x_mm").value,
                            head_toward=g("head_toward").value)
        lid = cfg["lidar"]
        self.lidar = RigidMount(lid["mount_xyz_mm"], lid["mount_rpy_deg"], lid.get("follows_gantry_y", False))
        n = int(g("beams").value)
        self.angles = -np.pi + 2 * np.pi * np.arange(n) / n
        self.range_max = float(lid.get("range_max_mm", 1500.0))
        cam = cfg["camera"]
        try:
            self.cam = CameraModel.from_yaml(cfg.resolve(cam["calibration_file"]))
        except (OSError, KeyError, TypeError):
            self.cam = CameraModel.pinhole()
        self.cam_mount = np.asarray(cam["mount_xyz_mm"], float)
        self.cam_follows_y = cam.get("follows_gantry_y", False)
        self.u_axis, self.v_axis = cam["u_axis"], cam["v_axis"]
        self.pos = None
        self.create_subscription(Point, cfg["gantry"]["topics"]["position"], self._on_pos, 10)
        self.pub_scan = self.create_publisher(LaserScan, lid["topic"], qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, cam["topic"], CAMERA_QOS)   # like v4l2_camera
        self.create_timer(1.0 / g("scan_rate_hz").value, self._scan)
        self.create_timer(1.0 / g("image_rate_hz").value, self._image)
        self.get_logger().info(f"sensor simulasi: tubuh {self.body.stature_mm:.0f} mm, kepala di "
                               f"x={self.body.head_x_mm:.0f} ({self.body.head_toward})")

    def _on_pos(self, msg: Point) -> None:
        self.pos = (msg.x, msg.y)

    def _scan(self) -> None:
        if self.pos is None:
            return
        t0 = time.monotonic()
        origin = self.lidar.origin(self.pos)
        ranges = self.body.raycast_scan(origin, self.lidar.R, self.angles, self.range_max)
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "lidar_link"
        msg.angle_min = float(self.angles[0])
        msg.angle_max = float(self.angles[-1])
        msg.angle_increment = float(self.angles[1] - self.angles[0])
        msg.scan_time = float(time.monotonic() - t0)
        msg.range_min, msg.range_max = 0.15, self.range_max / 1000.0
        msg.ranges = [float(r) for r in ranges]
        self.pub_scan.publish(msg)

    def _image(self) -> None:
        if self.pos is None:
            return
        c = self.cam_mount + np.array([self.pos[0], self.pos[1] if self.cam_follows_y else 0.0, 0.0])
        cam = self.cam
        dist = c[2] - 150.0                         # orthographic approximation
        k = 4                                       # render on a coarse grid, then upsample
        v, u = np.mgrid[0:cam.height:k, 0:cam.width:k].astype(float) + (k - 1) / 2.0
        world = {"x": None, "y": None}
        for spec, coord, f, cc in ((self.u_axis, u, cam.fx, cam.cx), (self.v_axis, v, cam.fy, cam.cy)):
            sign = -1.0 if spec.startswith("-") else 1.0
            axis = spec.lstrip("+-")
            base = c[0] if axis == "x" else c[1]
            world[axis] = base + sign * (coord - cc) * dist / f
        h = self.body.height(world["x"], world["y"])
        skin = np.array([224, 172, 140], float)
        bed = np.array([70, 90, 120], float)
        checker = ((np.floor(world["x"] / 50) + np.floor(world["y"] / 50)) % 2)[..., None] * 18.0
        shade = (0.55 + 0.45 * np.clip(h / 240.0, 0, 1))[..., None]
        img = np.where((h > 2)[..., None], skin * shade, bed + checker)
        img = np.repeat(np.repeat(img, k, axis=0), k, axis=1)[:cam.height, :cam.width]
        self.pub_img.publish(rgb_to_image(img.astype(np.uint8), "camera_optical_frame",
                                          self.get_clock().now().to_msg()))


def main(args=None):
    rclpy.init(args=args)
    node = SimSensorsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
