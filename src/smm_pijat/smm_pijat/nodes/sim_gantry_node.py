"""Simulated XY gantry with the same topics as the ESP32 micro-ROS firmware.

By default it behaves like the original "Program Gantry XY Fix" (firmware/gantry_esp32):
/current_position.z = 1 only while the E-stop is open, and /calibrate runs the same
homing sequence (X then Y fast to the switches, back off, X then Y slowly, position = home),
so the GUI sees the same motion as on the machine. status_bits:=true emulates the modified
firmware that also reports homed/homing/switch bits in z.

    ros2 run smm_pijat sim_gantry
    ros2 param set /smm_sim_gantry estop true     # test the E-stop path
"""

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from ..hardware.gantry import GantryStatus, SimGantry
from .ros_common import declare_config


class SimGantryNode(Node):
    def __init__(self):
        super().__init__("smm_sim_gantry")
        cfg = declare_config(self)
        self.declare_parameter("start_mm", [800.0, 245.0])
        self.declare_parameter("estop", False)
        self.declare_parameter("homed", True)   # false: test the "belum homing" path (status_bits only)
        self.declare_parameter("status_bits", False)   # false = original firmware (z = E-stop only)
        # firmware defaults: calibration_fast_mm_s, calibration_slow_mm_s, calibration_backoff_mm
        self.declare_parameter("calibration_fast_mm_s", 25.0)
        self.declare_parameter("calibration_slow_mm_s", 2.0)
        self.declare_parameter("calibration_backoff_mm", 5.0)
        start = self.get_parameter("start_mm").value
        self.travel_speed = float(cfg["gantry"]["travel_speed_mm_s"])
        self.sim = SimGantry(start=tuple(start), limits=cfg.gantry_limits(), speed_mm_s=self.travel_speed)
        self.sim.homed = bool(self.get_parameter("homed").value)
        self.sim.max_speed_y = float(cfg["gantry"].get("max_speed_y_mm_s", float("inf")))
        self._phases = []          # remaining homing moves: (speed mm/s, x, y)
        self._homing_failed = False
        t = cfg["gantry"]["topics"]
        self.create_subscription(Point, t["target"], self._on_target, 10)
        self.create_subscription(Float32, t["speed"], self._on_speed, 10)
        self.create_subscription(Float32, t["acceleration"], lambda m: None, 10)
        self.create_subscription(Bool, t["calibrate"], self._on_calibrate, 10)
        self.pub = self.create_publisher(Point, t["position"], 10)
        self.create_timer(0.1, self._tick)   # firmware FEEDBACK_PERIOD_MS = 100
        fw = "firmware dengan bit status" if self.get_parameter("status_bits").value else "firmware asli"
        self.get_logger().info(f"simulator gantry ({fw}) di x={start[0]} y={start[1]} mm")

    def _homing(self) -> bool:
        return bool(self._phases)

    def _on_target(self, msg: Point) -> None:
        if not self._homing():     # the firmware's motion task is busy homing: targets wait
            self.sim.move_to(msg.x, msg.y)

    def _on_speed(self, msg: Float32) -> None:
        self.travel_speed = min(max(float(msg.data), 0.1), 500.0)
        if not self._homing():
            self.sim.set_speed(self.travel_speed)

    def _on_calibrate(self, msg: Bool) -> None:
        if not msg.data or self._homing():
            return
        p = lambda n: float(self.get_parameter(n).value)
        fast, slow, back = p("calibration_fast_mm_s"), p("calibration_slow_mm_s"), p("calibration_backoff_mm")
        lim = self.sim.limits
        x, y = self.sim.position()
        x0, y0 = lim.x_min, lim.y_min
        # run_calibration_sequence(): approach X, approach Y, back off, approach X, approach Y
        self._phases = [(fast, x0, y), (fast, x0, y0), (fast, x0 + back, y0 + back),
                        (slow, x0, y0 + back), (slow, x0, y0)]
        self.sim.homed = False
        self._homing_failed = False
        self.get_logger().info("homing (simulasi firmware): X lalu Y ke limit switch, mundur, pelan lagi")
        self._next_phase()

    def _next_phase(self) -> None:
        speed, x, y = self._phases[0]
        self.sim.set_speed(speed)
        self.sim.move_to(x, y)

    def _step_homing(self) -> None:
        if self.sim.estop:            # read_estop_active() -> the approach returns false
            self._phases = []
            self._homing_failed = True
            self.sim.set_speed(self.travel_speed)
            self.get_logger().warn("homing (simulasi) GAGAL: E-stop")
            return
        _, x, y = self._phases[0]
        if self.sim.position() != (x, y):
            return
        self._phases.pop(0)
        if self._phases:
            self._next_phase()
            return
        self.sim.homed = True
        self.sim.set_speed(self.travel_speed)    # apply_motor_config()
        self.get_logger().info("homing (simulasi) selesai: posisi = home")

    def _tick(self) -> None:
        self.sim.estop = bool(self.get_parameter("estop").value)
        if self._homing():
            self._step_homing()
        if self.sim.estop:
            self.sim.hold()
        x, y = self.sim.position()
        if not self.get_parameter("status_bits").value:
            z = 1.0 if self.sim.estop else 0.0         # original firmware
        else:
            lim = self.sim.limits
            z = GantryStatus(valid=True, estop=self.sim.estop, homed=self.sim.homed,
                             homing=self._homing(), homing_failed=self._homing_failed,
                             x1_switch=x <= lim.x_min + 0.5, x2_switch=x <= lim.x_min + 0.5,
                             y_switch=y <= lim.y_min + 0.5).encode()
        self.pub.publish(Point(x=x, y=y, z=z))


def main(args=None):
    rclpy.init(args=args)
    node = SimGantryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
